# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""Transport security for the gRPC service: TLS / mutual TLS credentials, bearer-token auth with scopes, expiry,
per-token rate limiting and audit logging.  Tokens are stored only as SHA-256 digests (never in clear)."""
from __future__ import annotations
import hashlib, hmac, json, logging, secrets, threading, time
from dataclasses import dataclass, field
import grpc

log = logging.getLogger("ntn.audit")
SCOPES = {"health", "compensation", "handover"}
METHOD_SCOPE = {"Health": "health", "GetCompensation": "compensation", "DecideHandover": "handover", "StreamHandover": "handover",
                "StreamRanCommands": "ran"}      # "ran" is opt-in: not part of the default SCOPES


def generate_token(nbytes: int = 32) -> tuple[str, str]:
    """Return (token_to_give_to_the_client, sha256_digest_to_store_on_the_server)."""
    tok = secrets.token_urlsafe(nbytes)
    return tok, hashlib.sha256(tok.encode()).hexdigest()


@dataclass
class TokenInfo:
    name: str
    digest: str
    scopes: frozenset = frozenset(SCOPES)
    expires_at: float | None = None          # unix seconds; None = no expiry
    rate_per_s: float = 100.0
    burst: float = 200.0
    _tokens: float = field(default=0.0, repr=False)
    _t: float = field(default=0.0, repr=False)


class TokenStore:
    def __init__(self, tokens: list[TokenInfo] | None = None):
        self._by_digest = {t.digest: t for t in (tokens or [])}
        self._lock = threading.Lock()
        for t in self._by_digest.values():
            t._tokens, t._t = t.burst, time.monotonic()

    @classmethod
    def from_json(cls, path: str):
        """JSON: [{"name": "gnb-1", "sha256": "...", "scopes": ["handover"], "expires_at": 1.8e9, "rate_per_s": 50}]"""
        rows = json.load(open(path))
        return cls([TokenInfo(r["name"], r["sha256"], frozenset(r.get("scopes", SCOPES)), r.get("expires_at"),
                              r.get("rate_per_s", 100.0), r.get("burst", 2 * r.get("rate_per_s", 100.0))) for r in rows])

    def lookup(self, token: str) -> TokenInfo | None:
        d = hashlib.sha256(token.encode()).hexdigest()
        found = None
        for dig, info in self._by_digest.items():          # constant-time compare over all entries
            if hmac.compare_digest(dig, d):
                found = info
        return found

    def allow(self, info: TokenInfo) -> bool:
        with self._lock:
            now = time.monotonic()
            info._tokens = min(info.burst, info._tokens + (now - info._t) * info.rate_per_s); info._t = now
            if info._tokens >= 1.0:
                info._tokens -= 1.0
                return True
            return False


def _abort_handler(code, msg, req_stream, resp_stream):
    def fn(*args):
        args[-1].abort(code, msg)
    if not req_stream and not resp_stream: return grpc.unary_unary_rpc_method_handler(fn)
    if not req_stream and resp_stream: return grpc.unary_stream_rpc_method_handler(fn)
    if req_stream and not resp_stream: return grpc.stream_unary_rpc_method_handler(fn)
    return grpc.stream_stream_rpc_method_handler(fn)


class AuthInterceptor(grpc.ServerInterceptor):
    def __init__(self, store: TokenStore, public_methods: frozenset = frozenset()):
        self.store, self.public = store, public_methods

    def intercept_service(self, continuation, details):
        handler = continuation(details)
        if handler is None:
            return handler
        method = details.method.rsplit("/", 1)[-1]
        rs, rsp = handler.request_streaming, handler.response_streaming
        if method in self.public:
            return handler
        md = {k.lower(): v for k, v in (details.invocation_metadata or [])}
        auth = md.get("authorization", "")
        if not auth.lower().startswith("bearer "):
            log.warning("deny method=%s reason=missing_token", method)
            return _abort_handler(grpc.StatusCode.UNAUTHENTICATED, "missing bearer token", rs, rsp)
        info = self.store.lookup(auth[7:].strip())
        if info is None or (info.expires_at is not None and time.time() > info.expires_at):
            log.warning("deny method=%s reason=%s", method, "unknown_token" if info is None else f"expired name={info.name}")
            return _abort_handler(grpc.StatusCode.UNAUTHENTICATED, "invalid or expired token", rs, rsp)
        need = METHOD_SCOPE.get(method)
        if need is None or need not in info.scopes:
            log.warning("deny method=%s name=%s reason=scope(%s)", method, info.name, need)
            return _abort_handler(grpc.StatusCode.PERMISSION_DENIED, f"token lacks scope '{need}'", rs, rsp)
        if not self.store.allow(info):
            log.warning("deny method=%s name=%s reason=rate_limited", method, info.name)
            return _abort_handler(grpc.StatusCode.RESOURCE_EXHAUSTED, "rate limit exceeded", rs, rsp)
        log.info("allow method=%s name=%s", method, info.name)
        return handler


@dataclass
class TlsConfig:
    cert_chain: bytes
    private_key: bytes
    client_ca: bytes | None = None           # set => mutual TLS (client certificate required)

    @classmethod
    def from_files(cls, cert: str, key: str, client_ca: str | None = None):
        rd = lambda p: open(p, "rb").read()
        return cls(rd(cert), rd(key), rd(client_ca) if client_ca else None)

    def server_credentials(self) -> grpc.ServerCredentials:
        return grpc.ssl_server_credentials([(self.private_key, self.cert_chain)], root_certificates=self.client_ca,
                                           require_client_auth=self.client_ca is not None)
