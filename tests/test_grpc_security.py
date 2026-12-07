# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
import time
import pytest, grpc
from ntn_engine.rpc.certs import make_pki
from ntn_engine.rpc.security import TlsConfig, TokenStore, TokenInfo, generate_token
from ntn_engine.rpc.server import build_server
from ntn_engine.rpc.client import NtnClient, DroneState

DRONES = [DroneState(i, True, 10 - 2 * i, [0.8, 0.05, 1.0, 0.0, 6.0, 1.0]) for i in range(4)]


@pytest.fixture(scope="module")
def pki():
    return make_pki()


def start(pki, tokens, mtls=False, tls=True):
    cfg = TlsConfig(pki["server.pem"], pki["server.key"], pki["ca.pem"] if mtls else None) if tls else None
    srv, port = build_server(0, tls=cfg, tokens=tokens); srv.start()
    return srv, port


def client(pki, port, token=None, mtls=False, **kw):
    return NtnClient(f"localhost:{port}", ca_cert=pki["ca.pem"], token=token, timeout_s=3.0,
                     client_cert=pki["client.pem"] if mtls else None, client_key=pki["client.key"] if mtls else None, **kw)


def code(fn):
    with pytest.raises(grpc.RpcError) as e:
        fn()
    return e.value.code()


def test_tls_plus_token_happy_path_and_stream(pki):
    tok, dig = generate_token()
    srv, port = start(pki, TokenStore([TokenInfo("gnb-1", dig)]))
    try:
        with client(pki, port, tok) as c:
            assert c.health().ok
            assert c.decide(1, 0, DRONES, policy="ai_risk").policy == "ai_risk"
            assert len(list(c.stream([(u, 0, DRONES) for u in range(3)], policy="ppo"))) == 3
    finally:
        srv.stop(0)


def test_missing_wrong_and_expired_tokens_rejected(pki):
    tok, dig = generate_token(); _, dig2 = generate_token(); tok_old, dig_old = generate_token()
    store = TokenStore([TokenInfo("ok", dig), TokenInfo("old", dig_old, expires_at=time.time() - 1)])
    srv, port = start(pki, store)
    try:
        with client(pki, port, None) as c:
            assert code(lambda: c.health()) == grpc.StatusCode.UNAUTHENTICATED
        with client(pki, port, "not-a-real-token") as c:
            assert code(lambda: c.health()) == grpc.StatusCode.UNAUTHENTICATED
        with client(pki, port, tok_old) as c:
            assert code(lambda: c.health()) == grpc.StatusCode.UNAUTHENTICATED
        with client(pki, port, None) as c:                       # streaming RPCs are protected too
            assert code(lambda: list(c.stream([(1, 0, DRONES)]))) == grpc.StatusCode.UNAUTHENTICATED
    finally:
        srv.stop(0)


def test_scopes_enforced(pki):
    tok, dig = generate_token()
    srv, port = start(pki, TokenStore([TokenInfo("readonly", dig, scopes=frozenset({"health", "compensation"}))]))
    try:
        with client(pki, port, tok) as c:
            assert c.health().ok
            assert code(lambda: c.decide(1, 0, DRONES)) == grpc.StatusCode.PERMISSION_DENIED
    finally:
        srv.stop(0)


def test_rate_limit(pki):
    tok, dig = generate_token()
    srv, port = start(pki, TokenStore([TokenInfo("slow", dig, rate_per_s=0.01, burst=3)]))
    try:
        with client(pki, port, tok) as c:
            for _ in range(3):
                c.health()
            assert code(lambda: c.health()) == grpc.StatusCode.RESOURCE_EXHAUSTED
    finally:
        srv.stop(0)


def test_plaintext_client_and_wrong_ca_cannot_talk_to_tls_server(pki):
    tok, dig = generate_token()
    srv, port = start(pki, TokenStore([TokenInfo("a", dig)]))
    try:
        with NtnClient(f"localhost:{port}", timeout_s=1.5) as c:                           # plaintext
            assert code(lambda: c.health()) == grpc.StatusCode.UNAVAILABLE
        other = make_pki()
        with NtnClient(f"localhost:{port}", ca_cert=other["ca.pem"], token=tok, timeout_s=1.5) as c:   # untrusted CA
            assert code(lambda: c.health()) == grpc.StatusCode.UNAVAILABLE
    finally:
        srv.stop(0)


def test_mutual_tls_requires_client_certificate(pki):
    tok, dig = generate_token()
    srv, port = start(pki, TokenStore([TokenInfo("a", dig)]), mtls=True)
    try:
        with client(pki, port, tok, mtls=True) as c:
            assert c.health().ok
        with client(pki, port, tok, mtls=False) as c:                                    # no client cert
            assert code(lambda: c.health()) == grpc.StatusCode.UNAVAILABLE
        rogue = make_pki()
        with NtnClient(f"localhost:{port}", ca_cert=pki["ca.pem"], client_cert=rogue["client.pem"], client_key=rogue["client.key"], token=tok, timeout_s=1.5) as c:
            assert code(lambda: c.health()) == grpc.StatusCode.UNAVAILABLE               # cert from a different CA
    finally:
        srv.stop(0)


def test_tokens_refused_over_plaintext(pki):
    _, dig = generate_token()
    with pytest.raises(ValueError):
        build_server(0, tokens=TokenStore([TokenInfo("a", dig)]))                         # server side
    with pytest.raises(ValueError):
        NtnClient("localhost:1", token="x")                                                 # client side


def test_tokens_stored_only_as_digest_and_json_loader(tmp_path):
    import json
    tok, dig = generate_token()
    p = tmp_path / "tokens.json"; p.write_text(json.dumps([{"name": "gnb", "sha256": dig, "scopes": ["handover"], "rate_per_s": 5}]))
    store = TokenStore.from_json(str(p))
    assert store.lookup(tok).name == "gnb" and store.lookup(tok + "x") is None
    assert tok not in p.read_text()
