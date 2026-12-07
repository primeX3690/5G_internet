# gRPC security (src/ntn_engine/rpc/security.py)

- **TLS** server credentials; **mutual TLS** when `--client-ca` is set (client certificate required).
- **Bearer tokens** in `authorization` metadata. Server stores only SHA-256 digests (`generate_token()`), compares in constant time,
  supports per-token **scopes** (`health`, `compensation`, `handover`), **expiry**, and a **token-bucket rate limit**; audit log via logger `ntn.audit` (never logs tokens).
- Streaming RPCs are protected like unary ones. Server refuses tokens over plaintext; client refuses to send them over plaintext.
- `python -m ntn_engine.rpc.certs --out certs/` makes a **dev/lab** private CA + server + client certs (ECDSA P-256). Production: your own PKI, keys in an HSM/secret store, rotation, revocation.
- Tokens: `tokens.json` = `[{"name":"gnb-1","sha256":"<digest>","scopes":["handover"],"expires_at":1.9e9,"rate_per_s":50}]`.
Not covered: token revocation list at runtime, certificate revocation (CRL/OCSP), per-tenant isolation, request signing, DoS protection beyond the rate limit.
Security tests: tests/test_grpc_security.py (TLS, mTLS, wrong CA, expired/unknown/missing token, scopes, rate limit, plaintext refusal).
