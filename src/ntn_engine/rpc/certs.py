# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
"""DEV/LAB certificate generator (private CA + server + client certs). For production use your own PKI / HSM-held keys.
   python -m ntn_engine.rpc.certs --out certs/ --host localhost --host 10.0.0.5"""
from __future__ import annotations
import argparse, datetime, ipaddress, os
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import NameOID, ExtendedKeyUsageOID


def _key():
    return ec.generate_private_key(ec.SECP256R1())


def _pem_key(k):
    return k.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption())


def _name(cn):
    return x509.Name([x509.NameAttribute(NameOID.ORGANIZATION_NAME, "PRIME (dev)"), x509.NameAttribute(NameOID.COMMON_NAME, cn)])


def _cert(subject, pub, issuer, issuer_key, days, ca=False, hosts=(), eku=None):
    now = datetime.datetime.now(datetime.timezone.utc)
    b = (x509.CertificateBuilder().subject_name(subject).issuer_name(issuer).public_key(pub).serial_number(x509.random_serial_number())
         .not_valid_before(now - datetime.timedelta(minutes=5)).not_valid_after(now + datetime.timedelta(days=days))
         .add_extension(x509.BasicConstraints(ca=ca, path_length=0 if ca else None), critical=True))
    if hosts:
        sans = [x509.IPAddress(ipaddress.ip_address(h)) if h.replace(".", "").isdigit() else x509.DNSName(h) for h in hosts]
        b = b.add_extension(x509.SubjectAlternativeName(sans), critical=False)
    if eku:
        b = b.add_extension(x509.ExtendedKeyUsage([eku]), critical=False)
    return b.sign(issuer_key, hashes.SHA256())


def make_pki(hosts=("localhost", "127.0.0.1"), days=30) -> dict[str, bytes]:
    ca_k, srv_k, cli_k = _key(), _key(), _key()
    ca = _cert(_name("PRIME dev CA"), ca_k.public_key(), _name("PRIME dev CA"), ca_k, days, ca=True)
    srv = _cert(_name("ntn-engine"), srv_k.public_key(), ca.subject, ca_k, days, hosts=hosts, eku=ExtendedKeyUsageOID.SERVER_AUTH)
    cli = _cert(_name("gnb-client"), cli_k.public_key(), ca.subject, ca_k, days, eku=ExtendedKeyUsageOID.CLIENT_AUTH)
    pem = lambda c: c.public_bytes(serialization.Encoding.PEM)
    return {"ca.pem": pem(ca), "server.pem": pem(srv), "server.key": _pem_key(srv_k), "client.pem": pem(cli), "client.key": _pem_key(cli_k)}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default="certs"); ap.add_argument("--host", action="append"); ap.add_argument("--days", type=int, default=30)
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    for name, data in make_pki(tuple(a.host or ("localhost", "127.0.0.1")), a.days).items():
        path = os.path.join(a.out, name); open(path, "wb").write(data)
        if name.endswith(".key"):
            os.chmod(path, 0o600)
    print("wrote", sorted(os.listdir(a.out)), "to", a.out, "(DEV ONLY)")
