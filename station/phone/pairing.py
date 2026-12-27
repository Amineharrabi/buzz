"""How the phone and the station get to trust each other: a certificate of our own for TLS, and a secret in a QR code.

The station makes its own certificate authority. Its limits are written into it: it can only vouch for private network addresses,
so a phone that trusts it is not at risk on the internet, even if the station is stolen.
"""

from __future__ import annotations

import datetime as dt
import hmac
import ipaddress
import os
import secrets
import ssl
from dataclasses import dataclass
from pathlib import Path

import segno
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

ROOT_DAYS, SERVER_DAYS = 3650, 365
PRIVATE = ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "169.254.0.0/16", "127.0.0.0/8")
ONLY_NAME = "buzz.internal"  # .internal is reserved for private networks


@dataclass(frozen=True)
class Identity:
    """The files that make this station this station. They stay on it."""

    folder: Path

    @property
    def root(self) -> Path:
        return self.folder / "root.crt"

    @property
    def chain(self) -> Path:
        return self.folder / "server.pem"

    @property
    def secret_file(self) -> Path:
        return self.folder / "phone.key"

    def fingerprint(self) -> str:
        """Of the authority, to compare with what the phone shows before it is installed there."""
        digest = x509.load_pem_x509_certificate(self.root.read_bytes()).fingerprint(hashes.SHA256()).hex().upper()
        return " ".join(digest[i:i + 4] for i in range(0, len(digest), 4))

    def tls(self) -> ssl.SSLContext:
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.minimum_version = ssl.TLSVersion.TLSv1_3
        context.load_cert_chain(self.chain)
        return context


def identity(folder: Path, address: str) -> Identity:
    """Load the station's identity, or make one. A new address gets a new certificate from the same authority, so the phone still trusts it."""
    folder.mkdir(parents=True, exist_ok=True)
    me = Identity(folder)
    if not me.root.exists():
        _make_root(me)
    if not me.chain.exists() or not _good_for(me.chain, address):
        _make_server(me, address)
    if not me.secret_file.exists():
        new_phone(me)
    return me


def new_phone(me: Identity) -> None:
    """A new secret. The phone that knew the old one is locked out."""
    _write_private(me.secret_file, secrets.token_urlsafe(32).encode())


def secret(me: Identity) -> str:
    return me.secret_file.read_text(encoding="ascii").strip()


def same(told: object, known: str) -> bool:
    """Takes the same time whatever is wrong, so nobody can guess it piece by piece."""
    return isinstance(told, str) and hmac.compare_digest(told.encode(), known.encode())


def link(address: str, port: int, key: str, tls: bool = True) -> str:
    """What the QR code says. Browsers keep the part after # to themselves, so the secret is never part of a request for a page."""
    return f"{'https' if tls else 'http'}://{address}:{port}/#{key}"


def qr_svg(text: str, path: Path) -> None:
    segno.make(text, error="m").save(str(path), scale=8, border=4)


def _key(path: Path) -> ec.EllipticCurvePrivateKey:
    if not path.exists():
        _write_private(path, _pem(ec.generate_private_key(ec.SECP256R1())))
    key = serialization.load_pem_private_key(path.read_bytes(), None)
    assert isinstance(key, ec.EllipticCurvePrivateKey)
    return key


def _pem(key: ec.EllipticCurvePrivateKey) -> bytes:
    return key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption())


def _write_private(path: Path, content: bytes) -> None:
    path.unlink(missing_ok=True)
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb") as file:
        file.write(content)


def _name(text: str) -> x509.Name:
    return x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, text)])


def _blank(subject: x509.Name, issuer: x509.Name, days: int) -> x509.CertificateBuilder:
    now = dt.datetime.now(dt.timezone.utc)
    return (x509.CertificateBuilder().subject_name(subject).issuer_name(issuer).serial_number(x509.random_serial_number())
            .not_valid_before(now - dt.timedelta(days=1)).not_valid_after(now + dt.timedelta(days=days)))


def _make_root(me: Identity) -> None:
    key = _key(me.folder / "root.key")
    name = _name("Buzz station " + secrets.token_hex(3))
    allowed = [x509.DNSName(ONLY_NAME), *(x509.IPAddress(ipaddress.ip_network(n)) for n in PRIVATE)]
    cert = (_blank(name, name, ROOT_DAYS).public_key(key.public_key())
            .add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True)
            .add_extension(x509.NameConstraints(permitted_subtrees=allowed, excluded_subtrees=None), critical=True)
            .add_extension(x509.KeyUsage(False, False, False, False, False, True, False, False, False), critical=True)  # signs certificates, nothing else
            .add_extension(x509.SubjectKeyIdentifier.from_public_key(key.public_key()), critical=False)
            .sign(key, hashes.SHA256()))
    me.root.write_bytes(cert.public_bytes(serialization.Encoding.PEM))


def _make_server(me: Identity, address: str) -> None:
    root, root_key = x509.load_pem_x509_certificate(me.root.read_bytes()), _key(me.folder / "root.key")
    key = ec.generate_private_key(ec.SECP256R1())
    cert = (_blank(_name("Buzz station"), root.subject, SERVER_DAYS).public_key(key.public_key())
            .add_extension(x509.SubjectAlternativeName([_alternative(address)]), critical=False)
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(root_key.public_key()), critical=False)
            .sign(root_key, hashes.SHA256()))
    _write_private(me.chain, _pem(key) + cert.public_bytes(serialization.Encoding.PEM))


def _alternative(address: str) -> x509.GeneralName:
    try:
        return x509.IPAddress(ipaddress.ip_address(address))
    except ValueError:
        return x509.DNSName(address)


def _good_for(chain: Path, address: str) -> bool:
    cert = x509.load_pem_x509_certificate(chain.read_bytes())
    names = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
    a_month = dt.timedelta(days=30)
    return _alternative(address) in names and cert.not_valid_after.replace(tzinfo=dt.timezone.utc) > dt.datetime.now(dt.timezone.utc) + a_month
