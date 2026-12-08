"""Tests for TLS CA/SAN auto-refresh (certs.py) and token authentication (auth.py)."""

from __future__ import annotations

import errno
import os
from pathlib import Path
import socket
import ssl
import stat
import subprocess

import pytest

from r550_web.auth import (
    ensure_token,
    extract_token,
    is_public_path,
    redact_token,
    verify_token,
)
from r550_web.certs import CertManager, ensure_ca, make_server_cert


def _x509_text(cert_path: Path) -> str:
    res = subprocess.run(
        ["openssl", "x509", "-in", str(cert_path), "-noout", "-text"],
        check=True,
        capture_output=True,
        text=True,
    )
    return res.stdout


def test_ensure_ca_creates_rsa2048_ca_and_reuses(tmp_path: Path) -> None:
    cert_dir = tmp_path / "certs"
    ca_crt = ensure_ca(cert_dir)
    ca_key = cert_dir / "ca.key"

    assert ca_crt == cert_dir / "ca.crt"
    assert ca_crt.is_file()
    assert ca_key.is_file()
    assert stat.S_IMODE(ca_key.stat().st_mode) == 0o600

    text = _x509_text(ca_crt)
    assert "Public-Key: (2048 bit)" in text
    assert "sha256WithRSAEncryption" in text
    assert "CA:TRUE" in text

    before_crt = ca_crt.read_bytes()
    assert ensure_ca(cert_dir) == ca_crt
    assert ca_crt.read_bytes() == before_crt


def test_make_server_cert_ios13_constraints_and_san(tmp_path: Path) -> None:
    cert_dir = tmp_path / "certs"
    ca_crt = ensure_ca(cert_dir)

    with pytest.raises(ValueError):
        make_server_cert(cert_dir, [], names=())

    with pytest.raises(ValueError):
        make_server_cert(cert_dir, ["not-an-ip"], names=())

    crt, key = make_server_cert(cert_dir, ["127.0.0.1", "172.20.10.2"], names=("r550.local",))
    assert stat.S_IMODE(key.stat().st_mode) == 0o600

    text = _x509_text(crt)
    assert "Public-Key: (2048 bit)" in text
    assert "sha256WithRSAEncryption" in text
    assert "TLS Web Server Authentication" in text
    assert "CA:FALSE" in text
    assert "IP Address:127.0.0.1" in text
    assert "IP Address:172.20.10.2" in text
    assert "DNS:r550.local" in text

    # Verify chain against CA
    subprocess.run(
        ["openssl", "verify", "-CAfile", str(ca_crt), str(crt)],
        check=True,
        capture_output=True,
        text=True,
    )


def test_cert_manager_refreshes_san_and_reloads_ssl_context(tmp_path: Path) -> None:
    cert_dir = tmp_path / "certs"
    ips = ["127.0.0.1", "10.0.0.5"]
    mgr = CertManager(
        cert_dir,
        dns_names=("r550.local",),
        address_provider=lambda: list(ips),
        poll_interval_sec=30.0,
    )
    assert "IP Address:10.0.0.5" in _x509_text(mgr.server_crt)

    # No IP change -> no unnecessary renewal
    assert mgr.refresh_if_changed() is False

    # Simulate network change (e.g., switching to hotspot)
    ips[:] = ["127.0.0.1", "172.20.10.3"]
    assert mgr.refresh_if_changed() is True
    updated_text = _x509_text(mgr.server_crt)
    assert "IP Address:172.20.10.3" in updated_text

    # Verify live SSLContext serves the updated cert verified by ca.crt
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    import threading

    def _serve_once() -> None:
        conn, _ = srv.accept()
        with mgr.ssl_context.wrap_socket(conn, server_side=True) as tls:
            tls.sendall(b"OK")

    t = threading.Thread(target=_serve_once, daemon=True)
    t.start()

    client_ctx = ssl.create_default_context(cafile=str(mgr.ca_crt))
    with socket.create_connection(("127.0.0.1", port), timeout=3.0) as raw:
        with client_ctx.wrap_socket(raw, server_hostname="127.0.0.1") as tls:
            peer = tls.getpeercert()
            assert tls.recv(16) == b"OK"
            san_values = {v for _, v in peer["subjectAltName"]}
            assert "172.20.10.3" in san_values
    t.join(timeout=2.0)
    srv.close()


def test_token_generation_permissions_constant_time_and_allowlist(tmp_path: Path) -> None:
    cert_dir = tmp_path / "certs"
    tok = ensure_token(cert_dir)
    tok_file = cert_dir / "console_token"

    assert tok_file.is_file()
    assert stat.S_IMODE(tok_file.stat().st_mode) == 0o600
    assert len(tok) >= 16
    assert tok[0].isalpha()
    assert ensure_token(cert_dir) == tok

    assert verify_token(tok, tok) is True
    assert verify_token(tok + "x", tok) is False
    assert verify_token("", tok) is False
    assert verify_token(None, tok) is False

    assert extract_token({"k": tok}, {}) == tok
    assert extract_token({}, {"Authorization": f"Bearer {tok}"}) == tok
    assert extract_token({}, {"x-console-token": tok}) == tok
    assert extract_token({}, {}) is None

    assert is_public_path("/ca.crt") is True
    assert is_public_path("/api/health") is True
    assert is_public_path("/static/app.js") is True
    assert is_public_path("/static/styles.css") is True
    for protected in ("/", "/api/status", "/api/settings/schema", "/ws/control", "/ws/telemetry"):
        assert is_public_path(protected) is False

    redacted = redact_token(f"GET /?k={tok} Bearer {tok}", tok)
    assert tok not in redacted
    assert "[REDACTED]" in redacted


def test_make_server_cert_and_refresh_avoid_cross_device_replace(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    cert_dir = tmp_path / "certs"
    real_replace = os.replace

    def _no_cross_device_replace(src: str | os.PathLike[str], dst: str | os.PathLike[str]) -> None:
        if Path(src).parent.parent != Path(dst).parent:
            raise OSError(errno.EXDEV, "Invalid cross-device link")
        real_replace(src, dst)

    monkeypatch.setattr(os, "replace", _no_cross_device_replace)

    crt, key = make_server_cert(cert_dir, ["127.0.0.1"], names=("localhost",))
    assert crt.is_file() and key.is_file()

    ips = ["127.0.0.1", "10.0.0.8"]
    mgr = CertManager(
        cert_dir,
        dns_names=("localhost",),
        address_provider=lambda: list(ips),
    )
    ips[:] = ["127.0.0.1", "10.0.0.9"]
    assert mgr.refresh_if_changed() is True
    assert "IP Address:10.0.0.9" in _x509_text(mgr.server_crt)

