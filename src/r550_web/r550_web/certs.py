"""Self-signed CA, iOS 13+ compliant server certificates, and 30s SAN refresh."""

from __future__ import annotations

from collections.abc import Callable, Sequence
import ipaddress
import logging
import os
from pathlib import Path
import socket
import ssl
import subprocess
import tempfile
import threading

LOGGER = logging.getLogger(__name__)

CA_DAYS = 3650
SERVER_DAYS = 397
DEFAULT_POLL_INTERVAL_SEC = 30.0


def _openssl(*args: str) -> None:
    subprocess.run(
        ("openssl", *args),
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )


def ensure_ca(cert_dir: str | Path) -> Path:
    """Create the local RSA-2048 CA in `cert_dir` if missing; return `ca.crt` path."""
    directory = Path(cert_dir)
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    ca_key = directory / "ca.key"
    ca_crt = directory / "ca.crt"
    if not (ca_key.is_file() and ca_crt.is_file()):
        _openssl(
            "req",
            "-x509",
            "-newkey",
            "rsa:2048",
            "-nodes",
            "-sha256",
            "-keyout",
            str(ca_key),
            "-out",
            str(ca_crt),
            "-days",
            str(CA_DAYS),
            "-subj",
            "/CN=R550 Unified Console CA",
            "-addext",
            "basicConstraints=critical,CA:TRUE",
            "-addext",
            "keyUsage=critical,keyCertSign,cRLSign",
        )
        os.chmod(ca_key, 0o600)
    return ca_crt


def make_server_cert(
    cert_dir: str | Path,
    addresses: Sequence[str],
    names: Sequence[str] = (),
) -> tuple[Path, Path]:
    """Sign an iOS 13+ compliant server certificate for `addresses` and `names`."""
    directory = Path(cert_dir)
    ensure_ca(directory)

    sans: list[str] = []
    seen: set[str] = set()
    for raw_addr in addresses:
        addr = str(raw_addr).strip()
        if not addr:
            continue
        ipaddress.ip_address(addr)
        entry = f"IP:{addr}"
        if entry not in seen:
            sans.append(entry)
            seen.add(entry)
    for raw_name in names:
        name = str(raw_name).strip()
        if not name:
            continue
        entry = f"DNS:{name}"
        if entry not in seen:
            sans.append(entry)
            seen.add(entry)

    if not sans:
        raise ValueError("At least one IP address or DNS name is required for SAN")

    srv_key = directory / "server.key"
    srv_crt = directory / "server.crt"
    with tempfile.TemporaryDirectory(dir=directory) as tmp:
        tmp_dir = Path(tmp)
        csr = tmp_dir / "server.csr"
        ext = tmp_dir / "ext.cnf"
        new_key = tmp_dir / "server.key"
        new_crt = tmp_dir / "server.crt"

        ext.write_text(
            f"subjectAltName={','.join(sans)}\n"
            "basicConstraints=CA:FALSE\n"
            "keyUsage=critical,digitalSignature,keyEncipherment\n"
            "extendedKeyUsage=serverAuth\n",
            encoding="utf-8",
        )
        _openssl(
            "req",
            "-newkey",
            "rsa:2048",
            "-nodes",
            "-sha256",
            "-keyout",
            str(new_key),
            "-out",
            str(csr),
            "-subj",
            "/CN=R550 Unified Console",
        )
        serial = str(int.from_bytes(os.urandom(8), "big") or 1)
        _openssl(
            "x509",
            "-req",
            "-in",
            str(csr),
            "-sha256",
            "-days",
            str(SERVER_DAYS),
            "-CA",
            str(directory / "ca.crt"),
            "-CAkey",
            str(directory / "ca.key"),
            "-set_serial",
            serial,
            "-extfile",
            str(ext),
            "-out",
            str(new_crt),
        )
        os.chmod(new_key, 0o600)
        os.replace(new_key, srv_key)
        os.replace(new_crt, srv_crt)
        os.chmod(srv_key, 0o600)

    return srv_crt, srv_key


def local_addresses() -> list[str]:
    """Return non-loopback IPv4 addresses currently assigned to this host."""
    try:
        res = subprocess.run(
            ["hostname", "-I"],
            check=True,
            capture_output=True,
            text=True,
        )
        addrs = [
            tok
            for tok in res.stdout.split()
            if ":" not in tok and not tok.startswith("127.")
        ]
        return sorted(set(addrs))
    except (OSError, subprocess.SubprocessError):
        return []


def default_dns_names() -> tuple[str, ...]:
    """Return DNS SAN names from R550_WEB_DNS_NAMES plus localhost and mDNS host."""
    names: list[str] = ["localhost"]
    host = socket.gethostname().strip()
    if host and "." not in host:
        names.append(f"{host}.local")
    elif host:
        names.append(host)
    env_raw = os.environ.get("R550_WEB_DNS_NAMES", "")
    for item in env_raw.split(","):
        cleaned = item.strip()
        if cleaned and cleaned not in names:
            names.append(cleaned)
    return tuple(names)


class CertManager:
    """Manages local CA, server certificate SANs, live SSLContext reload, and 30s monitor."""

    def __init__(
        self,
        cert_dir: str | Path,
        *,
        dns_names: Sequence[str] | None = None,
        address_provider: Callable[[], Sequence[str]] | None = None,
        poll_interval_sec: float = DEFAULT_POLL_INTERVAL_SEC,
    ) -> None:
        self.cert_dir = Path(cert_dir)
        self.dns_names = tuple(dns_names) if dns_names is not None else default_dns_names()
        self._address_provider = address_provider or local_addresses
        self.poll_interval_sec = float(poll_interval_sec)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

        self.ca_crt = ensure_ca(self.cert_dir)
        self._current_ips: tuple[str, ...] = ()
        self.server_crt, self.server_key = self._issue_for_current_ips()

        self.ssl_context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        self.ssl_context.minimum_version = ssl.TLSVersion.TLSv1_2
        self.ssl_context.load_cert_chain(str(self.server_crt), str(self.server_key))

    def _effective_ips(self) -> tuple[str, ...]:
        raw = [str(ip).strip() for ip in self._address_provider() if str(ip).strip()]
        if "127.0.0.1" not in raw:
            raw.append("127.0.0.1")
        return tuple(sorted(set(raw)))

    def _issue_for_current_ips(self) -> tuple[Path, Path]:
        ips = self._effective_ips()
        crt, key = make_server_cert(self.cert_dir, ips, names=self.dns_names)
        self._current_ips = ips
        return crt, key

    def refresh_if_changed(self) -> bool:
        """Regenerate server cert and reload `ssl_context` if local IPs changed."""
        with self._lock:
            ips = self._effective_ips()
            if ips == self._current_ips:
                return False
            crt, key = make_server_cert(self.cert_dir, ips, names=self.dns_names)
            self.ssl_context.load_cert_chain(str(crt), str(key))
            self.server_crt = crt
            self.server_key = key
            self._current_ips = ips
            LOGGER.info("TLS server certificate SANs refreshed for IPs: %s", ", ".join(ips))
            return True

    def start_monitor(self) -> None:
        """Start the 30-second background IP-change certificate monitor."""
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._monitor_loop,
            name="r550_web_cert_monitor",
            daemon=True,
        )
        self._thread.start()

    def stop_monitor(self) -> None:
        """Stop the background certificate monitor thread."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _monitor_loop(self) -> None:
        while not self._stop_event.wait(self.poll_interval_sec):
            try:
                self.refresh_if_changed()
            except Exception as exc:
                LOGGER.warning("Certificate SAN refresh check failed: %s", exc)
