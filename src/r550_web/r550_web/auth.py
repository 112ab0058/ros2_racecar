"""Single-token authentication and log redaction for R550 Unified Web Console."""

from __future__ import annotations

from collections.abc import Mapping
import hmac
import logging
import os
from pathlib import Path
import secrets

PUBLIC_PATHS = frozenset({"/ca.crt", "/api/health"})


def ensure_token(cert_dir: str | Path) -> str:
    """Load or generate a high-entropy token in `<cert_dir>/console_token` (0600)."""
    directory = Path(cert_dir)
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    token_path = directory / "console_token"
    if not token_path.is_file():
        value = "r" + secrets.token_hex(16)
        try:
            fd = os.open(
                str(token_path),
                os.O_WRONLY | os.O_CREAT | os.O_EXCL,
                0o600,
            )
        except FileExistsError:
            pass
        else:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                fh.write(value + "\n")
    else:
        os.chmod(token_path, 0o600)
    token = token_path.read_text(encoding="utf-8").strip()
    if not token:
        raise ValueError(f"Empty console token in {token_path}")
    return token


def verify_token(candidate: str | None, expected: str) -> bool:
    """Constant-time token comparison using `hmac.compare_digest`."""
    if not candidate or not isinstance(candidate, str):
        return False
    return hmac.compare_digest(candidate.encode("utf-8"), expected.encode("utf-8"))


def extract_token(
    query_params: Mapping[str, str],
    headers: Mapping[str, str],
) -> str | None:
    """Extract access token from `?k=`, `Authorization: Bearer ...`, or `X-Console-Token`."""
    if "k" in query_params and query_params["k"]:
        return str(query_params["k"]).strip()

    lowered = {str(k).lower(): str(v) for k, v in headers.items()}
    auth_header = lowered.get("authorization", "").strip()
    if auth_header.lower().startswith("bearer "):
        token = auth_header[7:].strip()
        if token:
            return token

    header_token = lowered.get("x-console-token", "").strip()
    if header_token:
        return header_token
    return None


def is_public_path(path: str) -> bool:
    """Return True for unauthenticated endpoints (`/ca.crt`, `/api/health`, `/static/*`)."""
    return path in PUBLIC_PATHS or path.startswith("/static/")


def redact_token(text: str, token: str) -> str:
    """Replace any occurrences of `token` in `text` with `[REDACTED]`."""
    if not token:
        return text
    return text.replace(token, "[REDACTED]")


class TokenRedactFilter(logging.Filter):
    """Logging filter that strips plaintext console tokens from all log records."""

    def __init__(self, token: str) -> None:
        super().__init__()
        self._token = token

    def filter(self, record: logging.LogRecord) -> bool:
        if not self._token:
            return True
        if isinstance(record.msg, str):
            record.msg = redact_token(record.msg, self._token)
        if record.args:
            if isinstance(record.args, tuple):
                record.args = tuple(
                    redact_token(a, self._token) if isinstance(a, str) else a
                    for a in record.args
                )
            elif isinstance(record.args, dict):
                record.args = {
                    k: redact_token(v, self._token) if isinstance(v, str) else v
                    for k, v in record.args.items()
                }
        return True
