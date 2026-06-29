"""
auth.py — Authentication helpers for G1 Web Interface
======================================================
• Password hashing:  PBKDF2-SHA256, 260 000 iterations (stdlib only, no deps)
• Sessions:          random 32-byte hex token, stored in-memory with 24 h TTL
• Credentials file:  auth_config.json  (username + hashed password)

Usage
-----
  from auth import verify_credentials, create_session, validate_session, \
                   revoke_session, get_session_token, is_authenticated

Add / change credentials:
  python3 set_password.py
"""

import hashlib
import hmac
import json
import logging
import os
import secrets
import time
from pathlib import Path
from typing import Optional

log = logging.getLogger("auth")

# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
AUTH_CONFIG_FILE = Path(__file__).parent / "auth_config.json"
SESSION_COOKIE   = "g1_session"
SESSION_TTL_SECS = 86_400   # 24 hours per session; refreshed on each request


# ---------------------------------------------------------------------------
# In-memory session store  {token: expiry_unix_timestamp}
# ---------------------------------------------------------------------------
_sessions: dict = {}


# ---------------------------------------------------------------------------
# Password hashing — PBKDF2-SHA256
# ---------------------------------------------------------------------------

def hash_password(password: str, salt: Optional[str] = None) -> str:
    """
    Return a storable string in the form:
        pbkdf2:sha256:<hex-salt>:<hex-hash>

    260 000 iterations is OWASP's minimum recommended count for PBKDF2-SHA256
    as of 2024.
    """
    if salt is None:
        salt = secrets.token_hex(16)
    digest = hashlib.pbkdf2_hmac(
        "sha256",
        password.encode("utf-8"),
        salt.encode("utf-8"),
        260_000,
    ).hex()
    return f"pbkdf2:sha256:{salt}:{digest}"


def verify_password(plain: str, stored_hash: str) -> bool:
    """Constant-time comparison so timing attacks are not possible."""
    parts = stored_hash.split(":", 3)
    if len(parts) != 4 or parts[0] != "pbkdf2":
        return False
    _, _, salt, _ = parts
    expected = hash_password(plain, salt)
    return hmac.compare_digest(expected, stored_hash)


# ---------------------------------------------------------------------------
# Credential verification
# ---------------------------------------------------------------------------

def _load_config() -> dict:
    if not AUTH_CONFIG_FILE.exists():
        return {}
    try:
        return json.loads(AUTH_CONFIG_FILE.read_text(encoding="utf-8"))
    except Exception as exc:
        log.error("Failed to load auth_config.json: %s", exc)
        return {}


def verify_credentials(username: str, password: str) -> bool:
    """
    Return True if both username and password match the stored credentials.
    Both comparisons are constant-time to resist timing attacks.
    """
    cfg = _load_config()
    if not cfg:
        log.warning("auth_config.json missing or empty – all logins denied.")
        return False

    stored_user: str = cfg.get("username", "")
    stored_hash: str = cfg.get("password_hash", "")

    # Constant-time username comparison (case-insensitive)
    user_match = hmac.compare_digest(
        username.strip().lower(),
        stored_user.strip().lower(),
    )
    pass_match = verify_password(password, stored_hash)
    return user_match and pass_match


def credentials_configured() -> bool:
    """Return True if auth_config.json exists and has both fields."""
    cfg = _load_config()
    return bool(cfg.get("username") and cfg.get("password_hash"))


# ---------------------------------------------------------------------------
# Session management
# ---------------------------------------------------------------------------

def create_session() -> str:
    """Create a new session token and store it with an expiry timestamp."""
    token = secrets.token_hex(32)
    _sessions[token] = time.time() + SESSION_TTL_SECS
    log.info("New session created (total active: %d).", len(_sessions))
    return token


def validate_session(token: str) -> bool:
    """Return True if the token exists and hasn't expired. Refreshes TTL."""
    expiry = _sessions.get(token)
    if expiry is None:
        return False
    if time.time() > expiry:
        _sessions.pop(token, None)
        return False
    # Refresh TTL on every valid request (sliding window)
    _sessions[token] = time.time() + SESSION_TTL_SECS
    return True


def revoke_session(token: str) -> None:
    """Invalidate a session (logout)."""
    _sessions.pop(token, None)


def purge_expired_sessions() -> int:
    """Remove all expired sessions. Call periodically to avoid memory leak."""
    now = time.time()
    expired = [t for t, exp in list(_sessions.items()) if now > exp]
    for t in expired:
        _sessions.pop(t, None)
    return len(expired)


# ---------------------------------------------------------------------------
# FastAPI request helpers
# ---------------------------------------------------------------------------

def get_session_token(request) -> Optional[str]:
    """Extract the session token from the request cookie."""
    return request.cookies.get(SESSION_COOKIE)


def is_authenticated(request) -> bool:
    """Return True if the request carries a valid session cookie."""
    token = get_session_token(request)
    return token is not None and validate_session(token)
