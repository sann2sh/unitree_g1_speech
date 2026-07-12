import asyncio
import logging
import secrets
from fastapi import APIRouter, Request
from fastapi.responses import HTMLResponse, RedirectResponse

from auth import (
    verify_credentials, create_session, validate_session,
    revoke_session, get_session_token, is_authenticated,
    get_lockout_remaining, record_failed_login, record_successful_login,
    SESSION_COOKIE
)
from core.templates import templates
from core.config import SSL_CERTFILE

log = logging.getLogger("routers.auth")
router = APIRouter()

_CSRF_COOKIE = "g1_csrf"

def _generate_csrf() -> str:
    return secrets.token_hex(24)

def _get_csrf(request: Request) -> str:
    return request.cookies.get(_CSRF_COOKIE, "")

@router.get("/login", response_class=HTMLResponse)
async def login_page(request: Request, next: str = "/", error: str = ""):
    """Show the login form."""
    if is_authenticated(request):
        return RedirectResponse("/", status_code=302)

    csrf = _generate_csrf()
    response = templates.TemplateResponse(
        request=request,
        name="login.html",
        context={
            "request": request,
            "error": error,
            "csrf_token": csrf,
            "prefill_username": "",
            "next_url": next,
        },
    )
    response.set_cookie(
        _CSRF_COOKIE, csrf,
        httponly=True, samesite="strict", secure=bool(SSL_CERTFILE),
    )
    return response

@router.post("/auth/login")
async def auth_login(request: Request):
    """Validate credentials and issue session cookie."""
    form = await request.form()
    username: str = form.get("username", "").strip()
    password: str = form.get("password", "").strip()
    csrf_submitted: str = form.get("csrf_token", "")
    next_url: str = form.get("next", "/")
    if not next_url.startswith("/"):
        next_url = "/"

    ip = request.client.host if request.client else "unknown"

    # Rate-limit check (before CSRF/credentials, so lockout can't be bypassed by CSRF failures)
    remaining = get_lockout_remaining(ip)
    if remaining > 0:
        log.warning("Login blocked: IP %s is locked out for %.0fs more.", ip, remaining)
        return RedirectResponse(
            f"/login?error=Too+many+attempts.+Try+again+in+{int(remaining) + 1}s",
            status_code=302,
        )

    # CSRF check
    csrf_cookie = _get_csrf(request)
    if not csrf_cookie or not secrets.compare_digest(csrf_submitted, csrf_cookie):
        log.warning("Login rejected: CSRF mismatch (user=%s)", username)
        return RedirectResponse("/login?error=Invalid+request", status_code=302)

    # Credential check
    if not verify_credentials(username, password):
        log.warning("Failed login attempt for username: %r (ip=%s)", username, ip)
        record_failed_login(ip)
        await asyncio.sleep(1.0)
        return RedirectResponse(
            f"/login?error=Invalid+username+or+password",
            status_code=302,
        )

    record_successful_login(ip)
    token = create_session()
    log.info("Successful login: %s", username)
    response = RedirectResponse(next_url, status_code=302)
    response.set_cookie(
        SESSION_COOKIE, token,
        httponly=True, samesite="strict",
        secure=bool(SSL_CERTFILE),
        max_age=86_400,
    )
    return response

@router.post("/auth/logout")
async def auth_logout(request: Request):
    """Revoke session and redirect to login."""
    token = get_session_token(request)
    if token:
        revoke_session(token)
    response = RedirectResponse("/login", status_code=302)
    response.delete_cookie(SESSION_COOKIE)
    return response
