import asyncio
import logging
import os
from contextlib import asynccontextmanager

import uvicorn
from fastapi import FastAPI, Request
from fastapi.staticfiles import StaticFiles
from fastapi.responses import RedirectResponse
from starlette.middleware.base import BaseHTTPMiddleware

from core.config import NETWORK_INTERFACE, SERVER_PORT, SSL_CERTFILE, SSL_KEYFILE
from core.state import robot
from auth import purge_expired_sessions, purge_stale_login_attempts, credentials_configured, is_authenticated

from routers import auth, system, commands, websocket, terminal, video

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("main")

@asynccontextmanager
async def lifespan(app: FastAPI):
    """Initialise SDK on startup, issue safe stand on shutdown."""
    loop = asyncio.get_event_loop()
    log.info("Starting RobotManager on interface: %s", NETWORK_INTERFACE)
    await robot.initialize(loop)
    log.info("Interface default state: LOCKED")

    async def _session_gc():
        while True:
            await asyncio.sleep(600)
            n = purge_expired_sessions()
            if n:
                log.info("Session GC: purged %d expired session(s).", n)
            purge_stale_login_attempts()

    asyncio.create_task(_session_gc())

    if not credentials_configured():
        log.warning(
            "auth_config.json not found or empty! "
            "Run 'python3 set_password.py' to configure login credentials."
        )

    yield
    log.info("Application shutting down – issuing safe stand.")
    await robot.shutdown()


app = FastAPI(title="G1 Web Control Interface", lifespan=lifespan)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
app.mount("/static", StaticFiles(directory=os.path.join(BASE_DIR, "static")), name="static")

class SecurityHeadersMiddleware(BaseHTTPMiddleware):
    """Adds standard security headers to every response."""

    _CSP = (
        "default-src 'self'; "
        "script-src 'self' 'unsafe-inline'; "
        "style-src 'self' 'unsafe-inline' https://fonts.googleapis.com; "
        "font-src 'self' https://fonts.gstatic.com; "
        "img-src 'self' data: blob:; "
        "media-src 'self' blob:; "
        "connect-src 'self' ws: wss:; "
        "frame-ancestors 'none'; "
        "base-uri 'self'; "
        "form-action 'self'"
    )

    async def dispatch(self, request: Request, call_next):
        response = await call_next(request)
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["X-Frame-Options"] = "DENY"
        response.headers["Referrer-Policy"] = "no-referrer"
        response.headers["Content-Security-Policy"] = self._CSP
        response.headers["Permissions-Policy"] = "camera=(), microphone=(), geolocation=()"
        return response


class AuthMiddleware(BaseHTTPMiddleware):
    _PUBLIC = ("/login", "/auth/", "/static/", "/favicon", "/api/video/trigger", "/api/script/start", "/api/script/command", "/api/script/terminate")

    async def dispatch(self, request: Request, call_next):
        path = request.url.path
        if any(path == p or path.startswith(p) for p in self._PUBLIC):
            return await call_next(request)
        if request.headers.get("upgrade", "").lower() == "websocket":
            return await call_next(request)
        if not is_authenticated(request):
            login_url = f"/login?next={request.url.path}"
            return RedirectResponse(login_url, status_code=302)
        return await call_next(request)

app.add_middleware(AuthMiddleware)
app.add_middleware(SecurityHeadersMiddleware)

app.include_router(auth.router)
app.include_router(system.router)
app.include_router(commands.router)
app.include_router(websocket.router)
app.include_router(terminal.router)
app.include_router(video.router)

if __name__ == "__main__":
    ssl_kwargs = {}
    if SSL_CERTFILE and SSL_KEYFILE:
        ssl_kwargs = {"ssl_certfile": SSL_CERTFILE, "ssl_keyfile": SSL_KEYFILE}
        log.info("Starting with TLS on port %d (cert: %s)", SERVER_PORT, SSL_CERTFILE)
    else:
        log.warning("Starting WITHOUT TLS on port %d.", SERVER_PORT)

    uvicorn.run("main:app", host="0.0.0.0", port=SERVER_PORT, reload=False, log_level="info", **ssl_kwargs)
