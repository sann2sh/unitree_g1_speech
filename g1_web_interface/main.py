"""
main.py
=======
FastAPI application for the Unitree G1 Web Control Interface.

State Machine (priority high → low):
  1. E-Stop           → LOCKED + safe stand
  2. Heartbeat lost   → LOCKED + safe stand
  3. RC override      → ignore UI action commands
  4. LOCKED           → drop all action payloads
  5. ARMED            → execute UI action commands

Safety guarantee:
  Every exception path routes to robot_manager._safe_stand() which issues
  zero-velocity commands in high-level sport mode — NEVER damp/limp mode.
"""

import asyncio
import json
import logging
import os
import re
import secrets
import subprocess
import time
from contextlib import asynccontextmanager
from enum import Enum
from typing import Optional, Set

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, Request
from starlette.middleware.base import BaseHTTPMiddleware
from fastapi.responses import HTMLResponse, RedirectResponse
from fastapi.staticfiles import StaticFiles
from fastapi.templating import Jinja2Templates

from robot_manager import RobotManager
from auth import (
    verify_credentials, create_session, validate_session,
    revoke_session, get_session_token, is_authenticated,
    purge_expired_sessions, credentials_configured, SESSION_COOKIE,
)

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("main")

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------
NETWORK_INTERFACE = os.environ.get("ROBOT_INTERFACE", "eth0")
HEARTBEAT_INTERVAL_S = 0.5          # 500 ms ping interval
HEARTBEAT_MISS_LIMIT = 3            # 3 missed → connection lost
TELEMETRY_BROADCAST_INTERVAL_S = 0.1  # 100 ms telemetry push to clients
SERVER_PORT = int(os.environ.get("SERVER_PORT", "8443"))
SSL_CERTFILE = os.environ.get("SSL_CERTFILE", "")
SSL_KEYFILE  = os.environ.get("SSL_KEYFILE",  "")

# ---------------------------------------------------------------------------
# Interface State Enum
# ---------------------------------------------------------------------------

class InterfaceState(str, Enum):
    LOCKED = "LOCKED"   # Disarmed – drops all action commands
    ARMED = "ARMED"     # Armed – routes commands to SDK


# ---------------------------------------------------------------------------
# Global Application State
# Using a mutable dict so nested async functions can read/write without
# triggering Python's "used prior to global declaration" SyntaxError.
# ---------------------------------------------------------------------------

robot: RobotManager = RobotManager(network_interface=NETWORK_INTERFACE)

# Mutable state container (avoids `global` inside nested coroutines)
_state: dict = {
    "interface_state": InterfaceState.LOCKED,
    "estop_active": False,
}

# Convenience aliases (read/write via _state dict in functions below)
def _get_iface() -> InterfaceState:
    return _state["interface_state"]

def _set_iface(s: InterfaceState) -> None:
    _state["interface_state"] = s

def _get_estop() -> bool:
    return _state["estop_active"]

def _set_estop(v: bool) -> None:
    _state["estop_active"] = v

active_ws_clients: Set[WebSocket] = set()
active_task_handles: list = []   # Track running async motion tasks

# ---------------------------------------------------------------------------
# Lifespan (startup / shutdown)
# ---------------------------------------------------------------------------

@asynccontextmanager
async def lifespan(app: FastAPI):
    """Initialise SDK on startup, issue safe stand on shutdown."""
    global robot
    loop = asyncio.get_event_loop()
    log.info("Starting RobotManager on interface: %s", NETWORK_INTERFACE)
    await robot.initialize(loop)
    log.info("Interface default state: LOCKED")

    # Periodic session cleanup every 10 minutes
    async def _session_gc():
        while True:
            await asyncio.sleep(600)
            n = purge_expired_sessions()
            if n:
                log.info("Session GC: purged %d expired session(s).", n)

    asyncio.create_task(_session_gc())

    # Warn if credentials are not configured
    if not credentials_configured():
        log.warning(
            "auth_config.json not found or empty! "
            "Run 'python3 set_password.py' to configure login credentials."
        )

    yield
    # Shutdown: issue safe stand and clean up
    log.info("Application shutting down – issuing safe stand.")
    await robot.shutdown()


# ---------------------------------------------------------------------------
# FastAPI App
# ---------------------------------------------------------------------------

app = FastAPI(title="G1 Web Control Interface", lifespan=lifespan)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
app.mount("/static", StaticFiles(directory=os.path.join(BASE_DIR, "static")), name="static")
templates = Jinja2Templates(directory=os.path.join(BASE_DIR, "templates"))

# ---------------------------------------------------------------------------
# CSRF token helpers  (double-submit cookie pattern)
# ---------------------------------------------------------------------------

_CSRF_COOKIE = "g1_csrf"

def _generate_csrf() -> str:
    return secrets.token_hex(24)

def _get_csrf(request: Request) -> str:
    return request.cookies.get(_CSRF_COOKIE, "")


# ---------------------------------------------------------------------------
# Authentication middleware
# Routes that bypass auth:  /login  /auth/*  /static/*
# ---------------------------------------------------------------------------

class AuthMiddleware(BaseHTTPMiddleware):
    _PUBLIC = ("/login", "/auth/", "/static/", "/favicon")

    async def dispatch(self, request: Request, call_next):
        path = request.url.path
        # Always allow public paths
        if any(path == p or path.startswith(p) for p in self._PUBLIC):
            return await call_next(request)

        # WebSocket handshakes are handled inside the WS endpoint itself
        if request.headers.get("upgrade", "").lower() == "websocket":
            return await call_next(request)

        # Validate session
        if not is_authenticated(request):
            login_url = f"/login?next={request.url.path}"
            return RedirectResponse(login_url, status_code=302)

        return await call_next(request)

app.add_middleware(AuthMiddleware)


# ---------------------------------------------------------------------------
# Helper: broadcast to all WebSocket clients
# ---------------------------------------------------------------------------

async def broadcast(message: dict) -> None:
    """Broadcast a JSON message to all connected WebSocket clients."""
    if not active_ws_clients:
        return
    payload = json.dumps(message)
    disconnected = set()
    for ws in active_ws_clients:
        try:
            await ws.send_text(payload)
        except Exception:
            disconnected.add(ws)
    active_ws_clients.difference_update(disconnected)


# ---------------------------------------------------------------------------
# Helper: cancel all active motion tasks
# ---------------------------------------------------------------------------

async def cancel_active_tasks(reason: str = "override") -> None:
    """Cancel all running UI-dispatched async motion tasks."""
    global active_task_handles
    if active_task_handles:
        log.warning("Cancelling %d active task(s): %s", len(active_task_handles), reason)
    for task in active_task_handles:
        if not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
    active_task_handles.clear()


# ---------------------------------------------------------------------------
# Helper: enforce LOCKED state (E-Stop / heartbeat / disconnect)
# ---------------------------------------------------------------------------

async def force_lock(reason: str = "system") -> None:
    """Force LOCKED state, cancel tasks, issue safe stand, and broadcast."""
    _set_iface(InterfaceState.LOCKED)
    await cancel_active_tasks(reason=reason)
    await robot.safe_stand_public()
    await broadcast({
        "type": "state_change",
        "state": "LOCKED",
        "reason": reason,
    })
    log.warning("System forced to LOCKED: %s", reason)


# ---------------------------------------------------------------------------
# Command dispatch guard decorator
# ---------------------------------------------------------------------------

def requires_armed(func):
    """
    Decorator for HTTP action endpoints.
    Rejects the request with 423 Locked if the interface is not ARMED.
    Also rejects if E-Stop is active or RC override is active.
    """
    import functools

    @functools.wraps(func)
    async def wrapper(*args, **kwargs):
        if _get_estop():
            log.warning("Command blocked – E-Stop is active.")
            raise HTTPException(status_code=423, detail="E-Stop active. Reset required.")
        if _get_iface() != InterfaceState.ARMED:
            log.warning("Command blocked – interface is LOCKED.")
            raise HTTPException(status_code=423, detail="Interface is LOCKED. Arm first.")
        if robot.rc_override_active:
            log.warning("Command blocked – RC override active.")
            raise HTTPException(status_code=423, detail="RC override active – physical remote has priority.")
        return await func(*args, **kwargs)

    return wrapper


# ===========================================================================
# Auth Routes  (/login  /auth/login  /auth/logout)
# ===========================================================================

@app.get("/login", response_class=HTMLResponse)
async def login_page(request: Request, next: str = "/", error: str = ""):
    """Show the login form."""
    # Already logged in? Redirect straight to dashboard
    if is_authenticated(request):
        return RedirectResponse("/", status_code=302)

    csrf = _generate_csrf()
    response = templates.TemplateResponse(
        "login.html",
        {
            "request": request,
            "error": error,
            "csrf_token": csrf,
            "prefill_username": "",
        },
    )
    response.set_cookie(
        _CSRF_COOKIE, csrf,
        httponly=True, samesite="strict", secure=bool(SSL_CERTFILE),
    )
    return response


@app.post("/auth/login")
async def auth_login(request: Request):
    """Validate credentials and issue session cookie."""
    form = await request.form()
    username: str = form.get("username", "").strip()
    password: str = form.get("password", "").strip()
    csrf_submitted: str = form.get("csrf_token", "")
    next_url: str = form.get("next", "/")
    if not next_url.startswith("/"):
        next_url = "/"

    # CSRF check
    csrf_cookie = _get_csrf(request)
    if not csrf_cookie or not secrets.compare_digest(csrf_submitted, csrf_cookie):
        log.warning("Login rejected: CSRF mismatch (user=%s)", username)
        return RedirectResponse("/login?error=Invalid+request", status_code=302)

    # Credential check
    if not verify_credentials(username, password):
        log.warning("Failed login attempt for username: %r", username)
        # Small fixed delay to slow brute-force
        await asyncio.sleep(1.0)
        return RedirectResponse(
            f"/login?error=Invalid+username+or+password",
            status_code=302,
        )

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


@app.post("/auth/logout")
async def auth_logout(request: Request):
    """Revoke session and redirect to login."""
    token = get_session_token(request)
    if token:
        revoke_session(token)
    response = RedirectResponse("/login", status_code=302)
    response.delete_cookie(SESSION_COOKIE)
    return response


# ===========================================================================
# HTTP Endpoints
# ===========================================================================

@app.get("/", response_class=HTMLResponse)
async def root(request: Request):
    """Serve the main dashboard UI."""
    return templates.TemplateResponse(
        "index.html",
        {
            "request": request,
            "initial_state": _get_iface().value,
            "sdk_mode": robot._sdk_mode,
        },
    )


@app.get("/api/status")
async def api_status():
    """Return current system status."""
    return {
        "interface_state": _get_iface().value,
        "estop_active": _get_estop(),
        "rc_override": robot.rc_override_active,
        "sdk_mode": robot._sdk_mode,
        "clients_connected": len(active_ws_clients),
        "telemetry": robot.get_telemetry(),
    }


# ---------------------------------------------------------------------------
# ARM / LOCK toggle
# ---------------------------------------------------------------------------

@app.post("/api/arm")
async def arm_interface():
    """Switch interface to ARMED state (accepts action commands)."""
    if _get_estop():
        raise HTTPException(
            status_code=423,
            detail="Cannot arm: E-Stop is active. Reset E-Stop first.",
        )

    _set_iface(InterfaceState.ARMED)
    log.info("Interface ARMED.")
    await broadcast({"type": "state_change", "state": "ARMED", "reason": "user"})
    return {"ok": True, "state": "ARMED"}


@app.post("/api/lock")
async def lock_interface():
    """Switch interface to LOCKED state (drops all action commands)."""
    _set_iface(InterfaceState.LOCKED)
    await cancel_active_tasks(reason="user_lock")
    await robot.cmd_stop_move()
    log.info("Interface LOCKED by user.")
    await broadcast({"type": "state_change", "state": "LOCKED", "reason": "user"})
    return {"ok": True, "state": "LOCKED"}


# ---------------------------------------------------------------------------
# E-Stop
# ---------------------------------------------------------------------------

@app.post("/api/estop")
async def api_estop():
    """
    SOFTWARE E-STOP (Priority 1).
    Cancels all tasks, locks interface, issues High-Level Safe Stand.
    """
    _set_estop(True)
    log.critical("!!! SOFTWARE E-STOP TRIGGERED !!!")
    await force_lock(reason="E-STOP")
    result = await robot.estop()
    await broadcast({"type": "estop", "active": True, "message": "E-STOP ACTIVE"})
    return result


@app.post("/api/estop/reset")
async def api_estop_reset():
    """Reset E-Stop (returns to LOCKED state – user must re-arm)."""
    _set_estop(False)
    log.info("E-Stop reset. Interface remains LOCKED.")
    await broadcast({"type": "estop", "active": False, "message": "E-Stop cleared. Re-arm to continue."})
    return {"ok": True, "estop_active": False, "state": "LOCKED"}


# ---------------------------------------------------------------------------
# Motion Commands
# ---------------------------------------------------------------------------

@app.post("/api/cmd/stand")
@requires_armed
async def cmd_stand():
    result = await robot.cmd_stand()
    await broadcast({"type": "cmd_ack", "cmd": "stand", "result": result})
    return result


@app.post("/api/cmd/stop")
@requires_armed
async def cmd_stop():
    await cancel_active_tasks(reason="stop_command")
    result = await robot.cmd_stop_move()
    await broadcast({"type": "cmd_ack", "cmd": "stop", "result": result})
    return result


@app.post("/api/cmd/sit")
@requires_armed
async def cmd_sit():
    result = await robot.cmd_sit()
    await broadcast({"type": "cmd_ack", "cmd": "sit", "result": result})
    return result


@app.post("/api/cmd/balance_stand")
@requires_armed
async def cmd_balance_stand():
    result = await robot.cmd_balance_stand()
    await broadcast({"type": "cmd_ack", "cmd": "balance_stand", "result": result})
    return result


@app.post("/api/cmd/move")
@requires_armed
async def cmd_move(request: Request):
    """
    Move at specified velocities.
    Body: { "vx": float, "vy": float, "vyaw": float }
    Values are sanitised to hardware-safe limits before dispatch.
    """
    try:
        body = await request.json()
        vx = float(body.get("vx", 0.0))
        vy = float(body.get("vy", 0.0))
        vyaw = float(body.get("vyaw", 0.0))
    except (ValueError, TypeError) as exc:
        raise HTTPException(status_code=400, detail=f"Invalid payload: {exc}")

    result = await robot.cmd_move(vx, vy, vyaw)
    await broadcast({"type": "cmd_ack", "cmd": "move", "result": result})
    return result


@app.post("/api/cmd/hello")
@requires_armed
async def cmd_hello():
    result = await robot.cmd_hello()
    await broadcast({"type": "cmd_ack", "cmd": "hello", "result": result})
    return result


@app.post("/api/cmd/wave")
@requires_armed
async def cmd_wave(request: Request):
    """Wave hand. Body: { "hand": "left" | "right" }"""
    try:
        body = await request.json()
        hand = str(body.get("hand", "right"))
        if hand not in ("left", "right"):
            hand = "right"
    except Exception:
        hand = "right"

    result = await robot.cmd_wave_hand(hand)
    await broadcast({"type": "cmd_ack", "cmd": "wave", "result": result})
    return result


@app.post("/api/cmd/dance")
@requires_armed
async def cmd_dance():
    result = await robot.cmd_dance()
    await broadcast({"type": "cmd_ack", "cmd": "dance", "result": result})
    return result


@app.post("/api/cmd/jump")
@requires_armed
async def cmd_jump():
    result = await robot.cmd_jump()
    await broadcast({"type": "cmd_ack", "cmd": "jump", "result": result})
    return result


# ===========================================================================
# Custom Action Sequence Endpoints  (perform_action.py integration)
# ===========================================================================

@app.get("/api/actions")
async def api_list_actions():
    """
    Return the list of available custom actions discovered from perform_action.py.
    Includes metadata (motion, audio, timing, description) for each action.
    """
    return {
        "ok": True,
        "actions": robot.custom_actions,
        "perform_running": robot.is_perform_running(),
    }


@app.post("/api/actions/reload")
async def api_reload_actions():
    """
    Re-scan perform_action.py for ACTION_SEQUENCES and refresh the server cache.
    Call this after adding a new action to perform_action.py — no restart needed.
    """
    result = robot.reload_actions()
    await broadcast({"type": "actions_reloaded", "actions": robot.custom_actions})
    return result


# Background drain task handle (one per server lifecycle)
_drain_task: asyncio.Task = None


async def _drain_and_broadcast(action_name: str) -> None:
    """
    Stream perform_action.py stdout → WebSocket 'perform_log' messages.
    Runs as a fire-and-forget background task.
    """
    async def _cb(line: str):
        await broadcast({
            "type": "perform_log",
            "action": action_name,
            "line": line,
        })

    await robot.drain_perform_output(_cb)

    # ── FIX: explicitly await process exit before reading returncode ───────────
    # asyncio subprocess: stdout EOF does NOT guarantee returncode is set.
    # Must call proc.wait() to populate returncode reliably.
    proc = robot._perform_proc
    rc: Optional[int] = None
    if proc is not None:
        try:
            rc = await asyncio.wait_for(proc.wait(), timeout=5.0)
        except asyncio.TimeoutError:
            log.warning("perform_action '%s': process did not exit within 5s.", action_name)
            rc = None
        finally:
            robot._perform_proc = None   # clear reference now we're done

    ok_flag = rc == 0 if rc is not None else False
    await broadcast({
        "type": "perform_done",
        "action": action_name,
        "exit_code": rc,
        "ok": ok_flag,
    })
    if ok_flag:
        log.info("perform_action '%s' finished successfully (exit=0).", action_name)
    else:
        log.warning("perform_action '%s' finished with exit=%s.", action_name, rc)


@app.post("/api/actions/perform/{action_name}")
@requires_armed
async def api_perform_action(action_name: str):
    """
    Launch a named action from perform_action.py.

    Guards:
      - Interface must be ARMED (enforced by @requires_armed decorator)
      - If another action is already running, it is cancelled first
      - Any subprocess error triggers safe stand automatically

    The action runs asynchronously; stdout is forwarded to all connected
    WebSocket clients as 'perform_log' messages in real time.
    """
    global _drain_task

    # Validate action name against known list (prevents path injection)
    if action_name not in robot.custom_actions:
        raise HTTPException(
            status_code=404,
            detail=f"Unknown action '{action_name}'. "
                   f"Available: {list(robot.custom_actions.keys())}",
        )

    result = await robot.cmd_perform_action(action_name)

    if result.get("ok"):
        # Cancel any stale drain task
        if _drain_task and not _drain_task.done():
            _drain_task.cancel()
        # Start draining subprocess output → WebSocket
        _drain_task = asyncio.create_task(_drain_and_broadcast(action_name))

        log.info("perform_action '%s' started (PID %s).", action_name, result.get("pid"))
        await broadcast({
            "type": "perform_start",
            "action": action_name,
            "description": result.get("description", ""),
            "pid": result.get("pid"),
        })

    return result


@app.post("/api/cmd/speech_sync_silence")
@requires_armed
async def api_speech_sync_silence(request: Request):
    """
    Launch the speech sync silence detection script.
    Body: { "wav_file": "R1.wav" }
    """
    global _drain_task

    try:
        body = await request.json()
        wav_file = str(body.get("wav_file", "R1.wav"))
    except Exception:
        wav_file = "R1.wav"

    result = await robot.cmd_speech_sync_silence(wav_file)

    if result.get("ok"):
        if _drain_task and not _drain_task.done():
            _drain_task.cancel()
        
        _drain_task = asyncio.create_task(_drain_and_broadcast("speech_sync_silence"))

        log.info("speech_sync_silence started (PID %s).", result.get("pid"))
        await broadcast({
            "type": "perform_start",
            "action": "speech_sync_silence",
            "description": result.get("description", ""),
            "pid": result.get("pid"),
        })

    return result

@app.post("/api/cmd/speech_sync")
@requires_armed
async def api_speech_sync(request: Request):
    """
    Launch the speech sync script.
    Body: { "wav_file": "new.wav" }
    """
    global _drain_task

    try:
        body = await request.json()
        wav_file = str(body.get("wav_file", "new.wav"))
    except Exception:
        wav_file = "new.wav"

    result = await robot.cmd_speech_sync(wav_file)

    if result.get("ok"):
        if _drain_task and not _drain_task.done():
            _drain_task.cancel()
        
        _drain_task = asyncio.create_task(_drain_and_broadcast("speech_sync"))

        log.info("speech_sync started (PID %s).", result.get("pid"))
        await broadcast({
            "type": "perform_start",
            "action": "speech_sync",
            "description": result.get("description", ""),
            "pid": result.get("pid"),
        })

    return result


@app.post("/api/actions/stop")
@requires_armed
async def api_stop_perform():
    """
    Immediately kill any running perform_action subprocess.
    Issues High-Level Safe Stand after termination (never damp mode).
    """
    global _drain_task
    if _drain_task and not _drain_task.done():
        _drain_task.cancel()
    result = await robot.cmd_stop_perform()
    await broadcast({"type": "perform_stopped", "message": result.get("message", "")})
    return result


@app.get("/api/actions/status")
async def api_perform_status():
    """Poll the current perform_action subprocess state."""
    return {
        "running": robot.is_perform_running(),
        "pid": robot._perform_proc.pid if robot.is_perform_running() else None,
    }


# ===========================================================================
# Volume Control Endpoints (JBL Flip 7 / PulseAudio)
# ===========================================================================

# The exact PulseAudio sink name for the JBL speaker.
# Falls back to the PulseAudio default sink if the JBL is not plugged in.
JBL_SINK = "alsa_output.usb-Harman_JBL_Flip_7_RS0290-HP0400562-01.analog-stereo"


def _get_jbl_sink() -> str:
    """Return the JBL sink name if it exists, else the default sink."""
    try:
        result = subprocess.run(
            ["pactl", "list", "sinks", "short"],
            capture_output=True, text=True, timeout=3
        )
        for line in result.stdout.splitlines():
            if "JBL" in line or "Harman" in line or JBL_SINK.split(".")[1] in line:
                return line.split()[1]
    except Exception:
        pass
    return "@DEFAULT_SINK@"


def _read_volume() -> int:
    """Return the current JBL volume as an integer 0-100."""
    sink = _get_jbl_sink()
    
    # Try the newer 'get-sink-volume' first, which works directly with @DEFAULT_SINK@
    try:
        result = subprocess.run(
            ["pactl", "get-sink-volume", sink],
            capture_output=True, text=True, timeout=3
        )
        if result.returncode == 0:
            match = re.search(r'(\d+)%', result.stdout)
            if match:
                return int(match.group(1))
    except Exception:
        pass

    # Fallback to the older 'list sinks' approach if needed
    try:
        result = subprocess.run(
            ["pactl", "list", "sinks"],
            capture_output=True, text=True, timeout=3
        )
        lines = result.stdout.splitlines()
        
        # If sink is @DEFAULT_SINK@, we need to find the default sink name first
        if sink == "@DEFAULT_SINK@":
            info_result = subprocess.run(["pactl", "info"], capture_output=True, text=True, timeout=3)
            match = re.search(r'Default Sink:\s+(.*)', info_result.stdout)
            if match:
                sink = match.group(1).strip()
                
        in_target = False
        for line in lines:
            if f"Name: {sink}" in line:
                in_target = True
            if in_target and "Volume:" in line and "%" in line:
                match = re.search(r'(\d+)%', line)
                if match:
                    return int(match.group(1))
    except Exception:
        pass
    return -1


@app.get("/api/volume")
async def api_get_volume():
    """Return the current JBL speaker volume (0-100)."""
    vol = await asyncio.to_thread(_read_volume)
    sink = await asyncio.to_thread(_get_jbl_sink)
    return {"ok": True, "volume": vol, "sink": sink}


@app.post("/api/volume")
async def api_set_volume(request: Request):
    """
    Set the JBL speaker volume.
    Body: { "volume": 0-100 }
    Volume persists at the OS (PulseAudio) level until changed again.
    """
    try:
        body = await request.json()
        vol = int(body.get("volume", 80))
    except (ValueError, TypeError) as exc:
        raise HTTPException(status_code=400, detail=f"Invalid payload: {exc}")

    vol = max(0, min(100, vol))  # clamp to 0-100

    sink = await asyncio.to_thread(_get_jbl_sink)

    def _set():
        try:
            subprocess.run(
                ["pactl", "set-sink-volume", sink, f"{vol}%"],
                capture_output=True, text=True, timeout=3, check=True
            )
            return True
        except subprocess.CalledProcessError as e:
            log.error("pactl set-sink-volume failed: %s", e.stderr)
            return False
        except Exception as e:
            log.error("Volume set error: %s", e)
            return False

    ok = await asyncio.to_thread(_set)
    if not ok:
        raise HTTPException(status_code=500, detail="Failed to set volume via pactl.")

    log.info("JBL volume set to %d%% (sink: %s)", vol, sink)
    await broadcast({"type": "volume_changed", "volume": vol, "sink": sink})
    return {"ok": True, "volume": vol, "sink": sink}


# ===========================================================================
# WebSocket endpoint – heartbeat + telemetry broadcast
# ===========================================================================

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    """
    Persistent WebSocket connection.

    Auth: Session cookie must be present and valid at handshake time.
    If the session is missing or expired the connection is rejected with 403.

    Protocol:
      Client → Server: { "type": "ping" }
      Server → Client: { "type": "pong" } | telemetry | state_change | cmd_ack
    """
    # ── Auth check at handshake ───────────────────────────────────────
    token = ws.cookies.get(SESSION_COOKIE)
    if not token or not validate_session(token):
        log.warning("WebSocket rejected: missing or invalid session cookie.")
        await ws.close(code=4401)
        return

    await ws.accept()
    active_ws_clients.add(ws)
    log.info("WebSocket client connected. Total: %d", len(active_ws_clients))

    missed_pings = 0
    last_ping_time = time.monotonic()

    # Send initial state snapshot
    await ws.send_text(json.dumps({
        "type": "init",
        "state": _get_iface().value,
        "estop_active": _get_estop(),
        "sdk_mode": robot._sdk_mode,
    }))

    async def heartbeat_monitor():
        """Background coroutine: checks ping receipt every 500 ms."""
        nonlocal missed_pings, last_ping_time
        while True:
            await asyncio.sleep(HEARTBEAT_INTERVAL_S)
            elapsed = time.monotonic() - last_ping_time
            if elapsed > HEARTBEAT_INTERVAL_S * 1.5:
                missed_pings += 1
                log.warning(
                    "Heartbeat miss #%d (%.1f s since last ping).",
                    missed_pings, elapsed,
                )
                if missed_pings >= HEARTBEAT_MISS_LIMIT:
                    log.error(
                        "Heartbeat timeout – %d consecutive misses. Forcing LOCKED + safe stand.",
                        missed_pings,
                    )
                    await force_lock(reason="heartbeat_timeout")
                    # Don't close socket – client will reconnect; reset counter
                    missed_pings = 0
            else:
                missed_pings = 0

    async def telemetry_pusher():
        """Push telemetry to this specific client at 10 Hz."""
        while True:
            await asyncio.sleep(TELEMETRY_BROADCAST_INTERVAL_S)
            try:
                telem = robot.get_telemetry()
                await ws.send_text(json.dumps({
                    "type": "telemetry",
                    "data": telem,
                    "interface_state": _get_iface().value,
                    "estop_active": _get_estop(),
                }))
            except Exception:
                break  # Client disconnected

    heartbeat_task = asyncio.create_task(heartbeat_monitor())
    telemetry_task = asyncio.create_task(telemetry_pusher())

    try:
        while True:
            data = await ws.receive_text()
            try:
                msg = json.loads(data)
            except json.JSONDecodeError:
                log.warning("Invalid JSON from WebSocket client: %r", data)
                continue

            msg_type = msg.get("type", "")

            if msg_type == "ping":
                last_ping_time = time.monotonic()
                missed_pings = 0
                await ws.send_text(json.dumps({"type": "pong", "ts": time.time()}))

            elif msg_type == "estop":
                # Accept E-Stop via WebSocket as well (highest priority)
                _set_estop(True)
                await force_lock(reason="E-STOP via WebSocket")
                await robot.estop()
                await broadcast({"type": "estop", "active": True, "message": "E-STOP ACTIVE"})

            elif msg_type == "arm":
                if not _get_estop():
                    _set_iface(InterfaceState.ARMED)
                    await broadcast({"type": "state_change", "state": "ARMED", "reason": "user_ws"})

            elif msg_type == "lock":
                _set_iface(InterfaceState.LOCKED)
                await cancel_active_tasks("user_lock_ws")
                await robot.cmd_stop_move()
                await broadcast({"type": "state_change", "state": "LOCKED", "reason": "user_ws"})

            elif msg_type == "cmd":
                # All commands via WS also pass through the guard
                estop_now = _get_estop()
                iface_now = _get_iface()
                if estop_now or iface_now != InterfaceState.ARMED or robot.rc_override_active:
                    await ws.send_text(json.dumps({
                        "type": "cmd_rejected",
                        "reason": "estop_active" if estop_now
                                  else ("rc_override" if robot.rc_override_active else "locked"),
                    }))
                    log.warning(
                        "WS cmd '%s' rejected – state=%s estop=%s rc=%s",
                        msg.get("cmd"), iface_now.value, estop_now, robot.rc_override_active,
                    )
                else:
                    # Dispatch command
                    cmd = msg.get("cmd", "")
                    await _dispatch_ws_cmd(ws, cmd, msg)

            elif msg_type == "perform":
                # Launch a custom action sequence via WebSocket
                estop_now = _get_estop()
                iface_now = _get_iface()
                if estop_now or iface_now != InterfaceState.ARMED:
                    await ws.send_text(json.dumps({
                        "type": "cmd_rejected",
                        "reason": "estop_active" if estop_now else "locked",
                    }))
                else:
                    action_name = msg.get("action", "")
                    await _dispatch_ws_cmd(ws, "perform", {"action": action_name})

            elif msg_type == "stop_perform":
                # Kill the running perform_action subprocess
                result = await robot.cmd_stop_perform()
                await ws.send_text(json.dumps({"type": "perform_stopped", "result": result}))

            elif msg_type == "reload_actions":
                # Re-scan ACTION_SEQUENCES from perform_action.py
                result = robot.reload_actions()
                await ws.send_text(json.dumps({"type": "actions_reloaded", "actions": robot.custom_actions}))

    except WebSocketDisconnect:
        log.warning("WebSocket client disconnected.")
        active_ws_clients.discard(ws)
        if not active_ws_clients:
            log.warning("All clients disconnected – enforcing safe stand.")
            await force_lock(reason="all_clients_disconnected")

    except Exception as exc:
        log.error("WebSocket error: %s – forcing safe stand.", exc)
        active_ws_clients.discard(ws)
        await force_lock(reason=f"ws_error:{exc}")

    finally:
        heartbeat_task.cancel()
        telemetry_task.cancel()
        try:
            await heartbeat_task
        except asyncio.CancelledError:
            pass
        try:
            await telemetry_task
        except asyncio.CancelledError:
            pass


async def _dispatch_ws_cmd(ws: WebSocket, cmd: str, msg: dict) -> None:
    """Route a WebSocket command message to the appropriate robot manager call."""
    result = {"ok": False, "error": "unknown_cmd"}

    try:
        if cmd == "stand":
            result = await robot.cmd_stand()
        elif cmd == "stop":
            await cancel_active_tasks("ws_stop")
            result = await robot.cmd_stop_move()
        elif cmd == "sit":
            result = await robot.cmd_sit()
        elif cmd == "balance_stand":
            result = await robot.cmd_balance_stand()
        elif cmd == "move":
            vx = float(msg.get("vx", 0.0))
            vy = float(msg.get("vy", 0.0))
            vyaw = float(msg.get("vyaw", 0.0))
            result = await robot.cmd_move(vx, vy, vyaw)
        elif cmd == "hello":
            result = await robot.cmd_hello()
        elif cmd == "wave":
            hand = str(msg.get("hand", "right"))
            result = await robot.cmd_wave_hand(hand)
        elif cmd == "dance":
            result = await robot.cmd_dance()
        elif cmd == "jump":
            result = await robot.cmd_jump()
        elif cmd == "perform":
            # Custom action sequence from perform_action.py
            global _drain_task
            action_name = msg.get("action", "")
            if action_name not in robot.custom_actions:
                result = {"ok": False, "error": f"Unknown action: {action_name}"}
            else:
                result = await robot.cmd_perform_action(action_name)
                if result.get("ok"):
                    if _drain_task and not _drain_task.done():
                        _drain_task.cancel()
                    _drain_task = asyncio.create_task(_drain_and_broadcast(action_name))
                    await broadcast({
                        "type": "perform_start",
                        "action": action_name,
                        "description": result.get("description", ""),
                        "pid": result.get("pid"),
                    })
        else:
            log.warning("Unknown WS command: %s", cmd)
    except Exception as exc:
        log.error("WS command dispatch error (%s): %s", cmd, exc)
        result = {"ok": False, "error": str(exc)}
        # Every exception path → safe stand
        await robot.safe_stand_public()

    await ws.send_text(json.dumps({"type": "cmd_ack", "cmd": cmd, "result": result}))


# ===========================================================================
# Entry point
# ===========================================================================

if __name__ == "__main__":
    ssl_kwargs = {}
    if SSL_CERTFILE and SSL_KEYFILE:
        ssl_kwargs = {
            "ssl_certfile": SSL_CERTFILE,
            "ssl_keyfile":  SSL_KEYFILE,
        }
        log.info("Starting with TLS on port %d (cert: %s)", SERVER_PORT, SSL_CERTFILE)
    else:
        log.warning(
            "Starting WITHOUT TLS on port %d. "
            "Set SSL_CERTFILE + SSL_KEYFILE env vars to enable HTTPS.",
            SERVER_PORT,
        )

    uvicorn.run(
        "main:app",
        host="0.0.0.0",
        port=SERVER_PORT,
        reload=False,
        log_level="info",
        **ssl_kwargs,
    )
