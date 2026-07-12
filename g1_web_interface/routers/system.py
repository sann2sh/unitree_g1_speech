import logging
from fastapi import APIRouter, Request, HTTPException
from fastapi.responses import HTMLResponse

from core.state import (
    robot, get_iface, set_iface, get_estop, set_estop, 
    InterfaceState, broadcast, force_lock, active_ws_clients, cancel_active_tasks
)
from core.templates import templates

log = logging.getLogger("routers.system")
router = APIRouter()

@router.get("/", response_class=HTMLResponse)
async def root(request: Request):
    """Serve the main dashboard UI."""
    return templates.TemplateResponse(
        request=request,
        name="index.html",
        context={
            "request": request,
            "initial_state": get_iface().value,
            "sdk_mode": robot._sdk_mode,
        },
    )

@router.get("/terminal", response_class=HTMLResponse)
async def terminal_page(request: Request):
    """Serve the web terminal UI."""
    return templates.TemplateResponse(
        request=request,
        name="terminal.html",
        context={
            "request": request,
            "initial_state": get_iface().value,
        },
    )

@router.get("/video", response_class=HTMLResponse)
async def video_page(request: Request):
    """Serve the video-sync player UI."""
    return templates.TemplateResponse(
        request=request,
        name="video.html",
        context={
            "request": request,
            "initial_state": get_iface().value,
        },
    )

@router.get("/api/status")
async def api_status():
    """Return current system status."""
    return {
        "interface_state": get_iface().value,
        "estop_active": get_estop(),
        "rc_override": robot.rc_override_active,
        "sdk_mode": robot._sdk_mode,
        "clients_connected": len(active_ws_clients),
        "telemetry": robot.get_telemetry(),
    }

@router.post("/api/arm")
async def arm_interface():
    """Switch interface to ARMED state (accepts action commands)."""
    if get_estop():
        raise HTTPException(
            status_code=423,
            detail="Cannot arm: E-Stop is active. Reset E-Stop first.",
        )

    set_iface(InterfaceState.ARMED)
    log.info("Interface ARMED.")
    await broadcast({"type": "state_change", "state": "ARMED", "reason": "user"})
    return {"ok": True, "state": "ARMED"}

@router.post("/api/lock")
async def lock_interface():
    """Switch interface to LOCKED state (drops all action commands)."""
    set_iface(InterfaceState.LOCKED)
    await cancel_active_tasks(reason="user_lock")
    await robot.cmd_stop_move()
    log.info("Interface LOCKED by user.")
    await broadcast({"type": "state_change", "state": "LOCKED", "reason": "user"})
    return {"ok": True, "state": "LOCKED"}

@router.post("/api/estop")
async def api_estop():
    """
    SOFTWARE E-STOP (Priority 1).
    Cancels all tasks, locks interface, issues High-Level Safe Stand.
    """
    set_estop(True)
    log.critical("!!! SOFTWARE E-STOP TRIGGERED !!!")
    await force_lock(reason="E-STOP")
    result = await robot.estop()
    await broadcast({"type": "estop", "active": True, "message": "E-STOP ACTIVE"})
    return result

@router.post("/api/estop/reset")
async def api_estop_reset():
    """Reset E-Stop (returns to LOCKED state – user must re-arm)."""
    set_estop(False)
    log.info("E-Stop reset. Interface remains LOCKED.")
    await broadcast({"type": "estop", "active": False, "message": "E-Stop cleared. Re-arm to continue."})
    return {"ok": True, "estop_active": False, "state": "LOCKED"}
