import asyncio
import json
import logging
from enum import Enum
from typing import Set

from fastapi import WebSocket
from robot_manager import RobotManager
from core.config import NETWORK_INTERFACE

log = logging.getLogger("state")

class InterfaceState(str, Enum):
    LOCKED = "LOCKED"   # Disarmed – drops all action commands
    ARMED = "ARMED"     # Armed – routes commands to SDK

# Global RobotManager instance
robot: RobotManager = RobotManager(network_interface=NETWORK_INTERFACE)

# Mutable state container (avoids `global` inside nested coroutines)
_state: dict = {
    "interface_state": InterfaceState.LOCKED,
    "estop_active": False,
}

# Convenience aliases
def get_iface() -> InterfaceState:
    return _state["interface_state"]

def set_iface(s: InterfaceState) -> None:
    _state["interface_state"] = s

def get_estop() -> bool:
    return _state["estop_active"]

def set_estop(v: bool) -> None:
    _state["estop_active"] = v

# WebSocket clients and async tasks
active_ws_clients: Set[WebSocket] = set()
active_task_handles: list = []

# Video-sync clients — kept separate from active_ws_clients so a video-only tab
# never participates in the robot-control heartbeat/force_lock logic on /ws.
video_ws_clients: Set[WebSocket] = set()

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

async def broadcast_video(message: dict) -> None:
    """Broadcast a JSON message to all connected video-sync WebSocket clients."""
    if not video_ws_clients:
        return
    payload = json.dumps(message)
    disconnected = set()
    for ws in video_ws_clients:
        try:
            await ws.send_text(payload)
        except Exception:
            disconnected.add(ws)
    video_ws_clients.difference_update(disconnected)

async def cancel_active_tasks(reason: str = "override") -> None:
    """Cancel all running UI-dispatched async motion tasks."""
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

async def force_lock(reason: str = "system") -> None:
    """Force LOCKED state, cancel tasks, issue safe stand, and broadcast."""
    set_iface(InterfaceState.LOCKED)
    await cancel_active_tasks(reason=reason)
    await robot.safe_stand_public()
    await broadcast({
        "type": "state_change",
        "state": "LOCKED",
        "reason": reason,
    })
    log.warning("System forced to LOCKED: %s", reason)
