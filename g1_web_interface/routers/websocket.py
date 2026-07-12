import asyncio
import json
import logging
import time
from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from auth import validate_session, SESSION_COOKIE
from core.state import (
    robot, get_iface, set_iface, get_estop, set_estop,
    InterfaceState, active_ws_clients, broadcast, force_lock, cancel_active_tasks
)
from core.config import HEARTBEAT_INTERVAL_S, HEARTBEAT_MISS_LIMIT, TELEMETRY_BROADCAST_INTERVAL_S

log = logging.getLogger("routers.websocket")
router = APIRouter()

@router.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    """Persistent WebSocket connection."""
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
        "state": get_iface().value,
        "estop_active": get_estop(),
        "sdk_mode": robot._sdk_mode,
    }))

    async def heartbeat_monitor():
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
                    log.error("Heartbeat timeout – forcing LOCKED + safe stand.")
                    await force_lock(reason="heartbeat_timeout")
                    missed_pings = 0
            else:
                missed_pings = 0

    async def telemetry_pusher():
        while True:
            await asyncio.sleep(TELEMETRY_BROADCAST_INTERVAL_S)
            try:
                telem = robot.get_telemetry()
                await ws.send_text(json.dumps({
                    "type": "telemetry",
                    "data": telem,
                    "interface_state": get_iface().value,
                    "estop_active": get_estop(),
                }))
            except Exception:
                break

    heartbeat_task = asyncio.create_task(heartbeat_monitor())
    telemetry_task = asyncio.create_task(telemetry_pusher())

    try:
        while True:
            data = await ws.receive_text()
            try:
                msg = json.loads(data)
            except json.JSONDecodeError:
                continue

            msg_type = msg.get("type", "")

            if msg_type == "ping":
                last_ping_time = time.monotonic()
                missed_pings = 0
                await ws.send_text(json.dumps({"type": "pong", "ts": time.time()}))

            elif msg_type == "estop":
                set_estop(True)
                await force_lock(reason="E-STOP via WebSocket")
                await robot.estop()
                await broadcast({"type": "estop", "active": True, "message": "E-STOP ACTIVE"})

            elif msg_type == "arm":
                if not get_estop():
                    set_iface(InterfaceState.ARMED)
                    await broadcast({"type": "state_change", "state": "ARMED", "reason": "user_ws"})

            elif msg_type == "lock":
                set_iface(InterfaceState.LOCKED)
                await cancel_active_tasks("user_lock_ws")
                await robot.cmd_stop_move()
                await broadcast({"type": "state_change", "state": "LOCKED", "reason": "user_ws"})

            elif msg_type == "cmd":
                estop_now = get_estop()
                iface_now = get_iface()
                if estop_now or iface_now != InterfaceState.ARMED or robot.rc_override_active:
                    await ws.send_text(json.dumps({
                        "type": "cmd_rejected",
                        "reason": "estop_active" if estop_now else ("rc_override" if robot.rc_override_active else "locked"),
                    }))
                else:
                    cmd = msg.get("cmd", "")
                    await _dispatch_ws_cmd(ws, cmd, msg)

    except WebSocketDisconnect:
        log.warning("WebSocket client disconnected.")
        active_ws_clients.discard(ws)
        if not active_ws_clients:
            await force_lock(reason="all_clients_disconnected")

    except Exception as exc:
        log.error("WebSocket error: %s", exc)
        active_ws_clients.discard(ws)
        await force_lock(reason=f"ws_error:{exc}")

    finally:
        heartbeat_task.cancel()
        telemetry_task.cancel()

async def _dispatch_ws_cmd(ws: WebSocket, cmd: str, msg: dict) -> None:
    result = {"ok": False, "error": "unknown_cmd"}
    try:
        if cmd == "stand": result = await robot.cmd_stand()
        elif cmd == "stop":
            await cancel_active_tasks("ws_stop")
            result = await robot.cmd_stop_move()
        elif cmd == "sit": result = await robot.cmd_sit()
        elif cmd == "balance_stand": result = await robot.cmd_balance_stand()

        elif cmd == "hello": result = await robot.cmd_hello()
        elif cmd == "wave": result = await robot.cmd_wave_hand(str(msg.get("hand", "right")))
        elif cmd == "dance": result = await robot.cmd_dance()
        elif cmd == "jump": result = await robot.cmd_jump()
    except Exception as exc:
        log.error("WS command dispatch error: %s", exc)
        result = {"ok": False, "error": str(exc)}
        await robot.safe_stand_public()

    await ws.send_text(json.dumps({"type": "cmd_ack", "cmd": cmd, "result": result}))
