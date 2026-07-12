import logging
from fastapi import APIRouter, Request, HTTPException

from core.state import robot, broadcast, cancel_active_tasks
from core.dependencies import requires_armed

log = logging.getLogger("routers.commands")
router = APIRouter(prefix="/api/cmd")

@router.post("/stand")
@requires_armed
async def cmd_stand():
    result = await robot.cmd_stand()
    await broadcast({"type": "cmd_ack", "cmd": "stand", "result": result})
    return result

@router.post("/stop")
@requires_armed
async def cmd_stop():
    await cancel_active_tasks(reason="stop_command")
    result = await robot.cmd_stop_move()
    await broadcast({"type": "cmd_ack", "cmd": "stop", "result": result})
    return result

@router.post("/sit")
@requires_armed
async def cmd_sit():
    result = await robot.cmd_sit()
    await broadcast({"type": "cmd_ack", "cmd": "sit", "result": result})
    return result

@router.post("/balance_stand")
@requires_armed
async def cmd_balance_stand():
    result = await robot.cmd_balance_stand()
    await broadcast({"type": "cmd_ack", "cmd": "balance_stand", "result": result})
    return result

@router.post("/hello")
@requires_armed
async def cmd_hello():
    result = await robot.cmd_hello()
    await broadcast({"type": "cmd_ack", "cmd": "hello", "result": result})
    return result

@router.post("/wave")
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

@router.post("/dance")
@requires_armed
async def cmd_dance():
    result = await robot.cmd_dance()
    await broadcast({"type": "cmd_ack", "cmd": "dance", "result": result})
    return result

@router.post("/jump")
@requires_armed
async def cmd_jump():
    result = await robot.cmd_jump()
    await broadcast({"type": "cmd_ack", "cmd": "jump", "result": result})
    return result
