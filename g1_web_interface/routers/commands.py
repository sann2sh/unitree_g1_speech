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

@router.post("/arm_action")
@requires_armed
async def cmd_arm_action(request: Request):
    """Execute a predefined G1 arm action. Body: { "action": "action name" }"""
    try:
        body = await request.json()
        action_name = str(body.get("action", ""))
    except Exception:
        raise HTTPException(status_code=400, detail="Invalid JSON body")

    if not action_name:
        raise HTTPException(status_code=400, detail="Missing 'action' field")

    result = await robot.cmd_arm_action(action_name)
    await broadcast({"type": "cmd_ack", "cmd": "arm_action", "action": action_name, "result": result})
    return result
