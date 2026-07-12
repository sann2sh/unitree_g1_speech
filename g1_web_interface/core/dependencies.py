import functools
import logging
from fastapi import HTTPException
from core.state import get_estop, get_iface, InterfaceState, robot

log = logging.getLogger("dependencies")

def requires_armed(func):
    """
    Decorator for HTTP action endpoints.
    Rejects the request with 423 Locked if the interface is not ARMED.
    Also rejects if E-Stop is active or RC override is active.
    """
    @functools.wraps(func)
    async def wrapper(*args, **kwargs):
        if get_estop():
            log.warning("Command blocked – E-Stop is active.")
            raise HTTPException(status_code=423, detail="E-Stop active. Reset required.")
        if get_iface() != InterfaceState.ARMED:
            log.warning("Command blocked – interface is LOCKED.")
            raise HTTPException(status_code=423, detail="Interface is LOCKED. Arm first.")
        if robot.rc_override_active:
            log.warning("Command blocked – RC override active.")
            raise HTTPException(status_code=423, detail="RC override active – physical remote has priority.")
        return await func(*args, **kwargs)

    return wrapper
