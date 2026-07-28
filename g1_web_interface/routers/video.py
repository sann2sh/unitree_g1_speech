"""
routers/video.py — Video-sync trigger for speech + gesture playback
=====================================================================
The video file lives on the viewer's own device (loaded via a local file
picker in the browser) — nothing is streamed from the robot. This module
only broadcasts a single "play" signal over its own WebSocket the instant
the speech-sync script's audio starts, so the browser-local video, the
JBL speaker audio, and the arm gestures all start together.

Kept fully separate from routers/websocket.py's /ws:
  - /ws/video has no heartbeat/force_lock coupling to robot state.
  - POST /api/video/trigger is called by the standalone speech-sync
    script (no session cookie), so it is exempted from AuthMiddleware
    in main.py. It can only broadcast a "play" event — no robot-control
    capability — so this is low-risk on the trusted LAN.
"""

import logging
import subprocess
import os
from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from pydantic import BaseModel

from auth import validate_session, SESSION_COOKIE
from core.state import video_ws_clients, broadcast_video

log = logging.getLogger("routers.video")
router = APIRouter()

active_script = None

class CommandReq(BaseModel):
    command: str


@router.websocket("/ws/video")
async def video_ws(ws: WebSocket):
    """Browser-side video player connects here and waits for a 'play' trigger."""
    token = ws.cookies.get(SESSION_COOKIE)
    await ws.accept()

    if not token or not validate_session(token):
        await ws.close(code=4401)
        log.warning("Video WebSocket rejected: missing or invalid session cookie.")
        return

    video_ws_clients.add(ws)
    log.info("Video WebSocket client connected. Total: %d", len(video_ws_clients))

    try:
        while True:
            await ws.receive_text()  # no client->server protocol; just keep the connection open
    except WebSocketDisconnect:
        log.info("Video WebSocket client disconnected.")
    except Exception as exc:
        log.error("Video WS error: %s", exc)
    finally:
        video_ws_clients.discard(ws)


@router.post("/api/video/trigger")
async def video_trigger():
    """Called by the speech-sync script the instant audio playback starts."""
    await broadcast_video({"type": "play"})
    log.info("Video trigger broadcast to %d client(s).", len(video_ws_clients))
    return {"ok": True, "clients": len(video_ws_clients)}

@router.post("/api/script/start")
async def start_script():
    """Spawns the MuJoCo sync script in the background."""
    global active_script
    if active_script and active_script.poll() is None:
        return {"error": "Script is already running."}
        
    import sys
    cwd = "/home/unitree/unitree_sdk2_python/example/g1/low_level"
    cmd = [
        sys.executable, 
        "g1_speech_sync_recorded.py", 
        "robot_audio/new.wav"
    ]
    
    try:
        active_script = subprocess.Popen(
            cmd, 
            cwd=cwd, 
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL, 
            text=True
        )
        log.info("Started sync script subprocess (PID %d).", active_script.pid)
        return {"ok": True, "pid": active_script.pid}
    except Exception as e:
        log.error("Failed to start script: %s", e)
        return {"error": str(e)}

@router.post("/api/script/command")
async def send_command(req: CommandReq):
    """Sends a terminal command (e.g., 'pause', 'play', 'ff 5') to the running script."""
    global active_script
    if not active_script or active_script.poll() is not None:
        return {"error": "Script is not running."}
        
    try:
        active_script.stdin.write(req.command + "\n")
        active_script.stdin.flush()
        log.info("Sent command to script: %s", req.command)
        return {"ok": True, "command": req.command}
    except Exception as e:
        log.error("Failed to send command: %s", e)
        return {"error": str(e)}

@router.post("/api/script/terminate")
async def terminate_script():
    """Forcefully terminates the running script."""
    global active_script
    if not active_script or active_script.poll() is not None:
        return {"ok": True, "msg": "Script was not running."}
        
    try:
        active_script.terminate()
        active_script.wait(timeout=2)
        log.info("Terminated sync script subprocess.")
        return {"ok": True}
    except Exception as e:
        try:
            active_script.kill()
        except:
            pass
        log.error("Failed to terminate script: %s", e)
        return {"error": str(e)}
