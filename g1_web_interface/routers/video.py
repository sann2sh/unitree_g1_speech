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
from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from auth import validate_session, SESSION_COOKIE
from core.state import video_ws_clients, broadcast_video

log = logging.getLogger("routers.video")
router = APIRouter()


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
