"""
routers/terminal.py — Web-based PTY terminal via WebSocket
==========================================================
Spawns a real bash shell via pty.openpty() + subprocess.Popen,
streams output to the browser over binary WebSocket frames,
and writes incoming keystrokes into the shell's stdin.

Security:
  - Session-cookie auth required on WebSocket connect (reject before accept)
  - Max concurrent terminal sessions capped at MAX_SESSIONS
  - Child process killed + fds closed on disconnect

Resize:
  - Client sends JSON text frame: {"type":"resize","cols":80,"rows":24}
  - Backend adjusts PTY window size via TIOCSWINSZ ioctl
"""

import asyncio
import fcntl
import json
import logging
import os
import pty
import signal
import struct
import subprocess
import termios

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from auth import validate_session

log = logging.getLogger("routers.terminal")
router = APIRouter()

MAX_SESSIONS = 2
_active_sessions: list = []  # list of {"ws": ws, "proc": proc, "master_fd": fd}


def _cleanup_session(session: dict) -> None:
    """Kill child process and close master fd. Safe to call multiple times."""
    proc = session.get("proc")
    master_fd = session.get("master_fd")

    if proc and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except (OSError, ProcessLookupError):
            pass
        try:
            proc.wait(timeout=2)
        except Exception:
            pass

    if master_fd is not None:
        try:
            os.close(master_fd)
        except OSError:
            pass
        session["master_fd"] = None

    if session in _active_sessions:
        _active_sessions.remove(session)

    log.info("Terminal session cleaned up. Active: %d", len(_active_sessions))


@router.websocket("/ws/terminal")
async def terminal_ws(ws: WebSocket):
    """
    Full PTY terminal over WebSocket.

    Protocol:
      - Binary frames from server → terminal output
      - Binary frames from client → keystrokes (stdin)
      - Text frames from client   → JSON control messages (resize)
    """
    # ── Auth check ──────────────────────────────────────────────────────
    # Must accept first, then close with code, as per WebSocket spec
    token = ws.cookies.get("g1_session")

    # Debug: log all cookies received so we can trace auth issues
    log.info("Terminal WS attempt — cookies received: %s", list(ws.cookies.keys()))
    log.info("Terminal WS — session token present: %s, valid: %s",
             bool(token), validate_session(token) if token else False)

    await ws.accept()

    if not token or not validate_session(token):
        await ws.send_text(json.dumps({
            "type": "error",
            "msg": "Authentication required. Please log in again (session may have expired after server restart)."
        }))
        await ws.close(code=4001)
        log.warning("Terminal WS rejected: invalid or missing session cookie.")
        return

    # ── Session cap ─────────────────────────────────────────────────────
    if len(_active_sessions) >= MAX_SESSIONS:
        await ws.send_text(json.dumps({
            "type": "error",
            "msg": "Maximum terminal sessions reached. Close another tab and retry."
        }))
        await ws.close(code=4002)
        log.warning("Terminal WS rejected: session limit (%d).", MAX_SESSIONS)
        return

    log.info("Terminal WebSocket connected. Active: %d", len(_active_sessions) + 1)

    # ── Spawn PTY + bash ────────────────────────────────────────────────
    master_fd, slave_fd = pty.openpty()

    _set_pty_size(master_fd, 80, 24)

    env = os.environ.copy()
    env["TERM"] = "xterm-256color"
    env["COLUMNS"] = "80"
    env["LINES"] = "24"

    proc = subprocess.Popen(
        ["/bin/bash", "--login"],
        stdin=slave_fd,
        stdout=slave_fd,
        stderr=slave_fd,
        preexec_fn=os.setsid,  # new process group so we can killpg
        env=env,
        close_fds=True,
    )

    # Close slave fd in parent — only the child uses it
    os.close(slave_fd)

    session = {"ws": ws, "proc": proc, "master_fd": master_fd}
    _active_sessions.append(session)

    loop = asyncio.get_event_loop()
    stop_event = asyncio.Event()
    output_queue: asyncio.Queue = asyncio.Queue()
    reader_registered = True

    # ── PTY output → queue, via the event loop's own fd watcher ─────────
    # loop.add_reader fires the instant the fd is readable — no polling,
    # no thread-pool round trip, so output reaches the browser immediately.
    def _on_pty_readable():
        try:
            data = os.read(master_fd, 4096)
        except OSError:
            data = b""
        output_queue.put_nowait(data)  # b"" is the EOF sentinel

    loop.add_reader(master_fd, _on_pty_readable)

    def _unregister_reader():
        nonlocal reader_registered
        if reader_registered:
            try:
                loop.remove_reader(master_fd)
            except Exception:
                pass
            reader_registered = False

    # ── Background task: drain the queue → send to browser ──────────────
    async def read_pty():
        try:
            while not stop_event.is_set():
                data = await output_queue.get()
                if not data:
                    break  # EOF or read error
                try:
                    await ws.send_bytes(data)
                except Exception:
                    break

            # Shell exited — inform browser
            if not stop_event.is_set():
                try:
                    await ws.send_bytes(b"\r\n\x1b[1;33m[Shell session ended. Close this tab or reconnect.]\x1b[0m\r\n")
                except Exception:
                    pass

        except Exception as exc:
            log.debug("read_pty ended: %s", exc)
        finally:
            _unregister_reader()

    reader_task = asyncio.create_task(read_pty())

    # ── Main loop: receive browser input → write to PTY ─────────────────
    try:
        while True:
            msg = await ws.receive()

            if msg["type"] == "websocket.disconnect":
                break

            if "bytes" in msg and msg["bytes"]:
                # Raw keystrokes → write to bash stdin
                try:
                    os.write(master_fd, msg["bytes"])
                except OSError:
                    break  # PTY closed (shell exited)

            elif "text" in msg and msg["text"]:
                # JSON control messages (resize, etc.)
                try:
                    ctrl = json.loads(msg["text"])
                    if ctrl.get("type") == "resize":
                        cols = int(ctrl.get("cols", 80))
                        rows = int(ctrl.get("rows", 24))
                        _set_pty_size(master_fd, cols, rows)
                except (json.JSONDecodeError, ValueError, TypeError):
                    pass

    except WebSocketDisconnect:
        log.info("Terminal WebSocket client disconnected.")
    except Exception as exc:
        log.error("Terminal WS error: %s", exc)
    finally:
        stop_event.set()
        _unregister_reader()
        reader_task.cancel()
        try:
            await reader_task
        except asyncio.CancelledError:
            pass
        _cleanup_session(session)


def _set_pty_size(fd: int, cols: int, rows: int) -> None:
    """Set the PTY window size using TIOCSWINSZ ioctl."""
    try:
        winsize = struct.pack("HHHH", rows, cols, 0, 0)
        fcntl.ioctl(fd, termios.TIOCSWINSZ, winsize)
    except Exception as exc:
        log.debug("Failed to set PTY size: %s", exc)
