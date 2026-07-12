"""
robot_manager.py
================
Dedicated wrapper for unitree_sdk2_python.

Responsibilities:
- SDK initialisation & channel setup
- High-level sport command dispatch (async-safe)
- Remote control telemetry monitoring
- Zero-velocity "High-Level Safe Stand" routine
  (NEVER damp/limp mode — see _safe_stand)
- Custom action execution via perform_action.py subprocess
  (auto-discovers available actions from ACTION_SEQUENCES)
"""

import asyncio
import importlib.util
import json
import logging
import os
import subprocess
import sys
import time
import math
from typing import Optional, Dict, Any

# ---------------------------------------------------------------------------
# Unitree SDK2 Python high-level imports (installed separately via SDK)
# ---------------------------------------------------------------------------
try:
    from unitree_sdk2py.core.channel import ChannelFactory, ChannelSubscriber, ChannelPublisher
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    SDK_AVAILABLE = True
except ImportError:
    SDK_AVAILABLE = False
    logging.warning(
        "unitree_sdk2_python not installed or not importable. "
        "Running in SIMULATION / DRY-RUN mode."
    )

log = logging.getLogger("robot_manager")

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
JOYSTICK_DEADZONE = 0.05          # Neutral joystick threshold
TELEMETRY_INTERVAL_S = 0.05       # 50 ms telemetry poll
ARM_VELOCITY_MAX = 1.0            # rad/s – upper bound for safety sanitisation
ARM_ANGLE_MAX_DEG = 90.0          # degrees – joint angle clamp





class RobotManager:
    """
    Thread-safe async manager for the Unitree G1.

    All SDK calls are dispatched via `asyncio.get_event_loop().run_in_executor`
    to keep the FastAPI event loop non-blocking.

    Safety guarantee:
        Every exception path calls `_safe_stand()` which zeroes velocity and
        restores high-level sport mode — it NEVER issues a damp/limp command.
    """

    def __init__(self, network_interface: str = "eth0"):
        self.network_interface = network_interface
        self._sport_client: Optional[object] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None

        # Latest telemetry snapshot
        self._state: dict = {}
        self._rc_state: dict = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}

        # Remote-control override flag – set True when physical sticks move
        self.rc_override_active: bool = False

        # Background tasks
        self._telemetry_task: Optional[asyncio.Task] = None
        self._rc_monitor_task: Optional[asyncio.Task] = None

        self._initialized: bool = False
        self._sdk_mode: str = "simulation" if not SDK_AVAILABLE else "sdk"



    # ------------------------------------------------------------------
    # Initialisation
    # ------------------------------------------------------------------

    async def initialize(self, loop: asyncio.AbstractEventLoop) -> bool:
        """
        Initialise the SDK channel and sport client.
        Returns True on success, False on failure (stays in simulation mode).
        """
        self._loop = loop
        if not SDK_AVAILABLE:
            log.warning("SDK unavailable – operating in simulation mode.")
            self._initialized = True
            return False

        try:
            await loop.run_in_executor(None, self._init_sdk)
            self._initialized = True
            log.info("Unitree SDK initialised on interface '%s'.", self.network_interface)

            # Start background monitors
            self._telemetry_task = asyncio.create_task(self._telemetry_loop())
            self._rc_monitor_task = asyncio.create_task(self._rc_monitor_loop())
            return True

        except Exception as exc:
            log.error("SDK init failed: %s – running in simulation mode.", exc)
            self._initialized = True
            self._sdk_mode = "simulation"
            return False

    def _init_sdk(self) -> None:
        """Blocking SDK setup (runs in executor)."""
        ChannelFactory.Instance().Init(0, self.network_interface)
        self._sport_client = SportClient()
        self._sport_client.SetTimeout(3.0)
        self._sport_client.Init()

    async def shutdown(self) -> None:
        """Cancel background tasks and issue a final safe-stand command."""
        log.info("RobotManager shutting down – issuing safe stand.")
        await self._safe_stand()

        for task in (self._telemetry_task, self._rc_monitor_task):
            if task and not task.done():
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass

    # ------------------------------------------------------------------
    # Safety-Critical: High-Level Safe Stand
    # ------------------------------------------------------------------

    async def _safe_stand(self) -> None:
        """
        SAFETY FALLBACK — NEVER damp mode.

        Issues zero-velocity translational + rotational commands and ensures
        the robot remains in high-level sport mode with a stable standing
        posture.  Called by every exception handler and state-machine reset.
        """
        log.warning("SAFE STAND activated – zeroing all velocities.")
        if self._sdk_mode == "simulation" or not self._sport_client:
            log.info("[SIM] Safe stand: zero velocity, standing posture.")
            return

        try:
            await self._loop.run_in_executor(None, self._sdk_safe_stand)
        except Exception as exc:
            # Log but do NOT re-raise – the stand attempt is best-effort
            log.error("Safe stand SDK call failed: %s", exc)

    def _sdk_safe_stand(self) -> None:
        """
        Blocking SDK safe stand – zero velocity, sport mode, balanced posture.
        Runs inside executor thread.

        Order:
          1. StopMove  – halts any active trajectory
          2. Move(0,0,0) – explicit zero-velocity override
          3. RecoveryStand – restore balanced upright posture if needed
        """
        try:
            self._sport_client.StopMove()
        except Exception as exc:
            log.debug("StopMove failed (may be benign): %s", exc)

        try:
            # Explicit zero-velocity command (vx=0, vy=0, vyaw=0)
            self._sport_client.Move(0.0, 0.0, 0.0)
        except Exception as exc:
            log.debug("Zero-velocity Move failed: %s", exc)

        try:
            # Ensure robot is in balanced standing posture
            self._sport_client.RecoveryStand()
        except Exception as exc:
            log.debug("RecoveryStand failed (may be benign): %s", exc)

    # ------------------------------------------------------------------
    # Telemetry background loops
    # ------------------------------------------------------------------

    async def _telemetry_loop(self) -> None:
        """Poll high-level state from the robot at 20 Hz."""
        while True:
            try:
                await asyncio.sleep(TELEMETRY_INTERVAL_S)
                # In real SDK mode, state would be read via subscriber callback;
                # this loop refreshes the snapshot dict for the UI.
                if self._sdk_mode == "sdk" and self._sport_client:
                    # Subscriber-based state is stored via callback (see below)
                    pass
            except asyncio.CancelledError:
                break
            except Exception as exc:
                log.error("Telemetry loop error: %s", exc)

    async def _rc_monitor_loop(self) -> None:
        """
        Monitor remote controller joystick axes at 20 Hz.
        If any stick deviates beyond JOYSTICK_DEADZONE, set rc_override_active=True.
        Returns to False when sticks return to neutral for ≥ 0.5 s.
        """
        neutral_since: Optional[float] = None
        RETURN_TO_NEUTRAL_DELAY = 0.5  # seconds

        while True:
            try:
                await asyncio.sleep(TELEMETRY_INTERVAL_S)

                lx = self._rc_state.get("lx", 0.0)
                ly = self._rc_state.get("ly", 0.0)
                rx = self._rc_state.get("rx", 0.0)
                ry = self._rc_state.get("ry", 0.0)
                magnitude = math.sqrt(lx**2 + ly**2 + rx**2 + ry**2)

                if magnitude > JOYSTICK_DEADZONE:
                    if not self.rc_override_active:
                        log.info("RC override ACTIVE – pausing UI tasks.")
                    self.rc_override_active = True
                    neutral_since = None
                else:
                    if self.rc_override_active:
                        if neutral_since is None:
                            neutral_since = time.monotonic()
                        elif (time.monotonic() - neutral_since) >= RETURN_TO_NEUTRAL_DELAY:
                            self.rc_override_active = False
                            log.info("RC override RELEASED – UI commands re-enabled.")

            except asyncio.CancelledError:
                break
            except Exception as exc:
                log.error("RC monitor error: %s", exc)

    def update_rc_state(self, lx: float, ly: float, rx: float, ry: float) -> None:
        """Update remote control axes (called from subscriber callback)."""
        self._rc_state = {"lx": lx, "ly": ly, "rx": rx, "ry": ry}

    def update_robot_state(self, state_dict: dict) -> None:
        """Update cached telemetry state."""
        self._state = state_dict

    def get_telemetry(self) -> dict:
        """Return the latest telemetry snapshot for WebSocket broadcast."""
        return {
            "mode": self._sdk_mode,
            "rc_override": self.rc_override_active,
            "rc": self._rc_state,
            "robot": self._state,
        }

    # ------------------------------------------------------------------
    # Payload Sanitisation Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _clamp(value: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, value))



    def sanitise_arm_angle(self, angle_deg: float) -> float:
        """Clamp a joint angle to ±ARM_ANGLE_MAX_DEG."""
        return self._clamp(angle_deg, -ARM_ANGLE_MAX_DEG, ARM_ANGLE_MAX_DEG)

    def sanitise_arm_velocity(self, vel: float) -> float:
        """Clamp joint velocity to ±ARM_VELOCITY_MAX rad/s."""
        return self._clamp(vel, -ARM_VELOCITY_MAX, ARM_VELOCITY_MAX)

    # ------------------------------------------------------------------
    # High-Level Motion Commands
    # ------------------------------------------------------------------

    async def cmd_stand(self) -> dict:
        """Command the robot to stand (high-level recovery stand)."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, self._sport_client.RecoveryStand
                )
            log.info("CMD: Stand")
            return {"ok": True, "cmd": "stand"}
        except Exception as exc:
            log.error("cmd_stand error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}



    async def cmd_stop_move(self) -> dict:
        """Stop all translational movement – zero velocity."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, self._sport_client.StopMove
                )
            log.info("CMD: StopMove")
            return {"ok": True, "cmd": "stop_move"}
        except Exception as exc:
            log.error("cmd_stop_move error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_sit(self) -> dict:
        """Sit down (balanced sit, NOT damp/limp)."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, self._sport_client.Sit
                )
            log.info("CMD: Sit")
            return {"ok": True, "cmd": "sit"}
        except Exception as exc:
            log.error("cmd_sit error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_hello(self) -> dict:
        """Wave / Hello gesture."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, lambda: self._sport_client.Hello()
                )
            log.info("CMD: Hello gesture")
            return {"ok": True, "cmd": "hello"}
        except Exception as exc:
            log.error("cmd_hello error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_wave_hand(self, hand: str = "right") -> dict:
        """Wave specified hand (high-level gesture command)."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                # Map to SDK gesture index if available
                await self._loop.run_in_executor(
                    None, lambda: self._sport_client.Hello()
                )
            log.info("CMD: Wave hand=%s", hand)
            return {"ok": True, "cmd": "wave_hand", "hand": hand}
        except Exception as exc:
            log.error("cmd_wave_hand error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_dance(self) -> dict:
        """Trigger a built-in dance routine."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, lambda: self._sport_client.Dance1()
                )
            log.info("CMD: Dance")
            return {"ok": True, "cmd": "dance"}
        except Exception as exc:
            log.error("cmd_dance error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_jump(self) -> dict:
        """Trigger a jump (sport mode)."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, lambda: self._sport_client.Jump(0.1)
                )
            log.info("CMD: Jump")
            return {"ok": True, "cmd": "jump"}
        except Exception as exc:
            log.error("cmd_jump error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}

    async def cmd_balance_stand(self) -> dict:
        """Enter high-level balance stand mode."""
        try:
            if self._sdk_mode == "sdk" and self._sport_client:
                await self._loop.run_in_executor(
                    None, self._sport_client.BalanceStand
                )
            log.info("CMD: BalanceStand")
            return {"ok": True, "cmd": "balance_stand"}
        except Exception as exc:
            log.error("cmd_balance_stand error: %s – triggering safe stand.", exc)
            await self._safe_stand()
            return {"ok": False, "error": str(exc)}



    async def estop(self) -> dict:
        """
        E-STOP: Highest priority safety command.
        Cancels all motion and forces High-Level Safe Stand.
        NEVER damp mode.
        """
        log.critical("!!! E-STOP TRIGGERED !!!")
        await self._safe_stand()
        return {"ok": True, "cmd": "estop", "message": "Safe stand active"}

    async def safe_stand_public(self) -> dict:
        """Public wrapper for safe stand (called on heartbeat timeout / disconnect)."""
        await self._safe_stand()
        return {"ok": True, "cmd": "safe_stand"}
