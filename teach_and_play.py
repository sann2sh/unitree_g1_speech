#!/home/unitree/miniforge3/envs/g1_voice_env/bin/python3
"""
G1 Upper-Body Kinesthetic Teaching & Replay
============================================
Replicates the Unitree Explore "Demo Teaching" mode in code.

HOW IT WORKS:
  TEACH phase  — arm_sdk is enabled with Kp=0, Kd=small → arms are passive/limp.
                 The loco controller keeps legs balanced.  You physically move the
                 arms to shape the gesture. Joint positions are logged at 100 Hz.

  REPLAY phase — arm_sdk replays the logged positions with full Kp/Kd gains while
                 the loco controller still keeps the robot upright.

USAGE:
  python3 teach_and_replay.py <motion_name> [network_interface]

  e.g.  python3 teach_and_replay.py traffic_stop eth0
        python3 teach_and_replay.py stop_veh_behind eth0

CONTROLS (interactive menu after launch):
  [r] record  — enter teach mode, physically move arms, Ctrl-C to stop recording
  [p] play    — replay the last recorded (or previously saved) motion
  [s] save    — persist motion to /home/unitree/g1_project/motions/<name>.json
  [l] load    — load a saved motion from disk
  [q] quit

SAFETY CHECKLIST (read before running):
  1. Robot must be standing (press L2+R2 or use loco client Start() first)
  2. Clear 1.5 m radius around robot
  3. Keep e-stop (L2+A or power button) within reach during replay
  4. Use --dry-run flag to print frames without sending to robot

Author: G1 Voice-Agent Project
"""

from __future__ import annotations

import sys
import os
import time
import json
import signal
import threading
import argparse
import subprocess
from typing import Dict, List, Optional, Tuple

# ── Dependency path bootstrap ───────────────────────────────────────────────────
# Both unitree_sdk2py and cyclonedds are editable-installed in the
# conda g1_voice_env. Inject its site-packages so this script works
# when called with system python3 (e.g. during debugging).
_CONDA_SITE = "/home/unitree/miniforge3/envs/g1_voice_env/lib/python3.8/site-packages"
if os.path.isdir(_CONDA_SITE) and _CONDA_SITE not in sys.path:
    sys.path.insert(0, _CONDA_SITE)
# ──────────────────────────────────────────────────────────────────────

from unitree_sdk2py.core.channel import (
    ChannelPublisher,
    ChannelSubscriber,
    ChannelFactoryInitialize,
)
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

# ─────────────────────────────────────────────────────────────────────────────
# Constants
# ─────────────────────────────────────────────────────────────────────────────

MOTIONS_DIR = os.path.dirname(os.path.abspath(__file__))
RECORD_HZ   = 50        # samples per second during teaching
CONTROL_DT  = 0.02       # 50 Hz publish rate for arm_sdk (matches SDK example)

# Joint indices (from SDK g1_arm5_sdk_dds_example.py)
class J:
    LeftHipPitch     = 0
    LeftHipRoll      = 1
    LeftHipYaw       = 2
    LeftKnee         = 3
    LeftAnklePitch   = 4
    LeftAnkleRoll    = 5
    RightHipPitch    = 6
    RightHipRoll     = 7
    RightHipYaw      = 8
    RightKnee        = 9
    RightAnklePitch  = 10
    RightAnkleRoll   = 11
    WaistYaw         = 12
    WaistRoll        = 13   # INVALID on G1 23-DOF
    WaistPitch       = 14   # INVALID on G1 23-DOF
    LeftShoulderPitch  = 15
    LeftShoulderRoll   = 16
    LeftShoulderYaw    = 17
    LeftElbow          = 18
    LeftWristRoll      = 19
    LeftWristPitch     = 20  # INVALID on G1 23-DOF
    LeftWristYaw       = 21  # INVALID on G1 23-DOF
    RightShoulderPitch = 22
    RightShoulderRoll  = 23
    RightShoulderYaw   = 24
    RightElbow         = 25
    RightWristRoll     = 26
    RightWristPitch    = 27  # INVALID on G1 23-DOF
    RightWristYaw      = 28  # INVALID on G1 23-DOF
    ArmSdkEnable      = 29   # weight slot: 1.0 = arm_sdk active, 0.0 = released


# Upper-body joints controlled via arm_sdk (valid for G1 23-DOF)
ARM_JOINTS = [
    J.LeftShoulderPitch,  J.LeftShoulderRoll,
    J.LeftShoulderYaw,    J.LeftElbow,
    J.LeftWristRoll,
    J.RightShoulderPitch, J.RightShoulderRoll,
    J.RightShoulderYaw,   J.RightElbow,
    J.RightWristRoll,
    J.WaistYaw,           # waist yaw is valid on 23-DOF
]

JOINT_NAMES_FULL = [
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_joint",
    "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_roll_joint",
]

# PD gains for replay — moderate stiffness for arm following
# Match what the SDK uses for arms; not too stiff to avoid jerky motion
KP_REPLAY = 40.0
KD_REPLAY = 1.0

# PD gains for teaching — near-zero Kp so arms feel passive/limp
# A tiny Kp+Kd provides gravity compensation feel without fighting you
KP_TEACH   = 0.0   # pure passive
KD_TEACH   = 0.5   # small damping so arms don't swing wildly

# Smooth transition duration (seconds) from current pose → recorded start
GOTO_START_DURATION = 3.0
# Smooth arm_sdk weight fade-in / fade-out duration (seconds)
WEIGHT_FADE_DURATION = 1.5

BANNER = """
╔══════════════════════════════════════════════════════════╗
║     G1 Kinesthetic Teaching & Replay  (arm_sdk mode)    ║
║  Leg balance: loco controller  │  Arms: your guidance   ║
╚══════════════════════════════════════════════════════════╝
"""

# ─────────────────────────────────────────────────────────────────────────────
# RobotBridge — shared DDS state + publisher
# ─────────────────────────────────────────────────────────────────────────────

class RobotBridge:
    """Manages a single arm_sdk publisher and lowstate subscriber."""

    def __init__(self):
        self.low_state: Optional[LowState_] = None
        self.mode_machine = 0
        self._lock = threading.Lock()
        self.crc   = CRC()
        self._pub: Optional[ChannelPublisher] = None
        self._ready = threading.Event()
        self._dry_run = True          # safe default until init() is called
        self._arm_sdk_active = False  # tracks whether arm_sdk weight > 0

    def init(self, dry_run: bool = False):
        self._dry_run = dry_run
        if not dry_run:
            self._pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
            self._pub.Init()

        sub = ChannelSubscriber("rt/lowstate", LowState_)
        sub.Init(self._state_cb, 10)

        print("\u23f3  Waiting for rt/lowstate …", end="", flush=True)
        self._ready.wait(timeout=10.0)
        if not self._ready.is_set():
            raise RuntimeError("No rt/lowstate received \u2014 is the robot on and networked?")
        print(" \u2713")

    def _state_cb(self, msg: LowState_):
        with self._lock:
            self.low_state = msg
            self.mode_machine = msg.mode_machine
        self._ready.set()

    def get_joint_q(self) -> List[float]:
        """Return a snapshot of all 35 motor positions."""
        with self._lock:
            ms = self.low_state.motor_state
            return [ms[i].q for i in range(35)]

    def _build_cmd(
        self,
        arm_weight: float,
        q_targets: Dict[int, float],
        kp: float,
        kd: float,
    ) -> LowCmd_:
        """Build a LowCmd_ message for arm_sdk.

        arm_weight: 0.0 = arm_sdk inactive (loco takes over), 1.0 = arm_sdk active.
        q_targets:  {joint_index: target_q} for each ARM_JOINTS member.
        """
        cmd = unitree_hg_msg_dds__LowCmd_()
        cmd.mode_machine = self.mode_machine
        # Slot 29 (kNotUsedJoint) carries the arm_sdk enable weight
        cmd.motor_cmd[J.ArmSdkEnable].q = float(arm_weight)

        for joint in ARM_JOINTS:
            cmd.motor_cmd[joint].q   = q_targets.get(joint, 0.0)
            cmd.motor_cmd[joint].dq  = 0.0
            cmd.motor_cmd[joint].tau = 0.0
            cmd.motor_cmd[joint].kp  = kp
            cmd.motor_cmd[joint].kd  = kd

        cmd.crc = self.crc.Crc(cmd)
        return cmd

    def send(self, cmd: LowCmd_):
        if not self._dry_run and self._pub is not None:
            self._pub.Write(cmd)

    def release_arm_sdk(self, steps: int = 50):
        """Fade arm_sdk weight from 1->0 to hand control back to loco.

        Safe to call even if arm_sdk was never activated.
        """
        if not self._arm_sdk_active:
            return  # nothing to release
        q_now = {j: self.get_joint_q()[j] for j in ARM_JOINTS}
        for step in range(steps):
            weight = 1.0 - (step + 1) / steps
            cmd = self._build_cmd(weight, q_now, KP_REPLAY, KD_REPLAY)
            self.send(cmd)
            time.sleep(CONTROL_DT)
        # Final command with weight=0 — fully releases to loco
        cmd = self._build_cmd(0.0, q_now, 0.0, 0.0)
        self.send(cmd)
        self._arm_sdk_active = False
        print("   arm_sdk released -> loco controller restored.")


# ─────────────────────────────────────────────────────────────────────────────
# TeachSession — record one gesture
# ─────────────────────────────────────────────────────────────────────────────

class TeachSession:
    """
    Puts upper-body joints into passive (Kp=0) mode via arm_sdk while logging.
    The loco controller keeps the legs balanced throughout.
    """

    def __init__(self, bridge: RobotBridge):
        self.bridge = bridge
        self.frames: List[Dict] = []
        self._recording = False
        self._stop_event = threading.Event()

    def _passive_loop(self):
        """Continuously publish passive arm_sdk commands while recording."""
        t0 = time.monotonic()
        interval = 1.0 / RECORD_HZ
        while not self._stop_event.is_set():
            t = time.monotonic() - t0
            q_now = self.bridge.get_joint_q()
            # Publish passive command — arms feel limp, loco holds balance
            q_targets = {j: q_now[j] for j in ARM_JOINTS}
            cmd = self.bridge._build_cmd(
                arm_weight=1.0,
                q_targets=q_targets,
                kp=KP_TEACH,
                kd=KD_TEACH,
            )
            self.bridge.send(cmd)
            # Record
            self.frames.append({
                "t":  round(t, 4),
                "q":  [round(q_now[j], 5) for j in ARM_JOINTS],
            })
            time.sleep(interval)

    def run(self, audio_path: str = None) -> List[Dict]:
        self.frames = []
        self._stop_event.clear()

        # Fade arm_sdk weight in first
        print("\n  Fading in arm_sdk (teach mode)...")
        q_start = {j: self.bridge.get_joint_q()[j] for j in ARM_JOINTS}
        steps = int(WEIGHT_FADE_DURATION / CONTROL_DT)
        for step in range(steps):
            weight = (step + 1) / steps
            cmd = self.bridge._build_cmd(weight, q_start, KP_TEACH, KD_TEACH)
            self.bridge.send(cmd)
            time.sleep(CONTROL_DT)
        self.bridge._arm_sdk_active = True

        print("\n🔴  RECORDING — physically move the robot's arms now.")
        print("    Press Ctrl-C or Enter to stop recording.\n")

        # Start audio if provided
        audio_proc = None
        if audio_path:
            if os.path.exists(audio_path):
                print(f"    🔊 Playing {audio_path} in sync...")
                try:
                    audio_proc = subprocess.Popen(["aplay", audio_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                except Exception as e:
                    print(f"    ⚠ Could not start audio playback: {e}")
            else:
                print(f"    ⚠ Audio file not found: {audio_path}")

        # Run recording in background thread so Enter key works
        thread = threading.Thread(target=self._passive_loop, daemon=True)
        thread.start()

        try:
            input()   # wait for Enter
        except KeyboardInterrupt:
            pass

        self._stop_event.set()
        thread.join()

        # Stop audio if it's still playing
        if audio_proc is not None and audio_proc.poll() is None:
            audio_proc.terminate()
            audio_proc.wait(timeout=1.0)

        print(f"\n⏹  Recording stopped — {len(self.frames)} frames captured "
              f"({len(self.frames)/RECORD_HZ:.1f}s).")
        return self.frames

    def extract_frame(self, audio_path: str = None):
        """Put arm_sdk in passive mode, let user pose, capture 1 frame, and save to {audio}_gesture_frames.json."""
        if audio_path:
            base = os.path.splitext(os.path.basename(audio_path))[0]
            filename = f"{base}_gesture_frames.json"
        else:
            filename = "extracted_gesture_frames.json"

        print("\n  Fading in arm_sdk (teach mode)...")
        q_start = {j: self.bridge.get_joint_q()[j] for j in ARM_JOINTS}
        steps = int(WEIGHT_FADE_DURATION / CONTROL_DT)
        for step in range(steps):
            weight = (step + 1) / steps
            cmd = self.bridge._build_cmd(weight, q_start, KP_TEACH, KD_TEACH)
            self.bridge.send(cmd)
            time.sleep(CONTROL_DT)
        self.bridge._arm_sdk_active = True

        print("\n🔴  POSE MODE — physically move the robot's arms now.")
        print("    Press Enter to capture and save the current pose.\n")

        self._stop_event.clear()
        thread = threading.Thread(target=self._passive_loop, daemon=True)
        thread.start()

        try:
            input()   # wait for Enter
        except KeyboardInterrupt:
            pass

        # Capture the current frame
        q_now = self.bridge.get_joint_q()
        self._stop_event.set()
        thread.join()

        # Build dict
        pose = {}
        for i, joint_name in enumerate(JOINT_NAMES_FULL):
            pose[joint_name] = round(q_now[ARM_JOINTS[i]], 5)

        # Append to filename
        gestures_file = os.path.join(MOTIONS_DIR, filename)
        try:
            with open(gestures_file, "r") as f:
                data = json.load(f)
                if not isinstance(data, dict):
                    data = {}
        except (FileNotFoundError, json.JSONDecodeError):
            data = {}

        # Generate sequential name
        if audio_path:
            prefix = f"{base}_g"
        else:
            prefix = "pose_"
            
        seq = 1
        while f"{prefix}{seq}" in data:
            seq += 1
        name = f"{prefix}{seq}"

        data[name] = pose

        with open(gestures_file, "w") as f:
            json.dump(data, f, indent=4)
        
        print(f"✅  Captured and saved '{name}' to {filename}")


# ─────────────────────────────────────────────────────────────────────────────
# ReplaySession — smooth playback of recorded frames
# ─────────────────────────────────────────────────────────────────────────────

class ReplaySession:
    """
    Replays recorded frames via arm_sdk. Leg balance stays with loco controller.
    """

    def __init__(self, bridge: RobotBridge):
        self.bridge = bridge

    def _goto_start(self, q_start: list[float]):
        """Interpolate from current arm pose to the first frame of the recording."""
        print(f"\n⏩  Moving to start pose over {GOTO_START_DURATION}s…")
        q_now  = [self.bridge.get_joint_q()[j] for j in ARM_JOINTS]
        steps  = int(GOTO_START_DURATION / CONTROL_DT)
        for step in range(steps):
            ratio  = (step + 1) / steps
            q_blend = {
                j: q_now[i] + ratio * (q_start[i] - q_now[i])
                for i, j in enumerate(ARM_JOINTS)
            }
            cmd = self.bridge._build_cmd(1.0, q_blend, KP_REPLAY, KD_REPLAY)
            self.bridge.send(cmd)
            time.sleep(CONTROL_DT)

    def run(self, frames: List[Dict], loop: bool = False):
        if not frames:
            print("⚠  No frames to replay.")
            return

        print("\n  Fading in arm_sdk (replay mode)...")
        # Fade weight in while blending from current pose toward start frame
        q_start_targets = {ARM_JOINTS[i]: frames[0]["q"][i]
                           for i in range(len(ARM_JOINTS))}
        q_current = {j: self.bridge.get_joint_q()[j] for j in ARM_JOINTS}
        fade_steps = int(WEIGHT_FADE_DURATION / CONTROL_DT)
        for step in range(fade_steps):
            weight = (step + 1) / fade_steps
            q_blend = {
                j: q_current[j] + weight * (q_start_targets[j] - q_current[j])
                for j in ARM_JOINTS
            }
            cmd = self.bridge._build_cmd(weight, q_blend, KP_REPLAY, KD_REPLAY)
            self.bridge.send(cmd)
            time.sleep(CONTROL_DT)
        self.bridge._arm_sdk_active = True

        self._goto_start([frames[0]["q"][i] for i in range(len(ARM_JOINTS))])

        play_count = 0
        while True:
            play_count += 1
            print(f"\n▶  Replay #{play_count} — {len(frames)} frames @ {RECORD_HZ} Hz…")

            prev_t = 0.0
            for frame in frames:
                dt_frame = frame["t"] - prev_t
                prev_t   = frame["t"]
                q_targets = {
                    ARM_JOINTS[i]: frame["q"][i]
                    for i in range(len(ARM_JOINTS))
                }
                cmd = self.bridge._build_cmd(1.0, q_targets, KP_REPLAY, KD_REPLAY)
                self.bridge.send(cmd)
                time.sleep(max(0, dt_frame))

            print("✅  Replay complete.")

            if not loop:
                break
            ans = input("    Replay again? [y/N] ").strip().lower()
            if ans != "y":
                break

        self.bridge.release_arm_sdk()


# ─────────────────────────────────────────────────────────────────────────────
# MotionStore — save/load gestures as JSON
# ─────────────────────────────────────────────────────────────────────────────

class MotionStore:
    @staticmethod
    def save(motion_name: str, frames: List[Dict]) -> str:
        os.makedirs(MOTIONS_DIR, exist_ok=True)
        path = os.path.join(MOTIONS_DIR, f"{motion_name}.json")
        payload = {
            "motion_name":  motion_name,
            "robot":        "G1_23DOF",
            "record_hz":    RECORD_HZ,
            "arm_joints":   ARM_JOINTS,
            "joint_names": [
                "LShouPitch","LShouRoll","LShouYaw","LElbow","LWristRoll",
                "RShouPitch","RShouRoll","RShouYaw","RElbow","RWristRoll",
                "WaistYaw",
            ],
            "frames": frames,
        }
        with open(path, "w") as f:
            json.dump(payload, f, separators=(",", ":"))
        print(f"💾  Saved {len(frames)} frames → {path}")
        return path

    @staticmethod
    def load(motion_name: str) -> Tuple[List[Dict], int]:
        path = os.path.join(MOTIONS_DIR, f"{motion_name}.json")
        if not os.path.exists(path):
            raise FileNotFoundError(f"No saved motion at {path}")
        with open(path) as f:
            data = json.load(f)
        frames = data["frames"]
        hz     = data.get("record_hz", RECORD_HZ)
        print(f"📂  Loaded '{motion_name}': {len(frames)} frames @ {hz} Hz "
              f"({len(frames)/hz:.1f}s)")
        return frames, hz

    @staticmethod
    def list_available() -> List[str]:
        os.makedirs(MOTIONS_DIR, exist_ok=True)
        return sorted(
            f.replace(".json", "")
            for f in os.listdir(MOTIONS_DIR)
            if f.endswith(".json")
        )

    @staticmethod
    def delete(motion_name: str) -> bool:
        path = os.path.join(MOTIONS_DIR, f"{motion_name}.json")
        if os.path.exists(path):
            os.remove(path)
            print(f"🗑  Deleted '{motion_name}'")
            return True
        print(f"⚠  Motion '{motion_name}' not found.")
        return False


# ─────────────────────────────────────────────────────────────────────────────
# Interactive menu
# ─────────────────────────────────────────────────────────────────────────────

def run_menu(motion_name: str, bridge: RobotBridge, audio_path: str = None):
    frames: List[Dict] = []

    # Try loading an existing recording with this name
    saved = MotionStore.list_available()
    if motion_name in saved:
        try:
            frames, _ = MotionStore.load(motion_name)
        except Exception as e:
            print(f"⚠  Could not load existing '{motion_name}': {e}")

    print(BANNER)
    print(f"  Motion name : {motion_name}")
    print(f"  Frames loaded : {len(frames)}")
    print(f"  Saved motions : {saved or '(none)'}\n")

    teach   = TeachSession(bridge)
    replayer = ReplaySession(bridge)

    while True:
        print("\n  [r] record   [x] extract pose   [p] play   [pl] play-loop   [s] save   [ov] override"
              "   [l] load/list   [rm] delete   [q] quit")
        cmd = input("  > ").strip().lower()

        if cmd == "r":
            print(f"\n⚠  Ensure robot is STANDING before teaching.")
            input("  Press Enter when ready …")
            frames = teach.run(audio_path=audio_path)

        elif cmd == "x":
            print(f"\n⚠  Ensure robot is STANDING before posing.")
            teach.extract_frame(audio_path=audio_path)

        elif cmd in ("p", "pl"):
            if not frames:
                print("⚠  No frames — record or load first.")
                continue
            replayer.run(frames, loop=(cmd == "pl"))

        elif cmd == "s":
            if not frames:
                print("⚠  Nothing to save — record first.")
                continue
            new_name = input(f"   Save as name [{motion_name}]: ").strip()
            if new_name:
                motion_name = new_name
            # Confirm before overwriting an existing file
            existing = MotionStore.list_available()
            if motion_name in existing:
                confirm = input(f"   ⚠  '{motion_name}' already exists. Overwrite? [y/N]: ").strip().lower()
                if confirm != "y":
                    print("   Cancelled.")
                    continue
            MotionStore.save(motion_name, frames)
            print(f"   ✅  Motion saved as '{motion_name}'")

        elif cmd in ("l", "ls"):
            avail = MotionStore.list_available()
            if not avail:
                print("   No saved motions found in", MOTIONS_DIR)
                continue
            print("   Available motions:")
            for i, m in enumerate(avail, start=1):
                print(f"     [{i}] {m}")
            
            choice = input("\n   Enter number or name to load & play (or leave blank to cancel): ").strip()
            if not choice:
                continue
                
            if choice.isdigit():
                idx = int(choice)
                if 1 <= idx <= len(avail):
                    name = avail[idx - 1]
                else:
                    print("   ✗ Invalid number.")
                    continue
            else:
                name = choice
                
            try:
                frames, _ = MotionStore.load(name)
                motion_name = name
                print(f"   Loaded '{name}'. Playing now...")
                replayer.run(frames, loop=False)
            except FileNotFoundError as e:
                print(f"   ✗ {e}")

        elif cmd == "ov":
            # ── Override/replace an existing motion ──────────────────────────
            avail = MotionStore.list_available()
            if not avail:
                print("   No saved motions to override.")
                continue
            print("   Which motion do you want to re-record and replace?")
            for i, m in enumerate(avail, start=1):
                print(f"     [{i}] {m}")

            choice = input("\n   Enter number or name (or leave blank to cancel): ").strip()
            if not choice:
                continue
            if choice.isdigit():
                idx = int(choice)
                if 1 <= idx <= len(avail):
                    override_name = avail[idx - 1]
                else:
                    print("   ✗ Invalid number.")
                    continue
            else:
                if choice in avail:
                    override_name = choice
                else:
                    print(f"   ✗ '{choice}' not found.")
                    continue

            print(f"\n➡  Ready to re-record '{override_name}'.")
            print(f"   Current version will be replaced once you save.")
            print(f"   Ensure robot is STANDING before teaching.")
            input("   Press Enter when ready …")
            frames = teach.run(audio_path=audio_path)
            if frames:
                MotionStore.save(override_name, frames)
                motion_name = override_name
                print(f"   ✅  '{override_name}' has been overridden with the new recording.")

        elif cmd in ("rm", "d"):
            avail = MotionStore.list_available()
            if not avail:
                print("   No saved motions to delete.")
                continue
            print("   Available motions:")
            for i, m in enumerate(avail, start=1):
                print(f"     [{i}] {m}")
            
            choice = input("\n   Enter number or name to delete (or leave blank to cancel): ").strip()
            if not choice:
                continue
                
            if choice.isdigit():
                idx = int(choice)
                if 1 <= idx <= len(avail):
                    name = avail[idx - 1]
                else:
                    print("   ✗ Invalid number.")
                    continue
            else:
                name = choice
                
            MotionStore.delete(name)

        elif cmd == "q":
            bridge.release_arm_sdk()
            print("👋  Bye.")
            break

        else:
            print("   Unknown command.")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="G1 kinesthetic teaching & replay (arm_sdk mode)"
    )
    parser.add_argument(
        "motion_name",
        nargs="?",
        default="my_motion",
        help="Name for the gesture (e.g. traffic_stop)",
    )
    parser.add_argument(
        "network_interface",
        nargs="?",
        default="enp4s0",
        help="Network interface connected to robot (e.g. enp4s0)",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Subscribe to state but do NOT send commands (safe testing)",
    )
    parser.add_argument(
        "--audio",
        default=None,
        help="Path to WAV file to play synchronously while teaching (e.g. r1.wav)",
    )
    args = parser.parse_args()

    os.makedirs(MOTIONS_DIR, exist_ok=True)

    print(BANNER)
    print(f"  Network : {args.network_interface or '(auto)'}")
    print(f"  Motion  : {args.motion_name}")
    print(f"  Dry-run : {args.dry_run}")
    if args.audio:
        print(f"  Audio   : {args.audio}")

    ChannelFactoryInitialize(0, args.network_interface)

    bridge = RobotBridge()
    bridge.init(dry_run=args.dry_run)

    def on_exit(sig, frame):
        print("\n🛑  Caught signal — releasing arm_sdk…")
        bridge.release_arm_sdk()
        sys.exit(0)

    signal.signal(signal.SIGINT, on_exit)
    signal.signal(signal.SIGTERM, on_exit)

    run_menu(args.motion_name, bridge, args.audio)


if __name__ == "__main__":
    main()
