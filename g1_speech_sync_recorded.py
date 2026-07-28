
"""
g1_speech_sync_real__multiprocessing_json_timeline_mapase_jbl.py

Real-robot G1 23DOF speech-sync gesture system — multiprocessing edition.
Audio output: external JBL Flip 7 speaker (USB-C) via PyAudio at 48,000 Hz.
Gesture timeline: loaded from JSON file (recorded or named).

Why multiprocessing:
  The GIL means audio I/O and numpy (gesture math) compete for the same
  Python thread. Separate OS processes have independent GILs and get scheduled
  on separate cores, so audio I/O can never be blocked by gesture logic.

Architecture:
  Child process  — owns PyAudio stream → JBL Flip 7, has its own GIL
  Main process   — owns arm control thread (200 Hz), gesture scheduler, DDS pub

Sync protocol (two mp.Events):
  sync_event          : main → child  "weight ramp done, start streaming now"
  audio_started_event : child → main  "first write going out RIGHT NOW"
  Main records playback_start_time = time.time() on audio_started_event — this
  is the precise t=0 reference for the gesture timeline.

Startup order:
  1. Load + convert WAV, build gesture timeline   [all before motors]
  2. Launch child process (PyAudio init, blocks on sync_event)
  3. Main: DDS init, mode_machine check, arm control thread
  4. Safety prompt → weight ramp 0→1
  5. sync_event.set() → child starts streaming via PyAudio → JBL
  6. audio_started_event.wait() → record start_time → gesture scheduler runs
  7. Weight ramp 1→0 → cleanup

Audio pipeline (child process):
  WAV (any sample rate) → audioop.ratecv → 48,000 Hz PCM → PyAudio → JBL Flip 7
  The JBL USB-C ALSA driver requires exactly 48,000 Hz; resampling is done
  on-the-fly using Python's standard audioop.ratecv (no extra dependencies).

Pre-run checklist:

    source /home/unitree/miniforge3/etc/profile.d/conda.sh
    conda activate g1_voice_env


  [ ] Run check_lowstate.py — confirm mode_machine == 1
  [ ] Robot hoisted / on a stand — feet clear of ground
  [ ] Someone physically present with power-button access
  [ ] JBL Flip 7 connected via USB-C and visible in PyAudio device list
  [ ] Run with --dry-run first (no DDS publishing, no audio sends)
  [ ] Run with --test-only second (weight ramp only, no audio)
  [ ] Start gains at KP=60 / KD=3
"""

import sys
import os
import json
import time
import random
import threading
import argparse
import audioop
import wave
import multiprocessing as mp
import numpy as np
import requests
import bisect
import queue

# ── wav.py — all audio I/O delegated here ────────────────────────────────────
from wav import read_and_convert_wav, WAV_RATE

# ── unitree_sdk2py ─────────────────────────────────────────────────────────────
try:
    from unitree_sdk2py.core.channel import (
        ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
    )
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC
    from unitree_sdk2py.b2.robot_state.robot_state_client import RobotStateClient
    _SDK_OK = True
except ImportError as e:
    print(f"[ERROR] unitree_sdk2py not found: {e}")
    _SDK_OK = False

# ── JBL speaker config ────────────────────────────────────────────────────────
JBL_SPEAKER_NAME  = "JBL Flip 7"   # substring matched against PyAudio device names
JBL_TARGET_RATE   = 48000          # JBL USB-C ALSA driver requires exactly 48 kHz
JBL_CHUNK_FRAMES  = 1024           # frames per PyAudio write call

# ── Video-sync trigger (g1_web_interface) ─────────────────────────────────────
# Fires the browser-local video's play() at the same instant audio+gestures start.
# See g1_web_interface/routers/video.py — self-signed TLS cert, hence verify=False.
VIDEO_SYNC_URL = f"https://127.0.0.1:{os.environ.get('SERVER_PORT', '8443')}/api/video/trigger"


def _fire_video_trigger():
    try:
        requests.post(VIDEO_SYNC_URL, timeout=0.5, verify=False)
    except Exception as e:
        print(f"[VIDEO-SYNC] Trigger failed (web interface not running?): {e}")


# ─────────────────────────────────────────────────────────────────────────────
#  Configuration
# ─────────────────────────────────────────────────────────────────────────────
NETWORK_IFACE        = "eth0"
CTRL_HZ              = 200
KP_ARM               = 60.0
KD_ARM               = 3.0
WEIGHT_RAMP_UP_SEC   = 2.0
WEIGHT_RAMP_DOWN_SEC = 2.0
DRAIN_GRACE_SEC      = 0.5    # extra seconds after audio duration before stopping scheduler


# ─────────────────────────────────────────────────────────────────────────────
#  Joint indices — G1 23DOF (mode_machine = 1 or 4)
# ─────────────────────────────────────────────────────────────────────────────
JOINT_INDEX = {
    "left_shoulder_pitch_joint":  15, "left_shoulder_roll_joint":   16,
    "left_shoulder_yaw_joint":    17, "left_elbow_joint":           18,
    "left_wrist_roll_joint":      19,
    "right_shoulder_pitch_joint": 22, "right_shoulder_roll_joint":  23,
    "right_shoulder_yaw_joint":   24, "right_elbow_joint":          25,
    "right_wrist_roll_joint":     26,
    "waist_yaw_joint":            12,
}
WRIST_JOINTS = {"left_wrist_roll_joint", "right_wrist_roll_joint"}
WEIGHT_IDX   = 29   # motor_cmd[29].q = SDK engagement weight (0.0–1.0)


# ─────────────────────────────────────────────────────────────────────────────
#  Speech burst detection constants
# ─────────────────────────────────────────────────────────────────────────────
FRAME_DURATION    = 0.020
SILENCE_THRESHOLD = 0.05
MIN_SILENCE_DUR   = 0.50   # merge silences shorter than this (prevents gesture thrash)
MIN_SPEECH_DUR    = 0.15   # ignore bursts shorter than this

GESTURES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_audio/gestures.json")
try:
    with open(GESTURES_FILE, "r") as f:
        GESTURES = json.load(f)
except Exception as e:
    print(f"[ERROR] Failed to load gestures from {GESTURES_FILE}: {e}")
    sys.exit(1)

NEUTRAL = GESTURES.get("neutral", {})

# Mapping from teach_and_play q-array index → full joint name
# (matches ARM_JOINTS order in teach_and_play.py)
TEACH_Q_MAP = [
    "left_shoulder_pitch_joint",    # [0] LShouPitch
    "left_shoulder_roll_joint",     # [1] LShouRoll
    "left_shoulder_yaw_joint",      # [2] LShouYaw
    "left_elbow_joint",             # [3] LElbow
    "left_wrist_roll_joint",        # [4] LWristRoll
    "right_shoulder_pitch_joint",   # [5] RShouPitch
    "right_shoulder_roll_joint",    # [6] RShouRoll
    "right_shoulder_yaw_joint",     # [7] RShouYaw
    "right_elbow_joint",            # [8] RElbow
    "right_wrist_roll_joint",       # [9] RWristRoll
    "waist_yaw_joint",              # [10] WaistYaw
]


# ─────────────────────────────────────────────────────────────────────────────
#  load_gesture_timeline — Load gesture timeline from JSON
#  Supports two formats:
#    1. teach_and_play recording: {base}_record_gesture.json  (dense frames)
#    2. Named gesture timeline:  {base}_gesture.json          (sparse events)
# ─────────────────────────────────────────────────────────────────────────────
def _load_recorded_timeline(record_path: str):
    """Load teach_and_play recording — keep ALL frames at original rate."""
    print(f"[TIMELINE] Loading recorded motion from {record_path}...")
    with open(record_path, 'r') as f:
        data = json.load(f)

    frames    = data["frames"]
    record_hz = data.get("record_hz", 1)

    # Convert each frame: q-array → named joint dict
    timeline = []
    for frame in frames:
        t = float(frame["t"])
        q = frame["q"]
        joint_dict = {}
        for i, jname in enumerate(TEACH_Q_MAP):
            if i < len(q):
                joint_dict[jname] = q[i]
        timeline.append((t, joint_dict))

    print(f"[TIMELINE] {len(timeline)} frames at {record_hz}Hz over {timeline[-1][0]:.1f}s")
    for t, joints in timeline[:5]:
        sample = list(joints.values())[:4]
        print(f"           {t:7.3f}s  [inline: {len(joints)} joints]  "
              f"LSP={sample[0]:+.4f} LSR={sample[1]:+.4f} ...")
    if len(timeline) > 5:
        print(f"           ... ({len(timeline) - 5} more frames)")

    return timeline


def load_gesture_timeline(wav_path: str, gesture_path: str = None):
    """Load gesture timeline. If gesture_path is given, use it directly.
    Otherwise auto-derive from wav_path (same base name)."""

    # If an explicit gesture file was provided, detect its format and load it
    if gesture_path:
        if not os.path.exists(gesture_path):
            print(f"[ERROR] Gesture file not found: {gesture_path}")
            sys.exit(1)
        # Detect format by key presence
        with open(gesture_path, 'r') as f:
            data = json.load(f)
        if isinstance(data, dict) and "frames" in data:
            return _load_recorded_timeline(gesture_path)
        else:
            print(f"[TIMELINE] Loading named gestures from {gesture_path}...")
            timeline = [(float(t), str(g)) for t, g in data]
            print(f"[TIMELINE] Loaded {len(timeline)} gestures.")
            for t, g in timeline:
                print(f"           {t:7.3f}s  {g}")
            return timeline

    # Auto-derive from WAV base name (original behaviour)
    base, _ = os.path.splitext(wav_path)

    # 1. Try teach_and_play recording format first
    record_path = f"{base}_record_gesture.json"
    if os.path.exists(record_path):
        return _load_recorded_timeline(record_path)

    # 2. Fall back to named gesture timeline
    json_path = f"{base}_gesture.json"
    if not os.path.exists(json_path):
        print(f"[ERROR] No gesture file found for '{os.path.basename(wav_path)}'.")
        print(f"        Tried: {record_path}")
        print(f"        Tried: {json_path}")
        print(f"        Tip: use --gesture <path> to specify a gesture file explicitly.")
        sys.exit(1)

    print(f"[TIMELINE] Loading named gestures from {json_path}...")
    with open(json_path, 'r') as f:
        data = json.load(f)

    timeline = [(float(t), str(g)) for t, g in data]

    print(f"[TIMELINE] Loaded {len(timeline)} gestures.")
    for t, g in timeline:
        print(f"           {t:7.3f}s  {g}")

    return timeline


# ─────────────────────────────────────────────────────────────────────────────
#  LowCmd helpers
# ─────────────────────────────────────────────────────────────────────────────
_crc_calc = CRC() if _SDK_OK else None

def _make_cmd() -> "LowCmd_":
    """Return a fully zeroed LowCmd_ with all motors disabled."""
    cmd = unitree_hg_msg_dds__LowCmd_()
    for i in range(35):
        cmd.motor_cmd[i].mode = 0
        cmd.motor_cmd[i].q    = 0.0
        cmd.motor_cmd[i].dq   = 0.0
        cmd.motor_cmd[i].kp   = 0.0
        cmd.motor_cmd[i].kd   = 0.0
        cmd.motor_cmd[i].tau  = 0.0
    cmd.motor_cmd[WEIGHT_IDX].q = 0.0
    return cmd

def _stamp(cmd: "LowCmd_") -> "LowCmd_":
    cmd.crc = _crc_calc.Crc(cmd)
    return cmd


# ─────────────────────────────────────────────────────────────────────────────
#  ArmControllerReal — runs in main process, driven by _control_loop thread
# ─────────────────────────────────────────────────────────────────────────────
class ArmControllerReal:
    def __init__(self, pub, dry_run: bool = False, initial_pos=None):
        self._pub     = pub
        self._dry_run = dry_run
        self._lock    = threading.Lock()
        if initial_pos:
            self._target = dict(initial_pos)
            self._initial_pos = dict(initial_pos)
        else:
            self._target  = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}
            self._initial_pos = dict(self._target)
        self._current = dict(self._target)
        self._weight  = 0.0
        self._kp      = KP_ARM
        self._kd      = KD_ARM
        self._recorded_mode = False   # True = direct playback (no velocity limiting)

    def set_gesture(self, gesture):
        """Accept a named gesture (str) or inline joint dict from teach_and_play."""
        if isinstance(gesture, dict):
            # Inline joint targets — absolute positions from recording
            with self._lock:
                self._target = dict(gesture)
                if self._recorded_mode:
                    max_diff = max((abs(self._target.get(k, 0.0) - self._current.get(k, 0.0)) for k in self._target), default=0)
                    if max_diff < 0.5:
                        self._current = dict(gesture)
            return

        # Named gesture (string) — look up in gestures.json
        gesture_data = GESTURES.get(gesture)
        if gesture_data is None:
            print(f"[WARN] Unknown gesture: {gesture}")
            return
        new = {**NEUTRAL, **gesture_data, **{k: 0.0 for k in WRIST_JOINTS}}
        with self._lock:
            self._target = new
        print(f"[ARM] → {gesture}")

    def set_weight(self, w: float):
        with self._lock:
            self._weight = max(0.0, min(1.0, float(w)))

    def set_gains(self, kp: float, kd: float):
        with self._lock:
            self._kp = kp
            self._kd = kd

    def step(self):
        with self._lock:
            target = dict(self._target)
            weight = self._weight
            kp     = self._kp
            kd     = self._kd

        # Always interpolate if current differs from target (handles seeking smoothly)
        max_step = 2.0 / CTRL_HZ if self._recorded_mode else 0.4 / CTRL_HZ
        for k in list(self._current.keys()):
            diff = target.get(k, 0.0) - self._current[k]
            if abs(diff) > max_step:
                self._current[k] += max_step if diff > 0 else -max_step
            else:
                self._current[k] = target.get(k, 0.0)

        cmd = _make_cmd()
        cmd.motor_cmd[WEIGHT_IDX].q = weight
        for jname, idx in JOINT_INDEX.items():
            cmd.motor_cmd[idx].mode = 1
            cmd.motor_cmd[idx].q    = self._current.get(jname, 0.0)
            cmd.motor_cmd[idx].dq   = 0.0
            cmd.motor_cmd[idx].kp   = kp
            cmd.motor_cmd[idx].kd   = kd
            cmd.motor_cmd[idx].tau  = 0.0

        _stamp(cmd)

        if self._dry_run:
            if random.random() < 0.02:
                print(
                    f"[DRY] w={weight:.2f}  "
                    f"L_SP={cmd.motor_cmd[15].q:+.3f}  "
                    f"L_SR={cmd.motor_cmd[16].q:+.3f}  "
                    f"R_SP={cmd.motor_cmd[22].q:+.3f}  "
                    f"R_SR={cmd.motor_cmd[23].q:+.3f}"
                )
        else:
            self._pub.Write(cmd)


# ─────────────────────────────────────────────────────────────────────────────
#  Control thread — CTRL_HZ, main process only
# ─────────────────────────────────────────────────────────────────────────────
def _control_loop(arm: ArmControllerReal, stop_evt: threading.Event):
    dt = 1.0 / CTRL_HZ
    while not stop_evt.is_set():
        t0 = time.monotonic()
        arm.step()
        rem = dt - (time.monotonic() - t0)
        if rem > 0:
            time.sleep(rem)


# ─────────────────────────────────────────────────────────────────────────────
#  Weight ramp — thread-safe, blocking on caller's thread
# ─────────────────────────────────────────────────────────────────────────────
def ramp_weight(arm: ArmControllerReal, from_w: float, to_w: float, duration: float):
    steps = max(1, int(duration * CTRL_HZ))
    dt    = duration / steps
    for i in range(steps + 1):
        arm.set_weight(from_w + (to_w - from_w) * i / steps)
        time.sleep(dt)


# ─────────────────────────────────────────────────────────────────────────────
#  Global State for Playback
# ─────────────────────────────────────────────────────────────────────────────
class PlaybackState:
    def __init__(self):
        self.is_paused = False
        self.elapsed = 0.0

state = PlaybackState()

# ─────────────────────────────────────────────────────────────────────────────
#  GestureScheduler — wall-clock based, no audio dependency
# ─────────────────────────────────────────────────────────────────────────────
class GestureScheduler:
    def __init__(self, timeline, arm):
        self.timeline = sorted(timeline, key=lambda x: x[0])
        self.times = [x[0] for x in self.timeline]
        self.gestures = [x[1] for x in self.timeline]
        self.arm      = arm

    def update(self, elapsed: float):
        if not self.times:
            return
        idx = bisect.bisect_right(self.times, elapsed) - 1
        if idx >= 0:
            self.arm.set_gesture(self.gestures[idx])

# ─────────────────────────────────────────────────────────────────────────────
#  Terminal Listener
# ─────────────────────────────────────────────────────────────────────────────
def terminal_listener(cmd_queue, duration):
    print("\n[INFO] Terminal controls ready. Type 'pause', 'play', 'ff <sec>', 'rw <sec>'.")
    while True:
        try:
            cmd = input().strip().lower()
            if not cmd: continue
            
            if cmd == "pause":
                state.is_paused = True
                if cmd_queue: cmd_queue.put(("pause", None))
                print("[CTRL] Paused")
            elif cmd == "play":
                state.is_paused = False
                if cmd_queue: cmd_queue.put(("play", None))
                print("[CTRL] Playing")
            elif cmd.startswith("ff "):
                try:
                    sec = float(cmd.split()[1])
                    state.elapsed = min(duration, state.elapsed + sec)
                    if cmd_queue: cmd_queue.put(("skip", sec))
                    print(f"[CTRL] Fast-forwarded {sec}s. Time: {state.elapsed:.1f}s")
                except:
                    print("[CTRL] Invalid ff amount. Example: ff 5")
            elif cmd.startswith("rw "):
                try:
                    sec = float(cmd.split()[1])
                    state.elapsed = max(0.0, state.elapsed - sec)
                    if cmd_queue: cmd_queue.put(("skip", -sec))
                    print(f"[CTRL] Rewound {sec}s. Time: {state.elapsed:.1f}s")
                except:
                    print("[CTRL] Invalid rw amount. Example: rw 5")
            elif cmd in ("quit", "exit"):
                print("[CTRL] Use Ctrl+C to exit properly.")
        except EOFError:
            break
        except Exception as e:
            print(f"[ERROR] Terminal listener: {e}")


# ─────────────────────────────────────────────────────────────────────────────
#  LowState monitor — mode_machine verification + joint readback
# ─────────────────────────────────────────────────────────────────────────────
class LowStateMonitor:
    def __init__(self):
        self.mode_machine = None
        self.joint_pos    = {}
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._cb, 1)

    def _cb(self, msg: "LowState_"):
        self.mode_machine = msg.mode_machine
        for jname, idx in JOINT_INDEX.items():
            self.joint_pos[jname] = msg.motor_state[idx].q

    def wait_for_data(self, timeout: float = 5.0) -> bool:
        t0 = time.time()
        while self.mode_machine is None:
            if time.time() - t0 > timeout:
                return False
            time.sleep(0.05)
        return True


# ─────────────────────────────────────────────────────────────────────────────
#  CHILD PROCESS — JBL speaker audio worker
#
#  Runs as an independent OS process. Has its own GIL and gets scheduled on
#  its own CPU core by the Jetson scheduler.
#
#  Audio pipeline:
#    WAV file (any sample rate) → audioop.ratecv → 48,000 Hz PCM
#    → PyAudio output stream → JBL Flip 7 (USB-C)
#
#  Sync protocol:
#    1. Child opens PyAudio and locates the JBL device on launch.
#    2. Child blocks on sync_event.wait() with a 120s timeout.
#    3. Main calls sync_event.set() after weight ramp + 1s settle.
#    4. Child sets audio_started_event immediately before the first write().
#    5. Main unblocks, records playback_start_time = time.time().
#    6. Both processes now share the same t=0 reference for gesture timing.
#
#  dry_run=True: skips all PyAudio calls, simulates timing only.
# ─────────────────────────────────────────────────────────────────────────────
def _find_jbl_device(p_audio, name_substring: str):
    """Return the PyAudio output device index for the JBL speaker, or None."""
    for i in range(p_audio.get_device_count()):
        info = p_audio.get_device_info_by_index(i)
        if (name_substring.lower() in info.get("name", "").lower()
                and info.get("maxOutputChannels", 0) > 0):
            return i
    return None


def audio_playback_worker(
    wav_path: str,               # path to the WAV file to play
    duration: float,             # total audio duration in seconds
    sync_event,                  # mp.Event — main → child: "start now"
    audio_started_event,         # mp.Event — child → main: "first write going out"
    stop_event,                  # mp.Event — main → child: "abort immediately"
    cmd_queue,                   # mp.Queue — main → child: "pause", "play", "skip"
    dry_run: bool,
):
    """Runs in child process only. Must not use any main-process state."""
    import pyaudio  # imported here so the child's import space is clean

    if dry_run:
        print("[AUDIO-PROC] Dry-run mode — PyAudio not opened, simulating timing.")
        if not sync_event.wait(timeout=120.0):
            print("[AUDIO-PROC] Sync timeout — exiting.")
            return
        audio_started_event.set()
        end_time = time.time() + duration
        while time.time() < end_time:
            if stop_event.is_set():
                print("[AUDIO-PROC] Stop requested during dry-run. Exiting.")
                return
            time.sleep(0.05)
        print("[AUDIO-PROC] Dry-run complete. Process exiting.")
        return

    # ── Open WAV file ────────────────────────────────────────────────────────
    try:
        wf = wave.open(wav_path, "rb")
    except Exception as e:
        print(f"[AUDIO-PROC] Cannot open WAV: {e}")
        return

    src_rate   = wf.getframerate()
    n_channels = wf.getnchannels()
    samp_width = wf.getsampwidth()   # bytes per sample (1=8bit, 2=16bit)

    # ── Init PyAudio and locate JBL ──────────────────────────────────────────
    p_audio = pyaudio.PyAudio()
    jbl_idx = _find_jbl_device(p_audio, JBL_SPEAKER_NAME)
    if jbl_idx is None:
        print(f"[AUDIO-PROC] WARNING: '{JBL_SPEAKER_NAME}' not found — playing to default output.")
    else:
        print(f"[AUDIO-PROC] JBL device index: {jbl_idx}")

    try:
        stream = p_audio.open(
            format=p_audio.get_format_from_width(samp_width),
            channels=n_channels,
            rate=JBL_TARGET_RATE,          # JBL requires exactly 48,000 Hz
            output=True,
            output_device_index=jbl_idx,   # None → system default (safe fallback)
            frames_per_buffer=JBL_CHUNK_FRAMES,
        )
    except Exception as e:
        print(f"[AUDIO-PROC] Failed to open PyAudio stream: {e}")
        wf.close()
        p_audio.terminate()
        return

    print(f"[AUDIO-PROC] PyAudio stream open → JBL (idx={jbl_idx})  "
          f"{src_rate} Hz → {JBL_TARGET_RATE} Hz. Waiting for sync signal…")

    # ── Block until main signals "start" ─────────────────────────────────────
    if not sync_event.wait(timeout=120.0):
        print("[AUDIO-PROC] Sync timeout (120s) — main process may have crashed. Exiting.")
        stream.stop_stream(); stream.close(); wf.close(); p_audio.terminate()
        return

    if stop_event.is_set():
        print("[AUDIO-PROC] Stop requested before streaming. Exiting.")
        stream.stop_stream(); stream.close(); wf.close(); p_audio.terminate()
        return

    # ── Signal t=0 to main process, then start streaming ────────────────────
    audio_started_event.set()   # main records playback_start_time = time.time() here

    resample_state = None
    print("[AUDIO-PROC] Streaming to JBL Flip 7…")
    
    is_paused = False

    while True:
        if stop_event.is_set():
            print("[AUDIO-PROC] Stop requested mid-stream. Stopping.")
            break

        # Process commands
        if cmd_queue is not None:
            while True:
                try:
                    cmd_type, arg = cmd_queue.get_nowait()
                    if cmd_type == "pause":
                        is_paused = True
                    elif cmd_type == "play":
                        is_paused = False
                    elif cmd_type == "skip":
                        sec = arg
                        frames_to_skip = int(sec * src_rate)
                        new_pos = max(0, min(wf.getnframes(), wf.tell() + frames_to_skip))
                        wf.setpos(new_pos)
                        resample_state = None # Reset resampler state when seeking
                except queue.Empty:
                    break

        if is_paused:
            # Send silence to keep stream active without underflow
            raw = b'\x00' * (JBL_CHUNK_FRAMES * n_channels * samp_width)
        else:
            raw = wf.readframes(JBL_CHUNK_FRAMES)
            if not raw:
                break   # end of file

        # Resample from source rate to 48,000 Hz if needed
        if src_rate != JBL_TARGET_RATE:
            raw, resample_state = audioop.ratecv(
                raw, samp_width, n_channels,
                src_rate, JBL_TARGET_RATE,
                resample_state
            )

        try:
            stream.write(raw)
        except Exception as e:
            print(f"[AUDIO-PROC] Write error: {e} — aborting stream.")
            break

    # ── Cleanup ──────────────────────────────────────────────────────────────
    stream.stop_stream()
    stream.close()
    wf.close()
    p_audio.terminate()
    print("[AUDIO-PROC] JBL stream complete. Process exiting.")


# ─────────────────────────────────────────────────────────────────────────────
#  Main
# ─────────────────────────────────────────────────────────────────────────────
def run(wav_path: str, dry_run: bool, test_only: bool, iface: str, gesture_path: str = None):
    if not _SDK_OK:
        sys.exit("[ERROR] Cannot run without unitree_sdk2py.")

    audio_process = None
    rsc = None                  # kept in scope so finally block can re-enable service
    stop_event = None           # mp.Event to signal audio child to stop immediately
    cmd_queue = None

    # ── Phase 0: all startup work BEFORE any motor control ──────────────────
    # WAV loading, conversion, chunking, and timeline analysis all happen here.
    # The child audio process launches and inits AudioClient in parallel while
    # the main process does DDS init and safety checks — no wasted time.
    if not test_only:
        print(f"\n[STARTUP] Loading: {wav_path}")
        pcm_bytes, duration, float_data = read_and_convert_wav(wav_path)
        del pcm_bytes   # free raw PCM — child process re-opens the WAV from disk

        print("[STARTUP] Loading gesture timeline…")
        timeline = load_gesture_timeline(wav_path, gesture_path)

        # Launch child process NOW — before ChannelFactoryInitialize in main.
        # The child opens PyAudio + locates JBL and blocks on sync_event.wait().
        # No DDS conflict risk because main hasn't called ChannelFactoryInitialize yet.
        sync_event          = mp.Event()
        audio_started_event = mp.Event()
        stop_event          = mp.Event()   # used to signal audio child to abort cleanly
        cmd_queue           = mp.Queue()
        audio_process = mp.Process(
            target=audio_playback_worker,
            args=(wav_path, duration, sync_event, audio_started_event, stop_event, cmd_queue, dry_run),
            daemon=True,
        )
        audio_process.start()
        print(f"[STARTUP] Audio child process PID {audio_process.pid} launched. "
              f"Initializing PyAudio → JBL Flip 7 in parallel…")

    # ── 1. Init main-process DDS ─────────────────────────────────────────────
    print(f"\n[INIT] DDS on interface '{iface}' …")
    ChannelFactoryInitialize(0, iface)

    print("[INIT] Disabling default G1 arm service…")
    rsc = RobotStateClient()
    rsc.SetTimeout(10.0)
    rsc.Init()
    rsc.ServiceSwitch("g1_arm_example", 0)
    time.sleep(1.5)
    print("[INIT] g1_arm_example service disabled (will be re-enabled on exit).")

    # ── 2. Verify mode_machine — critical safety check ───────────────────────
    print("[CHECK] Subscribing to rt/lowstate …")
    monitor = LowStateMonitor()
    if not monitor.wait_for_data(timeout=5.0):
        sys.exit(
            "[ERROR] No LowState received within 5 s.\n"
            "        Is the robot powered on and on the correct network?\n"
            "        Try: ping 192.168.123.161"
        )

    mm = monitor.mode_machine
    print(f"[CHECK] mode_machine = {mm}", end="  ")
    if mm == 1:
        print("✓ (23DOF)")
    elif mm == 4:
        print("⚠ (mode=4 — treating as 23DOF, arm indices 15-19, 22-26 apply)")
    elif mm == 2:
        print("✗  → 29DOF mode — joint indices shift. Abort.")
        sys.exit(1)
    else:
        print(f"✗  → unexpected mode_machine={mm}. Abort.")
        sys.exit(1)

    print("[CHECK] Current arm joint positions (from rt/lowstate):")
    for jname, pos in monitor.joint_pos.items():
        neutral_pos = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}.get(jname, 0.0)
        delta = pos - neutral_pos
        flag  = "  ← LARGE OFFSET" if abs(delta) > 0.5 else ""
        print(f"         {jname:35s}  q={pos:+.4f} rad  (Δ={delta:+.4f}){flag}")

    if dry_run:
        print("\n[DRY-RUN] Arm commands printed (2% sample), not published to robot.")

    # ── 3. Publisher + arm controller + dedicated control thread ─────────────
    pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
    pub.Init()
    time.sleep(0.2)

    arm       = ArmControllerReal(pub, dry_run=dry_run, initial_pos=monitor.joint_pos)

    # Enable direct playback mode if timeline contains recorded frames (dicts)
    if not test_only and timeline and isinstance(timeline[0][1], dict):
        arm._recorded_mode = True
        print("[CTRL] Recorded motion mode — direct frame playback (no velocity limiting)")

    stop_ctrl = threading.Event()
    ctrl_thread = threading.Thread(
        target=_control_loop, args=(arm, stop_ctrl), daemon=True
    )
    ctrl_thread.start()
    print(f"[CTRL] Control thread @ {CTRL_HZ} Hz started (weight=0.0, robot idle)")

    try:
        # ── Phase A: weight-ramp test only ────────────────────────────────────
        if test_only:
            print("\n[TEST] Weight-ramp test — no audio, no gestures. Auto-starting…")
            time.sleep(2.0)

            print(f"[RAMP] 0 → 1 over {WEIGHT_RAMP_UP_SEC}s …")
            ramp_weight(arm, 0.0, 1.0, WEIGHT_RAMP_UP_SEC)
            print("[RAMP] Weight = 1.0 — arms following initial pose")
            print("       Holding for 2 seconds…")
            time.sleep(2.0)

            print(f"[RAMP] 1 → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
            ramp_weight(arm, 1.0, 0.0, WEIGHT_RAMP_DOWN_SEC)
            print("[TEST] Done. Arms returned to robot's own control.")
            return

        # ── Phase B: full speech-sync run ─────────────────────────────────────
        sched = GestureScheduler(timeline, arm)
        # Removed setting to neutral position here. We will start directly from initial pose.

        print(
            f"\n[SAFETY] Auto-starting speech sync:\n"
            f"          [ ] Robot should be HOISTED / on a stand\n"
            f"          [ ] Someone should be able to cut power if needed\n"
            f"          [ ] Gains: KP={KP_ARM}  KD={KD_ARM}\n"
        )
        time.sleep(2.0)

        # Set arm authority directly to 1 (starting from current positions)
        print("[RAMP] Setting Weight = 1.0 directly (starting from current positions)")
        arm.set_weight(1.0)
        time.sleep(0.5)

        # If playing recorded motions, smoothly interpolate to the very first frame
        # before we start the audio and strict timing.
        if arm._recorded_mode and timeline and isinstance(timeline[0][1], dict):
            print("[SYNC] Smoothly moving to the first frame of the recording...")
            first_frame = timeline[0][1]
            arm._recorded_mode = False       # enable velocity limiting
            arm.set_gesture(first_frame)
            time.sleep(2.0)                  # give it time to sweep to the pose
            arm._recorded_mode = True        # re-enable direct playback mode

        # Brief settle, then trigger audio child process
        print("[SYNC] Signalling audio process to start streaming…")
        sync_event.set()

        # Wait for child to confirm first chunk is going out.
        # This is our precise t=0 reference — gesture timeline is relative to this.
        if not audio_started_event.wait(timeout=10.0):
            print("[WARN] Audio child did not confirm start within 10s — "
                  "using local time as reference (gestures may lead audio by ~50-200ms)")
        playback_start_time = time.time()
        state.elapsed = 0.0

        if not dry_run:
            threading.Thread(target=_fire_video_trigger, daemon=True).start()

        print(f"[SYNC] Audio streaming confirmed. Running gesture scheduler for {duration:.1f}s…")

        threading.Thread(target=terminal_listener, args=(cmd_queue, duration), daemon=True).start()

        # Gesture scheduler runs in main process at 50 Hz.
        # Audio streams in child process independently — no GIL contention between them.
        deadline_duration = duration + DRAIN_GRACE_SEC
        last_t = time.time()
        
        while state.elapsed < deadline_duration:
            now = time.time()
            dt = now - last_t
            last_t = now
            
            if not state.is_paused:
                state.elapsed += dt

            sched.update(state.elapsed)
            time.sleep(0.02)    # 50 Hz — fine-grained relative to 1-chunk-per-second audio

        arm._recorded_mode = False
        arm.set_gesture(arm._initial_pos)
        print("[SYNC] Playback complete. Returning to initial position…")
        time.sleep(1.5)

    except KeyboardInterrupt:
        print("\n[ABORT] Ctrl-C — ramping weight down before exit …")

    finally:
        # ── Step 1: Stop audio immediately ───────────────────────────────────
        if stop_event is not None:
            stop_event.set()
        if audio_process and audio_process.is_alive():
            audio_process.join(timeout=2.0)
            if audio_process.is_alive():
                print("[AUDIO] Child did not stop in 2s — force killing.")
                audio_process.kill()
                audio_process.join(timeout=1.0)
        print("[AUDIO] Audio stopped.")

        # ── Step 2: Ramp arm weight down smoothly ─────────────────────────────
        with arm._lock:
            current_w = arm._weight
            arm._recorded_mode = False  # Ensure velocity-limited smooth interpolation
        arm.set_gesture(arm._initial_pos)
        print(f"[RAMP] Returning to default position, {current_w:.2f} → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
        ramp_weight(arm, current_w, 0.0, WEIGHT_RAMP_DOWN_SEC)

        stop_ctrl.set()
        ctrl_thread.join(timeout=3.0)

        # ── Step 3: Re-enable the Unitree arm service ─────────────────────────
        # CRITICAL: without this, the remote control and Explore app cannot
        # trigger actions like handshake, high wave, etc. after the script exits.
        if rsc is not None:
            try:
                print("[INIT] Re-enabling g1_arm_example service…")
                rsc.ServiceSwitch("g1_arm_example", 1)
                print("[INIT] g1_arm_example service re-enabled. Remote actions available.")
            except Exception as e:
                print(f"[WARN] Failed to re-enable g1_arm_example: {e}")

        print("[DONE] Control stopped. Safe to power down or disconnect.")


# ─────────────────────────────────────────────────────────────────────────────
#  Entry point
# ─────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    # spawn is mandatory on Linux for this use case.
    # 'fork' would copy numpy/BLAS thread state into the child, which can cause
    # deadlocks. spawn gives the child a clean import and its own GIL from the start.
    # Must be the first thing called in __main__ — before any mp.Process or mp.Event.
    mp.set_start_method("spawn")

    p = argparse.ArgumentParser(
        description="G1 23DOF real-robot speech-sync — multiprocessing edition"
    )
    p.add_argument("wav",         nargs="?", default=None, help="Path to WAV file")
    p.add_argument("--gesture",   default=None,
                   help="Path to gesture JSON file (overrides auto-derived name from WAV)")
    p.add_argument("--dry-run",   action="store_true",
                   help="Print arm commands and skip audio sends — no robot contact")
    p.add_argument("--test-only", action="store_true",
                   help="Weight-ramp test only — no audio process, no gestures")
    p.add_argument("--iface",     default=NETWORK_IFACE,
                   help=f"Network interface (default: {NETWORK_IFACE})")
    args = p.parse_args()

    if not args.test_only and args.wav is None:
        p.error("wav path is required unless --test-only is set")

    run(
        wav_path     = args.wav or "",
        dry_run      = args.dry_run,
        test_only    = args.test_only,
        iface        = args.iface,
        gesture_path = args.gesture,
    )

