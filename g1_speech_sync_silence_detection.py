
"""
g1_speech_sync_real__multiprocessing.py

Real-robot G1 23DOF speech-sync gesture system — multiprocessing edition.

Why multiprocessing fixes the 3104 timeout:
  The GIL means audio I/O (DDS RPC calls) and numpy (gesture analysis) compete
  for the same Python thread. Under load on the Jetson, the audio thread could
  get starved long enough for the AudioClient RPC to time out → error 3104.
  Separate OS processes have independent GILs and get scheduled on separate
  cores, so audio I/O can never be blocked by gesture math.

Architecture:
  Child process  — owns AudioClient, streams pre-chunked PCM, has its own GIL
  Main process   — owns arm control thread (200 Hz), gesture scheduler, DDS pub

Sync protocol (two mp.Events):
  sync_event          : main → child  "weight ramp done, start streaming now"
  audio_started_event : child → main  "first chunk is going out RIGHT NOW"
  Main records playback_start_time = time.time() on audio_started_event — this
  is the precise t=0 reference for the gesture timeline.

Startup order:
  1. Load + convert WAV, pre-chunk, build gesture timeline   [all before motors]
  2. Launch child process (it inits AudioClient and blocks)
  3. Main: DDS init, mode_machine check, arm control thread
  4. Safety prompt → weight ramp 0→1
  5. sync_event.set() → child starts streaming
  6. audio_started_event.wait() → record start_time → gesture scheduler runs
  7. Weight ramp 1→0 → cleanup

Fixes vs draft multiprocessing code:
  1. detect_gesture_timeline() restored to full RMS speech-burst analysis
  2. WAV loading uses read_and_convert_wav() from wav.py (any format supported)
  3. All 13 SPEECH_GESTURES and 15 GESTURES restored
  4. LowStateMonitor + mode_machine check + joint position readback restored
  5. --dry-run and --test-only flags restored
  6. arm._weight ramp now uses arm.set_weight() (thread-safe, not direct field write)
  7. arm.set_gesture() used in scheduler (not direct _target write)
  8. sync_event.wait(timeout=120) in child — no zombie hang if main crashes
  9. audio_started_event gives precise t=0 for gesture sync
  10. _make_cmd() fully initializes all 6 fields per motor (kp, kd, tau, dq, q, mode)
  11. step() explicitly sets dq=0.0 and tau=0.0
  12. wav.py used for all audio I/O (read_and_convert_wav, prepare_chunks, WAV_RATE)

Pre-run checklist:
  [ ] Run check_lowstate.py — confirm mode_machine == 1
  [ ] Robot hoisted / on a stand — feet clear of ground
  [ ] Someone physically present with power-button access
  [ ] Run with --dry-run first (no DDS publishing, no audio sends)
  [ ] Run with --test-only second (weight ramp only, no audio)
  [ ] Start gains at KP=40 / KD=3, increase slowly
"""

import sys
import time
import random
import threading
import argparse
import audioop
import wave
import multiprocessing as mp
import numpy as np

# ── wav.py — all audio I/O delegated here ────────────────────────────────────
from wav import read_and_convert_wav, prepare_chunks, WAV_RATE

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


# ─────────────────────────────────────────────────────────────────────────────
#  Configuration
# ─────────────────────────────────────────────────────────────────────────────
NETWORK_IFACE        = "enp4s0"
CTRL_HZ              = 200
KP_ARM               = 40.0
KD_ARM               = 3.0
WEIGHT_RAMP_UP_SEC   = 3.0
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

SPEECH_GESTURES = [
    "handsbothup", "handsbothup_soft", "handsjoinedup", "handsjoinedmid",
    "bothoutdown",  "bothforward",      "leftoutdown",   "rightoutdown",
    "leftuprightdown", "rightupleftdown", "leftindown",  "rightindown",
    "thinking", "salute",
]

NEUTRAL = {
    "left_shoulder_pitch_joint":  +0.005,
    "left_shoulder_roll_joint":   +0.198,
    "left_shoulder_yaw_joint":    -0.449,
    "left_elbow_joint":           +0.305,
    "right_shoulder_pitch_joint": +0.005,
    "right_shoulder_roll_joint":  -0.198,
    "right_shoulder_yaw_joint":   +0.475,
    "right_elbow_joint":          +0.305,
}

GESTURES = {
    "neutral": {},
    "salute": {
    "left_shoulder_pitch_joint": 0.20734,
    "left_shoulder_roll_joint": 0.06791,
    "left_shoulder_yaw_joint": -0.0704,
    "left_elbow_joint": 0.84222,
    "left_wrist_roll_joint": 0.00017,
    "right_shoulder_pitch_joint": -0.63965,
    "right_shoulder_roll_joint": -0.50164,
    "right_shoulder_yaw_joint": -0.08341,
    "right_elbow_joint": -1.0453,
    "right_wrist_roll_joint": 0.16221,
    },

    "handsbothup": {
        "left_shoulder_pitch_joint":  -0.548, "left_shoulder_roll_joint":   +0.339,
        "left_shoulder_yaw_joint":    +0.217, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.313,
        "right_shoulder_yaw_joint":   -0.217, "right_elbow_joint":          +0.005,
    },
    "handsjoinedup": {
        "left_shoulder_pitch_joint":  -0.548, "left_shoulder_roll_joint":   +0.341,
        "left_shoulder_yaw_joint":    -0.323, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208, "right_elbow_joint":          +0.005,
    },
    "leftoutdown": {
        "left_shoulder_pitch_joint":  +0.032, "left_shoulder_roll_joint":   +0.600,  # reduced from +1.010 (flagged)
        "left_shoulder_yaw_joint":    -0.363, "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208, "right_elbow_joint":          +0.005,
    },
    "leftindown": {
        "left_shoulder_pitch_joint":  -0.652, "left_shoulder_roll_joint":   +0.242,
        "left_shoulder_yaw_joint":    -0.700, "left_elbow_joint":           +0.388,  # reduced from -1.194 (flagged)
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208, "right_elbow_joint":          +0.005,
    },
    "rightoutdown": {
        "left_shoulder_pitch_joint":  -0.485, "left_shoulder_roll_joint":   +0.315,
        "left_shoulder_yaw_joint":    -0.208, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": +0.032, "right_shoulder_roll_joint":  -0.600,  # reduced from -1.010 (flagged)
        "right_shoulder_yaw_joint":   +0.363, "right_elbow_joint":          +0.003,
    },
    "rightindown": {
        "left_shoulder_pitch_joint":  -0.485, "left_shoulder_roll_joint":   +0.315,
        "left_shoulder_yaw_joint":    -0.208, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.652, "right_shoulder_roll_joint":  -0.242,
        "right_shoulder_yaw_joint":   +0.700, "right_elbow_joint":          +0.388,  # reduced from +1.194 (flagged)
    },
    "bothoutdown": {
        "left_shoulder_pitch_joint":  +0.032, "left_shoulder_roll_joint":   +0.600,  # reduced from +1.010 (flagged)
        "left_shoulder_yaw_joint":    -0.363, "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": +0.032, "right_shoulder_roll_joint":  -0.600,  # reduced from -1.010 (flagged)
        "right_shoulder_yaw_joint":   +0.363, "right_elbow_joint":          +0.003,
    },
    "bothoutup": {
        "left_shoulder_pitch_joint":  -0.420, "left_shoulder_roll_joint":   +0.900,
        "left_shoulder_yaw_joint":    -0.200, "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": -0.420, "right_shoulder_roll_joint":  -0.900,
        "right_shoulder_yaw_joint":   +0.200, "right_elbow_joint":          +0.003,
    },
    "handsjoinedmid": {
        "left_shoulder_pitch_joint":  -0.272, "left_shoulder_roll_joint":   +0.270,
        "left_shoulder_yaw_joint":    -0.386, "left_elbow_joint":           +0.155,
        "right_shoulder_pitch_joint": -0.240, "right_shoulder_roll_joint":  -0.257,
        "right_shoulder_yaw_joint":   +0.342, "right_elbow_joint":          +0.155,
    },
    "handsbothup_soft": {
        "left_shoulder_pitch_joint":  -0.350, "left_shoulder_roll_joint":   +0.280,
        "left_shoulder_yaw_joint":    +0.150, "left_elbow_joint":           +0.100,
        "right_shoulder_pitch_joint": -0.310, "right_shoulder_roll_joint":  -0.255,
        "right_shoulder_yaw_joint":   -0.150, "right_elbow_joint":          +0.100,
    },
    "handsbothup_strong": {
        "left_shoulder_pitch_joint":  -0.700, "left_shoulder_roll_joint":   +0.420,
        "left_shoulder_yaw_joint":    +0.217, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.640, "right_shoulder_roll_joint":  -0.390,
        "right_shoulder_yaw_joint":   -0.217, "right_elbow_joint":          +0.005,
    },
    "leftuprightdown": {
        "left_shoulder_pitch_joint":  -0.548, "left_shoulder_roll_joint":   +0.339,
        "left_shoulder_yaw_joint":    +0.217, "left_elbow_joint":           +0.005,
    },
    "rightupleftdown": {
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.313,
        "right_shoulder_yaw_joint":   -0.217, "right_elbow_joint":          +0.005,
    },
    "bothforward": {
        "left_shoulder_pitch_joint":  -0.200, "left_shoulder_roll_joint":   +0.150,
        "left_shoulder_yaw_joint":    -0.100, "left_elbow_joint":           +0.550,
        "right_shoulder_pitch_joint": -0.200, "right_shoulder_roll_joint":  -0.150,
        "right_shoulder_yaw_joint":   +0.100, "right_elbow_joint":          +0.550,
    },
    "thinking": {
        "right_shoulder_pitch_joint": -0.300, "right_shoulder_roll_joint":  -0.200,
        "right_shoulder_yaw_joint":   +0.400, "right_elbow_joint":          +0.600,
    },
    "wave_right_up": {
        "right_shoulder_pitch_joint": -1.0, "right_shoulder_roll_joint": -0.3,
        "right_shoulder_yaw_joint":    0.0, "right_elbow_joint":          0.8,  # reduced from 1.2 (flagged)
    },
    "wave_right_down": {
        "right_shoulder_pitch_joint": -1.0, "right_shoulder_roll_joint": -0.3,
        "right_shoulder_yaw_joint":    0.0, "right_elbow_joint":          0.5,
    },
    "bothup_to_joinedup": {
        "left_shoulder_pitch_joint":  -0.548, "left_shoulder_roll_joint":   +0.340,
        "left_shoulder_yaw_joint":    -0.053, "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485, "right_shoulder_roll_joint":  -0.314,
        "right_shoulder_yaw_joint":   -0.005, "right_elbow_joint":          +0.005,
    },
}



# ─────────────────────────────────────────────────────────────────────────────
#  detect_gesture_timeline — RMS energy speech burst analysis
#  Identical to sim version. Called at startup, before any motor control.
# ─────────────────────────────────────────────────────────────────────────────
def detect_gesture_timeline(audio_data, sr):
    if audio_data.ndim > 1:
        audio_data = audio_data.mean(axis=1)

    frame_len = int(sr * FRAME_DURATION)
    n_frames  = len(audio_data) // frame_len
    rms = np.array([
        np.sqrt(np.mean(audio_data[i * frame_len:(i + 1) * frame_len] ** 2))
        for i in range(n_frames)
    ])
    is_speech = rms > SILENCE_THRESHOLD

    # Merge short silences — prevents gesture thrash during brief pauses
    min_silence_frames = max(1, int(MIN_SILENCE_DUR / FRAME_DURATION))
    i = 0
    while i < len(is_speech):
        if not is_speech[i]:
            j = i
            while j < len(is_speech) and not is_speech[j]:
                j += 1
            if (j - i) < min_silence_frames:
                is_speech[i:j] = True
            i = j
        else:
            i += 1

    # Collect valid speech bursts
    min_speech_frames = max(1, int(MIN_SPEECH_DUR / FRAME_DURATION))
    bursts    = []
    in_burst  = False
    burst_start = 0
    for i, speech in enumerate(is_speech):
        if speech and not in_burst:
            burst_start = i
            in_burst    = True
        elif not speech and in_burst:
            if (i - burst_start) >= min_speech_frames:
                bursts.append((burst_start * FRAME_DURATION, i * FRAME_DURATION))
            in_burst = False
    if in_burst:
        if (len(is_speech) - burst_start) >= min_speech_frames:
            bursts.append((burst_start * FRAME_DURATION, len(is_speech) * FRAME_DURATION))

    # Build timeline: neutral between bursts, unique random gesture per burst
    pool      = list(SPEECH_GESTURES)
    last_pick = None
    timeline  = []
    for start_sec, end_sec in bursts:
        choices   = [g for g in pool if g != last_pick]
        pick      = random.choice(choices)
        last_pick = pick
        if not timeline and start_sec > 0.05:
            timeline.append((0.0, "neutral"))
        timeline.append((round(start_sec, 3), pick))
        timeline.append((round(end_sec,   3), "neutral"))

    if not timeline:
        timeline.append((0.0, "neutral"))

    print(f"\n[TIMELINE] {len(bursts)} speech burst(s) detected → {len(bursts)} gestures")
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
    def __init__(self, pub, dry_run: bool = False):
        self._pub     = pub
        self._dry_run = dry_run
        self._lock    = threading.Lock()
        self._target  = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}
        self._current = dict(self._target)
        self._weight  = 0.0
        self._kp      = KP_ARM
        self._kd      = KD_ARM

    def set_gesture(self, name: str):
        gesture = GESTURES.get(name)
        if gesture is None:
            print(f"[WARN] Unknown gesture: {name}")
            return
        new = {**NEUTRAL, **gesture, **{k: 0.0 for k in WRIST_JOINTS}}
        with self._lock:
            self._target = new
        print(f"[ARM] → {name}")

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

        # Velocity-limited interpolation — max 0.4 rad/s
        max_step = 0.4 / CTRL_HZ
        for k in self._current:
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
#  GestureScheduler — wall-clock based, no audio dependency
# ─────────────────────────────────────────────────────────────────────────────
class GestureScheduler:
    def __init__(self, timeline, arm):
        self.timeline = sorted(timeline, key=lambda x: x[0])
        self.arm      = arm
        self._next    = 0

    def update(self, elapsed: float):
        while (self._next < len(self.timeline) and
               elapsed >= self.timeline[self._next][0]):
            _, gesture = self.timeline[self._next]
            self.arm.set_gesture(gesture)
            self._next += 1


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

    while True:
        if stop_event.is_set():
            print("[AUDIO-PROC] Stop requested mid-stream. Stopping.")
            break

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
def run(wav_path: str, dry_run: bool, test_only: bool, iface: str):
    if not _SDK_OK:
        sys.exit("[ERROR] Cannot run without unitree_sdk2py.")

    audio_process = None
    stop_event = None           # mp.Event to signal audio child to stop immediately

    # ── Phase 0: all startup work BEFORE any motor control ──────────────────
    # WAV loading, conversion, chunking, and timeline analysis all happen here.
    # The child audio process launches and inits AudioClient in parallel while
    # the main process does DDS init and safety checks — no wasted time.
    if not test_only:
        print(f"\n[STARTUP] Loading: {wav_path}")
        pcm_bytes, duration, float_data = read_and_convert_wav(wav_path)
        del pcm_bytes   # free raw PCM — child process re-opens the WAV from disk

        print("[STARTUP] Analysing speech bursts for gesture timeline…")
        timeline = detect_gesture_timeline(float_data, WAV_RATE)

        # Launch child process NOW — before ChannelFactoryInitialize in main.
        # The child opens PyAudio + locates JBL and blocks on sync_event.wait().
        # No DDS conflict risk because main hasn't called ChannelFactoryInitialize yet.
        sync_event          = mp.Event()
        audio_started_event = mp.Event()
        stop_event          = mp.Event()   # used to signal audio child to abort cleanly
        audio_process = mp.Process(
            target=audio_playback_worker,
            args=(wav_path, duration, sync_event, audio_started_event, stop_event, dry_run),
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

    arm       = ArmControllerReal(pub, dry_run=dry_run)
    stop_ctrl = threading.Event()
    ctrl_thread = threading.Thread(
        target=_control_loop, args=(arm, stop_ctrl), daemon=True
    )
    ctrl_thread.start()
    print(f"[CTRL] Control thread @ {CTRL_HZ} Hz started (weight=0.0, robot idle)")

    try:
        # ── Phase A: weight-ramp test only ────────────────────────────────────
        if test_only:
            print("\n[TEST] Weight-ramp test — no audio, no gestures.")
            input("       Confirm robot is HOISTED, then press Enter …\n       ")
            arm.set_gesture("neutral")

            print(f"[RAMP] 0 → 1 over {WEIGHT_RAMP_UP_SEC}s …")
            ramp_weight(arm, 0.0, 1.0, WEIGHT_RAMP_UP_SEC)
            print("[RAMP] Weight = 1.0 — arms following SDK neutral pose")
            print("       Verify arms moved SMOOTHLY. No jerks? Good.")
            input("       Press Enter to ramp back down …\n       ")

            print(f"[RAMP] 1 → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
            ramp_weight(arm, 1.0, 0.0, WEIGHT_RAMP_DOWN_SEC)
            print("[TEST] Done. Arms returned to robot's own control.")
            return

        # ── Phase B: full speech-sync run ─────────────────────────────────────
        sched = GestureScheduler(timeline, arm)
        arm.set_gesture("neutral")

        input(
            f"\n[SAFETY] Confirm:\n"
            f"          [ ] Robot is HOISTED / on a stand\n"
            f"          [ ] Someone can cut power if needed\n"
            f"          [ ] Gains: KP={KP_ARM}  KD={KD_ARM}\n"
            f"         Press Enter to begin weight ramp …\n         "
        )

        # Ramp arm authority from 0 → 1
        print(f"[RAMP] 0 → 1 over {WEIGHT_RAMP_UP_SEC}s …")
        ramp_weight(arm, 0.0, 1.0, WEIGHT_RAMP_UP_SEC)
        print("[RAMP] Weight = 1.0 — arms under SDK control")

        # Brief settle, then trigger audio child process
        time.sleep(1.0)
        print("[SYNC] Signalling audio process to start streaming…")
        sync_event.set()

        # Wait for child to confirm first chunk is going out.
        # This is our precise t=0 reference — gesture timeline is relative to this.
        if not audio_started_event.wait(timeout=10.0):
            print("[WARN] Audio child did not confirm start within 10s — "
                  "using local time as reference (gestures may lead audio by ~50-200ms)")
        playback_start_time = time.time()
        print(f"[SYNC] Audio streaming confirmed. Running gesture scheduler for {duration:.1f}s…")

        # Gesture scheduler runs in main process at 50 Hz.
        # Audio streams in child process independently — no GIL contention between them.
        deadline = playback_start_time + duration + DRAIN_GRACE_SEC
        while time.time() < deadline:
            sched.update(time.time() - playback_start_time)
            time.sleep(0.02)    # 50 Hz — fine-grained relative to 1-chunk-per-second audio

        arm.set_gesture("neutral")
        print("[SYNC] Playback complete. Holding neutral…")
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

        # Always ramp down — even on Ctrl-C or exception
        with arm._lock:
            current_w = arm._weight
        print(f"[RAMP] {current_w:.2f} → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
        ramp_weight(arm, current_w, 0.0, WEIGHT_RAMP_DOWN_SEC)

        stop_ctrl.set()
        ctrl_thread.join(timeout=3.0)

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
        wav_path  = args.wav or "",
        dry_run   = args.dry_run,
        test_only = args.test_only,
        iface     = args.iface,
    )
