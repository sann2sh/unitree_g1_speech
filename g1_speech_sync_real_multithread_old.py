# #!/usr/bin/env python3
# """
# g1_speech_sync_real.py
# Real-robot deployment of G1 23DOF speech-synced gesture system.

# Changes from sim (g1_speech_sync_silence_detection.py):
#   1. Topic: rt/arm_sdk  (NOT rt/lowcmd — legs stay under balance controller)
#   2. PD:    mode=1 + kp/kd per motor cmd; onboard loop computes torque
#   3. Thread: dedicated CTRL_HZ loop, decoupled from audio/scheduler
#   4. Weight: motor_cmd[29].q ramp 0→1 before gestures, 1→0 on exit
#   5. Wrists: motor_cmd[19]/[26] explicitly held at 0.0 rad

# Pre-run checklist (enforce before running):
#   [ ] Run check_lowstate.py and confirm mode_machine == 1
#   [ ] Robot hoisted / on a stand — feet clear of ground
#   [ ] Someone physically present with power-button access
#   [ ] Run with --dry-run first (no actual DDS publishing)
#   [ ] Run with --test-only second (weight ramp, no gestures)
#   [ ] Start gains at KP=40 / KD=3 and increase slowly
# """

import sys
import time
import random
import threading
import argparse
import numpy as np
import wave
import audioop

# ── unitree_sdk2py ─────────────────────────────────────────────────────────────
try:
    from unitree_sdk2py.core.channel import (
        ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize
    )
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
    from unitree_sdk2py.utils.crc import CRC
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    from unitree_sdk2py.b2.robot_state.robot_state_client import RobotStateClient
    _SDK_OK = True
except ImportError as e:
    print(f"[ERROR] unitree_sdk2py not found: {e}")
    print("        pip install unitree_sdk2py")
    _SDK_OK = False


# ─────────────────────────────────────────────────────────────────────────────
#  Configuration — edit before running
# ─────────────────────────────────────────────────────────────────────────────
NETWORK_IFACE        = "enp4s0"   # G1 Ethernet interface on your PC
CTRL_HZ              = 200      # control loop Hz (robot supports up to 500)

# Conservative gains — start here, tune upward only after hoist testing
KP_ARM               = 40.0    # sim used 100; REAL robot starts at 40
KD_ARM               = 3.0     # sim used 5;   REAL robot starts at 3

WEIGHT_RAMP_UP_SEC   = 3.0     # seconds: 0 → 1 (smooth arm handover)
WEIGHT_RAMP_DOWN_SEC = 2.0     # seconds: 1 → 0 (smooth arm return)
# ─────────────────────────────────────────────────────────────────────────────


# ─────────────────────────────────────────────────────────────────────────────
#  Joint index table — G1 23DOF (mode_machine = 1)
#  Source: Unitree G1 Developer Guide, Section 4 Table
# ─────────────────────────────────────────────────────────────────────────────
JOINT_INDEX = {
    # Left arm
    "left_shoulder_pitch_joint":  15,
    "left_shoulder_roll_joint":   16,
    "left_shoulder_yaw_joint":    17,
    "left_elbow_joint":           18,
    "left_wrist_roll_joint":      19,   # held at 0 — not in gesture dicts
    # Right arm
    "right_shoulder_pitch_joint": 22,
    "right_shoulder_roll_joint":  23,
    "right_shoulder_yaw_joint":   24,
    "right_elbow_joint":          25,
    "right_wrist_roll_joint":     26,   # held at 0 — not in gesture dicts
}
WRIST_JOINTS = {"left_wrist_roll_joint", "right_wrist_roll_joint"}
WEIGHT_IDX   = 29   # motor_cmd[29].q = engagement weight (0.0–1.0)


# ─────────────────────────────────────────────────────────────────────────────
#  Audio / gesture constants — identical to sim
# ─────────────────────────────────────────────────────────────────────────────
FRAME_DURATION    = 0.020
SILENCE_THRESHOLD = 0.05
MIN_SILENCE_DUR   = 0.50  # Increased from 0.20 to prevent rapid jerks between bursts
MIN_SPEECH_DUR    = 0.15

SPEECH_GESTURES = [
    "handsbothup", "handsbothup_soft", "handsjoinedup", "handsjoinedmid",
    "bothoutdown",  "bothforward",      "leftoutdown",   "rightoutdown",
    "leftuprightdown", "rightupleftdown", "leftindown",  "rightindown",
    "thinking",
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
#  detect_gesture_timeline — unchanged from sim
# ─────────────────────────────────────────────────────────────────────────────
def detect_gesture_timeline(audio_data, sr):
    if audio_data.ndim > 1:
        audio_data = audio_data.mean(axis=1)
    frame_len = int(sr * FRAME_DURATION)
    n_frames  = len(audio_data) // frame_len
    rms = np.array([
        np.sqrt(np.mean(audio_data[i*frame_len:(i+1)*frame_len] ** 2))
        for i in range(n_frames)
    ])
    is_speech = rms > SILENCE_THRESHOLD

    # merge short silences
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

    # collect speech bursts
    min_speech_frames = max(1, int(MIN_SPEECH_DUR / FRAME_DURATION))
    bursts   = []
    in_burst = False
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

    # build timeline
    pool      = list(SPEECH_GESTURES)
    last_pick = None
    timeline  = []
    for start_sec, end_sec in bursts:
        choices = [g for g in pool if g != last_pick]
        pick    = random.choice(choices)
        last_pick = pick
        
        # Only add initial neutral if we don't start right at 0
        if not timeline and start_sec > 0.05:
            timeline.append((0.0, "neutral"))
            
        timeline.append((round(start_sec, 3), pick))
        timeline.append((round(end_sec,   3), "neutral"))
        
    if not timeline:
        timeline.append((0.0, "neutral"))

    print(f"\n[PAUSE] {len(bursts)} speech burst(s) detected → {len(bursts)} gestures")
    for t, g in timeline:
        print(f"        {t:7.3f}s  {g}")
    return timeline


# ─────────────────────────────────────────────────────────────────────────────
#  LowCmd helpers
# ─────────────────────────────────────────────────────────────────────────────
_crc_calc = CRC() if _SDK_OK else None

def _make_cmd() -> "LowCmd_":
    """Return a zeroed LowCmd_ with all motors disabled."""
    cmd = unitree_hg_msg_dds__LowCmd_()  # default-initialized (all zeros)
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
#  ArmController — real robot
# ─────────────────────────────────────────────────────────────────────────────
class ArmControllerReal:
    def __init__(self, pub, dry_run: bool = False):
        self._pub     = pub
        self._dry_run = dry_run
        self._lock    = threading.Lock()
        # Start at neutral; wrists locked at 0
        self._target  = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}
        self._current = dict(self._target)  # Current interpolated positions
        self._weight  = 0.0
        self._kp      = KP_ARM
        self._kd      = KD_ARM

    # ── same public API as the sim ArmController ──────────────────────────────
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

    # ── called at CTRL_HZ from the control thread ─────────────────────────────
    def step(self):
        with self._lock:
            target = dict(self._target)
            weight = self._weight
            kp     = self._kp
            kd     = self._kd

        # Interpolate current towards target to prevent jerks
        # Max velocity: 0.4 rad/s (at 200 Hz)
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
            # Print a sampled summary (2% of the time) so the terminal is readable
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
#  Dedicated control thread — CTRL_HZ, completely decoupled from audio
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
#  Weight ramp (blocking — runs on caller's thread while control thread fires)
# ─────────────────────────────────────────────────────────────────────────────
def ramp_weight(arm: ArmControllerReal, from_w: float, to_w: float, duration: float):
    steps = max(1, int(duration * CTRL_HZ))
    dt    = duration / steps
    for i in range(steps + 1):
        arm.set_weight(from_w + (to_w - from_w) * i / steps)
        time.sleep(dt)


# ─────────────────────────────────────────────────────────────────────────────
#  WAV loader — uses stdlib only (matches working_audio_play.py)
# ─────────────────────────────────────────────────────────────────────────────
TARGET_RATE  = 16000
TARGET_WIDTH = 2       # 16-bit

def load_and_convert_wav(path: str):
    """Load WAV, convert to 16kHz mono 16-bit PCM. Returns (pcm_bytes, duration, float_data_for_analysis)."""
    print(f"[WAV ] Loading: {path}")
    with wave.open(path, "rb") as wf:
        src_channels = wf.getnchannels()
        src_rate     = wf.getframerate()
        src_width    = wf.getsampwidth()
        n_frames     = wf.getnframes()
        raw_pcm      = wf.readframes(n_frames)

    src_duration = n_frames / src_rate
    print(f"[WAV ] Detected: {src_channels}ch  {src_rate} Hz  "
          f"{src_width * 8}-bit  {n_frames} frames  → {src_duration:.3f}s")

    # 1. Normalise to 16-bit
    if src_width != TARGET_WIDTH:
        raw_pcm   = audioop.lin2lin(raw_pcm, src_width, TARGET_WIDTH)
        src_width = TARGET_WIDTH

    # 2. Downmix to mono
    if src_channels == 2:
        raw_pcm      = audioop.tomono(raw_pcm, TARGET_WIDTH, 0.5, 0.5)
        src_channels = 1
    elif src_channels > 2:
        step    = src_channels * TARGET_WIDTH
        raw_pcm = bytes(
            b for i in range(0, len(raw_pcm), step)
            for b in raw_pcm[i : i + TARGET_WIDTH]
        )
        src_channels = 1

    # 3. Resample to 16 kHz
    if src_rate != TARGET_RATE:
        raw_pcm, _ = audioop.ratecv(
            raw_pcm, TARGET_WIDTH, src_channels,
            src_rate, TARGET_RATE, None,
        )

    print(f"[WAV ] Converted: 1ch  {TARGET_RATE} Hz  16-bit  {len(raw_pcm)} bytes")

    # Also produce float array for gesture timeline analysis
    int_data   = np.frombuffer(raw_pcm, dtype=np.int16)
    float_data = int_data.astype(np.float64) / 32768.0

    return raw_pcm, src_duration, float_data


# ─────────────────────────────────────────────────────────────────────────────
#  AudioPlayer — matches working_audio_play.py approach exactly
# ─────────────────────────────────────────────────────────────────────────────
CHUNK_BYTES       = 96000   # 3s of audio at 16kHz/16-bit/mono
CHUNK_SEND_INTERVAL = 1.0   # rate-limit between sends
DRAIN_GRACE_SEC   = 0.5     # extra wait for hw buffer to drain

class AudioPlayer:
    def __init__(self, pcm_bytes: bytes, duration: float):
        self.pcm_bytes = pcm_bytes
        self.duration  = duration
        self.is_playing = False
        self.start_time = None
        self._thread    = None

        # Initialize Robot Audio Client
        self.audio_client = AudioClient()
        self.audio_client.SetTimeout(10.0)
        self.audio_client.Init()

    def play(self):
        self.is_playing = True
        self.start_time = time.time()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        total     = len(self.pcm_bytes)
        stream_id = str(int(time.time() * 1000))
        n_chunks  = (total + CHUNK_BYTES - 1) // CHUNK_BYTES

        print(f"[AUDIO] Streaming {self.duration:.2f}s  ({total} bytes, {n_chunks} chunks)")

        # Send all chunks with rate-limiting (matches working_audio_play.py)
        offset    = 0
        chunk_idx = 0
        while offset < total:
            chunk  = self.pcm_bytes[offset : offset + CHUNK_BYTES]
            ret, _ = self.audio_client.PlayStream("gesture_app", stream_id, chunk)

            if ret != 0:
                print(f"[AUDIO] Chunk {chunk_idx} failed (code={ret}) — aborting stream.")
                break

            offset    += CHUNK_BYTES
            chunk_idx += 1

            if offset < total:
                time.sleep(CHUNK_SEND_INTERVAL)

        # Wait for full audio duration to elapse before marking done
        deadline  = self.start_time + self.duration + DRAIN_GRACE_SEC
        wait_secs = deadline - time.time()
        if wait_secs > 0:
            print(f"[AUDIO] All chunks sent. Waiting {wait_secs:.1f}s for playback to finish...")
            time.sleep(wait_secs)

        self.audio_client.PlayStop("gesture_app")
        self.is_playing = False
        print("[AUDIO] Done")

    @property
    def elapsed(self) -> float:
        return time.time() - self.start_time if self.start_time else 0.0

    def wait(self):
        if self._thread:
            self._thread.join()


# ─────────────────────────────────────────────────────────────────────────────
#  GestureScheduler — unchanged from sim
# ─────────────────────────────────────────────────────────────────────────────
class GestureScheduler:
    def __init__(self, timeline, arm, audio):
        self.timeline = sorted(timeline, key=lambda x: x[0])
        self.arm      = arm
        self.audio    = audio
        self._next    = 0

    def update(self):
        t = self.audio.elapsed
        while (self._next < len(self.timeline) and
               t >= self.timeline[self._next][0]):
            _, gesture = self.timeline[self._next]
            self.arm.set_gesture(gesture)
            self._next += 1


# ─────────────────────────────────────────────────────────────────────────────
#  LowState subscriber — mode_machine check + live joint pos readback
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
#  Main
# ─────────────────────────────────────────────────────────────────────────────
def run(wav_path: str, dry_run: bool, test_only: bool, iface: str):
    if not _SDK_OK:
        sys.exit("[ERROR] Cannot run without unitree_sdk2py.")

    # ── 1. Init DDS ──────────────────────────────────────────────────────────
    print(f"\n[INIT] DDS on interface '{iface}' …")
    ChannelFactoryInitialize(0, iface)
    print("[INIT] Disabling default G1 arm service...")
    rsc = RobotStateClient()
    rsc.SetTimeout(10.0)
    rsc.Init()
    rsc.ServiceSwitch("g1_arm_example", 0) 
    time.sleep(1.0)
    time.sleep(0.5)

    # ── 2. Subscribe & verify mode_machine ───────────────────────────────────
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
        # mode_machine=4 observed on some G1 units — arm joint indices 15-19, 22-26
        # are the same as 23DOF; g1_arm5_sdk_dds_example.py confirmed working on this robot.
        print("⚠ (mode=4, treating as 23DOF — arm indices 15-19, 22-26 apply)")
    elif mm == 2:
        print("✗  → 29DOF mode! Joint indices 19-26 shift — abort and recheck guide.")
        sys.exit(1)
    else:
        print(f"✗  → unexpected value {mm} — abort.")
        sys.exit(1)

    print("[CHECK] Current arm joint positions from lowstate:")
    for jname, pos in monitor.joint_pos.items():
        neutral_pos = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}.get(jname, 0.0)
        delta       = pos - neutral_pos
        flag        = "  ← LARGE OFFSET, note this" if abs(delta) > 0.5 else ""
        print(f"         {jname:35s}  q={pos:+.4f} rad  (Δ neutral={delta:+.4f}){flag}")

    if dry_run:
        print("\n[DRY-RUN] Will print sampled commands; nothing published to robot.")

    # ── 3. Create publisher ───────────────────────────────────────────────────
    pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
    pub.Init()
    time.sleep(0.2)

    arm       = ArmControllerReal(pub, dry_run=dry_run)
    stop_ctrl = threading.Event()

    # ── 4. Start control thread (weight=0, robot idle) ────────────────────────
    ctrl_thread = threading.Thread(
        target=_control_loop, args=(arm, stop_ctrl), daemon=True
    )
    ctrl_thread.start()
    print(f"[CTRL] Control thread @ {CTRL_HZ} Hz started (weight=0.0, robot idle)")

    try:
        # ── Phase A: engagement-weight-only test ──────────────────────────────
        if test_only:
            print("\n[TEST] Engagement-weight test — no gestures will execute.")
            input("       Confirm robot is HOISTED, then press Enter …\n       ")
            arm.set_gesture("neutral")

            print(f"[RAMP] 0 → 1 over {WEIGHT_RAMP_UP_SEC}s …")
            ramp_weight(arm, 0.0, 1.0, WEIGHT_RAMP_UP_SEC)
            print("[RAMP] Weight = 1.0  Arms now following SDK neutral pose")
            print("       Verify arms moved SMOOTHLY to neutral. No jerks? Good.")
            input("       Press Enter to ramp back down …\n       ")

            print(f"[RAMP] 1 → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
            ramp_weight(arm, 1.0, 0.0, WEIGHT_RAMP_DOWN_SEC)
            print("[TEST] Done. Arms returned to robot's own control.")
            return

        # ── Phase B: full speech-sync run ─────────────────────────────────────
        print(f"\n[AUDIO] Reading: {wav_path}")
        pcm_bytes, duration, float_data = load_and_convert_wav(wav_path)

        print("[PAUSE] Analysing audio …")
        timeline = detect_gesture_timeline(float_data, TARGET_RATE)
        audio    = AudioPlayer(pcm_bytes, duration)
        sched    = GestureScheduler(timeline, arm, audio)

        arm.set_gesture("neutral")
        input(
            f"\n[SAFETY] Confirm:\n"
            f"          [ ] Robot is HOISTED / on a stand\n"
            f"          [ ] Someone can cut power if needed\n"
            f"          [ ] Gains: KP={KP_ARM}  KD={KD_ARM}\n"
            f"         Press Enter to begin weight ramp …\n         "
        )

        # Ramp up
        print(f"[RAMP] 0 → 1 over {WEIGHT_RAMP_UP_SEC}s …")
        ramp_weight(arm, 0.0, 1.0, WEIGHT_RAMP_UP_SEC)
        print("[RAMP] Weight = 1.0  Arms under SDK control")

        # Brief settle time, then start
        time.sleep(1.0)
        print("[SYNC] Starting audio + gestures …")
        audio.play()

        # Scheduler loop — lightweight, separate from 200 Hz control thread
        while audio.is_playing or (audio.start_time and audio.elapsed < 0.1):
            sched.update()
            time.sleep(1.0 / 60)

        # Return to neutral, hold briefly
        arm.set_gesture("neutral")
        print("[SYNC] Playback complete. Holding neutral …")
        time.sleep(1.5)

    except KeyboardInterrupt:
        print("\n[ABORT] Ctrl-C — ramping weight down before exit …")

    finally:
        # Always ramp down
        with arm._lock:
            current_w = arm._weight
        print(f"[RAMP] {current_w:.2f} → 0 over {WEIGHT_RAMP_DOWN_SEC}s …")
        ramp_weight(arm, current_w, 0.0, WEIGHT_RAMP_DOWN_SEC)
        stop_ctrl.set()
        ctrl_thread.join(timeout=3.0)
        print("[DONE] Control thread stopped. Safe to power down or disconnect.")


# ─────────────────────────────────────────────────────────────────────────────
#  Entry point
# ─────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="G1 23DOF real-robot speech-sync gesture system"
    )
    p.add_argument("wav",         nargs="?", default=None, help="Path to WAV file")
    p.add_argument("--dry-run",   action="store_true",
                   help="Print commands without publishing to the robot")
    p.add_argument("--test-only", action="store_true",
                   help="Weight-ramp test only — no audio, no gestures")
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