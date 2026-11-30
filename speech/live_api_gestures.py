"""
## Documentation
Quickstart: https://github.com/google-gemini/cookbook/blob/main/quickstarts/Get_started_LiveAPI.py

Speech-to-speech Gemini Live API session with G1 arm gestures driven by
model tool calls (not transcript keyword matching).

## Setup

To install the dependencies for this script, run:

```
pip install google-genai pyaudio numpy
```

## Architecture (why it is built this way)

* asyncio loop (Gemini): mic -> Gemini, Gemini -> speaker, tool calls.
  Nothing in this loop ever blocks on the robot.
* GestureWorker thread: plays arm gestures. Requests are coalesced, so a burst
  of gesture calls never turns into a long backlog of stale motions.
* LocoWorker thread: locomotion, so "stop" is never stuck behind a gesture.

The microphone is streamed to Gemini *continuously*. While the robot is
speaking, the mic chunks are replaced with digital silence instead of being
dropped. Gemini's server-side voice activity detection (VAD) needs to hear the
silence after you stop talking to know your turn has ended. If the audio stream
simply stops, the model waits forever and never replies.
"""

import os
import sys
import asyncio
import argparse
import traceback
import subprocess
import json
import time
import threading
import queue

import numpy as np
import pyaudio


def _silence_alsa_errors():
    """Hide the harmless ALSA probe spam printed when PortAudio enumerates devices."""
    try:
        from ctypes import CFUNCTYPE, c_char_p, c_int, cdll

        handler_type = CFUNCTYPE(None, c_char_p, c_int, c_char_p, c_int, c_char_p)

        def _handler(filename, line, function, err, fmt):
            pass

        c_handler = handler_type(_handler)
        cdll.LoadLibrary("libasound.so.2").snd_lib_error_set_handler(c_handler)
        return c_handler  # keep a reference so it is never garbage collected
    except Exception:
        return None


_ALSA_ERROR_HANDLER = _silence_alsa_errors()


def find_device_index(p, name_substring, is_input=True):
    for i in range(p.get_device_count()):
        info = p.get_device_info_by_index(i)
        if name_substring.lower() in info.get("name", "").lower():
            if is_input and info.get("maxInputChannels", 0) > 0:
                return i
            if not is_input and info.get("maxOutputChannels", 0) > 0:
                return i
    return None


def setup_audio_devices():
    """
    Route audio through PulseAudio: default sink = JBL speaker, default source = DJI mic.

    The raw ALSA devices (hw:x,0) only accept 48 kHz, which caused
    "[Errno -9997] Invalid sample rate". PulseAudio resamples to Gemini's
    16 kHz input / 24 kHz output, and `pactl` volume control (set_volume tool,
    jblvol) applies to what we play.
    """
    def _set_default(kind, keywords):
        try:
            out = subprocess.check_output(
                ["pactl", "list", f"{kind}s", "short"], stderr=subprocess.DEVNULL, timeout=5
            ).decode()
        except Exception as e:
            print(f"[AUDIO] Could not list PulseAudio {kind}s ({e}); using system defaults.")
            return
        for line in out.strip().splitlines():
            low = line.lower()
            if any(k in low for k in keywords) and ".monitor" not in low:
                name = line.split()[1]
                subprocess.run(["pactl", f"set-default-{kind}", name],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)
                print(f"[AUDIO] Default {kind}: {name}")
                return
        print(f"[AUDIO] No PulseAudio {kind} matching {keywords}; using system default.")

    _set_default("sink", ["jbl", "flip"])
    _set_default("source", ["dji", "wireless_mic"])


from google import genai
from google.genai import types
from google.genai.types import Type

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

FORMAT = pyaudio.paInt16
CHANNELS = 1
SEND_SAMPLE_RATE = 16000
RECEIVE_SAMPLE_RATE = 24000
CHUNK_SIZE = 1024

MODEL = "models/gemini-3.8-live"

# ── Session / audio robustness tuning ───────────────────────────────────────
ECHO_TAIL_S = 0.8              # keep mic muted this long after the last speaker chunk
MIC_QUEUE_MAX = 20             # ~1.3 s of mic audio buffered towards Gemini
SEND_TIMEOUT_S = 5.0           # a websocket send slower than this = dead session
RECONNECT_BACKOFF_BASE = 2.0
RECONNECT_BACKOFF_MAX = 30.0
MAX_CONSECUTIVE_FAILURES = 8   # give up after this many short-lived/failed sessions

GESTURE_NAMES = [
    "release arm", "shake hand", "high five", "hug", "high wave", "clap",
    "face wave", "left kiss", "heart", "right heart", "hands up", "x-ray",
    "right hand up", "reject", "right kiss", "two-hand kiss",
    "namaste", "salute"
]

LOCOMOTION_ACTIONS = [
    "move forward", "move backward", "move left", "move right",
    "rotate left", "rotate right", "stop"
]

LOCO_VELOCITY_MAP = {
    "move forward":  (0.3, 0.0, 0.0),
    "move backward": (-0.3, 0.0, 0.0),
    "move left":     (0.0, 0.3, 0.0),
    "move right":    (0.0, -0.3, 0.0),
    "rotate left":   (0.0, 0.0, 1),
    "rotate right":  (0.0, 0.0, -1),
    "stop":          (0.0, 0.0, 0.0),
}

# ── arm_sdk constants ────────────────────────────────────────────────────────

CONTROL_DT = 0.02
KP_REPLAY = 40.0
KD_REPLAY = 1.0
WEIGHT_FADE_DURATION = 1.5
GOTO_START_DURATION = 3.0

class _J:
    LeftShoulderPitch  = 15
    LeftShoulderRoll   = 16
    LeftShoulderYaw    = 17
    LeftElbow          = 18
    LeftWristRoll      = 19
    RightShoulderPitch = 22
    RightShoulderRoll  = 23
    RightShoulderYaw   = 24
    RightElbow         = 25
    RightWristRoll     = 26
    WaistYaw           = 12
    ArmSdkEnable       = 29

ARM_JOINTS = [
    _J.LeftShoulderPitch, _J.LeftShoulderRoll,
    _J.LeftShoulderYaw, _J.LeftElbow, _J.LeftWristRoll,
    _J.RightShoulderPitch, _J.RightShoulderRoll,
    _J.RightShoulderYaw, _J.RightElbow, _J.RightWristRoll,
    _J.WaistYaw,
]

JOINT_NAME_TO_INDEX = {
    "left_shoulder_pitch_joint": _J.LeftShoulderPitch,
    "left_shoulder_roll_joint": _J.LeftShoulderRoll,
    "left_shoulder_yaw_joint": _J.LeftShoulderYaw,
    "left_elbow_joint": _J.LeftElbow,
    "left_wrist_roll_joint": _J.LeftWristRoll,
    "right_shoulder_pitch_joint": _J.RightShoulderPitch,
    "right_shoulder_roll_joint": _J.RightShoulderRoll,
    "right_shoulder_yaw_joint": _J.RightShoulderYaw,
    "right_elbow_joint": _J.RightElbow,
    "right_wrist_roll_joint": _J.RightWristRoll,
}


class CustomGesturePlayer:
    """Plays custom gestures (single-frame poses and multi-frame motions) via arm_sdk DDS."""

    def __init__(self):
        self._pub = None
        self._low_state = None
        self._mode_machine = 0
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()  # set on shutdown: abort motion, fade out arms
        self._crc = CRC()
        self._arm_sdk_active = False
        self._poses = {}
        self._motions = {}
        self._load_gesture_files()

    def _load_gesture_files(self):
        script_dir = os.path.dirname(os.path.abspath(__file__))
        gestures_dir = os.path.join(script_dir, "gestures")
        motions_dir = os.path.join(gestures_dir, "motion_gestures")

        static_gestures_path = os.path.join(gestures_dir, "gestures.json")
        if os.path.exists(static_gestures_path):
            try:
                with open(static_gestures_path, "r") as f:
                    data = json.load(f)
                if isinstance(data, dict):
                    for name, joints in data.items():
                        if isinstance(joints, dict) and name not in self._poses:
                            pose = {}
                            for jname, val in joints.items():
                                idx = JOINT_NAME_TO_INDEX.get(jname)
                                if idx is not None:
                                    pose[idx] = float(val)
                            if pose:
                                self._poses[name] = pose
            except Exception as e:
                print(f"[CustomGesture] Warning: failed to load {static_gestures_path}: {e}")

        if os.path.exists(motions_dir):
            for fname in os.listdir(motions_dir):
                if not fname.endswith(".json"):
                    continue
                fpath = os.path.join(motions_dir, fname)
                try:
                    with open(fpath, "r") as f:
                        data = json.load(f)
                    if isinstance(data, dict) and "frames" in data and "arm_joints" in data:
                        name = data.get("motion_name", os.path.splitext(fname)[0])
                        if name not in self._motions:
                            self._motions[name] = data
                except Exception:
                    pass

        loaded = list(self._poses.keys()) + list(self._motions.keys())
        if loaded:
            print(f"[CustomGesture] Loaded: {', '.join(loaded)}")

    def init(self):
        self._pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self._pub.Init()
        sub = ChannelSubscriber("rt/lowstate", LowState_)
        sub.Init(self._state_cb, 10)
        print("[CustomGesture] Waiting for rt/lowstate...", end="", flush=True)
        self._ready.wait(timeout=10.0)
        if self._ready.is_set():
            print(" OK")
        else:
            print(" TIMEOUT (custom gestures may not work)")

    def stop(self):
        """Abort any running motion (the arms still fade out safely)."""
        self._stop.set()

    def _state_cb(self, msg):
        with self._lock:
            self._low_state = msg
            self._mode_machine = msg.mode_machine
        self._ready.set()

    def _get_joint_q(self):
        with self._lock:
            if self._low_state is None:
                return {j: 0.0 for j in ARM_JOINTS}
            ms = self._low_state.motor_state
            return {j: ms[j].q for j in ARM_JOINTS}

    def _build_cmd(self, arm_weight, q_targets, kp, kd):
        cmd = unitree_hg_msg_dds__LowCmd_()
        cmd.mode_machine = self._mode_machine
        cmd.motor_cmd[_J.ArmSdkEnable].q = float(arm_weight)
        for joint in ARM_JOINTS:
            cmd.motor_cmd[joint].q = q_targets.get(joint, 0.0)
            cmd.motor_cmd[joint].dq = 0.0
            cmd.motor_cmd[joint].tau = 0.0
            cmd.motor_cmd[joint].kp = kp
            cmd.motor_cmd[joint].kd = kd
        cmd.crc = self._crc.Crc(cmd)
        return cmd

    def _send(self, cmd):
        if self._pub is not None:
            self._pub.Write(cmd)

    def _fade_in(self, q_target):
        q_now = self._get_joint_q()
        steps = int(WEIGHT_FADE_DURATION / CONTROL_DT)
        self._arm_sdk_active = True
        for step in range(steps):
            if self._stop.is_set():
                return
            weight = (step + 1) / steps
            q_blend = {j: q_now[j] + weight * (q_target.get(j, q_now[j]) - q_now[j]) for j in ARM_JOINTS}
            cmd = self._build_cmd(weight, q_blend, KP_REPLAY, KD_REPLAY)
            self._send(cmd)
            time.sleep(CONTROL_DT)

    def _fade_out(self):
        if not self._arm_sdk_active:
            return
        q_now = self._get_joint_q()
        steps = int(WEIGHT_FADE_DURATION / CONTROL_DT)
        for step in range(steps):
            weight = 1.0 - (step + 1) / steps
            cmd = self._build_cmd(weight, q_now, KP_REPLAY, KD_REPLAY)
            self._send(cmd)
            time.sleep(CONTROL_DT)
        cmd = self._build_cmd(0.0, q_now, 0.0, 0.0)
        self._send(cmd)
        self._arm_sdk_active = False

    def _interpolate_to(self, q_target, duration=GOTO_START_DURATION):
        q_now = self._get_joint_q()
        steps = int(duration / CONTROL_DT)
        for step in range(steps):
            if self._stop.is_set():
                return
            ratio = (step + 1) / steps
            q_blend = {j: q_now[j] + ratio * (q_target.get(j, q_now[j]) - q_now[j]) for j in ARM_JOINTS}
            cmd = self._build_cmd(1.0, q_blend, KP_REPLAY, KD_REPLAY)
            self._send(cmd)
            time.sleep(CONTROL_DT)

    def is_custom(self, name):
        return name in self._poses or name in self._motions

    def play(self, name):
        if self._stop.is_set():
            return
        if name in self._poses:
            self._play_pose(name)
        elif name in self._motions:
            self._play_motion(name)

    def _play_pose(self, name):
        q_target = self._poses[name]
        full_target = {j: q_target.get(j, self._get_joint_q().get(j, 0.0)) for j in ARM_JOINTS}
        print(f"[CustomGesture] Playing pose: {name}")
        try:
            self._fade_in(full_target)
            self._interpolate_to(full_target, duration=2.0)
            t_end = time.monotonic() + 4.0
            while time.monotonic() < t_end and not self._stop.is_set():
                cmd = self._build_cmd(1.0, full_target, KP_REPLAY, KD_REPLAY)
                self._send(cmd)
                time.sleep(CONTROL_DT)
        finally:
            self._fade_out()
        print(f"[CustomGesture] Pose '{name}' complete.")

    def _play_motion(self, name):
        data = self._motions[name]
        frames = data["frames"]
        joint_indices = data["arm_joints"]
        if not frames:
            return
        print(f"[CustomGesture] Playing motion: {name} ({len(frames)} frames)")
        first_q = {joint_indices[i]: frames[0]["q"][i] for i in range(len(joint_indices))}
        full_first = {j: first_q.get(j, self._get_joint_q().get(j, 0.0)) for j in ARM_JOINTS}
        try:
            self._fade_in(full_first)
            self._interpolate_to(full_first, duration=2.0)
            prev_t = 0.0
            for frame in frames:
                if self._stop.is_set():
                    break
                dt = frame["t"] - prev_t
                prev_t = frame["t"]
                q_targets = {joint_indices[i]: frame["q"][i] for i in range(len(joint_indices))}
                full_targets = {j: q_targets.get(j, 0.0) for j in ARM_JOINTS}
                cmd = self._build_cmd(1.0, full_targets, KP_REPLAY, KD_REPLAY)
                self._send(cmd)
                time.sleep(max(0, dt))
        finally:
            self._fade_out()
        print(f"[CustomGesture] Motion '{name}' complete.")


# ── Action Worker Threads ────────────────────────────────────────────────────
# Physical robot actions run on background threads. The Gemini asyncio loop only
# hands off requests and replies to the model immediately, so it never blocks.
# (Threads are enough here: the work is sleep/DDS-bound, not CPU-bound, so the
# GIL is not a bottleneck and multiprocessing would add nothing.)

class ActionWorker:
    def __init__(self, arm_client, custom_player=None, loco_client=None):
        self.arm_client = arm_client
        self.custom_player = custom_player
        self.loco_client = loco_client

        self._gesture_cv = threading.Condition()
        self._pending_gesture = None
        self._gesture_busy = False
        self._stopped = False
        self._loco_queue = queue.Queue()

        self._gesture_thread = threading.Thread(target=self._gesture_loop, name="GestureWorker", daemon=True)
        self._loco_thread = threading.Thread(target=self._loco_loop, name="LocoWorker", daemon=True)

    @property
    def is_busy(self):
        return self._gesture_busy

    def start(self):
        self._gesture_thread.start()
        self._loco_thread.start()
        print("[ActionWorker] Ready")

    def is_known_gesture(self, gesture):
        return action_map.get(gesture) is not None or (
            self.custom_player is not None and self.custom_player.is_custom(gesture)
        )

    def submit_gesture(self, gesture):
        """Queue a gesture. Only the latest pending request is kept (no stale backlog)."""
        with self._gesture_cv:
            if self._pending_gesture is not None:
                print(f"[ActionWorker] Skipping stale gesture '{self._pending_gesture}' -> '{gesture}'")
            self._pending_gesture = gesture
            self._gesture_cv.notify()

    def submit_locomotion(self, action):
        self._loco_queue.put(action)

    def _gesture_loop(self):
        while True:
            with self._gesture_cv:
                while self._pending_gesture is None and not self._stopped:
                    self._gesture_cv.wait()
                if self._stopped:
                    return
                gesture = self._pending_gesture
                self._pending_gesture = None
                self._gesture_busy = True
            try:
                self._do_gesture(gesture)
            except Exception:
                traceback.print_exc()
            finally:
                self._gesture_busy = False

    def _loco_loop(self):
        while True:
            action = self._loco_queue.get()
            if action is None:
                return
            try:
                self._do_locomotion(action)
            except Exception:
                traceback.print_exc()

    def _do_gesture(self, gesture):
        action_id = action_map.get(gesture)
        if action_id is not None:
            print(f"[GESTURE] {gesture}")
            self.arm_client.ExecuteAction(action_id)
        elif self.custom_player is not None and self.custom_player.is_custom(gesture):
            self.custom_player.play(gesture)

    def _do_locomotion(self, action):
        if action not in LOCO_VELOCITY_MAP or self.loco_client is None:
            return
        vx, vy, vyaw = LOCO_VELOCITY_MAP[action]
        self.loco_client.Move(vx, vy, vyaw)
        print(f"[LOCO] {action} (vx={vx}, vy={vy}, vyaw={vyaw})")

    def shutdown(self, timeout=5.0):
        """Stop the workers, abort any motion and fade the arms out."""
        with self._gesture_cv:
            self._stopped = True
            self._pending_gesture = None
            self._gesture_cv.notify_all()
        if self.custom_player is not None:
            self.custom_player.stop()
        self._loco_queue.put(None)
        if self._gesture_thread.is_alive():
            self._gesture_thread.join(timeout)
        if self.loco_client is not None:
            try:
                self.loco_client.StopMove()
            except Exception:
                pass


# ── Gemini client ────────────────────────────────────────────────────────────

_client = None

def get_client():
    global _client
    if _client is None:
        _client = genai.Client(
            http_options={"api_version": "v1beta"},
            api_key=os.environ.get("GEMINI_API_KEY"),
        )
    return _client

import importlib.util

def load_profile_tools(profile_path):
    tools_path = os.path.join(profile_path, "tools.py")
    if os.path.exists(tools_path):
        spec = importlib.util.spec_from_file_location("profile_tools", tools_path)
        module = importlib.util.module_from_spec(spec)
        sys.modules["profile_tools"] = module
        spec.loader.exec_module(module)
        return module
    return None

def create_config(profile_path):
    instruction_path = os.path.join(profile_path, "instruction.md")
    knowledge_path = os.path.join(profile_path, "knowledge.md")

    instruction_text = "You are a Unitree G1 robot."
    knowledge_text = ""

    if os.path.exists(instruction_path):
        with open(instruction_path, "r") as f:
            instruction_text = f.read()
    else:
        print(f"[WARNING] Instruction file not found at {instruction_path}")

    if os.path.exists(knowledge_path):
        with open(knowledge_path, "r") as f:
            knowledge_text = f.read()

    full_prompt = instruction_text
    if knowledge_text:
        full_prompt += f"\n\nHere is all the specific knowledge you have about this event/organization. Base your answers strictly on this:\n{knowledge_text}"

    tools_list = [
        types.FunctionDeclaration(
            name="perform_gesture",
            description=(
                "Perform a physical hand/arm gesture while or right before speaking, "
                "to match the tone or intent of what you're saying. Use it naturally for greetings (high wave), "
                "handshakes (shake hand), stopping (hands up), respectful greetings (namaste), "
                "formal acknowledgements (salute), etc."
            ),
            parameters=types.Schema(
                type=Type.OBJECT,
                properties={"gesture": types.Schema(type=Type.STRING, enum=GESTURE_NAMES)},
                required=["gesture"],
            ),
        ),
        types.FunctionDeclaration(
            name="set_volume",
            description="Adjust your speaker volume when asked to speak louder, softer, or at a specific percentage. The volume must be an integer between 60 and 100.",
            parameters=types.Schema(
                type=Type.OBJECT,
                properties={"volume": types.Schema(type=Type.INTEGER)},
                required=["volume"],
            ),
        ),
        types.FunctionDeclaration(
            name="move_robot",
            description=(
                "Move your body in a direction. Each call moves for exactly 1 second then stops automatically. "
                "Use 'stop' to halt immediately. Do NOT call this in a loop or repeatedly — one call per user request."
            ),
            parameters=types.Schema(
                type=Type.OBJECT,
                properties={"action": types.Schema(type=Type.STRING, enum=LOCOMOTION_ACTIONS)},
                required=["action"],
            ),
        )
    ]

    profile_tools = load_profile_tools(profile_path)
    if profile_tools and hasattr(profile_tools, "get_tool_declarations"):
        tools_list.extend(profile_tools.get_tool_declarations())

    dynamic_tools = types.Tool(function_declarations=tools_list)

    return types.LiveConnectConfig(
        response_modalities=["AUDIO"],
        system_instruction=types.Content(
            parts=[types.Part.from_text(text=full_prompt)]
        ),
        speech_config=types.SpeechConfig(
            voice_config=types.VoiceConfig(
                prebuilt_voice_config=types.PrebuiltVoiceConfig(voice_name="Sadachbia")
            )
        ),
        context_window_compression=types.ContextWindowCompressionConfig(
            trigger_tokens=104857,
            sliding_window=types.SlidingWindow(target_tokens=52428),
        ),
        # Transcripts are printed to the console so you can see what Gemini heard/said.
        input_audio_transcription=types.AudioTranscriptionConfig(),
        output_audio_transcription=types.AudioTranscriptionConfig(),
        tools=[dynamic_tools],
    )

pya = pyaudio.PyAudio()


# ── Audio Loop (Gemini thread — asyncio) ─────────────────────────────────────

class SessionDied(Exception):
    """The Live API websocket is unusable (closed, GoAway, send/receive failure)."""


def _rms(data):
    samples = np.frombuffer(data, dtype=np.int16).astype(np.float32)
    return float(np.sqrt(np.mean(samples * samples))) if samples.size else 0.0


class AudioLoop:
    def __init__(self, action_worker, config, profile_path,
                 mute_during_gestures=False, noise_gate=0):
        self.action_worker = action_worker
        self.base_config = config
        self.mute_during_gestures = mute_during_gestures
        self.noise_gate = noise_gate
        self.current_gesture = "release arm"

        self.custom_tool_handlers = {}
        profile_tools = load_profile_tools(profile_path)
        if profile_tools and hasattr(profile_tools, "get_tool_handlers"):
            self.custom_tool_handlers = profile_tools.get_tool_handlers(profile_path)

        # Persistent across reconnects
        self.mic_stream = None
        self.spk_stream = None
        self.audio_in_queue = None   # Gemini audio -> speaker
        self.out_queue = None        # mic audio -> Gemini
        self._text_queue = None
        self._stop = None
        self._loop = None
        self._resume_handle = None
        self._speaking_until = 0.0

        # Per session
        self.session = None
        self._send_lock = None
        self._session_dead = None
        self._tool_tasks = set()     # strong refs: un-referenced tasks can be GC'd mid-flight

        self._in_text = []
        self._out_text = []

    # ── State helpers ──────────────────────────────────────────────────────

    @property
    def is_playing(self):
        """True while the robot is talking (incl. a short echo tail afterwards)."""
        return (self.audio_in_queue is not None and not self.audio_in_queue.empty()) \
            or time.monotonic() < self._speaking_until

    def _mic_muted(self):
        if self.is_playing:
            return True
        if self.mute_during_gestures and self.action_worker is not None and self.action_worker.is_busy:
            return True
        return False

    @staticmethod
    def _drain(q):
        while not q.empty():
            try:
                q.get_nowait()
            except asyncio.QueueEmpty:
                break

    def _flush_transcripts(self):
        if self._in_text:
            print(f"\n[YOU]   {''.join(self._in_text).strip()}")
            self._in_text.clear()
        if self._out_text:
            print(f"[ROBOT] {''.join(self._out_text).strip()}")
            self._out_text.clear()

    # ── Audio devices ──────────────────────────────────────────────────────

    def _open_mic(self):
        # Default input = PulseAudio default source (DJI mic, set by setup_audio_devices)
        self.mic_stream = pya.open(
            format=FORMAT, channels=CHANNELS, rate=SEND_SAMPLE_RATE,
            input=True, frames_per_buffer=CHUNK_SIZE,
        )
        print(f"[MIC] Opened default input ({SEND_SAMPLE_RATE} Hz mono)")

    def _open_speaker(self):
        # Default output = PulseAudio default sink (JBL, set by setup_audio_devices)
        self.spk_stream = pya.open(
            format=FORMAT, channels=CHANNELS, rate=RECEIVE_SAMPLE_RATE,
            output=True, frames_per_buffer=CHUNK_SIZE,
        )
        print(f"[SPEAKER] Opened default output ({RECEIVE_SAMPLE_RATE} Hz mono)")

    @staticmethod
    def _close_stream(stream):
        if stream is None:
            return
        try:
            stream.stop_stream()
        except Exception:
            pass
        try:
            stream.close()
        except Exception:
            pass

    # ── Persistent tasks (live for the whole program) ─────────────────────

    async def listen_audio(self):
        """Stream the mic continuously. Muted chunks become silence, never gaps."""
        silence = b"\x00" * (CHUNK_SIZE * 2)
        was_muted = False
        while True:
            try:
                data = await asyncio.to_thread(self.mic_stream.read, CHUNK_SIZE, exception_on_overflow=False)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                print(f"[MIC] Read failed ({e!r}); reopening in 1 s...")
                self._close_stream(self.mic_stream)
                await asyncio.sleep(1.0)
                try:
                    await asyncio.to_thread(self._open_mic)
                except Exception as e2:
                    print(f"[MIC] Reopen failed: {e2!r}")
                continue

            muted = self._mic_muted()
            if muted:
                data = silence
            elif self.noise_gate > 0 and _rms(data) < self.noise_gate:
                data = silence

            if was_muted and not muted:
                print("[MIC] Listening...")
            was_muted = muted

            if self.out_queue.full():
                try:
                    self.out_queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            self.out_queue.put_nowait(data)

    async def play_audio(self):
        while True:
            chunk = await self.audio_in_queue.get()
            duration = len(chunk) / (2 * RECEIVE_SAMPLE_RATE)
            self._speaking_until = time.monotonic() + duration + ECHO_TAIL_S
            try:
                await asyncio.to_thread(self.spk_stream.write, chunk)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                print(f"[SPEAKER] Write failed ({e!r}); reopening in 1 s...")
                self._close_stream(self.spk_stream)
                await asyncio.sleep(1.0)
                try:
                    await asyncio.to_thread(self._open_speaker)
                except Exception as e2:
                    print(f"[SPEAKER] Reopen failed: {e2!r}")
                continue
            # The sound card still holds buffered audio after write() returns.
            self._speaking_until = max(self._speaking_until, time.monotonic() + ECHO_TAIL_S)

    def _stdin_reader(self):
        """Daemon thread: typed messages (so Ctrl+C never hangs on input())."""
        while True:
            try:
                text = input("message > ")
            except (EOFError, KeyboardInterrupt):
                return  # no stdin (e.g. run as a service) -> voice only
            except Exception:
                return
            self._loop.call_soon_threadsafe(self._text_queue.put_nowait, text)

    async def send_text(self):
        while True:
            text = await self._text_queue.get()
            if text.strip().lower() == "q":
                self._stop.set()
                return
            session = self.session
            if session is None:
                print("[TEXT] Not connected; message dropped.")
                continue
            try:
                # Mid-conversation text must go through realtime input on the newer
                # Live models (send_client_content is only for seeding history).
                await self._send(lambda: session.send_realtime_input(text=text or "."), "text")
            except SessionDied:
                pass

    # ── Per-session tasks ─────────────────────────────────────────────────

    async def _send(self, make_coro, what):
        """Serialized, time-limited websocket send. Any failure kills the session."""
        try:
            async with self._send_lock:
                await asyncio.wait_for(make_coro(), timeout=SEND_TIMEOUT_S)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            print(f"[WARNING] Failed to send {what}: {e!r}")
            if self._session_dead is not None:
                self._session_dead.set()
            raise SessionDied() from e

    async def send_realtime(self, session):
        mime = f"audio/pcm;rate={SEND_SAMPLE_RATE}"
        while True:
            data = await self.out_queue.get()
            await self._send(
                lambda: session.send_realtime_input(audio=types.Blob(data=data, mime_type=mime)),
                "audio",
            )

    async def receive_audio(self, session):
        empty_turns = 0
        try:
            while True:
                got_any = False
                # receive() yields one model turn and returns at turn_complete.
                async for response in session.receive():
                    got_any = True
                    self._handle_server_message(session, response)
                if got_any:
                    empty_turns = 0
                else:
                    empty_turns += 1
                    if empty_turns >= 3:
                        raise SessionDied()
                    await asyncio.sleep(0.05)
        except (asyncio.CancelledError, SessionDied):
            raise
        except Exception as e:
            # websocket closed / APIError (e.g. 1011 internal error, session time limit)
            print(f"[WARNING] Live session receive ended: {e!r}")
            raise SessionDied() from e

    def _handle_server_message(self, session, response):
        upd = response.session_resumption_update
        if upd is not None and upd.resumable and upd.new_handle:
            self._resume_handle = upd.new_handle

        if response.go_away is not None:
            print(f"\n[SESSION] Server GoAway (time left: {response.go_away.time_left}); reconnecting...")
            raise SessionDied()

        sc = response.server_content
        if sc is not None:
            if sc.interrupted:
                self._drain(self.audio_in_queue)
                self._flush_transcripts()
                print("[Interrupted]")

            if sc.model_turn and sc.model_turn.parts:
                for part in sc.model_turn.parts:
                    if part.inline_data and part.inline_data.data:
                        self.audio_in_queue.put_nowait(part.inline_data.data)
                    elif part.text and not part.thought:
                        print(part.text, end="", flush=True)

            if sc.input_transcription and sc.input_transcription.text:
                self._in_text.append(sc.input_transcription.text)
            if sc.output_transcription and sc.output_transcription.text:
                self._out_text.append(sc.output_transcription.text)

            if sc.turn_complete:
                self._flush_transcripts()

        if response.tool_call and response.tool_call.function_calls:
            task = asyncio.create_task(
                self._handle_tool_calls(session, list(response.tool_call.function_calls))
            )
            self._tool_tasks.add(task)
            task.add_done_callback(self._tool_tasks.discard)

        if response.tool_call_cancellation is not None:
            print(f"[TOOL] Cancelled by server: {response.tool_call_cancellation.ids}")

    # ── Tools ─────────────────────────────────────────────────────────────

    def _get_tool_result(self, function_call):
        """Compute a tool result. Runs in a worker thread; must never wait on the robot."""
        name = function_call.name
        args = function_call.args or {}

        if name == "perform_gesture":
            gesture = args.get("gesture")
            if not self.action_worker.is_known_gesture(gesture):
                return "unknown gesture"
            self.current_gesture = gesture
            self.action_worker.submit_gesture(gesture)  # non-blocking hand-off
            return "ok"

        elif name == "set_volume":
            volume = args.get("volume")
            if volume is None:
                return "invalid volume"
            volume = max(60, min(100, int(volume)))
            try:
                cmd = f"pactl set-sink-volume \"$(pactl list sinks short | awk '/Harman_JBL_Flip_7/ {{print $2; exit}}')\" {volume}%"
                subprocess.Popen(cmd, shell=True)
                print(f"\n[SYSTEM] Adjusted volume to {volume}")
                return "ok"
            except Exception:
                traceback.print_exc()
                return "failed to set volume"

        elif name in self.custom_tool_handlers:
            return self.custom_tool_handlers[name](args)

        elif name == "move_robot":
            action = args.get("action")
            if action in LOCO_VELOCITY_MAP and self.action_worker.loco_client is not None:
                self.action_worker.submit_locomotion(action)
                return "ok"
            return "unknown action"

        return "unknown tool"

    async def _handle_tool_calls(self, session, function_calls):
        """Always answer every tool call — an unanswered call stalls the model forever."""
        responses = []
        for fc in function_calls:
            print(f"[TOOL] {fc.name}({dict(fc.args or {})})")
            try:
                result = await asyncio.to_thread(self._get_tool_result, fc)
            except Exception as e:
                traceback.print_exc()
                result = f"error: {e}"
            responses.append(types.FunctionResponse(
                id=fc.id, name=fc.name, response={"result": result}
            ))

        if session is not self.session:
            return  # session was replaced; the new one never issued these calls
        try:
            await self._send(lambda: session.send_tool_response(function_responses=responses), "tool response")
        except SessionDied:
            pass  # _send already flagged the session for reconnect

    # ── Session lifecycle ─────────────────────────────────────────────────

    async def _session_loop(self):
        """Run one session. Returns on user quit, raises SessionDied to reconnect."""
        config = self.base_config.model_copy(update={
            "session_resumption": types.SessionResumptionConfig(handle=self._resume_handle),
        })
        if self._resume_handle:
            print("[SESSION] Resuming previous conversation...")

        async with get_client().aio.live.connect(model=MODEL, config=config) as session:
            self.session = session
            self._send_lock = asyncio.Lock()
            self._session_dead = asyncio.Event()
            self._drain(self.out_queue)  # don't replay stale mic audio
            print(f"[SESSION] Connected to {MODEL}. Speak to the robot.")

            tasks = [
                asyncio.create_task(self.send_realtime(session)),
                asyncio.create_task(self.receive_audio(session)),
                asyncio.create_task(self._session_dead.wait()),
                asyncio.create_task(self._stop.wait()),
            ]
            try:
                done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                if self._stop.is_set():
                    return
                for t in done:
                    if not t.cancelled() and t.exception() is not None:
                        exc = t.exception()
                        if isinstance(exc, SessionDied):
                            raise exc
                        raise SessionDied() from exc
                raise SessionDied()
            finally:
                self.session = None
                pending = tasks + list(self._tool_tasks)
                for t in pending:
                    if not t.done():
                        t.cancel()
                await asyncio.gather(*pending, return_exceptions=True)
                self._flush_transcripts()

    async def run(self):
        self._loop = asyncio.get_running_loop()
        self._stop = asyncio.Event()
        self._text_queue = asyncio.Queue()
        self.audio_in_queue = asyncio.Queue()
        self.out_queue = asyncio.Queue(maxsize=MIC_QUEUE_MAX)

        self._open_mic()
        self._open_speaker()
        threading.Thread(target=self._stdin_reader, name="StdinReader", daemon=True).start()

        background = [
            asyncio.create_task(self.listen_audio()),
            asyncio.create_task(self.play_audio()),
            asyncio.create_task(self.send_text()),
        ]

        failures = 0
        try:
            while not self._stop.is_set():
                started = time.monotonic()
                had_handle = self._resume_handle is not None
                try:
                    await self._session_loop()
                except SessionDied:
                    pass
                except Exception as e:
                    # Connect failures: network, auth, bad model name, bad config...
                    print(f"[ERROR] Live session error: {e!r}")
                    if had_handle and time.monotonic() - started < 5.0:
                        print("[SESSION] Dropping resumption handle (may be expired).")
                        self._resume_handle = None

                if self._stop.is_set():
                    break

                lasted = time.monotonic() - started
                failures = 0 if lasted > 30.0 else failures + 1
                if failures >= MAX_CONSECUTIVE_FAILURES:
                    print(f"[ERROR] {failures} consecutive failed sessions. Exiting.")
                    break
                delay = min(RECONNECT_BACKOFF_BASE ** failures, RECONNECT_BACKOFF_MAX)
                print(f"[RECONNECT] Session lasted {lasted:.0f}s; reconnecting in {delay:.0f}s...")
                try:
                    await asyncio.wait_for(self._stop.wait(), timeout=delay)
                except asyncio.TimeoutError:
                    pass
        finally:
            for t in background:
                t.cancel()
            await asyncio.gather(*background, return_exceptions=True)
            self._close_stream(self.mic_stream)
            self._close_stream(self.spk_stream)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("net", type=str, help="network interface to connect to the G1 (e.g. eth0)")
    parser.add_argument("--profile", type=str, default="profiles/event_guide", help="Path to the personality profile directory")
    parser.add_argument("--mute-during-gestures", action="store_true",
                        help="Also mute the mic (send silence) while the arms are moving, "
                             "if motor noise causes false triggers.")
    parser.add_argument("--noise-gate", type=int, default=0,
                        help="RMS level below which mic audio is replaced with silence (0 = off). "
                             "Silence is still streamed, so turn detection keeps working.")
    args = parser.parse_args()

    if not os.environ.get("GEMINI_API_KEY"):
        print("[ERROR] GEMINI_API_KEY is not set. Run: export GEMINI_API_KEY='your_key'")
        sys.exit(1)

    setup_audio_devices()

    print("WARNING: Please ensure there are no obstacles around the robot before running this script.")
    input("Press Enter to continue...")

    ChannelFactoryInitialize(0, args.net)

    arm_client = G1ArmActionClient()
    arm_client.SetTimeout(10.0)
    arm_client.Init()

    loco_client = LocoClient()
    loco_client.SetTimeout(10.0)
    loco_client.Init()

    custom_player = CustomGesturePlayer()
    custom_player.init()

    # Start the action worker threads (handle all physical robot actions)
    action_worker = ActionWorker(arm_client, custom_player, loco_client)
    action_worker.start()

    config = create_config(args.profile)
    main = AudioLoop(
        action_worker=action_worker, config=config, profile_path=args.profile,
        mute_during_gestures=args.mute_during_gestures, noise_gate=args.noise_gate,
    )
    try:
        asyncio.run(main.run())
    except KeyboardInterrupt:
        print("\n[EXIT] Interrupted.")
    finally:
        print("[EXIT] Releasing arms...")
        action_worker.shutdown()
