import sys
import os
import json
import time
import threading
import argparse
import requests
import warnings

import numpy as np
import mujoco
import mujoco.viewer
import sounddevice as sd
import soundfile as sf
import bisect

# ── Model path ────────────────────────────────────────────────────────────────
MODEL_PATH = "/home/<user>/unitree_mujoco/unitree_robots/g1/scene_23dof_fixed.xml"

# ── PD gains ──────────────────────────────────────────────────────────────────
KP = 200.0
KD = 1.0

# ── Video-sync trigger ────────────────────────────────────────────────────────
VIDEO_SYNC_URL = f"http://127.0.0.1:{os.environ.get('SERVER_PORT', '8443')}/api/video/trigger"

def _fire_video_trigger():
    try:
        # Suppress insecure request warning for self-signed cert
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            requests.post(VIDEO_SYNC_URL, timeout=0.5, verify=False)
    except Exception as e:
        print(f"[VIDEO-SYNC] Trigger failed (web interface not running?): {e}")


# ── Joints & Gestures ─────────────────────────────────────────────────────────
WRIST_JOINTS = {"left_wrist_roll_joint", "right_wrist_roll_joint"}

GESTURES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "robot_audio/gestures.json")
try:
    with open(GESTURES_FILE, "r") as f:
        GESTURES = json.load(f)
except Exception as e:
    print(f"[ERROR] Failed to load gestures from {GESTURES_FILE}: {e}")
    sys.exit(1)

NEUTRAL = GESTURES.get("neutral", {})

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

# ── Load Timeline ─────────────────────────────────────────────────────────────
def _load_recorded_timeline(record_path: str):
    print(f"[TIMELINE] Loading recorded motion from {record_path}...")
    with open(record_path, 'r') as f:
        data = json.load(f)

    frames    = data["frames"]
    record_hz = data.get("record_hz", 1)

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
    return timeline

def load_gesture_timeline(wav_path: str, gesture_path: str = None):
    if gesture_path:
        if not os.path.exists(gesture_path):
            print(f"[ERROR] Gesture file not found: {gesture_path}")
            sys.exit(1)
        with open(gesture_path, 'r') as f:
            data = json.load(f)
        if isinstance(data, dict) and "frames" in data:
            return _load_recorded_timeline(gesture_path)
        else:
            print(f"[TIMELINE] Loading named gestures from {gesture_path}...")
            timeline = [(float(t), str(g)) for t, g in data]
            print(f"[TIMELINE] Loaded {len(timeline)} gestures.")
            return timeline

    base, _ = os.path.splitext(wav_path)
    record_path = f"{base}_record_gesture.json"
    if os.path.exists(record_path):
        return _load_recorded_timeline(record_path)

    json_path = f"{base}_gesture.json"
    if not os.path.exists(json_path):
        print(f"[ERROR] No gesture file found for '{os.path.basename(wav_path)}'.")
        sys.exit(1)

    print(f"[TIMELINE] Loading named gestures from {json_path}...")
    with open(json_path, 'r') as f:
        data = json.load(f)

    timeline = [(float(t), str(g)) for t, g in data]
    print(f"[TIMELINE] Loaded {len(timeline)} gestures.")
    return timeline


# ── Global State ──────────────────────────────────────────────────────────────
class PlaybackState:
    def __init__(self):
        self.is_paused = False

state = PlaybackState()

# ── Arm controller ────────────────────────────────────────────────────────────
class ArmController:
    def __init__(self, model, data):
        self.model = model
        self.data  = data
        self._lock = threading.Lock()

        self._target  = {**NEUTRAL, **{k: 0.0 for k in WRIST_JOINTS}}
        self._current = dict(self._target)
        self._recorded_mode = False

        self._joint_map = {}
        for jname in TEACH_Q_MAP:
            try:
                jid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                if jid == -1: continue
                aname = jname.replace("_joint", "")
                aid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
                qadr  = int(model.jnt_qposadr[jid])
                dadr  = int(model.jnt_dofadr[jid])
                self._joint_map[jname] = (aid, qadr, dadr)
                print(f"  mapped {jname:35s} act={aid} qpos={qadr} dof={dadr}")
            except Exception as e:
                print(f"  [WARN] joint {jname} not found in model.")

    def set_gesture(self, gesture):
        if isinstance(gesture, dict):
            with self._lock:
                self._target = dict(gesture)
                if self._recorded_mode:
                    max_diff = max((abs(self._target.get(k, 0.0) - self._current.get(k, 0.0)) for k in self._target), default=0)
                    if max_diff < 0.5:
                        self._current = dict(gesture)
            return

        gesture_data = GESTURES.get(gesture)
        if gesture_data is None:
            print(f"[WARN] Unknown gesture: {gesture}")
            return
        new_target = {**NEUTRAL, **gesture_data, **{k: 0.0 for k in WRIST_JOINTS}}
        with self._lock:
            self._target = new_target
        print(f"[SIM] → {gesture}")

    def step(self):
        with self._lock:
            target = dict(self._target)

        # Always interpolate if current differs from target (handles seeking smoothly)
        max_step = 2.0 * self.model.opt.timestep if self._recorded_mode else 0.4 * self.model.opt.timestep
        for k in list(self._current.keys()):
            diff = target.get(k, 0.0) - self._current[k]
            if abs(diff) > max_step:
                self._current[k] += max_step if diff > 0 else -max_step
            else:
                self._current[k] = target.get(k, 0.0)

        for jname, target_angle in self._current.items():
            if jname in self._joint_map:
                aid, qadr, dadr = self._joint_map[jname]
                if aid != -1:
                    error = target_angle - self.data.qpos[qadr]
                    vel   = self.data.qvel[dadr]
                    self.data.ctrl[aid] = KP * error - KD * vel


# ── Audio player ──────────────────────────────────────────────────────────────
class AudioPlayer:
    def __init__(self, wav_path):
        self.wav_path = wav_path
        
        data, sr = sf.read(self.wav_path)
        if data.dtype == np.int16:
            data = data.astype(np.float32) / 32768.0
        if data.ndim > 1:
            data = data.mean(axis=1)
            
        self.data = data
        self.sr = sr
        self.duration = len(data) / sr
        self.cursor = 0
        
        self.stream = sd.OutputStream(
            samplerate=self.sr,
            channels=1,
            callback=self._callback
        )
        self.is_playing = False
        print(f"[AUDIO] Loaded {self.wav_path}  {self.duration:.2f}s @ {self.sr}Hz")

    def _callback(self, outdata, frames, time_info, status):
        if state.is_paused:
            outdata.fill(0)
            return

        chunk_size = min(frames, len(self.data) - self.cursor)
        if chunk_size > 0:
            outdata[:chunk_size, 0] = self.data[self.cursor : self.cursor + chunk_size]
            self.cursor += chunk_size
        if chunk_size < frames:
            outdata[chunk_size:, 0] = 0
            raise sd.CallbackStop()

    def play(self):
        self.is_playing = True
        self.stream.start()

    @property
    def elapsed(self):
        return self.cursor / self.sr
        
    def skip(self, seconds):
        frames = int(seconds * self.sr)
        self.cursor = max(0, min(len(self.data), self.cursor + frames))

    def wait(self):
        while self.stream.active:
            time.sleep(0.1)


# ── Gesture scheduler ─────────────────────────────────────────────────────────
class GestureScheduler:
    def __init__(self, timeline, arm, audio):
        self.timeline = sorted(timeline, key=lambda x: x[0])
        self.times = [x[0] for x in self.timeline]
        self.gestures = [x[1] for x in self.timeline]
        self.arm = arm
        self.audio = audio

    def update(self):
        t = self.audio.elapsed
        if not self.times:
            return
        idx = bisect.bisect_right(self.times, t) - 1
        if idx >= 0:
            self.arm.set_gesture(self.gestures[idx])


# ── Terminal Listener ─────────────────────────────────────────────────────────
def terminal_listener(audio):
    print("\n[INFO] Terminal controls ready. Type 'pause', 'play', 'ff <sec>', 'rw <sec>'.")
    while True:
        try:
            cmd = input().strip().lower()
            if not cmd: continue
            
            if cmd == "pause":
                state.is_paused = True
                print("[CTRL] Paused")
            elif cmd == "play":
                state.is_paused = False
                print("[CTRL] Playing")
            elif cmd.startswith("ff "):
                try:
                    sec = float(cmd.split()[1])
                    audio.skip(sec)
                    print(f"[CTRL] Fast-forwarded {sec}s. Time: {audio.elapsed:.1f}s")
                except:
                    print("[CTRL] Invalid ff amount. Example: ff 5")
            elif cmd.startswith("rw "):
                try:
                    sec = float(cmd.split()[1])
                    audio.skip(-sec)
                    print(f"[CTRL] Rewound {sec}s. Time: {audio.elapsed:.1f}s")
                except:
                    print("[CTRL] Invalid rw amount. Example: rw 5")
            elif cmd == "quit" or cmd == "exit":
                print("[CTRL] Use Ctrl+C to exit properly.")
        except EOFError:
            break
        except Exception as e:
            print(f"[ERROR] Terminal listener: {e}")

# ── Main ──────────────────────────────────────────────────────────────────────
def run(wav_path: str, gesture_path: str = None):
    print(f"\n[STARTUP] Loading: {wav_path}")
    timeline = load_gesture_timeline(wav_path, gesture_path)

    print(f"\n[SIM] Loading: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    for jname in TEACH_Q_MAP:
        try:
            jid  = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid != -1:
                dadr = int(model.jnt_dofadr[jid])
                model.dof_damping[dadr] = 5.0
        except Exception:
            pass

    mujoco.mj_forward(model, data)

    print("\n[SIM] Joint map:")
    arm   = ArmController(model, data)
    audio = AudioPlayer(wav_path)
    sched = GestureScheduler(timeline, arm, audio)

    if timeline and isinstance(timeline[0][1], dict):
        arm._recorded_mode = True
        print("[CTRL] Recorded motion mode — direct frame playback")

    arm.set_gesture("neutral")
    # if playing recorded motions, move to first frame smoothly before audio starts
    if arm._recorded_mode and timeline and isinstance(timeline[0][1], dict):
        print("[SYNC] Smoothly moving to the first frame of the recording...")
        first_frame = timeline[0][1]
        arm._recorded_mode = False
        arm.set_gesture(first_frame)
        
        # let it move smoothly to start position for 2000 steps (2 seconds)
        for _ in range(2000): 
            arm.step()
            mujoco.mj_step(model, data)
        
        arm._recorded_mode = True
    else:
        # Just settle into neutral
        for _ in range(200):
            arm.step()
            mujoco.mj_step(model, data)

    print("\n[SIM] Viewer open — audio + gestures start in 1 second...")
    threading.Thread(target=terminal_listener, args=(audio,), daemon=True).start()

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start         = time.time()
        audio_started = False
        video_triggered = False

        while viewer.is_running():
            t0 = time.time()

            if not audio_started and (time.time() - start) >= 1.0:
                audio.play()
                audio_started = True

            if audio_started:
                if not video_triggered:
                    threading.Thread(target=_fire_video_trigger, daemon=True).start()
                    video_triggered = True
                if not state.is_paused:
                    sched.update()

            arm.step()
            mujoco.mj_step(model, data)
            viewer.sync()

            if audio_started and not audio.stream.active and audio.elapsed > 1.0:
                print("[SIM] Audio done — viewer stays open. Close window to exit.")
                while viewer.is_running():
                    arm.step()
                    mujoco.mj_step(model, data)
                    viewer.sync()
                    time.sleep(1/60)
                break

            time.sleep(max(0.0, 1/60 - (time.time() - t0)))

    audio.wait()
    print("[SIM] Done.")

if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="G1 23DOF MuJoCo sim speech-sync — recorded timeline support"
    )
    p.add_argument("wav", nargs="?", default=None, help="Path to WAV file")
    p.add_argument("--gesture", default=None, help="Path to gesture JSON file")
    args = p.parse_args()

    if args.wav is None:
        p.error("wav path is required")

    run(
        wav_path     = args.wav,
        gesture_path = args.gesture,
    )
