import sys
import time
import threading
import numpy as np
import mujoco
import mujoco.viewer
import sounddevice as sd
import soundfile as sf

# ── Model path ────────────────────────────────────────────────────────────────
MODEL_PATH = "/home/<user>/unitree_mujoco/unitree_robots/g1/scene_23dof_fixed.xml"

# ── PD gains ──────────────────────────────────────────────────────────────────
KP = 200.0
KD = 10.0

# ── Neutral (your recorded resting pose) ─────────────────────────────────────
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

# ── Gesture library ───────────────────────────────────────────────────────────
# Each entry is a PARTIAL dict — only joints that differ from NEUTRAL.
# Missing joints stay at NEUTRAL values. "neutral" stays empty.
GESTURES = {
    "neutral": {},

    # ── YOUR ORIGINALS ────────────────────────────────────────────────────────

    # Both hands raised, open — excitement / broad statement
    "handsbothup": {
        "left_shoulder_pitch_joint":  -0.548,
        "left_shoulder_roll_joint":   +0.339,
        "left_shoulder_yaw_joint":    +0.217,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.313,
        "right_shoulder_yaw_joint":   -0.217,
        "right_elbow_joint":          +0.005,
    },

    # Both hands raised and joined toward center — "in conclusion" / gathering thought
    "handsjoinedup": {
        "left_shoulder_pitch_joint":  -0.548,
        "left_shoulder_roll_joint":   +0.341,
        "left_shoulder_yaw_joint":    -0.323,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208,
        "right_elbow_joint":          +0.005,
    },

    # Left arm out to the side, right holds — "over here" / directing attention left
    "leftoutdown": {
        "left_shoulder_pitch_joint":  +0.032,
        "left_shoulder_roll_joint":   +1.010,
        "left_shoulder_yaw_joint":    -0.363,
        "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208,
        "right_elbow_joint":          +0.005,
    },

    # Left arm crosses in — "specifically this" / inward emphasis from left
    "leftindown": {
        "left_shoulder_pitch_joint":  -0.652,
        "left_shoulder_roll_joint":   +0.242,
        "left_shoulder_yaw_joint":    -1.194,
        "left_elbow_joint":           +0.388,
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.315,
        "right_shoulder_yaw_joint":   +0.208,
        "right_elbow_joint":          +0.005,
    },

    # ── GENERATED: MIRRORS ────────────────────────────────────────────────────

    # Right arm out to the side, left holds — mirror of leftoutdown
    "rightoutdown": {
        "left_shoulder_pitch_joint":  -0.485,
        "left_shoulder_roll_joint":   +0.315,
        "left_shoulder_yaw_joint":    -0.208,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": +0.032,
        "right_shoulder_roll_joint":  -1.010,
        "right_shoulder_yaw_joint":   +0.363,
        "right_elbow_joint":          +0.003,
    },

    # Right arm crosses in — mirror of leftindown
    "rightindown": {
        "left_shoulder_pitch_joint":  -0.485,
        "left_shoulder_roll_joint":   +0.315,
        "left_shoulder_yaw_joint":    -0.208,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.652,
        "right_shoulder_roll_joint":  -0.242,
        "right_shoulder_yaw_joint":   +1.194,
        "right_elbow_joint":          +0.388,
    },

    # ── GENERATED: BOTH ARMS SPREAD ───────────────────────────────────────────

    # Both arms wide at sides, low — "big picture" / encompassing
    "bothoutdown": {
        "left_shoulder_pitch_joint":  +0.032,
        "left_shoulder_roll_joint":   +1.010,
        "left_shoulder_yaw_joint":    -0.363,
        "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": +0.032,
        "right_shoulder_roll_joint":  -1.010,
        "right_shoulder_yaw_joint":   +0.363,
        "right_elbow_joint":          +0.003,
    },

    # Both arms wide and pitched up — "welcome" / presenting
    "bothoutup": {
        "left_shoulder_pitch_joint":  -0.420,
        "left_shoulder_roll_joint":   +0.900,
        "left_shoulder_yaw_joint":    -0.200,
        "left_elbow_joint":           +0.003,
        "right_shoulder_pitch_joint": -0.420,
        "right_shoulder_roll_joint":  -0.900,
        "right_shoulder_yaw_joint":   +0.200,
        "right_elbow_joint":          +0.003,
    },

    # ── GENERATED: MIDPOINTS / TRANSITIONS ───────────────────────────────────

    # 50% between neutral and handsjoinedup — soft transitional
    "handsjoinedmid": {
        "left_shoulder_pitch_joint":  -0.272,
        "left_shoulder_roll_joint":   +0.270,
        "left_shoulder_yaw_joint":    -0.386,
        "left_elbow_joint":           +0.155,
        "right_shoulder_pitch_joint": -0.240,
        "right_shoulder_roll_joint":  -0.257,
        "right_shoulder_yaw_joint":   +0.342,
        "right_elbow_joint":          +0.155,
    },

    # Between handsbothup and handsjoinedup — arms up, drifting center
    "bothup_to_joinedup": {
        "left_shoulder_pitch_joint":  -0.548,
        "left_shoulder_roll_joint":   +0.340,
        "left_shoulder_yaw_joint":    -0.053,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.314,
        "right_shoulder_yaw_joint":   -0.005,
        "right_elbow_joint":          +0.005,
    },

    # ── GENERATED: EMPHASIS VARIANTS ─────────────────────────────────────────

    # Exaggerated both-up — strong affirmation, "absolutely!"
    "handsbothup_strong": {
        "left_shoulder_pitch_joint":  -0.700,
        "left_shoulder_roll_joint":   +0.420,
        "left_shoulder_yaw_joint":    +0.217,
        "left_elbow_joint":           +0.005,
        "right_shoulder_pitch_joint": -0.640,
        "right_shoulder_roll_joint":  -0.390,
        "right_shoulder_yaw_joint":   -0.217,
        "right_elbow_joint":          +0.005,
    },

    # Relaxed both-up — soft explanatory, "here's the thing..."
    "handsbothup_soft": {
        "left_shoulder_pitch_joint":  -0.350,
        "left_shoulder_roll_joint":   +0.280,
        "left_shoulder_yaw_joint":    +0.150,
        "left_elbow_joint":           +0.100,
        "right_shoulder_pitch_joint": -0.310,
        "right_shoulder_roll_joint":  -0.255,
        "right_shoulder_yaw_joint":   -0.150,
        "right_elbow_joint":          +0.100,
    },

    # ── GENERATED: ASYMMETRIC ─────────────────────────────────────────────────

    # Left up, right resting — "on one hand..."
    "leftuprightdown": {
        "left_shoulder_pitch_joint":  -0.548,
        "left_shoulder_roll_joint":   +0.339,
        "left_shoulder_yaw_joint":    +0.217,
        "left_elbow_joint":           +0.005,
    },

    # Right up, left resting — "on the other hand..."
    "rightupleftdown": {
        "right_shoulder_pitch_joint": -0.485,
        "right_shoulder_roll_joint":  -0.313,
        "right_shoulder_yaw_joint":   -0.217,
        "right_elbow_joint":          +0.005,
    },

    # ── GENERATED: SPATIAL ────────────────────────────────────────────────────

    # Both arms reach forward with bent elbows — "look at this" / presenting object
    "bothforward": {
        "left_shoulder_pitch_joint":  -0.200,
        "left_shoulder_roll_joint":   +0.150,
        "left_shoulder_yaw_joint":    -0.100,
        "left_elbow_joint":           +0.550,
        "right_shoulder_pitch_joint": -0.200,
        "right_shoulder_roll_joint":  -0.150,
        "right_shoulder_yaw_joint":   +0.100,
        "right_elbow_joint":          +0.550,
    },

    # Asymmetric — right arm slightly raised/bent inward — "hmm, interesting"
    "thinking": {
        "right_shoulder_pitch_joint": -0.300,
        "right_shoulder_roll_joint":  -0.200,
        "right_shoulder_yaw_joint":   +0.400,
        "right_elbow_joint":          +0.600,
    },

    # ── WAVE (kept from original) ─────────────────────────────────────────────
    "wave_right_up": {
        "right_shoulder_pitch_joint": -1.0,
        "right_shoulder_roll_joint":  -0.3,
        "right_shoulder_yaw_joint":    0.0,
        "right_elbow_joint":           1.2,
    },
    "wave_right_down": {
        "right_shoulder_pitch_joint": -1.0,
        "right_shoulder_roll_joint":  -0.3,
        "right_shoulder_yaw_joint":    0.0,
        "right_elbow_joint":           0.5,
    },
}

# ── Timeline ──────────────────────────────────────────────────────────────────
# Remapped to use new gesture names.
# Old mapping:  hands_up → handsbothup,  present → bothforward,  emphasize → handsbothup_strong
DEFAULT_TIMELINE = [
    (0.0,   "neutral"),
    (0.5,   "handsbothup"),
    (1.0,   "handsbothup"),
    (1.5,   "handsbothup"),
    (2.0,   "handsbothup"),
    (2.5,   "neutral"),
    (4.0,   "bothforward"),
    (7.0,   "neutral"),
    (8.0,   "handsbothup_strong"),
    (13.0,  "neutral"),
    (14.0,  "bothforward"),
    (18.0,  "neutral"),
    (19.0,  "handsbothup"),
    (22.0,  "neutral"),
    (24.0,  "handsbothup_strong"),
    (27.0,  "neutral"),
    (29.0,  "bothforward"),
    (35.0,  "neutral"),
    (36.0,  "bothforward"),
    (39.0,  "neutral"),
    (40.0,  "handsbothup_strong"),
    (44.0,  "neutral"),
    (45.0,  "bothforward"),
    (48.0,  "neutral"),
    (50.0,  "handsbothup"),
    (54.0,  "neutral"),
    (56.0,  "handsbothup_strong"),
    (62.0,  "neutral"),
    (63.0,  "bothforward"),
    (69.0,  "neutral"),
    (71.0,  "bothforward"),
    (76.0,  "neutral"),
    (77.0,  "handsbothup_strong"),
    (81.0,  "neutral"),
    (83.0,  "bothforward"),
    (89.0,  "neutral"),
    (90.5,  "handsbothup"),
    (95.5,  "neutral"),
    (96.5,  "handsbothup_strong"),
    (100.5, "neutral"),
    (102.0, "bothforward"),
    (105.0, "neutral"),
    (106.0, "bothforward"),
    (112.0, "neutral"),
    (113.0, "handsbothup_strong"),
    (118.0, "neutral"),
    (119.5, "bothforward"),
    (122.7, "wave_right_up"),
    (123.2, "wave_right_down"),
    (123.7, "wave_right_up"),
    (124.2, "wave_right_down"),
    (124.7, "neutral"),
]


# ── Arm controller ────────────────────────────────────────────────────────────
class ArmController:
    def __init__(self, model, data):
        self.model = model
        self.data  = data
        self._lock = threading.Lock()

        self._joint_map = {}
        for jname in NEUTRAL:
            jid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            aname = jname.replace("_joint", "")
            aid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
            qadr  = int(model.jnt_qposadr[jid])
            dadr  = int(model.jnt_dofadr[jid])
            self._joint_map[jname] = (aid, qadr, dadr)
            print(f"  mapped {jname:35s} act={aid} qpos={qadr} dof={dadr}")

        self._target = dict(NEUTRAL)

    def set_gesture(self, name):
        gesture = GESTURES.get(name)
        if gesture is None:
            print(f"[WARN] Unknown gesture: {name}")
            return
        new_target = dict(NEUTRAL)
        new_target.update(gesture)
        with self._lock:
            self._target = new_target
        print(f"[SIM] → {name}")

    def step(self):
        with self._lock:
            target = dict(self._target)
        for jname, target_angle in target.items():
            aid, qadr, dadr = self._joint_map[jname]
            error = target_angle - self.data.qpos[qadr]
            vel   = self.data.qvel[dadr]
            self.data.ctrl[aid] = KP * error - KD * vel


# ── Audio player ──────────────────────────────────────────────────────────────
class AudioPlayer:
    def __init__(self, wav_path):
        self.wav_path   = wav_path
        self.is_playing = False
        self.start_time = None
        self._thread    = None

    def play(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        data, sr = sf.read(self.wav_path)
        if data.dtype == np.int16:
            data = data.astype(np.float32) / 32768.0
        if data.ndim > 1:
            data = data.mean(axis=1)
        duration = len(data) / sr
        print(f"[AUDIO] {self.wav_path}  {duration:.2f}s @ {sr}Hz")
        self.is_playing = True
        self.start_time = time.time()
        sd.play(data, sr)
        sd.wait()
        self.is_playing = False
        print("[AUDIO] Done")

    @property
    def elapsed(self):
        return time.time() - self.start_time if self.start_time else 0.0

    def wait(self):
        if self._thread:
            self._thread.join()


# ── Gesture scheduler ─────────────────────────────────────────────────────────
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


# ── Main ──────────────────────────────────────────────────────────────────────
def run(wav_path, timeline=None):
    if timeline is None:
        timeline = DEFAULT_TIMELINE

    print(f"\n[SIM] Loading: {MODEL_PATH}")
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    for jname in NEUTRAL:
        jid  = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        dadr = int(model.jnt_dofadr[jid])
        model.dof_damping[dadr] = 5.0

    mujoco.mj_forward(model, data)

    print("\n[SIM] Joint map:")
    arm   = ArmController(model, data)
    audio = AudioPlayer(wav_path)
    sched = GestureScheduler(timeline, arm, audio)

    arm.set_gesture("neutral")
    for _ in range(200):
        arm.step()
        mujoco.mj_step(model, data)

    print("\n[SIM] Viewer open — audio + gestures start in 1 second...")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start         = time.time()
        audio_started = False

        while viewer.is_running():
            t0 = time.time()

            if not audio_started and (time.time() - start) >= 1.0:
                audio.play()
                audio_started = True

            if audio_started:
                sched.update()

            arm.step()
            mujoco.mj_step(model, data)
            viewer.sync()

            if audio_started and not audio.is_playing and audio.elapsed > 1.0:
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
    if len(sys.argv) < 2:
        print(f"Usage: python3 {sys.argv[0]} <wav_file>")
        sys.exit(1)
    run(sys.argv[1])