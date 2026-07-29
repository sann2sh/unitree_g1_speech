"""
Speech-to-speech Gemini Live API session with G1 arm gestures animated in MuJoCo simulation.
Driven by model tool calls (not transcript keyword matching).

## Setup
Ensure you have the required dependencies:
    pip install google-genai pyaudio mujoco

And run the script with your Gemini API key:
    export GEMINI_API_KEY="your_api_key_here"
    python live_api_gestures_mujoco.py
"""

import os
import sys
import asyncio
import argparse
import traceback
import threading
import time
import json

import pyaudio
import numpy as np
import mujoco
import mujoco.viewer

from google import genai
from google.genai import types
from google.genai.types import Type

# ── MuJoCo Model Path ─────────────────────────────────────────────────────────
MODEL_PATH = "/home/<user>/unitree_mujoco/unitree_robots/g1/scene_23dof_fixed.xml"

# ── PD gains ──────────────────────────────────────────────────────────────────
KP = 200.0
KD = 10.0

# ── Neutral Joint Angles ──────────────────────────────────────────────────────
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

# ── Gesture Library ───────────────────────────────────────────────────────────
GESTURES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_audio", "gestures.json")
try:
    with open(GESTURES_FILE, "r") as f:
        GESTURES = json.load(f)
except Exception as e:
    print(f"[ERROR] Failed to load gestures from {GESTURES_FILE}: {e}")
    sys.exit(1)

# ── PyAudio Config ────────────────────────────────────────────────────────────
FORMAT = pyaudio.paInt16
CHANNELS = 1
SEND_SAMPLE_RATE = 16000
RECEIVE_SAMPLE_RATE = 24000
CHUNK_SIZE = 1024

MODEL = "models/gemini-3.1-flash-live-preview"
GESTURE_NAMES = list(GESTURES.keys())

# Global flag to signal exit to all threads/tasks
should_exit = False

client = genai.Client(
    http_options={"api_version": "v1beta"},
    api_key=os.environ.get("GEMINI_API_KEY"),
)

from search import DirectorySearchEngine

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
                "to match the tone or intent of what you're saying. Call 'neutral' "
                "a couple seconds after any held gesture (e.g. handsbothup) to return "
                "to a resting pose."
            ),
            parameters=types.Schema(
                type=Type.OBJECT,
                properties={"gesture": types.Schema(type=Type.STRING, enum=GESTURE_NAMES)},
                required=["gesture"],
            ),
        )
    ]

    if "receptionist" in profile_path:
        tools_list.append(
            types.FunctionDeclaration(
                name="search_directory",
                description=(
                    "Search the organization directory for contact information, locations, and personnel. "
                    "CRITICAL: The directory data is in Nepali (Devanagari script). You MUST translate your search queries into Nepali before searching (e.g., search 'वडा १' instead of 'ward 1', 'कम्प्युटर' instead of 'computer'). "
                    "Use short, broad keywords instead of full sentences."
                ),
                parameters=types.Schema(
                    type=Type.OBJECT,
                    properties={
                        "query": types.Schema(type=Type.STRING, description="The search query in Nepali language (e.g. 'वडा १', 'स्वास्थ्य', 'लक्ष्मण')"),
                    },
                    required=["query"],
                ),
            )
        )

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
        tools=[dynamic_tools],
    )

pya = pyaudio.PyAudio()

# ── Arm Controller (MuJoCo Interface) ─────────────────────────────────────────
class ArmController:
    def __init__(self, model, data):
        self.model = model
        self.data  = data
        self._lock = threading.Lock()

        self._joint_map = {}
        for jname in NEUTRAL:
            try:
                jid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                if jid == -1:
                    continue
                aname = jname.replace("_joint", "")
                aid   = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
                qadr  = int(model.jnt_qposadr[jid])
                dadr  = int(model.jnt_dofadr[jid])
                self._joint_map[jname] = (aid, qadr, dadr)
                print(f"  [MUJOCO] mapped {jname:30s} act={aid} qpos={qadr} dof={dadr}")
            except Exception as e:
                print(f"  [MUJOCO] [WARN] joint {jname} not found in model: {e}")

        self._target = dict(NEUTRAL)
        self._current = dict(NEUTRAL)
        self._current_gesture = "neutral"

    def set_gesture(self, gesture):
        gesture_data = GESTURES.get(gesture)
        if gesture_data is None:
            print(f"[MUJOCO] [WARN] Unknown gesture: {gesture}")
            return
        new_target = dict(NEUTRAL)
        new_target.update(gesture_data)
        with self._lock:
            self._target = new_target
            self._current_gesture = gesture
        if gesture != "neutral":
            print(f"[MUJOCO] Transitioning to gesture: '{gesture}'")

    def step(self):
        with self._lock:
            target = dict(self._target)

        # Smooth interpolation to prevent sudden joint jumps
        max_step = 0.6 * self.model.opt.timestep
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


# ── Audio and API Event Loop ──────────────────────────────────────────────────
class AudioLoop:
    def __init__(self, arm_controller, config, profile_path):
        self.is_playing = False
        self.audio_in_queue = None
        self.out_queue = None
        self.session = None
        self.arm_controller = arm_controller
        self.config = config
        self.search_engine = DirectorySearchEngine(profile_path)
        self.audio_stream = None

    async def send_text(self):
        while not should_exit:
            text = await asyncio.to_thread(
                input,
                "message (or 'q' to quit) > ",
            )
            if text.lower() == "q" or should_exit:
                break
            if self.session is not None:
                await self.session.send_client_content(
                    turns=types.Content(role="user", parts=[types.Part.from_text(text=text or ".")])
                )

    async def send_realtime(self):
        while not should_exit:
            if self.out_queue is not None:
                msg = await self.out_queue.get()
                if self.session is not None:
                    await self.session.send_realtime_input(**msg)

    async def listen_audio(self):
        mic_info = pya.get_default_input_device_info()
        self.audio_stream = await asyncio.to_thread(
            pya.open,
            format=FORMAT,
            channels=CHANNELS,
            rate=SEND_SAMPLE_RATE,
            input=True,
            input_device_index=mic_info["index"],
            frames_per_buffer=CHUNK_SIZE,
        )
        kwargs = {"exception_on_overflow": False} if __debug__ else {}
        while not should_exit:
            data = await asyncio.to_thread(self.audio_stream.read, CHUNK_SIZE, **kwargs)
            if self.out_queue is not None:
                # Prevent picking up speaker sound and echoing back
                if self.is_playing:
                    continue
                await self.out_queue.put({"audio": {"data": data, "mime_type": f"audio/pcm;rate={SEND_SAMPLE_RATE}"}})

    async def run_gesture(self, function_call):
        gesture = function_call.args.get("gesture") if function_call.args else None
        print(f"\n[GEMINI] Tool Call → perform_gesture('{gesture}')")
        if gesture in GESTURES:
            self.arm_controller.set_gesture(gesture)
        if self.session is not None:
            await self.session.send_tool_response(
                function_responses=[
                    types.FunctionResponse(
                        id=function_call.id,
                        name=function_call.name,
                        response={"result": "ok" if gesture in GESTURES else "unknown gesture"},
                    )
                ]
            )

    async def run_search(self, function_call):
        query = function_call.args.get("query", "")
        print(f"\n[GEMINI] Tool Call → search_directory('{query}')")
        
        # Run search synchronously but in a non-blocking way (it's fast enough, but we're in async task anyway)
        result_text = search_engine.search(query)
        print(f"         └─ Found {len(result_text)} chars of context.")
        
        if self.session is not None:
            await self.session.send_tool_response(
                function_responses=[
                    types.FunctionResponse(
                        id=function_call.id,
                        name=function_call.name,
                        response={"result": result_text},
                    )
                ]
            )

    async def receive_audio(self):
        while not should_exit:
            if self.session is not None:
                async for response in self.session.receive():
                    if should_exit:
                        break
                    server_content = response.server_content
                    if server_content is not None:
                        if server_content.interrupted:
                            print("\n[GEMINI] Interrupted by audio input! Clearing queue...")
                            while not self.audio_in_queue.empty():
                                self.audio_in_queue.get_nowait()
                        if server_content.model_turn:
                            for part in server_content.model_turn.parts:
                                if part.inline_data:
                                    self.audio_in_queue.put_nowait(part.inline_data.data)

                    if response.tool_call:
                        for function_call in response.tool_call.function_calls:
                            if function_call.name == "perform_gesture":
                                asyncio.create_task(self.run_gesture(function_call))
                            elif function_call.name == "search_directory":
                                asyncio.create_task(self.run_search(function_call))

    async def play_audio(self):
        stream = await asyncio.to_thread(
            pya.open,
            format=FORMAT,
            channels=CHANNELS,
            rate=RECEIVE_SAMPLE_RATE,
            output=True,
        )
        while not should_exit:
            if self.audio_in_queue is not None:
                try:
                    # Wait for audio chunks. If none arrive for 1.5s, it times out.
                    bytestream = await asyncio.wait_for(self.audio_in_queue.get(), timeout=1.5)
                    self.is_playing = True
                    await asyncio.to_thread(stream.write, bytestream)
                    if self.audio_in_queue.empty():
                        self.is_playing = False
                except asyncio.TimeoutError:
                    self.is_playing = False
                    # Auto-return to neutral if model stopped speaking
                    if self.arm_controller._current_gesture != "neutral":
                        print("[SYSTEM] Audio finished, auto-returning to neutral.")
                        self.arm_controller.set_gesture("neutral")

    async def run(self):
        global should_exit
        try:
            print("[GEMINI] Connecting to Live API session...")
            async with client.aio.live.connect(model=MODEL, config=self.config) as session:
                self.session = session
                print("[GEMINI] Connected! Start speaking or typing below.")

                self.audio_in_queue = asyncio.Queue()
                self.out_queue = asyncio.Queue(maxsize=5)

                tasks = [
                    asyncio.create_task(self.send_text()),
                    asyncio.create_task(self.send_realtime()),
                    asyncio.create_task(self.listen_audio()),
                    asyncio.create_task(self.receive_audio()),
                    asyncio.create_task(self.play_audio()),
                ]

                # Wait for user to exit or other task completion
                done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                should_exit = True
                
                # Cleanup pending tasks
                for t in pending:
                    t.cancel()
                if pending:
                    await asyncio.gather(*pending, return_exceptions=True)

        except asyncio.CancelledError:
            pass
        except Exception as e:
            traceback.print_exc()
        finally:
            should_exit = True
            if self.audio_stream is not None:
                try:
                    self.audio_stream.close()
                except Exception:
                    pass


# ── MuJoCo Simulation Thread ──────────────────────────────────────────────────
def mujoco_thread_entry(arm, model, data):
    global should_exit
    
    # Initialize joint damping to prevent oscillations
    for jname in NEUTRAL:
        try:
            jid  = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            if jid != -1:
                dadr = int(model.jnt_dofadr[jid])
                model.dof_damping[dadr] = 5.0
        except Exception:
            pass

    mujoco.mj_forward(model, data)

    # Let simulator settle in neutral posture
    arm.set_gesture("neutral")
    for _ in range(200):
        arm.step()
        mujoco.mj_step(model, data)

    print("[MUJOCO] Launching passive simulation viewer...")
    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            start_time = time.time()
            # Synchronize simulation clock with real clock
            while viewer.is_running() and not should_exit:
                t0 = time.time()
                while data.time < (time.time() - start_time):
                    arm.step()
                    mujoco.mj_step(model, data)
                viewer.sync()
                # Run visual loop at 60 Hz
                time.sleep(max(0.001, 1/60 - (time.time() - t0)))
    except Exception as e:
        print(f"[MUJOCO] [ERROR] Viewer crashed or failed to launch: {e}")
        traceback.print_exc()
    finally:
        print("[MUJOCO] Simulation thread terminating.")
        should_exit = True


def main(profile_path):
    global should_exit
    if not os.environ.get("GEMINI_API_KEY"):
        print("[ERROR] GEMINI_API_KEY environment variable is not set.")
        sys.exit(1)

    print(f"[STARTUP] Loading MuJoCo model: {MODEL_PATH}")
    if not os.path.exists(MODEL_PATH):
        print(f"[ERROR] MuJoCo model file not found at {MODEL_PATH}")
        sys.exit(1)

    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data  = mujoco.MjData(model)

    arm_controller = ArmController(model, data)
    
    # Start MuJoCo Simulation in a background thread
    sim_thread = threading.Thread(
        target=mujoco_thread_entry, 
        args=(arm_controller, model, data), 
        daemon=True
    )
    sim_thread.start()

    # Start Gemini Live API audio loop in the main thread's asyncio event loop
    config = create_config(profile_path)
    audio_loop = AudioLoop(arm_controller, config, profile_path)
    try:
        asyncio.run(audio_loop.run())
    except KeyboardInterrupt:
        print("\n[SYSTEM] Ctrl+C detected. Shutting down...")
    finally:
        should_exit = True
        sim_thread.join(timeout=2.0)
        pya.terminate()
        print("[SYSTEM] Exited successfully.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--profile", type=str, default="profiles/default", help="Path to the personality profile directory")
    args = parser.parse_args()
    main(args.profile)
