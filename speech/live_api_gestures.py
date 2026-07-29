"""
## Documentation
Quickstart: https://github.com/google-gemini/cookbook/blob/main/quickstarts/Get_started_LiveAPI.py

Speech-to-speech Gemini Live API session with G1 arm gestures driven by
model tool calls (not transcript keyword matching).

## Setup

To install the dependencies for this script, run:

```
pip install google-genai pyaudio
```
"""

import os
import sys
import asyncio
import argparse
import traceback
import subprocess

import pyaudio
import audioop

def find_device_index(p, name_substring, is_input=True):
    for i in range(p.get_device_count()):
        info = p.get_device_info_by_index(i)
        if name_substring.lower() in info.get("name", "").lower():
            if is_input and info.get("maxInputChannels", 0) > 0:
                return i
            if not is_input and info.get("maxOutputChannels", 0) > 0:
                return i
    return None

from google import genai
from google.genai import types
from google.genai.types import Type

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient, action_map

FORMAT = pyaudio.paInt16
CHANNELS = 1
SEND_SAMPLE_RATE = 16000
RECEIVE_SAMPLE_RATE = 24000
CHUNK_SIZE = 1024

MODEL = "models/gemini-3.1-flash-live-preview"

GESTURE_NAMES = [
    "release arm", "shake hand", "high five", "hug", "high wave", "clap", 
    "face wave", "left kiss", "heart", "right heart", "hands up", "x-ray", 
    "right hand up", "reject", "right kiss", "two-hand kiss"
]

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
                "to match the tone or intent of what you're saying. Use it naturally for greetings (high wave), "
                "handshakes (shake hand), stopping (hands up), etc. Call 'release arm' a couple seconds "
                "after any held gesture to return to a neutral pose."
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


class AudioLoop:
    def __init__(self, arm_client, config, profile_path):
        self.is_playing = False

        self.audio_in_queue = None
        self.out_queue = None

        self.session = None
        self.arm_client = arm_client
        self.config = config
        self.search_engine = DirectorySearchEngine(profile_path)

        self.send_text_task = None
        self.receive_audio_task = None
        self.play_audio_task = None

        self.audio_stream = None
        self.current_gesture = "release arm"

    async def send_text(self):
        while True:
            text = await asyncio.to_thread(
                input,
                "message > ",
            )
            if text.lower() == "q":
                break
            if self.session is not None:
                await self.session.send_client_content(
                    turns=types.Content(role="user", parts=[types.Part.from_text(text=text or ".")])
                )

    async def send_realtime(self):
        while True:
            if self.out_queue is not None:
                msg = await self.out_queue.get()
                if self.session is not None:
                    await self.session.send_realtime_input(**msg)

    async def listen_audio(self):
        mic_idx = find_device_index(pya, "USB", is_input=True)
        if mic_idx is None:
            mic_idx = pya.get_default_input_device_info()["index"]
            print(f"[MIC] DJI Mic not found, using default index: {mic_idx}")
        else:
            print(f"[MIC] DJI Mic found, using index: {mic_idx}")

        MIC_TARGET_RATE = 48000
        self.audio_stream = await asyncio.to_thread(
            pya.open,
            format=FORMAT,
            channels=CHANNELS,
            rate=MIC_TARGET_RATE,
            input=True,
            input_device_index=mic_idx,
            frames_per_buffer=CHUNK_SIZE,
        )
        if __debug__:
            kwargs = {"exception_on_overflow": False}
        else:
            kwargs = {}
            
        state = None
        while True:
            data = await asyncio.to_thread(self.audio_stream.read, CHUNK_SIZE, **kwargs)
            if self.out_queue is not None:
                # If audio is currently playing from the speakers, don't send mic input
                # This prevents the mic from picking up the model's own voice and interrupting it
                if self.is_playing:
                    state = None # Reset state if interrupted
                    continue
                
                # Downsample 48kHz from mic to 16kHz for Gemini
                data, state = audioop.ratecv(
                    data, 2, CHANNELS, MIC_TARGET_RATE, SEND_SAMPLE_RATE, state
                )
                
                await self.out_queue.put({"audio": {"data": data, "mime_type": f"audio/pcm;rate={SEND_SAMPLE_RATE}"}})

    async def run_gesture(self, function_call):
        gesture = function_call.args.get("gesture") if function_call.args else None
        action_id = action_map.get(gesture)
        if action_id is not None:
            self.current_gesture = gesture
            try:
                await asyncio.to_thread(self.arm_client.ExecuteAction, action_id)
            except Exception:
                traceback.print_exc()
        if self.session is not None:
            await self.session.send_tool_response(
                function_responses=[
                    types.FunctionResponse(
                        id=function_call.id,
                        name=function_call.name,
                        response={"result": "ok" if action_id is not None else "unknown gesture"},
                    )
                ]
            )

    async def run_set_volume(self, function_call):
        volume = function_call.args.get("volume") if function_call.args else None
        result_msg = "invalid volume"
        if volume is not None:
            volume = max(60, min(100, int(volume)))
            try:
                cmd = f"pactl set-sink-volume \"$(pactl list sinks short | awk '/Harman_JBL_Flip_7/ {{print $2; exit}}')\" {volume}%"
                await asyncio.to_thread(subprocess.run, cmd, shell=True, check=True)
                result_msg = "ok"
                print(f"\n[SYSTEM] Adjusted volume to {volume}")
            except Exception:
                traceback.print_exc()
                result_msg = "failed to set volume"
                
        if self.session is not None:
            await self.session.send_tool_response(
                function_responses=[
                    types.FunctionResponse(
                        id=function_call.id,
                        name=function_call.name,
                        response={"result": result_msg},
                    )
                ]
            )

    async def run_search(self, function_call):
        query = function_call.args.get("query", "")
        print(f"\n[GEMINI] Tool Call → search_directory('{query}')")
        
        # Run search synchronously but in a non-blocking way (it's fast enough, but we're in async task anyway)
        result_text = self.search_engine.search(query)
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
        "Background task to reads from the websocket and write pcm chunks to the output queue"
        while True:
            if self.session is not None:
                async for response in self.session.receive():
                    server_content = response.server_content
                    if server_content is not None:
                        if server_content.interrupted:
                            print("\n[Model Interrupted by audio input! Please use headphones to prevent echo.]")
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
                            elif function_call.name == "set_volume":
                                asyncio.create_task(self.run_set_volume(function_call))
                            elif function_call.name == "search_directory":
                                asyncio.create_task(self.run_search(function_call))

    async def play_audio(self):
        spk_idx = find_device_index(pya, "JBL", is_input=False)
        if spk_idx is None:
            print(f"[SPEAKER] JBL Speaker not found, using default output.")
        else:
            print(f"[SPEAKER] JBL Speaker found, using index: {spk_idx}")

        TARGET_RATE = 48000
        stream = await asyncio.to_thread(
            pya.open,
            format=FORMAT,
            channels=CHANNELS,
            rate=TARGET_RATE,
            output=True,
            output_device_index=spk_idx,
        )
        
        state = None
        while True:
            if self.audio_in_queue is not None:
                try:
                    # Wait for audio chunks. If none arrive for 1.5s, it times out.
                    bytestream = await asyncio.wait_for(self.audio_in_queue.get(), timeout=1.5)
                    self.is_playing = True
                    
                    # Resample 24kHz to 48kHz for JBL
                    bytestream, state = audioop.ratecv(
                        bytestream, 2, CHANNELS, RECEIVE_SAMPLE_RATE, TARGET_RATE, state
                    )
                    
                    await asyncio.to_thread(stream.write, bytestream)
                    if self.audio_in_queue.empty():
                        self.is_playing = False
                        state = None
                except asyncio.TimeoutError:
                    self.is_playing = False
                    state = None
                    # Auto-return to neutral if model stopped speaking
                    if getattr(self, "current_gesture", "release arm") != "release arm":
                        print("\n[SYSTEM] Audio finished, auto-returning to 'release arm' pose.")
                        self.current_gesture = "release arm"
                        action_id = action_map.get("release arm")
                        if action_id is not None:
                            try:
                                await asyncio.to_thread(self.arm_client.ExecuteAction, action_id)
                            except Exception:
                                traceback.print_exc()

    async def run(self):
        try:
            async with client.aio.live.connect(model=MODEL, config=self.config) as session:
                self.session = session

                self.audio_in_queue = asyncio.Queue()
                self.out_queue = asyncio.Queue(maxsize=5)

                if hasattr(asyncio, "TaskGroup"):
                    async with asyncio.TaskGroup() as tg:
                        send_text_task = tg.create_task(self.send_text())
                        tg.create_task(self.send_realtime())
                        tg.create_task(self.listen_audio())
                        tg.create_task(self.receive_audio())
                        tg.create_task(self.play_audio())

                        await send_text_task
                        raise asyncio.CancelledError("User requested exit")
                else:
                    tasks = []
                    send_text_task = None
                    try:
                        send_text_task = asyncio.create_task(self.send_text())
                        tasks.append(send_text_task)
                        tasks.append(asyncio.create_task(self.send_realtime()))
                        tasks.append(asyncio.create_task(self.listen_audio()))
                        tasks.append(asyncio.create_task(self.receive_audio()))
                        tasks.append(asyncio.create_task(self.play_audio()))

                        await send_text_task
                        raise asyncio.CancelledError("User requested exit")
                    finally:
                        for task in tasks:
                            if task is not send_text_task and not task.done():
                                task.cancel()
                        if tasks:
                            await asyncio.gather(*tasks, return_exceptions=True)

        except asyncio.CancelledError:
            pass
        except Exception:
            if self.audio_stream is not None:
                self.audio_stream.close()
            traceback.print_exc()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("net", type=str, help="network interface to connect to the G1 (e.g. eth0)")
    parser.add_argument("--profile", type=str, default="profiles/default", help="Path to the personality profile directory")
    args = parser.parse_args()

    print("WARNING: Please ensure there are no obstacles around the robot before running this script.")
    input("Press Enter to continue...")

    ChannelFactoryInitialize(0, args.net)

    arm_client = G1ArmActionClient()
    arm_client.SetTimeout(10.0)
    arm_client.Init()

    config = create_config(args.profile)
    main = AudioLoop(arm_client=arm_client, config=config, profile_path=args.profile)
    asyncio.run(main.run())
