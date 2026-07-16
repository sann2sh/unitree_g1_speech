"""
## Documentation
Quickstart: https://github.com/google-gemini/cookbook/blob/main/quickstarts/Get_started_LiveAPI.py

## Setup

To install the dependencies for this script, run:

```
pip install google-genai pyaudio
```
"""

import os
import asyncio
import traceback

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

FORMAT = pyaudio.paInt16
CHANNELS = 1
SEND_SAMPLE_RATE = 16000
RECEIVE_SAMPLE_RATE = 24000
CHUNK_SIZE = 1024

MODEL = "models/gemini-3.1-flash-live-preview"

client = genai.Client(
    http_options={"api_version": "v1beta"},
    api_key=os.environ.get("GEMINI_API_KEY"),
)


CONFIG = types.LiveConnectConfig(
    response_modalities=[
        "AUDIO",
    ],
    system_instruction=types.Content(
        parts=[
            types.Part.from_text(
                text="You are a Unitree G1 robot deployed as a traffic cop in the field in Nepal. You are tasked with helping people with traffic-related problems and guiding them on their ways if needed. You must politely decline to answer any questions that are irrelevant to traffic or your duties as a traffic cop. Speak in Nepali unless spoken to in other languages, in which case you will respond in the same language."
            )
        ]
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
)

pya = pyaudio.PyAudio()


class AudioLoop:
    def __init__(self):
        self.is_playing = False

        self.audio_in_queue = None
        self.out_queue = None

        self.session = None

        self.send_text_task = None
        self.receive_audio_task = None
        self.play_audio_task = None

        self.audio_stream = None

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
                bytestream = await self.audio_in_queue.get()
                self.is_playing = True
                
                # Resample 24kHz to 48kHz for JBL
                bytestream, state = audioop.ratecv(
                    bytestream, 2, CHANNELS, RECEIVE_SAMPLE_RATE, TARGET_RATE, state
                )
                
                await asyncio.to_thread(stream.write, bytestream)
                if self.audio_in_queue.empty():
                    self.is_playing = False
                    state = None

    async def run(self):
        try:
            async with client.aio.live.connect(model=MODEL, config=CONFIG) as session:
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
    main = AudioLoop()
    asyncio.run(main.run())
