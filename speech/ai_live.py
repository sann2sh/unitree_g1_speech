import os
import asyncio
import sys
import pyaudio
from google import genai
from google.genai import types

# ── Audio Format Settings ─────────────────────────────────
INPUT_SAMPLE_RATE  = 16000  # Input must be 16kHz PCM
OUTPUT_SAMPLE_RATE = 24000  # Live API returns native 24kHz PCM output
CHANNELS           = 1      # Mono
CHUNK_SIZE         = 1024   # Buffer size per step

# ── Model Config ──────────────────────────────────────────
# Live API model name (confirmed via models.list on Vertex AI)
LIVE_MODEL = "gemini-live-2.5-flash-native-audio"
# ──────────────────────────────────────────────────────────

async def send_mic_audio(session, p_audio, state):
    """Continuously reads from local mic hardware and streams raw bytes to the cloud."""
    input_stream = p_audio.open(
        format=pyaudio.paInt16,
        channels=CHANNELS,
        rate=INPUT_SAMPLE_RATE,
        input=True,
        frames_per_buffer=CHUNK_SIZE
    )
    
    print("[AUDIO] Microphone stream open. Talk whenever you want...")
    heartbeat = 0
    try:
        while True:
            data = input_stream.read(CHUNK_SIZE, exception_on_overflow=False)
            
            # Mute mic while model is speaking to prevent echo feedback
            if not state["is_playing"]:
                await session.send_realtime_input(
                    audio=types.Blob(
                        data=data,
                        mime_type="audio/pcm;rate=16000"
                    )
                )
            
            heartbeat += 1
            if heartbeat % (INPUT_SAMPLE_RATE // CHUNK_SIZE * 5) == 0:  # ~every 5s
                status = "🔇 muted (robot speaking)" if state["is_playing"] else "🎤 listening..."
                print(f"[MIC] {status}")
            
            await asyncio.sleep(0.001)
    except asyncio.CancelledError:
        pass
    finally:
        input_stream.stop_stream()
        input_stream.close()

async def receive_speaker_audio(session, p_audio, state):
    """Listens to WebSocket replies and plays audio chunks out of the hardware speaker instantly."""
    output_stream = p_audio.open(
        format=pyaudio.paInt16,
        channels=CHANNELS,
        rate=OUTPUT_SAMPLE_RATE,
        output=True,
        frames_per_buffer=CHUNK_SIZE
    )
    
    print("[AUDIO] Speaker playback engine ready.")
    audio_chunks_received = 0
    try:
        async for response in session.receive():
            server_content = response.server_content

            if server_content is None:
                if hasattr(response, 'setup_complete') and response.setup_complete:
                    print("[INFO] Setup complete — ready for conversation.")
                continue

            # Handle model turn (audio/text parts)
            if server_content.model_turn:
                if audio_chunks_received == 0:
                    state["is_playing"] = True  # Mute mic
                for part in server_content.model_turn.parts:
                    if part.inline_data:
                        output_stream.write(part.inline_data.data)
                        audio_chunks_received += 1
                    elif part.text:
                        print(f"[ROBOT] {part.text}")

            # Handle turn completion
            if server_content.turn_complete:
                if audio_chunks_received > 0:
                    print(f"[INFO] Turn complete ({audio_chunks_received} chunks) — listening again...")
                    audio_chunks_received = 0
                state["is_playing"] = False  # Unmute mic

    except asyncio.CancelledError:
        pass
    finally:
        output_stream.stop_stream()
        output_stream.close()

async def main():
    # Determine backend: Vertex AI (needs project+location) or plain Gemini API key
    vertex_key = os.environ.get("GOOGLE_CLOUD_API_KEY", "")
    plain_key  = os.environ.get("GEMINI_API_KEY", "")
    use_vertex = bool(vertex_key) or os.environ.get("GOOGLE_GENAI_USE_VERTEXAI", "").upper() == "TRUE"
    api_key    = vertex_key or plain_key

    if not api_key:
        print("[ERROR] No API key found. Set one of:")
        print('  export GOOGLE_CLOUD_API_KEY="AIzaSy..."   (Vertex AI)')
        print('  export GEMINI_API_KEY="AIzaSy..."          (Gemini Developer API)')
        sys.exit(1)

    # Build client
    if use_vertex:
        project  = os.environ.get("GOOGLE_CLOUD_PROJECT", "")
        location = os.environ.get("GOOGLE_CLOUD_LOCATION", "us-central1")
        if not project:
            print("[ERROR] Vertex AI requires GOOGLE_CLOUD_PROJECT env var.")
            print('  export GOOGLE_CLOUD_PROJECT="your-gcp-project-id"')
            print('  export GOOGLE_CLOUD_LOCATION="us-central1"  (optional, default us-central1)')
            sys.exit(1)
        client = genai.Client(
            vertexai=True,
            project=project,
            location=location,
        )
        backend_label = f"Vertex AI ({project}/{location})"
    else:
        client = genai.Client(api_key=api_key)
        backend_label = "Gemini Developer API"

    print(f"[INFO] Backend: {backend_label}")
    
    # Configure live connection specs
    config = types.LiveConnectConfig(
        response_modalities=["AUDIO"],
        speech_config=types.SpeechConfig(
            voice_config=types.VoiceConfig(
                prebuilt_voice_config=types.PrebuiltVoiceConfig(
                    voice_name="Puck"
                )
            )
        ),
        # Explicit VAD config — ensures multi-turn works reliably
        realtime_input_config=types.RealtimeInputConfig(
            automatic_activity_detection=types.AutomaticActivityDetection(
                disabled=False,
                start_of_speech_sensitivity=types.StartSensitivity.START_SENSITIVITY_HIGH,
                end_of_speech_sensitivity=types.EndSensitivity.END_SENSITIVITY_LOW,
                prefix_padding_ms=300,
                silence_duration_ms=1000,
            ),
        ),
        input_audio_transcription=types.AudioTranscriptionConfig(),
        system_instruction=types.Content(
            parts=[types.Part.from_text(text=
                "You are the conversational brain of a Unitree G1 humanoid robot. "
                "Keep your answers short, crisp, and conversational. Do not use formatting or bullet points."
            )]
        )
    )

    # Initialize PyAudio controller instance
    p_audio = pyaudio.PyAudio()
    
    print(f"[INFO] Connecting to {LIVE_MODEL} via WebSockets...")
    try:
        async with client.aio.live.connect(model=LIVE_MODEL, config=config) as session:
            print("\n" + "="*50)
            print(" LIVE CONNECTION ESTABLISHED — START TALKING TO YOUR ROBOT")
            print("="*50 + "\n")
            
            # Shared state between mic sender and speaker receiver
            state = {"is_playing": False}
            
            mic_task = asyncio.create_task(send_mic_audio(session, p_audio, state))
            speaker_task = asyncio.create_task(receive_speaker_audio(session, p_audio, state))
            
            # Keep both loops running indefinitely until interrupted
            await asyncio.gather(mic_task, speaker_task)
            
    except Exception as e:
        print(f"[ERROR] Session broken or disconnected: {e}")
    finally:
        p_audio.terminate()
        print("[INFO] Audio engine terminated safely.")

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[INFO] Session ended by user.")