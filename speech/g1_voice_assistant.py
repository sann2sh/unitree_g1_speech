"""
g1_voice_assistant.py — Full voice assistant for Unitree G1 robot.

Pipeline:
  1. Record audio (G1 mic or local PC mic)
  2. Send WAV to Gemini 2.5 Flash via Vertex AI (audio understanding + LLM + Google Search)
  3. Convert Gemini's text response → speech via Edge TTS (auto language detect)
  4. Amplify and play (G1 speaker or local PC speaker)
  5. Loop forever (Ctrl+C to quit)

Usage (Robot mode):
    python3 g1_voice_assistant.py enp4s0 192.168.123.99 [options]

Usage (PC test mode — no robot needed):
    python3 g1_voice_assistant.py --pc [options]

Options:
    --listen=N        : Record N seconds per question (default: 5)
    --gain=N          : TTS volume amplification (default: 3.0)
    --pc              : Use local PC mic + speakers instead of robot

Environment:
    GOOGLE_CLOUD_API_KEY  : Vertex AI API key (preferred — enables Google Search grounding)
    GEMINI_API_KEY        : Fallback — plain Gemini API key (no Google Search)
    GOOGLE_GENAI_USE_VERTEXAI : Set to TRUE if using Vertex AI (auto-detected from key)

Examples:
    export GOOGLE_CLOUD_API_KEY="AIzaSy..."
    export GOOGLE_GENAI_USE_VERTEXAI=TRUE
    python3 g1_voice_assistant.py --pc
    python3 g1_voice_assistant.py --pc --listen=7
    python3 g1_voice_assistant.py enp4s0 192.168.123.99
    python3 g1_voice_assistant.py enp4s0 192.168.123.99 --listen=7 --gain=5.0
"""

import sys
import os
import struct
import asyncio
import tempfile
import time
import signal
import subprocess

import edge_tts
from pydub import AudioSegment
from google import genai
from google.genai import types as genai_types

# ── G1 audio constants — DO NOT change ──────────────────
MIC_GROUP_IP   = "239.168.123.161"
MIC_PORT       = 5555
SAMPLE_RATE    = 16000
NUM_CHANNELS   = 1
CHUNK_BYTES    = 96000   # 3 seconds per PlayStream chunk
# ────────────────────────────────────────────────────────

# ── Language code → Edge TTS voice ───────────────────────
VOICE_MAP = {
    "ne": "ne-NP-HemkalaNeural",   # Nepali female
    "hi": "hi-IN-SwaraNeural",      # Hindi female
    "en": "en-US-AriaNeural",       # English US female
    "zh": "zh-CN-XiaoxiaoNeural",   # Chinese Mandarin female
    "es": "es-ES-ElviraNeural",      # Spanish female
    "fr": "fr-FR-DeniseNeural",      # French female
    "de": "de-DE-KatjaNeural",       # German female
    "ja": "ja-JP-NanamiNeural",      # Japanese female
    "ko": "ko-KR-SunHiNeural",       # Korean female
    "ar": "ar-SA-ZariyahNeural",     # Arabic female
}
DEFAULT_VOICE = "ne-NP-HemkalaNeural"
# ────────────────────────────────────────────────────────

ROBOT_SYSTEM_PROMPT = """You are the voice assistant of a Unitree G1 humanoid robot.
You are knowledgeable, helpful, concise, and friendly.

RESPONSE RULES:
- Keep answers 3-5 sentences. Short enough to speak aloud, long enough to be useful.
- Do not use bullet points, markdown, numbers, or special characters — plain spoken language only.
- Be SPECIFIC and DETAILED. Never give vague or generic answers.
- For DIRECTIONS: give actual step-by-step route details — which road to take, which direction to walk, landmarks to look for, approximate distance and time. Do NOT just say "take a taxi" or "take a bus" without specifics.
- For FACTUAL questions: give concrete facts, names, dates, numbers.
- Respond in the same language the person used in the audio.

OUTPUT FORMAT — You MUST respond with ONLY a JSON object, no extra text:
{"lang": "<ISO 639-1 language code>", "text": "<your spoken response>"}
Examples:
  Nepali input  → {"lang": "ne", "text": "नमस्ते! म तपाईंलाई कसरी मद्दत गर्न सक्छु?"}
  English input → {"lang": "en", "text": "Hello! How can I help you today?"}
  Hindi input   → {"lang": "hi", "text": "नमस्ते! मैं आपकी कैसे मदद कर सकता हूँ?"}"""


# ─── TTS ────────────────────────────────────────────────

async def _edge_tts_to_mp3(text: str, voice: str, mp3_path: str):
    communicate = edge_tts.Communicate(text, voice)
    await communicate.save(mp3_path)


def text_to_pcm(text: str, voice: str, gain: float) -> bytes:
    """Edge TTS → MP3 → amplified 16kHz mono 16-bit PCM bytes."""
    with tempfile.NamedTemporaryFile(suffix=".mp3", delete=False) as tmp:
        mp3_path = tmp.name
    try:
        asyncio.run(_edge_tts_to_mp3(text, voice, mp3_path))
        audio = AudioSegment.from_mp3(mp3_path)
        audio = audio.set_frame_rate(SAMPLE_RATE).set_channels(NUM_CHANNELS).set_sample_width(2)
        raw = audio.raw_data
        n = len(raw) // 2
        samples = struct.unpack(f"<{n}h", raw)
        amplified = [max(-32768, min(32767, int(s * gain))) for s in samples]
        return struct.pack(f"<{n}h", *amplified)
    finally:
        if os.path.exists(mp3_path):
            os.unlink(mp3_path)


def text_to_mp3(text: str, voice: str) -> str:
    """Edge TTS → temp MP3 file. Caller must delete the file."""
    tmp = tempfile.NamedTemporaryFile(suffix=".mp3", delete=False)
    mp3_path = tmp.name
    tmp.close()
    asyncio.run(_edge_tts_to_mp3(text, voice, mp3_path))
    return mp3_path


# ─── Robot playback ─────────────────────────────────────

def play_pcm_robot(client, pcm_bytes: bytes, stream_name: str = "assistant"):
    """Stream PCM to robot speaker, wait for full playback before returning."""
    stream_id  = str(int(time.time() * 1000))
    total      = len(pcm_bytes)
    duration   = total / (SAMPLE_RATE * 2)
    offset     = 0
    chunk_idx  = 0
    t_start    = time.time()

    while offset < total:
        chunk = pcm_bytes[offset: offset + CHUNK_BYTES]
        ret, _ = client.PlayStream(stream_name, stream_id, chunk)
        if ret != 0:
            print(f"[WARN] PlayStream chunk {chunk_idx} failed (code={ret})")
            return
        offset    += CHUNK_BYTES
        chunk_idx += 1

    elapsed   = time.time() - t_start
    remaining = duration - elapsed + 0.3
    if remaining > 0:
        time.sleep(remaining)
    client.PlayStop(stream_name)


# ─── PC local record / playback ────────────────────────

def record_pc_mic(wav_path: str, seconds: float):
    """Record from local PC mic using arecord (ALSA)."""
    print(f"[INFO] Recording from PC mic for {seconds}s...")
    cmd = [
        "arecord",
        "-f", "S16_LE",     # 16-bit signed little-endian
        "-r", str(SAMPLE_RATE),
        "-c", str(NUM_CHANNELS),
        "-t", "wav",
        "-d", str(int(seconds)),
        wav_path,
    ]
    try:
        subprocess.run(cmd, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        print(f"[INFO] PC mic recorded → {wav_path}")
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f"arecord failed: {e.stderr.decode().strip()}")


def play_pc_speaker(mp3_path: str):
    """Play audio on PC speakers using ffplay (quiet mode)."""
    print("[INFO] Playing on PC speakers...")
    try:
        subprocess.run(
            ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", mp3_path],
            check=True,
        )
    except FileNotFoundError:
        # Fallback to aplay with WAV conversion
        wav_tmp = mp3_path + ".wav"
        subprocess.run(
            ["ffmpeg", "-y", "-i", mp3_path, "-ar", str(SAMPLE_RATE),
             "-ac", str(NUM_CHANNELS), "-f", "wav", wav_tmp],
            check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )
        subprocess.run(["aplay", wav_tmp], check=True,
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        os.unlink(wav_tmp)
    print("[INFO] Done playing.")


# ─── Gemini (Vertex AI + ADK) ───────────────────────────

import json as _json
import re as _re

GEMINI_MODEL = "gemini-2.5-flash"

# Safety filters OFF — robot needs to handle all topics
SAFETY_SETTINGS = [
    genai_types.SafetySetting(category="HARM_CATEGORY_HATE_SPEECH", threshold="OFF"),
    genai_types.SafetySetting(category="HARM_CATEGORY_DANGEROUS_CONTENT", threshold="OFF"),
    genai_types.SafetySetting(category="HARM_CATEGORY_SEXUALLY_EXPLICIT", threshold="OFF"),
    genai_types.SafetySetting(category="HARM_CATEGORY_HARASSMENT", threshold="OFF"),
]


def _build_genai_config(use_search: bool) -> genai_types.GenerateContentConfig:
    """Build Gemini config — with Google Search when on Vertex AI."""
    tools = [genai_types.Tool(google_search=genai_types.GoogleSearch())] if use_search else []
    return genai_types.GenerateContentConfig(
        temperature=1,
        top_p=1,
        max_output_tokens=1024,
        safety_settings=SAFETY_SETTINGS,
        tools=tools,
        system_instruction=[genai_types.Part.from_text(text=ROBOT_SYSTEM_PROMPT)],
        thinking_config=genai_types.ThinkingConfig(thinking_budget=-1),
    )


def ask_gemini(client, wav_path: str, use_search: bool) -> tuple:
    """Send WAV audio to Gemini, get JSON {lang, text}, return (text, lang_code)."""
    print("[INFO] Sending audio to Gemini...")

    # Read WAV as raw bytes — works with both Vertex AI and Gemini Developer API
    with open(wav_path, "rb") as f:
        audio_bytes = f.read()

    audio_part = genai_types.Part.from_bytes(data=audio_bytes, mime_type="audio/wav")
    prompt = "Listen carefully to this audio and respond according to your instructions."

    config = _build_genai_config(use_search)

    print(f"[INFO] Asking {GEMINI_MODEL} (search={'ON' if use_search else 'OFF'})...")

    # Use streaming to handle thinking model chunks properly
    full_text = ""
    for chunk in client.models.generate_content_stream(
        model=GEMINI_MODEL,
        contents=[audio_part, prompt],
        config=config,
    ):
        if not chunk.candidates or not chunk.candidates[0].content or not chunk.candidates[0].content.parts:
            continue
        if chunk.text:
            full_text += chunk.text

    raw = full_text.strip()

    # Parse JSON — strip markdown code fences if present
    clean = _re.sub(r"^```[a-z]*\n?", "", raw, flags=_re.MULTILINE)
    clean = _re.sub(r"```$", "", clean, flags=_re.MULTILINE).strip()
    try:
        data = _json.loads(clean)
        lang_code = str(data.get("lang", "en")).strip().lower()
        text      = str(data.get("text", "")).strip()
        return text, lang_code
    except Exception:
        print(f"[WARN] Could not parse Gemini JSON, using raw text. Raw: {raw[:120]}")
        return raw, "en"


# ─── Main loop ──────────────────────────────────────────

def parse_args():
    opts = {
        "listen": 5.0,
        "gain":   3.0,
        "pc":     False,
    }
    positional = []
    for arg in sys.argv[1:]:
        if arg == "--pc":
            opts["pc"] = True
        elif arg.startswith("--"):
            key, _, val = arg[2:].partition("=")
            if key in opts:
                if isinstance(opts[key], float):
                    opts[key] = float(val)
                elif isinstance(opts[key], bool):
                    opts[key] = val.lower() in ("true", "1", "yes", "")
                else:
                    opts[key] = val
        else:
            positional.append(arg)
    return positional, opts


def main():
    positional, opts = parse_args()
    pc_mode    = opts["pc"]
    listen_sec = float(opts["listen"])
    gain       = float(opts["gain"])

    # Validate args
    if not pc_mode and len(positional) < 2:
        print(__doc__)
        sys.exit(1)

    # Init Gemini — prefer Vertex AI (GOOGLE_CLOUD_API_KEY), fallback to GEMINI_API_KEY
    vertex_key = os.environ.get("GOOGLE_CLOUD_API_KEY", "")
    plain_key  = os.environ.get("GEMINI_API_KEY", "")
    # Also accept key as positional arg
    if not pc_mode and len(positional) > 2:
        plain_key = positional[2]

    use_vertex = bool(vertex_key) or os.environ.get("GOOGLE_GENAI_USE_VERTEXAI", "").upper() == "TRUE"
    api_key = vertex_key or plain_key

    if not api_key:
        print("[ERROR] No API key found. Set one of:")
        print('  export GOOGLE_CLOUD_API_KEY="AIzaSy..."   (Vertex AI — enables Google Search)')
        print('  export GEMINI_API_KEY="AIzaSy..."          (plain Gemini — no Search)')
        sys.exit(1)

    net_iface = positional[0] if not pc_mode else "N/A"
    iface_ip  = positional[1] if not pc_mode else "N/A"

    mode_label = "PC TEST MODE" if pc_mode else "ROBOT MODE"
    print("=" * 55)
    print(f"  G1 Voice Assistant — {mode_label}")
    print("=" * 55)
    if not pc_mode:
        print(f"  Interface : {net_iface}  |  Mic IP: {iface_ip}")
    else:
        print(f"  Input     : PC microphone (arecord)")
        print(f"  Output    : PC speakers (ffplay)")
    print(f"  Listen    : {listen_sec}s  |  Gain: {gain}x")
    print(f"  Backend   : {'Vertex AI' if use_vertex else 'Gemini API'}  |  Model: {GEMINI_MODEL}")
    print(f"  Search    : {'ON' if use_vertex else 'OFF'}  |  Languages: {list(VOICE_MAP.keys())}")
    print("=" * 55)

    gemini_client = genai.Client(api_key=api_key, vertexai=use_vertex)
    use_search = use_vertex  # Google Search only available on Vertex AI
    print(f"[INFO] Gemini client ready.")

    # Init robot (only in robot mode)
    audio_client = None
    if not pc_mode:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
        print(f"[INFO] Connecting to robot via {net_iface}...")
        ChannelFactoryInitialize(0, net_iface)
        audio_client = AudioClient()
        audio_client.SetTimeout(10.0)
        audio_client.Init()
        audio_client.SetVolume(100)
        print("[INFO] Robot AudioClient ready.")

    print()

    # Temp WAV file reused each round
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as tmp:
        tmp_wav = tmp.name

    def cleanup(sig=None, frame=None):
        print("\n[INFO] Shutting down...")
        if audio_client:
            audio_client.PlayStop("assistant")
        if os.path.exists(tmp_wav):
            os.unlink(tmp_wav)
        sys.exit(0)

    signal.signal(signal.SIGINT,  cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    round_num = 0
    while True:
        round_num += 1
        print(f"\n{'─'*55}")
        print(f"  Round {round_num} — Listening for {listen_sec}s... (Ctrl+C to quit)")
        print(f"{'─'*55}")

        # 1. Record audio
        try:
            if pc_mode:
                record_pc_mic(tmp_wav, listen_sec)
            else:
                sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                from wav import record_pcm_multicast_to_wav
                record_pcm_multicast_to_wav(
                    output_wav    = tmp_wav,
                    group_ip      = MIC_GROUP_IP,
                    port          = MIC_PORT,
                    iface_ip      = iface_ip,
                    record_seconds= listen_sec,
                    sample_rate   = SAMPLE_RATE,
                    num_channels  = NUM_CHANNELS,
                )
        except RuntimeError as e:
            print(f"[ERROR] Recording failed: {e}")
            time.sleep(2)
            continue

        # 2. Send to Gemini → get text + detected language
        try:
            answer, lang_code = ask_gemini(gemini_client, tmp_wav, use_search)
        except Exception as e:
            err_str = str(e)
            if "API_KEY_INVALID" in err_str or "400" in err_str or "403" in err_str:
                print(f"[FATAL] Invalid API key or auth error: {e}")
                print("[FATAL] Get a valid key at https://aistudio.google.com")
                cleanup()
            if "429" in err_str or "quota" in err_str.lower():
                wait = 30
                print(f"[WARN] Rate limited. Waiting {wait}s before retry...")
                time.sleep(wait)
            else:
                print(f"[ERROR] Gemini API failed: {e}")
                time.sleep(3)
            continue

        # Pick TTS voice based on detected language
        tts_voice = VOICE_MAP.get(lang_code, DEFAULT_VOICE)
        print(f"\n[GEMINI] lang={lang_code}  voice={tts_voice}")
        print(f"[GEMINI] {answer}\n")

        # 3. Generate TTS audio
        if pc_mode:
            # PC mode: generate MP3 and play locally
            try:
                mp3_path = text_to_mp3(answer, tts_voice)
                play_pc_speaker(mp3_path)
                os.unlink(mp3_path)
            except Exception as e:
                print(f"[ERROR] TTS/playback failed: {e}")
                time.sleep(2)
                continue
        else:
            # Robot mode: generate PCM and stream to robot
            try:
                pcm = text_to_pcm(answer, tts_voice, gain)
            except Exception as e:
                print(f"[ERROR] TTS failed: {e}")
                time.sleep(2)
                continue
            print("[INFO] Speaking...")
            play_pcm_robot(audio_client, pcm)
            print("[INFO] Done speaking.")


if __name__ == "__main__":
    main()
