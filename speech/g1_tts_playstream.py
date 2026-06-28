"""
g1_tts_playstream.py — Edge TTS → amplify → PlayStream on Unitree G1 speaker.

Generates speech via Microsoft Edge TTS (free, no API key), amplifies the
PCM data for louder output, then streams it via AudioClient.PlayStream.

Usage:
    python3 g1_tts_playstream.py <network_interface> <text> [gain] [voice]

    network_interface : e.g. enp4s0
    text              : text to speak (quote it if multi-word)
    gain              : volume amplification multiplier, default 2.0 (2x louder)
    voice             : Edge TTS voice name, default en-US-AriaNeural

Examples:
    python3 g1_tts_playstream.py enp4s0 "Hello, I am your robot assistant."
    python3 g1_tts_playstream.py enp4s0 "Hello!" 3.0
    python3 g1_tts_playstream.py enp4s0 "Hello!" 2.0 en-GB-SoniaNeural

Popular voices:
    ne-NP-HemkalaNeural   (Nepali female, default)
    ne-NP-SagarNeural     (Nepali male)
    hi-IN-SwaraNeural     (Hindi female — close to Nepali accent)
    en-IN-NeerjaNeural    (Indian English female)
    en-US-AriaNeural      (US English female)
    en-US-GuyNeural       (US English male)
"""

import sys
import struct
import asyncio
import tempfile
import os

import edge_tts
from pydub import AudioSegment

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient


# ── G1 AudioClient requirements — DO NOT change ──
SAMPLE_RATE   = 16000
NUM_CHANNELS  = 1
BITS          = 16
CHUNK_BYTES   = 96000   # 3 seconds per chunk @ 16kHz 16-bit mono
SLEEP_BETWEEN = 1.0     # seconds between chunks
# ─────────────────────────────────────────────────


async def edge_tts_to_mp3(text: str, voice: str, mp3_path: str):
    """Generate TTS via Edge TTS and save as MP3."""
    communicate = edge_tts.Communicate(text, voice)
    await communicate.save(mp3_path)


def mp3_to_pcm_bytes(mp3_path: str, gain: float) -> bytes:
    """
    Convert MP3 → 16kHz mono 16-bit PCM, apply gain amplification.
    Clamps samples to int16 range to prevent clipping distortion.
    """
    audio = AudioSegment.from_mp3(mp3_path)
    audio = audio.set_frame_rate(SAMPLE_RATE).set_channels(NUM_CHANNELS).set_sample_width(2)

    # Read raw int16 samples
    raw = audio.raw_data
    n_samples = len(raw) // 2
    samples = struct.unpack(f"<{n_samples}h", raw)

    # Amplify with clamping
    amplified = []
    for s in samples:
        val = int(s * gain)
        val = max(-32768, min(32767, val))   # clamp to int16 range
        amplified.append(val)

    return struct.pack(f"<{n_samples}h", *amplified)


def play_pcm_stream(client: AudioClient, pcm_bytes: bytes, stream_name: str = "tts"):
    """Send PCM bytes to robot speaker via PlayStream in chunks."""
    import time
    stream_id = str(int(time.time() * 1000))
    offset = 0
    chunk_index = 0
    total = len(pcm_bytes)
    total_duration = total / (SAMPLE_RATE * 2)  # total audio seconds

    print(f"[INFO] Streaming {total} bytes ({total_duration:.1f}s audio) to robot speaker...")

    t_start = time.time()
    while offset < total:
        chunk = pcm_bytes[offset: offset + CHUNK_BYTES]
        ret_code, _ = client.PlayStream(stream_name, stream_id, chunk)
        if ret_code != 0:
            print(f"[ERROR] PlayStream chunk {chunk_index} failed, code={ret_code}")
            return
        print(f"[INFO] Chunk {chunk_index} sent ({len(chunk)} bytes)")
        offset += CHUNK_BYTES
        chunk_index += 1

    # Wait until the robot has finished playing all audio before stopping.
    # elapsed = time spent sending chunks; remaining = audio still playing on robot.
    elapsed = time.time() - t_start
    remaining = total_duration - elapsed + 0.3   # +0.3s safety margin
    if remaining > 0:
        print(f"[INFO] Waiting {remaining:.2f}s for robot to finish playback...")
        time.sleep(remaining)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)

    net_iface = sys.argv[1]
    text      = sys.argv[2]
    gain      = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
    voice     = sys.argv[4] if len(sys.argv) > 4 else "ne-NP-HemkalaNeural"

    print(f"[INFO] Text   : {text}")
    print(f"[INFO] Voice  : {voice}")
    print(f"[INFO] Gain   : {gain}x")
    print(f"[INFO] Iface  : {net_iface}")

    # 1. Generate TTS → temp MP3
    with tempfile.NamedTemporaryFile(suffix=".mp3", delete=False) as tmp:
        mp3_path = tmp.name

    try:
        print("[INFO] Generating speech via Edge TTS...")
        asyncio.run(edge_tts_to_mp3(text, voice, mp3_path))
        print(f"[INFO] MP3 saved to {mp3_path}")

        # 2. Convert MP3 → amplified 16kHz mono 16-bit PCM
        print(f"[INFO] Converting and amplifying (gain={gain}x)...")
        pcm_bytes = mp3_to_pcm_bytes(mp3_path, gain)
        print(f"[INFO] PCM ready: {len(pcm_bytes)} bytes")

        # 3. Init robot AudioClient
        print(f"[INFO] Connecting to robot via {net_iface}...")
        ChannelFactoryInitialize(0, net_iface)
        client = AudioClient()
        client.SetTimeout(10.0)
        client.Init()

        # Set volume to max
        client.SetVolume(100)
        print("[INFO] Volume set to 100.")

        # 4. Stream to robot speaker
        play_pcm_stream(client, pcm_bytes)

        # 5. Stop cleanly
        client.PlayStop("tts")
        print("[INFO] Done.")

    finally:
        if os.path.exists(mp3_path):
            os.unlink(mp3_path)


if __name__ == "__main__":
    main()
