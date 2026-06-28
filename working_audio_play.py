#!/usr/bin/env python3
"""
play_red_light.py — Play red_light.wav through the Unitree G1 at max volume
============================================================================

The G1 AudioClient.PlayStream requires 16-bit PCM, 16 kHz, mono.
This script:
  1. Reads the WAV header to detect exact duration automatically.
  2. Converts to 16 kHz mono 16-bit using stdlib only (no extra deps).
  3. Sets the G1 speaker volume to 100.
  4. Streams in chunks to the robot.
  5. Waits for the FULL detected duration before calling PlayStop —
     ensuring the complete audio always plays regardless of file length.

Usage (from inside the g1_voice_agent conda env):
    source /home/unitree/miniforge3/etc/profile.d/conda.sh
    conda activate g1_voice_env
    unset CYCLONEDDS_HOME
    export CYCLONEDDS_URI=~/cyclonedds_ws/cyclonedds.xml
    python3 play_red_light.py [<network_interface>]

    network_interface defaults to "eth0"
"""

import audioop
import os
import sys
import time
import wave

# ── Path ──────────────────────────────────────────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WAV_PATH = sys.argv[2] if len(sys.argv) > 2 else os.path.join(SCRIPT_DIR, "red_light.wav")

# G1 AudioClient firmware requirements — do NOT change these
TARGET_RATE  = 16000   # Hz
TARGET_WIDTH = 2       # bytes per sample (16-bit signed)

# How many bytes to send per PlayStream call (3 s of audio at 16 kHz mono)
CHUNK_BYTES = 96000

# Delay between chunk sends — just rate-limits the DDS write, NOT playback timing
CHUNK_SEND_INTERVAL = 1.0   # seconds

# Safety margin added to the final wait so the hw buffer fully drains
DRAIN_GRACE_SEC = 0.5       # seconds

# ── SDK imports ───────────────────────────────────────────────────────────────
try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    HAS_SDK = True
except ImportError:
    HAS_SDK = False
    print("[WARN] unitree_sdk2py not found — running in DRY-RUN mode (no audio output).")


# ─────────────────────────────────────────────────────────────────────────────
def load_and_convert_wav(path: str) -> tuple:
    """
    Read a WAV file, detect its exact duration from the file header, and
    return (pcm_bytes, source_duration_secs) where pcm_bytes is the audio
    converted to 16 kHz mono 16-bit PCM ready for PlayStream.

    Conversion steps (all stdlib, no extra packages):
      1. lin2lin  — normalise to 16-bit if source is 8/24/32-bit
      2. tomono   — downmix stereo (or strip to ch-0 for >2ch)
      3. ratecv   — resample to 16 kHz if source rate differs

    Returns
    -------
    pcm_bytes : bytes
        Ready-to-stream PCM data.
    src_duration : float
        Exact audio duration in seconds, read from the WAV header BEFORE
        any conversion — this is the ground truth for playback timing.
    """
    print(f"[WAV ] Loading  : {path}")
    with wave.open(path, "rb") as wf:
        src_channels = wf.getnchannels()
        src_rate     = wf.getframerate()
        src_width    = wf.getsampwidth()   # bytes per sample per channel
        n_frames     = wf.getnframes()
        raw_pcm      = wf.readframes(n_frames)

    # Exact duration derived directly from the WAV header — reliable for any file
    src_duration = n_frames / src_rate

    print(f"[WAV ] Detected : {src_channels}ch  {src_rate} Hz  "
          f"{src_width * 8}-bit  {n_frames} frames  "
          f"→  duration = {src_duration:.3f}s")

    # ── 1. Normalise bit depth to 16-bit ─────────────────────────────────────
    if src_width != TARGET_WIDTH:
        raw_pcm  = audioop.lin2lin(raw_pcm, src_width, TARGET_WIDTH)
        src_width = TARGET_WIDTH

    # ── 2. Downmix to mono ────────────────────────────────────────────────────
    if src_channels == 2:
        raw_pcm     = audioop.tomono(raw_pcm, TARGET_WIDTH, 0.5, 0.5)
        src_channels = 1
    elif src_channels > 2:
        # Keep channel 0, discard the rest
        step    = src_channels * TARGET_WIDTH
        raw_pcm = bytes(
            b for i in range(0, len(raw_pcm), step)
            for b in raw_pcm[i : i + TARGET_WIDTH]
        )
        src_channels = 1

    # ── 3. Resample to 16 kHz ─────────────────────────────────────────────────
    if src_rate != TARGET_RATE:
        raw_pcm, _ = audioop.ratecv(
            raw_pcm, TARGET_WIDTH, src_channels,
            src_rate, TARGET_RATE, None,
        )

    pcm_duration = len(raw_pcm) / (TARGET_RATE * TARGET_WIDTH)
    print(f"[WAV ] Converted: 1ch  {TARGET_RATE} Hz  16-bit  "
          f"{len(raw_pcm)} bytes  ({pcm_duration:.3f}s)")

    return raw_pcm, src_duration


# ─────────────────────────────────────────────────────────────────────────────
def play_full_audio(client: "AudioClient",
                    pcm_data: bytes,
                    duration_secs: float,
                    stream_name: str = "red_light"):
    """
    Stream pcm_data to the G1 and block until the FULL audio has played.

    Parameters
    ----------
    client       : AudioClient from the Unitree SDK
    pcm_data     : 16 kHz mono 16-bit PCM bytes
    duration_secs: exact playback duration detected from the WAV header —
                   used to calculate precisely how long to wait before stopping
    stream_name  : identifier sent to the robot's audio service
    """
    total_bytes = len(pcm_data)
    n_chunks    = (total_bytes + CHUNK_BYTES - 1) // CHUNK_BYTES
    stream_id   = str(int(time.time() * 1000))   # unique ID per session

    print(f"\n[PLAY] ─────────────────────────────────────────────")
    print(f"[PLAY] Audio duration : {duration_secs:.3f}s")
    print(f"[PLAY] PCM size       : {total_bytes} bytes")
    print(f"[PLAY] Chunks         : {n_chunks}  ({CHUNK_BYTES} bytes each)")
    print(f"[PLAY] ─────────────────────────────────────────────")

    # Record the moment the first byte leaves — this is t=0 for playback
    play_start  = time.time()
    offset      = 0
    chunk_index = 0

    while offset < total_bytes:
        chunk    = pcm_data[offset : offset + CHUNK_BYTES]
        ret, _   = client.PlayStream(stream_name, stream_id, chunk)
        sent_sec = len(chunk) / (TARGET_RATE * TARGET_WIDTH)

        if ret != 0:
            print(f"[ERR ] Chunk {chunk_index} failed (code={ret}) — aborting stream.")
            # Even on error, wait for whatever was already buffered
            break

        print(f"[PLAY] Chunk {chunk_index:>2d}  "
              f"offset={offset:>8d}  "
              f"size={len(chunk):>6d} B  "
              f"({sent_sec:.2f}s of audio)  ✓")

        offset      += CHUNK_BYTES
        chunk_index += 1

        # Brief pause between sends — only to avoid flooding DDS,
        # NOT to control playback timing (that's handled below)
        if offset < total_bytes:
            time.sleep(CHUNK_SEND_INTERVAL)

    # ── Wait for the full audio duration before stopping ─────────────────────
    #
    # The robot buffers all the chunks we sent and plays them back in real time.
    # Calling PlayStop() early kills the buffered audio mid-playback.
    #
    # Strategy:
    #   deadline = play_start + full_duration + grace_margin
    #   sleep until deadline so every sample has time to reach the speaker.
    #
    # This automatically scales to any file length because `duration_secs` is
    # derived directly from the WAV header frame count in load_and_convert_wav().
    #
    deadline     = play_start + duration_secs + DRAIN_GRACE_SEC
    wait_secs    = deadline - time.time()

    if wait_secs > 0:
        elapsed = time.time() - play_start
        print(f"\n[PLAY] All chunks sent after {elapsed:.2f}s elapsed.")
        print(f"[PLAY] Waiting {wait_secs:.2f}s more for full {duration_secs:.2f}s "
              f"audio to finish playing…")
        time.sleep(wait_secs)
    else:
        print(f"[PLAY] Playback already complete (send took longer than audio duration).")

    print(f"[PLAY] ✓ Full audio played — sending PlayStop.")


# ─────────────────────────────────────────────────────────────────────────────
def main():
    net_interface = sys.argv[1] if len(sys.argv) > 1 else "eth0"

    # ── 1. Load WAV and detect duration ──────────────────────────────────────
    if not os.path.isfile(WAV_PATH):
        print(f"[ERR ] WAV file not found: {WAV_PATH}")
        sys.exit(1)

    pcm_data, duration_secs = load_and_convert_wav(WAV_PATH)

    # ── 2. SDK path ───────────────────────────────────────────────────────────
    if HAS_SDK:
        print(f"\n[SDK ] Initialising DDS on '{net_interface}'…")
        ChannelFactoryInitialize(0, net_interface)

        client = AudioClient()
        client.SetTimeout(10.0)
        client.Init()

        # ── 3. Max volume ─────────────────────────────────────────────────────
        ret = client.SetVolume(100)
        print(f"[VOL ] SetVolume(100) → code={ret}")

        # ── 4. Stream + wait for full playback ────────────────────────────────
        play_full_audio(client, pcm_data, duration_secs, stream_name="red_light")

        # ── 5. Stop (called only AFTER full duration has elapsed) ─────────────
        client.PlayStop("red_light")
        print("[DONE] Playback complete.\n")

    else:
        # Dry-run summary
        n_chunks = (len(pcm_data) + CHUNK_BYTES - 1) // CHUNK_BYTES
        print(f"\n[DRY ] Detected audio duration : {duration_secs:.3f}s")
        print(f"[DRY ] PCM size after convert  : {len(pcm_data)} bytes")
        print(f"[DRY ] Would send {n_chunks} chunk(s) then wait "
              f"{duration_secs:.2f}s + {DRAIN_GRACE_SEC}s grace before PlayStop.")
        print("[DRY ] Connect to a live robot to hear audio.\n")


if __name__ == "__main__":
    main()
