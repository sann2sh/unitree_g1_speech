#!/usr/bin/env python3
"""
perform_action.py — Synchronized motion + audio performer for Unitree G1
=========================================================================

Plays a robot motion AND an audio file at the same time, with a configurable
audio start delay so the sound kicks in at the right moment of the motion.

Design principles
-----------------
• Generic — driven entirely by a config dict (ACTION_SEQUENCES below).
  Add new actions by adding one entry to ACTION_SEQUENCES; no code changes.
• Parallel — motion and audio run in separate threads, started together.
• Precise timing — audio delay is implemented with a high-resolution timer
  inside the audio thread, so the motion thread is never blocked.
• Robust — WAV files are auto-converted (any rate / channels → 16 kHz mono
  16-bit) before streaming.  Duration is read from the WAV header so the
  player always waits for the full audio to finish.

Usage
-----
    python3 perform_action.py                     # list available actions
    python3 perform_action.py namaste             # run by name
    python3 perform_action.py namaste eth0        # explicit network interface

Run inside the g1_voice_agent conda env:
    source /home/unitree/miniforge3/etc/profile.d/conda.sh
    conda activate g1_voice_env
    unset CYCLONEDDS_HOME
    export CYCLONEDDS_URI=~/cyclonedds_ws/cyclonedds.xml
    python3 perform_action.py <action_name> [<network_interface>]

Adding a new action
-------------------
Edit ACTION_SEQUENCES below and add an entry:

    "your_action": ActionConfig(
        motion_name  = "your_motion",          # JSON filename in MOTIONS_DIR (no .json)
        audio_file   = "your_audio.wav",       # WAV in AUDIO_DIR
        audio_delay  = 2.0,                    # seconds after motion start → play audio
        description  = "What this action does",
    ),
"""

import audioop
import os
import sys
import time
import wave
import threading
from dataclasses import dataclass
from typing import Optional

# ── Paths ─────────────────────────────────────────────────────────────────────
SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
AUDIO_DIR   = os.path.join(SCRIPT_DIR, "Audio_files")
MOTIONS_DIR = "/home/unitree/g1_project/motions"

# ── G1 AudioClient requirements ───────────────────────────────────────────────
TARGET_RATE  = 16000   # Hz  — firmware requirement
TARGET_WIDTH = 2       # bytes per sample (16-bit signed)
CHUNK_BYTES  = 96000   # 3 s per PlayStream call
CHUNK_SEND_INTERVAL = 1.0   # s between chunk sends (rate-limits DDS, not timing)
DRAIN_GRACE_SEC     = 0.5   # s added to final wait so hw buffer fully drains


# ─────────────────────────────────────────────────────────────────────────────
# ACTION SEQUENCES — add / edit entries here to define new actions
# ─────────────────────────────────────────────────────────────────────────────
@dataclass
class ActionConfig:
    motion_name   : str           # motion JSON name (no extension) in MOTIONS_DIR
    audio_file    : str           # WAV filename in AUDIO_DIR
    audio_delay   : float         # seconds after motion start before audio plays
    goto_duration : float = 1.0   # seconds to interpolate to motion start pose
                                  # lower = faster start, but too low can be jerky
                                  # safe range: 0.5 (fast, near-start) – 3.0 (slow, safe)
    description   : str = ""      # human-readable description


# Timing breakdown for any action:
#   Total wall time ≈ goto_duration + motion_playback + fade_out(~1s) + DDS_init(~3s)
#   goto_duration   — robot moves from current pose → motion start pose (tune this)
#   audio_delay     — seconds from motion start before audio fires (tune to match motion)
ACTION_SEQUENCES = {
    # ── namaste ───────────────────────────────────────────────────────────────
    # Recorded motion is 5.64s.  Prayer pose is reached at ~2.5s of playback.
    # goto_duration=1.0 → moves to start pose in 1s instead of the default 3s.
    # audio_delay=3.5   → fires when arms are pressed together (1.0 goto + 2.5 into motion).
    "namaste": ActionConfig(
        motion_name   = "namaste",
        audio_file    = "namaskar.wav",
        audio_delay   = 3.5,     # 1.0 goto + ~2.5s into playback = palms together
        goto_duration = 1.0,     # fast move to start pose (was 3.0 — saves 2s)
        description   = "Namaste greeting — palms press together, namaskar audio plays",
    ),

    # ── say_hello ─────────────────────────────────────────────────────────────
    # Uncomment and fill in to add this action:
    # "say_hello": ActionConfig(
    #     motion_name   = "say_hello",
    #     audio_file    = "hello.wav",
    #     audio_delay   = 1.5,
    #     goto_duration = 1.0,
    #     description   = "Wave and say hello",
    # ),

    # ── traffic_stop ──────────────────────────────────────────────────────────
    # "traffic_stop": ActionConfig(
    #     motion_name   = "traffic_stop",
    #     audio_file    = "crossing_the_road.wav",
    #     audio_delay   = 2.0,
    #     goto_duration = 1.0,
    #     description   = "Traffic officer stop signal with road-crossing audio",
    # ),
}


# ─────────────────────────────────────────────────────────────────────────────
# SDK imports
# ─────────────────────────────────────────────────────────────────────────────
_CONDA_SITE = "/home/unitree/miniforge3/envs/g1_voice_env/lib/python3.8/site-packages"
if os.path.isdir(_CONDA_SITE) and _CONDA_SITE not in sys.path:
    sys.path.insert(0, _CONDA_SITE)

try:
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    HAS_AUDIO_SDK = True
except ImportError:
    HAS_AUDIO_SDK = False
    print("[WARN] unitree_sdk2py audio not found — audio will be skipped.")

try:
    # MotionPlayer lives in g1_project/replay_motion.py
    sys.path.insert(0, "/home/unitree/g1_project")
    from replay_motion import MotionPlayer
    HAS_MOTION_SDK = True
except ImportError:
    HAS_MOTION_SDK = False
    print("[WARN] replay_motion not found — motion will be skipped.")


# ─────────────────────────────────────────────────────────────────────────────
# WAV loading + conversion  (same robust logic as play_audio.py)
# ─────────────────────────────────────────────────────────────────────────────
def load_and_convert_wav(path: str):
    """
    Load a WAV file and return (pcm_bytes, duration_secs).
    Converts any format to 16 kHz mono 16-bit using stdlib only.
    Duration is read from the WAV header — reliable for any file length.
    """
    print(f"[WAV ] Loading  : {path}")
    with wave.open(path, "rb") as wf:
        src_channels = wf.getnchannels()
        src_rate     = wf.getframerate()
        src_width    = wf.getsampwidth()
        n_frames     = wf.getnframes()
        raw_pcm      = wf.readframes(n_frames)

    src_duration = n_frames / src_rate
    print(f"[WAV ] Detected : {src_channels}ch  {src_rate} Hz  "
          f"{src_width * 8}-bit  →  {src_duration:.3f}s")

    # Normalise to 16-bit
    if src_width != TARGET_WIDTH:
        raw_pcm   = audioop.lin2lin(raw_pcm, src_width, TARGET_WIDTH)
        src_width = TARGET_WIDTH

    # Downmix to mono
    if src_channels == 2:
        raw_pcm      = audioop.tomono(raw_pcm, TARGET_WIDTH, 0.5, 0.5)
        src_channels = 1
    elif src_channels > 2:
        step    = src_channels * TARGET_WIDTH
        raw_pcm = bytes(
            b for i in range(0, len(raw_pcm), step)
            for b in raw_pcm[i : i + TARGET_WIDTH]
        )
        src_channels = 1

    # Resample to 16 kHz
    if src_rate != TARGET_RATE:
        raw_pcm, _ = audioop.ratecv(
            raw_pcm, TARGET_WIDTH, src_channels,
            src_rate, TARGET_RATE, None,
        )

    print(f"[WAV ] Converted: 1ch  {TARGET_RATE} Hz  16-bit  "
          f"{len(raw_pcm)} bytes  ({src_duration:.3f}s)")
    return raw_pcm, src_duration


def stream_audio(audio_client, pcm_data: bytes, duration_secs: float,
                 stream_name: str, audio_delay: float):
    """
    Audio worker — waits `audio_delay` seconds, then streams the full audio
    and blocks until playback is complete before returning.
    Called from a daemon thread so it never blocks the motion thread.
    """
    if audio_delay > 0:
        print(f"[AUD ] Waiting {audio_delay:.2f}s before playing audio…")
        time.sleep(audio_delay)

    total_bytes = len(pcm_data)
    n_chunks    = (total_bytes + CHUNK_BYTES - 1) // CHUNK_BYTES
    stream_id   = str(int(time.time() * 1000))

    print(f"\n[AUD ] ── Starting audio '{stream_name}' ──────────────────────")
    print(f"[AUD ] Duration : {duration_secs:.3f}s  |  Chunks: {n_chunks}")

    # Set max volume
    audio_client.SetVolume(100)

    play_start  = time.time()
    offset      = 0
    chunk_index = 0

    while offset < total_bytes:
        chunk  = pcm_data[offset : offset + CHUNK_BYTES]
        ret, _ = audio_client.PlayStream(stream_name, stream_id, chunk)
        sent_s = len(chunk) / (TARGET_RATE * TARGET_WIDTH)

        if ret != 0:
            print(f"[AUD ] Chunk {chunk_index} failed (code={ret}) — aborting audio.")
            break

        print(f"[AUD ] Chunk {chunk_index:>2d}  {len(chunk):>6d} B  ({sent_s:.2f}s)  ✓")
        offset      += CHUNK_BYTES
        chunk_index += 1

        if offset < total_bytes:
            time.sleep(CHUNK_SEND_INTERVAL)

    # Wait for full audio duration before stopping
    deadline  = play_start + duration_secs + DRAIN_GRACE_SEC
    wait_secs = deadline - time.time()
    if wait_secs > 0:
        print(f"[AUD ] Waiting {wait_secs:.2f}s for full playback to finish…")
        time.sleep(wait_secs)

    audio_client.PlayStop(stream_name)
    print(f"[AUD ] ✓ Audio complete — '{stream_name}' stopped.\n")


# ─────────────────────────────────────────────────────────────────────────────
# Core performer
# ─────────────────────────────────────────────────────────────────────────────
def perform(action_name: str, net_interface: str = "eth0", dry_run: bool = False):
    """
    Run a named action sequence: motion + audio in parallel.

    Timeline (example: namaste with audio_delay=3.0):
      t=0.0s  → motion thread starts  (MotionPlayer.play blocks here)
      t=0.0s  → audio thread starts   (sleeps 3.0 s first)
      t=3.0s  → audio begins streaming
      t=5.6s  → motion finishes
      t=~4.3s → audio finishes (1.32 s clip + 0.5 s grace)
      → both threads join → function returns
    """
    if action_name not in ACTION_SEQUENCES:
        print(f"\n[ERR ] Unknown action '{action_name}'.")
        print_actions()
        return False

    cfg = ACTION_SEQUENCES[action_name]
    audio_path = os.path.join(AUDIO_DIR, cfg.audio_file)

    # ── Validate files exist ──────────────────────────────────────────────────
    motion_path = os.path.join(MOTIONS_DIR, f"{cfg.motion_name}.json")
    if not os.path.isfile(motion_path):
        print(f"[ERR ] Motion file not found: {motion_path}")
        return False
    if not os.path.isfile(audio_path):
        print(f"[ERR ] Audio file not found: {audio_path}")
        return False

    # ── Load audio ────────────────────────────────────────────────────────────
    pcm_data, audio_duration = load_and_convert_wav(audio_path)

    print(f"\n[PERF] ═══════════════════════════════════════════════════")
    print(f"[PERF] Action      : {action_name}")
    print(f"[PERF] Motion      : {cfg.motion_name}")
    print(f"[PERF] Audio       : {cfg.audio_file}  ({audio_duration:.3f}s)")
    print(f"[PERF] Audio delay : {cfg.audio_delay:.2f}s after motion start")
    print(f"[PERF] Interface   : {net_interface}")
    print(f"[PERF] ═══════════════════════════════════════════════════\n")

    if dry_run:
        print("[PERF] DRY-RUN: skipping hardware. Connect to a live robot to perform.\n")
        return True

    # ── Initialise DDS (once) ─────────────────────────────────────────────────
    ChannelFactoryInitialize(0, net_interface)

    # ── Set up audio client ───────────────────────────────────────────────────
    audio_client = None
    if HAS_AUDIO_SDK:
        audio_client = AudioClient()
        audio_client.SetTimeout(10.0)
        audio_client.Init()

    # ── Set up motion player ──────────────────────────────────────────────────
    motion_player = None
    if HAS_MOTION_SDK:
        motion_player = MotionPlayer(net_interface)
        motion_player.init_no_dds()   # DDS already initialised above

    # ── Launch audio thread ───────────────────────────────────────────────────
    audio_thread = None
    if audio_client:
        audio_thread = threading.Thread(
            target = stream_audio,
            args   = (audio_client, pcm_data, audio_duration,
                      cfg.motion_name, cfg.audio_delay),
            daemon = True,
            name   = f"audio-{action_name}",
        )

    # ── Start both at the same time ───────────────────────────────────────────
    print(f"[PERF] ▶ Launching motion + audio simultaneously…\n")
    t0 = time.time()

    if audio_thread:
        audio_thread.start()   # audio sleeps `audio_delay` then plays

    if motion_player:
        # goto_duration controls how fast the robot moves to the motion's
        # first frame from its current pose.  Shorter = faster start.
        motion_player.play(cfg.motion_name,
                           goto_start_duration=cfg.goto_duration)  # blocks until motion done
    else:
        # No motion SDK — just sleep for a plausible motion duration
        print("[PERF] Motion SDK not available — waiting 6s as placeholder.")
        time.sleep(6.0)

    elapsed = time.time() - t0
    print(f"\n[PERF] Motion finished after {elapsed:.2f}s. Waiting for audio…")

    # ── Wait for audio to finish ──────────────────────────────────────────────
    if audio_thread and audio_thread.is_alive():
        audio_thread.join()

    # ── Release arm control ───────────────────────────────────────────────────
    if motion_player:
        motion_player.shutdown()

    total = time.time() - t0
    print(f"[PERF] ✓ '{action_name}' complete  (total {total:.2f}s)\n")
    return True


# ─────────────────────────────────────────────────────────────────────────────
# CLI helpers
# ─────────────────────────────────────────────────────────────────────────────
def print_actions():
    """Print available actions with their configs."""
    print(f"\nAvailable actions ({len(ACTION_SEQUENCES)}):")
    for name, cfg in ACTION_SEQUENCES.items():
        motion_ok = "✓" if os.path.isfile(
            os.path.join(MOTIONS_DIR, f"{cfg.motion_name}.json")) else "✗ missing"
        audio_ok  = "✓" if os.path.isfile(
            os.path.join(AUDIO_DIR, cfg.audio_file)) else "✗ missing"
        print(f"\n  ▸ {name}")
        print(f"      Motion      : {cfg.motion_name}.json  [{motion_ok}]")
        print(f"      Audio       : {cfg.audio_file}  [{audio_ok}]  "
              f"(plays after {cfg.audio_delay:.1f}s)")
        print(f"      goto_duration: {cfg.goto_duration:.1f}s  "
              f"(time to reach start pose)")
        if cfg.description:
            print(f"      Info        : {cfg.description}")

    print(f"\nMotions dir : {MOTIONS_DIR}")
    print(f"Audio dir   : {AUDIO_DIR}")

    print(f"\nUsage:")
    print(f"  python3 perform_action.py <action_name> [<network_interface>]")
    print(f"  python3 perform_action.py namaste")
    print(f"  python3 perform_action.py namaste eth0\n")


def main():
    if len(sys.argv) < 2:
        print_actions()
        sys.exit(0)

    action_name   = sys.argv[1]
    net_interface = sys.argv[2] if len(sys.argv) > 2 else "eth0"

    # Safety: reject unknown actions before touching hardware
    if action_name not in ACTION_SEQUENCES:
        print(f"\n[ERR ] Unknown action '{action_name}'.")
        print_actions()
        sys.exit(1)

    dry_run = not (HAS_AUDIO_SDK and HAS_MOTION_SDK)
    ok = perform(action_name, net_interface=net_interface, dry_run=dry_run)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
