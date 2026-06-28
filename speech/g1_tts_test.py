"""
g1_tts_test.py — Quick TTS test for Unitree G1 robot speaker.

Usage:
    python3 g1_tts_test.py <network_interface>  [text]  [speaker_id]

    network_interface : e.g. enp4s0  (the interface connected to 192.168.123.x)
    text              : sentence to speak  (default: English greeting)
    speaker_id        : 0 = Chinese voice, 1 = English voice  (default: 1)

Examples:
    python3 g1_tts_test.py enp4s0
    python3 g1_tts_test.py enp4s0 "Hello, I am your robot assistant." 1
    python3 g1_tts_test.py enp4s0 "你好，我是机器人。" 0
"""

import sys
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)

    network_interface = sys.argv[1]
    text       = sys.argv[2] if len(sys.argv) > 2 else "Hello! I am your Unitree G1 robot assistant. How can I help you?"
    speaker_id = int(sys.argv[3]) if len(sys.argv) > 3 else 1  # 1 = English

    print(f"[INFO] Initializing DDS on interface: {network_interface}")
    ChannelFactoryInitialize(0, network_interface)

    client = AudioClient()
    client.SetTimeout(10.0)
    client.Init()
    print("[INFO] AudioClient ready.")

    # Get and set volume
    code, vol = client.GetVolume()
    print(f"[INFO] Current volume: {vol}  (code={code})")
    client.SetVolume(100)
    print("[INFO] Volume set to 100 (max).")

    # Speak
    print(f"[INFO] Speaking (speaker_id={speaker_id}): \"{text}\"")
    code = client.TtsMaker(text, speaker_id)
    if code == 0:
        print("[INFO] TtsMaker call succeeded. Robot should be speaking now...")
    else:
        print(f"[ERROR] TtsMaker failed with code: {code}")
        sys.exit(1)

    # Wait long enough for the speech to finish
    # ~150 chars/min for TTS — crude estimate: 0.07s per character, min 3s
    wait = max(3.0, len(text) * 0.07)
    print(f"[INFO] Waiting {wait:.1f}s for speech to complete...")
    time.sleep(wait)
    print("[INFO] Done.")


if __name__ == "__main__":
    main()
