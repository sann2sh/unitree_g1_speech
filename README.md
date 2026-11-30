# Unitree G1 Speech, Multimodal Voice AI, Locomotion & Gesture Engine

Real-time **multimodal voice-AI, speech-commanded locomotion, and synchronized upper-body gesture engine** for the **Unitree G1 humanoid robot**. Combines bidirectional **Gemini Live API** speech-to-speech, LLM tool-called **body locomotion** (*"please come forward"*, *"turn left"*, *"stop"*) and **hand/arm gestures** (`perform_gesture`), pluggable profile tools & local JSON RAG (`search.py`), GIL-free **200 Hz multiprocessing** arm synchronization, RMS speech-burst detection, kinesthetic teaching, and a **60 Hz MuJoCo physics digital twin**.

---

## Architecture Overview

```mermaid
flowchart LR
    Mic["USB Mic (48 kHz → 16 kHz PCM)<br/>Continuous Silence-Padded Stream for VAD"] --> Async["Async AudioLoop<br/>(Never Blocks on Hardware)"]
    Async <--> Gemini["Gemini Live API (WSS)<br/>Bidirectional Audio + Tool Calls<br/>+ Live Transcription + Auto-Reconnect"]
    Gemini --> Tools["Structured Tool Dispatcher<br/>• move_robot (7 locomotion commands)<br/>• perform_gesture (18 hand/arm actions)<br/>• search_directory (Pluggable JSON RAG)<br/>• set_volume (PulseAudio pactl)"]
    Tools --> Loco["Dedicated LocoWorker Thread<br/>(LocoClient.Move · 1s Bounded Motion + Instant Stop)"]
    Tools --> Gest["Coalescing GestureWorker Thread<br/>(G1ArmActionClient + Custom arm_sdk Replay)"]
    Async --> Spk["Speaker (24 kHz → 48 kHz PCM)<br/>+ Echo Tail Gate & Barge-In"]

    WAV["Recorded WAV Playback<br/>(Dedicated mp.Process — GIL-free)"] <-->|"Dual mp.Event Barriers<br/>+ mp.Queue Controls"| Ctrl["200 Hz rt/arm_sdk Controller<br/>(CRC LowCmd + Smooth Authority Ramp)"]
```

---

## Key Engineering Highlights

- **Voice-Commanded Locomotion (`move_robot` + Dedicated `LocoWorker` Thread):**
  - Understands natural spoken movement requests (e.g., *"please come forward"*, *"step back"*, *"turn right"*, *"stop"*) and invokes the structured `move_robot` tool across **7 locomotion actions** (`move forward`, `move backward`, `move left`, `move right`, `rotate left`, `rotate right`, `stop`) via `LocoClient.Move(vx, vy, vyaw)`.
  - Each movement executes for a bounded **1-second burst then automatically halts** (`StopMove()`) for safety, running on an isolated **`LocoWorker` thread** so an emergency `"stop"` command is **never queued behind an in-progress arm gesture**.
- **Model-Driven Hand & Arm Gesture Calls (`perform_gesture` + Coalescing `GestureWorker`):**
  - Replaces fragile transcript keyword matching with native Gemini function calls across **18 gestures** — 16 Unitree SDK arm actions (`high wave`, `shake hand`, `high five`, `hug`, `heart`, `hands up`, `clap`, `face wave`, `reject`, `release arm`, etc.) plus custom low-level `rt/arm_sdk` recorded motions (`namaste`, `salute`) via `CustomGesturePlayer`.
  - Requests are **coalesced** in `GestureWorker` so rapid bursts of model tool calls never build up a backlog of stale physical motions.
- **Resilient Bidirectional Gemini Live Audio Loop (`speech/live_api_gestures.py`):**
  - Streams continuous digital silence while the robot is speaking (plus an `0.8 s` echo tail) instead of stopping the mic stream, preserving Gemini's server-side VAD end-of-turn detection; includes optional `--mute-during-gestures` and `--noise-gate` RMS gating, live input/output transcripts, sliding-window context compression (`104,857 → 52,428` tokens), and exponential-backoff auto-reconnect (`2 s → 30 s`).
- **Pluggable Profile & Local JSON RAG (`speech/search.py`, `speech/profiles/`):**
  - Any persona folder (`instruction.md`, `knowledge.md`, optional `tools.py` + `*.json` datasets) can be loaded via `--profile <path>`. `DirectorySearchEngine` (`speech/search.py`) automatically indexes all JSON arrays in the profile for token-conjunction RAG queries via `search_directory`.
- **GIL-Free Multiprocessing 200 Hz Speech-Gesture Sync (`g1_speech_sync_recorded.py`):**
  - Eliminated Unitree DDS RPC timeout error `3104` caused by Python GIL contention between PyAudio I/O and control math by isolating audio playback inside a dedicated `multiprocessing.Process` synchronized via dual `mp.Event` barriers and an `mp.Queue` (`pause`/`play`/`ff`/`rw` with `bisect` O(log n) seeking) while publishing CRC-verified `LowCmd_` frames to `rt/arm_sdk` at **200 Hz** with smooth authority weight ramping (`0 → 1 → 0`, including inside `finally:` on `Ctrl+C`).
- **RMS Speech-Burst Auto-Scheduler, Kinesthetic Teaching & MuJoCo Twin:**
  - `g1_speech_sync_silence_detection.py`: 20 ms frame RMS detector (`0.50 s` silence merge, `0.15 s` min burst) generating non-repeating gesture timelines for any WAV file.
  - `teach_and_play.py`: Passive-gain (`KP=0.0, KD=0.5`) 50 Hz kinesthetic arm demonstration recorder & replayer.
  - `speech/live_api_gestures_mujoco.py`: 60 Hz passive MuJoCo physics digital twin for hardware-free development.

---

## Repository Structure

```text
.
├── speech/
│   ├── live_api_gestures.py           # On-robot Gemini Live API: voice locomotion + hand gestures + RAG
│   ├── live_api_gestures_mujoco.py    # Hardware-free MuJoCo digital twin + Gemini Live API
│   ├── search.py                      # DirectorySearchEngine (generic local JSON RAG)
│   ├── profiles/
│   │   ├── event_guide/               # Event ambassador persona (instruction.md + knowledge.md)
│   │   └── receptionist/              # Front-desk persona with pluggable RAG tool (tools.py + departments.json)
│   └── legacy/                        # Earlier Vertex AI / Edge-TTS / UDP audio prototypes
├── g1_speech_sync_recorded.py         # GIL-free multiprocessing WAV + 200 Hz rt/arm_sdk replay
├── g1_speech_sync_recorded_mujoco.py  # MuJoCo simulation of recorded gesture replay
├── g1_speech_sync_silence_detection.py# RMS speech-burst detector → auto-generated gesture timeline
├── g1_speech_sync_harcoded_mujoco.py  # Named-pose timeline interpolation in MuJoCo
├── teach_and_play.py                  # 50 Hz kinesthetic arm demonstration recorder & replayer
├── robot_audio/                       # Gesture definitions (gestures.json) & sample WAV assets
└── requirements.txt
```

---

## Quick Start

### 1. Install Dependencies
```bash
pip install -r requirements.txt
export GEMINI_API_KEY="your_api_key_here"
```

### 2. Run Live Voice AI + Gesture Sync in MuJoCo (No Robot Required)
```bash
export MUJOCO_G1_MODEL_PATH="/path/to/unitree_mujoco/unitree_robots/g1/scene_23dof_fixed.xml"
python speech/live_api_gestures_mujoco.py --profile speech/profiles/receptionist
```

### 3. Run On-Robot Voice AI, Locomotion & Gestures (Unitree G1 / Jetson)
```bash
python speech/live_api_gestures.py eth0 --profile speech/profiles/receptionist
```

### 4. Run 200 Hz Speech-Synchronized Gesture Replay (with Safe Dry-Run Flag)
```bash
# Dry-run without commanding physical actuators
python g1_speech_sync_recorded.py robot_audio/new.wav --dry-run

# Auto-generate gestures from speech RMS energy
python g1_speech_sync_silence_detection.py robot_audio/R1.wav --dry-run
```

---

## Tech Stack
- **AI / LLM:** Google Gemini Live API (`google-genai`, stateful WSS), Structured Function Calling (`move_robot`, `perform_gesture`, `search_directory`), Local JSON RAG
- **Concurrency & Audio:** Python `asyncio`, dedicated `LocoWorker`/`GestureWorker` threads, `multiprocessing` (`Process`/`Event`/`Queue`), `pyaudio`, `sounddevice`, `numpy` RMS DSP
- **Robotics & Simulation:** `unitree_sdk2py` (`LocoClient`, `G1ArmActionClient`, 200 Hz `rt/arm_sdk` CycloneDDS), MuJoCo (`mujoco.viewer`)
