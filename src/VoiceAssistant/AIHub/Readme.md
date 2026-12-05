# Robofriend – Local Voice Assistant

A fully local, bilingual (English / German) voice assistant with a grumpy, sarcastic robot personality. It can also look through a webcam when asked. Nothing leaves your machine.

```
SPACE held (push-to-talk)
or voice detection
        │
Microphone ──► faster-whisper (STT, GPU) ──► Ollama + Qwen3.5 4B (LLM) ◄── webcam picture
                     │                                  │                   (only when asked)
              detected language                    reply text
                     └────────────┬─────────────────────┘
                                  ▼
                 Piper TTS (EN or DE voice) ──► robot effect ──► speakers
```

**Features**

- Push-to-talk: hold **SPACE** while speaking (default), or automatic voice activity detection with `--vad`
- Pre-roll and release tail, so the first and last syllables are not clipped
- Speech recognition with `faster-whisper` on an NVIDIA GPU, using a local model folder
- Automatic language detection: a German question gets a German answer, spoken by a German voice
- Local LLM via Ollama (`qwen3.5:4b`) with a configurable personality
- Webcam image analysis on request ("What do you see?", "Was siehst du?")
- Remote devices over WiFi: an ESP32-S3-BOX as wireless push-to-talk device (`../S3BoxPTT`), and listener nodes (e.g. a Raspberry Pi) that play every reply
- Piper text-to-speech with a configurable metallic / robotic voice effect
- Memory monitoring and bounded conversation history

---

## 1. Requirements

| Component | Requirement |
|---|---|
| OS | Windows 10 / 11. The script is Windows-only (CUDA DLL handling, push-to-talk key reading, DirectShow webcam access) |
| Python | 3.10, 3.11 or 3.12 |
| GPU | NVIDIA GPU with a current driver (CUDA 12 capable). About 6 GB VRAM is comfortable for Whisper `small` plus the 4B model |
| RAM | 8 GB minimum, 16 GB recommended |
| Disk | About 8 GB (Ollama model, Whisper model, voices, CUDA libraries) |
| Audio | A working microphone and speakers / headset |
| Webcam | Optional, for image analysis |
| Internet | Needed once for installation and model downloads, not for running |

You do **not** need to install the CUDA Toolkit or cuDNN system-wide. They are installed through pip (see `requirements.txt`).

---

## 2. Project layout

```
src\VoiceAssistant\AIHub\
├── voice_assistant.py      the main script
├── remote_audio.py         WebSocket server for remote devices (used with --remote)
├── remote_listener.py      example listener node, e.g. for a Raspberry Pi
├── requirements.txt
├── Readme.md
├── venv\                   Python virtual environment (created below, not in git)
├── voices\                 Piper voice files, .onnx + .onnx.json (downloaded, not in git)
├── whisper-small\          faster-whisper model (downloaded, not in git)
└── last_snapshot.jpg       last webcam picture sent to the model (created at runtime)
```

`VOICE_DIR` (`.\voices`) and `WHISPER_MODEL` (`./whisper-small`) are **relative paths**, so always start the script from the `AIHub` folder. To use other locations, change these two values in `voice_assistant.py`.

---

## 3. Installation

All commands below are run in PowerShell from the `AIHub` folder:

```powershell
cd <path-to-RoboFriend>\src\VoiceAssistant\AIHub
```

### 3.1 Install Python

Download Python 3.11 from <https://www.python.org/downloads/windows/> and enable **"Add python.exe to PATH"** during setup. Check:

```powershell
python --version
```

### 3.2 Create the virtual environment

```powershell
python -m venv venv
.\venv\Scripts\Activate.ps1
```

If PowerShell blocks the script ("running scripts is disabled on this system"), allow scripts for your user once:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

Your prompt should now start with `(venv)`.

### 3.3 Install the Python dependencies

```powershell
python -m pip install --upgrade pip
pip install -r requirements.txt
```

This installs `faster-whisper`, `piper-tts`, `sounddevice`, `ollama`, `opencv-python`, and the NVIDIA cuBLAS / cuDNN runtime libraries (several hundred MB).

`opencv-python` is only needed for the webcam. Without it the assistant still runs, with image analysis disabled.

### 3.4 Install Ollama

Ollama runs the language model locally.

**Option A – Installer:** download `OllamaSetup.exe` from <https://ollama.com/download> and run it.

**Option B – winget:**

```powershell
winget install Ollama.Ollama
```

After installation Ollama runs in the background (tray icon) and serves on `http://localhost:11434`. Verify:

```powershell
ollama --version
ollama list
```

If `ollama list` reports that it cannot connect, start Ollama from the Start menu or run `ollama serve` in a separate terminal.

### 3.5 Download the Qwen model

```powershell
ollama pull qwen3.5:4b
```

This downloads roughly 3.4 GB (a 4-bit quantized build). Quick test:

```powershell
ollama run qwen3.5:4b "Say hello in one sentence."
```

Exit the chat with `/bye`. The model name used by the script is set in `OLLAMA_MODEL`. To use a different model, pull it and change that value. For the webcam feature the model must accept images (a vision-capable model); `ollama show <model>` lists `vision` under its capabilities if it does.

### 3.6 Download the Whisper model

The script loads Whisper from the local folder `whisper-small`. Download the CTranslate2 conversion of Whisper small (about 480 MB) with the `hf` command, which is installed with the requirements:

```powershell
hf download Systran/faster-whisper-small --local-dir whisper-small
```

Alternatively set `WHISPER_MODEL = "small"` in the script. faster-whisper then downloads the model automatically on the first start and caches it in your user profile.

### 3.7 Download the Piper voices

With the venv active:

```powershell
python -m piper.download_voices en_US-lessac-medium --data-dir voices
python -m piper.download_voices de_DE-eva_k-x_low --data-dir voices
```

Each voice consists of **two files** that must stay together in the same folder:

```
en_US-lessac-medium.onnx
en_US-lessac-medium.onnx.json
```

If the download command is not available in your Piper version, download the files manually from the `rhasspy/piper-voices` repository on Hugging Face:

```
https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/lessac/medium/en_US-lessac-medium.onnx
https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/lessac/medium/en_US-lessac-medium.onnx.json
https://huggingface.co/rhasspy/piper-voices/resolve/main/de/de_DE/eva_k/x_low/de_DE-eva_k-x_low.onnx
https://huggingface.co/rhasspy/piper-voices/resolve/main/de/de_DE/eva_k/x_low/de_DE-eva_k-x_low.onnx.json
```

**Other German voices:** for example `de_DE-ramona-low` (female) or `de_DE-thorsten-medium` (male). Download the voice and set it in the script:

```python
PIPER_MODELS = {
    "en": os.path.join(VOICE_DIR, "en_US-lessac-medium.onnx"),
    "de": os.path.join(VOICE_DIR, "de_DE-ramona-low.onnx"),
}
```

Running `python -m piper.download_voices` without arguments lists the voices available in your version.

---

## 4. Running

### 4.1 Find your microphone and webcam

```powershell
python voice_assistant.py --list-mics
python voice_assistant.py --list-cams
```

Note the index of your microphone and webcam.

### 4.2 Start the assistant

```powershell
python voice_assistant.py --mic 1
```

Omit `--mic` to use the Windows default input device.

Wait for `Microphone ready. Hold SPACE to talk.`, then **hold SPACE while speaking and release it when you are done**. Press **Ctrl+C** to quit.

Command line options:

| Option | Meaning |
|---|---|
| `--mic N` | Microphone device index (see `--list-mics`) |
| `--list-mics` | List audio devices and exit |
| `--vad` | Automatic voice activity detection instead of push-to-talk |
| `--cam N` | Webcam index (default `CAMERA_INDEX`, see `--list-cams`) |
| `--list-cams` | Probe webcams 0 to 5 and exit |
| `--no-camera` | Disable image analysis |
| `--remote` | Also accept remote devices over WiFi (section 4.4) |
| `--remote-only` | Remote devices only, no local microphone |
| `--remote-port N` | WebSocket port (default `REMOTE_PORT`, 8765) |

Example session:

```
[STT: de 0.98 -> using de] Wie spät ist es?
[ROBOFRIEND]
Zeit ist für Roboter nur ein Konzept, aber für dich offenbar ein Problem.
```

Tip: use a headset, especially with `--vad`. With speakers the microphone can pick up the robot's own voice.

### 4.3 Asking the robot to look

When the transcribed question contains one of the phrases in `CAMERA_TRIGGERS` (for example "what do you see", "look at", "read this", "was siehst du", "schau", "Kamera"), the script takes one webcam picture and sends it to the model together with the question. The camera is opened only for that moment.

- The picture is used for that question only and is not kept in the conversation history.
- The last picture is saved as `last_snapshot.jpg`, so you can check what the robot actually saw. Set `CAMERA_SAVE_SNAPSHOT = None` to disable this.
- If the camera fails, the robot says so (`CAMERA_ERROR_MESSAGES`) instead of guessing.
- At startup a test picture is taken. If it fails you get a warning; try `--list-cams` and `--cam N`.

### 4.4 Remote devices (ESP32-S3-BOX, listeners)

With `--remote` the script also runs a WebSocket server (default port 8765) for devices in the same network:

- **Push-to-talk devices** such as the ESP32-S3-BOX record while their button is held and get the spoken reply back. Firmware and instructions are in [`../S3BoxPTT`](../S3BoxPTT/Readme.md).
- **Listener nodes** receive the audio of every reply, whoever asked. `remote_listener.py` is a ready-made listener, for example for a Raspberry Pi:

  ```bash
  pip install websockets sounddevice numpy      # Raspberry Pi OS: sudo apt install libportaudio2
  python remote_listener.py --server <PC-IP>
  ```

```powershell
python voice_assistant.py --remote            # local microphone (SPACE) + remote devices
python voice_assistant.py --remote-only       # remote devices only
```

At startup the script prints the address the devices must use (`[REMOTE] Listening on ws://192.168.x.y:8765`). Remote and local input share one assistant, so only one question is handled at a time; a device that asks while the assistant is busy gets a "busy" answer.

Allow Python through the Windows firewall for private networks when asked. If no prompt appeared, run this once from an administrator PowerShell:

```powershell
New-NetFirewallRule -DisplayName "Robofriend remote audio" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow -Profile Private
```

The protocol is described in `remote_audio.py` and in the S3BoxPTT Readme.

### 4.5 Desktop shortcut

Create a shortcut (right-click Desktop → New → Shortcut) with this target, replacing the path:

```
powershell.exe -NoExit -ExecutionPolicy Bypass -Command "Set-Location 'D:\work\Github\RoboFriend\src\VoiceAssistant\AIHub'; .\venv\Scripts\Activate.ps1"
```

Set **Start in** to the same folder. The shell opens in the project folder with the venv active and stays open. To start the assistant right away, append `; python voice_assistant.py` to the command.

---

## 5. Configuration

All settings are at the top of `voice_assistant.py` (the voice effect presets are in the "ROBOT VOICE EFFECT" section).

**Language model and speech recognition**

| Setting | Meaning |
|---|---|
| `OLLAMA_MODEL` | Ollama model tag, default `qwen3.5:4b` |
| `OLLAMA_NUM_CTX` | Context size per request, default 4096 (leaves room for a picture). Keep it constant: changing it makes Ollama reload the model |
| `WHISPER_MODEL` | Local model folder (default `./whisper-small`) or a model name such as `tiny`, `base`, `small`, `medium`, `large-v3`. Larger is more accurate but slower and needs more VRAM |
| `WHISPER_DEVICE`, `WHISPER_COMPUTE_TYPE` | `cuda` / `float16` for GPU |
| `WHISPER_BEAM_SIZE` | Beam search width, default 3 |
| `LANGUAGE` | `None` = auto-detect each utterance. Set `"de"` or `"en"` to force a language |
| `MIN_LANGUAGE_CONFIDENCE` | Below this confidence the previous language is kept (default 0.6) |

**Input**

| Setting | Meaning |
|---|---|
| `PUSH_TO_TALK` | `True` = hold SPACE to talk (default). `False` = voice activity detection (same as `--vad`) |
| `PTT_PRE_ROLL_BLOCKS`, `PTT_RELEASE_TAIL_BLOCKS` | 100 ms blocks kept before the key press and recorded after the release |
| `PTT_REQUIRE_CONSOLE_FOCUS` | Only count SPACE while the console window has focus. Leave `False` with Windows Terminal, where the focus check can fail |
| `SILENCE_THRESHOLD` | VAD mode: microphone level counted as speech. Raise it in noisy rooms, lower it if speech is not detected |
| `SILENCE_DURATION` | VAD mode: seconds of silence that end an utterance |
| `MIN_SPEECH_DURATION` | Shorter recordings are ignored |
| `MAX_RECORDING_SECONDS` | Hard limit per utterance |

**Webcam**

| Setting | Meaning |
|---|---|
| `CAMERA_ENABLED` | `False` disables image analysis (same as `--no-camera`) |
| `CAMERA_INDEX` | Default webcam (override with `--cam`) |
| `CAMERA_WARMUP_FRAMES` | Frames discarded so exposure and white balance can settle |
| `CAMERA_MAX_SIZE` | Longest image side in pixels. Smaller is faster and uses less context |
| `CAMERA_JPEG_QUALITY` | JPEG quality of the picture sent to the model |
| `CAMERA_SAVE_SNAPSHOT` | Path of the saved last picture, or `None` |
| `CAMERA_TRIGGERS` | Phrases that make the robot take a picture (whole words, case-insensitive) |
| `CAMERA_ERROR_MESSAGES` | What the robot says when the camera fails, per language |

**Remote devices**

| Setting | Meaning |
|---|---|
| `REMOTE_ENABLED` | `True` = always start the server (same as `--remote`) |
| `REMOTE_HOST`, `REMOTE_PORT` | Network interface and port, default all interfaces, 8765 |
| `REMOTE_SAMPLE_RATE` | Audio format on the network: 16-bit mono PCM at 16000 Hz. Must match the ESP32 firmware |
| `REMOTE_TOKEN` | Optional shared secret that devices must send (`SERVER_TOKEN` in the ESP32 `secrets.h`) |
| `REMOTE_LOCAL_PLAYBACK` | Where replies are played on the PC: `"local_input"` (only replies to the local microphone, default), `"always"` or `"never"` |
| `REMOTE_AUDIO_LEAD_SECONDS` | Reply audio is streamed at real-time pace, at most this far ahead |

**Voice and personality**

| Setting | Meaning |
|---|---|
| `VOICE_DIR`, `PIPER_MODELS` | Voice folder and language code to voice file mapping. Add more languages here |
| `DEFAULT_LANGUAGE` | Language used at start and as fallback voice |
| `ROBOT_PRESET` | `subtle` (default), `robot` or `dalek`. See `ROBOT_PRESETS` for the effect parameters |
| `REVERB_TAIL_SECONDS` | Silence appended so the reverb can ring out |
| `ROBOT_PERSONALITY` | The system prompt that defines the character |

In `ask_ollama()` you can also tune `temperature` and `num_predict` (maximum answer length in tokens).

### Adding another language

1. Download a Piper voice for it.
2. Add it to `PIPER_MODELS` (for example `"fr": ...`) and to `LANGUAGE_NAMES`.
3. Optionally add camera trigger phrases and an entry in `CAMERA_ERROR_MESSAGES`.

Whisper already recognizes many languages. The language code must match Whisper's code (`fr`, `es`, `it`, ...).

### Changing the robot voice

Set `ROBOT_PRESET` to `"subtle"`, `"robot"` or `"dalek"`, or edit the values in `ROBOT_PRESETS`:

- `highpass_hz` / `lowpass_hz`: band limit, the small-speaker sound
- `ring_freq_hz` / `ring_mix`: ring modulation, the classic robot buzz
- `metal_delays_ms` / `metal_feedback` / `metal_mix`: resonant comb filters, metallic ringing
- `downsample` / `bits` / `crush_mix`: digital grit
- `drive`: saturation
- `reverb_mix`: amount of hall

---

## 6. Troubleshooting

**`NVIDIA package directory not found` or `Required CUDA DLL missing: cublas64_12.dll`**
The NVIDIA pip packages are not installed in the active venv. Check that `(venv)` is active and run `pip install nvidia-cublas-cu12 "nvidia-cudnn-cu12==9.*"`.

**`Could not load library cudnn_...dll` or a crash during transcription**
cuDNN version mismatch. Use `ctranslate2>=4.5` together with `nvidia-cudnn-cu12==9.*` (as in `requirements.txt`). Update the NVIDIA driver if the problem persists.

**Whisper fails to load, or `whisper-small` / voice files are not found**
The script was started from another folder. `cd` into the `AIHub` folder first, or check that the model was downloaded (section 3.6).

**`Cannot connect to Ollama`**
Ollama is not running. Start it from the Start menu or run `ollama serve`. Check with `ollama list`.

**`model "qwen3.5:4b" not found`**
Run `ollama pull qwen3.5:4b`. Compare the name with `ollama list`.

**`think` argument error or `unexpected keyword argument`**
Your `ollama` Python package is too old. Run `pip install -U "ollama>=0.5.1"`.

**Empty answers from the model**
Increase `num_predict` and keep `think=False`. The script prints the finish reason in this case.

**Holding SPACE does nothing**
If `PTT_REQUIRE_CONSOLE_FOCUS` is `True`, set it to `False`. Recordings shorter than `MIN_SPEECH_DURATION` are ignored with `[Too short - ignored]`; hold SPACE for the whole sentence.

**`[CAMERA] OpenCV not installed`**
Run `pip install opencv-python`.

**`[CAMERA] Cannot open camera 0` or the test picture fails**
Run `--list-cams` and start with `--cam N`. Close other programs that use the camera (Teams, Zoom, the Camera app). Check Windows Settings → Privacy → Camera → "Let desktop apps access your camera".

**The robot ignores the picture or invents things**
The model must be vision-capable (`ollama show qwen3.5:4b`). Look at `last_snapshot.jpg` to see what it actually received; if the picture is dark, raise `CAMERA_WARMUP_FRAMES`.

**The camera is used although nobody asked**
A phrase in `CAMERA_TRIGGERS` matched (short ones such as "schau" or "camera" match easily). Remove phrases that trigger too often.

**`[REMOTE] Cannot start the server`**
Run `pip install -r requirements.txt` (needs `websockets`). If the port is in use, choose another with `--remote-port` and change `SERVER_PORT` on the devices too.

**A remote device cannot connect**
Check the firewall rule (section 4.4), that the PC's network is set to "Private", and that the device uses the IP printed at startup. More hints are in the S3BoxPTT Readme.

**`running scripts is disabled on this system`**
See section 3.2 (`Set-ExecutionPolicy`).

**`Activate.ps1` is not found**
The venv has a different name or location. Search for it with
`Get-ChildItem . -Recurse -Filter Activate.ps1`.

**VAD mode: nothing is recognized, or it reacts to every noise**
Adjust `SILENCE_THRESHOLD`. Choose the right device with `--list-mics`. Or use push-to-talk (the default).

**German is spoken with an English voice**
The German voice file is missing or its path is wrong. The startup log shows `[TTS] WARNING: voice file for 'de' not found`. Download the voice (section 3.7).

**Language is detected wrongly for very short utterances ("Ja", "Hello")**
This is normal for Whisper. The confidence threshold keeps the previous language in such cases. A larger Whisper model helps.

**The assistant answers itself (VAD mode)**
The microphone picks up the speakers. Use a headset, lower the volume, or use push-to-talk.

**No NVIDIA GPU**
The script is written for CUDA and registers the NVIDIA DLLs at startup. For CPU-only use you would remove the call to `register_cuda_dlls()` and set `WHISPER_DEVICE = "cpu"` and `WHISPER_COMPUTE_TYPE = "int8"`. Expect noticeably slower transcription, so use a `base` or `small` model.

---

## 7. Updating

```powershell
cd <path-to-RoboFriend>\src\VoiceAssistant\AIHub
.\venv\Scripts\Activate.ps1
pip install -U -r requirements.txt
ollama pull qwen3.5:4b
```

---

## 8. Licenses and credits

- [faster-whisper](https://github.com/SYSTRAN/faster-whisper) / OpenAI Whisper: speech recognition
- [Piper](https://github.com/rhasspy/piper) and the [piper-voices](https://huggingface.co/rhasspy/piper-voices) collection: text-to-speech. Check the license of each voice before redistributing
- [Ollama](https://ollama.com): local model runtime
- [Qwen3.5](https://huggingface.co/Qwen): language model by Alibaba Cloud
- [OpenCV](https://opencv.org): webcam access
- [websockets](https://websockets.readthedocs.io): network audio for remote devices
