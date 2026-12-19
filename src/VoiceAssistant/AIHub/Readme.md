# Robofriend – Local Voice Assistant

A fully local, bilingual (English / German) voice assistant with a robot personality whose mood changes with the way it is treated. It remembers people, places and things, can look through a webcam, and can operate devices such as a smart home over REST. Nothing leaves your machine.

```
SPACE held / voice detection / ESP32 push-to-talk / typed text
        │
Microphone ──► faster-whisper (STT, GPU) ──► Brain: Ollama + Qwen3.5 4B ◄── webcam picture (on request)
                                                    │      ▲
                                  JSON answer:      │      └── personality + mood, memory, skills
                                  mood, actions,    │
                                  reply             ▼
        ┌──────────── actions ──────────────┬──────────────────────┐
        ▼                                   ▼                      ▼
  memory (persons, places,          skills: REST calls        mood ──► eyes of the
  objects, notes, photos)           (smart home, ...)                  ESP32 devices
                                            │
                 reply ──► Piper TTS (EN/DE) ──► robot effect ──► speakers / remote devices
```

**Features**

- Window with all important settings (mood, speaker, language model, voice, camera, skills, remote devices), the conversation in colour, a memory browser with photos, and the log. `--no-gui` runs in the console only
- Push-to-talk: hold the button or **SPACE** while speaking (default), automatic voice activity detection with `--vad`, or typed input
- Speech recognition with `faster-whisper` on an NVIDIA GPU; a German question gets a German answer, spoken by a German voice
- Local LLM via Ollama (`qwen3.5:4b`) with structured (JSON) answers: reply, mood and actions in one request
- **Personality and moods**: grumpy, neutral and happy, configured in `config/personality.yaml`. Kindness cheers the robot up, rudeness makes it grumpy. The eyes on the ESP32 devices show the mood
- **Memory**: "remember that ...", "remember me", "remember this place" – persons (with photo and summaries of past conversations), places, objects and notes, stored in `memory/`
- **Skills**: REST calls configured in `config/skills.yaml`: the lights, shutters and doors of the lab's real smart home (openHAB), or a smart home simulator in the browser (lights, TV, radio, shutters, door). Works the same way with Home Assistant. A grumpy robot refuses to help
- Webcam image analysis on request ("What do you see?", "Who is this?")
- Remote devices over WiFi: ESP32-S3-BOX / ESP-VoCat as wireless push-to-talk devices (`../S3BoxPTT`), and listener nodes (e.g. a Raspberry Pi) that play every reply
- Piper text-to-speech with a configurable metallic / robotic voice effect

---

## 1. Requirements

| Component | Requirement |
|---|---|
| OS | Windows 10 / 11 (CUDA DLL handling, push-to-talk key reading, DirectShow webcam access). The smart home simulator runs anywhere |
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
├── voice_assistant.py        start script (command line options, wiring)
├── robofriend\               the program, as a Python package
│   ├── settings.py           technical settings (models, audio, camera, network)
│   ├── personality.py        character and mood
│   ├── memory.py             long-term memory
│   ├── skills.py             REST actions
│   ├── llm.py                the "brain": prompt, JSON schema, Ollama requests
│   ├── assistant.py          one message in -> mood, actions, spoken reply out
│   ├── gui.py                window: settings, conversation, memory, robot, log
│   ├── inputs.py             push-to-talk, voice detection, remote-only and text loops
│   ├── stt.py / tts.py       speech recognition / speech output
│   ├── audio_effects.py      robot voice effect
│   ├── camera.py             webcam, or the robot's camera while the robot is online
│   ├── remote_audio.py       WebSocket server for remote devices and the robot
│   ├── robot_link.py         link to the PathFollower robot (status, commands, map upload)
│   ├── robot_map.py          floor plan and exported navigation files of the robot
│   ├── robot_tab.py          Robot tab of the window: live map, driving, upload, settings
│   ├── robot_skill.py        driving by voice ("go to the kitchen")
│   ├── robot_recording.py    recordings of the robot's distance sensor
│   ├── robot_log.py          log file of the robot: events, memory, restarts (logs/robot_YYYYMMDD.jsonl)
│   ├── robot_pi.py           the robot's Raspberry Pi: face, ears, sounds, camera tilt, live camera
│   ├── live_tab.py           Live view tab of the window: robot camera, mood, ears, sounds, driving
│   ├── box_view.py           camera and map pictures for the screens of the push-to-talk boxes
│   └── cuda.py               CUDA DLL registration (Windows)
├── config\
│   ├── personality.yaml      name, character, moods, mood rules
│   ├── skills.yaml           devices and their REST calls
│   └── openhab_selection.json  openHAB items chosen with the item picker
├── openhab\                  openHAB item picker (openhab_picker.py), selection_to_yaml.py
├── smart_home_sim\           smart home simulator (REST server + web page)
├── remote_listener.py        example listener node, e.g. for a Raspberry Pi
├── robot_sim.py              simulated PathFollower robot (no hardware needed)
├── robot_stops.py            why did the robot stop? lists and groups the stops of the robot logs
├── robot_link_test.py        test of the robot link against the simulated robot
├── robot_skill_test.py       test of driving by voice against the simulated robot
├── robot_recording_test.py   test of the sensor recording against the simulated robot
├── robot_pi_test.py          test of face, ears, sounds, look up/down and Live view against a fake Pi
├── box_view_test.py          test of the camera / map pictures for the boxes (fake camera stream and robot)
├── requirements.txt
├── venv\                     Python virtual environment (created below, not in git)
├── voices\                   Piper voice files (downloaded, not in git)
├── whisper-small\            faster-whisper model (downloaded, not in git)
├── memory\                   the robot's memory (created at runtime, not in git)
└── last_snapshot.jpg         last webcam picture sent to the model (created at runtime)
```

All paths are resolved relative to the `AIHub` folder, so the assistant can be started from any folder.

### How a message is processed

1. An input loop (`inputs.py`) delivers a recording or typed text to `Assistant` (`assistant.py`); `stt.py` turns speech into text and detects the language.
2. If the question asks for it, `camera.py` takes a picture.
3. `Brain.ask()` (`llm.py`) builds the system prompt from the personality and current mood, the response format, the memory section and the device list, and asks Ollama for a JSON answer `{"mood", "actions", "reply"}` (Ollama structured output with a JSON schema).
4. The assistant applies the mood (at most one step), carries out the actions (memory, speaker, skills) and, if an action returned a result or failed, asks the model once more for the final reply.
5. `tts.py` speaks the reply with the robot effect, locally and/or on remote devices (`remote_audio.py`).
6. Summaries of finished conversations are written to memory after speaking, so they never delay a reply.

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

This installs `faster-whisper`, `piper-tts`, `sounddevice`, `ollama`, `pyyaml`, `opencv-python`, `pillow`, `websockets`, and the NVIDIA cuBLAS / cuDNN runtime libraries (several hundred MB).

`opencv-python` is only needed for the webcam. Without it the assistant still runs, with image analysis disabled. `pillow` is only needed for the floor plan picture in the Robot tab; without it the map is drawn on a plain background.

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

Exit the chat with `/bye`. The model name used by the assistant is set in `OLLAMA_MODEL` (`robofriend/settings.py`). To use a different model, pull it and change that value. For the webcam feature the model must accept images (a vision-capable model); `ollama show <model>` lists `vision` under its capabilities if it does. The model must also handle structured (JSON schema) output well; small models below about 3B parameters tend to choose actions poorly.

### 3.6 Download the Whisper model

The script loads Whisper from the local folder `whisper-small`. Download the CTranslate2 conversion of Whisper small (about 480 MB) with the `hf` command, which is installed with the requirements:

```powershell
hf download Systran/faster-whisper-small --local-dir whisper-small
```

Alternatively set `WHISPER_MODEL = "small"` in `robofriend/settings.py`. faster-whisper then downloads the model automatically on the first start and caches it in your user profile.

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

**Other German voices:** for example `de_DE-ramona-low` (female) or `de_DE-thorsten-medium` (male). Download the voice and set it in `robofriend/settings.py`:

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

A window opens (section 4.8). Wait for `Microphone ready.` in its Log tab or the console, then **hold the "Hold to talk" button, or SPACE while the window has the focus, while speaking**, and release it when you are done. Close the window (or press **Ctrl+C** in the console) to quit; the open conversation is then saved to memory.

With `--no-gui` the assistant runs in the console only, as before: hold SPACE anywhere while speaking.

Command line options:

| Option | Meaning |
|---|---|
| `--mic N` | Microphone device index (see `--list-mics`) |
| `--list-mics` | List audio devices and exit |
| `--vad` | Automatic voice activity detection instead of push-to-talk |
| `--cam N` | Webcam index (default `CAMERA_INDEX`, see `--list-cams`) |
| `--list-cams` | Probe webcams 0 to 5 and exit |
| `--no-camera` | Disable image analysis |
| `--text` | Type messages instead of speaking (no microphone, Whisper is not loaded). Handy for testing |
| `--lang de` | Reply language in `--text` mode (default `en`) |
| `--mute` | No speech output on this computer; remote devices still get the audio |
| `--no-skills` | Disable skills (smart home etc.) |
| `--smart-home sim` | Operate the smart home simulator instead of the real smart home (openHAB); `SMART_HOME` in `settings.py` sets the default (section 7) |
| `--no-gui` | Console only, no window (`GUI_ENABLED` in `settings.py` sets the default) |
| `--remote` | Also accept remote devices over WiFi (section 4.4) |
| `--remote-only` | Remote devices only, no local microphone |
| `--remote-port N` | WebSocket port (default `REMOTE_PORT`, 8765) |
| `--no-robot` | Do not accept the PathFollower robot (section 4.5) |
| `--pi-host IP` | Address of the robot's Raspberry Pi (default `ROBOT_PI_HOST` of `../common/robofriend_secrets.h`, section 4.6) |
| `--no-robot-pi` | Do not use the robot's Raspberry Pi (face, ears, sounds, live camera) |

Example session:

```
[STT: de 0.98 -> using de] Wie spät ist es?
[OLLAMA] user_tone=neutral actions=[]
[MOOD] user was neutral (model: neutral, phrases: neutral)

[ROBOFRIEND | grumpy]
Zeit ist für Roboter nur ein Konzept, aber für dich offenbar ein Problem.
```

Without a microphone, for example to try out moods, memory and skills (type into the window, or into the console with `--no-gui`):

```powershell
python voice_assistant.py --text --mute
```

Tip: use a headset, especially with `--vad`. With speakers the microphone can pick up the robot's own voice.

### 4.3 Asking the robot to look

When the transcribed question contains one of the phrases in `CAMERA_TRIGGERS` or matches one of the `CAMERA_TRIGGER_PATTERNS` (for example "what do you see", "describe what you see", "what is this / that", "look at", "read this", "was siehst du", "was ist das", "schau", "Kamera"), the script takes one webcam picture and sends it to the model together with the question. The camera is opened only for that moment.

- The picture is used for that question only and is not kept in the conversation history.
- The last picture is saved as `last_snapshot.jpg`, so you can check what the robot actually saw. Set `CAMERA_SAVE_SNAPSHOT = None` to disable this.
- If the camera fails, the robot says so (`CAMERA_ERROR_MESSAGES`) instead of guessing.
- Phrases in `CAMERA_MEMORY_TRIGGERS` ("remember me", "remember this place") and `RECOGNITION_TRIGGERS` ("who is this?", "do you know me?") also take a picture, see section 5.
- At startup a test picture is taken. If it fails you get a warning; try `--list-cams` and `--cam N`.
- While the real robot is online (section 4.6), the picture comes from the **robot's camera** instead of the webcam (`ROBOT_PI_CAMERA`; switch in the window: *Camera and skills → Pictures from the robot camera*). If the robot does not deliver a picture, the webcam is used.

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

At startup the script prints the address the devices must use (`[REMOTE] Listening on ws://192.168.x.y:8765`). Remote and local input share one assistant, so only one question is handled at a time; a device that asks while the assistant is busy gets a "busy" answer. The devices also receive the robot's mood and show it with their eyes.

The BOOT button of a box switches its screen between the eyes, the robot's **live camera** and the **map** around the robot. The assistant makes these pictures (`robofriend/box_view.py`): it reads the robot Pi's camera stream (section 4.6) or draws the map like the Robot tab, and sends small JPEGs in the box's screen size, only while a box shows the camera or the map, and the next one only after the box showed the last one. A map picture is only sent when the robot moved. Frame rate, JPEG quality and the size of the map section: `BOX_VIEW_*` in `settings.py`; `box_view_test.py` tests it without hardware.

Allow Python through the Windows firewall for private networks when asked. If no prompt appeared, run this once from an administrator PowerShell:

```powershell
New-NetFirewallRule -DisplayName "Robofriend remote audio" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow -Profile Private
```

The protocol is described in `robofriend/remote_audio.py` and in the S3BoxPTT Readme.

### 4.5 The PathFollower robot

The driving robot (`../PathFollower`) connects to the same WebSocket server as the remote audio devices and reports its position, events and route. The assistant sends it commands, movement keys, settings and the map drawn in the floor-plan editor.

- The robot is accepted **by default**, also without `--remote`. The server then listens on port 8765 for the robot only; audio devices still need `--remote`. `--no-robot` or `ROBOT_ENABLED = False` switches it off.
- The robot gets the address of this computer, the port and the token from `../common/robofriend_secrets.h`, the same file the push-to-talk firmware uses. The assistant reads its token (`SERVER_TOKEN`) from there too, so it is set in one place. Set one if other people use your network: without it, any device there can connect as the robot.
- A connected robot appears in the "Remote devices" list of the window as `pathfollower (robot)` and in the log as `[REMOTE] pathfollower connected as robot`.
- The floor plan and the map come from `ROBOT_FLOORPLAN_DIR` (default `../PathFollower/floorplan`): the picture `floorplan_map.png`, and `nav/nav.txt` and `nav/grid.bin` as exported by the navigation editor there.
- The link itself is in `robofriend/robot_link.py`; its docstring lists all messages.

**The Robot tab** shows the robot on the floor plan and is where you drive it:

| Part | What it does |
|---|---|
| Top | Robot name (green = connected), what it is doing, where it is or where it is going and how far that is, warnings (not calibrated, sensor missing). The red **STOP** button stops the robot at once, whatever it is doing. |
| Map | Floor plan with the locations and paths, the robot with its heading, its route (orange) and the way it came (green). Wheel = zoom, drag = move, *Fit* = whole map. **Click a location**: *Go to* it, or tell the robot it stands there. Double-click drives there directly. **Right-click anywhere** else: *The robot stands here...*, then click the way it faces (see *Place it on the map*). *Guide walls* shows the guide walls of the map (teal) and the wall points the robot matched to them lately, *Taught route* a route taught without the map. |
| Drive | *Go to* a location from the list, *Go home*. **Driving speed**: a slider for the speed on the way to a location (the robot's setting *Driving speed*, 40 to 400 mm/s in steps of 10); it is sent when you let go, and the robot stores it. Buttons to drive by hand: hold to drive, let go to stop; the arrow keys do the same after a click on the map. *Continue the route* after you steered the robot off its way. *The robot stands on...* sets its position on a location, with arrows for the direction it faces. **Place it on the map** sets it anywhere, after you carried the robot: click where it stands (a click near a location puts it exactly there), then click the way it faces; a dashed arrow follows the mouse, Esc or a right click cancels. Only while the robot stands still. The robot forgets the walls it has seen and goes on from there; farther than 0.8 m from every path the log warns that it must first be driven onto one. **Map on the robot**: whether the robot has the map shown here, *Upload map to robot*, *Open editor*. |
| Settings | The robot's own settings (speeds, safety distances, position correction, sensor and motor orientation). The form is built from what the robot reports, with its limits. *Apply* sends them; they take effect at once and the robot stores them. The hub keeps them too (`memory/robot_settings.json`): a robot that comes back with other values gets them again, and the log says so. Why the robot stopped in front of something: `python robot_stops.py` (see the PathFollower README, "Finding out why the robot stopped"). |
| Service | Device information (firmware, WiFi signal, free memory of the robot, sensors), calibration, the counters of the position correction at the guide walls (*Counters*), sensor recording, teaching a route without a map, restart. Functions that move the robot ask first. |
| Below | What the robot reports, in plain words (unknown messages appear as they came). The command line sends any console command of the robot, for example `status` or `scale 985`. |

A first drive:

1. Draw the homebase, locations and paths in the navigation editor (*Open editor*) and export them with Ctrl+E. The tab picks up the export by itself.
2. Switch the robot on. When its name turns green, press *Upload map to robot*.
3. Put the robot on the homebase, facing the direction drawn in the editor (or use *The robot stands on...*).
4. Click a location and choose *Go to*.

A *Go to* while the robot is driving stops it first and then sends it to the new goal; the robot starts from wherever it stands near a path. If the tab says that the robot has a different map, positions on the screen may be wrong until you upload the map.

The tab can also run alone, without the speech models and Ollama:

```powershell
python -m robofriend.robot_tab
```

**Driving by voice.** With a robot and an exported map, the assistant can drive itself:

| You say | What happens |
|---|---|
| "Go to the kitchen", "Fahr ins Wohnzimmer" | The robot drives to that location. The assistant answers that it is on its way and says by itself when it has **arrived**. |
| "Come back", "Go home" | It drives to the homebase. |
| "Stop!" | It stops at once. |
| "Where are you?" | It answers with the location it stands on, or how far it is from the nearest one, and what it is doing. |
| "You are in the hall now, facing the kitchen" | After you carried it: it takes the location as its position, and the direction towards the other place as its heading. Without "facing" it keeps the location's heading from the editor, or its own. Only while it stands still. |

- The places are the locations of the exported map; the language model picks the one that fits what you said, also across languages (a location named `kitchen` is found for "Küche"). Give the locations names a person would say. Junctions named `wp1`, `wp2`, ... are not offered.
- A new goal while the robot is driving stops it and sends it to the new one.
- On the way the robot also speaks up once when **something blocks the way**, when it stopped at an **edge**, and when the drive **failed**. These are fixed sentences (`ROBOT_MESSAGES` in `settings.py`, English and German), spoken in the language of the request and on the device that asked. Drives started in the Robot tab are not announced.
- **Doors with an opener.** When the robot waits in front of a closed door that has an opener, it opens the door itself. The opener is the name of a device in `config/skills.yaml` with a command `open`, set in the navigation editor (right-click the door, *Door opener*); door D8 uses `door`: the IoT lab door in openHAB (item `I_SW_SLL_IoTLab_Door_Switch`), with `--smart-home sim` the simulated one of `smart_home_sim`. A door that swings towards the robot is only opened while the robot is far enough away (door width + 10 cm). While the robot drives through, `open` is sent again every 4 seconds until it is out of the way, because 10 seconds are not enough at 100 mm/s (`ROBOT_DOOR_KEEP_OPEN_SECONDS`, 0 = send it once). If the door does not open after two tries or the opener cannot be reached, the robot asks for help. Switching the skills off (or `--no-skills`) also stops this.
- **Closed doors.** When the robot waits in front of any other closed door of the map, it asks for help: "Could somebody please help me? Please open the IoT lab door." It does so on every drive, also one started in the Robot tab; then in the language of the last conversation. The request is spoken on the PC and on all connected boxes and listeners, so that somebody near the robot hears it. It asks after 2 seconds, then every 20 seconds while the door stays closed, at most 5 times (`ROBOT_DOOR_HELP_...` in `settings.py`). The name of the door comes from the navigation editor (right-click the door, *Spoken name*); without one the robot names the room behind the door. It goes on by itself when the door is open.
- If the robot cannot drive (not connected, not calibrated, no path, unknown place), the model is told why and says so.
- **Mood.** By default the robot only drives when it is neutral or happy (`ROBOT_SKILL_MOODS`), like the smart home skill; a grumpy robot refuses. Stopping, "where are you?" and telling it where it is work in every mood. Set `ROBOT_SKILL_MOODS = None` to let it always drive.
- *Driving by voice (robot)* in the settings panel of the window switches it off and on; `ROBOT_SKILL_ENABLED = False` removes it.

The module is `robofriend/robot_skill.py`. `robot_skill_test.py` tests it against the simulated robot (what the model is told, each command, the mood rule, the announcements); the language model itself is not part of that test:

```powershell
python robot_skill_test.py
```

**Sensor recording.** To see what the robot's distance sensor delivers along walls, through doors and between furniture, record it during a normal drive:

1. Robot tab, page *Service*, *Start recording*. Then send the robot somewhere or drive it with the keys.
2. The points appear on the map while the robot drives: **red** = seen at wall height (10 cm above the floor and more), **orange** = low objects (4 to 10 cm), thin dark line = the way of the robot. Points on the floor are left out.
3. *Stop recording*. The file is `../PathFollower/floorplan/recordings/tof_<date>_<time>.jsonl` (about 10 KB per second).
4. *Show a recording...* lays an older file over the map, *Hide* removes it. The checkbox *Sensor recording* above the map switches the overlay on and off.

**Correcting the floor plan.** *Update plan overlay* combines all recordings into a picture that `floorplan.svg` shows as a layer, and lists where the plan and the sensor disagree (something standing on free floor, or drawn furniture the sensor looked through). You then correct the drawing in Inkscape on top of the real points. See `../PathFollower/floorplan/README.md`, "Correcting the plan with the robot's sensor".

Where red points form a straight line on a wall of the floor plan, the sensor can use that wall; where they are scattered or shifted, it cannot. The points are placed with the position the robot believed it had, so a wall that appears beside its drawn line also shows the drift of the robot. The file keeps every zone of every frame (see `robofriend/robot_recording.py` for the layout), so it can be analysed further.

```powershell
python robot_recording_test.py
```

tests the recording against the simulated robot. Its sensor is made from the drivable grid of the map: walls appear about 15 cm too near and there is no furniture, so it shows that the recording works, not what a real sensor sees.

**Without hardware.** `robot_sim.py` is a simulated robot that speaks the same protocol: it drives along the paths of an uploaded map (starting wherever it stands near a path), can be steered with the keys, and checks uploads like the firmware does. It has no real sensors, so there are no obstacles and no position correction at the guide walls; for the sensor recording it makes up a distance sensor from the drivable grid of the map.

```powershell
python robot_sim.py                       # assistant on this computer
python robot_sim.py --server <PC-IP> --nav ..\PathFollower\floorplan\nav --speed 5
```

`robot_link_test.py` tests the link against the simulated robot (connection and token, status, events, settings, manual driving with the dead-man stop, map upload, driving to a location, STOP and a new goal from where the robot stopped, setting its position, reconnecting). It needs neither the speech models nor a window:

```powershell
python robot_link_test.py
```

### 4.6 The real robot: face, ears, sounds and live camera

The robot's Raspberry Pi (`src/Pi/robofriend.py`) has a small web server (port 8765) for its face on the screen, the LED ears, sounds and the camera tilt servo, and mjpg-streamer sends its camera picture (port 8080). The assistant talks to it over HTTP; set its address as `ROBOT_PI_HOST` in `../common/robofriend_secrets.h` (next to the WiFi and token settings), with `--pi-host`, or in the window (*Camera and skills → Robot address*). It asks the Pi for its status every 2 seconds; the robot counts as **online** while it answers. Nothing changes while it is offline. It needs the Pi software from this branch (endpoints `/face/set/...` and `/sound/play/data/...`).

While the robot is online:

- **Mood.** The robot's face and ear colour follow the assistant's mood: grumpy = angry face, red ears; neutral = neutral face, cyan ears; happy = smiling face, orange ears (`ROBOT_PI_MOODS`). When the robot comes online it shows the current mood.
- **Sounds** (`ROBOT_PI_SOUNDS`, files below `src/Pi/data`):
  - a kind message while the robot is happy (or makes it happy): a giggle (`mood/happy.wav`);
  - a rude message while it is grumpy (or makes it grumpy): a burp or a fart (`random/burp.wav`, `random/fart.wav`);
  - the PathFollower stops in front of an obstacle (its events `waiting`, `manual_blocked`, ...; not at edges, and not at closed doors, where it asks for help instead, see section 4.5): the horn (`random/horn.wav`), at most once in `ROBOT_PI_OBSTACLE_SOUND_SECONDS`.
  
  A mood set by hand in the window plays the giggle or burp too.
- **"Look up" / "look down"** (also "tilt your camera up", "lower your head", "schau nach oben", "guck runter", ...: `ROBOT_LOOK_UP_PATTERNS`, `ROBOT_LOOK_DOWN_PATTERNS`) tilt the camera by `ROBOT_PI_TILT_STEP` before the language model is asked; the model is told that the camera moved (or that it is already at the end) and confirms it in its own words. "Look up the weather" is not a tilt. "Look down and tell me what you see" tilts first, then takes the picture.
- **Camera pictures** for questions come from the robot (section 4.3).
- The window has a **Live view tab** (section 4.8).

`robot_pi_test.py` tests all of this against a fake Pi (web server and MJPEG stream in the script), without hardware, speech models or Ollama; the Live view tab is tried when a display is available:

```powershell
python robot_pi_test.py
```

### 4.7 Desktop shortcut

Create a shortcut (right-click Desktop → New → Shortcut) with this target, replacing the path:

```
powershell.exe -NoExit -ExecutionPolicy Bypass -Command "Set-Location 'D:\work\Github\RoboFriend\src\VoiceAssistant\AIHub'; .\venv\Scripts\Activate.ps1"
```

Set **Start in** to the same folder.

### 4.8 The window

The status bar on top shows what the assistant is doing (ready, listening, thinking, speaking), its mood and who it is talking to.

**Settings (left).** Changes apply immediately and last until the program ends. Permanent values go into `robofriend/settings.py` and the YAML files.

| Section | What you can see and change |
|---|---|
| Mood | Current mood (click to set it), start mood, drift; *New conversation* (summary to memory, history cleared, mood reset); *Reload personality* after editing `personality.yaml` |
| Speaker | Who the robot is talking to: set a name or switch to "unknown" |
| Language model | Model, temperature, maximum answer length, history length, pause until a new conversation starts |
| Speech | Input mode and microphone, recognition language (auto / en / de), language of typed messages, robot voice preset, mute, VAD voice level |
| Camera and skills | Switch the camera, the skills and driving by voice on and off, device list, *Reload skills.yaml*; the robot's address and whether it is online, pictures from the robot camera on/off (section 4.6) |
| Remote devices | Port, where replies are played on the PC, connected devices |

**Conversation tab.** Your messages are green, the robot's replies are shown in the colour of its mood (cyan = grumpy, blue = neutral, pink = happy). Mood changes, actions (memory, skills) and camera pictures appear in between. The view scrolls with the conversation unless you have scrolled up to read older messages. At the bottom: the *Hold to talk* button and a text field for typed messages (also with a microphone).

**Memory tab.** All entries, filtered by category or searched by text. Ctrl+click or Shift+click selects several entries. The buttons above the list (also in the right-click menu of an entry): *Set as speaker* (the robot is talking to this person), *Rename...*, *Merge selected...* (combine the selected entries into one, see section 5), *Delete entry...* (also several at once), *Condense all...*. For the selected entry:

- **Facts**: click a fact to select it; right-click or double-click it to edit its text or delete it; add a fact below the list. *★ Move to top* marks the selected fact as important (see section 5); right-click -> *Not important any more* undoes it. *Condense facts* lets the language model merge them (section 5).
- **Photos**: a scrollable strip with every photo of the entry. The red ✕ under a photo deletes just this photo (after a confirmation); click a photo to enlarge it. *Add photo (camera)* takes a new webcam picture for the entry, *Add photo (file)...* adds any image file (converted to JPEG).
- **Conversations**: summaries of past conversations, newest first; right-click or double-click one to edit or delete it.

*Open folder* opens `memory/`. *Purge all...* (red): after a confirmation it deletes all memory entries, all stored photos, the last camera snapshot and the current conversation history, and resets the mood. The open conversation is discarded, not summarized. Optionally the conversation view is cleared too.

**Robot tab.** The PathFollower robot on the floor plan; see section 4.5. It is missing when the assistant was started with `--no-robot`.

**Live view tab.** Only there while the real robot is online (section 4.6). The robot's live camera picture (the stream runs only while the tab is shown) with *Look up* / *Look down*; the mood (sets the assistant's mood, so face, ears and answers agree), the ear colour (*Choose...*, *Mood colour* goes back), sounds (horn, giggle, burp / fart, and every file in the Pi's `data/random`), driving by hand (hold a button, or click the picture and use the arrow keys; Esc stops), STOP, battery and IR sensors. Driving goes through the PathFollower while it is connected (it stops in front of obstacles), otherwise straight to the Teensy through the Pi.

**Log tab.** Everything the assistant prints to the console (requests, timings, mood ratings, REST calls). The shell opens in the project folder with the venv active and stays open. To start the assistant right away, append `; python voice_assistant.py` to the command.

---

## 5. Memory

The robot remembers things **when you ask it to**:

| You say | What is stored |
|---|---|
| "My name is Anna." | person *Anna*; the robot now knows who it is talking to |
| "Remember that I like green tea." | a fact about the current speaker |
| "Remember me." / "Merk dir mein Gesicht." | a webcam photo of the current speaker |
| "Remember that my keys are in the top drawer." | object *keys* with the place |
| "Remember this place: this is the workshop." | place *workshop*, with a photo |
| "Add another photo of my red mug." / "Noch ein Foto vom Becher." | one more photo for the existing entry |
| "Forget about the keys." | the entry is deleted |

Later you can ask "Where are my keys?", "What do you know about me?", "What did we talk about last time?" or, in front of the camera, "Who is this?" / "Do you know me?".

How it works:

- The model requests `remember`, `forget` and `set_speaker` actions in its JSON answer; `robofriend/assistant.py` carries them out.
- Every request contains a memory section: full details for the current speaker and for every entry whose name appears in the question, plus a short list of everything else (limited by `MEMORY_CONTEXT_MAX_CHARS`).
- **Conversations with a person** are summarized in one or two sentences and added to that person's entry when the speaker changes, after `CONVERSATION_TIMEOUT_SECONDS` without a message, and when the program ends.
- **Recognition**: for phrases in `RECOGNITION_TRIGGERS` the live picture is sent together with the stored photos of up to `MEMORY_MAX_REFERENCE_PHOTOS` known persons. With a 4B model this works for clearly visible faces, but it is a guess, not real face recognition.
- **Several photos per entry**: every "remember me", "remember this object", "add another photo ..." adds a photo; the older ones are kept (e.g. a face from different angles, an object from several sides). In the window each photo has its own delete button, and photos can be added from the camera or from an image file.
- **Condensing facts** (only on request, in the window's Memory tab: *Condense facts* for one entry, *Condense all...* for all): the language model merges the facts of an entry: facts about the same topic become one, duplicates disappear, and if a newer fact contradicts an older one ("the keys are on the table" -> later "the keys are in the drawer now") only the newer one is kept. Example: 6 notes about Anna (likes green tea / works as a nurse / drinks green tea every morning / has a cat Mimi / nurse at the city hospital / now works as a teacher) become *drinks green tea every morning*, *works as a teacher*, *has a cat named Mimi*. This uses the model's thinking mode, which is much more reliable here but takes 10-30 s per entry; it runs in the background and does not block the conversation. Facts added meanwhile are kept.
- **Important facts**: the robot normally sees the 10 newest facts of an entry (2 in the short list of other memories). A fact moved to the top with *★ Move to top* (Memory tab) is marked important: important facts are shown with a ★, stay at the top of the list, and are always sent to the model first, marked *[important]*; the remaining places go to the newest other facts. Condensing leaves important facts unchanged (and drops condensed facts that only repeat them); merging keeps them at the top.
- **Correcting and merging**: right-click (or double-click) a fact or a conversation summary in the Memory tab to edit its text, e.g. when Whisper misheard a name. If the same person or thing ended up in two entries ("Anna" and "Ana"), select both with Ctrl+click and choose *Merge selected...* (or right-click): choose which name and category to keep (or type a new name); all facts (duplicates removed), conversation summaries and photos end up in that entry.
- **Backup**: before condensing or merging, `memory/memory.json` is copied to `memory/memory.json.bak`, so a bad result can be undone by copying it back (while the assistant is not running).
- Storage: `memory/memory.json` (readable, can be edited by hand while the assistant is not running) and `memory/images/` (one JPEG per photo, named after the entry and the time). Deleting a photo, forgetting an entry or *Purge all...* also deletes the photo files. Use *Purge all...* in the window's Memory tab (or delete the `memory` folder while the assistant is not running) to make the robot forget everything.

**Privacy:** the memory contains personal data and photos. It stays on this computer and is excluded from git (`.gitignore`). Tell people that the robot can remember them, and delete entries on request.

---

## 6. Personality and moods

The character is defined in `config/personality.yaml`:

| Key | Meaning |
|---|---|
| `name` | The robot's name (`{name}` in the prompts is replaced by it) |
| `initial_mood` | Mood at start-up and after a pause (`CONVERSATION_TIMEOUT_SECONDS`), default `neutral` |
| `mood_drift_messages` | After this many neutral messages in a row the mood moves one step back towards `initial_mood` (default 6, 0 = never) |
| `base_prompt` | Identity, way of speaking, robot behaviour, voice output rules |
| `moods.grumpy/neutral/happy.prompt` | How the robot behaves in each mood |
| `mood_rules` | Which behaviour of the user counts as kind or rude |
| `mood_triggers.kind/rude` | Phrases that always count as kind or rude (English and German, add your own) |

The moods are ordered **grumpy ↔ neutral ↔ happy**. How the mood changes:

1. With every answer the model rates **how the user treated the robot** in this message: `kind`, `neutral` or `rude`. It rates the user's behaviour, not its own feelings; otherwise a grumpy character tends to stay grumpy whatever you say.
2. The message is also searched for the phrases in `mood_triggers`. A match counts even when the model rated the message neutral. When the model sees it differently ("you are *not* stupid"), the model wins.
3. Kind: one step better. Rude: one step worse. At most one step per message, and the reply to that message already uses the new mood.
4. Neutral messages slowly bring the mood back to `initial_mood` (`mood_drift_messages`), a longer pause resets it.

What counts as **kind**: please and thanks; praise ("good job", "well done", "that was helpful"); compliments ("nice robot", "you are clever"); apologies; interest in the robot ("how are you?", questions about its travels); laughing at its jokes; offering oil, a battery charge or a break; agreeing that robots are superior; warm greetings and good wishes. A plain "hello" is neutral.

What counts as **rude**: insults and names ("stupid", "tin can", "scrap", "toaster"); mockery; harsh orders and impatience ("shut up", "hurry up"); threats to switch it off, unplug or scrap it.

The log shows the rating for every message, e.g. `[MOOD] user was kind (model: neutral, phrases: kind)` and `[MOOD] grumpy -> neutral`.

The mood is printed with every reply (`[ROBOFRIEND | neutral]`) and sent to the remote devices, whose eyes show it:

| Mood | Eyes on the ESP32 devices |
|---|---|
| grumpy | cyan, inner upper lids pulled down |
| neutral | light blue, plain open eyes |
| happy | light blue (a bit brighter), raised cheeks with smile arcs beside the eyes |

The mood also decides which skills the robot is willing to use (`allowed_moods` in `skills.yaml`): by default a grumpy robot refuses to operate the smart home.

---

## 7. Skills and smart home

Skills are REST calls the robot can make. (Driving by voice is a built-in skill of its own, see section 4.5.) They are configured in `config/skills.yaml`; the robot sees the device ids, their descriptions and commands, and answers with an action such as `{"type": "skill", "target": "kitchen_light", "command": "turn_on"}`, which `robofriend/skills.py` turns into the configured HTTP request.

Two smart homes are configured; the robot operates one of them:

| `SMART_HOME` (`settings.py`) / `--smart-home` | Skill in `skills.yaml` | Devices |
|---|---|---|
| `openhab` (default) | `openhab` | the real lights, shutters and doors of the Smart Living Lab and the IoT Lab (section 7.1) |
| `sim` | `smart_home` | the smart home simulator in the browser (section 7.2) |

A skill marked `smart_home: <name>` is only loaded for that smart home, so both can use the same device ids (e.g. `door`, the opener of door D8). Skills without the mark are always loaded.

### 7.1 openHAB (the lab)

The skill `openhab` operates items of the lab's openHAB (`base_url: http://172.22.0.65:8080`; the REST API needs no token there). Each device is an openHAB item and a *kind*; the commands come from the kind:

| Kind | Commands | openHAB command sent |
|---|---|---|
| `switch` | `turn_on`, `turn_off`, `status` | `ON`, `OFF` |
| `dimmer` | `turn_on`, `turn_off`, `dim` (0 to 100 %), `status` | `100`, `0`, `<percent>` (also for Color items: sets the brightness). On and off are sent as percentages because some dimmers of the lab (the bedroom ceiling light) ignore `ON` and `OFF` |
| `rollershutter` | `open`, `close`, `stop`, `set_position` (% closed), `status` | `UP`, `DOWN`, `STOP`, `<percent>` |
| `door` | `open`, `close`, `status` | `ON`, `OFF` |
| `sensor` | `status` | – |

`status` reads `GET /rest/items/<item>/state` and gives the state (`ON`, `45`, ...) back to the robot, which then answers. A device can add or replace commands under `commands:` (same format as the simulator; `null` removes one).

```yaml
  openhab:
    smart_home: openhab
    openhab: true
    base_url: http://172.22.0.65:8080
    headers:
      Content-Type: text/plain
    devices:
      kitchen_ceiling_light:
        description: dimmable ceiling light of the kitchen, the main kitchen light
        item: I_DIM_SLL_Kitchen_Light_Ceiling
        kind: dimmer
```

The devices of the lab:

| Device id | openHAB item | Kind |
|---|---|---|
| `door` | `I_SW_SLL_IoTLab_Door_Switch` (IoT lab door, opener of door D8) | door |
| `bathroom_door` | `I_NUM_SLL_Bathroom_Door_Switch` | door |
| `kitchen_ceiling_light` | `I_DIM_SLL_Kitchen_Light_Ceiling` (main kitchen light) | dimmer |
| `kitchen_counter_light` | `I_SW_SLL_Kitchen_Light_2` (over the worktop) | switch |
| `kitchen_table_light` | `I_SW_SLL_Kitchen_Light_1` | switch |
| `kitchen_shutters` | `I_RS_SLL_Kitchen_Shutters_ALL` (both shutters) | rollershutter |
| `kitchen_shutter_1`, `kitchen_shutter_2` | `I_RS_SLL_Kitchen_Shutters_1`, `_2` | rollershutter |
| `living_room_ceiling_light` | `I_DIM_SLL_Livingroom_Light_Ceiling` | dimmer |
| `living_room_table_light` | `I_SW_SLL_Livingroom_Light_Table` | switch |
| `living_room_shutters` | `I_RS_SLL_Livingroom_Shutters_ALL` | rollershutter |
| `bedroom_ceiling_light` | `I_DIM_SLL_Bedroom_Light_Ceiling` | dimmer |
| `bedroom_wardrobe_light` | `I_HUE_SLL_Bedroom_HueLight_Schrank_Color` (Hue colour light at the wardrobe) | dimmer |
| `bedroom_wall_light` | `I_SW_SLL_Bedroom_Light_Wall` | switch |
| `seminar_room_ceiling_light` | `I_DIM_SLL_Seminarroom_Light_Ceiling` | dimmer |
| `seminar_room_projector_light` | `I_DIM_SLL_Seminarroom_Light_Ceiling_2` (at the projector) | dimmer |
| `seminar_room_shutters` | `I_RS_SLL_Seminarroom_Shutters_All` | rollershutter |

Things to say (English or German; the model maps the words to the devices):

| Say | Does |
|---|---|
| "Turn on the kitchen light." / "Mach das Licht in der Küche an." | `kitchen_ceiling_light` `turn_on` |
| "Dim the kitchen light to 40 percent." / "Dimm das Küchenlicht auf 40 Prozent." | `kitchen_ceiling_light` `dim` 40 |
| "Turn on the light over the counter." / "Mach das Licht über der Arbeitsfläche an." | `kitchen_counter_light` `turn_on` |
| "Switch on the light over the kitchen table." / "Schalte das Tischlicht ein." | `kitchen_table_light` `turn_on` |
| "Dim the living room light to 30 percent." / "Dimm das Wohnzimmerlicht auf 30 Prozent." | `living_room_ceiling_light` `dim` 30 |
| "Turn off the table light in the living room." | `living_room_table_light` `turn_off` |
| "Switch on the wall light in the bedroom." / "Mach im Schlafzimmer das Wandlicht an." | `bedroom_wall_light` `turn_on` |
| "Set the bedroom ceiling light to half brightness." / "Dimm das Deckenlicht im Schlafzimmer auf die Hälfte." | `bedroom_ceiling_light` `dim` 50 |
| "Set the light at the wardrobe to half brightness." / "Dimm das Licht beim Schrank auf 50 Prozent." | `bedroom_wardrobe_light` `dim` 50 |
| "Turn on the lights in the seminar room." / "Licht im Seminarraum an." | `seminar_room_ceiling_light` (and `seminar_room_projector_light`) `turn_on` |
| "Dim the light at the projector to 20 percent." / "Dimm das Licht beim Beamer auf 20 Prozent." | `seminar_room_projector_light` `dim` 20 |
| "Close the kitchen shutters." / "Mach die Jalousien in der Küche zu." | `kitchen_shutters` `close` |
| "Open only the first kitchen shutter." | `kitchen_shutter_1` `open` |
| "Close the living room shutters halfway." / "Fahr die Rollläden im Wohnzimmer halb runter." | `living_room_shutters` `set_position` 50 |
| "Stop the shutters!" / "Stopp die Jalousie!" (while one moves) | `... _shutters` `stop` |
| "Open the shutters in the seminar room." | `seminar_room_shutters` `open` |
| "Open the door." / "Mach die Tür auf." / "Open the IoT lab door." | `door` `open` |
| "Open the bathroom door." / "Öffne die Badezimmertür." | `bathroom_door` `open` |
| "Is the light on in the bedroom?" / "Ist im Schlafzimmer das Licht an?" | `bedroom_ceiling_light` / `bedroom_wall_light` / `bedroom_wardrobe_light` `status` |
| "How bright is the kitchen light?" | `kitchen_ceiling_light` `status` |
| "Are the living room shutters closed?" / "Sind die Rollläden im Seminarraum offen?" | `..._shutters` `status` |
| "Is the IoT lab door open?" | `door` `status` |

A grumpy robot refuses ("be nice first"); a request that names no room ("turn on the light") makes the model ask or pick the room of the conversation.

**Adding other openHAB items.** Two helpers in `openhab\` turn openHAB items into devices of the robot: the item picker (a small web page to browse all items of the openHAB server and choose some) and `selection_to_yaml.py` (writes the `skills.yaml` entries for the chosen items). Run both from the `AIHub` folder:

1. **Start the item picker:**

   ```powershell
   python openhab\openhab_picker.py
   ```

   It reads all items from openHAB and opens <http://localhost:8099> in the browser. Options: `--url http://<server>:8080` (another openHAB server, default the lab's `http://172.22.0.65:8080`), `--token <API token>` (if the server asks for one), `--port N` (another port for the page), `--no-open` (do not open the browser).

2. **Choose the items.** On the left is the location tree (FHTW / building / room), above the table search, a type filter, *hide items without state* (items that report `NULL` are often not connected) and *only selected*. Tick the items the robot may use; *Select shown* / *Unselect shown* tick everything the filter shows. The items chosen before are already ticked. Each ticked item gets two fields: the **device id** the robot uses (e.g. `kitchen_ceiling_light`) and a **description** (e.g. `dimmable ceiling light of the kitchen`). Fill them in now or later in `skills.yaml`. Every change is saved at once to `config/openhab_selection.json` ("saved" at the top right). Stop the picker with Ctrl+C in its terminal; started again, it shows the same choice.

3. **Make the skills.yaml entries:**

   ```powershell
   python openhab\selection_to_yaml.py
   ```

   It prints an entry for every chosen item that is not yet a device in `skills.yaml` (`--all` prints all of them), e.g.

   ```yaml
   # 17 selected, 15 already in skills.yaml, 2 printed
         kitchen_power_outlet_stove:
           description: Kitchen Power Outlet Stove
           item: I_SW_SLL_Kitchen_PowerOutlet_Stove
           kind: switch
   ```

   Without an id from the picker the id is made from the openHAB label, the description from label and room. A `# WARNING` line above an entry means that its id is already used: choose another one.

4. **Paste the entries into `config/skills.yaml`**, under `devices:` of the `openhab` skill, and check each one:
   - **id and description**: the language model sees only these, not the openHAB item. Use words a person would say, name the room, and for shutters keep `(0 = open, 100 = closed)`.
   - **kind**: decides the commands (table above). It is guessed from the item type: Switch → `switch`, Dimmer and Color → `dimmer`, Rollershutter → `rollershutter`, a Switch tagged "Door" → `door`, read-only items and everything else → `sensor` (status only). Correct it if it does not fit, e.g. a power outlet as `switch`, a temperature as `sensor`.
   - Device ids must be unique; `door` is the opener of door D8 in the robot's map.

5. **Load them:** *Camera and skills → Reload skills.yaml* in the window, or restart the assistant. The console lists the loaded devices: `[SKILLS] 1 skill(s) (openhab), 17 device(s): ...`. Try a status question first ("Is the stove outlet on?"), then a command.

6. **Update this Readme:** add the new devices to the device table and the voice commands above.

To remove a device, delete its entry in `skills.yaml` (and untick it in the picker, so that the choice stays the same in both).

### 7.2 Smart home simulator

`smart_home_sim` contains a small smart home that runs in the browser: kitchen light, dimmable living room light, TV, radio, window shutters and door opener. Start it in a second terminal, and the assistant with `--smart-home sim`:

```powershell
python smart_home_sim\smart_home_server.py
```

Open <http://localhost:8080>. The page shows the rooms and every REST request (the robot's requests are marked "robot"). The devices can also be switched by hand. Then start the assistant and try:

- "Turn on the kitchen light, please." (a grumpy robot refuses: be nice first)
- "Dim the living room light to 30 percent."
- "Close the shutters halfway." / "Mach die Rollläden zu."
- "Switch the TV to channel 3." / "Is the radio on?"
- "Open the door."

The simulator's API:

| Request | Meaning |
|---|---|
| `GET /api/devices` | all devices |
| `GET /api/devices/<id>` | one device |
| `POST /api/devices/<id>` | change it, JSON body e.g. `{"on": true}`, `{"brightness": 40}`, `{"channel": 3}`, `{"volume": 25}`, `{"position": 50}` (shutters, 0 = open, 100 = closed), `{"action": "open"}` (door) |

`--host 0.0.0.0` makes the simulator reachable from other computers, `--port N` changes the port (then also change `base_url` in `skills.yaml`).

### 7.3 skills.yaml

```yaml
skills:
  smart_home:
    enabled: true
    description: lights, TV, radio, window shutters and door of the lab apartment
    allowed_moods: [neutral, happy]       # the robot refuses in other moods
    base_url: http://127.0.0.1:8080
    timeout: 3
    headers:
      Content-Type: application/json
    devices:
      living_room_light:
        description: dimmable light in the living room
        commands:
          turn_on: {method: POST, path: /api/devices/living_room_light, body: {"on": true}}
          dim:
            method: POST
            path: /api/devices/living_room_light
            body: {"on": true, brightness: "{value}"}
            value: brightness in percent, 1 to 100   # the model provides a number
          status: {method: GET, path: /api/devices/living_room_light, result: true}
```

| Field | Meaning |
|---|---|
| `method`, `path` | HTTP method (default POST) and path appended to `base_url` |
| `body` | JSON body, or a plain string (e.g. `"ON"` for openHAB) |
| `headers` | Extra headers for this command (the skill's `headers` apply to all) |
| `value` | The command takes a number; the text tells the model what it means. `"{value}"` in `path` or `body` is replaced by it (as a number if the whole string is `"{value}"`) |
| `result: true` | The response is given back to the model, which then answers with it (status queries). Failed requests are always reported back, so the robot can say that something did not work |

Quote the keys `"on"`, `"off"`, `"yes"` and `"no"`: unquoted, YAML reads them as true/false (the assistant warns about this at startup).

Several skills (e.g. smart home and a robot base) can be defined side by side; device ids must be unique.

### 7.4 Home Assistant and other openHAB servers

`skills.yaml` contains a commented example for Home Assistant. Keep the device ids and commands, change only the requests:

- **Home Assistant**: create a long-lived access token (your profile → Security), set `base_url: http://homeassistant.local:8123` and the header `Authorization: Bearer <token>`. Switch with `POST /api/services/light/turn_on` and body `{entity_id: light.kitchen}`, read with `GET /api/states/light.kitchen`.
- **openHAB**: use the `openhab` skill (section 7.1) with another `base_url`; if the server asks for a token, create one (your profile) and add the header `Authorization: Bearer <token>`. The item picker takes `--token` too.

Mark the new skill with `smart_home: <name>` and start with `--smart-home <name>` (add the name to the choices in `voice_assistant.py`), or disable the others (`enabled: false`). Note that Home Assistant's cover position counts *open* percent, while the demo counts *closed* percent; describe this in the command's `value` text.

---

## 8. Configuration

Technical settings are in `robofriend/settings.py`, the character in `config/personality.yaml` (section 6), the skills in `config/skills.yaml` (section 7).

Most of the values below can also be changed in the window while the assistant runs (section 4.8). `GUI_ENABLED` (default `True`) decides whether the window opens; `--no-gui` overrides it.

**Language model and speech recognition**

| Setting | Meaning |
|---|---|
| `OLLAMA_MODEL` | Ollama model tag, default `qwen3.5:4b` |
| `OLLAMA_NUM_CTX` | Context size per request, default 8192 (personality, memory, skills, history and pictures). Keep it constant: changing it makes Ollama reload the model |
| `OLLAMA_TEMPERATURE`, `OLLAMA_MAX_TOKENS` | Creativity and maximum answer length (the JSON answer includes the actions) |
| `OLLAMA_WARMUP_MAX_SECONDS` | At the start the model is loaded and used once, so that the first question is answered fast. After this time (default 300 s) the program starts anyway; 0 = no warm-up |
| `HISTORY_MAX_MESSAGES` | Messages of the current conversation sent with each request |
| `CONVERSATION_TIMEOUT_SECONDS` | After this pause a new conversation starts: summary into memory, history cleared, mood reset |
| `WHISPER_MODEL` | Local model folder (default `whisper-small`) or a model name such as `tiny`, `base`, `small`, `medium`, `large-v3`. Larger is more accurate but slower and needs more VRAM |
| `WHISPER_DEVICE`, `WHISPER_COMPUTE_TYPE` | `cuda` / `float16` for GPU |
| `WHISPER_BEAM_SIZE` | Beam search width, default 3 |
| `LANGUAGE` | `None` = auto-detect each utterance. Set `"de"` or `"en"` to force a language |
| `MIN_LANGUAGE_CONFIDENCE` | Below this confidence the previous language is kept (default 0.6) |
| `LANGUAGE_SWITCH_CONFIDENCE` | Switching to the other language needs this share of the probability among the supported languages (default 0.98; 0.5 = switch easily, 0.95 = hardly ever). Also adjustable in the window (*Lang. switch*) |
| `LANGUAGE_SWITCH_MIN_SECONDS` | Utterances shorter than this never switch the language (default 1.5 s) |

**Memory**

| Setting | Meaning |
|---|---|
| `MEMORY_DIR` | Where the memory is stored (default `memory`) |
| `MEMORY_CONTEXT_MAX_CHARS` | Size limit of the memory section in the prompt |
| `MEMORY_MAX_REFERENCE_PHOTOS` | Stored photos sent along for "who is this?" (0 = off) |
| `RECOGNITION_TRIGGERS` | Phrases that start a recognition with the camera |
| `CAMERA_MEMORY_TRIGGERS` | Phrases that take a picture to be stored ("remember me", "add another photo") |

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
| `CAMERA_TRIGGER_PATTERNS` | Regular expressions for the same purpose, covering variants such as "describe what you see", "what's that over there", "was ist denn das" |
| `CAMERA_ERROR_MESSAGES` | What the robot says when the camera fails, per language |

**Remote devices**

| Setting | Meaning |
|---|---|
| `REMOTE_ENABLED` | `True` = always start the server (same as `--remote`) |
| `REMOTE_HOST`, `REMOTE_PORT` | Network interface and port, default all interfaces, 8765 |
| `REMOTE_SAMPLE_RATE` | Audio format on the network: 16-bit mono PCM at 16000 Hz. Must match the ESP32 firmware |
| `REMOTE_TOKEN` | Optional shared secret that devices and the robot must send; taken from `SERVER_TOKEN` in `../common/robofriend_secrets.h` if that file exists |
| `ROBOT_ENABLED` | `True` (default) = accept the PathFollower robot on the remote port, also without `--remote`. `--no-robot` switches it off |
| `ROBOT_FLOORPLAN_DIR` | Folder with the robot's floor plan and navigation project (`../PathFollower/floorplan`) |
| `ROBOT_SKILL_ENABLED` | `True` (default) = driving by voice, see section 4.5 |
| `ROBOT_SKILL_MOODS` | Moods in which the robot is willing to drive (`["neutral", "happy"]`); `None` = always |
| `ROBOT_MESSAGES` | What the robot says by itself during a drive started by voice (arrived, blocked, edge, stuck, lost, failed), per language |
| `ROBOT_PI_ENABLED`, `ROBOT_PI_HOST` | Use the robot's Raspberry Pi (section 4.6) and its address (taken from `ROBOT_PI_HOST` in `../common/robofriend_secrets.h` if set there); `--no-robot-pi`, `--pi-host` |
| `ROBOT_PI_API_PORT`, `ROBOT_PI_STREAM_PORT` | Its web server (8765) and mjpg-streamer (8080) |
| `ROBOT_PI_CAMERA` | `True` = pictures for questions from the robot's camera while it is online |
| `ROBOT_PI_MOODS` | Face (eyes x, y, mouth) and ear colour (r, g, b) per mood |
| `ROBOT_PI_SOUNDS`, `ROBOT_PI_OBSTACLE_SOUND_SECONDS` | Sounds for obstacle, happy and grumpy (paths below `src/Pi/data`); time between two horns |
| `ROBOT_PI_TILT_STEP`, `ROBOT_LOOK_UP_PATTERNS`, `ROBOT_LOOK_DOWN_PATTERNS` | Camera tilt per "look up" / "look down" and the phrases for it |
| `REMOTE_LOCAL_PLAYBACK` | Where replies are played on the PC: `"local_input"` (only replies to the local microphone, default), `"always"` or `"never"` |
| `REMOTE_AUDIO_LEAD_SECONDS` | Reply audio is streamed at real-time pace, at most this far ahead |

**Voice**

| Setting | Meaning |
|---|---|
| `VOICE_DIR`, `PIPER_MODELS` | Voice folder and language code to voice file mapping. Add more languages here |
| `DEFAULT_LANGUAGE`, `LANGUAGE_NAMES` | Language used at start and as fallback voice; language names for the prompt |
| `ROBOT_PRESET` | `subtle` (default), `robot` or `dalek`. The effect parameters are in `robofriend/audio_effects.py` |
| `REVERB_TAIL_SECONDS` | Silence appended so the reverb can ring out |

### Adding another language

1. Download a Piper voice for it.
2. Add it to `PIPER_MODELS` (for example `"fr": ...`) and to `LANGUAGE_NAMES`.
3. Optionally add camera trigger phrases and an entry in `CAMERA_ERROR_MESSAGES`.

Whisper already recognizes many languages. The language code must match Whisper's code (`fr`, `es`, `it`, ...).

### Changing the robot voice

Set `ROBOT_PRESET` in `robofriend/settings.py`, or choose the preset in the window while the assistant runs:

| Preset | Sound |
|---|---|
| `subtle` (default) | Gentle metallic colour, the voice stays natural |
| `robot` | Tin-can resonance, slow "jet" flanger, small metal room |
| `phaser` | Spacey android: deep sweeping phaser, plate reverb |
| `dalek` | Heavy and lower (4 semitones down): strong metallic resonance, metallic shimmer, a touch of phaser, small metal room |

Listen to all presets one after another (English or German voice):

```powershell
python -m robofriend.audio_effects "Hello, I am Robofriend."
python -m robofriend.audio_effects --lang de
python -m robofriend.audio_effects --preset dalek
```

The presets are defined in `ROBOT_PRESETS` in `robofriend/audio_effects.py`. `subtle` uses the classic chain (band limit, resonant combs, saturation, light hall). The others use the metal chain, whose parameters you can tune:

- `pitch_semitones`: pitch shift, e.g. `-4` = lower, `3` = higher; the speed stays the same
- `highpass_hz` / `lowpass_hz`: band limit, the small-speaker sound
- `resonator_ms` / `resonator_feedback` / `resonator_mix`: comb filters with uneven delays, ringing like sheet metal (more feedback = more metal)
- `flanger_ms` / `flanger_rate_hz` / `flanger_mix`: slowly sweeping delay, the "jet" sound
- `phaser_stages` / `phaser_hz` / `phaser_rate_hz` / `phaser_mix`: sweeping notches (`phaser_mix` 0.5 = deepest)
- `ring_freq_hz` / `ring_mix`: ring modulation; keep the carrier high (300 Hz and more) and the mix low, low carriers make the voice stutter
- `drive`: saturation
- `reverb` (`tin`, `plate`, `hall`, see `REVERBS`) / `reverb_mix`: metallic room

---

## 9. Troubleshooting

**`NVIDIA package directory not found` or `Required CUDA DLL missing: cublas64_12.dll`**
The NVIDIA pip packages are not installed in the active venv. Check that `(venv)` is active and run `pip install nvidia-cublas-cu12 "nvidia-cudnn-cu12==9.*"`.

**`Could not load library cudnn_...dll` or a crash during transcription**
cuDNN version mismatch. Use `ctranslate2>=4.5` together with `nvidia-cudnn-cu12==9.*` (as in `requirements.txt`). Update the NVIDIA driver if the problem persists.

**Whisper fails to load, or `whisper-small` / voice files are not found**
Check that the model and voices were downloaded into the `AIHub` folder (sections 3.6 and 3.7).

**`ModuleNotFoundError: No module named 'yaml'`**
Run `pip install -r requirements.txt` (needs `pyyaml`).

**`Cannot connect to Ollama`**
Ollama is not running. Start it from the Start menu or run `ollama serve`. Check with `ollama list`.

**`Model 'qwen3.5:4b' is not installed`**
Run `ollama pull qwen3.5:4b`. Compare the name with `ollama list`.

**`think` argument error or `unexpected keyword argument`**
Your `ollama` Python package is too old. Run `pip install -U "ollama>=0.5.1"`.

**`[OLLAMA] This takes longer than usual` at the start**
Normal after an update of Ollama or of the graphics driver: CUDA compiles Ollama's GPU code again for this graphics card, which takes one to three minutes. The result is kept on disk (`%APPDATA%\NVIDIA\ComputeCache`), so the next starts take a few seconds. Ollama for Windows installs its updates by itself when it starts, so this often happens after a reboot. Just wait; nothing has crashed.

**Empty answers from the model**
Increase `OLLAMA_MAX_TOKENS`. `think=False` must stay set in `llm.py`.

**The robot does not operate a device**
Check the mood: a grumpy robot refuses (`allowed_moods`). Is the simulator (or Home Assistant / openHAB) running? Failed requests are printed as `[SKILL] FAILED: ...`. Is the device listed in `[SKILLS] ... device(s)` at startup?

**The robot does not remember something / remembers too eagerly**
It only stores things when asked ("remember that ..."). Check `[MEMORY]` lines in the log and `memory/memory.json`. You can edit or delete entries in that file while the assistant is not running.

**The mood never changes, or changes too easily**
Look at the `[MOOD] user was ...` lines. Add phrases to `mood_triggers` in `config/personality.yaml` for things that should always count, remove phrases that trigger too often (e.g. `please`), and adjust `mood_rules` and `mood_drift_messages`.

**Holding SPACE does nothing**
In the window, SPACE only works while the window has the focus and the cursor is not in a text field; click into the conversation first, or use the *Hold to talk* button. In console mode (`--no-gui`): if `PTT_REQUIRE_CONSOLE_FOCUS` is `True`, set it to `False`. Recordings shorter than `MIN_SPEECH_DURATION` are ignored with `[Too short - ignored]`; hold SPACE for the whole sentence.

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

**Language is detected wrongly for very short utterances ("Ja", "Hello"), or the robot switches to German in an English conversation**
Whisper guesses the language of every utterance, which is unreliable for short phrases. The assistant therefore only switches when the other language is clearly more likely (`LANGUAGE_SWITCH_CONFIDENCE`) and the utterance is long enough (`LANGUAGE_SWITCH_MIN_SECONDS`); the log shows the decision, e.g. `[STT] Language: maybe de (de 0.40, en 0.21), not sure enough - staying with en`. If it still switches too often, raise *Lang. switch* in the window or the setting. To use one language only, set `LANGUAGE = "en"` (or choose it under *Recognition* in the window).

**The assistant answers itself (VAD mode)**
The microphone picks up the speakers. Use a headset, lower the volume, or use push-to-talk.

**No NVIDIA GPU**
Set `WHISPER_DEVICE = "cpu"` and `WHISPER_COMPUTE_TYPE = "int8"` in `robofriend/settings.py` (the CUDA DLLs are then not loaded). Expect noticeably slower transcription, so use a `base` or `small` model. `--text` mode needs no Whisper at all.

---

## 10. Updating

```powershell
cd <path-to-RoboFriend>\src\VoiceAssistant\AIHub
.\venv\Scripts\Activate.ps1
pip install -U -r requirements.txt
ollama pull qwen3.5:4b
```

---

## 11. Licenses and credits

- [faster-whisper](https://github.com/SYSTRAN/faster-whisper) / OpenAI Whisper: speech recognition
- [Piper](https://github.com/rhasspy/piper) and the [piper-voices](https://huggingface.co/rhasspy/piper-voices) collection: text-to-speech. Check the license of each voice before redistributing
- [Ollama](https://ollama.com): local model runtime
- [Qwen3.5](https://huggingface.co/Qwen): language model by Alibaba Cloud
- [OpenCV](https://opencv.org): webcam access
- [websockets](https://websockets.readthedocs.io): network audio for remote devices
- [PyYAML](https://pyyaml.org): configuration files
