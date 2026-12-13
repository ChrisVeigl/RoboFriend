# Robofriend – ESP32-S3 Push-to-Talk (S3-BOX, S3-BOX-3, ESP-VoCat)

Turns an Espressif voice dev board into a wireless push-to-talk device for the Robofriend voice assistant (`../AIHub/voice_assistant.py`):

| Board | PlatformIO environment | Push-to-talk |
|---|---|---|
| ESP32-S3-BOX (original, 2021) | `esp32-s3-box` (default) | external button GPIO41 → GND |
| ESP32-S3-BOX-3 | `esp32-s3-box-3` | external button GPIO41 → GND |
| ESP-VoCat v1.0 | `esp-vocat-v1_0` | touch the middle of the screen |
| ESP-VoCat v1.2 | `esp-vocat-v1_2` | touch the middle of the screen |

Press (or touch) and speak. The audio is streamed over WiFi to the assistant. The robot's spoken reply is streamed back and played on the device speaker.

The **BOOT button** switches the screen: robot eyes → the robot's **live camera** → the **map** around the robot → eyes (section 5). To use BOOT as a push-to-talk button instead (for a box without an external button), set `BOOT_SWITCHES_SCREEN` to `0` in `include/config.h`.

```
ESP32-S3-BOX                                   PC: voice_assistant.py --remote
┌──────────────────────┐   WebSocket (WiFi)   ┌────────────────────────────────┐
│ button held          │                      │                                │
│ mic ─ ES7210 ─ I2S ──┼─ 16 kHz PCM ────────►│ Whisper ─► Ollama ─► Piper TTS │
│ speaker ◄─ ES8311 ◄──┼─ 16 kHz PCM ◄────────┤        reply audio             │
│ screen: robot eyes   │                      │            │                   │
└──────────────────────┘                      └────────────┼───────────────────┘
                                                           ▼
                                          other "listener" nodes (e.g. Raspberry Pi)
```

---

## 1. What you need

- One of the boards above, with a USB-C cable. The ESP-VoCat revision (v1.0 or v1.2) is printed on the board.
- [PlatformIO](https://platformio.org): the VS Code extension or PlatformIO Core (CLI)
- A **2.4 GHz** WiFi network that both the box and the assistant PC are on
- The assistant set up as described in `../AIHub/Readme.md`

---

## 2. Project layout

```
S3BoxPTT\
├── platformio.ini
├── include\
│   ├── config.h               pins, audio and button settings
│   ├── device_secrets.h       includes the WiFi / server settings (see 3.1)
│   └── secrets.h.example      template of the older, project-local settings file
└── src\
    ├── main.cpp               WiFi, WebSocket, button, audio streaming
    ├── codec.cpp / .h         ES8311 (speaker) and ES7210 (mic) setup
    ├── display.cpp / .h       status screen, robot eyes, camera / map pictures (LovyanGFX)
    └── touch.cpp / .h         CST816S touch controller (ESP-VoCat)
```

---

## 3. Configuration

### 3.1 WiFi and server

The WiFi and server settings live in one file that this firmware shares with the PathFollower robot: `../common/robofriend_secrets.h`. Copy `../common/robofriend_secrets.h.example` to that name and fill it in:

```cpp
#define WIFI_SSID       "your-wifi-name"
#define WIFI_PASSWORD   "your-wifi-password"
#define SERVER_HOST     "192.168.1.20"   // IP of the PC running the assistant
#define SERVER_PORT     8765             // REMOTE_PORT in voice_assistant.py
#define SERVER_TOKEN    ""               // REMOTE_TOKEN, "" if not used
#define DEVICE_NAME     "esp32-s3-box"   // optional
```

The file is ignored by git. An existing `include/secrets.h` from an earlier version still works: it is used if the shared file does not exist.

`voice_assistant.py --remote` prints the address to use at startup (`[REMOTE] Listening on ws://...`). On Windows you can also find it with `ipconfig`. Give the PC a fixed IP address, or a DHCP reservation in your router, so the address stays the same.

### 3.2 Board

The board is selected by the **PlatformIO environment** (table at the top), not in the code. All boards use the same audio chips (ES8311 speaker codec, ES7210 microphone ADC), so they share one firmware. The differences are in `include/config.h`:

| | S3-BOX | S3-BOX-3 | VoCat v1.0 | VoCat v1.2 |
|---|---|---|---|---|
| Display | ILI9342C 320×240 SPI | ILI9342C 320×240 SPI | ST77916 360×360 round, QSPI | same as v1.0 |
| Touch | – (not used) | – (not used) | CST816S | CST816S |
| I2C SDA / SCL | 8 / 18 | 8 / 18 | 2 / 1 | 2 / 1 |
| I2S MCLK / BCLK / WS / DOUT / DIN | 2 / 17 / 47 / 15 / 16 | 2 / 17 / 45 / 15 / 16 | 42 / 40 / 39 / 41 / **15** | 42 / 40 / 39 / 41 / **3** |
| Speaker amp enable | 46 | 46 | **4** | **15** |
| LCD reset | 48 (active low) | not driven | **3** (active low) | **47** (active high) |
| Power switches | – | – | LCD: GPIO9 low | LCD: GPIO9 low, codec: GPIO48 high |
| LED | – | – | – | green, GPIO43 (on while listening) |

The VoCat pins come from Espressif's official board definitions (`esp_boards` component, `esp_vocat_1_0` / `esp_vocat_1_2`).

### 3.3 Other settings (`include/config.h`)

| Setting | Meaning |
|---|---|
| `MIC_GAIN_DB` | Microphone preamp gain, 0 to 37.5 dB (default 30). Lower it if speech is distorted, raise it if speech is not recognized |
| `MIC_CHANNEL` | `0` = MIC1, `1` = MIC2, `2` = average of both (default) |
| `SPEAKER_VOLUME` | 0 to 100 (default 80) |
| `PTT_PIN`, `PTT_ACTIVE_LOW` | The BOOT / CONFIG button (GPIO0). Any GPIO with a button to GND works |
| `BOOT_SWITCHES_SCREEN` | `1` (default): the button at `PTT_PIN` switches the screen (eyes, camera, map). `0`: it is a push-to-talk button, the screen always shows the eyes |
| `PTT_PIN_EXT` | Push-to-talk input for an external button to GND (internal pull-up). S3-BOX variants: GPIO41; `-1` = none |
| `TOUCH_PTT_RADIUS` | VoCat: size of the touch area in the middle of the screen (default 120 px radius) |
| `TOUCH_TAP_MAX_MS` | VoCat: touches shorter than this count as a tap (default 400 ms) |
| `PTT_RELEASE_TAIL_MS` | Recording continues this long after release (default 200 ms) |
| `MAX_RECORDING_MS` | Recording stops automatically after this time (default 30 s) |
| `USE_DISPLAY` | `0` turns the screen off |
| `LCD_ROTATION` | 0 to 3, change if the picture is upside down (default: 1 on the S3-BOX, 0 on the VoCat) |
| `LCD_INVERT` | Toggle if the colours look inverted (default: 0 on the S3-BOX, 1 on the VoCat) |
| `LCD_BRIGHTNESS` | Backlight 0 to 255 (default 200) |
| `SHOW_STATE_LABEL` | Small text under the eyes ("listening", "thinking", ...) |
| `VIEW_JPEG_MAX_BYTES` | Largest camera / map picture accepted (default 64 KB, in PSRAM) |
| `VIEW_FRAME_MS` | Screen refresh while the camera or the map is shown (default 66 ms, about 15 fps) |
| `SLEEPY_AFTER_MS` | The eyes get sleepy after this long without interaction (default 2 min, 0 = never) |
| `AUDIO_SAMPLE_RATE` | 16000. Must match `REMOTE_SAMPLE_RATE` in `voice_assistant.py`. The codec clock setup assumes 16 kHz |

---

## 4. Build and flash

### VS Code (PlatformIO extension)

1. **File → Open Folder** and select `src/VoiceAssistant/S3BoxPTT`.
2. Create `../common/robofriend_secrets.h` (section 3.1).
3. Choose your board with the **environment selector** in the status bar (for example `env:esp-vocat-v1_2`).
4. Connect the board with USB-C.
5. Click **PlatformIO: Upload** (→ in the status bar), then **Serial Monitor** (plug icon).

### Command line

```powershell
cd src\VoiceAssistant\S3BoxPTT
pio run -e esp-vocat-v1_2 -t upload      # or esp32-s3-box, esp32-s3-box-3, esp-vocat-v1_0
pio device monitor
```

Without `-e`, the default environment (`esp32-s3-box`, set in `platformio.ini`) is used. To change the default, edit `default_envs` there.

The first build downloads the ESP32 platform and the libraries (`WebSockets`, `ArduinoJson`, `LovyanGFX`).

The upload needs the serial port: close the serial monitor before uploading.

**If the upload fails or no port is found:** hold the **BOOT** button, press and release **RESET**, then release BOOT. The board is now in download mode; upload again and press RESET afterwards. If the ESP-VoCat does not show up as a serial port at all, switch it on with its POWER button first. With several serial devices connected, set the port explicitly: `pio run -t upload --upload-port COM7`.

---

## 5. Usage

1. On the PC, start the assistant with remote devices enabled (from the `AIHub` folder):

   ```powershell
   python voice_assistant.py --remote          # local microphone + remote devices
   python voice_assistant.py --remote-only     # remote devices only, no local mic
   ```

   On the first start, Windows asks whether Python may accept network connections. Allow it for **private networks**. See section 6 if the box cannot connect.

2. Switch on the box. While it connects, a **status screen** shows:
   - **WiFi:** the network, the box's IP address and signal strength
   - **Server:** the assistant address, the connection attempts and any error the server reports (for example a wrong token)
   - **Audio:** whether the speaker and microphone codecs were found
   - hints when the server cannot be reached

   Once connected, the screen shows **two robot eyes** and the PC prints `[REMOTE] esp32-s3-box connected as ptt`.

3. **Talk to the robot.** The answer is played on the device.

   - **S3-BOX / S3-BOX-3:** hold the **external button** while speaking and release it when you are done: connect a normally-open push button between **GPIO41** and **GND** on the expansion header (check the pin labels on your box or dock). No resistor is needed, because the internal pull-up is used. (With `BOOT_SWITCHES_SCREEN 0` the BOOT / CONFIG button works as push-to-talk too.)
   - **ESP-VoCat:** touch the **middle of the screen** (the area around the eyes):
     - **Hold**: the robot listens while your finger is on the screen and sends when you lift it.
     - **Tap** (shorter than 0.4 s): the robot keeps listening ("listening – tap to send"); **tap again** to send. Recording also stops after 30 s.
     - On v1.2 the green LED is on while the robot listens.

### Screens: eyes, camera, map

Press **BOOT** to switch to the next screen:

| Screen | Shows |
|---|---|
| Eyes | The animated robot eyes (below) |
| Camera | The robot's live camera (mjpg-streamer on the robot's Raspberry Pi), up to 8 pictures per second |
| Map | The floor plan around the robot (about 4 m across), north up: the paths and places of the exported map, the route the robot drives (orange), its target (yellow ring), its trail (green) and the robot with its heading. The line at the top says what the robot does ("Driving to kitchen") |

On the camera and map screens, push-to-talk works as usual; a small label at the bottom shows "listening", "thinking" and "speaking". If there is no picture, the reason is shown (for example "robot camera offline" or "no map exported yet"). The pictures need an assistant with `box_view.py` (AIHub); with an older one the screen keeps saying "waiting for the camera...".

**How the pictures get to the box.** The assistant makes them, not the robot: it reads the Pi's camera stream (or draws the map) and sends small JPEGs in exactly the screen size (320×240 or 360×360, about 8–12 KB) over the existing WebSocket connection. The box only decodes and shows them. To keep the WiFi free for the audio:

- Nothing is sent while the eyes are shown. The assistant reads the camera stream only while a box (or the Live view tab of the window) shows it.
- The box asks for the next picture only after it showed the last one, so a slow connection gets fewer pictures instead of a growing backlog; at most `BOX_VIEW_CAMERA_FPS` (8) per second, about 0.5–0.8 Mbit/s.
- A map picture is only sent when something on it changed (the robot moved at least 2 cm or turned 3°, a new route, ...): nothing while the robot stands still.

Why not let the box read the Pi's MJPEG stream directly? mjpg-streamer sends the full camera picture (typically 640×480, 30–60 KB) at the full frame rate to every viewer: several Mbit/s for a 320×240 screen, decoding would take most of the box's time, and the box would need the Pi's address. Through the assistant the box gets a quarter of the pixels, at a rate it can show.

Frame rates, quality and the map section are set in the AIHub's `settings.py` (`BOX_VIEW_*`).

### The eyes

| State | Eyes |
|---|---|
| Ready | In the robot's mood colour (see below), blinking and glancing around. After 2 minutes without use they get sleepy |
| Listening (button held / screen touched) | Wide open and green, pulsing with your voice |
| Thinking | Amber, squinting, looking up and wandering from side to side |
| Speaking | In the mood colour, moving with the robot's voice |
| Busy (1 s) | Red, angry, shaking: the assistant is still answering, try again |

The robot's mood changes with the way it is treated (see the AIHub Readme, "Personality and moods"). The assistant sends every change, and the eyes blink when it changes:

| Mood | Eyes while ready and speaking |
|---|---|
| Grumpy | Cyan, inner upper lids pulled down (angry look) |
| Neutral | Light blue, plain open eyes |
| Happy | Pink, "smiling" eyes: the lower lid curves upwards |

If the WiFi or the server connection is lost, the status screen comes back.

Where replies are played:

- The box always hears the replies to its own questions.
- The PC speakers play replies according to `REMOTE_LOCAL_PLAYBACK` in `voice_assistant.py`. The default `"local_input"` plays only replies to the local microphone; use `"always"` or `"never"` to change this.
- Every connected **listener** node gets all replies (section 7).

The serial monitor (115200 baud) logs the WiFi, connection, recording and reply events.

---

## 6. Troubleshooting

**The status screen keeps showing "WiFi connecting..."**
Check the SSID and password in `robofriend_secrets.h`. The ESP32-S3 only supports 2.4 GHz networks.

**WiFi connected, but "Server connecting..." with growing attempt count**
- Is the assistant running with `--remote` or `--remote-only`?
- Is `SERVER_HOST` the PC's current IP address?
- The Windows firewall blocks the port. Allow it once from an administrator PowerShell:

  ```powershell
  New-NetFirewallRule -DisplayName "Robofriend remote audio" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow -Profile Private
  ```

  The PC's network must be set to **Private** (Settings → Network → Properties).
- Guest networks or "client isolation" on the access point stop devices from reaching each other.

**Status screen shows `server: invalid token`**
`SERVER_TOKEN` does not match `REMOTE_TOKEN` in `voice_assistant.py`.

**The assistant says "Too short – ignored" or recognizes nothing**
- Hold the button for the whole sentence.
- S3-BOX: check the **mute switch** on top of the box: a red LED means the microphones are switched off in hardware.
- Raise `MIC_GAIN_DB`, or try `MIC_CHANNEL` 0 or 1.

**Words are missing, or the assistant prints "Recording ... given up"**
The WiFi connection is too slow for the audio (256 kbit/s), for example in a network with very many devices. The serial monitor then shows `Slow connection: ... s of audio were lost` or `Sending failed`, and at connect the access point, channel and signal strength (weaker than about -75 dBm is poor). The box waits up to `MIC_BUFFER_MS` for the network and connects again by itself if sending fails; the assistant gives a recording up after 6 s without audio. Move the box closer to an access point, or use a less crowded network. The transmit power is already at its maximum.

**Speech is recognized but garbled or distorted**
Lower `MIC_GAIN_DB` (for example to 24). Speak 20 to 50 cm from the box.

**No sound from the speaker**
Raise `SPEAKER_VOLUME`. The serial log must show `ES8311 (speaker): OK`. Check that you built for the right board (section 3.2).

**Choppy playback**
Weak WiFi. Move the box closer to the access point. The playback buffer (`SPEAKER_BUFFER_BYTES`) holds 1 s.

**The screen stays white (S3-BOX) or black (VoCat)**
The LCD controller is not initialised: usually the wrong environment / board revision is selected (section 3.2). The serial log shows `[LCD] 320x240, frame buffer 16 bit (PSRAM)` (S3-BOX) or `[LCD] 360x360, ...` (VoCat) when the display was set up. The push-to-talk function does not depend on the screen.

**VoCat: touching the screen does nothing**
The serial log shows `[TOUCH] CST816S found` at start-up (or `not answering yet (asleep?)`, which is fine as long as touches are detected later). Touch the middle of the screen: only the area within `TOUCH_PTT_RADIUS` around the centre counts. The BOOT button always works as a fallback.

**VoCat v1.0 / v1.2 mixed up**
v1.0 and v1.2 use different pins for the microphone data, the speaker amplifier and the LCD reset. With the wrong environment the screen stays black, or the microphone or speaker does not work. Check the revision printed on the board.

**Colours look inverted, or the picture is upside down**
Set `LCD_INVERT` to `1`, or change `LCD_ROTATION` in `config.h`.

**Status screen shows "speaker FAILED" or "mic FAILED"**
The audio codec did not answer on I2C. Check the board setting and the serial log.

**Upload fails: `Failed to connect to ESP32-S3`**
Put the box into download mode (section 4).

---

## 7. Protocol (for other devices)

Each device opens one WebSocket connection to `ws://<PC>:8765`. Control messages are JSON text frames. Audio goes in binary frames as raw PCM: **16-bit signed little-endian, mono, 16 kHz**, in both directions. The full description is in `../AIHub/robofriend/remote_audio.py`.

| Direction | Message | Meaning |
|---|---|---|
| → server | `{"type":"hello","role":"ptt","name":"...","token":"..."}` | Register. Roles: `ptt` or `listener` |
| → server | `{"type":"start"}`, binary PCM frames, `{"type":"stop"}` | One utterance (ptt only) |
| ← server | `{"type":"welcome","sample_rate":16000,"channels":1,"format":"s16le","mood":"grumpy"}` | Registration accepted, current robot mood |
| ← server | `{"type":"state","state":"idle"\|"processing"\|"speaking"}` | What the assistant is doing |
| ← server | `{"type":"mood","mood":"grumpy"\|"neutral"\|"happy"}` | The robot's mood changed (shown by the eyes) |
| ← server | `{"type":"busy"}` | Utterance rejected, the assistant is busy |
| ← server | `{"type":"audio_start",...}`, binary PCM frames, `{"type":"audio_end"}` | Reply audio, sent at real-time pace (at most 0.4 s ahead) |
| → server | `{"type":"view","screen":"camera"\|"map"\|"none","w":320,"h":240,"round":false}` | What the screen shows: pictures are sent for `camera` and `map` |
| ← server | `{"type":"frame","screen":"camera","bytes":N,"w":320,"h":240}`, binary frames | One JPEG of N bytes in pieces of at most 8 KB; nothing else comes in between, so these binary frames are not audio |
| → server | `{"type":"view_ack"}` | The picture is shown: send the next one |
| ← server | `{"type":"view_info","screen":"camera","text":"..."}` | Why there is no picture (`""` = pictures are coming) |

A **ptt** device gets the replies to its own questions. A **listener** device gets every reply, whoever asked.

### Listener node (e.g. Raspberry Pi)

`../AIHub/remote_listener.py` is a ready-made listener. On a Raspberry Pi in the same network:

```bash
sudo apt install libportaudio2
pip install websockets sounddevice numpy
python remote_listener.py --server 192.168.1.20
```

Use `--list-devices` and `--device N` to choose the sound output, and `--token` if `REMOTE_TOKEN` is set. The script reconnects automatically.

---

## 8. Credits

- Codec register sequences follow Espressif's [esp_codec_dev](https://github.com/espressif/esp-adf/tree/master/components/esp_codec_dev) drivers; pin assignments follow [esp-bsp](https://github.com/espressif/esp-bsp) (S3-BOX) and the [esp_boards](https://components.espressif.com/components/espressif/esp_boards) board definitions (ESP-VoCat)
- [arduinoWebSockets](https://github.com/Links2004/arduinoWebSockets), [ArduinoJson](https://arduinojson.org)
- [LovyanGFX](https://github.com/lovyan03/LovyanGFX): display driver; the S3-BOX LCD settings follow its board detection, the VoCat uses its ST77916 QSPI driver
