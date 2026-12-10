# Source for arduino based µC: Teensy++ 2.0

Motor control, IR obstacle sensors and the serial commands from the Raspberry Pi (`D <left> <right> <duration>` drive, `R` report sensors, `S` set sensor thresholds).

## Serial commands (9600 baud, line end `
`, at most 15 characters per line)

| Command | |
|---|---|
| `D <left> <right> <duration>` | drive: speeds -255..255, duration in steps of 5 ms (0 = continuous); `D` alone stops |
| `R` | report the sensor values |
| `S <left> <middle> <right>` | IR obstacle thresholds |
| `C L <point> <duty>` / `C R ...` | set a point (0..7) of the left / right forward speed curve, duty 0..512 |
| `C l ...` / `C r ...` | the same for the backward curves |
| `C S` / `C E` / `C X` / `C ?` | save the curves in the EEPROM / load them / default curves / print them |

**Speed curves:** each wheel has a table per direction of 8 PWM duties at the speeds 0, 36, 73, 109, 146, 182, 219, 255 (interpolated in between), stored in the EEPROM. They make the two motors equally fast. Without a stored table the old linear mapping is used (20..512). They are measured and sent by `motorcal` on the PathFollower (`src/VoiceAssistant/PathFollower`, README "Motor speed curves").

## Build and flash with PlatformIO (recommended)

`platformio.ini` in this folder builds the firmware for the Teensy++ 2.0 (`board = teensy2pp`). The libraries are fetched automatically: `TimerThree` comes with the Teensy framework, `SerialCommand` (Steven Cogswell) from GitHub.

```
cd src/Teensy
pio run                 # build
pio run -t upload       # build + flash (press the button on the Teensy if the loader asks for it)
pio device monitor      # serial console
```

Stop `robofriend.py` on the Pi first if you flash from there: it keeps the Teensy's serial port open.

## Arduino IDE

The folder name has to be the same as the `*.ino` file (`Teensy/Teensy.ino`). Install Teensyduino and the SerialCommand library, select the board "Teensy++ 2.0", USB type "Serial".
