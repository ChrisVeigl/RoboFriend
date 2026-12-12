


# Robofriend Raspberry Pi implementation
# Web Controlled Robot With Video Stream

 credits: Tom Heike for original Robofriend and mechanical platform
          Karima Khlousy Neirukh and Florian Hackl (Dr. Wummi) for HW-updates and Software rework
          Chris Veigl for coordination and glue logic


- robofriend.py is the main python script (currently Python2.7 is used)
- it handles UDP communication for remote control, keyboard input and opens a Flask Webserver for webbased remote control (port: 8765)
- in the background, MJPG-Streamer is running and transmits a live camera image to the webpage (see start_robofriend.sh)
- the motor control and collision prevention is done with a Teensy2.0++ microcontroller which is connected via USB (TTYACM*, recognised by its USB vendor id)
- an RFID reader is connected to USB (the first TTYUSB* port that is not the PathFollower module)
- the ESP32 PathFollower module (../VoiceAssistant/PathFollower, its default build) can be connected via USB (see below)
- an iowarrior board is connected via USB (HID) - it allows to switch on/off the 12V power supply for the CRT TV and to control the LED-ears (PWM) and camera servo

## PathFollower module (ESP32) on USB

The PathFollower module navigates the robot through the rooms. It does not drive the motors itself: it sends the wheel speeds over its USB serial port, and `python/pathFollowerModule.py` passes them on to the Teensy.

- **Lines from the module** (115200 baud):
  - `D <left> <right> <duration>` is sent to the Teensy unchanged.
  - `S <left> <middle> <right>` (IR sensor thresholds) is sent to the Teensy unchanged.
  - Everything else is the module's log. It is printed on the console with the prefix `[pathfollower]`.
- **Finding the port.** The module and the RFID reader both appear as `/dev/ttyUSB*`, in an order that can change. At start, every free serial port is asked `id`; the module answers `{"dev":"pathfollower",...}`. The RFID reader then gets the first ttyUSB port that is left, so `pathFollowerModule` is started before `rfidModule`. If the module is not found, it is looked for again every 5 seconds, and again after it was unplugged. Ports in use by the Teensy and the RFID reader are not touched. The search needs up to 4 seconds per free port, because opening the port restarts the ESP32.
- **Safety.** If the module sends no drive command for 2.5 seconds while the wheels are turning for it, or is unplugged, the motors are stopped. At shutdown the module is told to stop (`!`).
- **Keyboard, web page and tablet still drive the robot.** The module repeats its stop command every second; only the first stop after one of its drives is passed on, so these repeats do not interrupt a movement started on the Pi. While the module drives a route, a command from the Pi and the module's next command override each other.
- **Commands for the module.** `pathFollowerModule.sendCommand("goto kitchen")` sends a console command to the module (see the PathFollower README for the commands); `!` stops it.
- `logDriveCommands = True` in `pathFollowerModule.py` prints every command passed on to the Teensy.

`test_pathfollower_bridge.py` tests the bridge without hardware (Linux, Python 3 with pyserial): `python3 test_pathfollower_bridge.py`

## AI hub (voice assistant)

The AI hub (`../VoiceAssistant/AIHub`, section 4.6 of its Readme) uses the web server and the camera stream: it shows its mood on the face and ears, plays sounds, tilts the camera ("look up" / "look down"), shows the live camera in its Live view tab and takes pictures for questions from `http://<pi>:8080/?action=snapshot`. Endpoints added for it:

- `POST /face/set/<eyeX>/<eyeY>/<smile>`: eyes -100..100, mouth -100 (sad) .. 100 (happy), drawn at once
- `POST /sound/play/data/<path>`: any `.wav` below `data/`, e.g. `mood/happy.wav` (paths with `..` are refused)
- `GET /get/status` also holds `cameraPos` (`cameraMin` .. `cameraMax`, 10..150) and `earColor` (0..15 per LED)

A camera step past the end of the servo range now goes to the end (it used to be ignored). The mood buttons of the web page (`/mood/set/...`) scale their ear colours to the LEDs' 0..15 range (they sent 0..255 before).

