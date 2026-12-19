# Indoor Navigation Robot (ESP32) v0.9.1

A 2-wheel differential-drive robot that drives to named locations, either over the paths of a floor-plan map or along a route it was taught by driving it once. It waits when something blocks the way, stops before stairs and platform edges, can be steered away from the path by hand, and corrects its position while it drives against walls marked in the floor plan ("guide walls") that the ToF sensor sees.

**Sensors:** wheel encoders, MPU6050 (gyro heading), VL53L5CX (8x8 ToF).
**Board:** ESP32 Lolin32 v1.0.0 (4 MB flash).

> Status: the firmware builds with PlatformIO. The ToF algorithms, the hub link (messages, key / command / abort hand-over, settings, file upload, conversion of older stored files), driving over the map (with a simple model of the robot's motion) and the map router pass the host tests `algotest.cpp`, `linktest.cpp` and `navtest.cpp`. The position correction at the guide walls was checked offline on simulated drives (`floorplan/guide_replay_test.py`, and the firmware code gives the same results as the Python prototype there); it has not driven on the real robot yet. The link and the Robot tab of the voice assistant were run with a simulated robot. The firmware now runs on the Robofriend (motors through the Raspberry Pi and the Teensy): encoders, motor speed tables (`motorcal`), the floor fit of the turned ToF sensor, the gyro heading, firmware updates over WiFi and the hub link were checked on the robot. Driving over the map on the robot is still being tuned; expect to adjust the constants at the top of `src/main.cpp`.

## What is new in v0.9.1

- **Up to two side sensors: right and left.** The left one is optional (LPn GPIO 27, INT GPIO 13, address 0x2B), wired like the right one (`hardware/tof_mount/README.md`). Each has its own position on the robot (`TOF_RIGHT_*`, `TOF_LEFT_*`: x 45 mm, y ∓200 mm), its own floor fit and its own yaw. A sensor is read only from 50 ms after its last frame (or at once after its INT edge), so three sensors use about 40 % of the bus.
- **Floor fit of the side sensors.** At the start and with `floorcal` (and again every 30 s while the robot stands and no fit is used) each side sensor fits its floor: height, pitch, roll and the turn of the board. A wall in view no longer tilts the plane (the zones are chosen by how well they fit, not by how many). Limits: height 300–550 mm, pitch -35° to -2°, roll within 6°. A good fit is stored in `/side.bin` as its reference; without a fit the reference (or the mounting defaults) is used. Reported as `side_floor`; `yaw_cal_stale` warns if the sensor now sits more than 1.5° differently than at its yaw calibration.
- **Yaw calibration (`yawcal`).** The floor fit cannot find the yaw, and a 1° error there is a 1° heading error at every correction. `yawcal` (or `yawcal right` / `yawcal left`), then drive straight beside a straight wall, 0.4 to 2 m away, at least 1.5 m (by hand or on a route; the robot need not be parallel to the wall). It ends by itself after 2.5 m, or with `yawcal stop`; `yawcal abort` drops it, `yawcal right -89.5` sets it by hand. How it works: the distance to the wall does not depend on the sensor's yaw, so the distances along the drive give the true direction of the wall; the wall lines the sensor sees give the direction it believes. The difference is its yaw error. Accepted if the run covered 1.2 m along the wall, the wall is straight (rms ≤ 15 mm), the change is under 10° and its uncertainty under 0.5°; then stored in `/side.bin`. Reported as `yawcal` (done / failed with `why`). In the Robot tab: "Side sensors' yaw".
- `tof` shows `tof_right_row` / `tof_left_row` and a `side_model` line per side sensor (fit, pitch, roll, pins, position, yaw, calibrated). The start reports `{"status":"tof","forward":1,"right":1,"left":0,"bus":1}`; `tofs` in the status is the number of side sensors. Recording: right `TOFS` (`"k":"right"`), left `TOFL` (`"k":"left"`).
- The side sensors still take no part in the obstacle stop or the correction at the guide walls.

## What is new in v0.9.0

- **Two distance sensors (first part).** The firmware finds out at the start which wiring is there:
  - **Two-sensor wiring** (`hardware/tof_mount/README.md`): both VL53L5CX on a second I2C bus (SDA 32, SCL 33), the gyro alone on 21/22. The side sensor is given address 0x2A at every start through the LPn pins (forward 25, side 26). The sensors are read in a task of their own, so a frame transfer (about 25 ms) no longer holds up the gyro.
  - **Old wiring:** the forward sensor with the gyro on 21/22, as before. Nothing changes.
- **The side sensor is recorded and shown, not used yet.** `tof` adds its frame (`tof_side_row`), the recording its frames (tag `TOFS`), and the voice assistant draws its points on the map. Its points use a fixed mounting (`TOF_SIDE_*` in `main.cpp`: 20 cm right of the forward sensor, looking right, 12° down, pins at the bottom). It gets no floor fit yet, and it does not take part in the obstacle stop or the correction at the guide walls (the replay in the navigation editor leaves its frames out).
- **INT (optional).** If the INT pins are wired (forward 34, side 35) and there are about as many edges as frames, the heading of a frame is taken at the middle of its measurement, from the gyro history, instead of when it is read. Reported once after the start (`tof_int`); without INT everything works as before.
- At the start: `{"status":"tof","forward":1,"side":1,"bus":1}`; `tof` ends with `tof_sensors` (frames, INT edges, delay from INT to the transfer); the status has `tofs` (side sensor present).

## What is new in v0.8.7

- **Left/right follows the turn of the ToF board.** The floor fit tests the four ways the board can be mounted (pins top, bottom, left, right), and the order of the zones follows from the turn it finds. Before, a board turned by 180° (pins at the bottom) would have seen the world mirrored. See "ToF mounting".

## What is new in v0.8.4

- **Less traffic on the I2C bus.** Only the distance, the status and the number of targets are read from the distance sensor: 316 instead of 1440 bytes per frame (`VL53L5CX_DISABLE_*` in `platformio.ini`). This makes room for a second sensor. The log shows how long a frame takes (`tofus`).

## What is new in v0.8.3

- **The position survives a reset on the way.** After a brownout, a crash or a watchdog reset the robot continues at the position it had, not at the homebase. It takes no goal until the position is confirmed (*Position on the map is right* in the Robot tab, or `confirm`) or set (`at`). See "After a reset on the way".
- **Floor measurement checked against the mounting.** On the homebase only a little floor close to the robot is in view, and the fitted plane could be 4° wrong. Such a fit is now replaced by the known mounting of the sensor.

## What is new in v0.8.2

- **Sensor points at the right place.** The distance sensor reports distances perpendicular to itself, not along each ray. Up to 0.8.1 walls at the side came out up to 13 % too near and the floor looked curved, so walls did not fit the map and the position correction pulled the robot about. The mounting height from the floor fit changes with it (about 47 cm instead of 39-41 cm).
- **Calmer position correction.** While the robot keeps seeing walls, a step is really limited to 4 cm and 1.5°, and two walls of a corridor that disagree a little no longer push the robot along the corridor.
- **More to look at afterwards.** Restarts are explained in the robot log (since 0.8.1, see "Finding out why the robot restarted"), and corrections over 3 cm are logged with the walls they came from. Recordings also hold the uncorrected odometry.
- Recordings made with older firmware have the sensor points in the wrong place. The navigation editor and the scripts skip them.

## What is new in v0.7

- **Position correction while driving, against guide walls.** Walls (and fixed furniture with a flat face) are marked in the floor plan as *guide walls*. While the robot drives, it looks for straight walls at wall height in the distance sensor data, matches them to the guide walls, and corrects x, y and heading a little at a time. Chairs, table legs, bins and people are ignored. See "Guide walls" below; how to mark them is in "Marking the guide walls".
- **The wall sweeps are gone**: no 12-second turns at locations any more. The commands `scan` and `navscan`, the stored wall scans (`/navscan.bin`, deleted at the first start) and the two sweep settings were removed. A taught route and the settings of v0.6 are converted at the first start (`path_converted`, `settings_converted`); the position correction is switched on.
- `nav.txt` has **version 2**: it can hold `GUIDE` lines (written by the navigation editor). Version 1 files are still read. Comment lines may now be of any length.
- `guide` prints what the correction did so far. Events: `guide_found` (first correction after 2 m or more without one); `arrived` tells how many corrections there were and how long ago the last one was.
- *On arrival assume the exact location* (`snap`) now only applies to maps without guide walls: with guide walls, the corrected position is kept.

## What is new in v0.6.1

- **Wall sweeps are off by default** (removed in v0.7). The sweeps took about 12 seconds per arrival and needed clean walls, which a furnished room rarely offers.
- **Sensor recording.** `tofrec on` sends every frame of the distance sensor to the hub, which stores it and draws the points on the floor plan. This is to see what the sensor delivers along walls and through doors, as a basis for a pose correction while driving. See "Sensor recording".

## What is new in v0.6

- **Driving by the map.** `goto kitchen` finds the shortest way over the paths drawn in the floor-plan editor. No teaching is needed. See "Driving by the map".
- **Start anywhere near a path.** The route starts at the point of the paths nearest to the robot, so a robot that was stopped on the way can be sent somewhere else at once.
- **Wall scans for map locations.** The first time the robot arrives at a location it stores the walls it sees there; on later arrivals it corrects its position with them. Off by default since v0.6.1, removed in v0.7 (replaced by the guide walls).
- **`at <location> @<degrees>`** tells the robot where it stands and which way it faces.
- The **Robot tab** of the voice assistant shows the robot on the floor plan and does all of this with the mouse, and the assistant drives the robot **by voice** ("go to the kitchen", "come back home", "stop", "where are you?"). See `../AIHub/Readme.md`, section 4.5.
- A taught route still works. It is used for names the map does not know, and when no map is loaded.

## What is new in v0.5

- **Hub link instead of the web interface.** The robot joins your WiFi and connects to the Robofriend voice assistant (`../AIHub`), like the push-to-talk devices do. It reports its position, events and route there and takes commands, keys, settings and the navigation files. The built-in web page, the access point and the captive portal are gone. See "Hub link" below.
- **One secrets file** for WiFi, hub address and token, shared with the push-to-talk firmware: `../common/robofriend_secrets.h`.
- **32 marks** instead of 16. The limits of the map (locations, paths, vertices) and of a taught route are defined once in `src/nav_limits.h`; the floor-plan editor reads the same file.
- **Map upload.** `nav.txt` and `grid.bin` from the floor-plan editor (`floorplan/README.md`) are sent through the hub link, checked completely and then stored.
- A route and settings stored by v0.4 are converted at the first start. Nothing has to be taught again.

## What is new in v0.4

- **Settings at runtime.** Speeds, safety distances, pose-correction options and ToF/motor orientation can be changed while the robot runs and are stored in flash.
- **Manual driving when idle** (from the hub), to put the robot on the homebase or move it between runs.
- **Motor control through the Raspberry Pi**: the wheel speeds are sent on the USB serial port as `D <left> <right> <duration>` lines, and the Robofriend's Pi passes them on to the Teensy (see "Motor output"). The ESP32 has no motor pins.

## What is new in v0.3

1. **Manual override with rejoin.** While the robot drives a route, the numpad keys take over. Afterwards it finds its way back to the path.
2. **Stairs / edge detection.** The ToF sensor measures the floor plane at start-up. Rays that miss the floor stop the robot.
3. **Scan-based pose correction** (removed in v0.7). At each mark the robot swept ±90°, extracted wall lines and compared them on arrival.

> The path file format changed. An older path is ignored at boot; teach the route again.

## Strategy

- **Pose** (x, y, heading) comes from dead reckoning in a frame anchored at the homebase: distance from the wheel encoders, heading from the gyro.
- **Route** is stored as breadcrumbs every 50 mm plus named marks (pose and id), saved in LittleFS.
- **Replay** uses pure-pursuit path following. A mark that lies behind the robot is reached by turning around and following the route in reverse.
- **Heading.** The gyro rate about the vertical is integrated. The vertical comes from the accelerometer, so the MPU6050 may be mounted in any position. While the robot stands still (no encoder ticks, no drive command, for 0.5 s) the heading is held and the gyro bias is re-estimated, so it does not drift on the homebase.
- **ToF floor model.** At boot, RANSAC fits a plane through the 8x8 range points. That gives sensor height and tilt, so every zone can be turned into a point in the robot frame (forward, left, height above floor). It also decides which row order the sensor uses.
- **Obstacles:** points between 30 mm and 400 mm above the floor inside the robot corridor. Stop and wait, resume when clear. In front of a closed door of the map the robot already waits 120 cm away; see "Doors".
- **Drop-offs:** a floor ray that lands more than 45 mm below floor level, or returns no echo where the floor was seen at start-up, is a drop-off. The robot stops while the last visible floor point is still at least 200 mm away.
- **Position correction:** while driving, straight walls in the sensor data are matched to the guide walls of the map and correct the pose; see "Guide walls".

## Wiring

All logic at 3.3 V. Common ground between ESP32, sensors, encoders and the Robofriend (Pi / Teensy).

| Function | ESP32 pin |
|---|---|
| I2C SDA (MPU6050; in the old wiring also the VL53L5CX) | GPIO 21 |
| I2C SCL | GPIO 22 |
| Second I2C bus SDA / SCL (both VL53L5CX, two-sensor wiring) | GPIO 32 / GPIO 33 |
| VL53L5CX LPn forward / right / left | GPIO 25 / GPIO 26 / GPIO 27 |
| VL53L5CX INT forward / right / left (optional) | GPIO 34 / GPIO 35 / GPIO 13 |
| Left encoder A / B | GPIO 19 / GPIO 23 |
| Right encoder A / B | GPIO 18 / GPIO 5 |
| Motors | none: USB serial to the Pi (see "Motor output") |

Pins, wheel size and encoder resolution are in `src/encoders.h`. The two-sensor wiring (supply, cable, how LPn and INT work) is described in `hardware/tof_mount/README.md`; the firmware uses whichever wiring it finds.

Drivetrain (Robofriend):

| | Value |
|---|---|
| Wheel diameter | 172 mm |
| Encoder | optical light barrier, 7 slots, on the motor shaft, gear 1:78 |
| Ticks per wheel turn | 7 slots x 4 edges (A and B, rising and falling) x 78 = **2184**, 0.247 mm per tick (one channel alone: 1092) |
| Wheel base | 340 mm, between the middles of the two tyres (outer width 380 mm). `cal` measures the effective value. |
| Encoder direction | mirrored mounting: the right encoder counts backwards, so `ENC_R_REVERSE` is set in `src/encoders.h` |
| Top speed | about 150 mm/s per wheel at `D 255` (Teensy PWM limit 512 of 1024). Cruise speed 100 mm/s, turn rate at most 0.8 rad/s |

Notes:

- The encoders are open-collector light barriers. The inputs use the ESP32's **internal pull-ups** (about 45 kOhm). If the encoder test shows many `bad` steps or a channel that does not switch cleanly, add 4.7..10 kOhm pull-ups to 3V3.
- **Power the encoders from 3V3**, or make sure their outputs never pull up to 5 V (open collector: fine).
- GPIO 5 is the Lolin32's onboard LED: it blinks with the right encoder's B channel. GPIO 5 is also a strapping pin, but it only sets the SDIO timing, so the sensor level at boot does not matter.
- Hand-guided teaching requires motors that coast at speed 0. If the Teensy brakes them, teach with the keys instead.

### Encoder test

`src/encodertest.cpp` is a small program of its own that only reads the encoders and prints the counts four times a second:

```
pio run -e encodertest -t upload -t monitor
```

Turn each wheel forward by hand: its count must rise, and one full turn should give about 2184. About 1092 means one channel is not counting. `AB=` shows the two pin levels, `bad=` counts impossible steps (missed edges). Key `r` resets the counts. Upload the robot firmware again with `pio run -e lolin32 -t upload`.

### ToF mounting (important for stairs detection)

> **Second sensor:** a second ToF sensor, about 20 cm to the right of the first and looking to the right, both on a new mount off the chest lid at about 40 cm, with the pins at the bottom. Layout study, mount requirements and wiring (gyro and ToF sensors on separate I2C buses, LPn and INT of both sensors) are in `hardware/tof_mount/README.md`. From v0.9.0 the firmware reads and records the side sensor; it does not use it for driving yet.

- Mount the sensor at the front of the robot, at least 60 mm above the floor, **tilted down about 20-25°**. Then the lower rows see the floor between roughly 100 mm and 1 m ahead, and the upper rows see obstacles and walls.
- Keep the ToF centred left/right and set `TOF_OFFSET_X_MM` to its distance in front of the wheel axle.
- A sensor that looks horizontally cannot see stairs.
- **The floor fit follows the mounting.** On the Robofriend the sensor sits on the chest lid, which sits a little differently each time (24° down on one day, 35° on the next). At every start the robot fits the floor plane in the sensor frames, for the four ways the board can be turned (pins on top, at the bottom, left or right: upright or turned by 90°, when its rows run left-right, and both row orders; left/right follows from the turn, from v0.8.7). The fit reports the turn it found as `"pins"`. Which fit is used:
  - **good**: at least 24 floor zones on at least 4 lines, flat (zones at most 12 mm from the plane on average), 380–560 mm high, tilted 10–50° down, at most 4° sideways. It is used and becomes the **reference** (stored in `/floor.bin`), so the next start expects the lid as it is now.
  - **near the reference**: fewer zones (on the homebase only about three lines see the floor, and a few mm of noise tilt such a plane by 4°), but within 25 mm and 2.5° of the reference. Used; the reference stays.
  - otherwise: reported as `fit_rejected` with the reason (`why`: `too_few_lines`, `too_few_floor_zones`, `not_flat`, `leans_sideways`, `height_out_of_range`, `pitch_out_of_range`). If the floor in view fits the plane of the reference, that plane is used (`"floor":"reference"`). If not, **no plane is used**: the robot does not assume an angle. It tries again every 5 s while it stands still (12 times, then every 30 s; events `floor: retry` and `floor: retry_ok`), and refuses to drive by itself until then (`goto` answers `floor_not_fitted`). Manual driving still works, with the obstacle stop of the last reference. Put the robot on free floor with nothing close in front, or run `floorcal`.
  
  The first reference is `TOF_MOUNT_*` in `main.cpp` (468 mm, 35° down, turned), the limits are `FLOOR_*`. The start reports the reference in use (`floor_reference`, `stored` 1 = from an earlier fit).
- Check left/right with a sheet of paper held in front of the robot's right side. `tof` should show it in rows 5–7 with the pins on top (the chest lid), rows 0–2 with the pins at the bottom, columns 0–2 with the pins left, columns 5–7 with the pins right. If it shows up on the other side, set `col0Left` to 0 (it mirrors all four turns). Up to v0.8.6 left/right did not follow the turn: a board turned by 180° saw the world mirrored. See `hardware/tof_mount/README.md`, "Sensor orientation".
- The sensor runs in continuous mode (emitter on for the whole frame), so the floor ahead, seen at a shallow angle, still returns a usable echo.
- The robot cannot see behind itself. Reversing with key 2 is **not** protected against edges.

## Motor output: through the Raspberry Pi (USB)

On the Robofriend the motors hang on a Teensy that is connected to the Raspberry Pi. The ESP32 is plugged into a USB port of the Pi and sends the wheel speeds as text lines on its **USB serial port** (115200 baud), between the console messages:

```
D <leftSpeed> <rightSpeed> <duration>
```

- Speeds are integers from -255 to 255 (0 = stop). `duration` 0 means continuous movement.
- `D 255 255 0` = continuous forward, `D -128 128 0` = spin on the spot (counter-clockwise), `D 0 0 0` = stop.
- Each drive line starts on a line of its own, also when a console message is being printed at that moment.
- On the Pi, `robofriend.py` passes the `D` lines on to the Teensy and prints everything else on its console with the prefix `[pathfollower]`. The module is `src/Pi/python/pathFollowerModule.py`; see `src/Pi/README.md`.
- The Pi finds the port by sending `id`; the robot answers `{"dev":"pathfollower","v":"..."}`.
- Encoders, gyro and distance sensor stay on the ESP32; it is powered from the Pi's USB port. WiFi and the hub link work as before.
- Wheel speed PI control, calibration and route following are the same as with directly driven motors. The calibration measures the speed response per unit sent, so it works through the Teensy as well.

How the lines are sent:

- A changed command goes out at most every 40 ms, because the Teensy listens at 9600 baud. A **stop is sent at once**, at start-up, on STOP / abort, after a failed calibration and before a reboot.
- An unchanged command is repeated as a keep-alive every second (also a stop).
- Sending never blocks. If the serial buffer is full, the line is sent on the next control tick.
- `motors` prints the mode, the last line sent and the number of lines.
- Settings in `main.cpp` (all can be set with `-D` flags): `USB_MOTOR_SWAP_LR` (send the right wheel first), `USB_MOTOR_DURATION_MS`, `USB_MOTOR_MIN_INTERVAL_MS`, `USB_MOTOR_REFRESH_MS`.

Things to know:

- **Safety.** The Pi stops the motors if no drive line arrives for 2.5 s while the wheels are turning for the robot, and when the ESP32 is unplugged.
- **Restart.** Opening the serial port usually restarts the ESP32 (the USB adapter's reset line). So when `robofriend.py` starts, the robot restarts and must stand on the homebase, as after power-on.
- **Duration.** The Teensy counts `duration` in steps of 5 ms, not in ms. Leave `USB_MOTOR_DURATION_MS` at 0 (continuous).
- **Obstacle stop of the Teensy.** The Teensy has its own obstacle stop (IR sensors). If it holds the wheels while the robot wants to drive, the robot sees wheels that do not turn and gives up with `stalled`.
- A wheel that runs the wrong way is fixed with the settings *motorInvL* / *motorInvR*.

## Hub link

The robot has no user interface of its own. It connects to the **Robofriend voice assistant** (`../AIHub/voice_assistant.py`, "the hub") over WiFi, and everything except the serial console happens there.

### Connecting

1. Copy `../common/robofriend_secrets.h.example` to `../common/robofriend_secrets.h` and fill in your WiFi network, the IP address of the computer that runs the assistant, its port (8765) and the token. The S3BoxPTT firmware uses the same file. The firmware does not build without it.
2. Build and upload. The robot joins the WiFi (2.4 GHz) and connects to the hub. It keeps trying every 3 s, so the order in which you start robot and assistant does not matter.
3. Start `voice_assistant.py`. It accepts the robot by default (`--no-robot` switches that off) and prints `[REMOTE] pathfollower connected as robot`.
4. `wifi` on the serial console shows the network, the IP address, the hub address and whether the link is up.

To change the WiFi or the hub address, edit the secrets file and upload the firmware again.

**Security.** A device that knows the token can drive the robot. Without a token (`REMOTE_TOKEN = None` in the assistant, `SERVER_TOKEN ""` in the secrets file), every device in your network can. Set a token if other people use the network.

### What the hub can do

| Function | How |
|---|---|
| Live position | The robot sends its status 10 times a second while it does something, twice a second when idle: state, pose, goal, the map location it stands on, obstacle and edge distances, sensor flags, signal strength, free memory (`mem`: free heap, largest free block, lowest free heap since start, in bytes), whether the sensor recording is on (`rec`), and which map it holds. |
| Events | Every line the robot prints on the console (`goto`, `waiting`, `cliff`, `arrived`, errors, ...) is sent as an event. |
| Route and guide walls | Sent when they change: the map route the robot is driving, otherwise the taught route with its marks or the route being recorded; and (at most once a second) the wall points it matched to guide walls lately. The status tells how many guide walls the map has and how many corrections were made (`gf`). |
| Commands | Any console command (`goto kitchen`, `teach`, `mark`, `cal`, ...). |
| Manual driving | The movement keys. **Dead-man control:** the hub repeats a held key; if the repeats stop (WiFi drop, closed window), the robot stops after 0.7 s. |
| STOP | Always accepted, also while the robot calibrates. Other commands are refused then. |
| Settings | Read and change the values in the table below. The robot limits each value to its range and answers with the values it uses. |
| Map upload | `nav.txt` and `grid.bin` from the floor-plan editor. Each file is checked (size, CRC-32, complete parse) before it replaces the stored one, and only while the robot is idle. |
| Reboot | |

The window for all this is the **Robot tab** of the voice assistant: the robot on the floor plan, driving, map upload, settings and service functions. It can be tried without hardware with `../AIHub/robot_sim.py`; see `../AIHub/Readme.md`, section 4.5. From Python, the link is `robofriend/robot_link.py`.

### Settings (stored in flash)

Settings changed in the Robot tab (*Apply*, the speed slider) take effect at once, also during a drive, and are written to the flash. The robot reads them back and confirms with `settings_saved` (or reports `settings_save_failed`); at every start it reports `settings` with `stored` 1 (from the flash) or 0 (defaults). The hub also keeps the values set there (`AIHub/memory/robot_settings.json`): if the robot comes back with other values, the hub sends them again and the Robot tab says so.

The obstacle stop distance is measured from the sensor; the robot stops when something is nearer than this distance plus 0.4 s at the current speed (120 mm/s: + 48 mm), and goes on when it is 80 mm farther than that.

| Group | Settings |
|---|---|
| Driving | cruise speed, manual speed, manual turn rate, look-ahead, auto-rejoin delay (0 = off) |
| Safety | obstacle stop distance, robot half width, edge detection on/off, edge stop distance |
| Pose correction | correction at the guide walls on/off (`guideOn`, on), assume the exact location on arrival (`snap`; only for maps without guide walls) |
| Hardware | ToF distance in front of the axle, ToF column order, invert left / right motor |

Turning edge detection off removes the stairs protection.

### How it works

- The link runs in **its own task**. It reads the robot state and queues requests (keys, commands, abort, settings). Only the main control loop executes them, so a slow network can never delay the motor control or the obstacle and edge checks.
- The robot is a WebSocket **client** with the role `robot` on the same server as the push-to-talk devices. Messages are JSON; route points, matched wall points and file contents travel in binary frames. The message list is at the top of `../AIHub/robofriend/robot_link.py`.
- Uploaded files are written to a temporary file first and then renamed, so a failed upload never damages the stored map.

## Setup

1. Create `../common/robofriend_secrets.h` (see "Hub link"), then build and upload with PlatformIO (`pio run -t upload`).
2. Open the serial monitor at 115200 baud and type `help`.
3. Edit the constants at the top of `main.cpp`: `WHEEL_DIAMETER_MM`, `TICKS_PER_WHEEL_REV`, `ROBOT_HALF_WIDTH_MM`, `TOF_OFFSET_X_MM`.

### Firmware update over WiFi

Once the robot is on the network, new firmware can be sent without a cable:

```
pio run -e lolin32_ota -t upload                              # finds the robot as pathfollower.local
pio run -e lolin32_ota -t upload --upload-port 172.22.0.139   # if .local names do not resolve
```

- The robot accepts updates only with the password `OTA_PASSWORD` from `../common/robofriend_secrets.h`. Without it, updates over WiFi are off (boot warning `ota_off`). `ota_upload.py` passes the password to the upload, so it is never written into `platformio.ini`.
- The **first** firmware with update support (or one with a new password) must be flashed by USB (`pio run -e lolin32 -t upload`).
- When an update starts, the robot stops and aborts what it is doing (`{"ota":"start"}`, progress in steps of 25 %). It restarts with the new firmware when the update is complete. Map, settings and calibration stay.
- The PC must be on the same network. The robot connects back to the PC for the image, so allow Python through the Windows firewall when asked.

## First start, in this order

1. **`test`**: both wheels forward for 1 s. If a wheel runs backwards, set `MOTOR_L_INVERT` / `MOTOR_R_INVERT`.
2. **`motorcal`** (robot on the floor, 0.5 m free in front and behind, about 100 s): see "Motor speed curves" below.
3. **`cal`** (1.5 m free ahead, 1 m turning room): measures each motor's speed gain and dead band, fixes the encoder direction, detects the yaw sign and the effective wheel base with a gyro-measured turn, and corrects the left/right wheel scale on a straight drive.
4. **`dist`**, then measure the real distance and send **`scale <mm>`**.
5. **`floorcal`** (robot standing on flat floor, floor visible, no walls in the lower rows). It prints sensor height, pitch, roll and the number of floor inliers. The same fit runs automatically at every boot.
6. **`tof`**: sends the 8x8 frame (one line per row: distances in mm and the status of each zone, 5 = valid) and the active floor model (`fitted` or `fallback`, height, pitch, roll, the turn of the board as `pins`). With side sensors, their frames follow (`tof_right_row`, `tof_left_row`, each with a `side_model` line), then `tof_sensors`: which sensors, which bus, frames read, INT edges and whether INT is used. If `floorcal` fails it says why: frames, valid zones, and the floor inliers for each turn of the board.
7. **Left/right**: hold a sheet of paper in front of the robot's right side and look at `tof` (which rows or columns, see "ToF mounting"). The firmware takes left/right from the turn of the board that the floor fit found. If left and right are still swapped, change the setting *ToF distance sensor: left/right as checked on the Robofriend* (`col0Left`). Walls of a sensor recording that look mirrored or smeared on the plan mean the same.

### Motor speed curves (`motorcal`)

The Robofriend's two motors respond very differently to the same PWM (the right one is almost at full speed at 20 % duty, the left one rises slowly). The Teensy therefore keeps a **speed curve per wheel and direction** (4 tables; forward and backward differ by up to 5 %): a table of 8 PWM duties at the drive speeds 0, 36, 73, 109, 146, 182, 219, 255, stored in its EEPROM. Every drive command goes through it, also from the tablet, the web page and voice driving, so both wheels turn equally fast and the speed is proportional to the command.

`motorcal` measures and sets these tables:

1. **Sweep:** it switches the Teensy to its default tables (`C X`) and drives both wheels at 13 levels from 5 to 255, each level forward and then backward (the robot stays about in place), measuring the tick rate of each wheel.
2. **First tables:** for each wheel and direction it builds the curve PWM duty -> speed and picks the duties that give `top * speed / 255` at the 8 table speeds. `top` is the top speed of the slowest wheel and direction.
3. **Two correction passes:** it drives each table speed forward and back with the new tables, measures, and moves each duty by the remaining speed error. This matters for the right motor, whose curve bends strongly between the measured levels.
4. It sends the tables (`C L|R|l|r <point> <duty>`, 32 lines; lower case = backward) and `C S` (save in the EEPROM), and sets the speed controller's feed-forward to the new, linear response. Run `cal` afterwards.

Printed: each sweep level (`left_fwd`, `left_back`, ...), each checked table speed with its target, the worst error of each pass, and at the end the four tables. Expect a few percent from speed 50 up. Below about 36 the right motor is too steep for the PWM resolution (one duty step changes its speed by ~20 %); the robot's own speed control corrects that while it drives. Notes:

- Do it **on the floor**: in the air the motors have no load and the curves differ a lot.
- The Teensy's IR obstacle stop holds all forward speeds at 0 while one of its IR sensors is above its threshold (the Pi prints `IRSensors=left/middle/right` every few seconds; defaults 220/450/220). Keep the area in front of the robot free. If the robot can drive backward but not forward, `motorcal` stops with `no_forward_motion_teensy_ir_obstacle_stop` and `cal` with `wheels_not_turning_forward_teensy_ir_obstacle_stop`; nothing is stored.
- `!` aborts; the Teensy then goes back to the tables in its EEPROM (`C E`).
- The Pi passes the `C` lines on (`pathFollowerModule.py`); the Teensy needs the firmware with the speed curves (`src/Teensy`).

## Driving by the map

1. Draw the homebase, the locations and the paths in the navigation editor and export them (`floorplan/README.md`).
2. Upload the map in the Robot tab of the voice assistant (*Upload map to robot*). The robot checks the files and stores them in flash; they survive a restart.
3. Put the robot on the homebase, facing the direction drawn in the editor, and switch it on. After power-up it assumes that it stands there.
4. `goto kitchen`, or click the location in the Robot tab.

How a route is made:

- The robot looks for the point of the paths **nearest to where it stands** (at most 0.8 m away, `NAV_SNAP_MM`). From there it follows that path to whichever end gives the shorter way, and then the shortest chain of paths to the goal (Dijkstra). So it does not matter whether it stands on a location or was stopped halfway.
- The route is turned into breadcrumbs 50 mm apart and driven by the same follower as a taught route: it waits for obstacles, stops at edges, and can be steered away from and back to the path.
- Farther than 0.8 m from every path the robot refuses (`not_near_a_path`). Drive it onto a path by hand, or tell it where it stands.
- On arrival the robot turns to the heading of the location, if one was drawn. A location without a heading is left as the robot arrives.

**Where am I?** `at kitchen` sets the position to that location. The heading comes from the location; if it has none, the robot keeps the heading it believes in. `at kitchen @90` also sets the heading (degrees, counter-clockwise, 0 = the direction the robot faces on the homebase). Use this after you carried the robot. The Robot tab has a dialog for it with arrows as on the map.

**Map and taught route together.** A name is first looked up in the map, then in the taught route. Both use the same frame (the homebase), so they can be mixed; after a map route the robot rejoins the taught route at its nearest point.

**The frame is only as good as the homebase.** The map coordinates assume that the robot really starts where the homebase was drawn, facing that way. An error of 2 degrees there is 35 cm after 10 m. The guide walls (below) correct the position wherever the robot sees one; between them the usual odometry drift remains.

## Teaching a route

A taught route needs no floor plan: you drive the way once and mark the locations.

1. Put the robot on the homebase and type `teach`. The pose is reset to (0, 0, 0), and the `home` mark is created.
2. Move the robot by hand or with single keypresses (no Enter needed):

   | Key | Action |
   |---|---|
   | 8 / 2 | forward / backward |
   | 4 / 6 | spin left / right |
   | 7 / 9 | arc left / right |
   | 5 or space | stop |

   Prefer arcs over spinning on the spot at corners; a spin does not change the stored positions.
3. At each location: `mark kitchen`. The robot stops and stores the location (`mark_set`).
4. `save`.

`retrain` adds another run that is averaged into the stored path. Place the **same number of marks in the same order**; names are filled in automatically.

The guide walls work on a taught route as well, if a map with guide walls is loaded: both use the homebase frame.

## Driving to locations

- `goto kitchen` or `goto 2`. The robot assumes it starts at the homebase after power-up. A map route starts wherever the robot stands near a path; on a **taught** route, use `at <mark>` after an interrupted trip.
- Events appear as JSON lines: `goto`, `waiting`, `resumed`, `override`, `rejoin`, `back_on_path`, `cliff`, `guide_found`, `arrived`, `aborted`.
- `!` stops everything immediately.

### Steering away and rejoining

- While the robot drives (or waits), press a drive key (**8 2 4 6 7 9**). The autopilot hands over and you steer.
- After you stop with **5** or space, the robot rejoins the path automatically after 3 s (`OVERRIDE_RESUME_MS`). Press **0** (or type `resume`) to rejoin at once.
- If you pause with 5 or space before ever driving, it stays paused until you press 0.
- Rejoining picks the nearest path point within 0.5 m behind and 4 m ahead of the last progress, turns towards it and drives there. If the nearest point is farther than 2 m, the robot aborts with `cannot_rejoin_too_far`.
- The robot can only steer around things you can see. Obstacle and edge protection stay active during manual driving (forward only).

### Stairs and edges

- When a drop-off is detected while driving a route, the robot **stops** (`cliff`), enters manual mode, and does not move on its own. Back away or steer around with the keys, then press 0 to continue.
- In teach mode and in manual mode, forward motion into an edge is blocked (`teach_blocked` / `override_blocked`).
- A step *up* or a low object is treated as an obstacle (the robot waits), a step *down* as a drop-off.

## Guide walls: correcting the position while driving

Dead reckoning drifts (roughly 1-3 % of the distance, plus a heading error that grows with every turn). Walls do not. But the distance sensor also sees chairs, table legs, bins and people, and a correction against those would make things worse. So the robot only uses **guide walls**: wall faces (and fixed furniture with a flat face) that you marked in the floor plan as known and stable. The firmware code is in `src/guide_fix.h`; the same algorithm, with the same constants, can be replayed on recordings in the navigation editor (*Test with recordings*, see below), which uses `floorplan/guide_replay.py`.

**What the robot does** while it drives (route, turning, manual driving), every third of a second:

1. It keeps the sensor points at wall height (10 to 60 cm above the floor, up to 2.5 m away) of the last 0.6 m of driving. Over that distance the odometry is good, so a wall keeps its shape. Table tops and the floor are outside the height band.
2. It searches straight lines in them (RANSAC: at least 12 points and 0.4 m long, no gap over 25 cm, at most 4 lines). Chair legs and bins rarely form such lines.
3. Each line is matched to a guide wall: almost parallel, seen from the room side, lying along the wall, and near where the wall should be. Before the distance is measured the line is turned about the robot until it is parallel, so a heading error is not taken for a shift. The allowed distance starts at 15 cm right after a correction and grows by 4 cm per metre driven without one (at most 60 cm), because the odometry drifts meanwhile. A line without a guide wall, or with two possible ones, is dropped.
4. The matched lines give a least-squares correction of x, y and heading about the robot. Half of it is applied, at most 4 cm and 1.5° per step while it keeps seeing walls (more after a long stretch without any). Two opposite walls never fit the plan exactly; the position along them is left alone unless a crossing surface is seen. It is applied by moving the pose, so the route is followed from the corrected position.
5. **The heading is corrected carefully** (from v0.8.6). The gyro heading stays good for minutes; the angle of a short line does not (3 cm of noise on a 0.4 m line is already 4°). A line turns the pose only if it is at least 0.8 m long, the robot turned less than 5° while its points were collected (while turning, a small time offset between sensor frame and heading bends the line), and the robot has driven 0.6 m since the last heading correction (so the same points do not turn it again and again). All other lines correct only the distance to their wall, as a door does. Before, a 0.4 m piece of wall seen while turning at a waypoint turned the pose by 3°; the robot then drove 4 m beside a wall it believed parallel and missed the next waypoint (recording of 2026-12-16). In the replay of the real recordings this rule puts the walls closer to the plan than the old one did.

**What one wall can and cannot do.** A wall beside the robot fixes the distance to that wall, and the heading if enough of it is seen (step 5); it cannot tell how far along the wall the robot is. That comes from crossing surfaces: corners, door jambs, a wall ahead. The sensor looks forward with a 45° field of view, so a wall 1 m to the side only comes into view about 2.4 m ahead. In open rooms there may be no guide wall in view for 10 m and more; there the odometry alone carries the position.

**What the simulation shows** (`floorplan/guide_replay_test.py`; drives of about 55 m through the plan with chair legs, bins and a moved sideboard, odometry drifting 1.5 to 2.5 m): the mean position error drops from 0.8 to 0.9 m to about 0.12 m, the heading error at the end from 6 to 13° to 0.3 to 2.5°. Up to 1.5 m after a correction the error across the way is about 3 cm, along the way 4 to 9 cm.

**Settings and commands.** *Correct the position at the guide walls while driving* (`guideOn`, on) switches it; without `GUIDE` lines in the map it does nothing. `guide` prints the counters: checks, corrections, lines seen, lines without a guide wall, ambiguous lines, rejected fits, the distance since the last correction and the longest computing time of one check (`max_us`; it runs in the main loop and should stay well below 20 ms). `at <location>` and `teach` start over: the points seen before belong to the old position. The Robot tab draws the guide walls (teal) and the wall points the robot matched to them lately.

**What to watch on the robot.** Drive along a corridor with `guide` before and after: `fixes` should grow, `ambiguous` and `bad_fit` stay small. Many `no_surface` lines near a guide wall mean the wall is not where the plan says (or the homebase is off): check it with a sensor recording (navigation editor, *Recordings*). If the robot jumps sideways near a wall, switch that guide wall off.

### Doors

Doors are normally closed, and then they are good guide surfaces: a door straight ahead corrects the position **along** the way, which walls beside the robot cannot do. They come from the floor plan (`DOOR` lines in `nav.txt`, needs firmware v0.8), and the robot treats them differently from walls:

- **Closed:** both faces are used like guide walls, but because a door may be **ajar**, they correct only the position, never the heading, and the limits are tighter: at most 3° off and 30 cm away, also after a long stretch without a correction. A door that is ajar by 5° or more is ignored; below about 3° it shifts the position by 2 to 3 cm at most. After a correction by a door alone, the allowed distance to the walls stays as wide as it was: a door ahead does not tell how far the robot is off to the side.
- **Open:** nothing is seen at its place, so nothing is corrected, and the robot drives through. A door is never an obstacle for the planning of paths.
- **Waiting.** When the route leads through a door and something is measured there, the robot stops at the door's **stop distance** (default 120 cm, measured from the sensor) instead of the normal obstacle distance, and reports `{"event":"waiting","reason":"door","door":<number>}`. That keeps it out of the way of a door that swings towards it. It goes on by itself when the way is clear. The measured distance decides, so the stop also works when the position is off along the way; if the robot believes it is nearer to the door than it is, it stops up to 10 cm later at an error of 25 cm. From about 40 cm on the normal obstacle distance may be all that is left.
- If a route turns towards a door from less than the stop distance (a location right beside it), the robot waits where it is when it faces the door.
- **Glass doors** are not seen by the sensor: neither as a guide nor as an obstacle. Switch them off in the editor and do not let the robot drive towards them while they are closed.
- The sensor looks forward only. The robot does not notice a door that closes **on it from the side** while it drives through.

**Asking for help.** When the robot waits in front of a closed door, the AI hub asks somebody to open it, by speech (`../AIHub/Readme.md`, "Closed doors"). The robot uses the *Spoken name* of the door set in the editor, else the name of the room behind it.

The name of a **door opener** can be stored with a door (a device in the hub's `skills.yaml`). When the robot waits in front of this door, the hub sends it the command `open`, and again while the robot drives through (`../AIHub/Readme.md`, "Doors with an opener").

## Marking the guide walls

Everything happens in the **navigation editor**; no command-line options are needed:

```bash
cd floorplan
python3 nav_editor.py
```

(or *Open editor* in the Robot tab of the AI hub, page *Drive*). The guide walls are kept in `floorplan/guides.json` (map frame, metres) and saved together with the project (*File, Save*, Ctrl+S). *Export for robot* copies the switched-on ones into `nav.txt`, and the map upload brings them to the robot.

1. **After changing the floor plan in Inkscape**, just start the editor (or switch back to it, if it is open). It sees that `floorplan.svg` has changed and offers to make the map again (`generate_map.py`, about 10 seconds; also *File, Make the map again from floorplan.svg*). Then it suggests the guide walls again and **keeps your choices**: a face that is still in the plan (even moved by a few centimetres) stays on or off as you set it, guide walls you drew yourself are kept, new faces are marked *NEW* in the list and in violet on the map, and the status line says how many faces are new or gone. On the very first start it makes the suggestion from scratch.

2. **Look at the suggestion.** On the map (toolbar button *Guide walls*), **teal** lines are switched on, with an arrow to the room side and their number; **orange dashed** lines are switched off (faces of furniture); **grey dashed** lines are walls hidden behind drawn furniture. Zoom in to see the arrows and numbers of the switched-off ones too. Every straight wall face of at least 0.4 m that faces a drivable room is suggested and switched on, also the short sections beside doors. The list *Guide walls* on the right shows the switched-on ones first, with their length and room; clicking an entry shows it on the map. *View, Guide walls: also the switched-off ones* hides the orange and grey ones.

3. **Switch guide walls on or off**: double-click the line on the map or the entry in the list, press Space, or right-click it. Undo (Ctrl+Z) works.
   - Switch **off** walls that are glass or have glass parts at 10 to 60 cm, walls with radiators, shelves, boxes or pictures standing out, walls that are usually hidden behind things not in the plan (sofas, plants, stacked chairs), and walls the plan does not show where they really are.
   - Switch **on** fixed furniture whose face reaches down into the band of 10 to 60 cm above the floor: kitchen plinths, built-in cabinets, a counter with a closed front. Tables and chairs never: the sensor sees legs.
   - Two guide walls closer than 10 cm side by side (both faces of a thin wall, a plinth just in front of a wall) make a line ambiguous; keep one.
   - At most 64 can be switched on (`NAV_MAX_GUIDES`, `src/nav_limits.h`); the counter under the list and the *Check* box show how many are.

   **Doors** (brown, `D0`, `D1`, ... at the top of the list) are found in the plan by their swing arc and are switched on. Switch them on or off like walls; switch off glass doors and doors that always stand open. Right-click a door for its *Stop distance*, *Spoken name* (used when the robot asks somebody to open it) and *Door opener*. The selected door shows dashed lines where the robot waits on both sides. These settings are kept when the floor plan changes. Doors the plan does not show with an arc and an open leaf (sliding doors) are not found; add the two shapes to the plan.

4. **Draw a guide wall yourself** where the plan has none (a plinth under a worktop, a cabinet that is not drawn as one face): tool *Draw guide wall* (G), zoom in, press on one end of the **visible face** (the face the robot sees at 10 to 60 cm, for a kitchen run the plinth, not the worktop edge) and drag to the other end. The arrow points to the side with more drivable floor; if it points into the wall, right-click the line and choose *Flip the room side*. Make it at least 0.5 m long; the robot needs 0.4 m of it in view. To **move the ends** of any guide wall, click it and drag one of its round end points. Near the wall's own line the end slides along it; farther away it moves freely. A suggested wall moved this way is kept when the floor plan changes, like a drawn one; if you delete it, the next suggestion brings the original back. Drawn guide walls can be deleted (Del); suggested ones can only be switched off, because the next suggestion would bring them back.

5. **Check with real drives (recommended).** Record a few drives along corridors and walls (Robot tab, *Service*, *Start recording*); the hub saves them in `floorplan/recordings/`.
   - The toolbar button *Recordings* lays what the sensor saw over the plan: red = seen at wall height, orange = low objects, magenta = something the plan does not show, blue = the sensor looked through something drawn, grey = the way of the robot. A guide wall should have a red line right on it. Red lines beside a wall mean the plan (or the homebase) is off there.
   - *Test with recordings* (under the list) replays the recordings with the guide walls switched on now, as the robot would. The map then shows the measured way (grey dashed), the corrected way (black) and the sensor points matched to a guide wall (cyan); a message lists per recording how often the position was corrected, the longest stretch without a guide wall, and how far the wall points lie from the guide walls without and with the correction (no ground truth needed: a better position puts the walls where they are drawn). Switch off a guide wall that pulls the track away from where the robot really drove; switch on more walls, or draw some, where the stretches without a guide wall are long. *View, Clear the test result* removes it.
   - Only recordings made with the map that is on the robot now are used: if the homebase was moved since, they no longer fit. *View, Recordings: also those made with another map* takes them anyway.

6. **Export and upload.** *Export for robot* (Ctrl+E) saves the guide walls and writes `nav.txt` with one `GUIDE` line per switched-on guide wall and one `DOOR` line per door, converted to the homebase frame; the export message says how many. Then *Upload map to robot* in the Robot tab (page *Drive*); the robot reports `Map loaded: ... guide walls`.

After a change of the guide walls, export and upload again. Moving or renaming locations does not affect them.

The scripts behind these steps can still be run on their own (`floorplan/guide_replay.py` prints the replay in more detail and writes `map/guide_replay.png`; `floorplan/scan_overlay.py` writes the overlay for Inkscape), see `floorplan/README.md`.

## Sensor recording

To judge what the distance sensor can contribute to the position while the robot drives, its data can be recorded during a normal drive.

- `tofrec on` / `tofrec off` (or *Start recording* in the Robot tab, page *Service*). The recording also ends when the hub connection is lost.
- While it is on, the robot sends one binary frame per sensor frame to the hub: 15 per second, 478 bytes each (about 7 KB per second). Driving is not affected. With side sensors their frames come as well, tagged `TOFS` (right, `"k":"right"` in the file; `"side"` in files of v0.9.0) and `TOFL` (left, `"k":"left"`); their points are drawn on the map, the replay of the guide correction leaves them out.
- A frame holds the time, the pose (x, y, heading at the time of the frame), the state, and for each of the 64 zones the status and the measured point in the robot frame: x forward from the axle centre, y to the left, z above the floor, in mm. The floor fit and the sensor offset are already applied, so these are the same points the obstacle and wall detection use.
- At the end of each frame is the uncorrected odometry (wheels and gyro only). *Test with recordings* replays the drive from it, so it does not matter whether the correction was on during the recording.
- The recordings are also the basis for correcting the floor plan: the navigation editor (*Recordings*) and `floorplan/scan_overlay.py` lay them over the drawing (`floorplan/README.md`, "Correcting the plan with the robot's sensor").
- The navigation editor replays them with the position correction at the guide walls (*Test with recordings*, see "Marking the guide walls", step 5).
- The hub writes the frames to `floorplan/recordings/tof_<date>_<time>.jsonl` and draws them on the floor plan; see `../AIHub/Readme.md`, section 4.5. The exact layout of the frame and the file is described in `../AIHub/robofriend/robot_recording.py`.
- The status message shows `"rec":1` while the recording is on.

## Commands

| Command | Description |
|---|---|
| `help`, `status`, `list`, `tof`, `imu`, `wifi`, `motors` | information (`imu`: up direction in the gyro frame, gyro bias, current yaw rate, heading, standing still) |
| `test`, `motorcal`, `cal`, `dist`, `scale <mm>` | motor test, motor speed curves (stored on the Teensy) and calibration |
| `floorcal` | ToF floor plane fit |
| `tofrec on` / `off` | send every distance sensor frame to the hub (sensor recording) |
| `teach`, `retrain`, `mark [name]`, `save`, `cancel` | training |
| `goto <name or id>`, `resume` | drive to a location of the map or of the taught route; rejoin after manual driving |
| `at <name or id> [@deg]` | the robot stands on this location (optional heading) |
| `confirm` | the position restored after a reset is right |
| `guide` | counters of the position correction at the guide walls |
| `clear` | delete the taught route |
| `!` | emergency stop |

## Finding out why the robot stopped

Every stop in front of something is an event in the robot log (`../AIHub/logs/robot_YYYYMMDD.jsonl`): `waiting` while driving to a location, `manual_blocked`, `override_blocked`, `teach_blocked` while driving by hand. From v0.8.5 on it says what the sensor saw: `tof_mm` the distance of the nearest obstacle, `z_mm` its height above the floor, `y_mm` its side offset (+ = left), `zone` its sensor zone, `zones` how many zones saw an obstacle, `thr_mm` the stop distance in use, `v` the speed, `fl` whether the floor plane was fitted. `tof_stale` stops (the sensor sent no frame for 0.6 s) carry `age_ms`. Right after such a stop the hub asks for the sensor frame (`tof`), which goes into the log as well.

`python robot_stops.py` (in `AIHub`) lists all stops of the logs and groups similar ones (reason, floor fitted, height, side, distance); `--frames` adds the sensor frames. Many stops at the same short distance, low above the floor and without a floor fit are usually the floor itself.

## Finding out why the robot restarted

The robot explains every start with events, and the assistant writes them to its robot log, `../AIHub/logs/robot_YYYYMMDD.jsonl` (also without a sensor recording):

| Event | Contents |
|---|---|
| `reset` | Reset reason: `crash`, `task_watchdog` / `interrupt_watchdog` (the firmware was stuck), `brownout` (supply voltage too low), `software` (update, restart command), `power_on` (also the reset button and the USB adapter: the Pi opened the port). |
| `before_reset` | The last state before the reset: running time, position, memory, free stacks, failed memory requests, and how long the link and the sensor task had been silent. Not available after `power_on`. |
| `pose_restored` | `known` 1: the robot took over the position from before the reset; `moving` 1: it was driving then. `known` 0: position lost. |
| `crash` | The crash stored in flash: task, cause and call stack. `fresh` 0 = it belongs to an earlier start. |

The log also holds the complete status once a second while the robot drives: free memory (`mem`) and `diag` with the free stack in bytes of the main loop, the link and the sensor task (`stk`), failed memory requests and the size of the last one (`af`, `as`), the longest pause of the main loop in ms (`loop`), lost hub connections (`wsd`), missed encoder steps (`bad`) and the longest transfer of a distance sensor frame in µs (`tofus`; 0 = no frame since the last status).

For the position correction, the status has `gf`: corrections so far (`n`), distance since the last one (`blind`), the length of all corrections added up in mm (`sum`) and rejected fits (`bad`). If `sum` grows much faster than the odometry can drift (a few cm per metre), corrections work against each other. Every correction over 3 cm is logged as `guide_step`: the position, the step (`dx`, `dy`, `dth_deg`), the distance without a correction before it (`blind_mm`), and in `walls` the number of each wall used (counted from 0, as in `nav.txt`: the GUIDE lines, then the DOOR lines) with its distance from the seen line in mm.

### After a reset on the way

The position is written to a memory that keeps its contents as long as the supply does not fail completely. After a brownout, crash or watchdog reset the robot takes it over and waits (status `pu` 1). Look at the map: if the robot really stands there, confirm it; otherwise set the position. If it was driving, it may have rolled on until the Pi stopped the motors (up to 2.5 s). You can also drive it by hand first. If the stored position is gone (`pu` 2), it must be set. After power-on, an update or a restart command the robot starts on the homebase as before.

`python decode_crash.py` translates the crashes in the newest log into source lines. It needs the ELF file of exactly the build that crashed; every build puts a copy into `crash_elf/` (not in git, the last 12 are kept).

## Tuning

The speeds, safety distances, the guide wall switch and orientation flags listed under "Hub link" can be changed at runtime through the hub; their values in `main.cpp` (`DEF_*`) are only the factory defaults.

| Constant | Effect |
|---|---|
| `WHEEL_KP`, `WHEEL_KI` | wheel speed PI gains |
| `V_CRUISE_MM_S`, `V_MIN_MM_S`, `LOOKAHEAD_*` | speed and path-following tightness |
| `OBST_STOP_MM`, `OBST_MIN_Z_MM`, `OBST_MAX_Z_MM` | obstacle distance and height band |
| `CLIFF_DROP_MM`, `CLIFF_STOP_MM`, `CLIFF_MIN_ZONES` | edge detection sensitivity |
| `OVERRIDE_RESUME_MS`, `REJOIN_*`, `FOLLOW_MAX_DEVIATION_MM` | manual override and rejoin |
| `GF_Z_MIN_MM`, `GF_Z_MAX_MM`, `GF_DEF_RANGE_MM` (`src/guide_fix.h`) | height band and range of the wall points |
| `GF_LINE_*`, `GF_WINDOW_MM` | line extraction: tolerance, minimum points and length, largest gap; driving distance of the point window |
| `GF_MATCH_ANGLE_DEG`, `GF_GATE_MM`, `GF_GATE_GROWTH`, `GF_GATE_MAX_MM`, `GF_AMBIGUOUS_MM` | matching a line to a guide wall |
| `GF_GAIN`, `GF_MAX_STEP_MM`, `GF_MAX_STEP_DEG`, `GF_FIT_MAX_RMS_MM` | how much of a correction is applied per step, and when a fit is rejected |
| `GF_PRIOR_XY`, `GF_PRIOR_TH` | how firmly the position and heading stay where the walls say little about them |
| `GF_HEADING_MIN_LEN_MM`, `GF_TURN_MAX_DEG`, `GF_HEADING_EVERY_MM` | when a line may correct the heading: its length, how much the robot turned meanwhile, distance since the last heading correction |
| `DEF_GUIDE_ON`, `GUIDE_FOUND_MM` (`src/main.cpp`) | default of the switch; distance without correction after which `guide_found` is reported |

Change a `GF_*` constant in `src/guide_fix.h` and the matching one at the top of `floorplan/guide_replay.py` together, so the offline replay keeps showing what the robot does.

## Limitations

- **Edge detection needs a downward-tilted sensor.** Edges closer than the steepest floor ray (about 100 mm ahead) are not visible. The robot reacts at 200 mm, which leaves a margin. Very dark or glossy floors can give no echo and may cause false drop-off alarms; the check needs at least 2 zones and only counts zones that saw the floor at start-up.
- **Thin obstacles** (chair legs, cables) can slip between the 8x8 zones. Glass and mirrors are not seen.
- **The correction needs guide walls in view.** In open rooms, or where furniture hides the walls, nothing is corrected and the odometry drifts as before. A side wall does not correct the position along it. A wrongly drawn or wrongly marked guide wall pulls the robot off; the gate, the ambiguity check and the fit check catch most of that, not all.
- **Not tried on the real robot yet.** Whether the real sensor gives clean enough wall lines at flat angles and 2 to 2.5 m is what recordings and `guide` will show.
- **No absolute reference beyond the plan.** The pose is relative to the homebase; the guide walls only help if the homebase and the plan are right.
- **IMU gaps (old wiring only):** reading a ToF frame blocks the I2C bus for about 25 ms. With the two-sensor wiring (v0.9.0) the ToF sensors have their own bus and task, and the gyro is no longer held up.
- **The wheel base and the gyro scale** are calibrated against each other. Gyro scale error (a few percent) is not corrected.

## Host tests

`algotest.cpp`, `linktest.cpp` and `test_stubs/` run parts of the firmware on a PC with stubs for the hardware and WiFi libraries. They need the ArduinoJson headers, which PlatformIO downloads when the firmware is built once (or with `pio pkg install`):

```
J="-I .pio/libdeps/lolin32/ArduinoJson/src"
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ algotest.cpp -o algotest && ./algotest
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ linktest.cpp -o linktest && ./linktest
```

- **`algotest`** checks the floor fit (height, pitch, row order), obstacle and drop-off detection (flat floor, obstacle at 300 mm, edge at 450 mm, deep drop without echo, edge at 150 mm), and the position correction at the guide walls (`src/guide_fix.h`): a map with `GUIDE` lines is read, a side wall corrects a 120 mm / 3° error across the way and the heading but not along it, a wall ahead then corrects along the way, and clutter, a table top and a wall seen from its back give no correction.
- **`linktest`** plays the hub: it checks the hello message (role, token, limits), status rate and content, events, route frames and the matched wall points (at most once a second), that keys, commands and STOP are only queued by the link task and executed by the main loop, the dead-man stop, that commands are refused while calibrating, settings limits, the file upload (pieces, CRC, invalid and cut-off maps, wrong size, upload while driving, timeout, failed write), reconnecting, and the conversion of `settings.bin` and `path.bin` written by v0.4 and v0.6. It also **drives over the map** with a simple model of the robot (it moves as commanded, nothing in the way): route and arrival, the final turn, STOP halfway and a new goal from there, refusing far from the paths, `at` with and without a heading, the fallback to the taught route, a map with guide walls (status, arrival without snapping, `guide`, `at` forgets the old points, `GUIDE` lines refused in a version 1 file), and location names that need escaping. With a folder as argument it writes every message the robot sent to `messages.jsonl`; a second argument is an exported `grid.bin` to upload: `./linktest /tmp floorplan/nav/grid.bin`. It also checks that the guide correction is on by default and in settings converted from v0.6, and the sensor recording frames (`tofrec`).
- **`usbmotortest`** checks the drive lines written to the USB serial port: field order (left, then right), each on a line of its own, value limits, motor inversion, the 40 ms rate limit with an immediate stop, keep-alives, no blocking on a full buffer, the path from the wheel controller, and the traffic (about 300 bytes for a command that changes 50 times a second). Run it with and without a duration:

```
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ usbmotortest.cpp -o usbmotortest && ./usbmotortest
g++ -std=gnu++17 -O1 -DUSB_MOTOR_DURATION_MS=500 -I test_stubs -I src $J -x c++ usbmotortest.cpp -o usbmotortest500 && ./usbmotortest500
```

- **`navtest`** checks `src/nav_map.h`, the loader and router for the navigation graph drawn with the floor-plan editor (see `floorplan/README.md`, "Navigation editor"), including routes that start somewhere on a path and `GUIDE` lines (version 2, limits, normals). Give it an export folder to test real files as well (it also checks the length and normal of every exported guide wall):

```
g++ -std=gnu++17 -O1 -Wall -I src navtest.cpp -o navtest && ./navtest floorplan/nav
```
