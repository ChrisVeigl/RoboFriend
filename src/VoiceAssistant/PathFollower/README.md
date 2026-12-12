# Indoor Navigation Robot (ESP32) v0.6.1

A 2-wheel differential-drive robot that drives to named locations, either over the paths of a floor-plan map or along a route it was taught by driving it once. It waits when something blocks the way, stops before stairs and platform edges, can be steered away from the path by hand, and can correct its pose at each location using wall features seen by the ToF sensor (off by default).

**Sensors:** wheel encoders, MPU6050 (gyro heading), VL53L5CX (8x8 ToF).
**Board:** ESP32 Lolin32 v1.0.0 (4 MB flash).

> Status: the firmware builds with PlatformIO. The ToF algorithms, the hub link (messages, key / command / abort hand-over, settings, file upload, conversion of older stored files), driving over the map (with a simple model of the robot's motion) and the map router pass the host tests `algotest.cpp`, `linktest.cpp` and `navtest.cpp`. The link and the Robot tab of the voice assistant were run with a simulated robot. The firmware now runs on the Robofriend (motors through the Raspberry Pi and the Teensy): encoders, motor speed tables (`motorcal`), the floor fit of the turned ToF sensor, the gyro heading, firmware updates over WiFi and the hub link were checked on the robot. Driving over the map on the robot is still being tuned; expect to adjust the constants at the top of `src/main.cpp`.

## What is new in v0.6.1

- **Wall sweeps are off by default.** The sweeps for the scan-based pose correction take about 12 seconds per arrival and need clean walls, which a furnished room rarely offers. They can be switched on again in the settings (*Learn the walls at new locations*, *Correct the position on arrival*). Settings stored by v0.6.0 are kept, with the two sweeps switched off once.
- **Sensor recording.** `tofrec on` sends every frame of the distance sensor to the hub, which stores it and draws the points on the floor plan. This is to see what the sensor delivers along walls and through doors, as a basis for a pose correction while driving. See "Sensor recording".

## What is new in v0.6

- **Driving by the map.** `goto kitchen` finds the shortest way over the paths drawn in the floor-plan editor. No teaching is needed. See "Driving by the map".
- **Start anywhere near a path.** The route starts at the point of the paths nearest to the robot, so a robot that was stopped on the way can be sent somewhere else at once.
- **Wall scans for map locations.** The first time the robot arrives at a location it stores the walls it sees there; on later arrivals it corrects its position with them. The scans are kept in `/navscan.bin`. Off by default since v0.6.1.
- **`at <location> @<degrees>`** tells the robot where it stands and which way it faces. `navscan` stores the walls again, `navscan clear` forgets them.
- The **Robot tab** of the voice assistant shows the robot on the floor plan and does all of this with the mouse, and the assistant drives the robot **by voice** ("go to the kitchen", "come back home", "stop", "where are you?"). See `../AIHub/Readme.md`, section 4.5.
- A taught route still works. It is used for names the map does not know, and when no map is loaded.

## What is new in v0.5

- **Hub link instead of the web interface.** The robot joins your WiFi and connects to the Robofriend voice assistant (`../AIHub`), like the push-to-talk devices do. It reports its position, events, route and scans there and takes commands, keys, settings and the navigation files. The built-in web page, the access point and the captive portal are gone. See "Hub link" below.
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
3. **Scan-based pose correction.** At each mark the robot sweeps ±90°, extracts wall lines with RANSAC, and stores them. On arrival it compares the live lines with the stored ones and corrects x, y and heading.

> The path file format changed. An older path is ignored at boot; teach the route again.

## Strategy

- **Pose** (x, y, heading) comes from dead reckoning in a frame anchored at the homebase: distance from the wheel encoders, heading from the gyro.
- **Route** is stored as breadcrumbs every 50 mm plus named marks (pose and id), saved in LittleFS.
- **Replay** uses pure-pursuit path following. A mark that lies behind the robot is reached by turning around and following the route in reverse.
- **Heading.** The gyro rate about the vertical is integrated. The vertical comes from the accelerometer, so the MPU6050 may be mounted in any position. While the robot stands still (no encoder ticks, no drive command, for 0.5 s) the heading is held and the gyro bias is re-estimated, so it does not drift on the homebase.
- **ToF floor model.** At boot, RANSAC fits a plane through the 8x8 range points. That gives sensor height and tilt, so every zone can be turned into a point in the robot frame (forward, left, height above floor). It also decides which row order the sensor uses.
- **Obstacles:** points between 30 mm and 400 mm above the floor inside the robot corridor. Stop and wait, resume when clear.
- **Drop-offs:** a floor ray that lands more than 45 mm below floor level, or returns no echo where the floor was seen at start-up, is a drop-off. The robot stops while the last visible floor point is still at least 200 mm away.
- **Scan correction:** see below.

## Wiring

All logic at 3.3 V. Common ground between ESP32, sensors, encoders and the Robofriend (Pi / Teensy).

| Function | ESP32 pin |
|---|---|
| I2C SDA (MPU6050 + VL53L5CX) | GPIO 21 |
| I2C SCL | GPIO 22 |
| VL53L5CX LPn | GPIO 25 |
| Left encoder A / B | GPIO 19 / GPIO 23 |
| Right encoder A / B | GPIO 18 / GPIO 5 |
| Motors | none: USB serial to the Pi (see "Motor output") |

Pins, wheel size and encoder resolution are in `src/encoders.h`.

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

- Mount the sensor at the front of the robot, at least 60 mm above the floor, **tilted down about 20-25°**. Then the lower rows see the floor between roughly 100 mm and 1 m ahead, and the upper rows see obstacles and walls.
- Keep the ToF centred left/right and set `TOF_OFFSET_X_MM` to its distance in front of the wheel axle.
- A sensor that looks horizontally cannot see stairs. The startup message `floor_not_fitted` means the floor was not visible; tilt the sensor down and run `floorcal`.
- The sensor may be mounted upright or turned by 90° (then its rows run left-right). `floorcal` tries both, and both row orders, and keeps the fit with the most floor zones; a fit that leans more than 15° sideways is rejected (`FLOOR_MAX_ROLL_DEG`). The result line says `transposed` 1 for a turned sensor. On the Robofriend the sensor is turned, about 400 mm above the floor and tilted down about 24°; these are also the values used when no fit is found (`TOF_TRANSPOSED`, `TOF_ROW0_IS_TOP`, `TOF_FALLBACK_*`).
- Check left/right with a sheet of paper held in front of the robot's right side: `tof` should show it in the zones of the higher azimuth index (columns 5-7 upright, rows 5-7 turned). If it shows up on the other side, set `col0Left` to 0.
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
| Route and scans | Sent when they change: the map route the robot is driving, otherwise the taught route with its marks or the route being recorded, and the points of the last scan sweep. |
| Commands | Any console command (`goto kitchen`, `teach`, `mark`, `cal`, ...). |
| Manual driving | The movement keys. **Dead-man control:** the hub repeats a held key; if the repeats stop (WiFi drop, closed window), the robot stops after 0.7 s. |
| STOP | Always accepted, also while the robot calibrates or scans. Other commands are refused then. |
| Settings | Read and change the values in the table below. The robot limits each value to its range and answers with the values it uses. |
| Map upload | `nav.txt` and `grid.bin` from the floor-plan editor. Each file is checked (size, CRC-32, complete parse) before it replaces the stored one, and only while the robot is idle. |
| Reboot | |

The window for all this is the **Robot tab** of the voice assistant: the robot on the floor plan, driving, map upload, settings and service functions. It can be tried without hardware with `../AIHub/robot_sim.py`; see `../AIHub/Readme.md`, section 4.5. From Python, the link is `robofriend/robot_link.py`.

### Settings (stored in flash)

| Group | Settings |
|---|---|
| Driving | cruise speed, manual speed, manual turn rate, look-ahead, auto-rejoin delay (0 = off) |
| Safety | obstacle stop distance, robot half width, edge detection on/off, edge stop distance |
| Pose correction | scan at marks, scan and correct on arrival, snap to mark as fallback |
| Hardware | ToF distance in front of the axle, ToF column order, invert left / right motor |

Turning edge detection off removes the stairs protection.

### How it works

- The link runs in **its own task**. It reads the robot state and queues requests (keys, commands, abort, settings). Only the main control loop executes them, so a slow network can never delay the motor control or the obstacle and edge checks.
- The robot is a WebSocket **client** with the role `robot` on the same server as the push-to-talk devices. Messages are JSON; route and scan points and file contents travel in binary frames. The message list is at the top of `../AIHub/robofriend/robot_link.py`.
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
6. **`tof`**: sends the 8x8 frame (one line per row: distances in mm and the status of each zone, 5 = valid) and the active floor model (`fitted` or `fallback`, height, pitch, roll). If `floorcal` fails it says why: frames, valid zones, and the floor inliers for both row orders.
7. **`scan`**: the robot sweeps ±90° and prints the wall lines it finds. Stand in front of a straight wall: you should get a sharp line with many points. If walls look smeared or no line is found, flip `TOF_COL0_IS_LEFT`.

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

**The frame is only as good as the homebase.** The map coordinates assume that the robot really starts where the homebase was drawn, facing that way. An error of 2 degrees there is 35 cm after 10 m. The wall scans (below) reduce the error at the locations; between them the usual odometry drift remains.

## Teaching a route

A taught route needs no floor plan: you drive the way once and mark the locations.

1. Put the robot on the homebase and type `teach`. The pose is reset to (0, 0, 0), the `home` mark is created and a **scan** is made (about 12 s; the robot rotates, keep the area clear).
2. Move the robot by hand or with single keypresses (no Enter needed):

   | Key | Action |
   |---|---|
   | 8 / 2 | forward / backward |
   | 4 / 6 | spin left / right |
   | 7 / 9 | arc left / right |
   | 5 or space | stop |

   Prefer arcs over spinning on the spot at corners; a spin does not change the stored positions.
3. At each location: `mark kitchen`. The robot stops and makes a scan sweep, stores the wall lines, and prints `scan_stored` with the number of lines found.
4. `save`.

`retrain` adds another run that is averaged into the stored path. Place the **same number of marks in the same order**; names are filled in automatically. Existing scans are kept (a scan is only made for marks that have none).

A mark with `scan_lines: 0` (see `list`) has no wall features. That happens in open space or with only round objects. Arrival there falls back to the plain pose snap.

## Driving to locations

- `goto kitchen` or `goto 2`. The robot assumes it starts at the homebase after power-up. A map route starts wherever the robot stands near a path; on a **taught** route, use `at <mark>` after an interrupted trip.
- Events appear as JSON lines: `goto`, `waiting`, `resumed`, `override`, `rejoin`, `back_on_path`, `cliff`, `relocalized`, `refine_approach`, `arrived`, `aborted`.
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

## Scan-based pose correction

> Off by default since v0.6.1 (settings *Learn the walls at new locations* and *Correct the position on arrival*). A sweep takes about 12 seconds, and chair and table legs or other clutter around a location give few clean wall lines.

Dead reckoning drifts. The ToF sensor can see walls, which do not drift.

1. **Teaching:** at each mark the robot sweeps ±90° at 0.4 rad/s using the gyro heading, so the 45° ToF field of view covers about 225°. For each ToF column it keeps the nearest wall-like point (above the floor), converts it to world coordinates with the current pose, and gets a 2D point cloud.
2. **Features:** sequential RANSAC finds straight lines (walls) with at least 20 points and 0.5 m length. Each line is stored as normal angle and distance relative to the scan centre. Up to 6 lines per mark.
3. **Replay:** after arriving and aligning, the robot repeats the sweep and extracts the live lines. Each live line is matched to a stored line (similar angle and distance). The heading correction is the weighted mean angle difference; the translation comes from a least-squares fit on the line distances.
4. **Observability:** two non-parallel walls fix x, y and heading. One wall (or two parallel walls, as in a corridor) fixes heading and only the position component across the wall; the along-wall component stays unchanged.
5. **Checks:** the correction is rejected (and the pose is simply snapped to the mark) if it is larger than 15° or 300 mm, or if the fit residual exceeds 40 mm.
6. **Refinement:** if the correction shows the robot is more than 60 mm from the mark, it drives to the mark again (`refine_approach`) and re-aligns before reporting `arrived`.

### Map locations

Locations of the map are not taught, so their walls are learned on the way:

- **First arrival:** if *scan at marks* is on, the robot sweeps and stores the walls for this location (`scan_stored`). Its position at that moment becomes the reference, so let the first visits happen soon after a start from the homebase, when the odometry is still good.
- **Later arrivals:** if *scan on arrival* is on, the robot sweeps, matches the walls and corrects its pose, as at a taught mark.
- `navscan` stores the walls again for the location the robot stands on (for example after furniture was moved); `navscan clear` forgets all of them. `list` shows the number of walls per location (`-1` = none stored yet).
- The scans are stored in `/navscan.bin` with the name and position of their location. After a new map is uploaded, scans of locations that were moved or renamed are dropped; the others stay.

## Sensor recording

To judge what the distance sensor can contribute to the position while the robot drives, its data can be recorded during a normal drive.

- `tofrec on` / `tofrec off` (or *Start recording* in the Robot tab, page *Service*). The recording also ends when the hub connection is lost.
- While it is on, the robot sends one binary frame per sensor frame to the hub: 15 per second, 468 bytes each (about 7 KB per second). Driving is not affected.
- A frame holds the time, the pose (x, y, heading at the time of the frame), the state, and for each of the 64 zones the status and the measured point in the robot frame: x forward from the axle centre, y to the left, z above the floor, in mm. The floor fit and the sensor offset are already applied, so these are the same points the obstacle and wall detection use.
- The recordings are also the basis for correcting the floor plan: `floorplan/scan_overlay.py` lays them over the drawing (`floorplan/README.md`, "Correcting the plan with the robot's sensor").
- The hub writes the frames to `floorplan/recordings/tof_<date>_<time>.jsonl` and draws them on the floor plan; see `../AIHub/Readme.md`, section 4.5. The exact layout of the frame and the file is described in `../AIHub/robofriend/robot_recording.py`.
- The status message shows `"rec":1` while the recording is on.

## Commands

| Command | Description |
|---|---|
| `help`, `status`, `list`, `tof`, `imu`, `wifi`, `motors` | information (`imu`: up direction in the gyro frame, gyro bias, current yaw rate, heading, standing still) |
| `test`, `motorcal`, `cal`, `dist`, `scale <mm>` | motor test, motor speed curves (stored on the Teensy) and calibration |
| `floorcal`, `scan` | ToF floor plane fit, test sweep |
| `tofrec on` / `off` | send every distance sensor frame to the hub (sensor recording) |
| `teach`, `retrain`, `mark [name]`, `save`, `cancel` | training |
| `goto <name or id>`, `resume` | drive to a location of the map or of the taught route; rejoin after manual driving |
| `at <name or id> [@deg]` | the robot stands on this location (optional heading) |
| `navscan`, `navscan clear` | store the walls of the map location the robot stands on; forget all |
| `clear` | delete the taught route |
| `!` | emergency stop |

## Tuning

The speeds, safety distances, scan options and orientation flags listed under "Hub link" can be changed at runtime through the hub; their values in `main.cpp` (`DEF_*`) are only the factory defaults.

| Constant | Effect |
|---|---|
| `WHEEL_KP`, `WHEEL_KI` | wheel speed PI gains |
| `V_CRUISE_MM_S`, `V_MIN_MM_S`, `LOOKAHEAD_*` | speed and path-following tightness |
| `OBST_STOP_MM`, `OBST_MIN_Z_MM`, `OBST_MAX_Z_MM` | obstacle distance and height band |
| `CLIFF_DROP_MM`, `CLIFF_STOP_MM`, `CLIFF_MIN_ZONES` | edge detection sensitivity |
| `OVERRIDE_RESUME_MS`, `REJOIN_*`, `FOLLOW_MAX_DEVIATION_MM` | manual override and rejoin |
| `SCAN_HALF_RAD`, `SCAN_W` | sweep width and speed |
| `LINE_TOL_MM`, `LINE_MIN_LEN_MM`, `MATCH_*`, `CORR_MAX_*` | line extraction, matching and acceptance limits |
| `DEF_SCAN_AT_MARKS`, `DEF_SCAN_AT_ARRIVAL` | defaults of the two sweep settings (both off) |

## Limitations

- **Edge detection needs a downward-tilted sensor.** Edges closer than the steepest floor ray (about 100 mm ahead) are not visible. The robot reacts at 200 mm, which leaves a margin. Very dark or glossy floors can give no echo and may cause false drop-off alarms; the check needs at least 2 zones and only counts zones that saw the floor at start-up.
- **Thin obstacles** (chair legs, cables) can slip between the 8x8 zones. Glass and mirrors are not seen.
- **Scan correction needs walls.** In open space, hallways of featureless shape, or with moving objects around the mark, no correction is made and the plain snap is used. People walking through the sweep can create false lines; the residual check rejects most of them.
- **Sweeps cost time** (about 12 s per mark at teaching and at arrival), which is why they are off by default.
- **No absolute reference.** Without a magnetometer, beacons or a map, the pose is relative to the homebase. Between marks the usual odometry drift remains (roughly 1-3 % of distance).
- **IMU gaps:** reading a ToF frame blocks the I2C bus for about 25 ms. A second I2C bus (`Wire1`) for the MPU6050 would remove this.
- **The wheel base and the gyro scale** are calibrated against each other. Gyro scale error (a few percent) is not corrected.

## Host tests

`algotest.cpp`, `linktest.cpp` and `test_stubs/` run parts of the firmware on a PC with stubs for the hardware and WiFi libraries. They need the ArduinoJson headers, which PlatformIO downloads when the firmware is built once (or with `pio pkg install`):

```
J="-I .pio/libdeps/lolin32/ArduinoJson/src"
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ algotest.cpp -o algotest && ./algotest
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ linktest.cpp -o linktest && ./linktest
```

- **`algotest`** checks the floor fit (height, pitch, row order), obstacle and drop-off detection (flat floor, obstacle at 300 mm, edge at 450 mm, deep drop without echo, edge at 150 mm), RANSAC wall extraction, and the pose correction (a known 5° / (-60, 40) mm error is recovered).
- **`linktest`** plays the hub: it checks the hello message (role, token, limits), status rate and content, events, route and scan frames, that keys, commands and STOP are only queued by the link task and executed by the main loop, the dead-man stop, that commands are refused while scanning, settings limits, the file upload (pieces, CRC, invalid and cut-off maps, wrong size, upload while driving, timeout, failed write), reconnecting, and the conversion of `settings.bin` and `path.bin` written by v0.4. It also **drives over the map** with a simple model of the robot (it moves as commanded, nothing in the way): route and arrival, the final turn, STOP halfway and a new goal from there, refusing far from the paths, `at` with and without a heading, the fallback to the taught route, storing, keeping and dropping wall scans, and location names that need escaping. With a folder as argument it writes every message the robot sent to `messages.jsonl`; a second argument is an exported `grid.bin` to upload: `./linktest /tmp floorplan/nav/grid.bin`. It also checks that the wall sweeps are off by default and switched off in settings stored by v0.6.0, and the sensor recording frames (`tofrec`).
- **`usbmotortest`** checks the drive lines written to the USB serial port: field order (left, then right), each on a line of its own, value limits, motor inversion, the 40 ms rate limit with an immediate stop, keep-alives, no blocking on a full buffer, the path from the wheel controller, and the traffic (about 300 bytes for a command that changes 50 times a second). Run it with and without a duration:

```
g++ -std=gnu++17 -O1 -I test_stubs -I src $J -x c++ usbmotortest.cpp -o usbmotortest && ./usbmotortest
g++ -std=gnu++17 -O1 -DUSB_MOTOR_DURATION_MS=500 -I test_stubs -I src $J -x c++ usbmotortest.cpp -o usbmotortest500 && ./usbmotortest500
```

- **`navtest`** checks `src/nav_map.h`, the loader and router for the navigation graph drawn with the floor-plan editor (see `floorplan/README.md`, "Navigation editor"), including routes that start somewhere on a path. Give it an export folder to test real files as well:

```
g++ -std=gnu++17 -O1 -Wall -I src navtest.cpp -o navtest && ./navtest floorplan/nav
```
