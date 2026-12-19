# Two ToF sensors: layout, wiring and mounting

Plan for a second VL53L5CX (Pololu 3417 carrier) and a new, rigid mount for both sensors at about 40 cm,
off the chest lid. Nothing of this is built or tried on the robot yet. The numbers below come from a
geometric study on the real floor plan (`layout_study.py`, results in `layout_study.json`), not from
measurements. The mounting plate itself is designed separately; the requirements for it are below.

Firmware 0.8.7 handles the boards turned with their pins at the bottom (see "Sensor orientation").
Firmware 0.9.0 reads both sensors with the wiring below (and still works with the old wiring). It records and
shows the side sensor but does not use it for driving yet: see "Firmware" at the end.

## Why the correction still goes wrong

The recent fixes (v0.8.2 to v0.8.6) each removed one way the guide walls were misread: distances taken
along the ray instead of square to the sensor, a mounting angle that changed with the lid (24° one day,
35° the next), corridors whose two walls pushed the robot along them, and short wall pieces seen while
turning that rotated the pose by 3°. What is left comes from what one sensor on the lid can see at all:

- **The wall band is mostly out of view.** At 47 cm and 35° down, the top zones look 15° below the
  horizon. A wall is in the band of 10 to 60 cm only up to about 1.3 m away. The study finds a guide wall
  in that band on **3 % of the path**.
- **Side walls are seen only at grazing angles.** With 45° horizontal field of view, a wall 1 m to the side
  enters the view 2.4 m ahead, at 67° incidence. One frame then holds a few far, noisy zones, so the robot
  collects points over 0.6 m of driving. Those lines carry the odometry and timing errors of that stretch.
  That is how the turn at the kitchen waypoint bent a line by 3°.
- **The heading is the weak quantity.** A side wall is the best heading reference there is, and the
  current sensor barely sees one.

## Layouts compared

All at 40 cm except the present one, both sensors 4.5 cm in front of the axle. "Heading" means one frame
fits a guide wall well enough for an angle of 1°, 2° or 4°. The gyro holds the heading between frames, so
15 frames a second can be averaged: 2° per frame is about 0.5° per second of driving. "Across" means a
guide wall is seen at all, which gives the distance to it. "Along" means a wall ahead or behind, or a door
jamb, is seen, which gives the position along the path. "Box" is the farthest distance at which a 15 cm box
in the path is seen. "Floor" is the nearest floor seen in the robot's width (edges closer than that are not
seen). 162 m of paths, driven in both directions.

| Layout | heading < 1° | < 2° | < 4° | across | along | longest without heading | box | floor |
|---|---|---|---|---|---|---|---|---|
| now: forward, 47 cm, 35° down | 0 % | 2 % | 3 % | 3 % | 3 % | 8.2 m | 1.74 m | 0.38 m |
| one forward, 18° down | 2 % | 7 % | 8 % | 25 % | 13 % | 8.1 m | 2.42 m | 0.56 m |
| forward 20° down + side 90°, 12° down, side sensor in the middle | 22 % | 34 % | 39 % | 52 % | 21 % | 6.7 m | 2.98 m | 0.53 m |
| **the same, side sensor 20 cm to the right** | **17 %** | **34 %** | **39 %** | **51 %** | **21 %** | **6.7 m** | **2.98 m** | **0.53 m** |
| the same, side sensor 20 cm to the left, looking left | 17 % | 36 % | 40 % | 50 % | 19 % | 6.7 m | 2.98 m | 0.53 m |
| side sensor 20 cm to the right, turned 75° | 15 % | 34 % | 39 % | 50 % | 19 % | 6.7 m | 2.98 m | 0.53 m |
| forward + side 60°, both 18° down | 6 % | 32 % | 38 % | 52 % | 18 % | 6.7 m | 2.42 m | 0.56 m |
| both 15° outwards (15° overlap) | 3 % | 8 % | 22 % | 57 % | 16 % | 8.1 m | 2.48 m | 0.54 m |
| both 20° outwards (5° overlap) | 2 % | 8 % | 37 % | 59 % | 17 % | 8.1 m | 2.56 m | 0.54 m |
| both 22.5° outwards (edge to edge) | 2 % | 9 % | 40 % | 60 % | 18 % | 8.1 m | 2.56 m | 0.53 m |

**Recommendation: one sensor forward on the centre line, tilted 20° down, and one about 20 cm to the right,
looking straight to the right (90°), tilted 12° down.**

- **Heading.** The side sensor looks at a side wall square on. One frame holds 5 rows x 8 columns of zones
  on it, spread over about 0.8 m of wall at 1 m distance. That is a straight line from a single moment,
  with no odometry or timing in it. A usable heading is available on four times as much of the path as
  with both sensors turned outwards: 34 % against 8 to 9 % (under 2°).
- **20 cm to the right costs little.** The share under 2° stays the same. Under 1° drops from 22 to 17 %,
  because the wall is 20 cm closer and its zones cover a shorter piece of it. In return, the sensor sits at
  the robot's edge (half width 19 cm): **the body is no longer in its view**, which in the middle of the
  robot would have hidden its rearmost column or two.
- **Along the path.** The side sensor sees door jambs and corners pass by at close range. Together with
  walls ahead seen by the forward sensor, this gives the best "along" coverage and the shortest blind
  stretches.
- **No overlap, so no interference question.** The forward view covers ±22.5°, the side view 67.5° to
  112.5°. Two VL53L5CX lighting the same surface can disturb each other (they have no sync input). The
  layouts with overlap put that risk exactly in front of the robot, where obstacles are detected.
- **20° for the forward sensor** (the upper end of the agreed 15–20°): the top row still reaches the wall
  band beyond 2.5 m, and a 15 cm box is seen from 3 m. The drop-off check sees the floor from 0.53 m in
  front of the axle, about 34 cm in front of the bumper: over 3 s of driving at 0.1 m/s.
- **12° for the side sensor:** 6° and 12° give the same wall view. 12° keeps the floor in its view from
  about 0.65 m beside the robot, so it can fit its own floor plane (height, pitch and roll) like the
  forward sensor does.
- **90° rather than 75°:** the same heading share, but 75° loses along-path coverage (19 % instead of 21 %).
- **Which side:** right and left come out nearly the same (the paths are driven both ways). Take the side
  where the panel leaves room; the firmware will get the side from the sensor's yaw.
- **What the outward pair would have going for it:** symmetric, and a guide wall in view 5 to 8 % more
  often. But it sees those walls at 20 to 45° incidence, and the heading is what is missing.

## A third sensor looking left (planned)

Once the right sensor works on the robot, a third VL53L5CX about 20 cm to the **left** of the forward sensor,
looking 90° to the left and tilted 12° down, mirrors it. Same study, same paths:

| Layout | heading < 1° | < 2° | < 4° | across | along | longest without heading |
|---|---|---|---|---|---|---|
| forward + right | 17 % | 34 % | 39 % | 51 % | 21 % | 6.7 m |
| forward + left | 17 % | 36 % | 40 % | 50 % | 19 % | 6.7 m |
| **forward + right + left** | **30 %** | **52 %** | **57 %** | **67 %** | **25 %** | **6.3 m** |
| right + left, no forward sensor | 29 % | 48 % | 53 % | 62 % | 17 % | 6.3 m |

- **Heading on half the path** (under 2°) instead of a third; under 1° nearly doubles.
- **Both walls of a corridor at once:** the distance to both and two independent wall lines. The lateral
  position no longer depends on the corridor's width in the map being exact, which is why the correction
  between parallel walls is limited to the direction across them today.
- **No preferred driving direction:** with one side sensor a route is covered well one way and poorly the
  other way.
- **The two yaw calibrations check each other:** in a corridor both walls must come out parallel.
- **What it does not fix:** the longest stretches without any heading shrink only from 6.7 to 6.3 m. They
  are open areas with no guide wall within 2.5 m; there more guide walls help, not more sensors.
- **The forward sensor stays:** without it the side pair gives almost the same heading, but no obstacle and
  no drop-off detection.

**Same bus, no alternating needed.** A frame is 316 bytes, about 8 to 10 ms on the bus at 400 kHz (the
status shows the measured time as `tofus`). Three sensors at 15 frames a second use about 40 % of `Wire1`
at 400 kHz, under 20 % at 1 MHz, which the sensors support. Left and right look in opposite directions and
cannot disturb each other. Taking turns would only halve each side's frame rate. If the bus turns out
tight, the side sensors can run at 10 frames a second each.

What does cost bus time with three sensors is **asking whether a frame is ready**: a short transfer per
sensor every few milliseconds. From firmware 0.9.1 a sensor is asked only from 50 ms after its last frame on
(a frame takes 66 ms), or right after its INT edge if INT is wired.

**Wiring of the left sensor:** like the right one, on `Wire1`.

| Board pin | Left sensor |
|---|---|
| VIN, GND, SDA, SCL | as the other two (3.3 V regulator, GPIO 32 / 33) |
| LPn | **GPIO 27** |
| INT | **GPIO 13** |
| address | **0x2B**, set at every start like 0x2A for the right one |

GPIO 36 and 39 are free inputs too, but not usable for INT: the ESP32 produces false interrupts on them
while WiFi is on. The cable gets two more cores (LPn L, INT L).

**Current:** three sensors draw about 300 mA, up to 450 mA, at 3.3 V. Use a **1 A** step-down regulator
(for example Pololu D24V10F3) instead of the 500 mA one. From the 5 V rail that is about 0.25 to 0.35 A.

**Firmware:** from 0.9.1 the side sensors are handled as a list (right, left), each with its own mounting,
floor fit, yaw calibration and recording tag (`TOFS` right, `TOFL` left). A left sensor that answers at
start is used like the right one.

## Requirements for the mount

- **Height:** both sensor centres about 400 mm above the floor (the floor fit measures the exact value).
- **Forward sensor:** on the centre line, tilted 20° down, looking straight ahead.
- **Side sensor:** about 200 mm to the right of the forward sensor, at about the same distance in front of
  the axle, looking 90° to the right, tilted 12° down. **Left sensor (planned):** the mirror image, about
  200 mm to the left, looking 90° to the left. Leave room for it, and check that the panel does not block
  its view either; the exact position goes into its mounting values (`TOF_LEFT_*`).
- **Clear view:** nothing of the mount, the robot or the panel within about 34° of either sensor's axis
  (the field of view is 45° x 45°, 65° across the diagonal: half of that is 32.5°). A recess or a frame
  around the board must not rise above the sensor window inside that cone.
- **Both boards turned with the pins at the bottom**, seen from in front of the sensor.
- **Rigid:** the angles must not change between drives. The side sensor's yaw is calibrated once (see the
  firmware plan) and then trusted: 1° of play is 1° of heading error at every correction.
- **Screws:** the board has two holes for M2 (2.18 mm), 12.8 mm apart, on the edge opposite the pins.
  Parts stand up to 1.6 mm on the sensor side; the solder side of the pins is at the back, so leave room
  or a slot behind the pin row for the wires.
- **The protective liner** on the sensor must be removed before use.

## Sensor orientation (firmware 0.8.7)

The firmware works out the order of the 64 zones from how the board is turned. Seen from in front of the
sensor, there are four ways to mount it, named by where its pin row is:

| Pins | Rows of the sensor | Zone order | Paper on the robot's right shows in |
|---|---|---|---|
| top | turned (rows run left-right) | column 0 looks lowest, row 0 looks left | rows 5–7 |
| **bottom** | turned | column 0 looks highest, row 0 looks right | **rows 0–2** |
| left | upright (as in Pololu's drawing) | row 0 looks lowest, column 0 looks right | columns 0–2 |
| right | upright | row 0 looks highest, column 0 looks left | columns 5–7 |

- The order for "pins on top" (the chest lid until now) was checked on the Robofriend: the guide walls of
  the recordings lie on the plan. The other three follow from it by turning the board.
- **Up to firmware 0.8.6**, left and right were a fixed setting (`col0Left`). The floor fit already found
  whether the rows were turned and which end looks down. After turning the board by 180° (pins at the
  bottom), it would have found the new up/down order but kept left and right: **the robot would have seen
  the world mirrored**, walls on the right placed on the left.
- **From 0.8.7** the floor fit tests the four turns of the board, and left/right follows from the turn it
  finds (a board can be turned, not mirrored). A remounted sensor is found at the next start or with
  `floorcal`, and stored in `/floor.bin`. The start, `floorcal` and `tof` report it as `"pins":"bottom"`.
- `col0Left` stays as a correction only. Set it to 0 if the paper test fails: that would mean the order
  checked on the Robofriend is wrong, and it then mirrors all four turns.
- `algotest.cpp` checks all four turns: the floor fit finds each one, and a wall on the right stays on the
  right. Firmware 0.8.6 fails this test for the pins at the bottom and on the left.

After remounting:

1. Start the robot on free floor, or run `floorcal`. The event must say `"pins":"bottom"`, about 400 mm and
   about 20° down.
2. Paper test: hold a sheet of paper in front of the robot's right side. `tof` must show it in rows 0–2 (the
   table above), and the scan overlay of the voice assistant on the right.

## Wiring

Put the gyro and the two ToF sensors on **separate I2C buses**. The ESP32 has two I2C controllers, and
`Wire1` can use any free pins.

| Bus | Pins | Speed | Devices |
|---|---|---|---|
| `Wire` | SDA 21, SCL 22 (as now) | 400 kHz | MPU6050 only |
| `Wire1` | SDA 32, SCL 33 | 400 kHz (1 MHz possible) | the VL53L5CX: forward 0x29, right 0x2A (left 0x2B, planned) |

Connections of each Pololu 3417 (8 pins; 6 are used):

| Board pin | Forward sensor | Side sensor | What it is |
|---|---|---|---|
| VIN | 3.3 V (separate regulator) | 3.3 V (separate regulator) | supply; also the level of SDA/SCL: **never 5 V** |
| GND | GND | GND | common ground with the ESP32 |
| SDA | GPIO 32 | GPIO 32 | `Wire1` data, both boards in parallel |
| SCL | GPIO 33 | GPIO 33 | `Wire1` clock, both boards in parallel |
| LPn | **GPIO 25** | **GPIO 26** | I2C on/off, one ESP32 pin per board |
| INT | **GPIO 34** | **GPIO 35** | frame ready, one ESP32 pin per board |
| VDD | not connected | not connected | output of the board's 3.3 V regulator |
| I2C_RST | not connected | not connected | pulled low on the board |

GPIO 25 and 26 are free outputs (25 is already `LPN_PIN` in the firmware, but not connected on the
Robofriend today). GPIO 34 and 35 are inputs only, which is all INT needs. None of these are strapping pins,
so they do not affect booting.

### LPn: giving the two sensors different addresses

Both sensors answer at 0x29 when they are powered up. They can only share a bus once one of them has a
different address, and that address is set by software. It is kept **only while the sensor has power**: an
ESP32 reset does not lose it, a power cut does. LPn lets the firmware talk to one sensor while the other one
keeps quiet:

- **LPn low:** the sensor's I2C interface is off. It ignores the bus but keeps its settings and address,
  and keeps measuring if it was started.
- **LPn high:** I2C on. The board pulls LPn up to its own 3.3 V, so an unconnected or undriven LPn means "on".

Wire **each board's LPn to its own ESP32 pin**, directly, with no resistor (both sides are 3.3 V). The
firmware drives them as outputs. While the ESP32 starts, before the firmware runs, its pins float: the
pull-ups keep both sensors on, and both answer at 0x29. That is harmless as long as nobody talks to them.

What the firmware does at every start (from 0.9.0, `tofBegin()` in `main.cpp`):

1. GPIO 25 and 26 low: both sensors off the bus. Wait 10 ms.
2. GPIO 26 high (side sensor). Ask at 0x2A: if it answers, it still has its address from an earlier start
   without a power cut. If not, talk to it at 0x29 and give it 0x2A.
3. GPIO 25 high (forward sensor). If it answers at 0x29 on the second bus, this is the two-sensor wiring.
   If not, the forward sensor is looked for on 21/22 with the gyro (the old wiring, LPn not connected).
4. Load the firmware into both and start them (about 2.5 s each at 400 kHz).
5. Report it: `{"status":"tof","forward":1,"side":1,"bus":1}` (`bus` 1 = the second bus). A side sensor that
   answers but cannot be set up is reported as `tof_side_init_failed`.

The SparkFun library takes 7-bit addresses, as written here (0x29, 0x2A).

Firmware before 0.9.0 knows only the old wiring: do not connect the second board to it, both would answer
at 0x29.

### INT: when the frame was measured

Each sensor pulls its INT pin low when a new frame is ready. INT is an open-drain output with a pull-up on
the board, so wire it **straight to the ESP32 pin**: GPIO 34 for the forward sensor, GPIO 35 for the side
sensor, nothing else. GPIO 34 and 35 have no pull-ups of their own and need none here. If the cable is long
and the edge turns out slow, add 10 kΩ to 3.3 V at the ESP32.

The firmware (0.9.0) catches the falling edge and notes the time. A frame is measured over the 66 ms before
INT, so its heading is taken from the gyro history at the middle of that interval, not when the frame is read
(which can be 25 ms or more later). This addresses the timing offset that bent lines while turning (see the
commit of v0.8.6). The position at that time is not corrected yet (at 0.1 m/s, 50 ms are 5 mm).

An INT pin that is not connected floats and may pick up noise, so INT is used only if it proves itself: after
30 frames of a sensor, there must be about as many edges as frames (0.8 to 1.3 per frame). Otherwise the
interrupt is switched off for that sensor and its frames are timed when they are read, as before. The result
is reported once: `{"status":"tof_int","sensor":"side","pin":35,"ok":1,...}`; `tof` shows the count and the
last delay from INT to the transfer (`tof_sensors`). The sensors are still read when they say so over the bus;
INT only gives the time.

### Power

The carrier shifts SDA and SCL to its **VIN** level and pulls them up to VIN. VIN must therefore be 3.3 V,
or the ESP32 pins see 5 V. Each sensor draws about 100 mA, up to 150 mA. The Lolin32's 3.3 V regulator
already feeds the ESP32 and its WiFi, and the reset logged on 2026-12-14 was a brownout. So feed the
sensors from a small 5 V to 3.3 V step-down regulator: 500 mA or more for two (for example a Pololu
D24V5F3), **1 A for three** (D24V10F3), with a common ground. Add 100 µF and 100 nF near the sensors.

### Cable

- From the ESP32 to the forward sensor: 8 cores (3V3, GND, SDA, SCL, LPn F, LPn S, INT F, INT S). From
  there to the side sensor, 20 cm further: 6 cores (3V3, GND, SDA, SCL, LPn S, INT S). Or run two cables
  of 6 cores from the ESP32; then SDA and SCL meet at the ESP32.
- Keep the bus short: under about 50 cm in total. Lay GND next to SDA and SCL (or twist each with GND).
- Both carriers' pull-ups (to VIN) are in parallel. At 400 kHz that is normally enough. If the edges look
  slow, or for 1 MHz, add 2.2 kΩ from SDA and SCL to 3.3 V at the ESP32.

### Why two buses

Reading a frame blocks the bus (the status shows how long as `tofus`: up to 25 ms with the full frame
before 0.8.4, about 8 to 10 ms for the 316 bytes read now). Today the gyro shares the bus, and its readings
wait (a known limitation). Two or three sensors on that bus would make it worse. With the gyro alone on
`Wire` the gaps disappear. Two frames 15 times a second use about a quarter of `Wire1` at 400 kHz, three
about 40 %. One ToF per bus would avoid the address change but leave one ToF on the gyro's bus.

## Firmware

**Done in 0.9.0:** wiring detection, both buses, the address change, a ToF task of its own (the gyro is no
longer held up by frame transfers), INT timestamps, the side sensor's frames in `tof` (`tof_side_row`), in
the recording (`TOFS`) and on the map of the voice assistant. Its points use the fixed mounting `TOF_SIDE_*`
in `main.cpp` (x 45 mm, y -200 mm, 400 mm high, yaw -90°, 12° down, pins at the bottom): change those to
the real mount. The replay of the guide correction leaves its frames out.

**Bench test after wiring:** after the start, the log must show `"status":"tof"` with `forward 1, right 1,
bus 1` (from 0.9.1; `left 1` with the third sensor), and a few seconds later `tof_int` for each sensor (`ok 1` if INT is wired). `tof` must show both
frames; a hand in front of the side sensor must change `tof_side_row`. A recording (`tofrec on`) with the
robot standing beside a wall must draw that wall on the map, on the right side, at the right distance.

**Done in 0.9.1:** the side sensors as a list (right, and left if wired), each with its own position
(`TOF_RIGHT_*`, `TOF_LEFT_*`), floor fit and yaw; the poll throttle for three sensors on one bus; the yaw
calibration (`yawcal`); recordings `TOFS` (right) and `TOFL` (left). The floor fit and the calibrated yaw of
each side sensor are kept in `/side.bin`.

**Floor fit of a side sensor.** As for the forward sensor (four turns of the board), with its own limits:
300–550 mm high, pitch -35° to -2°, roll within 6°, at least 16 floor zones on 3 lines. A side sensor often has
a wall in view, and the lowest zones of the wall are within the loose tolerance of the plane fit; a plane
tilted towards the wall then holds more zones than the floor. So the floor zones are chosen by how well they
fit a plane (squared misfits, capped at a tight tolerance), and only those go into the fit. In the host test,
a sensor at 415 mm, 14° down and 1.5° roll, with a wall 1.8 m away, comes out exact; with a wall 0.6 m away
too little floor is in view, and the fit in use stays. The fit is for the z of each point (what is wall, what
is floor) and to notice a loose sensor (`yaw_cal_stale`); it does not give the yaw.

**Yaw calibration.** Per frame: the wall line in the sensor's horizontal frame (points 100–600 mm above the
floor, within 2.5 m; a line through at least 12 of them, 300 mm long, rms ≤ 12 mm): its distance ρ and the
direction γ of its normal. With the sensor's position P (odometry plus the mounting, turned by the heading)
and the believed direction ψ (heading + yaw), the wall in the odometry frame is the line n(φ)·P + ρ = c.
ρ and P do not depend on the yaw, so φ (the true direction of the wall's normal) is found from the distances
alone: the φ for which ρ + n(φ)·P is most nearly the same in every frame. The yaw error is the mean of
ψ + γ − φ. This needs the sensor to move along the wall (1.2 m or more): standing still, nothing tells φ
apart. Frames while turning (> 3°/s) or without movement are left out; frames far off the wall line (a door,
a chair) are dropped once. The heading comes from the gyro, so a gyro drift during the run (about 0.1° in
10 s) is part of the result. In the host test a 1.2° error is found within 0.01°, both driving parallel and
at 1.5° to the wall.

**Still to do:**

1. **Single-frame lines from the side sensors** for the correction while driving. The wall line of the yaw
   calibration (`sideWallLine`) already gives the distance to the wall and its direction per frame. Average
   the heading corrections over about 1 s and apply them gently, as now. The gate, ambiguity and fit checks
   of `guide_fix.h` stay.
2. **Along the path from edges.** Where the side sensor's wall line ends at a door jamb or a corner of a
   guide wall, that end point fixes the position along the wall. The guide walls already have their ends;
   door frames are in the map since v0.8.
3. **Frame time from INT** for the position too, not only the heading.
4. **The forward sensor** keeps obstacles, drop-offs and walls ahead. The side sensors add a look before the
   robot turns on the spot towards their side.

## Repeating the study

```bash
python3 layout_study.py
```

It needs the `floorplan` folder next to this one (it reads the plan, the guide walls and the paths of
`nav_project.json`) and writes `layout_study.json`. Layouts are listed in `LAYOUTS` at the top: yaw, pitch,
height and the sideways offset of each sensor.
