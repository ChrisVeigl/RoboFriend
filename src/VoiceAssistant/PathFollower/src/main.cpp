/*
 * Teach-and-Repeat indoor navigation for a 2-wheel differential-drive robot (ESP32)  v0.9.1
 *
 * Sensors : wheel encoders (quadrature), MPU6050 (gyro heading), VL53L5CX (8x8 ToF)
 *
 * Pose    : dead reckoning (odometry distance + gyro heading) in a frame anchored at the homebase.
 * Route   : breadcrumbs (50 mm) + named locations. Replay = pure pursuit. Two sources:
 *           (a) the map graph drawn in the floor-plan editor (/nav.txt): "goto" finds the shortest way
 *               over the paths, starting wherever the robot stands near a path
 *           (b) a route taught by driving it once ("teach"), used for names the map does not know
 * ToF     : (1) floor plane is fitted with RANSAC at start-up -> sensor height/tilt known
 *           (2) obstacles   = points above the floor inside the robot corridor -> stop and wait
 *           (3) drop-offs   = floor rays that miss the floor (stairs, platform edge) -> stop
 *           (4) pose fix    = while driving, straight walls seen at wall height are matched to the guide
 *                             surfaces marked in the floor plan (GUIDE, DOOR lines in /nav.txt) and correct the
 *                             pose (x, y, heading) bit by bit; other objects are ignored (guide_fix.h).
 * Manual  : while driving a route, the numpad keys take over; the robot rejoins the path afterwards.
 *
 * Hub link: joins the WiFi and connects to the Robofriend voice assistant (WebSocket client, role
 *            "robot"). Live map, movement, training, settings and the navigation files are handled
 *            in the assistant's window. WiFi and hub address: ../common/robofriend_secrets.h.
 *
 * Motors  : drive commands "D <left> <right> <duration>" on the USB serial port. The Raspberry Pi
 *           passes them on to the Teensy motor controller (src/Pi/python/pathFollowerModule.py).
 *
 * Wiring (see README.md and hardware/tof_mount/README.md):
 *   I2C bus 0 (Wire)  : SDA 21, SCL 22: MPU6050 (and the forward VL53L5CX in the old, single-sensor wiring)
 *   I2C bus 1 (Wire1) : SDA 32, SCL 33: VL53L5CX forward (0x29), right (0x2A) and left (0x2B; set at every start)
 *   VL53L5CX LPn      : forward 25, right 26, left 27     INT: forward 34, right 35, left 13 (optional)
 *   The firmware finds out at the start which wiring is there.
 *   Left  encoder: A 19, B 23           Right encoder: A 18, B 5   (internal pull-ups, see encoders.h)
 *
 * Serial commands (115200 baud): type "help".
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdarg.h>
#include <ctype.h>
#include <strings.h>
#include <LittleFS.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <WebSocketsClient.h>
#include <ArduinoJson.h>
#include "nav_limits.h"
#include "nav_map.h"
#include "guide_fix.h"

// WiFi network, hub address and token (shared with the S3BoxPTT firmware)
#if __has_include("robofriend_secrets.h")
#include "robofriend_secrets.h"
#else
#error "WiFi settings missing: copy ../common/robofriend_secrets.h.example to ../common/robofriend_secrets.h and fill it in."
#endif
#ifndef ROBOT_NAME
#define ROBOT_NAME "pathfollower"      // name shown in the voice assistant
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""                // firmware update over WiFi: off without a password (env:lolin32_ota reads it too)
#endif
#include "soc/gpio_struct.h"
 
#define VERSION "0.9.3"

// ============================================================================
// CONFIGURATION
// ============================================================================

// ---- Pins ----
#define SDA_PIN 21
#define SCL_PIN 22
#define LPN_PIN 25         // forward VL53L5CX: LPn (not connected in the old wiring; the board keeps it high)
#define LPN_RIGHT_PIN 26   // right VL53L5CX: LPn
#define LPN_LEFT_PIN 27    // left VL53L5CX: LPn
#define TOF_SDA_PIN 32     // second I2C bus (Wire1): the VL53L5CX, without the gyro
#define TOF_SCL_PIN 33
#define INT_PIN 34         // forward VL53L5CX: INT (frame ready, pulled low); input only, pulled up on the board
#define INT_RIGHT_PIN 35   // right VL53L5CX: INT
#define INT_LEFT_PIN 13    // left VL53L5CX: INT (not 36 / 39: false interrupts there while WiFi is on)
// Encoder pins, wheel size, ticks per revolution and wheel base: src/encoders.h
#include "encoders.h"

#define DEF_MOTOR_L_INVERT       false     // flip if "test" drives the wheel backwards
#define DEF_MOTOR_R_INVERT       false
#define PWM_MAX              255           // wheel speed range of the "D" command: -255..255

// ---- Motor output: drive commands on the USB serial port ----
// The wheel speeds (-255..255) are sent on the USB serial port (Serial, 115200 baud) between the console
// messages, as text lines:  "D <leftSpeed> <rightSpeed> <duration>"
// e.g. "D 255 255 0" = continuous forward, "D 0 0 0" = stop.
// The ESP32 is plugged into the Raspberry Pi, which passes the "D" lines on to the Teensy motor controller
// and prints everything else (src/Pi/python/pathFollowerModule.py).
#ifndef USB_MOTOR_SWAP_LR
#define USB_MOTOR_SWAP_LR         false   // true = send "<right> <left>" instead of "<left> <right>"
#endif
#ifndef USB_MOTOR_DURATION_MS
#define USB_MOTOR_DURATION_MS     0       // 0 = continuous. >0 = value of the duration field, re-sent every half of it (ms)
#endif
#ifndef USB_MOTOR_MIN_INTERVAL_MS
#define USB_MOTOR_MIN_INTERVAL_MS 40      // minimum time between two different commands (the Teensy listens at 9600 baud)
#endif
#ifndef USB_MOTOR_REFRESH_MS
#define USB_MOTOR_REFRESH_MS      1000    // re-send an unchanged command this often (continuous mode)
#endif

// ---- I2C ----
#define I2C_SPEED 400000   // MPU6050 limit
#define TOF_I2C_SPEED 400000
#define TOF_ADDR       0x29   // 7 bit, as the SparkFun library counts: the address after power-up
#define TOF_ADDR_RIGHT 0x2A   // given to the side sensors at every start; kept until their power is cut
#define TOF_ADDR_LEFT  0x2B
#define TOF_FRAME_US   66667  // 15 frames a second: a frame is measured over this time before INT
#define TOF_POLL_GAP_US 50000 // a sensor is asked for a frame only from this long after its last one (or at INT)

// ---- IMU ----
#define MPU_ADDR_PRIMARY    0x68
#define MPU_ADDR_SECONDARY  0x69
#define IMU_INTERVAL_US     5000
#define GYRO_LSB_PER_DPS    65.5f
#define ACCEL_LSB_PER_G     16384.0f
#define UP_ALPHA            0.002f     // re-estimation rate of the up direction while the robot stands still
#define IMU_MOVE_DPS        8.0f       // a yaw rate above this is a real turn even without wheel ticks (lifted)
#define IMU_SPIKE_DPS       20.0f      // a sample this far from its neighbours is a read error: replaced
#define GYRO_CAL_SAMPLES    500
#define GYRO_BIAS_ALPHA     0.002f     // bias re-estimation rate while the robot stands still

// ---- ToF geometry ----
// How the sensor board is turned, seen from in front of the sensor: where its pin row is. Each turn gives one
// zone order (checked on the Robofriend with the pins on top: column 0 looks lowest, row 0 looks left):
//   pins on top:      turned (rows run left-right), row0Top false   (chest lid, up to firmware 0.8.6)
//   pins at bottom:   turned,                       row0Top true    (the planned sensor head)
//   pins left:        upright (as in Pololu's drawing), row0Top false
//   pins right:       upright,                      row0Top true
// Only these four are possible (a board cannot be mirrored), so the left/right order follows from the other two
// (zoneDir). The floor fit tests all four turns at every start: a remounted sensor is found by itself and
// stored in /floor.bin. The two values below are the first guess only.
#define TOF_ROW0_IS_TOP        false   // first guess: pins on top
#define TOF_TRANSPOSED         true
#define DEF_TOF_COL0_IS_LEFT   true    // false mirrors left/right in all four turns; only if the paper test fails
// How the sensor is mounted (pitch + = tilted up). On the Robofriend it sits on the chest lid, which sits a little
// differently each time: these values are only the first reference. Every good fit becomes the new reference
// (stored in /floor.bin). A fit is used if it is
//   good:            at least FLOOR_GOOD_ZONES floor zones on FLOOR_GOOD_LINES lines, flat (FLOOR_RMS_MAX_MM),
//                    within the broad limits below; or
//   near_reference:  fewer zones, but within FLOOR_REF_*_TOL of the reference. (On the homebase only three
//                    lines see the floor, close to each other: a few mm of noise tilt such a plane by 4 deg.)
// Otherwise it is reported (fit_rejected, with the reason) and tried again while the robot stands still; the
// robot does not drive by itself until a plane is used. It never drives with an assumed one.
// The side sensors (hardware/tof_mount/README.md): right of the forward sensor looking right, and (planned)
// left looking left, both turned with the pins at the bottom (TOF_ROW0_IS_TOP). x, y: from the middle of the
// wheel axle, y + = left; z above the floor. Height, pitch, roll and the turn of the board come from the side
// floor fit once it has run on free floor (stored in /side.bin); the yaw from "yawcal". These are the start.
#define TOF_RIGHT_X_MM         45.0f
#define TOF_RIGHT_Y_MM         -200.0f
#define TOF_LEFT_X_MM          45.0f
#define TOF_LEFT_Y_MM          200.0f
#define TOF_SIDE_Z_MM          400.0f
#define TOF_SIDE_PITCH_DEG     -12.0f
#define TOF_SIDE_ROW0_TOP      true     // pins at the bottom
#define TOF_SIDE_TRANSPOSED    true
// Floor fit of a side sensor. Beside a wall only the floor up to the wall is in view, so fewer lines are
// asked for than in front. A side sensor never stops the robot: without a fit its reference is used.
#define SIDE_HEIGHT_MIN_MM     300.0f
#define SIDE_HEIGHT_MAX_MM     550.0f
#define SIDE_PITCH_MIN_DEG     -35.0f
#define SIDE_PITCH_MAX_DEG     -2.0f
#define SIDE_ROLL_TOL_DEG      6.0f
#define SIDE_GOOD_ZONES        16
#define SIDE_GOOD_LINES        3
#define SIDE_RETRY_MS          30000    // no fit used yet: tried again this often while the robot stands still
#define SIDE_CAL_STALE_DEG     1.5f     // pitch or roll this far from the yaw calibration: calibrate again
// Yaw calibration of a side sensor ("yawcal"): drive straight beside a straight wall, at least
// YAWCAL_MIN_SPAN_MM along it. The distances to the wall give its true direction, the wall lines seen give the
// direction the sensor believes; the difference is the yaw error.
#define YAWCAL_STOP_MM         2500.0f  // ends by itself after this much driving
#define YAWCAL_MIN_SPAN_MM     1200.0f
#define YAWCAL_MAX_N           400
#define YAWCAL_RMS_MAX_MM      15.0f
#define YAWCAL_SIGMA_MAX_DEG   0.5f
#define YAWCAL_MAX_CHANGE_DEG  10.0f
#define YAWCAL_TURN_DPS        3.0f     // frames taken while turning faster are left out
#define SWALL_Z_MIN_MM         100.0f   // wall points of a side frame: height band and range
#define SWALL_Z_MAX_MM         600.0f
#define SWALL_RANGE_MM         2500.0f
#define SWALL_TOL_MM           25.0f
#define SWALL_MIN_PTS          12
#define SWALL_MIN_SPAN_MM      300.0f
#define SWALL_RMS_MAX_MM       12.0f
#define TOF_MOUNT_HEIGHT_MM    468.0f   // 47 cm, tape measure
#define TOF_MOUNT_PITCH_DEG    -35.0f   // fitted on 2026-12-16 (it was -24 on 2026-12-14: the lid)
#define FLOOR_HEIGHT_MIN_MM    380.0f
#define FLOOR_HEIGHT_MAX_MM    560.0f
#define FLOOR_PITCH_MIN_DEG    -50.0f
#define FLOOR_PITCH_MAX_DEG    -10.0f
#define FLOOR_ROLL_TOL_DEG     4.0f
#define FLOOR_GOOD_ZONES       24
#define FLOOR_GOOD_LINES       4
#define FLOOR_RMS_MAX_MM       12.0f
#define FLOOR_REF_HEIGHT_TOL_MM 25.0f
#define FLOOR_REF_PITCH_TOL_DEG 2.5f
#define FLOOR_RETRY_MS         5000     // no plane: try again after this long ...
#define FLOOR_RETRY_FAST_N     12       // ... this many times, then every
#define FLOOR_RETRY_SLOW_MS    30000
#define DEF_TOF_OFFSET_X_MM        45.0f   // ToF distance in front of the wheel-axle centre

// ---- Obstacles ----
#define DEF_ROBOT_HALF_WIDTH_MM   190.0f   // Robofriend: 38 cm over the wheels
#define CORRIDOR_MARGIN_MM    30.0f
#define FLOOR_TOL_MM          20.0f    // floor noise band (+3 % of range)
#define OBST_MIN_Z_MM         30.0f    // points higher than this above the floor are obstacles
#define OBST_MAX_Z_MM         400.0f   // ignore things above robot height
#define DEF_OBST_STOP_MM          250.0f
#define OBST_REACTION_S       0.4f
#define OBST_HYST_MM          80.0f
// Closed doors on the route (DOOR lines in /nav.txt): wait farther away, out of the way of a door that swings open.
#define DOOR_LOOK_MM          3000.0f  // look for doors this far ahead on the route
#define DOOR_POSE_TOL_MM      400.0f   // what is measured up to this far behind the door's place counts as the door
#define DOOR_FACING_COS       0.82f    // only a door straight ahead (35 deg)
#define TOF_STALE_MS          600

// ---- Cliff / stairs ----
#define CLIFF_DROP_MM         45.0f    // a ray that lands lower than this below the floor = drop-off
#define DEF_CLIFF_STOP_MM         200.0f   // stop if the last visible floor point is closer than this
#define CLIFF_HYST_MM         60.0f
#define CLIFF_MIN_ZONES       2        // zones needed to confirm a drop-off
#define CLIFF_LOOK_MM         1200.0f  // "no return" zones count only if the floor would be this close

// ---- Control ----
#define CONTROL_PERIOD_MS   20
#define WHEEL_KP            0.4f       // PWM per mm/s
#define WHEEL_KI            1.5f
#define WHEEL_INTEG_MAX     40.0f
#define STALL_TIME_S        1.5f
#define ACC_V               300.0f     // mm/s^2
#define ACC_V_DECEL         600.0f
#define ACC_W               4.0f       // rad/s^2
#define ACC_W_DECEL         8.0f

// ---- Navigation ----
#define PATH_SPACING_MM     50.0f
#define DEF_V_CRUISE_MM_S       100.0f   // Robofriend: about 150 mm/s per wheel at full speed ("D 255"): keep headroom for the controller
#define V_MIN_MM_S          60.0f
#define W_MAX               0.8f       // 0.8 rad/s = 136 mm/s per wheel at a 340 mm wheel base
#define DEF_LOOKAHEAD_MIN_MM    150.0f
#define LOOKAHEAD_MAX_MM    350.0f
#define LOOKAHEAD_GAIN      1.0f
#define ROT_ENTER_RAD       (60.0f * DEG_TO_RAD)
#define ROT_EXIT_RAD        (15.0f * DEG_TO_RAD)
#define ROT_MIN_W           0.3f
#define ROT_MAX_W           0.7f
#define ROT_KP              2.0f
#define ARRIVE_TOL_MM       40.0f
#define ALIGN_TOL_RAD       (4.0f * DEG_TO_RAD)
#define DEF_SNAP_POSE_TO_MARK   true       // on arrival, assume the exact location (not with guide surfaces)
#define DEF_V_TELEOP            100.0f
#define DEF_W_TELEOP            0.5f

// ---- Manual override / rejoin ----
#define DEF_OVERRIDE_RESUME_MS      3000   // auto-resume this long after you stop (only if you drove)
#define REJOIN_BACK_PTS         10     // path points behind progress that may be rejoined (0.5 m)
#define REJOIN_WINDOW_PTS       80     // path points ahead that may be rejoined (4 m)
#define REJOIN_MAX_DIST_MM      2000.0f
#define FOLLOW_MAX_DEVIATION_MM 600.0f // abort if the robot is this far off the path (not rejoining)
#define NAV_SNAP_MM             800.0f // map routes: the robot may be this far from the nearest path
#define NAV_AT_MM               200.0f // the robot counts as standing on a map location within this distance

// ---- Pose correction while driving against the guide surfaces of the map (guide_fix.h) ----
#define DEF_GUIDE_ON            true       // setting "guideOn"; does nothing without GUIDE lines in nav.txt
#define DEF_SIDE_GUIDE_ON       true       // setting "sideGuideOn": the side sensors take part (with guideOn)
#define GUIDE_STEP_MM           30.0f      // "guide_step" event (for the robot log): a correction larger than this
#define GUIDE_FOUND_MM          2000.0f    // "guide_found" event: first correction after this distance without one

// ---- Storage (limits shared with the floor-plan editor: nav_limits.h) ----
#define MAX_POINTS NAV_MAX_ROUTE_PTS   // 75 m at 50 mm spacing
#define MAX_MARKS  NAV_MAX_NODES       // marks of a taught route = locations of the map
#define MAX_MARKS_V4 16                // path.bin written by firmware 0.4 and older

// ============================================================================
// TYPES
// ============================================================================

struct Pose { float x, y, th; };                       // mm, mm, rad (th unwrapped)
typedef NavPt Pt;                                      // mm (same type as the map graph uses)
struct Mark {
  char     name[NAV_MAX_NAME_BYTES + 1];
  uint16_t idx;
  float    x, y, th;
};

struct PathData {
  uint32_t magic;
  uint16_t nPts;
  uint8_t  nMarks;
  uint8_t  runs;
  Pt       pts[MAX_POINTS];
  Mark     marks[MAX_MARKS];
};
#define PATH_MAGIC 0x5041544A
// path.bin of firmware 0.6 and older: every mark also held a wall scan (centre + up to 6 lines)
#define PATH_MAGIC_V6 0x50415449
#define MARK_V6_BYTES 140             // sizeof(Mark) of 0.6: name 16, idx 2 (+2), x y th 12, cx cy 8, nLines 1 (+3), 6 x 16

// Where the robot is going: a location of the map graph or a mark of the taught route
struct Goal { char name[NAV_MAX_NAME_BYTES + 1]; float x, y, th; bool hasTh; int node; };

struct Params {
  uint32_t magic;
  float    mmPerTick[2];
  float    wheelBase;
  float    k[2];
  float    db[2];
  int8_t   encSign[2];
  int8_t   yawSign;
  uint8_t  calibrated;
};
#define PARAMS_MAGIC 0x52424F54

struct FloorModel {
  bool     fitted;
  bool     row0Top;       // elevation index 0 is the top one
  bool     transposed;    // sensor turned 90 deg: elevation index = column, azimuth index = row
  float    n[3];          // unit normal of the floor, sensor frame, pointing up
  float    h0;            // sensor height above the floor (mm)
  float    xh[3], yh[3];  // robot-frame axes (forward, left) in the sensor frame
  uint64_t floorMask;     // zones that saw the floor during calibration
  uint8_t  rows;          // elevation lines with floor zones (fit)
  float    rms;           // mm, distance of the floor zones from the plane (fit)
};

// The reference for the floor fit (see TOF_MOUNT_*), stored in /floor.bin
struct FloorRef {
  uint32_t magic;
  float    h0, pitchDeg;
  uint8_t  row0Top, transposed, unused[2];
};
#define FLOOR_REF_MAGIC 0x464C5231

struct Settings {
  uint32_t magic;
  float    vCruise, vTeleop, wTeleop, lookahead, obstStop, cliffStop, halfWidth, tofOffsetX;
  uint16_t resumeMs;
  uint8_t  cliffOn, col0Left, guideOn, sideGuideOn, snap, motorInvL, motorInvR;
};
#define SETTINGS_MAGIC    0x53455439
#define SETTINGS_MAGIC_V8 0x53455438   // firmware 0.7 to 0.9.1: the same layout; sideGuideOn was unused (0)
#define SETTINGS_MAGIC_V7 0x53455437   // firmware 0.6.1: the same layout; guideOn / sideGuideOn were the wall sweeps
#define SETTINGS_MAGIC_V6 0x53455436   // firmware 0.6.0: the same layout
#define SETTINGS_MAGIC_V4 0x53455435   // firmware 0.4: the same layout followed by 196 bytes of WiFi settings
#define SETTINGS_V4_EXTRA 196

// ST_SCAN (wall sweep) is no longer used; it keeps its number for the hub and the sensor recordings
enum State { ST_IDLE, ST_TEACH, ST_FOLLOW, ST_ALIGN, ST_OVERRIDE, ST_SCAN, ST_CAL, ST_MANUAL };
static const char* STATE_NAMES[] = {"IDLE", "TEACH", "FOLLOW", "ALIGN", "OVERRIDE", "SCAN", "CAL", "MANUAL"};

struct Debounce { float hist[5]; int n; bool active; };

// ============================================================================
// GLOBALS
// ============================================================================

static Params   P;
static PathData path;     // active trained path
static PathData rec;      // recording buffer
static bool     recMerge = false;

static Pose     pose = {0, 0, 0};
static Pose     rawPose = {0, 0, 0};       // odometry + gyro only, never corrected or set (for recordings)
static float    yawRef = 0;
// After a reset on the way (brownout, crash) the robot is not on the homebase. 1: the position before the reset was
// restored, 2: it is not known. Until "confirm" or "at" it takes no goal.
static uint8_t  poseUnsure = 0;
static int32_t  lastTicks[2] = {0, 0};
static float    vMeas[2] = {0, 0};
static float    tgt[2]   = {0, 0};
static float    cmdV = 0, cmdW = 0, rampV = 0, rampW = 0;
static float    teleV = 0, teleW = 0;
static bool     openLoop = false;
static float    olPwm[2] = {0, 0};
static float    integ[2] = {0, 0};
static float    stallT[2] = {0, 0};
static bool     stalled = false;
static float    stillTime = 0;
static float    lastDistTest = 0;

static State    state = ST_IDLE;
static int      curIdx = 0;
static int      navMark = -1, navTarget = 0, navDir = 0;
static bool     rotating = false;
static bool     waitingPrinted = false;
static bool     rejoining = false;

// Manual override
static bool     overrideMoved = false;
static uint32_t autoResumeAt = 0;

// Obstacle / cliff state (control side)
static Debounce dbObst  = {{9999, 9999, 9999, 9999, 9999}, 0, false};
static Debounce dbCliff = {{9999, 9999, 9999, 9999, 9999}, 0, false};
static uint32_t tofSeqSeen = 0;
static bool     tofStale = true;
static float    obstThr = 0;                  // stop distance in use (mm), for the events

// Sensors
SparkFun_VL53L5CX sensor;                      // forward
VL53L5CX_ResultsData measurementData;
#define SIDE_N 2                               // side sensors: 0 = right, 1 = left
#define TOF_N  (1 + SIDE_N)                    // ToF sensor k: 0 = forward, 1 + side
static const char* const SIDE_NAME[SIDE_N] = {"right", "left"};
SparkFun_VL53L5CX sideDev[SIDE_N];             // only with the two-sensor wiring
VL53L5CX_ResultsData sideData[SIDE_N];
static bool tofOnBus1 = false;                 // the forward sensor is on Wire1 (two-sensor wiring), not on Wire
static bool sideOn[SIDE_N] = {false, false};
static inline int sideCount() { int n = 0; for (int k = 0; k < SIDE_N; k++) n += sideOn[k]; return n; }
static bool tofIntOk[TOF_N] = {false, false, false};     // INT of sensor k is wired and works
static volatile uint32_t g_intUs[TOF_N] = {0, 0, 0};     // micros() of the last INT edge
static volatile uint32_t g_intN[TOF_N] = {0, 0, 0};      // INT edges since the start
static volatile int32_t  g_tofLagUs[TOF_N] = {-1, -1, -1};   // last frame: from INT to its transfer (-1: no INT)
static volatile uint32_t g_tofFrames[TOF_N] = {0, 0, 0};     // frames read since the start
static uint32_t          tofReadAtUs[TOF_N] = {0, 0, 0};     // start of the last frame transfer (ToF reads only)
static volatile uint32_t g_tofBeat = 0;        // millis() of the last round of the ToF task
static TaskHandle_t tofTaskH = nullptr;
#ifdef VL53L5CX_MAX_RESULTS_SIZE
static_assert(VL53L5CX_MAX_RESULTS_SIZE == 316, "the VL53L5CX_DISABLE_* flags of platformio.ini are missing");
#endif
static volatile uint32_t g_tofReadUs = 0;      // longest transfer of a sensor frame since the last status
MPU6050 imu(MPU_ADDR_PRIMARY);
static bool imuAvailable = false;
static bool tofAvailable = false;

// Shared between sensor task (core 0) and control loop (core 1), protected by g_mux
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    g_yaw = 0;            // unwrapped gyro yaw (rad), sensor frame
static volatile bool     g_robotStill = false;
static volatile bool     g_i2cQuiet = false;     // set before a restart: the sensor task leaves the I2C bus alone
static volatile bool     g_otaActive = false;    // firmware update over WiFi in progress
static volatile float    g_tofMinMm = 9999;    // nearest obstacle ahead (forward distance)
static volatile int      g_obstZone = -1;      // ... its zone (row * 8 + column), the number of obstacle zones,
static volatile int      g_obstN = 0;          //     its height above the floor and side offset (+ = left), mm
static volatile float    g_obstZ = 0, g_obstY = 0;
static volatile float    g_cliffMm = 9999;     // nearest drop-off ahead (distance of last visible floor)
static volatile float    g_tofYaw = 0;         // gyro yaw at the time of the last ToF frame
static volatile uint32_t g_frameUs[3] = {0, 0, 0};   // micros() in the middle of each sensor's last frame
static volatile uint32_t g_tofSeq = 0;
static volatile uint32_t g_tofLastMs = 0;
static volatile uint16_t g_tofSnap[64];
static volatile uint8_t  g_tofSt[64];
static volatile bool     g_tofRec = false;     // "tofrec on": every ToF frame is sent to the hub
static volatile uint32_t g_sideSeq[SIDE_N];    // the side sensors' last frames (not used for driving yet)
static volatile uint32_t g_sideLastMs[SIDE_N];
static volatile uint16_t g_sideSnap[SIDE_N][64];
static volatile uint8_t  g_sideSt[SIDE_N][64];
static volatile float    g_sideYaw[SIDE_N];
static FloorModel        fm;                   // written by control side, copied by sensor task

// IMU filter state (sensor task only)
static float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
static float upX = 0, upY = 0, upZ = 1;          // unit "up" vector in the sensor frame (from the accelerometer)
static unsigned long lastImuUs = 0;
static float yawAccum = 0;
// The last 64 gyro headings (every 5 ms: 0.32 s), to take the heading at the time a ToF frame was measured
#define YAW_HIST 64
static uint32_t yawHistUs[YAW_HIST];
static float    yawHist[YAW_HIST];
static int      yawHistN = 0;                  // entries written so far (the ring wraps)
static volatile float g_yawRate = 0;            // rad/s, for "imu"
static uint8_t  imuAddr = MPU_ADDR_PRIMARY;
static int16_t  gyroHist[2][3];                 // the two previous gyro samples (spike filter)
static volatile uint32_t g_imuReads = 0, g_imuReadErr = 0, g_imuSpikes = 0;
static volatile float    g_imuNoise2 = 0;       // mean square of the yaw rate while standing still (rad/s)^2

// Pose correction against the guide surfaces (guide_fix.h)
// On the heap: the static RAM segment of the ESP32 is too small for all large buffers. Allocated in setup()
// (allocBuffers), NOT in a global initializer: those run before the ESP32 has released all of its RAM, and
// 34 KB there left too little for the main task (boot loop "assert failed: esp_startup_start_app_common").
static GuideFix* gf = nullptr;
static uint32_t  gfSeqSeen = 0;
static float     gfSumMm = 0;                  // all corrections added up: grows fast if they fight each other
static uint32_t  gfMaxUs = 0;                  // longest gfFrame() call (main loop time, "guide" shows it)

// Runtime settings: defaults come from the DEF_* constants above, editable in the voice assistant
static Settings cfg;
#define V_CRUISE_MM_S       (cfg.vCruise)
#define V_TELEOP            (cfg.vTeleop)
#define W_TELEOP            (cfg.wTeleop)
#define LOOKAHEAD_MIN_MM    (cfg.lookahead)
#define OBST_STOP_MM        (cfg.obstStop)
#define CLIFF_STOP_MM       (cfg.cliffStop)
#define ROBOT_HALF_WIDTH_MM (cfg.halfWidth)
#define TOF_OFFSET_X_MM     (cfg.tofOffsetX)
#define OVERRIDE_RESUME_MS  (cfg.resumeMs)
#define SNAP_POSE_TO_MARK   (cfg.snap)
#define TOF_COL0_IS_LEFT    (cfg.col0Left)

// Event log (sent to the hub)
#define EV_N   24
#define EV_LEN 300                     // = the buffer of emit(): lines are never cut
static char evBuf[EV_N][EV_LEN];
static volatile uint32_t evSeq = 0;

// Versions of the data the hub caches
static uint32_t pathVer = 1, hitVer = 0;     // hitVer: wall points matched to guide surfaces

// Navigation graph drawn in the floor-plan editor (/nav.txt, uploaded through the hub link)
static NavGraph nav;
static bool     navLoaded = false;
static uint32_t navCrc = 0;                  // CRC32 of /nav.txt: the hub compares it with its export
static uint32_t navGridBytes = 0;            // size of /grid.bin, 0 = none
static volatile bool g_navReloadReq = false;

// The route the follower drives: the taught route (path.pts) or a route over the map graph (mapRoute)
static Pt*      mapRoute = nullptr;                                // on the heap, see gf
static Pt*      route = nullptr;
static int      routeN = 0;
static Goal     goal = {"", 0, 0, 0, false, -1};
static bool     navOnMap = false;            // the current / last goto used the map graph
static bool     mapRouteShown = false;       // a map route is in progress: the hub gets it instead of the taught route
static bool     curIdxStale = false;         // curIdx no longer says where the robot is on the taught route
static int      navAt = -1;                  // map location the robot stands on, -1 = somewhere else

// Hand-over between the link task and the control loop (the link task never runs control logic)
static volatile int  g_busyDepth = 0;
static volatile bool g_abortReq = false;
static volatile char g_pendingKey = 0;
static char          pendingCmd[96];
static volatile bool pendingHas = false;
static volatile bool g_settingsDirty = false;
static volatile bool g_rebootReq = false;
static uint32_t      g_rebootAt = 0;
static uint32_t      webKeyDeadline = 0;
static uint32_t      manualIdleSince = 0;

static void printWifi();

// ============================================================================
// HELPERS
// ============================================================================

static void logPush(const char* s) {
  uint32_t n = evSeq;
  strncpy(evBuf[n % EV_N], s, EV_LEN - 1);
  evBuf[n % EV_N][EV_LEN - 1] = 0;
  evSeq = n + 1;
}

static void emit(const char* fmt, ...) {
  char buf[300];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.println(buf);
  logPush(buf);
}

#include "diag.h"                          // reset reason, breadcrumb, stored crash, memory figures

static inline float wrapPi(float a) {
  while (a > PI) a -= TWO_PI;
  while (a < -PI) a += TWO_PI;
  return a;
}
static inline float hyp(float dx, float dy) { return sqrtf(dx * dx + dy * dy); }
static inline float dist2(float x1, float y1, float x2, float y2) {
  float dx = x1 - x2, dy = y1 - y2;
  return dx * dx + dy * dy;
}
static inline float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static bool saveBlob(const char* fn, const void* d, size_t n) {
  File f = LittleFS.open(fn, "w");
  if (!f) return false;
  size_t w = f.write((const uint8_t*)d, n);
  f.close();
  return w == n;
}
static size_t blobSize(const char* fn) {
  File f = LittleFS.open(fn, "r");
  if (!f) return 0;
  size_t n = f.size();
  f.close();
  return n;
}
// Reads the first n bytes of a file that is exactly fileSize bytes long
static bool loadBlob(const char* fn, void* d, size_t n, size_t fileSize) {
  File f = LittleFS.open(fn, "r");
  if (!f) return false;
  if ((size_t)f.size() != fileSize || n > fileSize) { f.close(); return false; }
  size_t r = f.read((uint8_t*)d, n);
  f.close();
  return r == n;
}
static bool loadBlob(const char* fn, void* d, size_t n) { return loadBlob(fn, d, n, n); }

static uint32_t crc32buf(const uint8_t* d, size_t n) {       // standard CRC-32 (zlib.crc32 in Python)
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

static void paramsDefaults() {
  memset(&P, 0, sizeof(P));
  P.magic = PARAMS_MAGIC;
  float mm = PI * WHEEL_DIAMETER_MM / TICKS_PER_WHEEL_REV;
  P.mmPerTick[0] = P.mmPerTick[1] = mm;
  P.wheelBase = WHEEL_BASE_MM;
  P.k[0] = P.k[1] = 2.7f;            // ticks/s per speed unit; Robofriend: ~600 ticks/s at 255. "cal" measures it
  P.db[0] = P.db[1] = 35.0f;
  P.encSign[0] = P.encSign[1] = 1;
  P.yawSign = 1;
  P.calibrated = 0;
}

static void settingsDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = SETTINGS_MAGIC;
  cfg.vCruise = DEF_V_CRUISE_MM_S;
  cfg.vTeleop = DEF_V_TELEOP;
  cfg.wTeleop = DEF_W_TELEOP;
  cfg.lookahead = DEF_LOOKAHEAD_MIN_MM;
  cfg.obstStop = DEF_OBST_STOP_MM;
  cfg.cliffStop = DEF_CLIFF_STOP_MM;
  cfg.halfWidth = DEF_ROBOT_HALF_WIDTH_MM;
  cfg.tofOffsetX = DEF_TOF_OFFSET_X_MM;
  cfg.resumeMs = DEF_OVERRIDE_RESUME_MS;
  cfg.cliffOn = 1;
  cfg.col0Left = DEF_TOF_COL0_IS_LEFT ? 1 : 0;
  cfg.guideOn = DEF_GUIDE_ON ? 1 : 0;
  cfg.sideGuideOn = DEF_SIDE_GUIDE_ON ? 1 : 0;
  cfg.snap = DEF_SNAP_POSE_TO_MARK ? 1 : 0;
  cfg.motorInvL = DEF_MOTOR_L_INVERT ? 1 : 0;
  cfg.motorInvR = DEF_MOTOR_R_INVERT ? 1 : 0;
}

// Returns 1 = loaded, 2 = loaded from a firmware 0.4 file (the WiFi fields at its end are dropped),
// 3 = loaded from a firmware 0.6 file (wall sweep switches replaced by the guide correction, on),
// 4 = loaded from a firmware 0.7 to 0.9.1 file (side corrections on), 0 = defaults
static int loadSettings() {
  settingsDefaults();
  Settings t;
  size_t n = blobSize("/settings.bin");
  if (n == sizeof(t) && loadBlob("/settings.bin", &t, sizeof(t), sizeof(t)) && t.magic == SETTINGS_MAGIC) {
    cfg = t;
    return 1;
  }
  if (n == sizeof(t) && t.magic == SETTINGS_MAGIC_V8) {
    cfg = t;
    cfg.magic = SETTINGS_MAGIC;
    cfg.sideGuideOn = DEF_SIDE_GUIDE_ON ? 1 : 0;
    return 4;
  }
  if (n == sizeof(t) && (t.magic == SETTINGS_MAGIC_V7 || t.magic == SETTINGS_MAGIC_V6)) {   // (t was read above)
    cfg = t;
    cfg.magic = SETTINGS_MAGIC;
    cfg.guideOn = DEF_GUIDE_ON ? 1 : 0;
    cfg.sideGuideOn = DEF_SIDE_GUIDE_ON ? 1 : 0;
    return 3;
  }
  if (n == sizeof(t) + SETTINGS_V4_EXTRA && loadBlob("/settings.bin", &t, sizeof(t), n) &&
      t.magic == SETTINGS_MAGIC_V4) {
    cfg = t;
    cfg.magic = SETTINGS_MAGIC;
    cfg.guideOn = DEF_GUIDE_ON ? 1 : 0;
    cfg.sideGuideOn = DEF_SIDE_GUIDE_ON ? 1 : 0;
    return 2;
  }
  return 0;
}

// Writes the settings and reads them back: a setting that is not stored is reported, not lost silently
static void saveSettings() {
  Settings back;
  if (!saveBlob("/settings.bin", &cfg, sizeof(cfg)) || !loadBlob("/settings.bin", &back, sizeof(back)) ||
      memcmp(&back, &cfg, sizeof(cfg)))
    emit("{\"error\":\"settings_save_failed\"}");
  else
    emit("{\"event\":\"settings_saved\",\"obstStop\":%.0f,\"vCruise\":%.0f}", cfg.obstStop, cfg.vCruise);
}

static FloorRef floorRef;

static void floorRefDefaults() {
  memset(&floorRef, 0, sizeof(floorRef));
  floorRef.magic = FLOOR_REF_MAGIC;
  floorRef.h0 = TOF_MOUNT_HEIGHT_MM;
  floorRef.pitchDeg = TOF_MOUNT_PITCH_DEG;
  floorRef.row0Top = TOF_ROW0_IS_TOP ? 1 : 0;
  floorRef.transposed = TOF_TRANSPOSED ? 1 : 0;
}

static bool loadFloorRef() {
  floorRefDefaults();
  FloorRef t;
  if (loadBlob("/floor.bin", &t, sizeof(t)) && t.magic == FLOOR_REF_MAGIC) { floorRef = t; return true; }
  return false;
}

// ============================================================================
// MOTORS: drive commands on the USB serial port
//   motorSet(i, v)   sets wheel i (0 = left, 1 = right) to -255..255
//   motorsFlush()    sends the line when needed
//   motorsStop()     stops both wheels immediately
// ============================================================================

static int      usbCmd[2]  = {0, 0};      // wanted speed per wheel (0 = left, 1 = right), -255..255
static int      usbSent[2] = {0, 0};      // what the controller was last told
static bool     usbEverSent = false;
static uint32_t usbLastMs = 0;
static uint32_t usbCount = 0;
static char     usbLast[40] = "";

static void motorSet(int i, float v) {
  if (v > PWM_MAX) v = PWM_MAX;
  if (v < -PWM_MAX) v = -PWM_MAX;
  bool inv = (i == 0) ? (cfg.motorInvL != 0) : (cfg.motorInvR != 0);
  int s = (int)lroundf(v);
  usbCmd[i] = inv ? -s : s;
}

// Sends "D <left> <right> <duration>" when needed, on a line of its own even if a console message is being
// printed. Never blocks: if the serial buffer is full it retries next tick.
//  - a changed command is sent at most every USB_MOTOR_MIN_INTERVAL_MS, but a stop is sent at once
//  - an unchanged command is re-sent as a keep-alive (every half step, or USB_MOTOR_REFRESH_MS if continuous)
static void motorsFlush(bool force) {
  uint32_t now = millis();
  bool changed = !usbEverSent || usbCmd[0] != usbSent[0] || usbCmd[1] != usbSent[1];
  bool stop = (usbCmd[0] == 0 && usbCmd[1] == 0);
  if (changed) {
    if (!(force || stop || now - usbLastMs >= USB_MOTOR_MIN_INTERVAL_MS)) return;
  } else {
    if (USB_MOTOR_DURATION_MS > 0 && stop) return;                 // nothing moving: nothing to keep alive
    uint32_t refresh = (USB_MOTOR_DURATION_MS > 0) ? USB_MOTOR_DURATION_MS / 2 : USB_MOTOR_REFRESH_MS;
    if (now - usbLastMs < refresh) return;
  }
  int first  = USB_MOTOR_SWAP_LR ? usbCmd[1] : usbCmd[0];
  int second = USB_MOTOR_SWAP_LR ? usbCmd[0] : usbCmd[1];
  char buf[40];
  int n = snprintf(buf, sizeof(buf), "\nD %d %d %d\n", first, second, (int)USB_MOTOR_DURATION_MS);
  if (n <= 0 || Serial.availableForWrite() < n) return;
  Serial.write((const uint8_t*)buf, (size_t)n);
  usbSent[0] = usbCmd[0]; usbSent[1] = usbCmd[1];
  usbEverSent = true;
  usbLastMs = now;
  usbCount++;
  snprintf(usbLast, sizeof(usbLast), "D %d %d %d", first, second, (int)USB_MOTOR_DURATION_MS);
}

static void motorsBegin() {
  usbCmd[0] = usbCmd[1] = 0;
  motorsFlush(true);                                               // "D 0 0 0"
}
static void motorsStop() { usbCmd[0] = usbCmd[1] = 0; motorsFlush(true); }
static void printMotors() {
  emit("{\"motors\":\"usb\",\"last\":\"%s\",\"sent\":%lu,\"duration_ms\":%d}",
       usbLast, (unsigned long)usbCount, (int)USB_MOTOR_DURATION_MS);
}

// ============================================================================
// ENCODERS: x4 quadrature, interrupt based (src/encoders.h)
// ============================================================================

static inline int32_t ticks(int i) { return (int32_t)P.encSign[i] * enc[i].count; }

// ============================================================================
// IMU: heading = gyro rate about the vertical, integrated. Works in any mounting position of the MPU6050:
// the "up" direction in the sensor frame comes from the accelerometer (averaged at boot, refined while the
// robot stands still), and the yaw rate is the gyro vector projected onto it. While the robot stands still
// (no encoder ticks, no drive command) the heading is held and the gyro bias is re-estimated.
// ============================================================================

static bool imuRead(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz);

static void calibrateGyro() {
  long sx = 0, sy = 0, sz = 0;
  float ux = 0, uy = 0, uz = 0;
  int16_t ax, ay, az, gx, gy, gz;
  int n = 0;
  for (int i = 0; i < GYRO_CAL_SAMPLES; i++) {
    delay(2);
    if (!imuRead(ax, ay, az, gx, gy, gz)) continue;
    sx += gx; sy += gy; sz += gz;
    ux += ax; uy += ay; uz += az;
    n++;
  }
  if (n < GYRO_CAL_SAMPLES / 2) return;
  gyroBiasX = (float)sx / n;
  gyroBiasY = (float)sy / n;
  gyroBiasZ = (float)sz / n;
  for (int i = 0; i < 3; i++) gyroHist[0][i] = gyroHist[1][i] = (int16_t)lroundf(i == 0 ? gyroBiasX : i == 1 ? gyroBiasY : gyroBiasZ);
  float l = sqrtf(ux * ux + uy * uy + uz * uz);
  if (l > 1.0f) { upX = ux / l; upY = uy / l; upZ = uz / l; }
}

static inline int16_t med3(int16_t a, int16_t b, int16_t c) { return max(min(a, b), min(max(a, b), c)); }

// One sample: accelerometer and gyro. Unlike getMotion6(), a failed or short I2C read is detected (the library
// would hand out the previous buffer contents as a new sample).
static bool imuRead(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz) {
  uint8_t b[14];
  g_imuReads = g_imuReads + 1;
  if (I2Cdev::readBytes(imuAddr, 0x3B, 14, b) != 14) { g_imuReadErr = g_imuReadErr + 1; return false; }
  ax = (int16_t)((b[0] << 8) | b[1]);  ay = (int16_t)((b[2] << 8) | b[3]);  az = (int16_t)((b[4] << 8) | b[5]);
  gx = (int16_t)((b[8] << 8) | b[9]);  gy = (int16_t)((b[10] << 8) | b[11]); gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

static void updateImu() {
  unsigned long now = micros();
  if ((now - lastImuUs) < IMU_INTERVAL_US) return;
  int16_t ax, ay, az, g[3];
  if (!imuRead(ax, ay, az, g[0], g[1], g[2])) return;   // retried next round; the next good sample covers the gap
  float dt = (now - lastImuUs) * 1e-6f;
  lastImuUs = now;
  if (dt > 0.1f) dt = 0.1f;

  // Spike filter: median of this and the two previous samples, per axis (delays a real turn by one sample)
  const int16_t spike = (int16_t)(IMU_SPIKE_DPS * GYRO_LSB_PER_DPS);
  int16_t m[3];
  bool spiked = false;
  for (int i = 0; i < 3; i++) {
    m[i] = med3(g[i], gyroHist[0][i], gyroHist[1][i]);
    if (abs((int)g[i] - (int)m[i]) > spike) spiked = true;
    gyroHist[1][i] = gyroHist[0][i];
    gyroHist[0][i] = g[i];
  }
  if (spiked) g_imuSpikes = g_imuSpikes + 1;
  int16_t gx = m[0], gy = m[1], gz = m[2];

  const float k = DEG_TO_RAD / GYRO_LSB_PER_DPS;
  float rate = (((float)gx - gyroBiasX) * upX + ((float)gy - gyroBiasY) * upY + ((float)gz - gyroBiasZ) * upZ) * k;
  // Standing still = no wheel ticks, no drive command, and no clear rotation (the robot may be lifted and turned)
  bool still = g_robotStill && fabsf(rate) < IMU_MOVE_DPS * DEG_TO_RAD;
  if (still) {
    g_imuNoise2 = g_imuNoise2 + 0.01f * (rate * rate - g_imuNoise2);
    // Zero-velocity update: gyro bias and the up direction, re-estimated while the robot stands still
    gyroBiasX += GYRO_BIAS_ALPHA * ((float)gx - gyroBiasX);
    gyroBiasY += GYRO_BIAS_ALPHA * ((float)gy - gyroBiasY);
    gyroBiasZ += GYRO_BIAS_ALPHA * ((float)gz - gyroBiasZ);
    float l = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
    if (l > 0.5f * ACCEL_LSB_PER_G && l < 1.5f * ACCEL_LSB_PER_G) {
      upX += UP_ALPHA * (ax / l - upX);
      upY += UP_ALPHA * (ay / l - upY);
      upZ += UP_ALPHA * (az / l - upZ);
      float n = sqrtf(upX * upX + upY * upY + upZ * upZ);
      upX /= n; upY /= n; upZ /= n;
    }
  }

  rate = (((float)gx - gyroBiasX) * upX + ((float)gy - gyroBiasY) * upY + ((float)gz - gyroBiasZ) * upZ) * k;
  g_yawRate = rate;
  if (!still) yawAccum += rate * dt;                 // standing still: the heading does not change
  portENTER_CRITICAL(&g_mux);
  g_yaw = yawAccum;
  yawHistUs[yawHistN % YAW_HIST] = (uint32_t)now;
  yawHist[yawHistN % YAW_HIST] = yawAccum;
  yawHistN++;
  portEXIT_CRITICAL(&g_mux);
}

// Gyro heading at the time `us` (micros()), interpolated; the current one if it is newer than the last sample
// or older than the history
static float yawAt(uint32_t us) {
  float y = g_yaw;
  portENTER_CRITICAL(&g_mux);
  int n = yawHistN < YAW_HIST ? yawHistN : YAW_HIST;
  for (int k = 1; k < n; k++) {                      // newest first
    int i1 = (yawHistN - k) % YAW_HIST, i0 = (yawHistN - k - 1) % YAW_HIST;
    int32_t a = (int32_t)(us - yawHistUs[i0]), b = (int32_t)(yawHistUs[i1] - us);
    if (a >= 0 && b >= 0) {
      uint32_t span = yawHistUs[i1] - yawHistUs[i0];
      y = span ? yawHist[i0] + (yawHist[i1] - yawHist[i0]) * (float)a / (float)span : yawHist[i1];
      break;
    }
  }
  portEXIT_CRITICAL(&g_mux);
  return y;
}

// "imu": mounting, bias and the current rates, to check the gyro
static void printImu() {
  if (!imuAvailable) { emit("{\"error\":\"imu_not_found\"}"); return; }
  float ux = upX, uy = upY, uz = upZ;
  float tilt = acosf(constrain(fabsf(uz), 0.0f, 1.0f)) * RAD_TO_DEG;
  emit("{\"imu\":\"state\",\"up\":[%.2f,%.2f,%.2f],\"z_tilt_deg\":%.0f,\"bias_dps\":[%.2f,%.2f,%.2f],"
       "\"yaw_rate_dps\":%.2f,\"yaw_deg\":%.1f,\"still\":%d}",
       ux, uy, uz, tilt, gyroBiasX / GYRO_LSB_PER_DPS, gyroBiasY / GYRO_LSB_PER_DPS, gyroBiasZ / GYRO_LSB_PER_DPS,
       g_yawRate * RAD_TO_DEG, g_yaw * RAD_TO_DEG, g_robotStill ? 1 : 0);
  // noise: rms yaw rate while standing still (a good MPU6050: below 0.1 deg/s); read errors and spikes since boot
  emit("{\"imu\":\"quality\",\"noise_dps\":%.2f,\"reads\":%lu,\"read_errors\":%lu,\"spikes\":%lu}",
       sqrtf(g_imuNoise2) * RAD_TO_DEG, (unsigned long)g_imuReads, (unsigned long)g_imuReadErr,
       (unsigned long)g_imuSpikes);
}

// ============================================================================
// I2C bus recovery: after the ESP32 restarted in the middle of a transfer (OTA update, reset button), the
// sensors stay powered and one of them may still hold SDA low, waiting for clock pulses. Then neither sensor
// answers ("tof_init_failed", "imu_not_found") until the power is cycled. Up to 9 clock pulses let it finish
// its byte; a STOP condition then frees the bus.
// ============================================================================

static void i2cBusRecover(int sda, int scl, int bus) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(10);
  if (digitalRead(sda) == HIGH && digitalRead(scl) == HIGH) return;     // bus free
  bool sclStuck = digitalRead(scl) == LOW;
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  int pulses = 0;
  for (; pulses < 9 && digitalRead(sda) == LOW; pulses++) {
    digitalWrite(scl, LOW);  delayMicroseconds(10);
    digitalWrite(scl, HIGH); delayMicroseconds(10);
  }
  pinMode(sda, OUTPUT_OPEN_DRAIN);                    // STOP: SDA low -> high while SCL is high
  digitalWrite(sda, LOW);  delayMicroseconds(10);
  digitalWrite(scl, HIGH); delayMicroseconds(10);
  digitalWrite(sda, HIGH); delayMicroseconds(10);
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delayMicroseconds(10);
  emit("{\"i2c\":\"recovered\",\"bus\":%d,\"pulses\":%d,\"scl_was_low\":%d,\"sda_now\":%d}",
       bus, pulses, sclStuck ? 1 : 0, digitalRead(sda));
}

// ============================================================================
// ToF GEOMETRY: zone rays, floor plane, robot frame
// ============================================================================

// Zone index (row * 8 + column of the sensor) from the azimuth index (left/right) and the elevation index
static inline int zoneIndex(int az, int el, bool transposed) { return transposed ? az * 8 + el : el * 8 + az; }

// Direction of zone (r, c) (sensor row and column) in the sensor frame: x forward, y left, z up. The VL53L5CX
// reports the distance PERPENDICULAR to the sensor, not along the ray (a flat wall straight ahead gives the same
// value in all zones). So the direction is scaled to x = 1: reported distance * direction = the point. (Up to
// firmware 0.8.1 it was a unit vector: walls at the side came out up to 13 % too near, the floor curved.)
// Left/right follows from the turn of the board (see TOF_ROW0_IS_TOP): with the pins on top or right, azimuth
// index 0 is left; with the pins at the bottom or left, it is right. (Up to firmware 0.8.6 it was fixed: a sensor
// turned by 180 deg would have seen the world mirrored.)
static inline bool tofAz0Left(bool row0Top, bool transposed) {
  return (transposed != row0Top) ? TOF_COL0_IS_LEFT : !TOF_COL0_IS_LEFT;
}

// Where the pin row of the board is, for the reports
static const char* tofPinsName(bool row0Top, bool transposed) {
  return transposed ? (row0Top ? "bottom" : "top") : (row0Top ? "right" : "left");
}

static void zoneDir(int r, int c, bool row0Top, float* d, bool transposed = false) {
  const float step = 5.625f * DEG_TO_RAD;
  int ai = transposed ? r : c;                        // index across (left/right)
  int ei = transposed ? c : r;                        // index up/down
  float az = (tofAz0Left(row0Top, transposed) ? (3.5f - ai) : (ai - 3.5f)) * step;
  float el = (row0Top ? (3.5f - ei) : (ei - 3.5f)) * step;
  d[0] = 1.0f;
  d[1] = tanf(az);
  d[2] = tanf(el) / cosf(az);
}

// Robot-frame basis from the floor normal: xh = forward along the floor, yh = left
static void floorBasis(FloorModel& m) {
  float k = m.n[0];                                   // ex . n
  float x[3] = {1.0f - k * m.n[0], -k * m.n[1], -k * m.n[2]};
  float l = sqrtf(dot3(x, x));
  if (l < 1e-3f) { x[0] = 1; x[1] = 0; x[2] = 0; l = 1; }
  for (int i = 0; i < 3; i++) m.xh[i] = x[i] / l;
  m.yh[0] = m.n[1] * m.xh[2] - m.n[2] * m.xh[1];      // n x xh
  m.yh[1] = m.n[2] * m.xh[0] - m.n[0] * m.xh[2];
  m.yh[2] = m.n[0] * m.xh[1] - m.n[1] * m.xh[0];
}

static void floorStore(const FloorModel& m) {
  portENTER_CRITICAL(&g_mux);
  fm = m;
  portEXIT_CRITICAL(&g_mux);
}

// The plane of the reference (the last good fit), without floor zones
static void floorMounting(FloorModel& m) {
  memset(&m, 0, sizeof(m));
  float p = floorRef.pitchDeg * DEG_TO_RAD;
  m.n[0] = sinf(p); m.n[1] = 0; m.n[2] = cosf(p);
  m.h0 = floorRef.h0;
  m.row0Top = floorRef.row0Top != 0;
  m.transposed = floorRef.transposed != 0;
  m.fitted = false;
  m.floorMask = 0;
  floorBasis(m);
}

static void floorFallback() {
  FloorModel m;
  floorMounting(m);
  floorStore(m);
}

// Point of zone (r,c) at range d, in the robot frame (x forward, y left, z above floor)
static inline void zoneRobot(const FloorModel& m, int r, int c, float d,
                             float& xr, float& yr, float& zr) {
  float dir[3];
  zoneDir(r, c, m.row0Top, dir, m.transposed);
  xr = d * dot3(m.xh, dir);
  yr = d * dot3(m.yh, dir);
  zr = d * dot3(m.n, dir) + m.h0;
}

static bool solve3(const double A[3][3], const double b[3], double x[3]) {
  double det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
             - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
             + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
  if (fabs(det) < 1e-6) return false;
  double d0 = b[0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
            - A[0][1] * (b[1] * A[2][2] - A[1][2] * b[2])
            + A[0][2] * (b[1] * A[2][1] - A[1][1] * b[2]);
  double d1 = A[0][0] * (b[1] * A[2][2] - A[1][2] * b[2])
            - b[0] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
            + A[0][2] * (A[1][0] * b[2] - b[1] * A[2][0]);
  double d2 = A[0][0] * (A[1][1] * b[2] - b[1] * A[2][1])
            - A[0][1] * (A[1][0] * b[2] - b[1] * A[2][0])
            + b[0] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
  x[0] = d0 / det; x[1] = d1 / det; x[2] = d2 / det;
  return true;
}

// RANSAC plane fit to the 3D points of one hypothesis (row order, sensor turned or not). Returns inlier count.
static int fitFloor(bool row0Top, const float* md, const bool* ok, FloorModel& out, bool transposed = false) {
  float pts[64][3];
  int idx[64];
  int n = 0;
  for (int i = 0; i < 64; i++) {
    if (!ok[i]) continue;
    float d[3];
    zoneDir(i / 8, i % 8, row0Top, d, transposed);
    pts[n][0] = md[i] * d[0]; pts[n][1] = md[i] * d[1]; pts[n][2] = md[i] * d[2];
    idx[n] = i;
    n++;
  }
  if (n < 12) return 0;

  int best = 0;
  float bn[3] = {0, 0, 1}, bd = 0;
  for (int it = 0; it < 120; it++) {
    int a = random(n), b = random(n), c = random(n);
    if (a == b || b == c || a == c) continue;
    float v1[3], v2[3], nn[3];
    for (int k = 0; k < 3; k++) { v1[k] = pts[b][k] - pts[a][k]; v2[k] = pts[c][k] - pts[a][k]; }
    nn[0] = v1[1] * v2[2] - v1[2] * v2[1];
    nn[1] = v1[2] * v2[0] - v1[0] * v2[2];
    nn[2] = v1[0] * v2[1] - v1[1] * v2[0];
    float len = sqrtf(dot3(nn, nn));
    if (len < 1e-2f) continue;
    for (int k = 0; k < 3; k++) nn[k] /= len;
    if (nn[2] < 0) for (int k = 0; k < 3; k++) nn[k] = -nn[k];
    if (nn[2] < 0.5f) continue;                       // floor normal must point roughly up
    float d0 = dot3(nn, pts[a]);
    if (d0 > -15.0f || d0 < -600.0f) continue;        // sensor 15..600 mm above the plane
    int cnt = 0;
    for (int j = 0; j < n; j++) {
      float tol = 15.0f + 0.03f * sqrtf(dot3(pts[j], pts[j]));
      if (fabsf(dot3(nn, pts[j]) - d0) < tol) cnt++;
    }
    if (cnt > best) { best = cnt; bn[0] = nn[0]; bn[1] = nn[1]; bn[2] = nn[2]; bd = d0; }
  }
  if (best < 10) return 0;

  // Least-squares refinement  z = a x + b y + c  over the inliers
  double Sxx = 0, Sxy = 0, Sx = 0, Syy = 0, Sy = 0, Sxz = 0, Syz = 0, Sz = 0, N = 0;
  for (int j = 0; j < n; j++) {
    float tol = 15.0f + 0.03f * sqrtf(dot3(pts[j], pts[j]));
    if (fabsf(dot3(bn, pts[j]) - bd) >= tol) continue;
    double x = pts[j][0], y = pts[j][1], z = pts[j][2];
    Sxx += x * x; Sxy += x * y; Sx += x; Syy += y * y; Sy += y;
    Sxz += x * z; Syz += y * z; Sz += z; N += 1;
  }
  double A[3][3] = {{Sxx, Sxy, Sx}, {Sxy, Syy, Sy}, {Sx, Sy, N}};
  double bb[3] = {Sxz, Syz, Sz};
  double sol[3];
  float nf[3] = {bn[0], bn[1], bn[2]};
  float h0 = -bd;
  if (solve3(A, bb, sol)) {
    float L = sqrtf((float)(sol[0] * sol[0] + sol[1] * sol[1] + 1.0));
    nf[0] = (float)(-sol[0]) / L; nf[1] = (float)(-sol[1]) / L; nf[2] = 1.0f / L;
    h0 = (float)(-sol[2]) / L;
  }
  if (h0 < 15.0f || h0 > 600.0f || nf[2] < 0.5f) return 0;

  // Final inlier set + row coverage check
  uint64_t mask = 0;
  uint8_t rows = 0;
  int cnt = 0;
  double ss = 0;
  for (int j = 0; j < n; j++) {
    float tol = 20.0f + 0.03f * sqrtf(dot3(pts[j], pts[j]));
    float res = dot3(nf, pts[j]) + h0;
    if (fabsf(res) < tol) {
      ss += (double)res * res;
      cnt++;
      mask |= (1ULL << idx[j]);
      rows |= (1 << (transposed ? idx[j] % 8 : idx[j] / 8));   // elevation lines covered
    }
  }
  int nrows = 0;
  for (int r = 0; r < 8; r++) if (rows & (1 << r)) nrows++;
  if (cnt < 10 || nrows < 3) return 0;

  memset(&out, 0, sizeof(out));
  out.fitted = true;
  out.row0Top = row0Top;
  out.transposed = transposed;
  out.n[0] = nf[0]; out.n[1] = nf[1]; out.n[2] = nf[2];
  out.h0 = h0;
  out.floorMask = mask;
  out.rows = (uint8_t)nrows;
  out.rms = (float)sqrt(ss / cnt);
  floorBasis(out);
  return cnt;
}

static float floorPitchDeg(const FloorModel& m) { return asinf(constrain(m.n[0], -1.0f, 1.0f)) * RAD_TO_DEG; }
static float floorRollDeg(const FloorModel& m)  { return asinf(constrain(m.n[1], -1.0f, 1.0f)) * RAD_TO_DEG; }

// Is this fit near the reference (the last good fit)?
static bool floorNearRef(const FloorModel& m) {
  return fabsf(m.h0 - floorRef.h0) <= FLOOR_REF_HEIGHT_TOL_MM &&
         fabsf(floorPitchDeg(m) - floorRef.pitchDeg) <= FLOOR_REF_PITCH_TOL_DEG && fabsf(floorRollDeg(m)) <= FLOOR_ROLL_TOL_DEG;
}

// Why a fit with `inl` floor zones is not good by itself (nullptr: it is)
static const char* floorWhyNot(const FloorModel& m, int inl) {
  if (fabsf(floorRollDeg(m)) > FLOOR_ROLL_TOL_DEG) return "leans_sideways";
  if (m.h0 < FLOOR_HEIGHT_MIN_MM || m.h0 > FLOOR_HEIGHT_MAX_MM) return "height_out_of_range";
  if (floorPitchDeg(m) < FLOOR_PITCH_MIN_DEG || floorPitchDeg(m) > FLOOR_PITCH_MAX_DEG) return "pitch_out_of_range";
  if (inl < FLOOR_GOOD_ZONES) return "too_few_floor_zones";
  if (m.rows < FLOOR_GOOD_LINES) return "too_few_lines";
  if (m.rms > FLOOR_RMS_MAX_MM) return "not_flat";
  return nullptr;
}

// A good fit becomes the reference; stored if it changed noticeably. True if it was stored.
static bool floorRefUpdate(const FloorModel& m) {
  float p = floorPitchDeg(m);
  bool changed = fabsf(p - floorRef.pitchDeg) > 0.3f || fabsf(m.h0 - floorRef.h0) > 5.0f ||
                 floorRef.row0Top != (m.row0Top ? 1 : 0) || floorRef.transposed != (m.transposed ? 1 : 0);
  floorRef.h0 = m.h0;
  floorRef.pitchDeg = p;
  floorRef.row0Top = m.row0Top ? 1 : 0;
  floorRef.transposed = m.transposed ? 1 : 0;
  if (!changed) return false;
  if (!saveBlob("/floor.bin", &floorRef, sizeof(floorRef))) { emit("{\"error\":\"floor_save_failed\"}"); return false; }
  return true;
}

// Does the sensor see the floor where the reference expects it? Then that plane is used, with the zones that
// see it. Returns their number, 0 if they do not match (the sensor sits differently, no floor in view).
static int floorFromMounting(const float* md, const bool* ok, FloorModel& out) {
  floorMounting(out);
  int cnt = 0, nrows = 0;
  uint8_t rows = 0;
  for (int i = 0; i < 64; i++) {
    if (!ok[i]) continue;
    float d[3];
    zoneDir(i / 8, i % 8, out.row0Top, d, out.transposed);
    if (fabsf(md[i] * dot3(out.n, d) + out.h0) >= 20.0f + 0.03f * md[i]) continue;
    cnt++;
    out.floorMask |= (1ULL << i);
    rows |= (1 << (out.transposed ? i % 8 : i / 8));
  }
  for (int r = 0; r < 8; r++) if (rows & (1 << r)) nrows++;
  if (cnt < 12 || nrows < 3) return 0;
  out.fitted = true;
  out.rows = (uint8_t)nrows;
  return cnt;
}

// ---- Floor fit: frames are collected while the robot stands still, then the plane is fitted ----
// At the start (blocking, about a second), with "floorcal", and again and again while no plane is used
// (floorRetryTick, in the main loop, does not block).
#define FLOOR_FRAMES 12

struct FloorCollect {
  bool     active;
  int      frames;
  float    sum[64];
  uint8_t  cnt[64];
  uint32_t lastSeq, t0;
  int32_t  ticks0[2];
};
static FloorCollect fc;
static uint16_t floorTries = 0;          // failed fits since the last one that was used
static uint32_t floorNextMs = 0;         // next try (millis)

static void floorCollectStart() {
  memset(&fc, 0, sizeof(fc));
  fc.active = true;
  portENTER_CRITICAL(&g_mux);
  fc.lastSeq = g_tofSeq;
  portEXIT_CRITICAL(&g_mux);
  fc.t0 = millis();
  fc.ticks0[0] = ticks(0);
  fc.ticks0[1] = ticks(1);
}

// Takes the newest sensor frame if it was not taken yet. False if the robot moved: the frames are of no use.
static bool floorCollectStep() {
  if (abs(ticks(0) - fc.ticks0[0]) > 2 || abs(ticks(1) - fc.ticks0[1]) > 2) return false;
  uint32_t seq;
  uint16_t d[64];
  uint8_t s[64];
  portENTER_CRITICAL(&g_mux);
  seq = g_tofSeq;
  for (int i = 0; i < 64; i++) { d[i] = g_tofSnap[i]; s[i] = g_tofSt[i]; }
  portEXIT_CRITICAL(&g_mux);
  if (seq != fc.lastSeq) {
    fc.lastSeq = seq;
    fc.frames++;
    for (int i = 0; i < 64; i++)
      if (s[i] == 5 && d[i] >= 20) { fc.sum[i] += d[i]; fc.cnt[i]++; }
  }
  return true;
}

// Fits the floor in the collected frames: the four turns of the board (both row orders, upright and turned). Returns true if a plane is
// used now. A failed fit keeps the plane in use (if there is one).
static bool floorEvaluate() {
  fc.active = false;
  int frames = fc.frames;
  if (frames < 6) { emit("{\"floor\":\"failed\",\"reason\":\"too_few_frames\",\"frames\":%d}", frames); return false; }

  float md[64];
  bool ok[64];
  int nOk = 0;
  for (int i = 0; i < 64; i++) {
    ok[i] = fc.cnt[i] >= frames / 2;
    md[i] = ok[i] ? fc.sum[i] / fc.cnt[i] : 0;
    if (ok[i]) nOk++;
  }

  // Four hypotheses: row order top/bottom x sensor upright/turned 90 deg = the four turns of the board (pins on
  // top, at the bottom, left, right; zoneDir takes left/right from them), the reference first (it wins ties).
  // A turned sensor read as upright also gives a plane, but one that leans sideways: the roll limit drops it.
  FloorModel h[4];
  int inl[4];
  bool good[4];
  const char* why[4];
  int best = -1, worst = -1;                          // worst: the rejected fit with the most zones
  for (int k = 0; k < 4; k++) {
    bool tr  = (k < 2) ? floorRef.transposed : !floorRef.transposed;
    bool top = (k % 2 == 0) ? floorRef.row0Top : !floorRef.row0Top;
    inl[k] = fitFloor(top, md, ok, h[k], tr);
    why[k] = inl[k] ? floorWhyNot(h[k], inl[k]) : "no_plane";
    good[k] = why[k] == nullptr;
    bool usable = good[k] || (inl[k] >= 12 && floorNearRef(h[k]));
    if (!usable) {
      if (inl[k] && (worst < 0 || inl[k] > inl[worst])) worst = k;
      inl[k] = -inl[k];
      continue;
    }
    if (best < 0 || inl[k] > inl[best] + 3) best = k;
  }

  if (best < 0) {
    if (worst >= 0) {
      const FloorModel& w = h[worst];
      emit("{\"floor\":\"fit_rejected\",\"why\":\"%s\",\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"roll_deg\":%.1f,"
           "\"inliers\":%d,\"lines\":%u,\"rms_mm\":%.1f,\"transposed\":%d,\"ref_pitch_deg\":%.1f}",
           why[worst], w.h0, floorPitchDeg(w), floorRollDeg(w), -inl[worst], w.rows, w.rms, w.transposed ? 1 : 0,
           floorRef.pitchDeg);
    }
    FloorModel m;
    int cnt = floorFromMounting(md, ok, m);
    if (cnt) {
      floorStore(m);
      emit("{\"floor\":\"reference\",\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"zones\":%d,\"lines\":%u}",
           m.h0, floorPitchDeg(m), cnt, m.rows);
      return true;
    }
    // valid = zones with status 5 in at least half of the frames; inliers per hypothesis (0 = no plane 15..600 mm
    // below the sensor spanning 3 elevation lines; negative = plane found, but not good enough)
    // inliers per turn of the board, named by where its pins are
    const char* pn[4];
    for (int k = 0; k < 4; k++)
      pn[k] = tofPinsName((k % 2 == 0) ? floorRef.row0Top : !floorRef.row0Top, (k < 2) ? floorRef.transposed : !floorRef.transposed);
    emit("{\"floor\":\"failed\",\"frames\":%d,\"valid_zones\":%d,\"inliers\":{\"pins_%s\":%d,\"pins_%s\":%d,\"pins_%s\":%d,\"pins_%s\":%d}}",
         frames, nOk, pn[0], inl[0], pn[1], inl[1], pn[2], inl[2], pn[3], inl[3]);
    return false;
  }

  FloorModel& m = h[best];
  floorStore(m);
  bool saved = false;
  if (good[best]) saved = floorRefUpdate(m);           // a good fit is the new reference (the lid sits differently)
  emit("{\"floor\":\"fitted\",\"quality\":\"%s\",\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"roll_deg\":%.1f,\"inliers\":%d,"
       "\"lines\":%u,\"rms_mm\":%.1f,\"row0_top\":%d,\"transposed\":%d,\"pins\":\"%s\",\"ref_saved\":%d}",
       good[best] ? "good" : "near_reference", m.h0, floorPitchDeg(m), floorRollDeg(m), inl[best], m.rows, m.rms,
       m.row0Top ? 1 : 0, m.transposed ? 1 : 0, tofPinsName(m.row0Top, m.transposed), saved ? 1 : 0);
  return true;
}

// Averages a few frames and fits the floor plane (start, "floorcal"); blocks for about a second
static void sideFloorCalibrate();
static bool floorCalibrate() {
  sideFloorCalibrate();
  if (!tofAvailable) { emit("{\"floor\":\"failed\",\"reason\":\"no_tof\"}"); return false; }
  floorCollectStart();
  while (fc.frames < FLOOR_FRAMES && millis() - fc.t0 < 4000) {
    if (!floorCollectStep()) {
      fc.active = false;
      emit("{\"floor\":\"failed\",\"reason\":\"robot_moved\"}");
      return false;
    }
    delay(10);
  }
  if (floorEvaluate()) { floorTries = 0; return true; }
  return false;
}

// No floor plane in use: try again while the robot stands still (main loop; never blocks). Until a plane is used
// the robot does not drive by itself ("goto" answers floor_not_fitted).
static void floorRetryTick() {
  if (!tofAvailable || fm.fitted || state != ST_IDLE) { fc.active = false; return; }
  uint32_t now = millis();
  if (!fc.active) {
    if ((int32_t)(now - floorNextMs) >= 0) floorCollectStart();
    return;
  }
  if (!floorCollectStep()) { fc.active = false; floorNextMs = now + 2000; return; }   // it moved: later
  if (fc.frames < FLOOR_FRAMES && now - fc.t0 < 4000) return;
  floorTries++;
  if (floorEvaluate()) {
    emit("{\"floor\":\"retry_ok\",\"tries\":%u}", floorTries);
    floorTries = 0;
    return;
  }
  uint32_t wait = floorTries < FLOOR_RETRY_FAST_N ? FLOOR_RETRY_MS : FLOOR_RETRY_SLOW_MS;
  floorNextMs = now + wait;
  emit("{\"floor\":\"retry\",\"tries\":%u,\"next_s\":%lu,\"note\":\"no floor plane: the robot does not drive by itself; "
       "put it on free floor\"}", floorTries, (unsigned long)(wait / 1000));
}

// The newest frame of sensor src (0 forward, 1 + side): distances, status, gyro yaw of the frame; its number
static uint32_t tofSnapshot(int src, uint16_t* d, uint8_t* st, float* yaw = nullptr, uint32_t* us = nullptr);
static void poseAt(uint32_t us, Pose& p, Pose& raw);

// ============================================================================
// SIDE SENSORS: model, floor fit, yaw calibration (hardware/tof_mount/README.md)
// ============================================================================

// Stored in /side.bin: per side sensor the plane of its last good floor fit (normal in the sensor frame, height,
// turn of the board) and its calibrated yaw, with the pitch and roll it was calibrated at
struct SideRef {
  float   n[3], h0, yawDeg, calPitchDeg, calRollDeg, yawSigDeg;   // yawSigDeg: uncertainty of the calibrated yaw
  uint8_t row0Top, transposed, fitted, yawCal;
};
struct SideStore {
  uint32_t magic;
  SideRef  s[SIDE_N];
};
#define SIDE_MAGIC 0x53494432
static SideStore sideStore;

// In use (main loop only): floor model (fit or reference), position on the robot, yaw
struct SideModel {
  FloorModel fm;
  float      x, y, yawDeg;
};
static SideModel sideM[SIDE_N];
static FloorCollect sfc[SIDE_N];
static uint32_t sideNextMs[SIDE_N] = {0, 0};

static void sideRefDefaults(int k) {
  SideRef& r = sideStore.s[k];
  memset(&r, 0, sizeof(r));
  float p = TOF_SIDE_PITCH_DEG * DEG_TO_RAD;
  r.n[0] = sinf(p); r.n[1] = 0; r.n[2] = cosf(p);
  r.h0 = TOF_SIDE_Z_MM;
  r.yawDeg = k == 0 ? -90.0f : 90.0f;
  r.row0Top = TOF_SIDE_ROW0_TOP ? 1 : 0;
  r.transposed = TOF_SIDE_TRANSPOSED ? 1 : 0;
}

// The model from the reference (no floor zones, not fitted)
static void sideFromRef(int k) {
  const SideRef& r = sideStore.s[k];
  SideModel& m = sideM[k];
  memset(&m.fm, 0, sizeof(m.fm));
  for (int i = 0; i < 3; i++) m.fm.n[i] = r.n[i];
  m.fm.h0 = r.h0;
  m.fm.row0Top = r.row0Top != 0;
  m.fm.transposed = r.transposed != 0;
  m.fm.fitted = false;
  floorBasis(m.fm);
  m.x = k == 0 ? TOF_RIGHT_X_MM : TOF_LEFT_X_MM;
  m.y = k == 0 ? TOF_RIGHT_Y_MM : TOF_LEFT_Y_MM;
  m.yawDeg = r.yawDeg;
}

static bool sideLoad() {
  bool ok = loadBlob("/side.bin", &sideStore, sizeof(sideStore)) && sideStore.magic == SIDE_MAGIC;
  if (!ok) {
    memset(&sideStore, 0, sizeof(sideStore));
    sideStore.magic = SIDE_MAGIC;
    for (int k = 0; k < SIDE_N; k++) sideRefDefaults(k);
  }
  for (int k = 0; k < SIDE_N; k++) sideFromRef(k);
  return ok;
}

static bool sideSave() {
  if (saveBlob("/side.bin", &sideStore, sizeof(sideStore))) return true;
  emit("{\"error\":\"side_save_failed\"}");
  return false;
}

// Point of zone (r, c) of side sensor k at distance d, robot frame (x forward from the axle, y left, z above
// the floor). a, b: the same point in the sensor's horizontal frame (a along its view, b to its left).
static void sideLocal(int k, int r, int c, float d, float& a, float& b, float& z) {
  const FloorModel& m = sideM[k].fm;
  float v[3];
  zoneDir(r, c, m.row0Top, v, m.transposed);
  a = d * dot3(m.xh, v);
  b = d * dot3(m.yh, v);
  z = d * dot3(m.n, v) + m.h0;
}

static void sideRobot(int k, int r, int c, float d, float& x, float& y, float& z) {
  float a, b;
  sideLocal(k, r, c, d, a, b, z);
  float w = sideM[k].yawDeg * DEG_TO_RAD;
  x = sideM[k].x + a * cosf(w) - b * sinf(w);
  y = sideM[k].y + a * sinf(w) + b * cosf(w);
}

// ---- Floor fit of a side sensor: collected while the robot stands still, like the forward one ----

static void collectStart(FloorCollect& c, int src) {
  memset(&c, 0, sizeof(c));
  c.active = true;
  uint16_t d[64]; uint8_t st[64];
  c.lastSeq = tofSnapshot(src, d, st);
  c.t0 = millis();
  c.ticks0[0] = ticks(0);
  c.ticks0[1] = ticks(1);
}

// Takes the newest frame of sensor src if it was not taken yet. False if the robot moved.
static bool collectStep(FloorCollect& c, int src) {
  if (abs(ticks(0) - c.ticks0[0]) > 2 || abs(ticks(1) - c.ticks0[1]) > 2) return false;
  uint16_t d[64]; uint8_t st[64];
  uint32_t seq = tofSnapshot(src, d, st);
  if (seq != c.lastSeq) {
    c.lastSeq = seq;
    c.frames++;
    for (int i = 0; i < 64; i++)
      if (st[i] == 5 && d[i] >= 20) { c.sum[i] += d[i]; c.cnt[i]++; }
  }
  return true;
}

static const char* sideWhyNot(const FloorModel& m, int inl) {
  if (fabsf(floorRollDeg(m)) > SIDE_ROLL_TOL_DEG) return "leans_sideways";
  if (m.h0 < SIDE_HEIGHT_MIN_MM || m.h0 > SIDE_HEIGHT_MAX_MM) return "height_out_of_range";
  if (floorPitchDeg(m) < SIDE_PITCH_MIN_DEG || floorPitchDeg(m) > SIDE_PITCH_MAX_DEG) return "pitch_out_of_range";
  if (inl < SIDE_GOOD_ZONES) return "too_few_floor_zones";
  if (m.rows < SIDE_GOOD_LINES) return "too_few_lines";
  if (m.rms > FLOOR_RMS_MAX_MM) return "not_flat";
  return nullptr;
}

static bool sideNearRef(int k, const FloorModel& m) {
  const SideRef& r = sideStore.s[k];
  float rp = asinf(constrain(r.n[0], -1.0f, 1.0f)) * RAD_TO_DEG, rr = asinf(constrain(r.n[1], -1.0f, 1.0f)) * RAD_TO_DEG;
  return (r.row0Top != 0) == m.row0Top && (r.transposed != 0) == m.transposed &&
         fabsf(m.h0 - r.h0) <= FLOOR_REF_HEIGHT_TOL_MM && fabsf(floorPitchDeg(m) - rp) <= FLOOR_REF_PITCH_TOL_DEG &&
         fabsf(floorRollDeg(m) - rr) <= FLOOR_REF_PITCH_TOL_DEG;
}

// The zones that see the floor, for one turn of the board. A side sensor often has a wall in view, and the
// zones at its foot lie within the loose tolerance of fitFloor: a plane tilted towards the wall then holds more
// zones than the floor itself. So planes are judged by how well the zones fit (sum of the squared misfits, capped
// at a tight tolerance), not by how many fit; fitFloor then runs on the zones of the best one.
static void sideFloorZones(bool top, bool tr, const float* md, const bool* ok, bool* okf) {
  float pts[64][3];
  int idx[64], n = 0;
  for (int i = 0; i < 64; i++) {
    okf[i] = false;
    if (!ok[i]) continue;
    float v[3];
    zoneDir(i / 8, i % 8, top, v, tr);
    for (int j = 0; j < 3; j++) pts[n][j] = md[i] * v[j];
    idx[n++] = i;
  }
  if (n < 12) return;
  float bn[3] = {0, 0, 1}, bd = 0;
  double bestCost = 1e300;
  for (int it = 0; it < 200; it++) {
    int a = random(n), b = random(n), c = random(n);
    if (a == b || b == c || a == c) continue;
    float v1[3], v2[3], nn[3];
    for (int k = 0; k < 3; k++) { v1[k] = pts[b][k] - pts[a][k]; v2[k] = pts[c][k] - pts[a][k]; }
    nn[0] = v1[1] * v2[2] - v1[2] * v2[1];
    nn[1] = v1[2] * v2[0] - v1[0] * v2[2];
    nn[2] = v1[0] * v2[1] - v1[1] * v2[0];
    float len = sqrtf(dot3(nn, nn));
    if (len < 1e-2f) continue;
    for (int k = 0; k < 3; k++) nn[k] /= len;
    if (nn[2] < 0) for (int k = 0; k < 3; k++) nn[k] = -nn[k];
    if (nn[2] < 0.5f) continue;
    float d0 = dot3(nn, pts[a]);
    if (d0 > -15.0f || d0 < -600.0f) continue;
    double cost = 0;
    int cnt = 0;
    for (int j = 0; j < n; j++) {
      float tol = 10.0f + 0.01f * sqrtf(dot3(pts[j], pts[j]));
      float r = fabsf(dot3(nn, pts[j]) - d0);
      if (r < tol) { cost += (double)r * r; cnt++; } else cost += (double)tol * tol;
    }
    if (cnt >= 10 && cost < bestCost) { bestCost = cost; bn[0] = nn[0]; bn[1] = nn[1]; bn[2] = nn[2]; bd = d0; }
  }
  if (bestCost >= 1e299) return;
  for (int j = 0; j < n; j++) {
    float tol = 10.0f + 0.01f * sqrtf(dot3(pts[j], pts[j]));
    okf[idx[j]] = fabsf(dot3(bn, pts[j]) - bd) < tol;
  }
}

// Fits the floor in the collected frames of side sensor k: the four turns of the board. A good fit is used and
// becomes the reference; a weaker one only near the reference; else the reference stays in use. True if a fit
// is used.
static bool sideFloorEvaluate(int k, FloorCollect& c) {
  c.active = false;
  const char* nm = SIDE_NAME[k];
  if (c.frames < 6) { emit("{\"side_floor\":\"failed\",\"sensor\":\"%s\",\"reason\":\"too_few_frames\",\"frames\":%d}", nm, c.frames); return false; }
  float md[64];
  bool ok[64];
  for (int i = 0; i < 64; i++) {
    ok[i] = c.cnt[i] >= c.frames / 2;
    md[i] = ok[i] ? c.sum[i] / c.cnt[i] : 0;
  }
  const SideRef& r = sideStore.s[k];
  FloorModel h[4];
  int inl[4], best = -1;
  bool good[4];
  const char* why = "no_plane";
  for (int q = 0; q < 4; q++) {
    bool tr  = (q < 2) ? r.transposed : !r.transposed;
    bool top = (q % 2 == 0) ? r.row0Top : !r.row0Top;
    bool okf[64];
    sideFloorZones(top, tr, md, ok, okf);
    inl[q] = fitFloor(top, md, okf, h[q], tr);
    const char* w = inl[q] ? sideWhyNot(h[q], inl[q]) : "no_plane";
    good[q] = w == nullptr;
    bool usable = good[q] || (inl[q] >= 10 && sideNearRef(k, h[q]));
    if (!usable) { if (q == 0) why = w; continue; }
    if (best < 0 || inl[q] > inl[best] + 3) best = q;
  }
  if (best < 0) {
    emit("{\"side_floor\":\"not_used\",\"sensor\":\"%s\",\"why\":\"%s\",\"note\":\"its reference is used; floor beside "
         "the robot must be free for a fit\"}", nm, why);
    return false;
  }
  FloorModel& m = h[best];
  float pitch = floorPitchDeg(m), roll = floorRollDeg(m);
  bool saved = false;
  SideRef& w = sideStore.s[k];
  if (good[best]) {
    bool changed = fabsf(m.h0 - w.h0) > 5.0f || fabsf(m.n[0] - w.n[0]) > 0.005f || fabsf(m.n[1] - w.n[1]) > 0.005f ||
                   (w.row0Top != 0) != m.row0Top || (w.transposed != 0) != m.transposed || !w.fitted;
    for (int i = 0; i < 3; i++) w.n[i] = m.n[i];
    w.h0 = m.h0;
    w.row0Top = m.row0Top ? 1 : 0;
    w.transposed = m.transposed ? 1 : 0;
    w.fitted = 1;
    if (changed) saved = sideSave();
  }
  float yaw = sideM[k].yawDeg;
  sideM[k].fm = m;
  sideM[k].yawDeg = yaw;
  emit("{\"side_floor\":\"fitted\",\"sensor\":\"%s\",\"quality\":\"%s\",\"height_mm\":%.0f,\"pitch_deg\":%.1f,"
       "\"roll_deg\":%.1f,\"inliers\":%d,\"lines\":%u,\"rms_mm\":%.1f,\"pins\":\"%s\",\"ref_saved\":%d}",
       nm, good[best] ? "good" : "near_reference", m.h0, pitch, roll, inl[best], m.rows, m.rms,
       tofPinsName(m.row0Top, m.transposed), saved ? 1 : 0);
  if (w.yawCal && (fabsf(pitch - w.calPitchDeg) > SIDE_CAL_STALE_DEG || fabsf(roll - w.calRollDeg) > SIDE_CAL_STALE_DEG))
    emit("{\"warning\":\"yaw_cal_stale\",\"sensor\":\"%s\",\"pitch_deg\":%.1f,\"roll_deg\":%.1f,\"cal_pitch_deg\":%.1f,"
         "\"cal_roll_deg\":%.1f,\"note\":\"the sensor sits differently than at its yaw calibration: run yawcal again\"}",
         nm, pitch, roll, w.calPitchDeg, w.calRollDeg);
  return true;
}

// No fit used yet for a side sensor: try again while the robot stands still (main loop, never blocks)
static void sideRetryTick() {
  uint32_t now = millis();
  for (int k = 0; k < SIDE_N; k++) {
    FloorCollect& c = sfc[k];
    if (!sideOn[k] || sideM[k].fm.fitted || state != ST_IDLE) { c.active = false; continue; }
    if (!c.active) {
      if ((int32_t)(now - sideNextMs[k]) >= 0) collectStart(c, 1 + k);
      continue;
    }
    if (!collectStep(c, 1 + k)) { c.active = false; sideNextMs[k] = now + 5000; continue; }
    if (c.frames < FLOOR_FRAMES && now - c.t0 < 4000) continue;
    if (!sideFloorEvaluate(k, c)) sideNextMs[k] = now + SIDE_RETRY_MS;
  }
}

// ---- Wall line in one side frame ----

// The wall in one frame of side sensor k, in its horizontal frame: distance rho from the sensor and the
// direction gam of the wall's normal (from the sensor towards the wall; 0 = straight along the sensor's view).
// Only points in the wall band; a line through at least SWALL_MIN_PTS of them. False if there is none.
// Also: the middle of the line (ma, mb), its direction (da, db) and length, in the same frame.
struct SideLine { float rho, gam, ma, mb, da, db, len, rms; int n; };
static bool sideWallLine(int k, const uint16_t* d, const uint8_t* st, SideLine& L) {
  float& rmsOut = L.rms;
  float pa[64], pb[64];
  int n = 0;
  for (int i = 0; i < 64; i++) {
    if (st[i] != 5 || d[i] < 20) continue;
    float a, b, z;
    sideLocal(k, i / 8, i % 8, d[i], a, b, z);
    if (z < SWALL_Z_MIN_MM || z > SWALL_Z_MAX_MM || a * a + b * b > SWALL_RANGE_MM * SWALL_RANGE_MM) continue;
    pa[n] = a; pb[n] = b; n++;
  }
  if (n < SWALL_MIN_PTS) return false;
  // the line through two points that has the most points near it
  int bestCnt = 0, bi = 0, bj = 1;
  for (int i = 0; i < n; i++)
    for (int j = i + 1; j < n; j++) {
      float ua = pa[j] - pa[i], ub = pb[j] - pb[i], l = sqrtf(ua * ua + ub * ub);
      if (l < 100.0f) continue;
      float na = -ub / l, nb = ua / l, c0 = na * pa[i] + nb * pb[i];
      int cnt = 0;
      for (int q = 0; q < n; q++) if (fabsf(na * pa[q] + nb * pb[q] - c0) < SWALL_TOL_MM) cnt++;
      if (cnt > bestCnt) { bestCnt = cnt; bi = i; bj = j; }
    }
  if (bestCnt < SWALL_MIN_PTS) return false;
  float ua = pa[bj] - pa[bi], ub = pb[bj] - pb[bi], l = sqrtf(ua * ua + ub * ub);
  float na = -ub / l, nb = ua / l, c0 = na * pa[bi] + nb * pb[bi];
  // refit through the points near it: centre and main direction
  double sa = 0, sb = 0, m = 0;
  for (int q = 0; q < n; q++) if (fabsf(na * pa[q] + nb * pb[q] - c0) < SWALL_TOL_MM) { sa += pa[q]; sb += pb[q]; m++; }
  float ca = sa / m, cb = sb / m;
  double saa = 0, sab = 0, sbb = 0;
  for (int q = 0; q < n; q++)
    if (fabsf(na * pa[q] + nb * pb[q] - c0) < SWALL_TOL_MM) {
      double xa = pa[q] - ca, xb = pb[q] - cb;
      saa += xa * xa; sab += xa * xb; sbb += xb * xb;
    }
  float th = 0.5f * atan2f(2.0f * sab, saa - sbb);     // direction of the line
  float da = cosf(th), db = sinf(th);
  na = -db; nb = da;
  if (na * ca + nb * cb < 0) { na = -na; nb = -nb; }   // normal from the sensor towards the wall
  float tmin = 1e9f, tmax = -1e9f;
  double ss = 0;
  int cnt = 0;
  for (int q = 0; q < n; q++) {
    float res = na * (pa[q] - ca) + nb * (pb[q] - cb);
    if (fabsf(res) >= SWALL_TOL_MM) continue;
    float t = da * (pa[q] - ca) + db * (pb[q] - cb);
    tmin = fminf(tmin, t); tmax = fmaxf(tmax, t);
    ss += (double)res * res; cnt++;
  }
  rmsOut = cnt ? sqrtf(ss / cnt) : 999.0f;
  if (cnt < SWALL_MIN_PTS || tmax - tmin < SWALL_MIN_SPAN_MM || rmsOut > SWALL_RMS_MAX_MM) return false;
  L.rho = na * ca + nb * cb;
  L.gam = atan2f(nb, na);
  L.n = cnt;
  L.da = da; L.db = db;
  L.ma = ca + da * 0.5f * (tmin + tmax);
  L.mb = cb + db * 0.5f * (tmin + tmax);
  L.len = tmax - tmin;
  return true;
}

// ---- Yaw calibration ("yawcal") ----
// Drive straight beside a straight wall. Per frame: the sensor's position (odometry frame), the heading it is
// believed to look in, and the wall line it sees. The distance to a wall does not depend on the sensor's yaw
// (turning the sensor about itself does not move the wall nearer), so the distances along the drive give the
// true direction of the wall; the lines seen give the direction the sensor believes. The difference is its
// yaw error. The robot need not drive parallel to the wall.
struct YawSample { float px, py, psi, rho, gam; };
struct YawCal {
  bool       active;
  int        n;
  YawSample* s;
  uint32_t   lastSeq, frames, noLine, turning;
  float      lastX, lastY, driven;
};
static YawCal yc[SIDE_N];

static void yawCalAbort(int k) {
  free(yc[k].s);
  memset(&yc[k], 0, sizeof(yc[k]));
}

static bool yawCalStart(int k) {
  yawCalAbort(k);
  yc[k].s = (YawSample*)malloc(sizeof(YawSample) * YAWCAL_MAX_N);
  if (!yc[k].s) { emit("{\"error\":\"yawcal_no_memory\"}"); return false; }
  yc[k].active = true;
  uint16_t d[64]; uint8_t st[64];
  yc[k].lastSeq = tofSnapshot(1 + k, d, st);
  yc[k].lastX = 1e9f;
  return true;
}

// One frame of side sensor k with the robot at (rx, ry, th) (odometry frame, mm, rad). True if it was taken.
static bool yawCalAdd(int k, const uint16_t* d, const uint8_t* st, float rx, float ry, float th) {
  YawCal& c = yc[k];
  c.frames++;
  float px = rx + cosf(th) * sideM[k].x - sinf(th) * sideM[k].y;
  float py = ry + sinf(th) * sideM[k].x + cosf(th) * sideM[k].y;
  if (c.lastX < 1e8f) {
    float step = sqrtf((px - c.lastX) * (px - c.lastX) + (py - c.lastY) * (py - c.lastY));
    if (step < 20.0f) return false;                   // standing: no new information
    c.driven += step;
  }
  c.lastX = px; c.lastY = py;
  SideLine L;
  if (!sideWallLine(k, d, st, L)) { c.noLine++; return false; }
  if (c.n >= YAWCAL_MAX_N) return false;
  c.s[c.n++] = {px, py, (float)(th + sideM[k].yawDeg * DEG_TO_RAD), L.rho, L.gam};
  return true;
}

// Sum of squared misfits of the distances for a wall with normal direction phi; c: its best offset
static double yawCalCost(const YawCal& c, float phi, const bool* use, double& off) {
  float nx = cosf(phi), ny = sinf(phi);
  double s = 0; int m = 0;
  for (int i = 0; i < c.n; i++) if (use[i]) { s += c.s[i].rho + nx * c.s[i].px + ny * c.s[i].py; m++; }
  off = m ? s / m : 0;
  double e = 0;
  for (int i = 0; i < c.n; i++)
    if (use[i]) { double r = c.s[i].rho + nx * c.s[i].px + ny * c.s[i].py - off; e += r * r; }
  return e;
}

struct YawResult { float deltaDeg, sigmaDeg, rmsMm, spanMm; int used; const char* why; };

static YawResult yawCalSolve(int k) {
  YawCal& c = yc[k];
  YawResult res = {0, 0, 0, 0, 0, nullptr};
  if (c.n < 30) { res.why = c.driven < YAWCAL_MIN_SPAN_MM ? "too_short" : "too_few_frames"; res.used = c.n; return res; }
  // direction of the wall's normal as the sensor believes it (circular mean)
  double sx = 0, sy = 0;
  for (int i = 0; i < c.n; i++) { sx += cos(c.s[i].psi + c.s[i].gam); sy += sin(c.s[i].psi + c.s[i].gam); }
  float phiMeas = atan2f(sy, sx);
  bool* use = (bool*)malloc(c.n);
  if (!use) { res.why = "no_memory"; return res; }
  for (int i = 0; i < c.n; i++) use[i] = true;
  float phi = phiMeas;
  double off = 0, rms = 0;
  for (int pass = 0; pass < 2; pass++) {
    // the true direction from the distances: coarse, then fine search around the believed one
    float best = phiMeas;
    double be = 1e300;
    for (float t = -YAWCAL_MAX_CHANGE_DEG; t <= YAWCAL_MAX_CHANGE_DEG; t += 0.1f) {
      double e = yawCalCost(c, phiMeas + t * DEG_TO_RAD, use, off);
      if (e < be) { be = e; best = phiMeas + t * DEG_TO_RAD; }
    }
    float centre = best;
    for (float t = -0.1f; t <= 0.1f; t += 0.002f) {
      double e = yawCalCost(c, centre + t * DEG_TO_RAD, use, off);
      if (e < be) { be = e; best = centre + t * DEG_TO_RAD; }
    }
    phi = best;
    yawCalCost(c, phi, use, off);
    int m = 0;
    for (int i = 0; i < c.n; i++) m += use[i];
    rms = sqrt(be / (m > 0 ? m : 1));
    if (pass == 0) {                                  // drop frames far off the wall (a door, something in front)
      float nx = cosf(phi), ny = sinf(phi), lim = fmaxf(3.0f * rms, 30.0f);
      for (int i = 0; i < c.n; i++) use[i] = fabsf(c.s[i].rho + nx * c.s[i].px + ny * c.s[i].py - off) < lim;
    }
  }
  // spread along the wall, the measured direction relative to the true one, uncertainties
  float ux = -sinf(phi), uy = cosf(phi);
  double s1 = 0, s2 = 0, dm = 0, dm2 = 0; int m = 0;
  float tmin = 1e9f, tmax = -1e9f;
  for (int i = 0; i < c.n; i++) {
    if (!use[i]) continue;
    float t = ux * c.s[i].px + uy * c.s[i].py;
    tmin = fminf(tmin, t); tmax = fmaxf(tmax, t);
    s1 += t; s2 += (double)t * t;
    float dd = wrapPi(c.s[i].psi + c.s[i].gam - phi);
    dm += dd; dm2 += (double)dd * dd; m++;
  }
  free(use);
  res.used = m;
  res.rmsMm = rms;
  res.spanMm = tmax - tmin;
  if (m < 30) { res.why = "too_few_frames"; return res; }
  double spread = s2 - s1 * s1 / m;
  double mean = dm / m, var = fmax(dm2 / m - mean * mean, 0.0);
  double sigSlope = spread > 1.0 ? rms / sqrt(spread) : 1.0;
  double sigMeas = sqrt(var / m);
  res.deltaDeg = mean * RAD_TO_DEG;
  res.sigmaDeg = sqrt(sigSlope * sigSlope + sigMeas * sigMeas) * RAD_TO_DEG;
  if (res.spanMm < YAWCAL_MIN_SPAN_MM) res.why = "too_short";
  else if (rms > YAWCAL_RMS_MAX_MM) res.why = "not_one_straight_wall";
  else if (fabsf(res.deltaDeg) > YAWCAL_MAX_CHANGE_DEG - 0.5f) res.why = "too_far_off";
  else if (res.sigmaDeg > YAWCAL_SIGMA_MAX_DEG) res.why = "too_noisy";
  return res;
}

// Ends the calibration of side sensor k: solves, stores a good result, reports
static void yawCalFinish(int k) {
  if (!yc[k].active) return;
  YawResult r = yawCalSolve(k);
  float old = sideM[k].yawDeg;
  if (!r.why) {
    SideRef& w = sideStore.s[k];
    sideM[k].yawDeg = old - r.deltaDeg;
    w.yawDeg = sideM[k].yawDeg;
    w.yawSigDeg = fmaxf(r.sigmaDeg, 0.15f);       // never better than the straightness of a real wall
    w.yawCal = 1;
    w.calPitchDeg = floorPitchDeg(sideM[k].fm);
    w.calRollDeg = floorRollDeg(sideM[k].fm);
    sideSave();
  }
  emit("{\"yawcal\":\"%s\",\"sensor\":\"%s\",%s%s%s\"yaw_deg\":%.2f,\"was_deg\":%.2f,\"change_deg\":%.2f,\"sigma_deg\":%.2f,"
       "\"along_mm\":%.0f,\"rms_mm\":%.1f,\"frames\":%d,\"seen\":%lu,\"no_line\":%lu,\"turning\":%lu,\"driven_mm\":%.0f}",
       r.why ? "failed" : "done", SIDE_NAME[k], r.why ? "\"why\":\"" : "", r.why ? r.why : "", r.why ? "\"," : "",
       sideM[k].yawDeg, old, -r.deltaDeg, r.sigmaDeg, r.spanMm, r.rmsMm, r.used, (unsigned long)yc[k].frames,
       (unsigned long)yc[k].noLine, (unsigned long)yc[k].turning, yc[k].driven);
  yawCalAbort(k);
}

// Main loop: new side frames into a running calibration
static void yawCalTick() {
  for (int k = 0; k < SIDE_N; k++) {
    YawCal& c = yc[k];
    if (!c.active) continue;
    uint16_t d[64]; uint8_t st[64];
    float yawF;
    uint32_t fUs;
    uint32_t seq = tofSnapshot(1 + k, d, st, &yawF, &fUs);
    if (seq == c.lastSeq) continue;
    c.lastSeq = seq;
    if (fabsf(g_yawRate) > YAWCAL_TURN_DPS * DEG_TO_RAD) { c.turning++; continue; }
    Pose pf, rf;
    poseAt(fUs, pf, rf);
    float th = imuAvailable ? P.yawSign * yawF : rf.th;
    yawCalAdd(k, d, st, rf.x, rf.y, th);
    if (c.driven >= YAWCAL_STOP_MM || c.n >= YAWCAL_MAX_N) yawCalFinish(k);
  }
}

// Start and "floorcal": collects about a second of frames of the side sensors and fits their floor
static void sideFloorCalibrate() {
  bool any = false;
  for (int k = 0; k < SIDE_N; k++) if (sideOn[k]) { collectStart(sfc[k], 1 + k); any = true; }
  if (!any) return;
  uint32_t t0 = millis();
  while (millis() - t0 < 4000) {
    bool more = false;
    for (int k = 0; k < SIDE_N; k++) {
      if (!sfc[k].active) continue;
      if (!collectStep(sfc[k], 1 + k)) {
        sfc[k].active = false;
        emit("{\"side_floor\":\"failed\",\"sensor\":\"%s\",\"reason\":\"robot_moved\"}", SIDE_NAME[k]);
      } else if (sfc[k].frames < FLOOR_FRAMES) more = true;
    }
    if (!more) break;
    delay(10);
  }
  for (int k = 0; k < SIDE_N; k++)
    if (sfc[k].active && !sideFloorEvaluate(k, sfc[k])) sideNextMs[k] = millis() + SIDE_RETRY_MS;
}

// "yawcal [right|left] [stop|abort|<deg>]": start (all side sensors, or one), end now, drop, or set by hand
static void yawCalCommand(const char* arg) {
  char w1[12] = "", w2[16] = "";
  if (arg) sscanf(arg, "%11s %15s", w1, w2);
  int k = !strcmp(w1, "right") ? 0 : !strcmp(w1, "left") ? 1 : -1;
  const char* what = k >= 0 ? w2 : w1;
  for (int i = 0; i < SIDE_N; i++) {
    if (k >= 0 && i != k) continue;
    if (!strcmp(what, "stop")) { yawCalFinish(i); continue; }
    if (!strcmp(what, "abort")) {
      if (yc[i].active) emit("{\"yawcal\":\"aborted\",\"sensor\":\"%s\"}", SIDE_NAME[i]);
      yawCalAbort(i);
      continue;
    }
    if (!sideOn[i]) {
      if (k >= 0) emit("{\"error\":\"no_side_sensor\",\"sensor\":\"%s\"}", SIDE_NAME[i]);
      continue;
    }
    if (what[0] && (isdigit((unsigned char)what[0]) || what[0] == '-' || what[0] == '+')) {   // by hand
      float v = atof(what);
      if (v < -180.0f || v > 180.0f) { emit("{\"error\":\"bad_value\"}"); continue; }
      SideRef& w = sideStore.s[i];
      sideM[i].yawDeg = w.yawDeg = v;
      w.yawSigDeg = 0.5f;                          // by hand: not as sure
      w.yawCal = 1;
      w.calPitchDeg = floorPitchDeg(sideM[i].fm);
      w.calRollDeg = floorRollDeg(sideM[i].fm);
      sideSave();
      emit("{\"yawcal\":\"set\",\"sensor\":\"%s\",\"yaw_deg\":%.2f}", SIDE_NAME[i], v);
      continue;
    }
    if (what[0]) { emit("{\"error\":\"bad_args\",\"usage\":\"yawcal [right|left] [stop|abort|<deg>]\"}"); return; }
    if (yawCalStart(i))
      emit("{\"yawcal\":\"started\",\"sensor\":\"%s\",\"yaw_deg\":%.2f,\"note\":\"drive straight beside a straight "
           "wall (0.4 to 2 m away), at least 1.5 m; ends by itself after 2.5 m, or with yawcal stop\"}", SIDE_NAME[i], sideM[i].yawDeg);
  }
  if (k < 0 && !what[0] && !sideCount()) emit("{\"error\":\"no_side_sensor\"}");
}

static void printSideModel(int k) {
  const SideModel& m = sideM[k];
  const SideRef& r = sideStore.s[k];
  emit("{\"side_model\":\"%s\",\"on\":%d,\"fitted\":%d,\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"roll_deg\":%.1f,"
       "\"pins\":\"%s\",\"x_mm\":%.0f,\"y_mm\":%.0f,\"yaw_deg\":%.2f,\"yaw_cal\":%d,\"ref_fitted\":%d,\"yawcal_running\":%d}",
       SIDE_NAME[k], sideOn[k] ? 1 : 0, m.fm.fitted ? 1 : 0, m.fm.h0, floorPitchDeg(m.fm), floorRollDeg(m.fm),
       tofPinsName(m.fm.row0Top, m.fm.transposed), m.x, m.y, m.yawDeg, r.yawCal, r.fitted, yc[k].active ? 1 : 0);
}

// ============================================================================
// ToF processing (sensor task): obstacles and drop-offs relative to the floor plane
// ============================================================================

// yaw: gyro heading at the time the frame was measured (from INT), else the current one
static void processTof(float yaw = g_yaw, uint32_t fUs = 0) {
  FloorModel m;
  portENTER_CRITICAL(&g_mux);
  m = fm;
  portEXIT_CRITICAL(&g_mux);

  const float corridor = ROBOT_HALF_WIDTH_MM + CORRIDOR_MARGIN_MM;
  float minObst = 9999.0f, minCliff = 9999.0f;
  int obstZone = -1, obstN = 0;                       // the nearest obstacle zone, number of obstacle zones
  float obstZ = 0, obstY = 0;                         // its height above the floor, its side offset (+ = left)
  int cliffZones = 0;
  uint16_t dSnap[64];
  uint8_t sSnap[64];
  for (int i = 0; i < 64; i++) {
    dSnap[i] = measurementData.distance_mm[i];
    sSnap[i] = measurementData.target_status[i];
  }

  for (int a = 0; a < 8; a++) {                        // across (left/right)
    float lastOkX = 0.0f;                              // forward distance of the last visible floor point
    for (int k = 0; k < 8; k++) {
      int e = m.row0Top ? (7 - k) : k;                 // steepest (nearest floor) first
      int idx = zoneIndex(a, e, m.transposed);
      int r = idx / 8, c = idx % 8;
      float d = dSnap[idx];
      uint8_t st = sSnap[idx];
      bool valid = (st == 5 || st == 6 || st == 9) && d >= 20.0f;

      float dir[3];
      zoneDir(r, c, m.row0Top, dir, m.transposed);
      float ndu = dot3(m.n, dir);
      bool downward = ndu < -0.03f;
      float xe = 0, ye = 0;
      if (downward) {                                  // where this ray would meet the floor
        float te = m.h0 / (-ndu);
        xe = te * dot3(m.xh, dir);
        ye = te * dot3(m.yh, dir);
      }

      if (valid) {
        float xr = d * dot3(m.xh, dir);
        float yr = d * dot3(m.yh, dir);
        float zr = d * ndu + m.h0;
        float tol = FLOOR_TOL_MM + 0.03f * d;
        if (zr < -fmaxf(CLIFF_DROP_MM, tol + 10.0f)) {
          if (downward && fabsf(ye) <= corridor) {     // ray went past an edge and landed lower
            cliffZones++;
            minCliff = fminf(minCliff, lastOkX);
          }
        } else if (zr > tol && zr > OBST_MIN_Z_MM && zr < OBST_MAX_Z_MM) {
          if (fabsf(yr) <= corridor && xr > 0) {
            obstN++;
            if (xr < minObst) { minObst = xr; obstZone = idx; obstZ = zr; obstY = yr; }
          }
        } else if (fabsf(zr) <= tol) {
          if (downward && fabsf(ye) <= corridor) lastOkX = xr;
        }
      } else {
        // No return where the floor was seen at calibration: possible deep drop (stairwell)
        if (downward && ((m.floorMask >> idx) & 1ULL) && fabsf(ye) <= corridor && xe < CLIFF_LOOK_MM) {
          cliffZones++;
          minCliff = fminf(minCliff, lastOkX);
        }
      }
    }
  }

  float cliffOut = (cliffZones >= CLIFF_MIN_ZONES) ? minCliff : 9999.0f;

  portENTER_CRITICAL(&g_mux);
  for (int i = 0; i < 64; i++) { g_tofSnap[i] = dSnap[i]; g_tofSt[i] = sSnap[i]; }
  g_tofMinMm = minObst;
  g_obstZone = obstZone; g_obstN = obstN; g_obstZ = obstZ; g_obstY = obstY;
  g_cliffMm = cliffOut;
  g_tofYaw = yaw;
  g_frameUs[0] = fUs ? fUs : micros();
  g_tofLastMs = millis();
  g_tofSeq = g_tofSeq + 1;
  portEXIT_CRITICAL(&g_mux);
}

// A side sensor's frame: kept for "tof", the recording, the floor fit, the yaw calibration and the correction
// at the guide walls
static void processSide(int k, float yaw, uint32_t fUs = 0) {
  portENTER_CRITICAL(&g_mux);
  g_frameUs[1 + k] = fUs ? fUs : micros();
  for (int i = 0; i < 64; i++) { g_sideSnap[k][i] = sideData[k].distance_mm[i]; g_sideSt[k][i] = sideData[k].target_status[i]; }
  g_sideYaw[k] = yaw;
  g_sideLastMs[k] = millis();
  g_sideSeq[k] = g_sideSeq[k] + 1;
  portEXIT_CRITICAL(&g_mux);
}

// The newest frame of sensor src (0 forward, 1 + side): distances, status; returns its number
static uint32_t tofSnapshot(int src, uint16_t* d, uint8_t* st, float* yaw, uint32_t* us) {
  uint32_t seq;
  portENTER_CRITICAL(&g_mux);
  if (us) *us = g_frameUs[src];
  if (src == 0) {
    seq = g_tofSeq;
    for (int i = 0; i < 64; i++) { d[i] = g_tofSnap[i]; st[i] = g_tofSt[i]; }
    if (yaw) *yaw = g_tofYaw;
  } else {
    int k = src - 1;
    seq = g_sideSeq[k];
    for (int i = 0; i < 64; i++) { d[i] = g_sideSnap[k][i]; st[i] = g_sideSt[k][i]; }
    if (yaw) *yaw = g_sideYaw[k];
  }
  portEXIT_CRITICAL(&g_mux);
  return seq;
}

// INT of the ToF sensors: the time of the falling edge = the end of a frame
static void IRAM_ATTR onTofInt0() { g_intUs[0] = micros(); g_intN[0] = g_intN[0] + 1; }
static void IRAM_ATTR onTofInt1() { g_intUs[1] = micros(); g_intN[1] = g_intN[1] + 1; }
static void IRAM_ATTR onTofInt2() { g_intUs[2] = micros(); g_intN[2] = g_intN[2] + 1; }

// Reads a frame of sensor k (0 forward, 1 + side) if it has one. yaw, fUs: the gyro heading and micros() in the
// middle of the frame, if INT tells when it ended (the transfer starts a few ms to tens of ms later); else now.
// A sensor is asked only from TOF_POLL_GAP_US after its last frame on (a frame takes 66 ms), or as soon as its
// INT came: each question is a short transfer, and with three sensors they would add up.
static bool tofRead(int k, float& yaw, uint32_t& fUs) {
  SparkFun_VL53L5CX& s = k ? sideDev[k - 1] : sensor;
  uint32_t now = micros();
  bool edge = tofIntOk[k] && (int32_t)(g_intUs[k] - tofReadAtUs[k]) > 0;
  if (!edge && g_tofFrames[k] && (int32_t)(now - tofReadAtUs[k]) < TOF_POLL_GAP_US) return false;
  if (!s.isDataReady()) return false;
  uint32_t t0 = micros();
  bool got = s.getRangingData(k ? &sideData[k - 1] : &measurementData);
  uint32_t us = micros() - t0;
  if (us > g_tofReadUs) g_tofReadUs = us;
  if (!got) return false;
  tofReadAtUs[k] = t0;
  g_tofFrames[k] = g_tofFrames[k] + 1;
  yaw = g_yaw;
  fUs = t0;
  int32_t lag = -1;
  if (tofIntOk[k]) {
    uint32_t edge = g_intUs[k];
    lag = (int32_t)(t0 - edge);
    if (lag >= 0 && lag < TOF_FRAME_US) { fUs = edge - TOF_FRAME_US / 2; yaw = yawAt(fUs); }
    else lag = -1;                                    // no edge for this frame: missed, or not wired after all
  }
  g_tofLagUs[k] = lag;
  return true;
}

// Sensor task: the gyro, and the forward ToF sensor if it shares the gyro's bus (old wiring)
static void sensorTask(void*) {
  for (;;) {
    g_sensBeat = millis();
    if (g_i2cQuiet) { vTaskDelay(5); continue; }       // a restart is coming: no transfer may be cut off
    if (imuAvailable) updateImu();
    float yaw;
    uint32_t fUs;
    if (tofAvailable && !tofOnBus1 && tofRead(0, yaw, fUs)) processTof(yaw, fUs);
    vTaskDelay(1);
  }
}

// ToF task: the sensors on the second bus. Reading a frame takes 8 to 25 ms; in its own task, at a lower
// priority, it no longer holds up the gyro (the I2C driver waits for the transfer without blocking the core).
static void tofTask(void*) {
  for (;;) {
    g_tofBeat = millis();
    if (g_i2cQuiet) { vTaskDelay(5); continue; }
    float yaw;
    uint32_t fUs;
    if (tofAvailable && tofOnBus1 && tofRead(0, yaw, fUs)) processTof(yaw, fUs);
    for (int k = 0; k < SIDE_N; k++)
      if (sideOn[k] && tofRead(1 + k, yaw, fUs)) processSide(k, yaw, fUs);
    vTaskDelay(1);
  }
}

// ============================================================================
// ODOMETRY + MOTION CONTROL
// ============================================================================

// The uncorrected odometry of the last 0.5 s (every control step): where the robot was when a frame was measured
#define RAW_HIST 24
static uint32_t rawHistUs[RAW_HIST];
static float    rawHistX[RAW_HIST], rawHistY[RAW_HIST];
static int      rawHistN = 0;

static void rawHistAdd(uint32_t us) {
  int i = rawHistN % RAW_HIST;
  rawHistUs[i] = us; rawHistX[i] = rawPose.x; rawHistY[i] = rawPose.y;
  rawHistN++;
}

// The pose and the uncorrected odometry at the time `us` (micros()): now, moved back by what the odometry
// drove since (turned into the pose's frame, so corrections in between do not matter). Now if `us` is newer
// than the history, the oldest entry if it is older. Main loop only.
static void poseAt(uint32_t us, Pose& p, Pose& raw) {
  p = pose; raw = rawPose;
  int n = rawHistN < RAW_HIST ? rawHistN : RAW_HIST;
  if (n < 2 || (int32_t)(us - rawHistUs[(rawHistN - 1) % RAW_HIST]) >= 0) return;
  float rx = rawHistX[(rawHistN - n) % RAW_HIST], ry = rawHistY[(rawHistN - n) % RAW_HIST];   // oldest
  for (int k = 1; k < n; k++) {                      // newest first
    int i1 = (rawHistN - k) % RAW_HIST, i0 = (rawHistN - k - 1) % RAW_HIST;
    int32_t a = (int32_t)(us - rawHistUs[i0]), b = (int32_t)(rawHistUs[i1] - us);
    if (a >= 0 && b >= 0) {
      uint32_t span = rawHistUs[i1] - rawHistUs[i0];
      float f = span ? (float)a / (float)span : 1.0f;
      rx = rawHistX[i0] + (rawHistX[i1] - rawHistX[i0]) * f;
      ry = rawHistY[i0] + (rawHistY[i1] - rawHistY[i0]) * f;
      break;
    }
  }
  float bx = rx - rawPose.x, by = ry - rawPose.y;    // back to then, odometry frame
  float w = pose.th - rawPose.th, c = cosf(w), sn = sinf(w);
  raw.x = rx; raw.y = ry;
  p.x = pose.x + c * bx - sn * by;
  p.y = pose.y + sn * bx + c * by;
}

static void setPose(float x, float y, float th) {
  pose.x = x; pose.y = y; pose.th = th;
  yawRef = g_yaw - P.yawSign * th;
}

static void odomUpdate(float dt) {
  int32_t tl = ticks(0), tr = ticks(1);
  float dL = (tl - lastTicks[0]) * P.mmPerTick[0];
  float dR = (tr - lastTicks[1]) * P.mmPerTick[1];
  lastTicks[0] = tl; lastTicks[1] = tr;

  vMeas[0] += 0.4f * (dL / dt - vMeas[0]);
  vMeas[1] += 0.4f * (dR / dt - vMeas[1]);

  float ds = 0.5f * (dL + dR);
  float thNew = imuAvailable ? P.yawSign * (g_yaw - yawRef)
                             : pose.th + (dR - dL) / P.wheelBase;
  float thMid = 0.5f * (pose.th + thNew);
  pose.x += ds * cosf(thMid);
  pose.y += ds * sinf(thMid);
  pose.th = thNew;
  float rawTh = imuAvailable ? P.yawSign * g_yaw : rawPose.th + (dR - dL) / P.wheelBase;
  float rawMid = 0.5f * (rawPose.th + rawTh);
  rawPose.x += ds * cosf(rawMid);
  rawPose.y += ds * sinf(rawMid);
  rawPose.th = rawTh;
  rawHistAdd(micros());

  if (dL == 0 && dR == 0 && fabsf(cmdV) < 1.0f && fabsf(cmdW) < 0.01f) stillTime += dt;
  else stillTime = 0;
  g_robotStill = (stillTime > 0.5f);
}

static void setBody(float v, float w) { cmdV = v; cmdW = w; }

static void bodyRamp(float dt) {
  float mx = (fabsf(cmdV) < fabsf(rampV) ? ACC_V_DECEL : ACC_V) * dt;
  rampV += constrain(cmdV - rampV, -mx, mx);
  mx = (fabsf(cmdW) < fabsf(rampW) ? ACC_W_DECEL : ACC_W) * dt;
  rampW += constrain(cmdW - rampW, -mx, mx);
  tgt[0] = rampV - rampW * P.wheelBase * 0.5f;
  tgt[1] = rampV + rampW * P.wheelBase * 0.5f;
}

static void wheelControl(float dt) {
  for (int i = 0; i < 2; i++) {
    float out = 0;
    if (openLoop) {
      out = olPwm[i];
    } else {
      float vt = tgt[i];
      if (fabsf(vt) < 6.0f) {
        integ[i] = 0;
        stallT[i] = 0;
      } else {
        float tps = fabsf(vt) / P.mmPerTick[i];
        float ff = P.db[i] + tps / P.k[i];
        float err = vt - vMeas[i];
        integ[i] = constrain(integ[i] + err * dt, -WHEEL_INTEG_MAX, WHEEL_INTEG_MAX);
        out = (vt > 0 ? 1.0f : -1.0f) * ff + WHEEL_KP * err + WHEEL_KI * integ[i];
        if (fabsf(vt) > 25.0f && fabsf(vMeas[i]) < 5.0f) stallT[i] += dt;
        else stallT[i] = 0;
        if (stallT[i] > STALL_TIME_S) stalled = true;
      }
    }
    motorSet(i, out);
  }
  motorsFlush(false);
}

static void controlTick(float dt) {
  odomUpdate(dt);
  bodyRamp(dt);
  wheelControl(dt);
}

static uint32_t lastCtl = 0;
static bool controlStep() {
  uint32_t now = millis();
  if (now - lastCtl < CONTROL_PERIOD_MS) return false;
  float dt = (now - lastCtl) * 0.001f;
  lastCtl = now;
  if (dt > 0.1f) dt = 0.1f;
  controlTick(dt);
  return true;
}

// ============================================================================
// OBSTACLE + CLIFF LOGIC (debounced, with hysteresis)
// ============================================================================

static void debounceFeed(Debounce& d, float v) {
  for (int i = 4; i > 0; i--) d.hist[i] = d.hist[i - 1];
  d.hist[0] = v;
  if (d.n < 5) d.n++;
}
static void debounceEval(Debounce& d, float thr, float hyst) {
  if (!d.active) {
    if (d.n >= 2 && d.hist[0] < thr && d.hist[1] < thr) d.active = true;
  } else if (d.n >= 4) {
    float m = fminf(fminf(d.hist[0], d.hist[1]), fminf(d.hist[2], d.hist[3]));
    if (m > thr + hyst) d.active = false;
  }
}
static void debounceReset(Debounce& d) {
  d.n = 0;
  d.active = false;
  for (int i = 0; i < 5; i++) d.hist[i] = 9999;
}

// doorStop > 0: a door is ahead, an obstacle up to doorMax away stops the robot at this distance already
static void obstacleUpdate(float vForward, float doorStop = 0, float doorMax = 0) {
  uint32_t seq, last;
  float mo, mc;
  portENTER_CRITICAL(&g_mux);
  seq = g_tofSeq; mo = g_tofMinMm; mc = g_cliffMm; last = g_tofLastMs;
  portEXIT_CRITICAL(&g_mux);

  if (seq != tofSeqSeen) {
    tofSeqSeen = seq;
    debounceFeed(dbObst, mo);
    debounceFeed(dbCliff, mc);
  }
  tofStale = (last == 0) || (millis() - last > TOF_STALE_MS);

  float vf = fmaxf(vForward, 0.0f);
  float thr = OBST_STOP_MM + vf * OBST_REACTION_S;
  if (doorStop > 0) thr = fmaxf(thr, fminf(doorStop + vf * OBST_REACTION_S, doorMax));
  obstThr = thr;
  debounceEval(dbObst, thr, OBST_HYST_MM);
  debounceEval(dbCliff, CLIFF_STOP_MM + vf * OBST_REACTION_S, CLIFF_HYST_MM);
}

static bool frontBlocked() { return tofAvailable && (dbObst.active || tofStale); }

// What stopped the robot, for its events (AIHub/logs; robot_stops.py lists them): stop distance in use, speed,
// the nearest obstacle zone, the number of obstacle zones, height above the floor and side offset of the nearest,
// whether the floor plane was fitted. For a sensor that stopped sending: how long ago its last frame came.
static void obstDetail(char* out, size_t n) {
  if (tofStale) {
    snprintf(out, n, ",\"age_ms\":%lu", (unsigned long)(millis() - g_tofLastMs));
    return;
  }
  int zone, cnt;
  float z, y;
  portENTER_CRITICAL(&g_mux);
  zone = g_obstZone; cnt = g_obstN; z = g_obstZ; y = g_obstY;
  portEXIT_CRITICAL(&g_mux);
  snprintf(out, n, ",\"thr_mm\":%.0f,\"v\":%.0f,\"zone\":%d,\"zones\":%d,\"z_mm\":%.0f,\"y_mm\":%.0f,\"fl\":%d",
           obstThr, rampV, zone, cnt, z, y, fm.fitted ? 1 : 0);
}
static bool cliffAhead()   { return tofAvailable && cfg.cliffOn && dbCliff.active; }

// ============================================================================
// GUIDE SURFACES: pose correction while driving (algorithm in guide_fix.h)
// ============================================================================

// A new distance sensor frame while the robot drives: correct the pose against the guide surfaces of the map
static void guideTick() {
  if (!gf || !tofAvailable) return;
  uint32_t seq;
  float yawF;
  uint16_t d[64];
  uint8_t s[64];
  portENTER_CRITICAL(&g_mux);
  seq = g_tofSeq; yawF = g_tofYaw;
  uint32_t fUs = g_frameUs[0];
  for (int i = 0; i < 64; i++) { d[i] = g_tofSnap[i]; s[i] = g_tofSt[i]; }
  portEXIT_CRITICAL(&g_mux);
  if (seq == gfSeqSeen) return;
  gfSeqSeen = seq;
  bool driving = state == ST_FOLLOW || state == ST_ALIGN || state == ST_OVERRIDE || state == ST_MANUAL;
  if (!driving || !cfg.guideOn || !navLoaded || navSurfaces(nav) == 0 || !fm.fitted || poseUnsure == 2) return;

  float zx[64], zy[64], zz[64];
  int n = 0;
  for (int i = 0; i < 64; i++) {
    if (s[i] != 5 || d[i] < 20) continue;
    zoneRobot(fm, i / 8, i % 8, d[i], zx[n], zy[n], zz[n]);
    zx[n] += TOF_OFFSET_X_MM;
    n++;
  }
  float thF = P.yawSign * (yawF - yawRef);            // pose at the time of the frame
  Pose pf, rf;
  poseAt(fUs, pf, rf);
  uint32_t t0 = micros();
  GfResult r = gfFrame(*gf, nav, pf.x, pf.y, thF, zx, zy, zz, n, TOF_OFFSET_X_MM, GF_DEF_RANGE_MM);
  uint32_t us = micros() - t0;
  if (us > gfMaxUs) gfMaxUs = us;
  if (!r.applied) return;
  setPose(pose.x + r.dx, pose.y + r.dy, pose.th + r.dth);   // the rotation is about the robot
  hitVer++;
  float step = hyp(r.dx, r.dy);
  gfSumMm += step;
  if (step > GUIDE_STEP_MM) {                                // which surfaces, and how far off each was
    char w[110] = "";
    int o = 0;
    for (int i = 0; i < r.matched; i++) o += snprintf(w + o, sizeof(w) - o, "%s[%d,%.0f]", i ? "," : "", r.guide[i], r.off[i]);
    emit("{\"event\":\"guide_step\",\"x\":%.0f,\"y\":%.0f,\"dx\":%.0f,\"dy\":%.0f,\"dth_deg\":%.1f,\"blind_mm\":%.0f,\"walls\":[%s]}",
         pose.x, pose.y, r.dx, r.dy, r.dth * RAD_TO_DEG, r.blindMm, w);
  }
  if (r.blindMm >= GUIDE_FOUND_MM)
    emit("{\"event\":\"guide_found\",\"after_mm\":%.0f,\"dx\":%.0f,\"dy\":%.0f,\"dth_deg\":%.1f,\"walls\":%d}",
         r.blindMm, r.dx, r.dy, r.dth * RAD_TO_DEG, r.matched);
}

// The wall line of side sensor k in the robot frame (for gfSideFrame)
static void sideSegRobot(int k, const SideLine& L, GfSeg& g) {
  float w = sideM[k].yawDeg * DEG_TO_RAD, c = cosf(w), s = sinf(w);
  g.px = sideM[k].x + c * L.ma - s * L.mb;
  g.py = sideM[k].y + s * L.ma + c * L.mb;
  g.ux = c * L.da - s * L.db;
  g.uy = s * L.da + c * L.db;
  g.len = L.len;
}

// New frames of the side sensors while the robot drives: their wall lines correct the pose (gfSideFrame).
// A sensor takes part once its floor was fitted (now or before: its reference); it turns the pose only once
// its yaw was calibrated (yawcal).
static uint32_t gfSideSeen[SIDE_N] = {0, 0};
static void sideGuideTick() {
  if (!gf) return;
  bool driving = state == ST_FOLLOW || state == ST_ALIGN || state == ST_OVERRIDE || state == ST_MANUAL;
  for (int k = 0; k < SIDE_N; k++) {
    if (!sideOn[k]) continue;
    uint16_t d[64]; uint8_t st[64];
    float yawF;
    uint32_t fUs;
    uint32_t seq = tofSnapshot(1 + k, d, st, &yawF, &fUs);
    if (seq == gfSideSeen[k]) continue;
    gfSideSeen[k] = seq;
    if (!driving || !cfg.guideOn || !cfg.sideGuideOn || !navLoaded || navSurfaces(nav) == 0 || poseUnsure == 2) continue;
    if (!sideM[k].fm.fitted && !sideStore.s[k].fitted) continue;
    SideLine L;
    GfSeg seg;
    bool have = sideWallLine(k, d, st, L);
    if (have) sideSegRobot(k, L, seg);
    float thF = P.yawSign * (yawF - yawRef);            // pose at the time of the frame
    Pose pf, rf;
    poseAt(fUs, pf, rf);
    uint32_t t0 = micros();
    GfResult r = gfSideFrame(*gf, nav, k, pf.x, pf.y, thF, have ? &seg : nullptr,
                             sideStore.s[k].yawCal ? sideStore.s[k].yawSigDeg : -1.0f);
    uint32_t us = micros() - t0;
    if (us > gfMaxUs) gfMaxUs = us;
    if (!r.applied) continue;
    setPose(pose.x + r.dx, pose.y + r.dy, pose.th + r.dth);
    hitVer++;
    float step = hyp(r.dx, r.dy);
    gfSumMm += step;
    if (step > GUIDE_STEP_MM)
      emit("{\"event\":\"guide_step\",\"sensor\":\"%s\",\"x\":%.0f,\"y\":%.0f,\"dx\":%.0f,\"dy\":%.0f,\"dth_deg\":%.1f,"
           "\"blind_mm\":%.0f,\"walls\":[[%d,%.0f]]}", SIDE_NAME[k], pose.x, pose.y, r.dx, r.dy, r.dth * RAD_TO_DEG,
           r.blindMm, r.guide[0], r.off[0]);
    if (r.blindMm >= GUIDE_FOUND_MM)
      emit("{\"event\":\"guide_found\",\"sensor\":\"%s\",\"after_mm\":%.0f,\"dx\":%.0f,\"dy\":%.0f,\"dth_deg\":%.1f,\"walls\":1}",
           SIDE_NAME[k], r.blindMm, r.dx, r.dy, r.dth * RAD_TO_DEG);
  }
}

// The pose was set by hand (at, teach): the wall points seen so far belong to the old pose
static void guideReset() { if (gf) gfReset(*gf); }

// ============================================================================
// PATH RECORDING / MERGING
// ============================================================================

static bool recAppend(float x, float y) {
  if (rec.nPts >= MAX_POINTS) return false;
  rec.pts[rec.nPts].x = x;
  rec.pts[rec.nPts].y = y;
  rec.nPts++;
  pathVer++;
  return true;
}

static bool recMark(const char* name) {
  if (rec.nMarks >= MAX_MARKS) return false;
  if (rec.nPts == 0 ||
      hyp(pose.x - rec.pts[rec.nPts - 1].x, pose.y - rec.pts[rec.nPts - 1].y) > 2.0f) {
    if (!recAppend(pose.x, pose.y)) return false;
  }
  Mark& m = rec.marks[rec.nMarks];
  memset(&m, 0, sizeof(m));
  strncpy(m.name, name, sizeof(m.name) - 1);
  m.idx = rec.nPts - 1;
  m.x = rec.pts[m.idx].x;
  m.y = rec.pts[m.idx].y;
  m.th = wrapPi(pose.th);
  rec.nMarks++;
  pathVer++;
  return true;
}

static float* cumBuf = nullptr;                                     // heap, see gf

// The large buffers (see gf). Returns false if one could not be allocated.
static bool allocBuffers() {
  if (!gf)       { gf = (GuideFix*)malloc(sizeof(GuideFix)); if (gf) gfInit(*gf); }
  if (!mapRoute) mapRoute = (Pt*)calloc(MAX_POINTS, sizeof(Pt));
  if (!cumBuf)   cumBuf   = (float*)calloc(MAX_POINTS, sizeof(float));
  return gf && mapRoute && cumBuf;
}

static bool mergeRuns(PathData& A, const PathData& B) {
  if (A.nMarks != B.nMarks || A.nMarks < 2) return false;
  float w = A.runs;
  for (int j = 0; j < A.nMarks - 1; j++) {
    int a0 = A.marks[j].idx, a1 = A.marks[j + 1].idx;
    int b0 = B.marks[j].idx, b1 = B.marks[j + 1].idx;
    int nA = a1 - a0, nB = b1 - b0;
    if (nA <= 0 || nB <= 0) continue;
    cumBuf[0] = 0;
    for (int k = 1; k <= nB; k++)
      cumBuf[k] = cumBuf[k - 1] + hyp(B.pts[b0 + k].x - B.pts[b0 + k - 1].x,
                                      B.pts[b0 + k].y - B.pts[b0 + k - 1].y);
    float total = cumBuf[nB];
    int k = 0;
    for (int i = (j == 0 ? 0 : 1); i <= nA; i++) {
      float s = total * (float)i / (float)nA;
      while (k < nB - 1 && cumBuf[k + 1] < s) k++;
      float seg = cumBuf[k + 1] - cumBuf[k];
      float f = seg > 1e-3f ? (s - cumBuf[k]) / seg : 0.0f;
      f = constrain(f, 0.0f, 1.0f);
      float bx = B.pts[b0 + k].x + f * (B.pts[b0 + k + 1].x - B.pts[b0 + k].x);
      float by = B.pts[b0 + k].y + f * (B.pts[b0 + k + 1].y - B.pts[b0 + k].y);
      Pt& a = A.pts[a0 + i];
      a.x = (a.x * w + bx) / (w + 1.0f);
      a.y = (a.y * w + by) / (w + 1.0f);
    }
  }
  for (int j = 0; j < A.nMarks; j++) {
    float sa = sinf(A.marks[j].th) * w + sinf(B.marks[j].th);
    float ca = cosf(A.marks[j].th) * w + cosf(B.marks[j].th);
    A.marks[j].th = atan2f(sa, ca);
    A.marks[j].x = A.pts[A.marks[j].idx].x;
    A.marks[j].y = A.pts[A.marks[j].idx].y;
  }
  if (A.runs < 255) A.runs++;
  pathVer++;
  return true;
}

static void savePath() {
  path.magic = PATH_MAGIC;
  if (!saveBlob("/path.bin", &path, sizeof(path))) emit("{\"error\":\"path_save_failed\"}");
}

// Returns 1 = loaded, 2 = converted from firmware 0.4 (16 marks with wall scans), 3 = converted from
// firmware 0.5 / 0.6 (32 marks with wall scans; the scans are dropped), 0 = no path
static int loadPath() {
  memset(&path, 0, sizeof(path));
  size_t n = blobSize("/path.bin");
  size_t head = offsetof(PathData, marks);
  int rc = 0;
  if (n == sizeof(path)) {
    rc = loadBlob("/path.bin", &path, sizeof(path)) ? 1 : 0;
    if (rc && path.magic != PATH_MAGIC) rc = 0;
  } else if (n == head + MAX_MARKS_V4 * MARK_V6_BYTES || n == head + MAX_MARKS * MARK_V6_BYTES) {
    uint8_t* buf = (uint8_t*)malloc(n);
    int maxMarks = (n == head + MAX_MARKS_V4 * MARK_V6_BYTES) ? MAX_MARKS_V4 : MAX_MARKS;
    if (buf && loadBlob("/path.bin", buf, n)) {
      memcpy(&path, buf, head);                        // magic, counts and the points have the same layout
      if (path.magic == PATH_MAGIC_V6 && path.nMarks <= maxMarks) {
        for (int i = 0; i < path.nMarks; i++) {
          const uint8_t* m = buf + head + i * MARK_V6_BYTES;
          Mark& k = path.marks[i];
          memcpy(k.name, m, sizeof(k.name));
          k.name[NAV_MAX_NAME_BYTES] = 0;
          memcpy(&k.idx, m + 16, 2);
          memcpy(&k.x, m + 20, 4); memcpy(&k.y, m + 24, 4); memcpy(&k.th, m + 28, 4);
        }
        path.magic = PATH_MAGIC;
        rc = maxMarks == MAX_MARKS_V4 ? 2 : 3;
      }
    }
    free(buf);
  }
  if (rc && (path.nPts > MAX_POINTS || path.nMarks > MAX_MARKS)) rc = 0;
  for (int i = 0; rc && i < path.nMarks; i++) if (path.marks[i].idx >= path.nPts) rc = 0;
  if (!rc) memset(&path, 0, sizeof(path));
  return rc;
}

static void navAtFromPose();
static void guideReset();

// Loads /nav.txt (the map graph from the floor-plan editor) and notes whether /grid.bin exists
static void loadNavFiles(bool announce) {
  navLoaded = false;
  navCrc = 0;
  navGridBytes = (uint32_t)blobSize("/grid.bin");
  size_t n = blobSize("/nav.txt");
  if (n == 0 || n > 32 * 1024) { navInit(nav); guideReset(); navAtFromPose(); return; }
  uint8_t* buf = (uint8_t*)malloc(n);
  if (!buf) { emit("{\"error\":\"nav_out_of_memory\"}"); return; }
  if (loadBlob("/nav.txt", buf, n)) {
    navInit(nav);
    char line[200];
    size_t a = 0;
    bool ok = true;
    while (ok && a < n) {
      size_t e = a;
      while (e < n && buf[e] != '\n') e++;
      size_t L = e - a;
      if (L >= sizeof(line)) { navFail(nav, "line_too_long"); break; }
      memcpy(line, buf + a, L);
      line[L] = 0;
      ok = navParseLine(nav, line);
      a = e + 1;
    }
    navLoaded = navFinish(nav);
    navCrc = crc32buf(buf, n);
    if (!navLoaded) emit("{\"error\":\"nav_file_invalid\",\"reason\":\"%s\",\"line\":%d}",
                         nav.error ? nav.error : "?", nav.errorLine);
  }
  free(buf);
  if (!navLoaded) nav.nGuides = nav.nDoors = 0;          // no guides of a broken file
  guideReset();
  navAtFromPose();
  if (navLoaded && announce)
    emit("{\"event\":\"nav_loaded\",\"nodes\":%d,\"edges\":%d,\"guides\":%d,\"doors\":%d,\"grid\":%d,\"crc\":%lu}",
         nav.nNodes, nav.nEdges, nav.nGuides, nav.nDoors, navGridBytes > 0 ? 1 : 0, (unsigned long)navCrc);
}

// A location name inside a JSON string (names from the editor may contain quotes or backslashes)
static const char* jsonName(char* out, size_t size, const char* in) {
  size_t n = 0;
  for (; *in && n + 3 < size; ++in) {
    unsigned char c = (unsigned char)*in;
    if (c == '"' || c == '\\') out[n++] = '\\';
    out[n++] = c < 0x20 ? ' ' : (char)c;
  }
  out[n] = 0;
  return out;
}
#define NAME_JSON_LEN (2 * NAV_MAX_NAME_BYTES + 4)

// Map location the robot stands on (-1 = none), from the pose
static void navAtFromPose() {
  if (poseUnsure == 2) { navAt = -1; return; }           // lost in a reset
  navAt = -1;
  if (!navLoaded) return;
  float d = 0;
  int n = navNearestNode(nav, pose.x, pose.y, &d);
  if (n >= 0 && d <= NAV_AT_MM) navAt = n;
}

static int findMark(const char* s) {
  if (!s || !*s) return -1;
  bool num = true;
  for (const char* c = s; *c; ++c) if (!isdigit((unsigned char)*c)) num = false;
  if (num) {
    int i = atoi(s);
    return (i >= 0 && i < path.nMarks) ? i : -1;
  }
  for (int i = 0; i < path.nMarks; i++)
    if (strcasecmp(path.marks[i].name, s) == 0) return i;
  return -1;
}

// ============================================================================
// STATE MACHINE: TEACH / FOLLOW / ALIGN / OVERRIDE
// ============================================================================

static void abortAll(const char* why) {
  setBody(0, 0);
  teleV = teleW = 0;
  openLoop = false;
  autoResumeAt = 0;
  if (state != ST_IDLE) emit("{\"event\":\"aborted\",\"reason\":\"%s\"}", why);
  if (state == ST_TEACH) pathVer++;
  if (mapRouteShown) { mapRouteShown = false; pathVer++; }   // the hub shows the taught route again
  state = ST_IDLE;
}

static void enterOverride(const char* reason, bool moved) {
  setBody(0, 0);
  teleV = teleW = 0;
  overrideMoved = moved;
  autoResumeAt = 0;
  state = ST_OVERRIDE;
  emit("{\"event\":\"override\",\"reason\":\"%s\",\"hint\":\"drive with 8/2/4/6/7/9, 0 = rejoin path, ! = abort\"}", reason);
}

// Find the best path point to rejoin (nearest within a window in travel direction) and resume
static void resumeNavigation() {
  int best = curIdx;
  float bestD2 = 1e18f;
  for (int k = -REJOIN_BACK_PTS; k <= REJOIN_WINDOW_PTS; k++) {
    int idx = curIdx + navDir * k;
    if (idx < 0 || idx >= routeN) continue;
    if (navDir > 0 && idx > navTarget) continue;
    if (navDir < 0 && idx < navTarget) continue;
    float d2 = dist2(pose.x, pose.y, route[idx].x, route[idx].y);
    if (d2 < bestD2) { bestD2 = d2; best = idx; }
  }
  float dist = sqrtf(bestD2);
  if (dist > REJOIN_MAX_DIST_MM) { abortAll("cannot_rejoin_too_far"); return; }
  curIdx = best;
  rotating = false;
  waitingPrinted = false;
  rejoining = true;
  stalled = false;
  autoResumeAt = 0;
  teleV = teleW = 0;
  state = ST_FOLLOW;
  emit("{\"event\":\"rejoin\",\"idx\":%d,\"dist_mm\":%.0f}", curIdx, dist);
}

static void overrideTick() {
  obstacleUpdate(fmaxf(cmdV, 0.0f));
  float v = teleV, w = teleW;
  if (v > 0 && (frontBlocked() || cliffAhead())) {
    { char det[140] = ""; if (!cliffAhead()) obstDetail(det, sizeof(det));
      emit("{\"event\":\"override_blocked\",\"reason\":\"%s\"%s}", cliffAhead() ? "cliff" : "obstacle", det); }
    teleV = teleW = 0;
    v = w = 0;
    autoResumeAt = 0;
  }
  setBody(v, w);
  if (autoResumeAt && millis() >= autoResumeAt) {
    autoResumeAt = 0;
    resumeNavigation();
  }
}

static void startManual() {
  teleV = teleW = 0;
  manualIdleSince = millis();
  state = ST_MANUAL;
}

static void manualTick() {
  obstacleUpdate(fmaxf(cmdV, 0.0f));
  float v = teleV, w = teleW;
  if (v > 0 && (frontBlocked() || cliffAhead())) {
    { char det[140] = ""; if (!cliffAhead()) obstDetail(det, sizeof(det));
      emit("{\"event\":\"manual_blocked\",\"reason\":\"%s\"%s}", cliffAhead() ? "cliff" : "obstacle", det); }
    teleV = teleW = 0;
    v = w = 0;
  }
  setBody(v, w);
  if (teleV != 0 || teleW != 0) manualIdleSince = millis();
  else if (millis() - manualIdleSince > 1500) state = ST_IDLE;
}

static void teachTick() {
  obstacleUpdate(fmaxf(cmdV, 0.0f));
  float v = teleV, w = teleW;
  if (v > 0 && (frontBlocked() || cliffAhead())) {
    { char det[140] = ""; if (!cliffAhead()) obstDetail(det, sizeof(det));
      emit("{\"event\":\"teach_blocked\",\"reason\":\"%s\"%s}", cliffAhead() ? "cliff" : "obstacle", det); }
    teleV = teleW = 0;
    v = w = 0;
  }
  setBody(v, w);
  if (rec.nPts == 0) return;
  const Pt& l = rec.pts[rec.nPts - 1];
  if (hyp(pose.x - l.x, pose.y - l.y) >= PATH_SPACING_MM) {
    if (!recAppend(pose.x, pose.y)) {
      teleV = teleW = 0;
      emit("{\"error\":\"path_memory_full\"}");
    }
  }
}

static void finishArrival() {
  setBody(0, 0);
  curIdx = navTarget;
  char nm[NAME_JSON_LEN];
  jsonName(nm, sizeof(nm), goal.name);

  // Without guide surfaces, the robot assumes it stands exactly on the goal. With them, the corrected pose is
  // the better estimate and is kept.
  bool guided = cfg.guideOn && navLoaded && navSurfaces(nav) > 0;
  if (SNAP_POSE_TO_MARK && !guided)
    setPose(goal.x, goal.y, goal.hasTh ? pose.th + wrapPi(goal.th - pose.th) : pose.th);

  state = ST_IDLE;
  if (navOnMap) navAt = goal.node;
  if (mapRouteShown) { mapRouteShown = false; pathVer++; }
  emit("{\"event\":\"arrived\",\"mark\":\"%s\",\"map\":%d,\"guide_fixes\":%lu,\"blind_mm\":%.0f}", nm,
       navOnMap ? 1 : 0, (unsigned long)(gf ? gf->st.applied : 0), gf ? gfBlind(*gf) : 0.0f);
}

static void alignTick() {
  if (!goal.hasTh) { finishArrival(); return; }          // a location without a heading: stay as we are
  float err = wrapPi(goal.th - pose.th);
  if (fabsf(err) < ALIGN_TOL_RAD) { finishArrival(); return; }
  float w = constrain(ROT_KP * err, -ROT_MAX_W, ROT_MAX_W);
  if (fabsf(w) < ROT_MIN_W) w = (err > 0 ? 1.0f : -1.0f) * ROT_MIN_W;
  setBody(0, w);
}

// The door the route leads through next, if the robot is facing it and near enough to have to wait: its number,
// or -1. *dist = distance to it according to the pose.
static int doorAhead(float* dist) {
  if (!navLoaded || !nav.nDoors) return -1;
  NavPt c;
  int k = navDoorAhead(nav, route, routeN, curIdx, navDir, pose.x, pose.y, DOOR_LOOK_MM, &c, dist);
  if (k < 0 || nav.doors[k].stop <= 0 || *dist > nav.doors[k].stop + 2 * DOOR_POSE_TOL_MM) return -1;
  float ahead = (c.x - pose.x) * cosf(pose.th) + (c.y - pose.y) * sinf(pose.th);
  return ahead >= DOOR_FACING_COS * *dist ? k : -1;
}

static void followTick() {
  const int t = navTarget;

  // Advance progress index to the closest path point in travel direction
  for (;;) {
    int n = curIdx + navDir;
    if ((navDir > 0 && n > t) || (navDir < 0 && n < t)) break;
    if (dist2(pose.x, pose.y, route[n].x, route[n].y) <
        dist2(pose.x, pose.y, route[curIdx].x, route[curIdx].y)) curIdx = n;
    else break;
  }

  // A closed door on the route stops the robot farther away than other obstacles. The measured distance decides
  // (the pose may be off); what is seen well behind the door's place, through the open door, does not count.
  float dDoor = 0;
  int door = doorAhead(&dDoor);
  obstacleUpdate(fmaxf(rampV, 0.0f), door >= 0 ? nav.doors[door].stop : 0.0f, dDoor + DOOR_POSE_TOL_MM);

  // Path deviation supervision
  float dDev = hyp(pose.x - route[curIdx].x, pose.y - route[curIdx].y);
  if (rejoining && dDev < 150.0f) { rejoining = false; emit("{\"event\":\"back_on_path\"}"); }
  if (!rejoining && dDev > FOLLOW_MAX_DEVIATION_MM) { abortAll("off_path"); return; }

  float dGoal = hyp(pose.x - route[t].x, pose.y - route[t].y);

  // Look-ahead target
  float L = constrain(LOOKAHEAD_MIN_MM + LOOKAHEAD_GAIN * fabsf(rampV), LOOKAHEAD_MIN_MM, LOOKAHEAD_MAX_MM);
  int j = curIdx;
  while (j != t && hyp(pose.x - route[j].x, pose.y - route[j].y) < L) j += navDir;

  float dx = route[j].x - pose.x, dy = route[j].y - pose.y;
  float c = cosf(pose.th), s = sinf(pose.th);
  float lx = c * dx + s * dy;
  float ly = -s * dx + c * dy;
  float alpha = atan2f(ly, lx);

  // Arrival at the goal point
  if (dGoal < ARRIVE_TOL_MM || (curIdx == t && dGoal < 3.0f * ARRIVE_TOL_MM && lx < 0)) {
    setBody(0, 0);
    rotating = false;
    state = ST_ALIGN;
    return;
  }

  // Rotate in place if the target is far off to the side or behind (also handles U-turns / rejoining)
  if (!rotating && fabsf(alpha) > ROT_ENTER_RAD) rotating = true;
  if (rotating && fabsf(alpha) < ROT_EXIT_RAD) rotating = false;

  float v, w;
  if (rotating) {
    v = 0;
    w = constrain(ROT_KP * alpha, -ROT_MAX_W, ROT_MAX_W);
    if (fabsf(w) < ROT_MIN_W) w = (alpha > 0 ? 1.0f : -1.0f) * ROT_MIN_W;
  } else {
    float rem = (curIdx == t) ? dGoal : fabsf((float)(t - curIdx)) * PATH_SPACING_MM;
    v = V_CRUISE_MM_S * constrain(1.0f - 0.7f * fabsf(alpha) / (PI / 2.0f), 0.35f, 1.0f);
    v = fminf(v, V_MIN_MM_S + 0.8f * rem);
    float kappa = 2.0f * ly / (lx * lx + ly * ly + 1e-6f);
    w = constrain(v * kappa, -W_MAX, W_MAX);

    if (cliffAhead()) {                                    // never drive towards a drop-off
      emit("{\"event\":\"cliff\",\"dist_mm\":%.0f}", dbCliff.hist[0]);
      enterOverride("cliff", false);
      return;
    }
    if (frontBlocked()) {
      v = 0; w = 0;
      if (!waitingPrinted) {
        waitingPrinted = true;
        if (!tofStale && door >= 0 && fabsf(dbObst.hist[0] - dDoor) < DOOR_POSE_TOL_MM)
          emit("{\"event\":\"waiting\",\"reason\":\"door\",\"door\":%d,\"tof_mm\":%.0f}", door, dbObst.hist[0]);
        else {
          char det[140];
          obstDetail(det, sizeof(det));
          emit("{\"event\":\"waiting\",\"reason\":\"%s\",\"tof_mm\":%.0f%s}",
               tofStale ? "tof_stale" : "obstacle", dbObst.hist[0], det);
        }
      }
    } else if (waitingPrinted) {
      waitingPrinted = false;
      emit("{\"event\":\"resumed\"}");
    }
  }
  setBody(v, w);
}

static void runState() {
  switch (state) {
    case ST_TEACH:    teachTick();    break;
    case ST_FOLLOW:   followTick();   break;
    case ST_ALIGN:    alignTick();    break;
    case ST_OVERRIDE: overrideTick(); break;
    case ST_MANUAL:   manualTick();   break;
    default: break;
  }
  if (navAt >= 0 && (!navLoaded || hyp(pose.x - nav.nodes[navAt].x, pose.y - nav.nodes[navAt].y) > NAV_AT_MM)) navAt = -1;
  if (stalled) {
    stalled = false;
    if (state == ST_TEACH || state == ST_OVERRIDE || state == ST_MANUAL) { teleV = teleW = 0; emit("{\"event\":\"stalled\"}"); }
    else if (state != ST_IDLE) abortAll("stalled");
  }
}

// ============================================================================
// CALIBRATION (blocking)
// ============================================================================

static bool tickWait(uint32_t ms) {
  uint32_t t0 = millis();
  bool ok = true;
  g_busyDepth++;
  while (millis() - t0 < ms) {
    if (Serial.available() && Serial.peek() == '!') { Serial.read(); ok = false; break; }
    if (g_abortReq) { g_abortReq = false; ok = false; break; }
    controlStep();
    delay(1);
  }
  g_busyDepth--;
  return ok;
}

static void calAbort() {
  openLoop = false;
  setBody(0, 0);
  motorsStop();
  state = ST_IDLE;
  emit("{\"cal\":\"aborted\"}");
}
#define CAL_WAIT(ms) do { if (!tickWait(ms)) { calAbort(); return; } } while (0)

static void calFail(const char* why) {
  openLoop = false;
  setBody(0, 0);
  motorsStop();
  state = ST_IDLE;
  emit("{\"cal\":\"failed\",\"reason\":\"%s\"}", why);
}

static void calibrate() {
  if (!imuAvailable) { emit("{\"error\":\"imu_required_for_cal\"}"); return; }
  state = ST_CAL;
  setBody(0, 0);
  emit("{\"cal\":\"start\",\"note\":\"needs ~1.5 m free ahead and 1 m turning room; send ! to abort\"}");
  CAL_WAIT(1500);

  // ---- Step 1: PWM response of each motor at two levels (open loop) ----
  const float lv[2] = {110.0f, 190.0f};
  float tpsRaw[2][2];
  int32_t start[2] = {enc[0].count, enc[1].count};
  openLoop = true;
  for (int s = 0; s < 2; s++) {
    olPwm[0] = olPwm[1] = lv[s];
    CAL_WAIT(800);
    int32_t a[2] = {enc[0].count, enc[1].count};
    CAL_WAIT(1200);
    for (int i = 0; i < 2; i++) tpsRaw[s][i] = (enc[i].count - a[i]) / 1.2f;
  }

  if (fabsf(tpsRaw[1][0]) < 5.0f && fabsf(tpsRaw[1][1]) < 5.0f) {   // nothing moved forward at all
    calFail("wheels_not_turning_forward_teensy_ir_obstacle_stop");
    return;
  }
  for (int i = 0; i < 2; i++) {
    if (fabsf(tpsRaw[1][i]) < 5.0f) {
      calFail(i == 0 ? "left_encoder_not_counting" : "right_encoder_not_counting");
      return;
    }
    P.encSign[i] = tpsRaw[1][i] > 0 ? 1 : -1;
  }

  olPwm[0] = olPwm[1] = -150.0f;
  uint32_t tb = millis();
  for (;;) {
    float avg = 0.5f * ((enc[0].count - start[0]) * (float)P.encSign[0] +
                        (enc[1].count - start[1]) * (float)P.encSign[1]);
    if (avg <= 0 || millis() - tb > 6000) break;
    CAL_WAIT(20);
  }
  olPwm[0] = olPwm[1] = 0;
  CAL_WAIT(500);
  openLoop = false;

  for (int i = 0; i < 2; i++) {
    float t1 = tpsRaw[0][i] * P.encSign[i];
    float t2 = tpsRaw[1][i] * P.encSign[i];
    float k = (t2 - t1) / (lv[1] - lv[0]);
    if (k < 0.5f) { calFail("motor_response_invalid"); return; }
    P.k[i] = k;
    P.db[i] = constrain(lv[0] - t1 / k, 0.0f, 120.0f);
  }
  emit("{\"cal\":\"pwm\",\"kL\":%.2f,\"dbL\":%.1f,\"kR\":%.2f,\"dbR\":%.1f}",
       P.k[0], P.db[0], P.k[1], P.db[1]);

  // ---- Step 2: spin one gyro turn: yaw sign + effective wheel base ----
  float yaw0 = g_yaw;
  int32_t a0 = ticks(0), a1 = ticks(1);
  setBody(0, 0.7f);                                  // within the Robofriend's wheel speed limit (~9 s per turn)
  uint32_t t0 = millis();
  while (fabsf(g_yaw - yaw0) < TWO_PI && millis() - t0 < 15000) CAL_WAIT(20);
  setBody(0, 0);
  CAL_WAIT(800);
  float dYaw = g_yaw - yaw0;
  float dL = (ticks(0) - a0) * P.mmPerTick[0];
  float dR = (ticks(1) - a1) * P.mmPerTick[1];
  if (fabsf(dYaw) < 3.0f) { calFail("gyro_saw_no_rotation"); return; }
  if (dR - dL <= 0) { calFail("spin_ticks_invalid_check_motor_invert"); return; }
  P.yawSign = dYaw > 0 ? 1 : -1;
  P.wheelBase = (dR - dL) / fabsf(dYaw);
  if (P.wheelBase < 50.0f || P.wheelBase > 500.0f) { calFail("wheel_base_out_of_range"); return; }
  emit("{\"cal\":\"spin\",\"yaw_sign\":%d,\"wheel_base_mm\":%.1f}", P.yawSign, P.wheelBase);

  // ---- Step 3: straight drive forward and back: right/left wheel scale ratio via gyro ----
  float rSum = 0;
  for (int dirn = 1; dirn >= -1; dirn -= 2) {
    float y0 = g_yaw;
    int32_t b0 = ticks(0), b1 = ticks(1);
    setBody(dirn * 100.0f, 0);
    CAL_WAIT(3000);
    setBody(0, 0);
    CAL_WAIT(800);
    float eL = (ticks(0) - b0) * P.mmPerTick[0];
    float eR = (ticks(1) - b1) * P.mmPerTick[1];
    float dTh = P.yawSign * (g_yaw - y0);
    if (fabsf(eR) < 50.0f) { calFail("straight_drive_too_short"); return; }
    rSum += (dTh * P.wheelBase + eL) / eR;
  }
  float r = 0.5f * rSum;
  if (r < 0.9f || r > 1.1f) { calFail("wheel_ratio_out_of_range"); return; }
  P.mmPerTick[1] = P.mmPerTick[0] * r;
  emit("{\"cal\":\"straight\",\"right_scale_ratio\":%.4f}", r);

  P.calibrated = 1;
  saveBlob("/params.bin", &P, sizeof(P));
  setPose(0, 0, 0);
  poseUnsure = 0;
  lastTicks[0] = ticks(0); lastTicks[1] = ticks(1);
  state = ST_IDLE;
  emit("{\"cal\":\"done\",\"note\":\"put the robot back on the homebase; run 'dist' and 'scale' to tune distance\"}");
}

static void distanceTest() {
  if (!P.calibrated) { emit("{\"error\":\"run_cal_first\"}"); return; }
  state = ST_CAL;
  int32_t a0 = ticks(0), a1 = ticks(1);
  setBody(120.0f, 0);
  for (;;) {
    float d = 0.5f * ((ticks(0) - a0) * P.mmPerTick[0] + (ticks(1) - a1) * P.mmPerTick[1]);
    if (d >= 1000.0f) break;
    if (!tickWait(20)) { calAbort(); return; }
  }
  setBody(0, 0);
  if (!tickWait(800)) { calAbort(); return; }
  lastDistTest = 0.5f * ((ticks(0) - a0) * P.mmPerTick[0] + (ticks(1) - a1) * P.mmPerTick[1]);
  state = ST_IDLE;
  emit("{\"dist\":\"done\",\"odometry_mm\":%.1f,\"note\":\"measure the real distance, then send: scale <mm>\"}", lastDistTest);
}

static void pulseTest() {
  state = ST_CAL;
  int32_t a[2] = {enc[0].count, enc[1].count};
  openLoop = true;
  olPwm[0] = olPwm[1] = 100.0f;
  if (!tickWait(1000)) { calAbort(); return; }
  olPwm[0] = olPwm[1] = 0;
  openLoop = false;
  if (!tickWait(300)) { calAbort(); return; }
  state = ST_IDLE;
  emit("{\"test\":\"done\",\"raw_ticks_left\":%ld,\"raw_ticks_right\":%ld,\"note\":\"robot should have moved forward\"}",
       (long)(enc[0].count - a[0]), (long)(enc[1].count - a[1]));
}

// ============================================================================
// MOTOR CURVES ("motorcal", blocking). The Teensy turns a drive speed into a PWM duty through a table per
// wheel and direction (8 points: speeds 0, 36, 73 ... 255). motorcal makes all four tables give the same,
// proportional wheel speed:
//   1. sweep: 13 levels, each forward and then backward (the robot stays about in place), through the
//      Teensy's default tables ("C X"): speed of each wheel and direction as a function of the PWM duty
//   2. first tables: the duty that gives vTop * speed / 255, read from the measured curves
//      (vTop = the top speed of the slowest wheel and direction)
//   3. MC_PASSES correction passes: drive each table speed forward and back with the new tables, measure,
//      and move each duty by the remaining speed error (the curves bend between the measured levels)
//   4. send the tables ("C L|R|l|r <point> <duty>") and store them on the Teensy ("C S")
// ============================================================================

#define MC_POINTS    8                        // = CURVE_POINTS of the Teensy (speeds 0, 36, 73 ... 255)
#define MC_TABLES    4                        // left fwd, right fwd, left back, right back
#define MC_DUTY_MIN  20                       // Teensy default table: duty = 20 + speed * 492 / 255
#define MC_DUTY_MAX  512                      // = MOTOR_MAX_DUTY of the Teensy
#define MC_MOVE_TPS  20.0f                    // a wheel counts as turning above this many ticks/s
#define MC_PASSES    2
// Sweep levels; the Teensy switches the direction pins only above 4 (MOVE_THRESHOLD)
static const int MC_LV[] = {5, 7, 10, 20, 30, 45, 60, 80, 105, 135, 170, 210, 255};
#define MC_N ((int)(sizeof(MC_LV) / sizeof(MC_LV[0])))

static int mcDefaultDuty(int speed) { return MC_DUTY_MIN + speed * (MC_DUTY_MAX - MC_DUTY_MIN) / 255; }
static int mcPointSpeed(int k) { return (k * 255 + (MC_POINTS - 1) / 2) / (MC_POINTS - 1); }

// Table t = wheel + 2 * direction (0 = forward); its letter on the Teensy. A wheel whose motor is inverted
// (motorInvL / motorInvR) is driven through the Teensy's table of the other direction.
static char mcLetter(int t) {
  int wheel = t & 1, back = t >> 1;
  int tw = ((wheel == 0) != USB_MOTOR_SWAP_LR) ? 0 : 1;
  bool inv = (wheel == 0) ? (cfg.motorInvL != 0) : (cfg.motorInvR != 0);
  return "LRlr"[tw + 2 * (back ^ (inv ? 1 : 0))];
}

// A line for the Teensy, passed on by the Pi like the drive commands
static void teensySend(const char* line) {
  Serial.print("\n");
  Serial.print(line);
  Serial.print("\n");
}

static void mcEnd(const char* what, const char* reason) {
  olPwm[0] = olPwm[1] = 0;
  openLoop = false;
  setBody(0, 0);
  motorsStop();
  teensySend("C E");                          // back to the tables stored in the Teensy
  state = ST_IDLE;
  if (reason) emit("{\"motorcal\":\"%s\",\"reason\":\"%s\"}", what, reason);
  else emit("{\"motorcal\":\"%s\"}", what);
}

// Drives both wheels at drive command c (negative = backwards); tick rate of each wheel (absolute).
// The Teensy ramps the speed by 400 units/s, so the wait before measuring depends on the change from the
// previous command (e.g. -255 -> 36 takes 0.73 s), plus 400 ms for the wheels to settle.
static int mcLastCmd = 0;
static bool mcMeasure(int c, float tps[2]) {
  olPwm[0] = olPwm[1] = (float)c;
  int ramp = (abs(c - mcLastCmd) * 5 + 1) / 2;      // 2.5 ms per unit
  mcLastCmd = c;
  if (!tickWait(400 + ramp)) return false;
  int32_t a[2] = {enc[0].count, enc[1].count};
  if (!tickWait(700)) return false;
  for (int i = 0; i < 2; i++) tps[i] = fabsf((enc[i].count - a[i]) / 0.7f);
  return true;
}

// Measured curve of each table: duty -> speed, from the duty where the wheel starts, never falling
static float mcD[MC_TABLES][MC_N + 1], mcV[MC_TABLES][MC_N + 1];
static int   mcCn[MC_TABLES];

static float mcInvert(int t, float vt) {        // duty for speed vt
  for (int s = 0; s < mcCn[t] - 1; s++)
    if (mcV[t][s + 1] >= vt && mcV[t][s + 1] > mcV[t][s])
      return mcD[t][s] + (mcD[t][s + 1] - mcD[t][s]) * (vt - mcV[t][s]) / (mcV[t][s + 1] - mcV[t][s]);
  return mcD[t][mcCn[t] - 1];
}
static float mcSlope(int t, float d) {          // ticks/s per duty unit near duty d
  int s = 0;
  while (s < mcCn[t] - 2 && d > mcD[t][s + 1]) s++;
  float dd = mcD[t][s + 1] - mcD[t][s];
  return dd > 0 ? (mcV[t][s + 1] - mcV[t][s]) / dd : 0;
}

static bool mcSendTables(const int table[MC_TABLES][MC_POINTS]) {
  char line[24];
  for (int t = 0; t < MC_TABLES; t++) {
    for (int k = 0; k < MC_POINTS; k++) {
      snprintf(line, sizeof(line), "C %c %d %d", mcLetter(t), k, table[t][k]);
      teensySend(line);
      if (!tickWait(20)) return false;
    }
  }
  return true;
}

static void motorCalibrate() {
  state = ST_CAL;
  setBody(0, 0);
  emit("{\"motorcal\":\"start\",\"note\":\"robot on the floor, 0.5 m free in front and behind, about 100 s; send ! to abort\"}");
  teensySend("C X");                          // measure with the default tables
  mcLastCmd = 0;
  if (!tickWait(1000)) { mcEnd("aborted", nullptr); return; }

  // ---- 1. sweep ----
  float v[MC_TABLES][MC_N];
  openLoop = true;
  for (int j = 0; j < MC_N; j++) {
    float f[2], b[2];
    if (!mcMeasure(MC_LV[j], f) || !mcMeasure(-MC_LV[j], b)) { mcEnd("aborted", nullptr); return; }
    v[0][j] = f[0]; v[1][j] = f[1]; v[2][j] = b[0]; v[3][j] = b[1];
    emit("{\"motorcal\":\"level\",\"speed\":%d,\"duty\":%d,\"left_fwd\":%.0f,\"left_back\":%.0f,"
         "\"right_fwd\":%.0f,\"right_back\":%.0f}", MC_LV[j], mcDefaultDuty(MC_LV[j]), f[0], b[0], f[1], b[1]);
    // From speed 30 on both directions must move. The Teensy holds all forward speeds at 0 while one of its
    // IR obstacle sensors is above its threshold ("IRSensors=" on the Pi's console).
    if (MC_LV[j] >= 30) {
      bool fwd  = f[0] >= MC_MOVE_TPS || f[1] >= MC_MOVE_TPS;
      bool back = b[0] >= MC_MOVE_TPS || b[1] >= MC_MOVE_TPS;
      if (fwd != back) {
        mcEnd("failed", fwd ? "no_backward_motion" : "no_forward_motion_teensy_ir_obstacle_stop");
        return;
      }
    }
  }
  olPwm[0] = olPwm[1] = 0;
  if (!tickWait(800)) { mcEnd("aborted", nullptr); return; }

  static const char* const NOT_TURNING[MC_TABLES] = {
    "left_wheel_not_turning_forward", "right_wheel_not_turning_forward",
    "left_wheel_not_turning_backward", "right_wheel_not_turning_backward"};
  float vTop = 1e9f;
  for (int t = 0; t < MC_TABLES; t++) {
    int first = -1;
    for (int j = 0; j < MC_N && first < 0; j++) if (v[t][j] >= MC_MOVE_TPS) first = j;
    if (first < 0) { mcEnd("failed", NOT_TURNING[t]); return; }
    float d0 = mcDefaultDuty(MC_LV[first]);
    float dStart;
    if (first > 0) dStart = mcDefaultDuty(MC_LV[first - 1]);
    else if (v[t][1] > v[t][0]) {             // extrapolate to speed 0 from the first two levels
      float d1 = mcDefaultDuty(MC_LV[1]);
      dStart = d0 - v[t][0] * (d1 - d0) / (v[t][1] - v[t][0]);
    } else dStart = 0;
    int n = 0;
    mcD[t][n] = constrain(dStart, 0.0f, d0 - 1.0f); mcV[t][n] = 0; n++;
    float run = 0;
    for (int j = first; j < MC_N; j++) {
      run = fmaxf(run, v[t][j]);
      mcD[t][n] = mcDefaultDuty(MC_LV[j]); mcV[t][n] = run; n++;
    }
    mcCn[t] = n;
    vTop = fminf(vTop, run);                  // every wheel and direction must reach the top speed
  }
  if (vTop < 50.0f) { mcEnd("failed", "motors_too_slow"); return; }

  // ---- 2. first tables ----
  int table[MC_TABLES][MC_POINTS];
  for (int t = 0; t < MC_TABLES; t++) {
    for (int k = 0; k < MC_POINTS; k++) {
      float d = (k == 0) ? mcD[t][0] : mcInvert(t, vTop * mcPointSpeed(k) / 255.0f);
      int di = constrain((int)lroundf(d), 0, MC_DUTY_MAX);
      if (k > 0 && di < table[t][k - 1]) di = table[t][k - 1];
      table[t][k] = di;
    }
  }
  if (!mcSendTables(table)) { mcEnd("aborted", nullptr); return; }

  // ---- 3. correction passes ----
  float prevD[MC_TABLES][MC_POINTS], prevV[MC_TABLES][MC_POINTS];
  bool havePrev = false;
  float worst = 0;
  for (int pass = 1; pass <= MC_PASSES; pass++) {
    worst = 0;
    for (int k = 1; k < MC_POINTS; k++) {
      int c = mcPointSpeed(k);
      float f[2], b[2];
      if (!mcMeasure(c, f) || !mcMeasure(-c, b)) { mcEnd("aborted", nullptr); return; }
      float meas[MC_TABLES] = {f[0], f[1], b[0], b[1]};
      float vt = vTop * c / 255.0f;
      for (int t = 0; t < MC_TABLES; t++) {
        float err = vt - meas[t];
        worst = fmaxf(worst, fabsf(err) / vt);
        float d = table[t][k];
        // slope: from this and the last pass if the duty moved enough, otherwise from the sweep
        float slope = 0;
        if (havePrev && fabsf(d - prevD[t][k]) >= 2.0f) slope = (meas[t] - prevV[t][k]) / (d - prevD[t][k]);
        if (slope <= 0) slope = mcSlope(t, d);
        slope = fmaxf(slope, 0.5f);
        float step = constrain(err / slope, -fmaxf(4.0f, 0.3f * d), fmaxf(4.0f, 0.3f * d));
        prevD[t][k] = d; prevV[t][k] = meas[t];
        table[t][k] = constrain((int)lroundf(d + step), 0, MC_DUTY_MAX);
      }
      emit("{\"motorcal\":\"check\",\"pass\":%d,\"speed\":%d,\"target\":%.0f,\"left_fwd\":%.0f,\"right_fwd\":%.0f,"
           "\"left_back\":%.0f,\"right_back\":%.0f}", pass, c, vt, f[0], f[1], b[0], b[1]);
    }
    havePrev = true;
    for (int t = 0; t < MC_TABLES; t++)       // keep each table rising
      for (int k = 1; k < MC_POINTS; k++) if (table[t][k] < table[t][k - 1]) table[t][k] = table[t][k - 1];
    olPwm[0] = olPwm[1] = 0;                  // stand still while the tables are sent (mcMeasure waits for the ramp)
    if (!mcSendTables(table)) { mcEnd("aborted", nullptr); return; }
    emit("{\"motorcal\":\"pass\",\"pass\":%d,\"worst_error_pct\":%.1f}", pass, worst * 100.0f);
  }
  olPwm[0] = olPwm[1] = 0;
  if (!tickWait(800)) { mcEnd("aborted", nullptr); return; }
  openLoop = false;

  // ---- 4. store ----
  teensySend("C S");

  // The wheel speed is now about vTop * command / 255 on both sides: feed-forward of the speed controller
  for (int i = 0; i < 2; i++) { P.k[i] = vTop / 255.0f; P.db[i] = 0; }
  saveBlob("/params.bin", &P, sizeof(P));

  char tl[MC_TABLES][48];
  for (int t = 0; t < MC_TABLES; t++) {
    int n = 0;
    for (int k = 0; k < MC_POINTS; k++) n += snprintf(tl[t] + n, sizeof(tl[t]) - n, k ? ",%d" : "%d", table[t][k]);
  }
  state = ST_IDLE;
  emit("{\"motorcal\":\"tables\",\"left_fwd\":[%s],\"right_fwd\":[%s],\"left_back\":[%s],\"right_back\":[%s]}",
       tl[0], tl[1], tl[2], tl[3]);
  emit("{\"motorcal\":\"done\",\"top_ticks_s\":%.0f,\"top_mm_s\":%.0f,\"last_pass_worst_pct\":%.1f,"
       "\"note\":\"stored on the Teensy; run cal next\"}", vTop, vTop * P.mmPerTick[0], worst * 100.0f);
}

// ============================================================================
// COMMANDS
// ============================================================================

static void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  help | status | list | tof | imu | wifi | motors | id"));
  Serial.println(F("  test                 1 s forward pulse (check motor direction / encoders)"));
  Serial.println(F("  motorcal             measure both motors, store equalising speed curves on the Teensy"));
  Serial.println(F("                       (robot on the floor, 0.5 m free in front and behind; run cal afterwards)"));
  Serial.println(F("  cal                  motor + gyro + wheel calibration (1.5 m free space)"));
  Serial.println(F("  dist / scale <mm>    drive 1 m, then correct odometry scale with the measured distance"));
  Serial.println(F("  floorcal             fit the floor plane (robot standing still, floor visible)"));
  Serial.println(F("  teach                start a NEW training run at the homebase"));
  Serial.println(F("  retrain              additional run, averaged into the existing path"));
  Serial.println(F("  mark [name]          store the current pose as a named location (teach mode)"));
  Serial.println(F("  save / cancel        finish or discard the training run"));
  Serial.println(F("  goto <name|id>       drive to a location of the map (or, if the map does not know it, of the taught route)"));
  Serial.println(F("  resume               (override) rejoin the path and continue"));
  Serial.println(F("  at <name|id> [@deg]  tell the robot it is standing at that location (optional heading in degrees)"));
  Serial.println(F("  place <x> <y> <deg>  tell the robot it is standing here (homebase frame, mm; heading in degrees)"));
  Serial.println(F("  confirm              the position restored after a reset is right (it takes no goal before)"));
  Serial.println(F("  list                 locations of the map and marks of the taught route"));
  Serial.println(F("  guide                pose correction against the guide surfaces: counters, distance since the last one"));
  Serial.println(F("  clear                delete the stored path"));
  Serial.println(F("  tofrec on|off        send every distance sensor frame to the hub (recording for analysis)"));
  Serial.println(F("  yawcal [right|left] [stop|abort|<deg>]  calibrate the yaw of the side sensors: drive straight"));
  Serial.println(F("                       beside a straight wall, 1.5 m or more (ends by itself after 2.5 m)"));
  Serial.println(F("  !                    emergency stop / abort (any time)"));
  Serial.println(F("Keys (single keypress) in teach mode AND while driving a route:"));
  Serial.println(F("  8 fwd, 2 back, 4 spin left, 6 spin right, 7 arc left, 9 arc right, 5/space stop,"));
  Serial.println(F("  0 = (route driving) rejoin the path. A drive key takes over from the autopilot."));
}

static void printStatus() {
  emit("{\"state\":\"%s\",\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f,\"idx\":%d,\"obst_mm\":%.0f,\"cliff_mm\":%.0f,"
       "\"blocked\":%d,\"cliff\":%d,\"imu\":%d,\"tof\":%d,\"tof_side\":%d,\"floor\":%d,\"calibrated\":%d,\"marks\":%d,\"runs\":%d}",
       STATE_NAMES[state], pose.x, pose.y, wrapPi(pose.th) * RAD_TO_DEG, curIdx,
       dbObst.hist[0], dbCliff.hist[0], dbObst.active ? 1 : 0, dbCliff.active ? 1 : 0,
       imuAvailable ? 1 : 0, tofAvailable ? 1 : 0, sideCount(), fm.fitted ? 1 : 0, P.calibrated, path.nMarks, path.runs);
}

static void printMarks() {
  for (int i = 0; navLoaded && i < nav.nNodes; i++) {
    const NavNode& nd = nav.nodes[i];
    char nm[NAME_JSON_LEN], th[16] = "null";
    if (nd.hasTh) snprintf(th, sizeof(th), "%.1f", nd.th * RAD_TO_DEG);
    emit("{\"location\":%d,\"name\":\"%s\",\"x\":%.0f,\"y\":%.0f,\"th_deg\":%s,\"here\":%d}",
         i, jsonName(nm, sizeof(nm), nd.name), nd.x, nd.y, th, navAt == i ? 1 : 0);
  }
  if (!path.nMarks) { if (!navLoaded) emit("{\"marks\":[]}"); return; }
  for (int i = 0; i < path.nMarks; i++) {
    const Mark& m = path.marks[i];
    emit("{\"mark\":%d,\"name\":\"%s\",\"idx\":%u,\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f}",
         i, m.name, m.idx, m.x, m.y, m.th * RAD_TO_DEG);
  }
}

static void printTof() {
  uint16_t d[64];
  uint8_t s[64];
  portENTER_CRITICAL(&g_mux);
  for (int i = 0; i < 64; i++) { d[i] = g_tofSnap[i]; s[i] = g_tofSt[i]; }
  portEXIT_CRITICAL(&g_mux);
  // One line per sensor row (row 0 first, column 0 first), distance in mm and the VL53L5CX target
  // status of each zone (5 = valid; 6, 9 = valid with lower confidence; others = no usable echo)
  for (int r = 0; r < 8; r++) {
    char ln[200];
    int o = snprintf(ln, sizeof(ln), "{\"tof_row\":%d,\"mm\":[", r);
    for (int c = 0; c < 8; c++) o += snprintf(ln + o, sizeof(ln) - o, c ? ",%u" : "%u", d[r * 8 + c]);
    o += snprintf(ln + o, sizeof(ln) - o, "],\"st\":[");
    for (int c = 0; c < 8; c++) o += snprintf(ln + o, sizeof(ln) - o, c ? ",%u" : "%u", s[r * 8 + c]);
    snprintf(ln + o, sizeof(ln) - o, "]}");
    emit("%s", ln);
  }
  emit("{\"floor_model\":\"%s\",\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"roll_deg\":%.1f,\"row0_top\":%d,"
       "\"transposed\":%d,\"pins\":\"%s\",\"az0_left\":%d,\"col0_left\":%d,\"obst_mm\":%.0f,\"cliff_mm\":%.0f}",
       fm.fitted ? "fitted" : "fallback", fm.h0, asinf(constrain(fm.n[0], -1.0f, 1.0f)) * RAD_TO_DEG,
       asinf(constrain(fm.n[1], -1.0f, 1.0f)) * RAD_TO_DEG, fm.row0Top ? 1 : 0, fm.transposed ? 1 : 0,
       tofPinsName(fm.row0Top, fm.transposed), tofAz0Left(fm.row0Top, fm.transposed) ? 1 : 0, cfg.col0Left ? 1 : 0,
       dbObst.hist[0], dbCliff.hist[0]);
  for (int k = 0; k < SIDE_N; k++) {                  // the side sensors, the same way (own keys), and their models
    if (!sideOn[k]) continue;
    tofSnapshot(1 + k, d, s);
    for (int r = 0; r < 8; r++) {
      char ln[200];
      int o = snprintf(ln, sizeof(ln), "{\"tof_%s_row\":%d,\"mm\":[", SIDE_NAME[k], r);
      for (int c = 0; c < 8; c++) o += snprintf(ln + o, sizeof(ln) - o, c ? ",%u" : "%u", d[r * 8 + c]);
      o += snprintf(ln + o, sizeof(ln) - o, "],\"st\":[");
      for (int c = 0; c < 8; c++) o += snprintf(ln + o, sizeof(ln) - o, c ? ",%u" : "%u", s[r * 8 + c]);
      snprintf(ln + o, sizeof(ln) - o, "]}");
      emit("%s", ln);
    }
    printSideModel(k);
  }
  // which sensors, on which bus; INT: wired and working, edges, and the last delay from INT to the transfer
  emit("{\"tof_sensors\":{\"forward\":%d,\"right\":%d,\"left\":%d,\"bus\":%d,\"frames\":[%lu,%lu,%lu],"
       "\"int_ok\":[%d,%d,%d],\"int_edges\":[%lu,%lu,%lu],\"int_lag_ms\":[%.1f,%.1f,%.1f]}}",
       tofAvailable ? 1 : 0, sideOn[0] ? 1 : 0, sideOn[1] ? 1 : 0, tofOnBus1 ? 1 : 0,
       (unsigned long)g_tofFrames[0], (unsigned long)g_tofFrames[1], (unsigned long)g_tofFrames[2],
       tofIntOk[0] ? 1 : 0, tofIntOk[1] ? 1 : 0, tofIntOk[2] ? 1 : 0,
       (unsigned long)g_intN[0], (unsigned long)g_intN[1], (unsigned long)g_intN[2],
       g_tofLagUs[0] * 0.001f, g_tofLagUs[1] * 0.001f, g_tofLagUs[2] * 0.001f);
}

// guide: what the pose correction against the guide surfaces did so far
static void printGuide() {
  const GfStats z = {};
  const GfStats& t = gf ? gf->st : z;
  emit("{\"guide\":{\"on\":%d,\"surfaces\":%d,\"doors\":%d,\"frames\":%lu,\"updates\":%lu,\"fixes\":%lu,\"lines\":%lu,"
       "\"matched\":%lu,\"no_line\":%lu,\"no_surface\":%lu,\"ambiguous\":%lu,\"bad_fit\":%lu,\"blind_mm\":%.0f,\"max_us\":%lu,"
       "\"side\":{\"on\":%d,\"frames\":%lu,\"lines\":%lu,\"matched\":%lu,\"fixes\":%lu,\"heading\":%lu,\"mixed\":%lu,\"spread\":%lu,"
       "\"no_trend\":%lu,\"disagree\":%lu},\"skipped\":{\"small_mm\":%lu,\"small_deg\":%lu,\"implausible_mm\":%lu,"
       "\"implausible_deg\":%lu},\"sigma_mm\":%.0f,\"sigma_deg\":%.2f}}",
       cfg.guideOn ? 1 : 0, navLoaded ? nav.nGuides : 0, navLoaded ? nav.nDoors : 0, (unsigned long)t.frames, (unsigned long)t.updates,
       (unsigned long)t.applied, (unsigned long)t.lines, (unsigned long)t.matched, (unsigned long)t.noLine,
       (unsigned long)t.noGuide, (unsigned long)t.ambiguous, (unsigned long)t.badFit, gf ? gfBlind(*gf) : 0.0f,
       (unsigned long)gfMaxUs, cfg.sideGuideOn ? 1 : 0, (unsigned long)t.sideFrames, (unsigned long)t.sideLines, (unsigned long)t.sideMatched,
       (unsigned long)t.sideApplied, (unsigned long)t.sideHeading, (unsigned long)t.sideMixed, (unsigned long)t.sideSpread,
       (unsigned long)t.sideNoTrend, (unsigned long)t.sideDisagree, (unsigned long)t.smallMm, (unsigned long)t.smallDeg,
       (unsigned long)t.implMm, (unsigned long)t.implDeg,
       gf ? sqrtf(fmaxf(gf->P[0][0], gf->P[1][1])) : 0.0f, gf ? gf->sigTh * RAD_TO_DEG : 0.0f);
}

static void startTeach(bool merge) {
  if (state != ST_IDLE) { emit("{\"error\":\"busy\"}"); return; }
  if (merge && path.nMarks < 2) { emit("{\"error\":\"no_trained_path_to_retrain\"}"); return; }
  memset(&rec, 0, sizeof(rec));
  recMerge = merge;
  setPose(0, 0, 0);                     // frame anchored at the homebase
  poseUnsure = 0;
  guideReset();
  navAtFromPose();
  recAppend(0, 0);
  recMark("home");
  teleV = teleW = 0;
  state = ST_TEACH;
  pathVer++;
  emit("{\"event\":\"teach_started\",\"mode\":\"%s\"}", merge ? "retrain" : "new");
}

static void teachMark(const char* arg) {
  if (state != ST_TEACH) { emit("{\"error\":\"not_in_teach_mode\"}"); return; }
  char name[16];
  if (recMerge) {
    if (rec.nMarks >= path.nMarks) { emit("{\"error\":\"all_marks_already_set\"}"); return; }
    strncpy(name, path.marks[rec.nMarks].name, sizeof(name) - 1);
    name[sizeof(name) - 1] = 0;
  } else if (arg && *arg) {
    strncpy(name, arg, sizeof(name) - 1);
    name[sizeof(name) - 1] = 0;
    for (int i = 0; i < rec.nMarks; i++)
      if (strcasecmp(rec.marks[i].name, name) == 0) { emit("{\"error\":\"name_in_use\"}"); return; }
  } else {
    snprintf(name, sizeof(name), "P%d", rec.nMarks);
  }
  for (char* c = name; *c; ++c) if (!isalnum((unsigned char)*c) && *c != '_' && *c != '-') *c = '_';
  teleV = teleW = 0;
  setBody(0, 0);
  if (!recMark(name)) { emit("{\"error\":\"mark_failed_limit_or_memory\"}"); return; }
  emit("{\"event\":\"mark_set\",\"name\":\"%s\",\"id\":%d,\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f}",
       name, rec.nMarks - 1, pose.x, pose.y, wrapPi(pose.th) * RAD_TO_DEG);
}

static void teachSave() {
  if (state != ST_TEACH) { emit("{\"error\":\"not_in_teach_mode\"}"); return; }
  teleV = teleW = 0;
  setBody(0, 0);

  if (recMerge) {
    if (rec.nMarks == path.nMarks - 1) recMark(path.marks[path.nMarks - 1].name);
    if (rec.nMarks != path.nMarks) {
      emit("{\"error\":\"mark_count_mismatch\",\"expected\":%d,\"got\":%d}", path.nMarks, rec.nMarks);
      return;                                        // stay in teach mode, user can add marks
    }
    if (!mergeRuns(path, rec)) { emit("{\"error\":\"merge_failed\"}"); return; }
  } else {
    // If the robot moved after the last mark, store that final position as "end"
    if (rec.marks[rec.nMarks - 1].idx != rec.nPts - 1) {
      if (!recMark("end")) { emit("{\"error\":\"mark_failed\"}"); return; }
    }
    if (rec.nMarks < 2) { emit("{\"error\":\"drive_somewhere_and_mark_a_location_first\"}"); return; }
    path = rec;
    path.runs = 1;
  }
  savePath();
  pathVer++;

  int last = path.nMarks - 1;
  curIdx = path.marks[last].idx;
  setPose(path.marks[last].x, path.marks[last].y, pose.th + wrapPi(path.marks[last].th - pose.th));
  guideReset();
  curIdxStale = false;
  navAtFromPose();
  state = ST_IDLE;
  emit("{\"event\":\"saved\",\"points\":%u,\"marks\":%u,\"runs\":%u}", path.nPts, path.nMarks, path.runs);
}

static void beginRoute() {
  rotating = false;
  waitingPrinted = false;
  stalled = false;
  debounceReset(dbObst);
  debounceReset(dbCliff);
}

// goto over the map graph, from wherever the robot stands near a path
static void startGotoMap(int node) {
  char nm[NAME_JSON_LEN], from[NAME_JSON_LEN] = "";
  jsonName(nm, sizeof(nm), nav.nodes[node].name);
  float len = 0, startDist = 0;
  int n = navRouteFromPose(nav, pose.x, pose.y, node, mapRoute, MAX_POINTS, PATH_SPACING_MM, NAV_SNAP_MM,
                           &len, &startDist);
  if (n < 1) {
    if (n == -4)      emit("{\"error\":\"not_near_a_path\",\"hint\":\"drive the robot onto a path, or tell it where it is: at <name>\"}");
    else if (n == -3) emit("{\"error\":\"route_too_long\",\"mark\":\"%s\"}", nm);
    else              emit("{\"error\":\"no_route\",\"mark\":\"%s\"}", nm);
    return;
  }
  if (navAt >= 0) jsonName(from, sizeof(from), nav.nodes[navAt].name);
  const NavNode& nd = nav.nodes[node];
  memset(&goal, 0, sizeof(goal));
  strncpy(goal.name, nd.name, NAV_MAX_NAME_BYTES);
  goal.x = nd.x; goal.y = nd.y; goal.th = nd.th; goal.hasTh = nd.hasTh; goal.node = node;
  route = mapRoute;
  routeN = n;
  navOnMap = true;
  curIdxStale = true;
  curIdx = 0;
  navTarget = n - 1;
  navDir = n > 1 ? 1 : 0;
  navMark = -1;
  beginRoute();
  rejoining = startDist > 150.0f;                         // not on the path yet: drive to it first
  mapRouteShown = true;
  pathVer++;
  state = ST_FOLLOW;
  emit("{\"event\":\"goto\",\"mark\":\"%s\",\"map\":1,\"from\":\"%s\",\"points\":%d,\"len_mm\":%.0f,\"to_path_mm\":%.0f}",
       nm, from, n, len, startDist);
}

static void startGoto(const char* arg) {
  if (state != ST_IDLE) { emit("{\"error\":\"busy\"}"); return; }
  if (!P.calibrated) { emit("{\"error\":\"run_cal_first\"}"); return; }
  if (!tofAvailable) { emit("{\"error\":\"tof_required\"}"); return; }
  if (!fm.fitted) {
    emit("{\"error\":\"floor_not_fitted\",\"hint\":\"the robot fits the floor again while it stands still; "
         "put it on free floor, or floorcal\"}");
    return;
  }
  if (poseUnsure) {
    emit(poseUnsure == 1 ? "{\"error\":\"position_unconfirmed\",\"hint\":\"restored after a reset: confirm, or at <name>\"}"
                         : "{\"error\":\"position_unknown\",\"hint\":\"lost in a reset: at <name>\"}");
    return;
  }

  // Locations of the map come first; a taught route serves the names the map does not know
  int node = (navLoaded && arg) ? navFindNode(nav, arg) : -1;
  if (node >= 0) { startGotoMap(node); return; }

  int m = findMark(arg);
  if (m < 0 || path.nMarks < 2) {
    emit(navLoaded ? "{\"error\":\"unknown_location\"}" : path.nMarks < 2 ? "{\"error\":\"no_map_and_no_trained_path\"}"
                                                                          : "{\"error\":\"unknown_mark\"}");
    return;
  }

  route = path.pts;
  routeN = path.nPts;
  navOnMap = false;
  if (curIdxStale) {                                      // the robot drove a map route in between
    float best = 1e18f;
    for (int i = 0; i < (int)path.nPts; i++) {
      float d2 = dist2(pose.x, pose.y, path.pts[i].x, path.pts[i].y);
      if (d2 < best) { best = d2; curIdx = i; }
    }
    curIdxStale = false;
  }
  curIdx = constrain(curIdx, 0, (int)path.nPts - 1);
  navMark = m;
  const Mark& mk = path.marks[m];
  memset(&goal, 0, sizeof(goal));
  strncpy(goal.name, mk.name, NAV_MAX_NAME_BYTES);
  goal.x = mk.x; goal.y = mk.y; goal.th = mk.th; goal.hasTh = true; goal.node = -1;
  navTarget = mk.idx;
  navDir = (navTarget > curIdx) - (navTarget < curIdx);
  beginRoute();
  rejoining = false;
  state = (navDir == 0) ? ST_ALIGN : ST_FOLLOW;
  emit("{\"event\":\"goto\",\"mark\":\"%s\",\"map\":0,\"from_idx\":%d,\"to_idx\":%d,\"dir\":%d}",
       mk.name, curIdx, navTarget, navDir);
}

// at <name> [@<heading deg>]: the robot stands on that location
static void cmdAt(char* arg) {
  if (state != ST_IDLE) { emit("{\"error\":\"busy\"}"); return; }
  bool hasTh = false;
  float th = 0;
  if (arg) {
    char* at = strrchr(arg, '@');
    if (at && at > arg && at[-1] == ' ') {
      hasTh = true;
      th = (float)atof(at + 1) * DEG_TO_RAD;
      at--;
      while (at > arg && at[-1] == ' ') at--;
      *at = 0;
    }
  }
  int node = (navLoaded && arg) ? navFindNode(nav, arg) : -1;
  if (node >= 0) {
    const NavNode& nd = nav.nodes[node];
    char nm[NAME_JSON_LEN];
    setPose(nd.x, nd.y, hasTh ? th : nd.hasTh ? nd.th : pose.th);
    guideReset();
    poseUnsure = 0;
    navAt = node;
    curIdxStale = true;
    emit("{\"event\":\"relocalized_manually\",\"mark\":\"%s\",\"map\":1,\"th_deg\":%.1f,\"heading\":\"%s\"}",
         jsonName(nm, sizeof(nm), nd.name), wrapPi(pose.th) * RAD_TO_DEG,
         hasTh ? "given" : nd.hasTh ? "location" : "kept");
    return;
  }
  int m = findMark(arg);
  if (m < 0) { emit(navLoaded ? "{\"error\":\"unknown_location\"}" : "{\"error\":\"unknown_mark\"}"); return; }
  setPose(path.marks[m].x, path.marks[m].y, hasTh ? th : path.marks[m].th);
  guideReset();
  poseUnsure = 0;
  curIdx = path.marks[m].idx;
  curIdxStale = false;
  navAtFromPose();
  emit("{\"event\":\"relocalized_manually\",\"mark\":\"%s\",\"map\":0}", path.marks[m].name);
}

// place <x_mm> <y_mm> <deg>: the robot stands here (homebase frame, heading counter-clockwise, 0 = the way it
// faces on the homebase). Anywhere, not only on a location: after the robot was carried. Only while it stands.
static void cmdPlace(const char* arg) {
  if (state != ST_IDLE) { emit("{\"error\":\"busy\",\"hint\":\"stop the robot first\"}"); return; }
  float x, y, deg;
  if (!arg || sscanf(arg, "%f %f %f", &x, &y, &deg) != 3 || !isfinite(x) || !isfinite(y) || !isfinite(deg) ||
      fabsf(x) > 1e6f || fabsf(y) > 1e6f) {
    emit("{\"error\":\"bad_args\",\"usage\":\"place <x_mm> <y_mm> <deg>\"}");
    return;
  }
  setPose(x, y, deg * DEG_TO_RAD);
  guideReset();                                   // the walls seen so far belong to the old place
  poseUnsure = 0;
  curIdxStale = true;
  navAtFromPose();
  float toPath = -1;                              // how far to the nearest path: `goto` needs NAV_SNAP_MM or less
  if (navLoaded && nav.nEdges > 0) {
    int ek, seg;
    NavPt c;
    toPath = navNearestOnPaths(nav, x, y, &ek, &seg, &c);
  }
  emit("{\"event\":\"relocalized_manually\",\"mark\":\"\",\"map\":%d,\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f,"
       "\"heading\":\"given\",\"to_path_mm\":%.0f%s}", navLoaded ? 1 : 0, x, y, wrapPi(pose.th) * RAD_TO_DEG, toPath,
       toPath > NAV_SNAP_MM ? ",\"note\":\"too far from the paths to drive by the map: drive it onto a path first\"" : "");
}

// confirm: the position restored after a reset is right
static void cmdConfirm() {
  if (poseUnsure == 2) { emit("{\"error\":\"position_unknown\",\"hint\":\"lost in a reset: at <name>\"}"); return; }
  poseUnsure = 0;
  emit("{\"event\":\"pose_confirmed\",\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f}", pose.x, pose.y, wrapPi(pose.th) * RAD_TO_DEG);
}

// Where is the robot after a start? On the homebase - unless the start was a reset on the way.
static void startPose() {
  setPose(0, 0, 0);
  poseUnsure = 0;
  curIdx = 0;
  if (diagUnplanned) {
    bool known = diagOld.magic == DIAG_MAGIC && diagOld.poseUnsure != 2;
    poseUnsure = known ? 1 : 2;
    if (known) setPose(diagOld.x, diagOld.y, diagOld.th * 0.01f * DEG_TO_RAD);
    curIdxStale = true;                                // a taught route is joined at its nearest point
    emit("{\"event\":\"pose_restored\",\"known\":%d,\"x\":%.0f,\"y\":%.0f,\"th_deg\":%.1f,\"moving\":%d}",
         known ? 1 : 0, pose.x, pose.y, pose.th * RAD_TO_DEG, known && diagOld.moving ? 1 : 0);
  }
  navAtFromPose();
}

static void teleKey(char ch) {
  bool moving = true;
  switch (ch) {
    case '8': teleV =  V_TELEOP;        teleW = 0;         break;
    case '2': teleV = -V_TELEOP;        teleW = 0;         break;
    case '4': teleV = 0;                teleW =  W_TELEOP; break;
    case '6': teleV = 0;                teleW = -W_TELEOP; break;
    case '7': teleV =  0.8f * V_TELEOP; teleW =  0.5f;     break;
    case '9': teleV =  0.8f * V_TELEOP; teleW = -0.5f;     break;
    default:  teleV = 0; teleW = 0; moving = false;        break;   // '5' and space
  }
  if (state == ST_OVERRIDE) {
    if (moving) { overrideMoved = true; autoResumeAt = 0; }
    else autoResumeAt = (overrideMoved && OVERRIDE_RESUME_MS > 0) ? millis() + OVERRIDE_RESUME_MS : 0;
  }
}

static void handleCommand(char* line) {
  while (*line == ' ') line++;
  size_t n = strlen(line);
  while (n && line[n - 1] == ' ') line[--n] = 0;
  if (!n) return;

  char* arg = nullptr;
  char* sp = strchr(line, ' ');
  if (sp) {
    *sp = 0;
    arg = sp + 1;
    while (*arg == ' ') arg++;
    if (!*arg) arg = nullptr;
  }
  for (char* c = line; *c; ++c) *c = tolower((unsigned char)*c);

  if (state == ST_MANUAL && teleV == 0 && teleW == 0 && fabsf(rampV) < 5.0f) state = ST_IDLE;
  bool idle = (state == ST_IDLE);

  if      (!strcmp(line, "help"))    printHelp();
  else if (!strcmp(line, "status"))  printStatus();
  else if (!strcmp(line, "list"))    printMarks();
  else if (!strcmp(line, "tof"))     printTof();
  else if (!strcmp(line, "wifi"))    printWifi();
  else if (!strcmp(line, "imu"))     printImu();
  else if (!strcmp(line, "motors"))  printMotors();
  else if (!strcmp(line, "id"))      emit("{\"dev\":\"pathfollower\",\"v\":\"%s\"}", VERSION);   // the Pi finds the port with this
  else if (!strcmp(line, "test"))    { if (idle) pulseTest(); else emit("{\"error\":\"busy\"}"); }
  else if (!strcmp(line, "cal"))     { if (idle) calibrate(); else emit("{\"error\":\"busy\"}"); }
  else if (!strcmp(line, "motorcal")) { if (idle) motorCalibrate(); else emit("{\"error\":\"busy\"}"); }
  else if (!strcmp(line, "dist"))    { if (idle) distanceTest(); else emit("{\"error\":\"busy\"}"); }
  else if (!strcmp(line, "floorcal")) {
    if (!idle) emit("{\"error\":\"busy\"}");
    else if (!floorCalibrate()) emit("{\"floor\":\"failed\",\"hint\":\"tilt the ToF down so the floor fills the lower rows, keep walls out of the view\"}");
  }
  else if (!strcmp(line, "scale")) {
    if (!arg || lastDistTest < 100.0f) { emit("{\"error\":\"run_dist_first_then_scale_<mm>\"}"); }
    else {
      float actual = atof(arg);
      if (actual < 200.0f || actual > 3000.0f) { emit("{\"error\":\"bad_value\"}"); }
      else {
        float f = actual / lastDistTest;
        P.mmPerTick[0] *= f; P.mmPerTick[1] *= f;
        saveBlob("/params.bin", &P, sizeof(P));
        lastDistTest = 0;
        emit("{\"scale\":\"applied\",\"factor\":%.4f}", f);
      }
    }
  }
  else if (!strcmp(line, "teach"))   startTeach(false);
  else if (!strcmp(line, "retrain")) startTeach(true);
  else if (!strcmp(line, "mark"))    teachMark(arg);
  else if (!strcmp(line, "save"))    teachSave();
  else if (!strcmp(line, "cancel"))  { if (state == ST_TEACH) abortAll("cancelled"); else emit("{\"error\":\"not_in_teach_mode\"}"); }
  else if (!strcmp(line, "goto"))    startGoto(arg);
  else if (!strcmp(line, "resume"))  { if (state == ST_OVERRIDE) resumeNavigation(); else emit("{\"error\":\"not_in_override\"}"); }
  else if (!strcmp(line, "at"))      cmdAt(arg);
  else if (!strcmp(line, "place"))   cmdPlace(arg);
  else if (!strcmp(line, "confirm")) cmdConfirm();
  else if (!strcmp(line, "guide"))   printGuide();
  else if (!strcmp(line, "yawcal"))  yawCalCommand(arg);
  else if (!strcmp(line, "tofrec")) {
    if (arg) g_tofRec = !strcasecmp(arg, "on");
    // with the side sensors' yaw (the points of their frames are turned by it) and whether it was calibrated:
    // the hub writes it into the recording's header, for the replay
    char sb[200] = "";
    int o = 0;
    for (int k = 0; k < SIDE_N; k++) {
      if (!sideOn[k]) continue;
      const SideRef& r = sideStore.s[k];
      o += snprintf(sb + o, sizeof(sb) - o, "%s\"%s\":{\"yaw_deg\":%.2f,\"yawcal\":%d,\"yaw_sig_deg\":%.2f}",
                    o ? "," : "", k ? "left" : "right", sideM[k].yawDeg, r.yawCal ? 1 : 0, r.yawCal ? r.yawSigDeg : -1.0f);
    }
    emit("{\"event\":\"tofrec\",\"on\":%d,\"side\":{%s}}", g_tofRec ? 1 : 0, sb);
  }
  else if (!strcmp(line, "clear")) {
    if (!idle) emit("{\"error\":\"busy\"}");
    else {
      memset(&path, 0, sizeof(path));
      LittleFS.remove("/path.bin");
      curIdx = 0;
      curIdxStale = false;
      pathVer++;
      emit("{\"event\":\"path_cleared\"}");
    }
  }
  else emit("{\"error\":\"unknown_command\",\"hint\":\"type help\"}");
}

static char lineBuf[96];
static uint8_t lineLen = 0;

// Movement keys. Used by the serial console and the hub (fromWeb = from the hub: also allows driving while idle).
static bool handleKey(char ch, bool fromWeb) {
  if (ch == 0 || !strchr("02456789 ", ch)) return false;
  bool drive = (ch != '5' && ch != ' ' && ch != '0');
  if (ch == '0') {
    if (state == ST_OVERRIDE) { webKeyDeadline = 0; resumeNavigation(); return true; }
    return false;
  }
  switch (state) {
    case ST_TEACH:
    case ST_OVERRIDE:
    case ST_MANUAL:
      teleKey(ch);
      return true;
    case ST_FOLLOW:
    case ST_ALIGN:
      enterOverride(drive ? "manual" : "paused", false);
      teleKey(ch);
      return true;
    case ST_IDLE:
      if (!fromWeb) return false;
      if (drive) { startManual(); teleKey(ch); }
      return true;
    default:
      return false;
  }
}

static void pollSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (lineLen == 0) {
      if (ch == '!') { abortAll("user"); continue; }
      if (handleKey(ch, false)) continue;
      if (ch == '\r' || ch == '\n') continue;
    }
    if (ch == '\r' || ch == '\n') {
      lineBuf[lineLen] = 0;
      lineLen = 0;
      handleCommand(lineBuf);
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    }
  }
}

// ============================================================================
// HUB LINK: the robot joins the WiFi and connects to the Robofriend voice assistant (the hub)
// as a WebSocket client with the role "robot" (same server as the push-to-talk devices).
// It pushes status, events, the route and the walls matched to guide surfaces; the hub sends commands, keys, settings and
// the navigation files. WiFi, hub address and token come from ../common/robofriend_secrets.h.
//
// The link runs in its own task. It never runs control logic: it only reads the robot state
// and hands requests (keys, commands, abort, settings) to the main loop.
//
// Text frames are JSON objects with a "type". Binary frames start with a 4-byte tag:
//   robot -> hub   "PATH" / "SCAN" + uint16 first point + int16 x, y per point (cm)
//   hub -> robot   "FILE" + file content, in pieces of at most LINK_FILE_CHUNK bytes
// ============================================================================

#define LINK_STATUS_MOVING_MS 100        // status interval while the robot does something
#define LINK_STATUS_IDLE_MS   500
#define LINK_CHUNK_PTS        400        // points per binary frame
#define LINK_FILE_MAX         (32 * 1024)
#define LINK_FILE_CHUNK       4096       // the WebSockets library accepts frames of up to 15 KB
#define LINK_FILE_TIMEOUT_MS  5000
#define LINK_RESTART_MS       60000   // no hub connection for this long (WiFi up): restart the WebSocket client

static WebSocketsClient ws;
static bool     wsStarted = false;
static volatile bool linkUp = false;                 // the hub accepted us ("welcome" received)
static volatile uint8_t g_linkNote = 0;              // 1 = up, 2 = down, 3 = refused: the main loop reports it
static uint32_t evSent = 0, pathSent = 0, hitSent = 0, lastStatusMs = 0;
static bool     settingsSendReq = false, pathSendReq = false, hitSendReq = false;

// File upload in progress (link task only)
static uint8_t* fileBuf = nullptr;
static size_t   fileSize = 0, fileGot = 0;
static uint32_t fileCrc = 0, fileLastMs = 0;
static char     fileName[16] = "";

enum { SF_FLOAT, SF_U16, SF_BOOL };
struct SetDef { const char* key; uint8_t t; void* p; float mn, mx; };
static const SetDef SETDEFS[] = {
  {"vCruise",     SF_FLOAT, &cfg.vCruise,     40.0f, 400.0f},
  {"vTeleop",     SF_FLOAT, &cfg.vTeleop,     30.0f, 300.0f},
  {"wTeleop",     SF_FLOAT, &cfg.wTeleop,     0.3f,  2.0f},
  {"lookahead",   SF_FLOAT, &cfg.lookahead,   80.0f, 350.0f},
  {"resumeMs",    SF_U16,   &cfg.resumeMs,    0.0f,  30000.0f},
  {"obstStop",    SF_FLOAT, &cfg.obstStop,    100.0f, 800.0f},
  {"halfWidth",   SF_FLOAT, &cfg.halfWidth,   40.0f, 300.0f},
  {"cliffOn",     SF_BOOL,  &cfg.cliffOn,     0.0f,  1.0f},
  {"cliffStop",   SF_FLOAT, &cfg.cliffStop,   100.0f, 600.0f},
  {"guideOn",     SF_BOOL,  &cfg.guideOn,     0.0f,  1.0f},
  {"sideGuideOn", SF_BOOL,  &cfg.sideGuideOn, 0.0f,  1.0f},
  {"snap",        SF_BOOL,  &cfg.snap,        0.0f,  1.0f},
  {"tofOffsetX",  SF_FLOAT, &cfg.tofOffsetX,  -100.0f, 300.0f},
  {"col0Left",    SF_BOOL,  &cfg.col0Left,    0.0f,  1.0f},
  {"motorInvL",   SF_BOOL,  &cfg.motorInvL,   0.0f,  1.0f},
  {"motorInvR",   SF_BOOL,  &cfg.motorInvR,   0.0f,  1.0f},
};
#define N_SETDEFS (sizeof(SETDEFS) / sizeof(SETDEFS[0]))

static void jsonEsc(String& o, const char* s) {
  for (; *s; ++s) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((unsigned char)c < 0x20) o += ' ';
    else o += c;
  }
}

static void safeName(char* out, const char* in) {            // names go into JSON: keep them plain
  int i = 0;
  for (; in[i] && i < NAV_MAX_NAME_BYTES; i++) {
    char c = in[i];
    out[i] = (isalnum((unsigned char)c) || c == '_' || c == '-') ? c : '_';
  }
  out[i] = 0;
}

static bool linkBusy() { return state == ST_CAL || g_busyDepth > 0; }

static void linkSend(const String& s) { ws.sendTXT(s.c_str(), s.length()); }
static void linkSendC(const char* s) { ws.sendTXT(s, strlen(s)); }

// Link diagnostics (written by the link task)
static volatile uint32_t g_linkLoops = 0, g_wsConnects = 0, g_wsDisconnects = 0, g_wsRestarts = 0;

static void printWifi() {
  bool up = (WiFi.status() == WL_CONNECTED);
  emit("{\"wifi\":\"%s\",\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"hub\":\"%s:%d\",\"link\":\"%s\"}",
       up ? "connected" : "offline", WIFI_SSID, up ? WiFi.localIP().toString().c_str() : "-",
       up ? WiFi.RSSI() : 0, SERVER_HOST, (int)SERVER_PORT, linkUp ? "up" : "down");
  // link_loops grows while the link task runs; connects/disconnects of the WebSocket; restarts = link client
  // restarted after 60 s without a hub connection; stack_free = unused stack of the link task (bytes)
  emit("{\"link_diag\":1,\"link_loops\":%lu,\"ws_connects\":%lu,\"ws_disconnects\":%lu,\"ws_restarts\":%lu,\"stack_free\":%u}",
       (unsigned long)g_linkLoops, (unsigned long)g_wsConnects, (unsigned long)g_wsDisconnects,
       (unsigned long)g_wsRestarts, linkTaskHandle ? (unsigned)uxTaskGetStackHighWaterMark(linkTaskHandle) : 0u);
}

// ---- robot -> hub ----

static void sendHello() {
  static uint32_t bootId = 0;                                 // random per boot: the hub sees a restart by it
  if (!bootId) bootId = esp_random() | 1;
  String o;
  o.reserve(360);
  o += "{\"type\":\"hello\",\"role\":\"robot\",\"name\":\"";
  jsonEsc(o, ROBOT_NAME);
  o += "\",\"token\":\"";
  jsonEsc(o, SERVER_TOKEN);
  char b[240];
  snprintf(b, sizeof(b), "\",\"fw\":\"%s\",\"boot\":%lu,\"limits\":{\"nodes\":%d,\"edges\":%d,\"verts\":%d,\"name\":%d,"
           "\"route_pts\":%d,\"marks\":%d,\"file\":%d,\"chunk\":%d,\"guides\":%d,\"doors\":%d}}",
           VERSION, (unsigned long)bootId, NAV_MAX_NODES, NAV_MAX_EDGES, NAV_MAX_VERTS, NAV_MAX_NAME_BYTES, NAV_MAX_ROUTE_PTS,
           MAX_MARKS, LINK_FILE_MAX, LINK_FILE_CHUNK, NAV_MAX_GUIDES, NAV_MAX_DOORS);
  o += b;
  linkSend(o);
}

// Heap in bytes: free now, largest free block (what one malloc can get), lowest free since boot.
// Read once a second: the largest block needs a walk through the heap.
static void heapInfo(unsigned long& fr, unsigned long& blk, unsigned long& low) {
  static bool have = false;
  static uint32_t at = 0;
  static unsigned long f = 0, b = 0, m = 0;
  uint32_t now = millis();
  if (!have || now - at >= 1000) {
    have = true; at = now;
    f = ESP.getFreeHeap(); b = ESP.getMaxAllocHeap(); m = ESP.getMinFreeHeap();
  }
  fr = f; blk = b; low = m;
}

static void sendStatus() {
  unsigned long memFree, memBlk, memLow;
  heapInfo(memFree, memBlk, memLow);
  bool navTgt = state == ST_FOLLOW || state == ST_ALIGN || state == ST_OVERRIDE;
  char tg[NAME_JSON_LEN] = "", at[NAME_JSON_LEN] = "";
  if (navTgt) jsonName(tg, sizeof(tg), goal.name);
  if (navLoaded && navAt >= 0 && navAt < nav.nNodes) jsonName(at, sizeof(at), nav.nodes[navAt].name);
  uint32_t loopMax = g_loopMaxMs;
  g_loopMaxMs = 0;
  uint32_t tofUs = g_tofReadUs;
  g_tofReadUs = 0;
  char b[1000];
  snprintf(b, sizeof(b),
    "{\"type\":\"status\",\"s\":\"%s\",\"x\":%.0f,\"y\":%.0f,\"th\":%.1f,\"v\":%.0f,\"w\":%.2f,\"idx\":%d,"
    "\"tgt\":\"%s\",\"at\":\"%s\",\"obst\":%.0f,\"cliff\":%.0f,\"blk\":%d,\"clf\":%d,\"fl\":%d,\"tof\":%d,\"tofs\":%d,\"imu\":%d,"
    "\"cal\":%d,\"pu\":%d,\"nm\":%d,\"pv\":%lu,\"sv\":%lu,\"ev\":%lu,\"src\":\"%s\",\"rssi\":%d,"
    "\"nav\":{\"ok\":%d,\"crc\":%lu,\"nodes\":%d,\"edges\":%d,\"grid\":%d,\"guides\":%d,\"doors\":%d},"
    "\"gf\":{\"on\":%d,\"n\":%lu,\"blind\":%.0f,\"sum\":%.0f,\"bad\":%lu},"
    "\"mem\":{\"free\":%lu,\"blk\":%lu,\"min\":%lu},"
    "\"diag\":{\"rst\":\"%s\",\"starts\":%lu,\"stk\":[%lu,%lu,%lu],\"af\":%lu,\"as\":%lu,\"loop\":%lu,\"wsd\":%lu,\"bad\":[%lu,%lu],\"tofus\":%lu},"
    "\"rec\":%d,\"up\":%lu}",
    STATE_NAMES[state], pose.x, pose.y, wrapPi(pose.th) * RAD_TO_DEG, rampV, rampW, curIdx, tg, at,
    dbObst.hist[0], dbCliff.hist[0], dbObst.active ? 1 : 0, dbCliff.active ? 1 : 0,
    fm.fitted ? 1 : 0, tofAvailable ? 1 : 0, sideCount(), imuAvailable ? 1 : 0, P.calibrated, (int)poseUnsure, path.nMarks,
    (unsigned long)pathVer, (unsigned long)hitVer, (unsigned long)evSeq,
    state == ST_TEACH ? "rec" : mapRouteShown ? "nav" : "path", WiFi.RSSI(),
    navLoaded ? 1 : 0, (unsigned long)navCrc, navLoaded ? nav.nNodes : 0, navLoaded ? nav.nEdges : 0,
    navGridBytes > 0 ? 1 : 0, navLoaded ? nav.nGuides : 0, navLoaded ? nav.nDoors : 0,
    cfg.guideOn ? 1 : 0, (unsigned long)(gf ? gf->st.applied : 0), gf ? gfBlind(*gf) : 0.0f, gfSumMm, (unsigned long)(gf ? gf->st.badFit : 0), memFree, memBlk, memLow,
    diagReason, (unsigned long)diag.boots, (unsigned long)diag.stk[0], (unsigned long)diag.stk[1], (unsigned long)diag.stk[2],
    (unsigned long)g_allocFails, (unsigned long)g_allocSize, (unsigned long)loopMax, (unsigned long)g_wsDisconnects,
    (unsigned long)enc[0].bad, (unsigned long)enc[1].bad, (unsigned long)tofUs,
    g_tofRec ? 1 : 0, (unsigned long)(millis() / 1000));
  linkSendC(b);
}

// Points as int16 centimetres, in frames of LINK_CHUNK_PTS points: tag, first point, data
static void sendPts(const char* tag, const Pt* p, int n, int first) {
  static uint8_t buf[6 + LINK_CHUNK_PTS * 4];
  for (int i = 0; i < n; i += LINK_CHUNK_PTS) {
    int m = n - i; if (m > LINK_CHUNK_PTS) m = LINK_CHUNK_PTS;
    memcpy(buf, tag, 4);
    uint16_t f = (uint16_t)(first + i);
    buf[4] = f & 0xFF; buf[5] = f >> 8;
    for (int k = 0; k < m; k++) {
      int16_t x = (int16_t)constrain(lroundf(p[i + k].x * 0.1f), -32767L, 32767L);
      int16_t y = (int16_t)constrain(lroundf(p[i + k].y * 0.1f), -32767L, 32767L);
      uint8_t* q = buf + 6 + k * 4;
      q[0] = x & 0xFF; q[1] = (uint16_t)x >> 8; q[2] = y & 0xFF; q[3] = (uint16_t)y >> 8;
    }
    ws.sendBIN(buf, 6 + m * 4);
  }
}

// Header with the marks, then the points: the route (or the recording), then the stored route as "base".
// While the robot drives over the map graph, the hub gets that route instead (src "nav", no marks).
static void sendPath() {
  uint32_t ver = pathVer;
  if (mapRouteShown) {
    int n = routeN; if (n > MAX_POINTS) n = MAX_POINTS;
    char b[96];
    snprintf(b, sizeof(b), "{\"type\":\"path\",\"v\":%lu,\"src\":\"nav\",\"n\":%d,\"nb\":0,\"marks\":[]}", (unsigned long)ver, n);
    linkSendC(b);
    sendPts("PATH", mapRoute, n, 0);
    pathSent = ver;
    return;
  }
  bool useRec = (state == ST_TEACH);
  const PathData& pd = useRec ? rec : path;
  int n = pd.nPts;    if (n > MAX_POINTS) n = MAX_POINTS;
  int nm = pd.nMarks; if (nm > MAX_MARKS) nm = MAX_MARKS;
  int nb = (useRec && path.nMarks > 0) ? path.nPts : 0;
  if (nb > MAX_POINTS) nb = MAX_POINTS;
  String o;
  o.reserve(200 + nm * 90);
  char b[160];
  snprintf(b, sizeof(b), "{\"type\":\"path\",\"v\":%lu,\"src\":\"%s\",\"n\":%d,\"nb\":%d,\"marks\":[",
           (unsigned long)ver, useRec ? "rec" : "path", n, nb);
  o += b;
  for (int i = 0; i < nm; i++) {
    const Mark& m = pd.marks[i];
    char nmx[NAV_MAX_NAME_BYTES + 1];
    safeName(nmx, m.name);
    snprintf(b, sizeof(b), "%s{\"n\":\"%s\",\"x\":%.0f,\"y\":%.0f,\"th\":%.1f,\"idx\":%u}", i ? "," : "", nmx,
             m.x, m.y, m.th * RAD_TO_DEG, (unsigned)m.idx);
    o += b;
  }
  o += "]}";
  linkSend(o);
  sendPts("PATH", pd.pts, n, 0);
  if (nb) sendPts("PATH", path.pts, nb, n);
  pathSent = ver;
}

// The wall points of the last lines matched to guide surfaces (message type "scan", frames "SCAN")
static void sendHits() {
  static Pt pts[GF_MAX_HITS];
  uint32_t ver = hitVer;
  int n = gf ? gf->nHits : 0;
  for (int i = 0; i < n; i++) pts[i] = gf->hits[i];       // copy: the main loop adds to them
  char b[80];
  snprintf(b, sizeof(b), "{\"type\":\"scan\",\"v\":%lu,\"n\":%d}", (unsigned long)ver, n);
  linkSendC(b);
  sendPts("SCAN", pts, n, 0);
  hitSent = ver;
}

// Recording for analysis ("tofrec on"): one binary frame per distance sensor frame (15 per second, 478 bytes).
// "TOFR" for the forward sensor, "TOFS" for the right one (from firmware 0.9.0), "TOFL" for the left one (0.9.1):
// the same layout, the side points from the model of that sensor (sideRobot), flags bit 0 = 0.
//   "TOFR" / "TOFS" / "TOFL", uint32 ms, int32 x mm, int32 y mm, int16 heading (0.01 deg): time and pose in the
//   middle of the frame (from INT if it is wired; from firmware 0.9.3, the position before only the heading),
//   uint8 state, uint8 flags (bit 0: floor fitted), then 64 zones (row * 8 + column):
//   uint8 status (5 = valid), int16 x, y, z in mm: the point in the robot frame (x forward from the axle
//   centre, y left, z above the floor); 0 0 0 without a distance.
//   At the end the uncorrected odometry: int32 x mm, int32 y mm, int16 heading (0.01 deg), in a frame of its own
//   (start of the robot). With it, other settings of the guide correction can be tried out on the recording.
#define TOFREC_HEAD  20
#define TOFREC_BYTES (TOFREC_HEAD + 64 * 7 + 10)
static uint32_t tofRecSeq[TOF_N] = {0, 0, 0};

// src: 0 forward ("TOFR"), 1 right ("TOFS"), 2 left ("TOFL")
static void sendTofRec(int src) {
  float yawF;
  uint16_t d[64];
  uint8_t st[64];
  FloorModel m;
  portENTER_CRITICAL(&g_mux);
  m = fm;
  portEXIT_CRITICAL(&g_mux);
  uint32_t fUs;
  uint32_t seq = tofSnapshot(src, d, st, &yawF, &fUs);
  if (seq == tofRecSeq[src]) return;
  tofRecSeq[src] = seq;
  Pose pf, rf;                                       // where the robot was when the frame was measured
  poseAt(fUs, pf, rf);
  bool side = src > 0;

  static uint8_t buf[TOFREC_BYTES];
  uint8_t* q = buf;
  auto put16 = [&q](long v) {
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    *q++ = v & 0xFF; *q++ = (v >> 8) & 0xFF;
  };
  auto put32 = [&q](uint32_t v) { for (int i = 0; i < 4; i++) { *q++ = v & 0xFF; v >>= 8; } };

  memcpy(q, src == 0 ? "TOFR" : src == 1 ? "TOFS" : "TOFL", 4); q += 4;
  int32_t ageUs = (int32_t)(micros() - fUs);
  put32(millis() - (ageUs > 0 ? (uint32_t)ageUs / 1000 : 0));
  put32((uint32_t)(int32_t)lroundf(pf.x));
  put32((uint32_t)(int32_t)lroundf(pf.y));
  put16(lroundf(wrapPi(P.yawSign * (yawF - yawRef)) * RAD_TO_DEG * 100.0f));
  *q++ = (uint8_t)state;
  *q++ = (!side && m.fitted) ? 1 : 0;
  for (int i = 0; i < 64; i++) {
    float xr = 0, yr = 0, zr = 0;
    if (d[i] >= 20 && side) sideRobot(src - 1, i / 8, i % 8, d[i], xr, yr, zr);
    else if (d[i] >= 20) { zoneRobot(m, i / 8, i % 8, d[i], xr, yr, zr); xr += TOF_OFFSET_X_MM; }
    *q++ = st[i];
    put16(lroundf(xr)); put16(lroundf(yr)); put16(lroundf(zr));
  }
  put32((uint32_t)(int32_t)lroundf(rf.x));
  put32((uint32_t)(int32_t)lroundf(rf.y));
  put16(lroundf(wrapPi(imuAvailable ? P.yawSign * yawF : rf.th) * RAD_TO_DEG * 100.0f));
  if (q - buf == TOFREC_BYTES) ws.sendBIN(buf, TOFREC_BYTES);
}

static void sendSettings() {
  String o;
  o.reserve(1200);
  o += "{\"type\":\"settings\",\"values\":{";
  char b[120];
  for (size_t i = 0; i < N_SETDEFS; i++) {
    const SetDef& d = SETDEFS[i];
    const char* sep = i ? "," : "";
    if (d.t == SF_FLOAT)    snprintf(b, sizeof(b), "%s\"%s\":{\"v\":%g,\"mn\":%g,\"mx\":%g}", sep, d.key, (double)*(float*)d.p, (double)d.mn, (double)d.mx);
    else if (d.t == SF_U16) snprintf(b, sizeof(b), "%s\"%s\":{\"v\":%u,\"mn\":%g,\"mx\":%g}", sep, d.key, (unsigned)*(uint16_t*)d.p, (double)d.mn, (double)d.mx);
    else                    snprintf(b, sizeof(b), "%s\"%s\":{\"v\":%d}", sep, d.key, *(uint8_t*)d.p ? 1 : 0);
    o += b;
  }
  o += "}}";
  linkSend(o);
}

static void sendEvents() {
  uint32_t cur = evSeq;
  if (evSent > cur) evSent = 0;
  if (cur - evSent > EV_N) evSent = cur - EV_N;
  for (int k = 0; k < 6 && evSent < cur; k++) {              // a few per round keeps the status flowing
    uint32_t m = ++evSent;
    String o;
    o.reserve(EV_LEN + 60);
    char b[48];
    snprintf(b, sizeof(b), "{\"type\":\"event\",\"seq\":%lu,\"line\":\"", (unsigned long)m);
    o += b;
    jsonEsc(o, evBuf[(m - 1) % EV_N]);
    o += "\"}";
    linkSend(o);
  }
}

static void sendAck(long id, bool ok, const char* err) {
  if (id < 0) return;
  char b[120];
  if (ok) snprintf(b, sizeof(b), "{\"type\":\"ack\",\"id\":%ld,\"ok\":true}", id);
  else    snprintf(b, sizeof(b), "{\"type\":\"ack\",\"id\":%ld,\"ok\":false,\"err\":\"%s\"}", id, err);
  linkSendC(b);
}

static void sendFileResult(const char* name, const char* err) {
  char b[140];
  if (!err) snprintf(b, sizeof(b), "{\"type\":\"file_ok\",\"name\":\"%s\"}", name);
  else      snprintf(b, sizeof(b), "{\"type\":\"file_error\",\"name\":\"%s\",\"err\":\"%s\"}", name, err);
  linkSendC(b);
}

// ---- hub -> robot ----

static void fileDrop() {
  if (fileBuf) free(fileBuf);
  fileBuf = nullptr;
  fileSize = fileGot = 0;
}

// Checks the content before it replaces the stored file. Returns nullptr or the reason.
static const char* fileCheck() {
  if (crc32buf(fileBuf, fileSize) != fileCrc) return "crc_mismatch";
  if (!strcmp(fileName, "nav.txt")) {
    NavGraph* tp = (NavGraph*)malloc(sizeof(NavGraph));      // parse completely before accepting
    if (!tp) return "out_of_memory";
    NavGraph& tmp = *tp;
    navInit(tmp);
    char line[200];
    size_t a = 0;
    bool ok = true;
    while (ok && a < fileSize) {
      size_t e = a;
      while (e < fileSize && fileBuf[e] != '\n') e++;
      size_t L = e - a;
      if (L >= sizeof(line)) { navFail(tmp, "line_too_long"); break; }
      memcpy(line, fileBuf + a, L);
      line[L] = 0;
      ok = navParseLine(tmp, line);
      a = e + 1;
    }
    bool good = navFinish(tmp);
    const char* why = tmp.error ? tmp.error : "bad_nav_file";   // error texts are string constants
    free(tp);
    if (!good) return why;
  } else {
    NavGrid gr;
    if (!navGridInit(gr, fileBuf, fileSize)) return "bad_grid_file";
  }
  return nullptr;
}

static void fileFinish() {
  const char* err = fileCheck();
  if (!err && state != ST_IDLE) err = "robot_not_idle";
  if (!err) {
    char tmpName[24], dst[24];
    snprintf(tmpName, sizeof(tmpName), "/%s.tmp", fileName);
    snprintf(dst, sizeof(dst), "/%s", fileName);
    if (!saveBlob(tmpName, fileBuf, fileSize)) err = "write_failed";
    else {
      LittleFS.remove(dst);
      if (!LittleFS.rename(tmpName, dst)) err = "rename_failed";
    }
  }
  sendFileResult(fileName, err);
  fileDrop();
  if (!err) g_navReloadReq = true;                           // the main loop loads the new files
}

static void linkOnText(const char* text, size_t len) {
  JsonDocument doc;
  if (deserializeJson(doc, text, len)) return;
  const char* type = doc["type"] | "";

  if (!strcmp(type, "welcome")) {
    uint32_t cur = evSeq;
    evSent = cur > EV_N ? cur - EV_N : 0;                    // the hub gets the recent events as well
    pathSendReq = true;
    hitSendReq = hitVer != 0;
    settingsSendReq = true;
    lastStatusMs = 0;
    linkUp = true;
    g_linkNote = 1;
  }
  else if (!strcmp(type, "error")) {
    const char* m = doc["message"] | "";
    if (strstr(m, "token")) g_linkNote = 3;
  }
  else if (!linkUp) return;
  else if (!strcmp(type, "stop")) {                          // emergency stop: always accepted
    g_pendingKey = 0;
    pendingHas = false;
    g_abortReq = true;
  }
  else if (!strcmp(type, "key")) {
    const char* k = doc["k"] | "";
    char ch = k[0];
    if (ch && strchr("02456789 ", ch) && !linkBusy()) g_pendingKey = ch;
  }
  else if (!strcmp(type, "cmd")) {
    const char* c = doc["c"] | "";
    long id = doc["id"] | -1L;
    if (!strcmp(c, "!") || !strcmp(c, "stop")) {
      g_pendingKey = 0;
      pendingHas = false;
      g_abortReq = true;
      sendAck(id, true, "");
      return;
    }
    if (linkBusy()) { sendAck(id, false, "busy"); return; }
    size_t n = strlen(c);
    if (n == 0 || n >= sizeof(pendingCmd)) { sendAck(id, false, "bad command"); return; }
    bool ok;
    portENTER_CRITICAL(&g_mux);
    ok = !pendingHas;
    if (ok) {
      strncpy(pendingCmd, c, sizeof(pendingCmd) - 1);
      pendingCmd[sizeof(pendingCmd) - 1] = 0;
      pendingHas = true;
    }
    portEXIT_CRITICAL(&g_mux);
    sendAck(id, ok, "queue full");
  }
  else if (!strcmp(type, "get")) {
    const char* what = doc["what"] | "";
    if (!strcmp(what, "path")) pathSendReq = true;
    else if (!strcmp(what, "scan")) hitSendReq = true;
    else if (!strcmp(what, "settings")) settingsSendReq = true;
  }
  else if (!strcmp(type, "set")) {
    JsonObjectConst vals = doc["values"];
    for (size_t i = 0; i < N_SETDEFS; i++) {
      const SetDef& d = SETDEFS[i];
      JsonVariantConst jv = vals[d.key];
      if (jv.isNull()) continue;
      float v = jv.is<bool>() ? (jv.as<bool>() ? 1.0f : 0.0f) : jv.as<float>();
      if (v < d.mn) v = d.mn;
      if (v > d.mx) v = d.mx;
      if (d.t == SF_FLOAT)    *(float*)d.p = v;
      else if (d.t == SF_U16) *(uint16_t*)d.p = (uint16_t)lroundf(v);
      else                    *(uint8_t*)d.p = v >= 0.5f ? 1 : 0;
    }
    g_settingsDirty = true;                                  // the main loop writes the flash
    settingsSendReq = true;                                  // answer with the values really in use
  }
  else if (!strcmp(type, "file")) {
    const char* name = doc["name"] | "";
    long size = doc["size"] | 0L;
    fileDrop();
    if (strcmp(name, "nav.txt") && strcmp(name, "grid.bin")) { sendFileResult("?", "unknown_file"); return; }
    strncpy(fileName, name, sizeof(fileName) - 1);
    fileName[sizeof(fileName) - 1] = 0;
    if (size <= 0 || size > LINK_FILE_MAX) { sendFileResult(fileName, "bad_size"); return; }
    if (state != ST_IDLE || linkBusy()) { sendFileResult(fileName, "robot_not_idle"); return; }
    fileBuf = (uint8_t*)malloc((size_t)size);
    if (!fileBuf) { sendFileResult(fileName, "out_of_memory"); return; }
    fileSize = (size_t)size;
    fileGot = 0;
    fileCrc = doc["crc"] | 0UL;
    fileLastMs = millis();
  }
  else if (!strcmp(type, "reboot")) {
    g_rebootAt = millis() + 500;
    g_rebootReq = true;
  }
}

static void linkOnBinary(const uint8_t* d, size_t len) {
  if (len < 4 || memcmp(d, "FILE", 4) || !fileBuf) return;
  size_t n = len - 4;
  if (fileGot + n > fileSize) { sendFileResult(fileName, "too_much_data"); fileDrop(); return; }
  memcpy(fileBuf + fileGot, d + 4, n);
  fileGot += n;
  fileLastMs = millis();
  if (fileGot == fileSize) fileFinish();
}

static void linkEvent(WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      g_wsConnects = g_wsConnects + 1;
      sendHello();
      break;
    case WStype_DISCONNECTED:
      g_wsDisconnects = g_wsDisconnects + 1;
      if (linkUp) g_linkNote = 2;
      linkUp = false;
      g_tofRec = false;                                        // a recording ends with the connection
      fileDrop();
      break;
    case WStype_TEXT:
      linkOnText((const char*)payload, length);
      break;
    case WStype_BIN:
      linkOnBinary(payload, length);
      break;
    default:
      break;
  }
}

// ---- Firmware update over WiFi (ArduinoOTA, "pio run -e lolin32_ota -t upload") ----
// Runs in the link task. ArduinoOTA.handle() blocks while an image is received; the main loop (other core)
// stops the robot and reports the progress.
static volatile uint8_t g_otaPct = 0;
static volatile int     g_otaErr = -1;                // >= 0: ota_error_t of a failed update
static bool otaStarted = false;

static void otaTick() {
  if (!OTA_PASSWORD[0]) return;                       // never accept an update without a password
  if (!otaStarted) {
    ArduinoOTA.setHostname(ROBOT_NAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() {                          // also ends cal/motorcal; sensors off the bus before the restart
      g_otaPct = 0; g_otaErr = -1; g_otaActive = true; g_abortReq = true; g_i2cQuiet = true;
    });
    ArduinoOTA.onProgress([](unsigned int done, unsigned int total) {
      if (total) g_otaPct = (uint8_t)(100UL * done / total);
    });
    ArduinoOTA.onError([](ota_error_t e) { g_otaErr = (int)e; g_otaActive = false; g_i2cQuiet = false; });
    ArduinoOTA.begin();                                // the ESP32 restarts after a successful update
    otaStarted = true;
  }
  ArduinoOTA.handle();
}

// One round of the link task
static void linkTick() {
  static uint32_t linkOkMs = 0;                              // last time the link was up (or the client started)
  static uint32_t hitSentMs = 0;
  g_linkLoops = g_linkLoops + 1;
  if (WiFi.status() == WL_CONNECTED) otaTick();
  if (!wsStarted) {
    if (WiFi.status() != WL_CONNECTED) return;
    ws.begin(SERVER_HOST, SERVER_PORT, "/");
    ws.onEvent(linkEvent);
    ws.setReconnectInterval(3000);
    ws.enableHeartbeat(15000, 4000, 2);                      // notice a hub that vanished
    wsStarted = true;
    linkOkMs = millis();
  }
  ws.loop();
  if (linkUp) linkOkMs = millis();
  else if (millis() - linkOkMs > LINK_RESTART_MS && WiFi.status() == WL_CONNECTED) {
    // WiFi works but no hub connection for a long time: start the WebSocket client again from scratch
    ws.disconnect();
    wsStarted = false;
    g_wsRestarts = g_wsRestarts + 1;
    return;
  }
  if (!linkUp) return;

  if (fileBuf && millis() - fileLastMs > LINK_FILE_TIMEOUT_MS) {
    sendFileResult(fileName, "timeout");
    fileDrop();
  }
  sendEvents();
  uint32_t now = millis();
  if (now - lastStatusMs >= (uint32_t)(state == ST_IDLE ? LINK_STATUS_IDLE_MS : LINK_STATUS_MOVING_MS)) {
    lastStatusMs = now;
    sendStatus();
  }
  if (pathSendReq || pathSent != pathVer) { pathSendReq = false; sendPath(); }
  if (hitSendReq || (hitSent != hitVer && now - hitSentMs >= 1000)) {   // at most once a second
    hitSendReq = false;
    hitSentMs = now;
    sendHits();
  }
  if (settingsSendReq) { settingsSendReq = false; sendSettings(); }
  if (g_tofRec && tofAvailable) sendTofRec(0);
  for (int k = 0; k < SIDE_N; k++)
    if (g_tofRec && sideOn[k]) sendTofRec(1 + k);
}

static void linkTask(void*) {
  for (;;) {
    g_linkBeat = millis();
    linkTick();
    vTaskDelay(2);
  }
}

static void linkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(ROBOT_NAME);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  emit("{\"wifi\":\"joining\",\"ssid\":\"%s\",\"hub\":\"%s:%d\"}", WIFI_SSID, SERVER_HOST, (int)SERVER_PORT);
  xTaskCreatePinnedToCore(linkTask, "link", 10240, nullptr, 1, &linkTaskHandle, 0);
}

// ---- main-loop side: execute what the link task queued ----
static void processLinkRequests() {
  uint8_t note = g_linkNote;
  if (note) {
    g_linkNote = 0;
    if (note == 1)      emit("{\"link\":\"up\",\"hub\":\"%s:%d\",\"ip\":\"%s\"}", SERVER_HOST, (int)SERVER_PORT,
                             WiFi.localIP().toString().c_str());
    else if (note == 2) emit("{\"link\":\"down\"}");
    else                emit("{\"error\":\"hub_refused_token\",\"hint\":\"SERVER_TOKEN must match REMOTE_TOKEN of the hub\"}");
  }
  if (g_abortReq) {
    g_abortReq = false;
    pendingHas = false;
    g_pendingKey = 0;
    webKeyDeadline = 0;
    abortAll("hub");
  }
  char k = g_pendingKey;
  if (k) {
    g_pendingKey = 0;
    bool moving = (k != '5' && k != ' ' && k != '0');
    if (handleKey(k, true)) webKeyDeadline = moving ? millis() + 700 : 0;   // dead-man: no refresh -> stop
  }
  if (webKeyDeadline && (int32_t)(millis() - webKeyDeadline) >= 0) {
    webKeyDeadline = 0;
    if (state == ST_TEACH || state == ST_OVERRIDE || state == ST_MANUAL) handleKey('5', true);
  }
  if (pendingHas) {
    char buf[96];
    portENTER_CRITICAL(&g_mux);
    strncpy(buf, pendingCmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
    pendingHas = false;
    portEXIT_CRITICAL(&g_mux);
    handleCommand(buf);
  }
  if (g_settingsDirty) { g_settingsDirty = false; saveSettings(); }
  if (g_navReloadReq && state == ST_IDLE) {
    g_navReloadReq = false;
    loadNavFiles(true);
  }
  if (g_rebootReq && (int32_t)(millis() - g_rebootAt) >= 0) {
    abortAll("reboot");
    motorsStop();
    g_i2cQuiet = true;                                 // let the sensor task finish its transfer, then stay off
    delay(100);
    ESP.restart();
  }
}

// ============================================================================
// SETUP / LOOP
// ============================================================================

// ============================================================================
// ToF sensors at the start: which wiring is there, addresses, INT (hardware/tof_mount/README.md)
// ============================================================================

static bool i2cAnswers(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}

// Loads the sensor's firmware (about 2.5 s at 400 kHz) and sets it up; ranging starts later
static bool tofSetup(SparkFun_VL53L5CX& s, uint8_t addr, TwoWire& w) {
  if (!s.begin(addr, w)) return false;
  s.setResolution(64);
  s.setRangingFrequency(15);
  // Continuous mode: the emitter is on for the whole frame (the default, autonomous mode, only for a short
  // integration time). Needed for the floor ahead: at a shallow angle it returns only a weak echo.
  s.setRangingMode(SF_VL53L5CX_RANGING_MODE::CONTINUOUS);
  return true;
}

// Two-sensor wiring: both VL53L5CX on Wire1 (32/33), the side one moved to 0x2A while the forward one is held
// off the bus with its LPn. Old wiring: the forward sensor on Wire (21/22) with the gyro. Whatever answers on
// Wire1 is used; the forward sensor is looked for on Wire only if it is not there.
static void tofBegin() {
  const int lpn[SIDE_N] = {LPN_RIGHT_PIN, LPN_LEFT_PIN};
  const uint8_t addr[SIDE_N] = {TOF_ADDR_RIGHT, TOF_ADDR_LEFT};
  pinMode(LPN_PIN, OUTPUT); digitalWrite(LPN_PIN, LOW);             // all off the bus
  for (int k = 0; k < SIDE_N; k++) { pinMode(lpn[k], OUTPUT); digitalWrite(lpn[k], LOW); }
  delay(10);
  i2cBusRecover(TOF_SDA_PIN, TOF_SCL_PIN, 1);
  Wire1.begin(TOF_SDA_PIN, TOF_SCL_PIN, TOF_I2C_SPEED);

  // side sensors one after the other, each alone at 0x29: still at its own address from an earlier start (no
  // power cut), or at 0x29, then moved to its own address before the next one is switched on
  for (int k = 0; k < SIDE_N; k++) {
    digitalWrite(lpn[k], HIGH);
    delay(10);
    uint8_t at = i2cAnswers(Wire1, addr[k]) ? addr[k] : i2cAnswers(Wire1, TOF_ADDR) ? TOF_ADDR : 0;
    if (!at) continue;
    sideOn[k] = tofSetup(sideDev[k], at, Wire1) && (at == addr[k] || sideDev[k].setAddress(addr[k]));
    if (!sideOn[k]) emit("{\"error\":\"tof_side_init_failed\",\"sensor\":\"%s\",\"addr\":%u}", SIDE_NAME[k], at);
  }

  // forward sensor: on Wire1 (two-sensor wiring), else on Wire (old wiring, LPn not connected)
  digitalWrite(LPN_PIN, HIGH);
  delay(10);
  tofOnBus1 = i2cAnswers(Wire1, TOF_ADDR);
  tofAvailable = tofSetup(sensor, TOF_ADDR, tofOnBus1 ? Wire1 : Wire);
  if (tofAvailable) sensor.startRanging();
  for (int k = 0; k < SIDE_N; k++) if (sideOn[k]) sideDev[k].startRanging();
  emit("{\"status\":\"tof\",\"forward\":%d,\"right\":%d,\"left\":%d,\"bus\":%d,\"note\":\"%s\"}",
       tofAvailable ? 1 : 0, sideOn[0] ? 1 : 0, sideOn[1] ? 1 : 0, tofOnBus1 ? 1 : 0,
       tofOnBus1 ? "two-sensor wiring: ToF on SDA 32 / SCL 33, the gyro alone on 21 / 22"
                 : "old wiring: forward ToF with the gyro on SDA 21 / SCL 22");
  if (tofAvailable) emit("{\"status\":\"tof_ready\"}");
  else emit("{\"error\":\"tof_init_failed\"}");

  // INT: listen on the pins of the sensors on Wire1; tofIntCheck() decides after the first frames whether the
  // edges belong to the frames (an open input-only pin may pick up noise instead)
  if (tofAvailable && tofOnBus1) { pinMode(INT_PIN, INPUT); attachInterrupt(digitalPinToInterrupt(INT_PIN), onTofInt0, FALLING); }
  if (sideOn[0]) { pinMode(INT_RIGHT_PIN, INPUT); attachInterrupt(digitalPinToInterrupt(INT_RIGHT_PIN), onTofInt1, FALLING); }
  if (sideOn[1]) { pinMode(INT_LEFT_PIN, INPUT); attachInterrupt(digitalPinToInterrupt(INT_LEFT_PIN), onTofInt2, FALLING); }
}

// Main loop: after 30 frames of a sensor, are there as many INT edges as frames? Then INT gives the frame time;
// if not, it is switched off for that sensor. Reported once ("tof_int").
static bool tofIntDecided[TOF_N] = {false, false, false};
static void tofIntCheck() {
  const bool present[TOF_N] = {tofAvailable && tofOnBus1, sideOn[0], sideOn[1]};
  const int pins[TOF_N] = {INT_PIN, INT_RIGHT_PIN, INT_LEFT_PIN};
  for (int k = 0; k < TOF_N; k++) {
    if (!present[k] || tofIntDecided[k]) continue;
    uint32_t frames = g_tofFrames[k], edges = g_intN[k];
    if (frames < 30 && edges < 1000) continue;
    tofIntDecided[k] = true;
    bool ok = frames >= 30 && edges * 10 >= frames * 8 && edges * 10 <= frames * 13;
    if (!ok) detachInterrupt(digitalPinToInterrupt(pins[k]));
    tofIntOk[k] = ok;
    emit("{\"status\":\"tof_int\",\"sensor\":\"%s\",\"pin\":%d,\"ok\":%d,\"frames\":%lu,\"edges\":%lu%s}",
         k ? SIDE_NAME[k - 1] : "forward", pins[k], ok ? 1 : 0, (unsigned long)frames, (unsigned long)edges,
         ok ? "" : ",\"note\":\"not wired or not working: frames are timed when they are read\"");
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);
  emit("{\"status\":\"booting\",\"dev\":\"pathfollower\",\"v\":\"%s\"}", VERSION);
  diagBegin();                                        // why this start: reset reason, last state, stored crash

  if (!LittleFS.begin(true)) emit("{\"error\":\"littlefs_failed\"}");
  if (!allocBuffers()) {
    emit("{\"error\":\"out_of_memory\",\"note\":\"halted\"}");
    for (;;) delay(1000);
  }

  int sv = loadSettings();
  if (sv == 2) { saveSettings(); emit("{\"status\":\"settings_converted\",\"from\":\"0.4\"}"); }
  if (sv == 3) { saveSettings(); emit("{\"status\":\"settings_converted\",\"from\":\"0.6\",\"note\":\"wall sweeps replaced by the guide surfaces\"}"); }
  emit("{\"status\":\"settings\",\"stored\":%d,\"obstStop\":%.0f,\"vCruise\":%.0f}", sv ? 1 : 0, cfg.obstStop, cfg.vCruise);
  bool sideStored = sideLoad();
  bool refStored = loadFloorRef();
  emit("{\"status\":\"floor_reference\",\"stored\":%d,\"height_mm\":%.0f,\"pitch_deg\":%.1f,\"pins\":\"%s\"}",
       refStored ? 1 : 0, floorRef.h0, floorRef.pitchDeg, tofPinsName(floorRef.row0Top != 0, floorRef.transposed != 0));
  paramsDefaults();
  Params tmp;
  if (loadBlob("/params.bin", &tmp, sizeof(tmp)) && tmp.magic == PARAMS_MAGIC) P = tmp;
  int pv = loadPath();
  if (pv >= 2) { savePath(); emit("{\"status\":\"path_converted\",\"from\":\"%s\",\"marks\":%u}", pv == 2 ? "0.4" : "0.6", path.nMarks); }
  if (LittleFS.exists("/navscan.bin")) LittleFS.remove("/navscan.bin");   // wall scans of firmware 0.6
  emit("{\"status\":\"storage\",\"calibrated\":%d,\"marks\":%u,\"runs\":%u}", P.calibrated, path.nMarks, path.runs);
  loadNavFiles(true);

  // Motors (drive commands on the USB serial port) + encoders
  motorsBegin();
  encodersInit();

  // I2C + sensors
  i2cBusRecover(SDA_PIN, SCL_PIN, 0);                 // a sensor may still hold SDA low after a restart
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_SPEED);
  tofBegin();

  imu = MPU6050(MPU_ADDR_PRIMARY);
  imu.initialize();
  if (imu.testConnection()) {
    imuAvailable = true;
  } else {
    imu = MPU6050(MPU_ADDR_SECONDARY);
    imu.initialize();
    if (imu.testConnection()) { imuAvailable = true; imuAddr = MPU_ADDR_SECONDARY; }
  }
  if (imuAvailable) {
    imu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);
    imu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    imu.setDLPFMode(MPU6050_DLPF_BW_42);
    emit("{\"status\":\"imu_calibrating\",\"note\":\"keep the robot still\"}");
    calibrateGyro();                                 // also measures the up direction
    lastImuUs = micros();
    emit("{\"status\":\"imu_ready\"}");
  } else {
    emit("{\"error\":\"imu_not_found\"}");
  }

  floorFallback();                                    // valid model before the sensor task starts
  xTaskCreatePinnedToCore(sensorTask, "sensors", 8192, nullptr, 2, &sensorTaskH, 0);
  for (int k = 0; k < SIDE_N; k++)
    if (sideOn[k]) printSideModel(k);
  if (sideCount()) emit("{\"status\":\"side_reference\",\"stored\":%d}", sideStored ? 1 : 0);
  if (tofOnBus1 || sideCount())
    xTaskCreatePinnedToCore(tofTask, "tof", 6144, nullptr, 1, &tofTaskH, 0);

  // Fit the real floor plane (robot standing still on the homebase)
  if (tofAvailable) {
    if (!floorCalibrate()) {
      emit("{\"warning\":\"floor_not_fitted\",\"note\":\"tried again while the robot stands still; it does not drive "
           "by itself until then\"}");
      floorNextMs = millis() + FLOOR_RETRY_MS;
    }
  }

  linkBegin();                                        // WiFi + link to the voice assistant (does not wait)
  if (!OTA_PASSWORD[0])
    emit("{\"warning\":\"ota_off\",\"note\":\"set OTA_PASSWORD in robofriend_secrets.h to allow updates over WiFi\"}");

  startPose();
  lastTicks[0] = ticks(0);
  lastTicks[1] = ticks(1);
  lastCtl = millis();

  emit("{\"status\":\"ready\",\"note\":\"type help\"}");
}

void loop() {
  diagTick();
  tofIntCheck();
  sideRetryTick();
  yawCalTick();
  // Firmware update over WiFi in progress: robot stopped, no commands until the restart
  static bool otaWas = false;
  static uint8_t otaShown = 0;
  if (g_otaActive) {
    if (!otaWas) {
      otaWas = true;
      otaShown = 0;
      abortAll("ota");
      motorsStop();
      emit("{\"ota\":\"start\",\"note\":\"robot stopped; it restarts when the update is complete\"}");
    }
    uint8_t pct = g_otaPct;
    if (pct >= otaShown + 25) { otaShown = pct - pct % 25; emit("{\"ota\":\"progress\",\"pct\":%u}", otaShown); }
    delay(5);
    return;
  }
  if (otaWas) {
    otaWas = false;
    emit("{\"ota\":\"failed\",\"error\":%d}", g_otaErr);    // 0 auth, 1 begin, 2 connect, 3 receive, 4 end
  }
  pollSerial();
  processLinkRequests();
  if (controlStep()) {
    runState();
    guideTick();
    sideGuideTick();
    floorRetryTick();
    static uint32_t lastStatus = 0;
    if (state != ST_IDLE && state != ST_CAL && millis() - lastStatus > 1000) {
      lastStatus = millis();
      printStatus();
    }
  }
  delay(1);
}
