// Host test of the motor output on the USB serial port ("D <left> <right> <duration>").
// Build and run from the project folder (continuous mode, then with a duration of 500):
//   g++ -std=gnu++17 -O1 -DUSB_MOTOR_CONTROL=true -I test_stubs -I src -x c++ usbmotortest.cpp -o usbmotortest && ./usbmotortest
//   g++ -std=gnu++17 -O1 -DUSB_MOTOR_CONTROL=true -DUSB_MOTOR_DURATION_MS=500 -I test_stubs -I src -x c++ usbmotortest.cpp -o usbmotortest500 && ./usbmotortest500
#include "soc/gpio_struct.h"
#include <Arduino.h>
#include <Wire.h>
#include <LittleFS.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebSocketsClient.h>
#include <vector>
#include <cstdlib>
#include "stubs_impl.h"
#include "src/main.cpp"

static int fails = 0;
static void check(bool c, const char* what) { printf("%s  %s\n", c ? "PASS" : "FAIL", what); if (!c) fails++; }
static std::string take() { std::string s = g_serialOut; g_serialOut.clear(); return s; }
static std::string line(int left, int right) { char b[48]; snprintf(b, sizeof(b), "\nD %d %d %d\n", left, right, (int)USB_MOTOR_DURATION_MS); return b; }

int main() {
  settingsDefaults(); paramsDefaults();
  printf("USB_MOTOR_DURATION_MS = %d\n", (int)USB_MOTOR_DURATION_MS);
  const int DUR = USB_MOTOR_DURATION_MS;

  motorsBegin();
  check(take() == line(0, 0), "start-up sends a stop");

  fakeNow += 100; motorSet(0, 128); motorSet(1, 200); motorsFlush(false);
  check(take() == "\nD 128 200 " + std::to_string(DUR) + "\n", "left speed first, on a line of its own: left 128 / right 200 -> \"D 128 200\"");

  fakeNow += 100; motorSet(0, 0); motorSet(1, 128); motorsFlush(false);
  check(take() == line(0, 128), "arc: left 0, right 128 -> \"D 0 128\"");

  fakeNow += 100; motorSet(0, -128); motorSet(1, 128); motorsFlush(false);
  check(take() == line(-128, 128), "spot turn: left -128, right 128 -> \"D -128 128\"");

  fakeNow += 100; motorSet(0, 255); motorSet(1, 255); motorsFlush(false);
  check(take() == line(255, 255), "full forward -> \"D 255 255\"");

  // rate limit for changed commands, but stop is immediate
  fakeNow += 100; motorSet(0, 100); motorSet(1, 100); motorsFlush(false); take();
  fakeNow += 10;  motorSet(0, 110); motorSet(1, 110); motorsFlush(false);
  check(take().empty(), "a changed command within 40 ms is held back (the Teensy listens at 9600 baud)");
  fakeNow += 35;  motorsFlush(false);
  check(take() == line(110, 110), "... and sent once the interval has passed");
  fakeNow += 5;   motorSet(0, 0); motorSet(1, 0); motorsFlush(false);
  check(take() == line(0, 0), "a stop bypasses the rate limit");

  // keep-alive
  fakeNow += 100; motorSet(0, 90); motorSet(1, 90); motorsFlush(false); take();
  unsigned refresh = DUR > 0 ? DUR / 2 : USB_MOTOR_REFRESH_MS;
  fakeNow += refresh - 1; motorsFlush(false);
  check(take().empty(), "unchanged command is not re-sent too early");
  fakeNow += 2; motorsFlush(false);
  check(take() == line(90, 90), "unchanged command is re-sent as keep-alive");
  fakeNow += 100; motorSet(0, 0); motorSet(1, 0); motorsFlush(false); take();
  fakeNow += 5000; motorsFlush(false);
  if (DUR > 0) check(take().empty(), "step mode: a stopped robot is not refreshed");
  else         check(take() == line(0, 0), "continuous mode: even a stop is refreshed now and then");

  // saturation + inversion
  fakeNow += 100; motorSet(0, 999); motorSet(1, -999); motorsFlush(false);
  check(take() == line(255, -255), "values are limited to -255..255");
  cfg.motorInvL = 1;
  fakeNow += 100; motorSet(0, 100); motorSet(1, 100); motorsFlush(false);
  check(take() == line(-100, 100), "'invert left motor' also works in USB mode");
  cfg.motorInvL = 0;

  // never blocks when the serial buffer is full
  fakeNow += 100; g_serialFree = 3; motorSet(0, 60); motorSet(1, 60); motorsFlush(false);
  check(take().empty(), "full serial buffer: nothing written, no blocking");
  g_serialFree = 4096; fakeNow += 1; motorsFlush(false);
  check(take() == line(60, 60), "... retried on the next tick");

  // through the real wheel controller (open loop, as used by the calibration)
  fakeNow += 100; openLoop = true; olPwm[0] = 255; olPwm[1] = 255; wheelControl(0.02f); openLoop = false;
  check(take() == line(255, 255), "wheelControl output reaches the serial port (\"D 255 255\")");
  fakeNow += 100; motorsStop();
  check(take() == line(0, 0), "motorsStop sends \"D 0 0\" at once");

  // bandwidth: 1 s of a changing command at 50 Hz must fit into 9600 baud (960 bytes/s)
  size_t bytes = 0;
  for (int i = 0; i < 50; i++) { fakeNow += 20; motorSet(0, 100 + i); motorSet(1, 100 + 2 * i); motorsFlush(false); bytes += take().size(); }
  printf("   bytes in 1 s of a ramping command: %zu\n", bytes);
  check(bytes > 0 && bytes < 480, "traffic stays below half of the 9600 baud capacity");

  printMotors();
  printf("\n%s (%d failed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", fails);
  return fails ? 1 : 0;
}
