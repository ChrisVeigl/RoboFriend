// Wheel encoders: pins and x4 quadrature decoding (interrupt based).
// Shared by the firmware (src/main.cpp) and the encoder test (encodertest/encodertest.cpp),
// so the test checks exactly the decoder the robot uses.
//
// Robofriend: optical light barriers (slotted disc, 7 slots) on the motor shaft, open-collector
// outputs. The inputs use the ESP32's internal pull-ups (~45 kOhm). If the encoder test shows
// "bad" transitions or a channel that never goes low/high, add external 4.7..10 kOhm pull-ups to 3.3 V.
#pragma once
#include <Arduino.h>
#include "soc/gpio_struct.h"

#define ENC_L_A_PIN 19
#define ENC_L_B_PIN 23
#define ENC_R_A_PIN 18
#define ENC_R_B_PIN 5      // strapping pin (SDIO timing only, harmless) + onboard LED of the Lolin32: it blinks with the encoder
#define ENC_INPUT_MODE INPUT_PULLUP
// Count direction: a wheel turning forward must count up. The two encoders are mounted mirrored, so one of
// them counts the wrong way; "reverse" swaps its A and B in the decoder (same as swapping the two wires).
// Robofriend: the left one counts correctly, the right one is reversed.
#define ENC_L_REVERSE false
#define ENC_R_REVERSE true

// ---- Drivetrain (Robofriend) ----
// Ticks per wheel revolution after x4 decoding: slots * 4 edges (A rise/fall + B rise/fall) * gear ratio.
//   7 slots * 4 * 78 = 2184 (0.247 mm per tick).   (One channel alone gives 7 * 2 * 78 = 1092 edges.)
#define ENC_SLOTS            7
#define GEAR_RATIO           78.0f
#define TICKS_PER_WHEEL_REV  (ENC_SLOTS * 4 * GEAR_RATIO)
#define WHEEL_DIAMETER_MM    172.0f
// Distance between the contact points of the two wheels (middle of each tyre), not the outer width.
// Initial value only: "cal" measures the effective wheel base with the gyro.
#define WHEEL_BASE_MM        340.0f

struct Enc {
  volatile int32_t  count;
  volatile uint32_t bad;     // impossible transitions (both channels changed at once = a missed edge / noise)
  volatile uint8_t  prev;
  uint8_t pinA, pinB;
};
static Enc enc[2] = {
  {0, 0, 0, ENC_L_REVERSE ? ENC_L_B_PIN : ENC_L_A_PIN, ENC_L_REVERSE ? ENC_L_A_PIN : ENC_L_B_PIN},
  {0, 0, 0, ENC_R_REVERSE ? ENC_R_B_PIN : ENC_R_A_PIN, ENC_R_REVERSE ? ENC_R_A_PIN : ENC_R_B_PIN}};

static const int8_t QEM[16] = {0, 1, -1, 0,  -1, 0, 0, 1,  1, 0, 0, -1,  0, -1, 1, 0};

static inline uint8_t IRAM_ATTR fastRead(uint8_t pin) {
  return pin < 32 ? ((GPIO.in >> pin) & 1) : ((GPIO.in1.val >> (pin - 32)) & 1);
}

static void IRAM_ATTR encISR(void* arg) {
  Enc* e = (Enc*)arg;
  uint8_t s = (fastRead(e->pinA) << 1) | fastRead(e->pinB);
  if ((s ^ e->prev) == 3) e->bad++;
  e->count += QEM[(e->prev << 2) | s];
  e->prev = s;
}

static void encodersInit() {
  for (int i = 0; i < 2; i++) {
    pinMode(enc[i].pinA, ENC_INPUT_MODE);
    pinMode(enc[i].pinB, ENC_INPUT_MODE);
    enc[i].prev = (fastRead(enc[i].pinA) << 1) | fastRead(enc[i].pinB);
    attachInterruptArg(digitalPinToInterrupt(enc[i].pinA), encISR, &enc[i], CHANGE);
    attachInterruptArg(digitalPinToInterrupt(enc[i].pinB), encISR, &enc[i], CHANGE);
  }
}
