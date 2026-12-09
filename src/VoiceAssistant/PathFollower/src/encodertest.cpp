// Encoder test: prints the left / right wheel encoder counts on the serial console (115200 baud).
// Build + upload + monitor:   pio run -e encodertest -t upload -t monitor
// Uses the same pins and decoder as the robot firmware (encoders.h). No motors, WiFi or sensors.
//
// Each line (4 per second):
//   L  <count> <delta> <wheel turns> <mm> AB=<pin levels> bad=<n> | R  ...
// - Turn a wheel forward by hand: its count must go UP. If it goes down, flip ENC_L_REVERSE /
//   ENC_R_REVERSE in encoders.h (the robot's "cal" would also fix it: it sets the encoder sign).
//   AB shows the pins in decoder order: A and B are swapped for a reversed wheel.
// - One full wheel turn should give about TICKS_PER_WHEEL_REV counts (2184 = 7 slots * 4 * 78).
//   About half of that (1092) means only one channel is counting: check the other channel's wiring.
// - AB shows the pin levels. Turning slowly, each channel must change between 0 and 1.
//   A channel stuck at 1: sensor not connected / not switching. Stuck at 0: shorted or pull-up too weak.
// - bad counts impossible steps (both channels changed at once). A few at high speed are OK; many
//   mean missed edges -> add external 4.7..10 kOhm pull-ups to 3.3 V.
// Keys: r = reset the counts.
#include <Arduino.h>
#include "encoders.h"

static const float MM_PER_TICK = PI * WHEEL_DIAMETER_MM / TICKS_PER_WHEEL_REV;
static int32_t lastCount[2] = {0, 0};

static void printWheel(const char* name, int i) {
  int32_t c = enc[i].count;
  int32_t d = c - lastCount[i];
  lastCount[i] = c;
  Serial.printf("%s %7ld %+5ld %7.2f %8.0fmm AB=%u%u bad=%lu", name, (long)c, (long)d,
                c / TICKS_PER_WHEEL_REV, c * MM_PER_TICK,
                fastRead(enc[i].pinA), fastRead(enc[i].pinB), (unsigned long)enc[i].bad);
}

void setup() {
  Serial.begin(115200);
  delay(800);
  encodersInit();
  Serial.printf("\nEncoder test. Pins L A/B = %d/%d%s, R A/B = %d/%d%s, pull-ups %s\n",
                ENC_L_A_PIN, ENC_L_B_PIN, ENC_L_REVERSE ? " (reversed)" : "",
                ENC_R_A_PIN, ENC_R_B_PIN, ENC_R_REVERSE ? " (reversed)" : "",
                ENC_INPUT_MODE == INPUT_PULLUP ? "internal" : "external");
  Serial.printf("%.0f ticks per wheel turn, %.3f mm per tick (wheel %.0f mm). Key r = reset.\n",
                TICKS_PER_WHEEL_REV, MM_PER_TICK, WHEEL_DIAMETER_MM);
  Serial.println("     count delta  turns   distance  pins  errors");
}

void loop() {
  while (Serial.available()) {
    int ch = Serial.read();
    if (ch == 'r' || ch == 'R') {
      noInterrupts();
      for (int i = 0; i < 2; i++) { enc[i].count = 0; enc[i].bad = 0; lastCount[i] = 0; }
      interrupts();
      Serial.println("-- reset --");
    }
  }
  static uint32_t last = 0;
  if (millis() - last >= 250) {
    last = millis();
    printWheel("L", 0);
    Serial.print("  |  ");
    printWheel("R", 1);
    Serial.println();
  }
}
