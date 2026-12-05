#include "touch.h"

#include <Wire.h>

#include "config.h"

#if HAS_TOUCH

// CST816S registers
#define REG_FINGER_NUM      0x02    // followed by XH, XL, YH, YL
#define REG_DIS_AUTO_SLEEP  0xFE

static volatile bool irq_pending = false;
static bool touched = false;
static int last_x = 0;
static int last_y = 0;
static uint32_t last_read_ms = 0;

static void IRAM_ATTR on_touch_irq()
{
    irq_pending = true;
}

bool touch_begin()
{
    pinMode(PIN_TOUCH_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_TOUCH_INT), on_touch_irq, FALLING);

    // Keep the controller awake, so a touch is never missed and it always
    // answers on I2C. Fails if it is already asleep - not a problem, the
    // interrupt still wakes us up.
    Wire.beginTransmission(CST816S_ADDR);
    Wire.write(REG_DIS_AUTO_SLEEP);
    Wire.write(0x01);
    bool ok = Wire.endTransmission() == 0;

    Serial.printf("[TOUCH] CST816S %s\n", ok ? "found" : "not answering yet (asleep?)");

    return ok;
}

static bool read_point(int &x, int &y, bool &finger)
{
    uint8_t buf[5];

    Wire.beginTransmission(CST816S_ADDR);
    Wire.write(REG_FINGER_NUM);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom((uint8_t)CST816S_ADDR, (uint8_t)sizeof(buf)) != sizeof(buf)) {
        return false;
    }

    for (auto &b : buf) {
        b = Wire.read();
    }

    finger = (buf[0] & 0x0F) > 0;
    x = ((buf[1] & 0x0F) << 8) | buf[2];
    y = ((buf[3] & 0x0F) << 8) | buf[4];

    return true;
}

bool touch_read(int &x, int &y)
{
    // Read when the controller signalled a touch, and keep reading while
    // the finger is down (to notice the release). Max every 15 ms.
    if ((irq_pending || touched) && millis() - last_read_ms >= 15) {

        irq_pending = false;
        last_read_ms = millis();

        int nx, ny;
        bool finger;

        if (read_point(nx, ny, finger)) {
            touched = finger;
            if (finger) {
                last_x = nx;
                last_y = ny;
            }
        } else {
            touched = false;            // controller gone to sleep = released
        }
    }

    x = last_x;
    y = last_y;

    return touched;
}

#else

bool touch_begin() { return false; }
bool touch_read(int &, int &) { return false; }

#endif
