// CST816S touch controller (ESP-VoCat), read over the shared I2C bus.

#pragma once

#include <Arduino.h>

// Call after Wire.begin(). Returns false if the controller did not answer
// (it may be asleep; touching the screen wakes it up).
bool touch_begin();

// Current touch state. Call regularly (every loop); reads the controller
// only when it signals activity, so an idle controller is not polled.
// Returns true while a finger is on the screen; x / y in panel pixels.
bool touch_read(int &x, int &y);
