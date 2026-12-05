// Minimal drivers for the audio codecs of the ESP32-S3-BOX(-3):
//   ES8311 - mono DAC, drives the speaker amplifier
//   ES7210 - 4 channel ADC for the microphones
// Both run as I2S slaves; the ESP32-S3 supplies MCLK = 256 x fs.

#pragma once

#include <Arduino.h>

bool es8311_init(uint8_t volume_percent);
void es8311_set_volume(uint8_t volume_percent);

bool es7210_init(uint8_t gain_db);
