// ES8311 / ES7210 register setup for 16 kHz, 16 bit I2S, slave mode,
// MCLK = 4.096 MHz (256 x fs). The sequences follow Espressif's
// esp_codec_dev drivers (components/esp_codec_dev/device/es8311, es7210).

#include "codec.h"

#include <Wire.h>

#include "config.h"

static bool i2c_ok = true;

static void wr(uint8_t addr, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);

    if (Wire.endTransmission() != 0) {
        if (i2c_ok) {                       // only the first failure of an attempt
            Serial.printf("[CODEC] I2C write failed: chip 0x%02X, register 0x%02X\n", addr, reg);
        }
        i2c_ok = false;
    }
}

static uint8_t rd(uint8_t addr, uint8_t reg)
{
    Wire.beginTransmission(addr);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(addr, (uint8_t)1) != 1) {
        i2c_ok = false;
        return 0;
    }

    return Wire.read();
}

static void update(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t value)
{
    wr(addr, reg, (rd(addr, reg) & ~mask) | (value & mask));
}

static bool present(uint8_t addr)
{
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

// ------------------------------------------------------------------
// ES8311 (speaker)
// ------------------------------------------------------------------

#define ES8311 ES8311_ADDR

void es8311_set_volume(uint8_t volume_percent)
{
    // REG32: 0x00 = -95.5 dB ... 0xBF = 0 dB, 0.5 dB steps.
    // 1 ... 100 % is mapped to -49.5 ... 0 dB.
    if (volume_percent > 100) {
        volume_percent = 100;
    }

    uint8_t reg = volume_percent == 0 ? 0x00 : 0xBF - (100 - volume_percent);

    wr(ES8311, 0x32, reg);
}

bool es8311_init(uint8_t volume_percent)
{
    if (!present(ES8311)) {
        Serial.println("[CODEC] ES8311 not found on I2C");
        return false;
    }

    // The first write after power-on can fail (Espressif's driver writes
    // this register twice for that reason): its result does not count.
    i2c_ok = false;
    wr(ES8311, 0x44, 0x08);
    delay(2);
    wr(ES8311, 0x44, 0x08);

    i2c_ok = true;

    // ---- open ----
    wr(ES8311, 0x45, 0x00);
    wr(ES8311, 0x01, 0x30);
    wr(ES8311, 0x02, 0x00);
    wr(ES8311, 0x03, 0x10);
    wr(ES8311, 0x16, 0x24);
    wr(ES8311, 0x04, 0x10);
    wr(ES8311, 0x05, 0x00);
    wr(ES8311, 0x0B, 0x00);
    wr(ES8311, 0x0C, 0x00);
    wr(ES8311, 0x10, 0x1F);
    wr(ES8311, 0x11, 0x7F);
    wr(ES8311, 0x00, 0x80);                 // power on, slave mode
    wr(ES8311, 0x01, 0x3F);                 // clocks on, MCLK from pin
    update(ES8311, 0x06, 0x20, 0x00);       // SCLK not inverted
    wr(ES8311, 0x13, 0x10);
    wr(ES8311, 0x1B, 0x0A);
    wr(ES8311, 0x1C, 0x6A);
    wr(ES8311, 0x44, 0x08);                 // no DAC reference to ADC

    // ---- clock dividers: 16 kHz from MCLK 4.096 MHz ----
    update(ES8311, 0x02, 0xF8, 0x00);       // pre_div 1, pre_multi x1
    wr(ES8311, 0x05, 0x00);                 // adc_div 1, dac_div 1
    update(ES8311, 0x03, 0x7F, 0x10);       // single speed, adc_osr 0x10
    update(ES8311, 0x04, 0x7F, 0x10);       // dac_osr 0x10
    update(ES8311, 0x07, 0x3F, 0x00);       // lrck_h
    wr(ES8311, 0x08, 0xFF);                 // lrck_l
    update(ES8311, 0x06, 0x1F, 0x03);       // bclk_div 4

    // ---- format: I2S, 16 bit, DAC and ADC not muted ----
    wr(ES8311, 0x09, 0x0C);
    wr(ES8311, 0x0A, 0x0C);

    // ---- start ----
    wr(ES8311, 0x17, 0xBF);
    wr(ES8311, 0x0E, 0x02);
    wr(ES8311, 0x12, 0x00);
    wr(ES8311, 0x14, 0x1A);
    wr(ES8311, 0x0D, 0x01);
    wr(ES8311, 0x15, 0x40);
    wr(ES8311, 0x37, 0x08);
    wr(ES8311, 0x45, 0x00);

    update(ES8311, 0x31, 0x60, 0x00);       // DAC soft unmute
    es8311_set_volume(volume_percent);

    return i2c_ok;
}

// ------------------------------------------------------------------
// ES7210 (microphones)
// ------------------------------------------------------------------

#define ES7210 ES7210_ADDR

// MIC1 + MIC2 in normal (non-TDM) I2S mode: MIC1 = left, MIC2 = right.
static void es7210_select_mics(uint8_t gain)
{
    for (uint8_t i = 0; i < 4; i++) {
        update(ES7210, 0x43 + i, 0x10, 0x00);
    }

    wr(ES7210, 0x4B, 0xFF);                 // MIC1/2 power down
    wr(ES7210, 0x4C, 0xFF);                 // MIC3/4 power down

    update(ES7210, 0x01, 0x0B, 0x00);       // MIC1/2 clocks on
    wr(ES7210, 0x4B, 0x00);                 // MIC1/2 power up
    update(ES7210, 0x43, 0x10, 0x10);       // MIC1 PGA on
    update(ES7210, 0x44, 0x10, 0x10);       // MIC2 PGA on
    update(ES7210, 0x43, 0x0F, gain);
    update(ES7210, 0x44, 0x0F, gain);

    wr(ES7210, 0x12, 0x00);                 // no TDM
}

bool es7210_init(uint8_t gain_db)
{
    if (!present(ES7210)) {
        Serial.println("[CODEC] ES7210 not found on I2C");
        return false;
    }

    i2c_ok = true;

    // 0 ... 37.5 dB in 3 dB steps -> register value 0 ... 14
    uint8_t gain = gain_db / 3;

    if (gain > 14) {
        gain = 14;
    }

    // ---- open ----
    wr(ES7210, 0x00, 0xFF);                 // reset
    wr(ES7210, 0x00, 0x41);
    wr(ES7210, 0x01, 0x3F);                 // all clocks off
    wr(ES7210, 0x09, 0x30);                 // power-up timing
    wr(ES7210, 0x0A, 0x30);
    wr(ES7210, 0x23, 0x2A);                 // high-pass filters
    wr(ES7210, 0x22, 0x0A);
    wr(ES7210, 0x20, 0x0A);
    wr(ES7210, 0x21, 0x2A);
    update(ES7210, 0x08, 0x01, 0x00);       // slave mode
    wr(ES7210, 0x40, 0x43);                 // analog power, VMID
    wr(ES7210, 0x41, 0x70);                 // mic bias 2.87 V
    wr(ES7210, 0x42, 0x70);

    // ---- clock: 16 kHz from MCLK 4.096 MHz ----
    wr(ES7210, 0x07, 0x20);                 // OSR
    wr(ES7210, 0x02, 0xC1);                 // adc_div 1, doubler, DLL
    wr(ES7210, 0x04, 0x01);                 // LRCK divider = 256
    wr(ES7210, 0x05, 0x00);

    // ---- format: I2S, 16 bit ----
    wr(ES7210, 0x11, 0x60);

    es7210_select_mics(gain);

    // ---- start ----
    uint8_t clock_off = rd(ES7210, 0x01);

    wr(ES7210, 0x01, clock_off);
    wr(ES7210, 0x06, 0x00);                 // power on
    wr(ES7210, 0x40, 0x43);
    wr(ES7210, 0x47, 0x08);
    wr(ES7210, 0x48, 0x08);
    wr(ES7210, 0x49, 0x08);
    wr(ES7210, 0x4A, 0x08);

    es7210_select_mics(gain);

    wr(ES7210, 0x40, 0x43);
    wr(ES7210, 0x00, 0x71);
    wr(ES7210, 0x00, 0x41);

    return i2c_ok;
}
