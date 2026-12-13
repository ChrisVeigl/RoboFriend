// Robofriend push-to-talk firmware - hardware and audio settings

#pragma once

// ------------------------------------------------------------------
// Board
// ------------------------------------------------------------------
// Selected by the PlatformIO environment (platformio.ini):
//   esp32-s3-box    -DBOARD_ESP32_S3_BOX            original ESP32-S3-BOX
//   esp32-s3-box-3  (no flag)                       ESP32-S3-BOX-3
//   esp-vocat-v1_0  -DBOARD_ESP_VOCAT -DVOCAT_REV=10
//   esp-vocat-v1_2  -DBOARD_ESP_VOCAT -DVOCAT_REV=12

// ------------------------------------------------------------------
// Audio
// ------------------------------------------------------------------

// 16 bit mono PCM in both directions. Must match REMOTE_SAMPLE_RATE in
// voice_assistant.py. The codec clocks assume 16000 (MCLK = 256 x fs).
#define AUDIO_SAMPLE_RATE       16000

// Microphone preamp gain of the ES7210, 0 ... 37.5 dB in 3 dB steps.
#define MIC_GAIN_DB             30

// Which ES7210 channel to use: 0 = MIC1 (left), 1 = MIC2 (right),
// 2 = average of both.
#define MIC_CHANNEL             2

// Speaker volume 0 ... 100 (100 = 0 dB on the ES8311, 0 = mute).
#define SPEAKER_VOLUME          100

// Microphone audio is sent in frames of this length.
#define MIC_FRAME_MS            100

// Microphone audio waits in a buffer of this length while the network is
// slow. If it is full, audio is lost (gaps in the recording).
#define MIC_BUFFER_MS           1500

// Longest time loop() spends sending microphone audio in one pass, so the
// button is still read on a slow connection.
#define SEND_BUDGET_MS          30

// After the button is released, the waiting audio is sent for at most this
// long; what is left then is dropped.
#define FLUSH_MAX_MS            2500

// Playback buffer. The server sends at most 0.4 s ahead of real time,
// so 1 s (32 KB at 16 kHz) is plenty.
#define SPEAKER_BUFFER_BYTES    32768

// ------------------------------------------------------------------
// Push-to-talk
// ------------------------------------------------------------------

// Hardware button: GPIO0 = the BOOT button on all boards.
// Any other GPIO works too (wire it to GND, internal pull-up is used).
#define PTT_PIN                 0
#define PTT_ACTIVE_LOW          1

// 1 = the button at PTT_PIN (BOOT) switches the screen: robot eyes ->
//     robot camera -> map around the robot -> eyes. Push-to-talk is then
//     the external button (PTT_PIN_EXT) or the touch screen.
// 0 = it is a push-to-talk button (hold to talk), the screen shows the eyes.
#ifndef BOOT_SWITCHES_SCREEN
  #define BOOT_SWITCHES_SCREEN  1
#endif

// Optional second push-to-talk input, in parallel to PTT_PIN: an external
// button between this GPIO and GND (internal pull-up, active low).
// Set per board below (S3-BOX variants: GPIO41); -1 = none.

// Touch screen (ESP-VoCat): touching the middle of the screen is the
// push-to-talk action.
//   hold  (longer than TOUCH_TAP_MAX_MS) = talk while touching
//   tap   (shorter)                      = start; tap again to send
#define TOUCH_PTT_RADIUS        120     // px around the screen centre
#define TOUCH_TAP_MAX_MS        400

// Keep recording this long after release, so the last word is not cut.
#define PTT_RELEASE_TAIL_MS     200

// Recording stops automatically after this time.
#define MAX_RECORDING_MS        30000

// ------------------------------------------------------------------
// Display: status screen while connecting, robot eyes when connected
// ------------------------------------------------------------------

#define USE_DISPLAY             1

// Backlight brightness 0 ... 255
#define LCD_BRIGHTNESS          200

// Small state label ("listening", "thinking", ...) under the eyes
#define SHOW_STATE_LABEL        1

// Eyes get sleepy after this long without interaction (0 = never)
#define SLEEPY_AFTER_MS         120000

// Camera and map screens: the pictures come from the assistant as JPEGs
// (box_view.py), only while one of these screens is shown. Largest
// picture accepted (bytes, allocated in PSRAM).
#define VIEW_JPEG_MAX_BYTES     65536

// Frame rate of the screen while the camera or the map is shown
#define VIEW_FRAME_MS           66

// LCD_ROTATION (0 ... 3, change if the picture is upside down) and
// LCD_INVERT (1 if colours look inverted) have per-board defaults below;
// define them here to override.

// ------------------------------------------------------------------
// Pins and board details
// ------------------------------------------------------------------

// I2C addresses (7 bit)
#define ES8311_ADDR             0x18    // speaker codec
#define ES7210_ADDR             0x40    // microphone ADC

#if defined(BOARD_ESP_VOCAT)

  // ---- ESP-VoCat (from Espressif's esp_boards definitions) ----------

  #if !defined(VOCAT_REV)
    #error "Set VOCAT_REV to 10 or 12 (see platformio.ini)"
  #endif

  #define BOARD_NAME            "ESP-VoCat"

  #define PIN_I2C_SDA           2
  #define PIN_I2C_SCL           1

  #define PIN_I2S_MCLK          42
  #define PIN_I2S_BCLK          40
  #define PIN_I2S_WS            39
  #define PIN_I2S_DOUT          41      // to ES8311

  #define PIN_LCD_POWER         9       // LCD + SD card power, LOW = on

  // LCD: ST77916, 360 x 360 round, QSPI
  #define LCD_TYPE_ST77916_QSPI 1
  #define LCD_ROUND             1
  #define PIN_LCD_CS            14
  #define PIN_LCD_SCLK          18
  #define PIN_LCD_D0            46
  #define PIN_LCD_D1            13
  #define PIN_LCD_D2            11
  #define PIN_LCD_D3            12
  #define PIN_LCD_BL            44

  // Touch: CST816S on the shared I2C bus
  #define HAS_TOUCH             1
  #define CST816S_ADDR          0x15
  #define PIN_TOUCH_INT         10

  #if VOCAT_REV >= 12
    #define PIN_I2S_DIN         3       // from ES7210
    #define PIN_POWER_AMP       15
    #define PIN_CODEC_POWER     48      // audio codec power, HIGH = on
    #define PIN_LCD_RST         47
    #define LCD_RST_ACTIVE_HIGH 1
    #define PIN_LED             43      // green LED, LOW = on
  #else
    #define PIN_I2S_DIN         15
    #define PIN_POWER_AMP       4
    #define PIN_LCD_RST         3
    #define LCD_RST_ACTIVE_HIGH 0
  #endif

  #ifndef LCD_ROTATION
    #define LCD_ROTATION        0
  #endif
  #ifndef LCD_INVERT
    #define LCD_INVERT          1       // Espressif's init sends INVON
  #endif

#else

  // ---- ESP32-S3-BOX / BOX-3 (from Espressif's esp-bsp) --------------

  #define PIN_I2C_SDA           8
  #define PIN_I2C_SCL           18

  #define PIN_I2S_MCLK          2
  #define PIN_I2S_BCLK          17
  #define PIN_I2S_DOUT          15      // to ES8311
  #define PIN_I2S_DIN           16      // from ES7210

  #define PIN_POWER_AMP         46

  // LCD: ILI9342C, 320 x 240, SPI (3-wire), as in LovyanGFX's
  // verified ESP32-S3-BOX / BOX-3 detection
  #define LCD_TYPE_ILI9342_SPI  1
  #define LCD_ROUND             0
  #define PIN_LCD_CS            5
  #define PIN_LCD_DC            4
  #define PIN_LCD_SCLK          7
  #define PIN_LCD_MOSI          6

  #if defined(BOARD_ESP32_S3_BOX)
    #define BOARD_NAME          "ESP32-S3-BOX"
    #define PIN_I2S_WS          47
    #define PIN_LCD_BL          45
    #define PIN_LCD_RST         48      // reset, active low (LovyanGFX)
  #else
    #define BOARD_NAME          "ESP32-S3-BOX-3"
    #define PIN_I2S_WS          45
    #define PIN_LCD_BL          47
    #define PIN_LCD_RST         -1
    #define PIN_LCD_RST_PULLUP  48      // LCD + touch reset, only pulled up
  #endif

  #define HAS_TOUCH             0

  // External push-to-talk button: GPIO41 -> button -> GND
  #define PTT_PIN_EXT           41

  #ifndef LCD_ROTATION
    #define LCD_ROTATION        1
  #endif
  #ifndef LCD_INVERT
    #define LCD_INVERT          0
  #endif

#endif

#ifndef PTT_PIN_EXT
  #define PTT_PIN_EXT           -1      // no external button
#endif
