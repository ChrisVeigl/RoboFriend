// Display task: status screen while connecting; when connected the robot
// eyes, the robot camera or the map (pictures from the assistant).
// Everything is drawn into a full-screen sprite (PSRAM) and pushed to the
// LCD in one go, so there is no flicker.

#include "display.h"

#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#include "config.h"

#include "device_secrets.h"

volatile float ui_mic_level = 0;
volatile float ui_speaker_level = 0;

static UiStatus status_;
static SemaphoreHandle_t status_mutex_ = nullptr;

// ---- pictures for the camera / map screen ----
// loop() fills frame_buf_ and sets frame_ready_; the display task decodes
// it into the picture sprite, clears frame_ready_ and sets frame_done_.
static uint8_t *frame_buf_ = nullptr;
static volatile size_t frame_len_ = 0;
static volatile Screen frame_screen_ = Screen::Eyes;
static volatile bool frame_ready_ = false;
static volatile bool frame_done_ = false;
static volatile bool frame_clear_ = false;

UiStatus &ui_status() { return status_; }
void display_status_lock() { xSemaphoreTake(status_mutex_, portMAX_DELAY); }
void display_status_unlock() { xSemaphoreGive(status_mutex_); }

#if USE_DISPLAY

#if LCD_TYPE_ST77916_QSPI

// ------------------------------------------------------------------
// LCD configuration ESP-VoCat: ST77916, 360 x 360 round, QSPI.
// LovyanGFX's ST77916 init sequence is identical to Espressif's VoCat
// sequence, except that Espressif also enables inversion (LCD_INVERT=1).
// (LovyanGFX enables its QSPI support automatically on ESP-IDF >= 4.4.)
// ------------------------------------------------------------------

class BoxLcd : public lgfx::LGFX_Device {

    lgfx::Panel_ST77916 panel_;
    lgfx::Bus_SPI bus_;
    lgfx::Light_PWM light_;

public:

    BoxLcd()
    {
        auto b = bus_.config();
        b.spi_host = SPI2_HOST;
        b.spi_mode = 0;
        b.freq_write = 40000000;
        b.freq_read = 16000000;
        b.spi_3wire = true;
        b.use_lock = true;
        b.dma_channel = SPI_DMA_CH_AUTO;
        b.pin_sclk = PIN_LCD_SCLK;
        b.pin_io0 = PIN_LCD_D0;
        b.pin_io1 = PIN_LCD_D1;
        b.pin_io2 = PIN_LCD_D2;
        b.pin_io3 = PIN_LCD_D3;
        bus_.config(b);
        panel_.setBus(&bus_);

        auto p = panel_.config();
        p.pin_cs = PIN_LCD_CS;
        p.pin_rst = -1;                     // reset done in display_begin()
        p.pin_busy = -1;
        p.panel_width = 360;
        p.panel_height = 360;
        p.memory_width = 360;
        p.memory_height = 360;
        p.offset_rotation = 0;
        p.dummy_read_pixel = 8;
        p.dummy_read_bits = 1;
        p.readable = false;
        p.invert = LCD_INVERT;
        p.rgb_order = false;
        p.dlen_16bit = false;
        p.bus_shared = false;
        panel_.config(p);

        auto l = light_.config();
        l.pin_bl = PIN_LCD_BL;
        l.invert = false;
        l.freq = 2000;
        l.pwm_channel = 7;
        light_.config(l);
        panel_.setLight(&light_);

        setPanel(&panel_);
    }
};

#else

// ------------------------------------------------------------------
// LCD configuration ESP32-S3-BOX / BOX-3: ILI9342C, SPI 3-wire
// ------------------------------------------------------------------

class BoxLcd : public lgfx::LGFX_Device {

    lgfx::Panel_ILI9342 panel_;
    lgfx::Bus_SPI bus_;
    lgfx::Light_PWM light_;

public:

    BoxLcd()
    {
        auto b = bus_.config();
        b.spi_host = SPI2_HOST;
        b.spi_mode = 0;
        b.freq_write = 40000000;
        b.freq_read = 16000000;
        b.spi_3wire = true;
        b.use_lock = true;
        b.dma_channel = SPI_DMA_CH_AUTO;
        b.pin_sclk = PIN_LCD_SCLK;
        b.pin_mosi = PIN_LCD_MOSI;
        b.pin_miso = -1;
        b.pin_dc = PIN_LCD_DC;
        bus_.config(b);
        panel_.setBus(&bus_);

        auto p = panel_.config();
        p.pin_cs = PIN_LCD_CS;
        p.pin_rst = PIN_LCD_RST;            // LovyanGFX resets active low
        p.pin_busy = -1;
        p.offset_rotation = 1;
        p.readable = false;
        p.invert = LCD_INVERT;
        p.bus_shared = false;
        panel_.config(p);

        auto l = light_.config();
        l.pin_bl = PIN_LCD_BL;
        l.invert = false;
        l.freq = 12000;
        l.pwm_channel = 7;
        light_.config(l);
        panel_.setLight(&light_);

        setPanel(&panel_);
    }
};

#endif

static BoxLcd lcd;
static LGFX_Sprite canvas(&lcd);
static LGFX_Sprite picture;          // last camera / map picture (PSRAM)
static bool picture_ok = false;      // picture sprite allocated
static bool has_picture = false;
static Screen picture_screen = Screen::Eyes;

// ------------------------------------------------------------------
// Helpers
// ------------------------------------------------------------------

static float approach(float value, float target, float speed, float dt)
{
    return value + (target - value) * (1.0f - expf(-speed * dt));
}

static float frand(float lo, float hi)
{
    return lo + (hi - lo) * (esp_random() / (float)UINT32_MAX);
}

static uint16_t rgb(float r, float g, float b)
{
    return lgfx::color565((uint8_t)constrain(r, 0, 255), (uint8_t)constrain(g, 0, 255),
                          (uint8_t)constrain(b, 0, 255));
}

static const uint16_t BLACK = 0x0000;

// ------------------------------------------------------------------
// Status screen (WiFi / server / audio)
// ------------------------------------------------------------------

static void draw_status(const UiStatus &s, uint32_t now)
{
    const uint16_t c_title = rgb(0, 190, 255);
    const uint16_t c_label = rgb(140, 140, 140);
    const uint16_t c_text = rgb(230, 230, 230);
    const uint16_t c_ok = rgb(60, 220, 90);
    const uint16_t c_wait = rgb(255, 190, 0);
    const uint16_t c_err = rgb(255, 60, 60);

    char line[96];
    const char *dots = &"..."[3 - (now / 400) % 4];

    canvas.fillScreen(BLACK);
    canvas.setTextDatum(lgfx::top_left);

    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(c_title);
    canvas.drawString("ROBOFRIEND", 12, 8);

    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(c_label);
    canvas.drawString("push-to-talk", 14, 36);

    const int x_label = 12;
    const int x_value = 76;
    int y = 66;

    // ---- WiFi ----
    canvas.setTextColor(c_label);
    canvas.drawString("WiFi", x_label, y);

    if (s.wifi_connected) {
        canvas.setTextColor(c_ok);
        snprintf(line, sizeof(line), "connected  %s", s.ip);
        canvas.drawString(line, x_value, y);
        y += 18;
        canvas.setTextColor(c_label);
        snprintf(line, sizeof(line), "%s, %d dBm", WIFI_SSID, s.rssi);
        canvas.drawString(line, x_value, y);
    } else {
        canvas.setTextColor(c_wait);
        snprintf(line, sizeof(line), "connecting%s", dots);
        canvas.drawString(line, x_value, y);
        y += 18;
        canvas.setTextColor(c_label);
        snprintf(line, sizeof(line), "network \"%s\"", WIFI_SSID);
        canvas.drawString(line, x_value, y);
    }

    y += 26;

    // ---- assistant server ----
    canvas.setTextColor(c_label);
    canvas.drawString("Server", x_label, y);

    canvas.setTextColor(c_text);
    snprintf(line, sizeof(line), "ws://%s:%d", SERVER_HOST, SERVER_PORT);
    canvas.drawString(line, x_value, y);
    y += 18;

    if (s.server_connected) {
        canvas.setTextColor(c_ok);
        canvas.drawString("connected", x_value, y);
    } else if (!s.wifi_connected) {
        canvas.setTextColor(c_label);
        canvas.drawString("waiting for WiFi", x_value, y);
    } else {
        canvas.setTextColor(c_wait);
        if (s.server_attempts > 0) {
            snprintf(line, sizeof(line), "connecting%s (attempt %u)", dots, s.server_attempts + 1);
        } else {
            snprintf(line, sizeof(line), "connecting%s", dots);
        }
        canvas.drawString(line, x_value, y);
    }

    if (s.server_error[0]) {
        y += 18;
        canvas.setTextColor(c_err);
        canvas.drawString(s.server_error, x_value, y);
    }

    y += 26;

    // ---- audio codecs ----
    canvas.setTextColor(c_label);
    canvas.drawString("Audio", x_label, y);

    canvas.setTextColor(s.dac_ok ? c_ok : c_err);
    canvas.drawString(s.dac_ok ? "speaker OK" : "speaker FAILED", x_value, y);
    canvas.setTextColor(s.adc_ok ? c_ok : c_err);
    canvas.drawString(s.adc_ok ? "mic OK" : "mic FAILED", x_value + 110, y);

    // ---- hints ----
    canvas.setTextColor(c_label);

    if (!s.dac_ok || !s.adc_ok) {
        canvas.drawString("Audio codec not found - see serial log.", x_label, 216);
    } else if (s.wifi_connected && !s.server_connected && s.server_attempts >= 2) {
        canvas.drawString("Running: voice_assistant.py --remote ?", x_label, 200);
        canvas.drawString("Firewall: allow TCP port " + String(SERVER_PORT), x_label, 218);
    }

    // ---- spinner ----
    if (!s.server_connected) {
        int a = (now / 4) % 360;
        canvas.fillArc(292, 26, 14, 10, a, a + 90, c_title);
    }
}

// Round display (VoCat): same information, centred, inside the circle.
static void draw_status_round(const UiStatus &s, uint32_t now)
{
    const uint16_t c_title = rgb(0, 190, 255);
    const uint16_t c_label = rgb(140, 140, 140);
    const uint16_t c_text = rgb(230, 230, 230);
    const uint16_t c_ok = rgb(60, 220, 90);
    const uint16_t c_wait = rgb(255, 190, 0);
    const uint16_t c_err = rgb(255, 60, 60);

    char line[96];
    const char *dots = &"..."[3 - (now / 400) % 4];
    const int cx = canvas.width() / 2;

    canvas.fillScreen(BLACK);
    canvas.setTextDatum(lgfx::top_center);

    // spinner ring around the edge while not connected
    if (!s.server_connected) {
        int a = (now / 4) % 360;
        canvas.fillArc(cx, canvas.height() / 2, 178, 172, a, a + 60, c_title);
    }

    canvas.setFont(&fonts::Font4);
    canvas.setTextColor(c_title);
    canvas.drawString("ROBOFRIEND", cx, 52);

    canvas.setFont(&fonts::Font2);
    int y = 92;

    // ---- WiFi ----
    canvas.setTextColor(c_label);
    snprintf(line, sizeof(line), "WiFi \"%s\"", WIFI_SSID);
    canvas.drawString(line, cx, y);
    y += 18;

    if (s.wifi_connected) {
        canvas.setTextColor(c_ok);
        snprintf(line, sizeof(line), "%s  (%d dBm)", s.ip, s.rssi);
    } else {
        canvas.setTextColor(c_wait);
        snprintf(line, sizeof(line), "connecting%s", dots);
    }
    canvas.drawString(line, cx, y);
    y += 28;

    // ---- assistant server ----
    canvas.setTextColor(c_label);
    snprintf(line, sizeof(line), "Server %s:%d", SERVER_HOST, SERVER_PORT);
    canvas.drawString(line, cx, y);
    y += 18;

    if (s.server_connected) {
        canvas.setTextColor(c_ok);
        snprintf(line, sizeof(line), "connected");
    } else if (!s.wifi_connected) {
        canvas.setTextColor(c_label);
        snprintf(line, sizeof(line), "waiting for WiFi");
    } else if (s.server_attempts > 0) {
        canvas.setTextColor(c_wait);
        snprintf(line, sizeof(line), "connecting%s (try %u)", dots, s.server_attempts + 1);
    } else {
        canvas.setTextColor(c_wait);
        snprintf(line, sizeof(line), "connecting%s", dots);
    }
    canvas.drawString(line, cx, y);
    y += 18;

    if (s.server_error[0]) {
        canvas.setTextColor(c_err);
        canvas.drawString(s.server_error, cx, y);
        y += 18;
    }

    y += 10;

    // ---- audio codecs ----
    canvas.setTextColor((s.dac_ok && s.adc_ok) ? c_ok : c_err);
    snprintf(line, sizeof(line), "speaker %s, mic %s", s.dac_ok ? "OK" : "FAILED", s.adc_ok ? "OK" : "FAILED");
    canvas.drawString(line, cx, y);
    y += 26;

    // ---- hints ----
    canvas.setTextColor(c_label);

    if (!s.dac_ok || !s.adc_ok) {
        canvas.drawString("see serial log", cx, y);
    } else if (s.wifi_connected && !s.server_connected && s.server_attempts >= 2) {
        canvas.drawString("voice_assistant.py --remote ?", cx, y);
        canvas.drawString("firewall: TCP port " + String(SERVER_PORT), cx, y + 18);
    }

    (void)c_text;
}

// ------------------------------------------------------------------
// Robot eyes
// ------------------------------------------------------------------

struct EyeParams {
    float open = 1.0f;      // 0 = closed, 1 = normal, >1 = wide
    float look_x = 0;       // -1 ... 1
    float look_y = 0;       // -1 (up) ... 1 (down)
    float anger = 0.35f;    // inner upper lid lowered (grumpy)
    float squint = 0;       // lower lid raised
    float smile = 0;        // happy: cheeks raised + smile arcs beside the eyes
    float pulse = 0;        // size modulation by audio level
    float r = 0, g = 190, b = 255;
};

static EyeParams eyes;           // current, smoothed
static float blink = 1.0f;       // multiplies "open"

static void animate_eyes(const UiStatus &s, uint32_t now, float dt, bool &sleepy)
{
    static Face last_face = Face::Idle;
    static uint32_t face_since = 0;
    static uint32_t last_activity = 0;
    static uint32_t next_glance = 0;
    static uint32_t next_blink = 2000;
    static uint32_t blink_start = 0;
    static bool blinking = false;
    static float glance_x = 0, glance_y = 0;

    static Mood last_mood = Mood::Neutral;

    if (s.face != last_face) {
        last_face = s.face;
        face_since = now;
    }

    if (s.mood != last_mood) {               // mood changed: blink in surprise
        last_mood = s.mood;
        next_blink = now;
        last_activity = now;
    }

    // Mood look, used while idle and speaking:
    //   anger (inner lid), smile (curved lower lid), eye colour
    float mood_anger = 0.35f, mood_smile = 0;
    float mood_r = 0, mood_g = 190, mood_b = 255;

    if (s.mood == Mood::Neutral) {
        mood_anger = 0;
        mood_r = 150; mood_g = 210; mood_b = 255;
    } else if (s.mood == Mood::Happy) {
        mood_anger = 0;
        mood_smile = 0.6f;
        mood_r = 160; mood_g = 225; mood_b = 255;    // light blue, a bit brighter than neutral
    }

    const bool grumpy = s.mood == Mood::Grumpy;

    if (s.face != Face::Idle) {
        last_activity = now;
    }

    sleepy = SLEEPY_AFTER_MS > 0 && s.face == Face::Idle && now - last_activity > SLEEPY_AFTER_MS;

    const float t = now / 1000.0f;
    EyeParams target;
    bool may_blink = true;
    float look_speed = 10;

    switch (s.face) {

    case Face::Idle:
        if ((int32_t)(now - next_glance) >= 0) {
            if (frand(0, 1) < 0.4f) {
                glance_x = 0;
                glance_y = 0;
            } else {
                glance_x = frand(-0.85f, 0.85f);
                glance_y = frand(-0.35f, 0.35f);
            }
            next_glance = now + (uint32_t)frand(1200, 4500);
        }
        target.look_x = glance_x;
        target.look_y = sleepy ? 0.3f : glance_y;
        target.open = sleepy ? 0.3f : 1.0f;
        target.anger = sleepy ? mood_anger * 0.3f : mood_anger;
        target.smile = sleepy ? 0 : mood_smile;
        target.squint = grumpy ? 0.1f : 0;
        target.r = mood_r; target.g = mood_g; target.b = mood_b;
        look_speed = 18;                       // quick saccades
        break;

    case Face::Listening:
        target.open = 1.18f;
        target.look_x = 0;
        target.look_y = 0.05f;
        target.anger = 0;
        target.squint = 0;
        target.smile = mood_smile * 0.4f;
        target.pulse = ui_mic_level;
        target.r = 60; target.g = 255; target.b = 170;
        may_blink = false;
        break;

    case Face::Thinking:
        target.open = 0.6f;
        target.look_x = sinf(t * 1.3f) * 0.7f;
        target.look_y = -0.55f;
        target.anger = grumpy ? 0.1f : 0;
        target.squint = 0.25f;
        target.r = 255; target.g = 170; target.b = 0;
        may_blink = false;
        look_speed = 6;
        break;

    case Face::Speaking:
        target.open = 0.95f;
        target.look_x = sinf(t * 0.7f) * 0.25f;
        target.look_y = 0;
        target.anger = grumpy ? 0.45f : 0;
        target.smile = mood_smile * 1.15f;
        target.squint = grumpy ? 0.05f : 0;
        target.pulse = ui_speaker_level;
        target.r = mood_r; target.g = mood_g; target.b = mood_b;
        break;

    case Face::Busy:
        target.open = 0.75f;
        target.look_x = (now - face_since < 600) ? sinf(t * 35.0f) * 0.3f : 0;
        target.anger = 0.95f;
        target.squint = 0.2f;
        target.r = 255; target.g = 40; target.b = 40;
        may_blink = false;
        look_speed = 30;
        break;
    }

    // ---- smoothing ----
    eyes.open = approach(eyes.open, target.open, 8, dt);
    eyes.look_x = approach(eyes.look_x, target.look_x, look_speed, dt);
    eyes.look_y = approach(eyes.look_y, target.look_y, look_speed, dt);
    eyes.anger = approach(eyes.anger, target.anger, 6, dt);
    eyes.squint = approach(eyes.squint, target.squint, 6, dt);
    eyes.smile = approach(eyes.smile, target.smile, 6, dt);
    eyes.pulse = approach(eyes.pulse, target.pulse, 20, dt);
    eyes.r = approach(eyes.r, target.r, 5, dt);
    eyes.g = approach(eyes.g, target.g, 5, dt);
    eyes.b = approach(eyes.b, target.b, 5, dt);

    // ---- blinking ----
    if (!blinking && may_blink && (int32_t)(now - next_blink) >= 0) {
        blinking = true;
        blink_start = now;
    }

    if (blinking) {
        uint32_t phase = now - blink_start;

        if (phase < 70) {
            blink = 1.0f - phase / 70.0f;         // close
        } else if (phase < 170) {
            blink = (phase - 70) / 100.0f;        // open
        } else {
            blink = 1.0f;
            blinking = false;
            // sometimes a double blink
            next_blink = now + (frand(0, 1) < 0.15f ? 120 : (uint32_t)frand(2000, 6000));
        }
    } else {
        blink = 1.0f;
    }
}

// Happy: a smile arc around the lower outer corner of the eye (like a
// raised cheek / laugh line). It grows with eyes.smile; rounded ends.
static void draw_smile_arc(float cx, float cy, float w, float h, bool left, uint16_t color,
                           uint16_t glow)
{
    const float k = min(1.0f, eyes.smile / 0.6f);
    if (k < 0.05f || h < 20) {
        return;
    }

    const float t = max(4.0f, w * 0.07f);                 // line thickness
    const float ex = cx + (left ? -1 : 1) * w * 0.12f;    // ellipse centre, shifted outwards
    const float ey = cy + h * 0.05f;
    const float rx = w * 0.62f, ry = h * 0.62f;

    // angles: 0 = right, clockwise; 90 = straight down
    const float span = 55.0f * k;
    const float a0 = left ? 150.0f - span : 30.0f;
    const float a1 = left ? 150.0f : 30.0f + span;

    for (int pass = 0; pass < 2; pass++) {               // glow first, then the line
        const float extra = pass == 0 ? 3 : 0;
        const uint16_t c = pass == 0 ? glow : color;

        canvas.fillEllipseArc(ex, ey, rx - extra, rx + t + extra, ry - extra, ry + t + extra,
                              a0, a1, c);

        for (float a : {a0, a1}) {                        // rounded ends
            const float rad = a * (float)M_PI / 180.0f;
            canvas.fillCircle(ex + (rx + t / 2) * cosf(rad), ey + (ry + t / 2) * sinf(rad),
                              t / 2 + extra, c);
        }
    }
}

static void draw_eye(float cx, float cy, float w, float h, bool left, uint16_t color, uint16_t glow,
                     uint16_t shine)
{
    if (h < 8) {                              // closed: a flat line
        canvas.fillRoundRect(cx - w / 2, cy - 3, w, 6, 3, color);
        return;
    }

    const float x = cx - w / 2;
    const float y = cy - h / 2;
    const int r = (int)(min(w, h) * 0.3f);

    canvas.fillRoundRect(x - 5, y - 5, w + 10, h + 10, r + 5, glow);
    canvas.fillRoundRect(x, y, w, h, r, color);

    // little reflection
    canvas.fillRoundRect(x + w * 0.16f, y + h * 0.14f, w * 0.2f, max(4.0f, h * 0.16f), 4, shine);

    // grumpy upper lid: inner corner pulled down
    if (eyes.anger > 0.02f) {
        const float drop = eyes.anger * h * 0.55f;
        const float outer = left ? x - 8 : x + w + 8;
        const float inner = left ? x + w + 8 : x - 8;
        canvas.fillTriangle(outer, y - 8, inner, y - 8, inner, y + drop, BLACK);
    }

    // lower lid
    if (eyes.squint > 0.02f) {
        const float up = eyes.squint * h * 0.45f;
        canvas.fillRect(x - 8, y + h - up, w + 16, up + 10, BLACK);
    }

    // happy: the cheek pushes the lower lid up a little ...
    if (eyes.smile > 0.02f) {
        const float ry = eyes.smile * h * 0.25f;
        canvas.fillEllipse(cx, y + h + ry * 0.55f, w * 0.85f, ry, BLACK);
        canvas.fillRect(x - 8, y + h + ry * 0.55f, w + 16, ry + 10, BLACK);
        draw_smile_arc(cx, cy, w, h, left, color, glow);
    }
}

static void draw_eyes(const UiStatus &s, bool sleepy)
{
    canvas.fillScreen(BLACK);

    const float W = canvas.width();
    const float H = canvas.height();

    const float base_w = W * 0.26f;
    const float base_h = min(H * 0.40f, W * 0.36f);   // 320x240 and 360x360

    const float open = max(0.0f, eyes.open * blink);
    const float w = base_w * (1.0f + 0.08f * eyes.pulse);
    const float h = base_h * open * (1.0f + 0.25f * eyes.pulse);

    const float cx = W / 2 + eyes.look_x * W * 0.12f;
    const float cy = H * 0.46f + eyes.look_y * H * 0.12f;
    const float gap = W * 0.22f;

    const uint16_t color = rgb(eyes.r, eyes.g, eyes.b);
    const uint16_t glow = rgb(eyes.r * 0.22f, eyes.g * 0.22f, eyes.b * 0.22f);
    const uint16_t shine = rgb(255 - (255 - eyes.r) * 0.3f, 255 - (255 - eyes.g) * 0.3f, 255 - (255 - eyes.b) * 0.3f);

    draw_eye(cx - gap, cy, w, h, true, color, glow, shine);
    draw_eye(cx + gap, cy, w, h, false, color, glow, shine);

#if SHOW_STATE_LABEL
    const char *label = "";

#if HAS_TOUCH
    const char *idle_label = "touch to talk";
#else
    const char *idle_label = "hold the button to talk";
#endif

    switch (s.face) {
    case Face::Idle:      label = sleepy ? "bored..." : idle_label; break;
    case Face::Listening: label = s.latched ? "listening - tap to send" : "listening"; break;
    case Face::Thinking:  label = "thinking"; break;
    case Face::Speaking:  label = "speaking"; break;
    case Face::Busy:      label = "busy - try again"; break;
    }

    canvas.setFont(&fonts::Font2);
    canvas.setTextDatum(lgfx::bottom_center);
    canvas.setTextColor(rgb(80, 80, 80));
    canvas.drawString(label, W / 2, LCD_ROUND ? H * 0.86f : H - 6);  // keep inside the circle
#endif
}

// ------------------------------------------------------------------
// Camera and map screens
// ------------------------------------------------------------------

// A new picture from loop(): decode it if it belongs to the screen shown.
static void take_frame(const UiStatus &s)
{
    if (frame_clear_) {
        frame_clear_ = false;
        has_picture = false;
    }

    if (!frame_ready_) {
        return;
    }

    __sync_synchronize();                    // see the buffer as loop() wrote it

    if (picture_ok && frame_screen_ == s.screen && s.screen != Screen::Eyes) {
        if (picture.drawJpg(frame_buf_, frame_len_, 0, 0, picture.width(), picture.height())) {
            has_picture = true;
            picture_screen = frame_screen_;
        }
    }

    frame_ready_ = false;
    frame_done_ = true;
}

// Pill with a text, centred at (x, y)
static void draw_pill(const char *text, int x, int y, uint16_t fg, uint16_t bg, const lgfx::IFont *font)
{
    canvas.setFont(font);
    const int w = canvas.textWidth(text) + 20;
    const int h = canvas.fontHeight() + 8;

    canvas.fillRoundRect(x - w / 2, y - h / 2, w, h, h / 2, bg);
    canvas.setTextDatum(lgfx::middle_center);
    canvas.setTextColor(fg);
    canvas.drawString(text, x, y);
}

static void draw_view(const UiStatus &s, uint32_t now)
{
    const int W = canvas.width();
    const int H = canvas.height();
    const uint16_t dark = rgb(20, 20, 20);
    const bool camera = s.screen == Screen::Camera;

    if (has_picture && picture_screen == s.screen) {
        picture.pushSprite(&canvas, 0, 0);
    } else {
        canvas.fillScreen(BLACK);
        canvas.setFont(&fonts::Font2);
        canvas.setTextDatum(lgfx::middle_center);
        canvas.setTextColor(rgb(110, 110, 110));
        if (!picture_ok) {
            canvas.drawString("no memory for pictures", W / 2, H / 2 + 30);
        } else if (!s.view_info[0]) {
            const char *dots = &"..."[3 - (now / 400) % 4];
            char line[40];
            snprintf(line, sizeof(line), camera ? "waiting for the camera%s" : "waiting for the map%s", dots);
            canvas.drawString(line, W / 2, H / 2 + 30);
        }
    }

    // why there is no picture (from the assistant)
    if (s.view_info[0]) {
        draw_pill(s.view_info, W / 2, H / 2, rgb(255, 190, 0), dark, &fonts::Font2);
    }

    // which screen: shown for a moment after switching
    if (now - s.screen_since < 1200) {
        draw_pill(camera ? "CAMERA" : "MAP", W / 2, H / 2 - 40, rgb(255, 255, 255), rgb(0, 120, 200),
                  &fonts::Font4);
    }

    // what the assistant does, so push-to-talk works without the eyes
    const char *label = nullptr;
    uint16_t color = 0;

    switch (s.face) {
    case Face::Idle:      break;
    case Face::Listening: label = s.latched ? "listening - tap to send" : "listening"; color = rgb(60, 255, 170); break;
    case Face::Thinking:  label = "thinking"; color = rgb(255, 170, 0); break;
    case Face::Speaking:  label = "speaking"; color = rgb(150, 210, 255); break;
    case Face::Busy:      label = "busy - try again"; color = rgb(255, 60, 60); break;
    }

    if (label) {
        draw_pill(label, W / 2, LCD_ROUND ? H * 0.84f : H - 16, color, dark, &fonts::Font2);
    }
}

// ------------------------------------------------------------------
// Task
// ------------------------------------------------------------------

static void display_task(void *)
{
    uint32_t last = millis();

    for (;;) {
        const uint32_t now = millis();
        float dt = (now - last) / 1000.0f;
        last = now;

        if (dt > 0.1f) {
            dt = 0.1f;
        }

        display_status_lock();
        UiStatus s = status_;
        display_status_unlock();

        const bool connected = s.wifi_connected && s.server_connected && s.dac_ok && s.adc_ok;
        const bool eyes_mode = connected && s.screen == Screen::Eyes;
        const bool view_mode = connected && s.screen != Screen::Eyes;

        take_frame(s);

        if (eyes_mode) {
            bool sleepy = false;
            animate_eyes(s, now, dt, sleepy);
            draw_eyes(s, sleepy);
        } else if (view_mode) {
            draw_view(s, now);
        } else if (LCD_ROUND) {
            draw_status_round(s, now);
        } else {
            draw_status(s, now);
        }

        canvas.pushSprite(0, 0);

        // ~30 fps for the eyes, ~15 for camera / map, ~12 for the status screen
        const uint32_t frame_ms = eyes_mode ? 33 : view_mode ? VIEW_FRAME_MS : 80;
        const uint32_t spent = millis() - now;
        vTaskDelay(pdMS_TO_TICKS(spent < frame_ms ? frame_ms - spent : 2));
    }
}

void display_begin()
{
    status_mutex_ = xSemaphoreCreateMutex();

#ifdef PIN_LCD_RST_PULLUP
    pinMode(PIN_LCD_RST_PULLUP, INPUT_PULLUP);  // BOX-3: keep LCD out of reset
#endif

#ifdef PIN_LCD_POWER
    // VoCat: switch on the LCD power rail, then reset the panel with the
    // polarity Espressif specifies for the board revision.
    pinMode(PIN_LCD_POWER, OUTPUT);
    digitalWrite(PIN_LCD_POWER, LOW);
    delay(50);

    pinMode(PIN_LCD_RST, OUTPUT);
    digitalWrite(PIN_LCD_RST, LCD_RST_ACTIVE_HIGH ? HIGH : LOW);    // reset
    delay(20);
    digitalWrite(PIN_LCD_RST, LCD_RST_ACTIVE_HIGH ? LOW : HIGH);    // run
    delay(120);
#endif

    lcd.init();
    lcd.setRotation(LCD_ROTATION);
    lcd.setBrightness(LCD_BRIGHTNESS);
    lcd.fillScreen(BLACK);

    // Full-screen frame buffer: 16 bit in PSRAM, else 8 bit in RAM.
    canvas.setColorDepth(16);
    canvas.setPsram(true);

    if (!canvas.createSprite(lcd.width(), lcd.height())) {
        canvas.setPsram(false);
        canvas.setColorDepth(8);
        canvas.createSprite(lcd.width(), lcd.height());
    }

    Serial.printf("[LCD] %dx%d, frame buffer %d bit %s\n", lcd.width(), lcd.height(), canvas.getColorDepth(),
                  canvas.getBuffer() ? (psramFound() ? "(PSRAM)" : "(RAM)") : "FAILED");

    // Camera / map screens: one picture and one JPEG buffer, PSRAM only
    // (without PSRAM they show "no memory for pictures").
    if (psramFound()) {
        picture.setColorDepth(16);
        picture.setPsram(true);
        picture_ok = picture.createSprite(lcd.width(), lcd.height()) != nullptr;
        frame_buf_ = (uint8_t *)ps_malloc(VIEW_JPEG_MAX_BYTES);
        picture_ok = picture_ok && frame_buf_ != nullptr;
    }

    Serial.printf("[LCD] Camera / map pictures: %s\n", picture_ok ? "OK" : "no memory");

    // Core 0, low priority: audio tasks and WiFi preempt it, loop() on
    // core 1 is not slowed down by drawing.
    xTaskCreatePinnedToCore(display_task, "display", 6144, nullptr, 1, nullptr, 0);
}

void display_size(int &w, int &h)
{
    w = lcd.width();
    h = lcd.height();
}

uint8_t *display_frame_buffer(size_t len)
{
    if (!picture_ok || frame_ready_ || len == 0 || len > VIEW_JPEG_MAX_BYTES) {
        return nullptr;
    }
    return frame_buf_;
}

void display_frame_ready(Screen screen, size_t len)
{
    frame_len_ = len;
    frame_screen_ = screen;
    __sync_synchronize();                    // buffer written before the flag
    frame_ready_ = true;
}

bool display_frame_done()
{
    if (!frame_done_) {
        return false;
    }
    frame_done_ = false;
    return true;
}

void display_frame_clear()
{
    frame_clear_ = true;
}

#else  // USE_DISPLAY == 0

void display_begin()
{
    status_mutex_ = xSemaphoreCreateMutex();
}

void display_size(int &w, int &h)
{
    w = h = 0;
}

uint8_t *display_frame_buffer(size_t) { return nullptr; }
void display_frame_ready(Screen, size_t) {}
bool display_frame_done() { return false; }
void display_frame_clear() {}

#endif
