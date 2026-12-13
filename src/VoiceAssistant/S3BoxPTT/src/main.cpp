// Robofriend push-to-talk firmware for the ESP32-S3-BOX / ESP32-S3-BOX-3
//
// Hold the button -> microphone audio is streamed to voice_assistant.py
// over a WebSocket. The spoken reply is streamed back and played on the
// box speaker. Protocol: see remote_audio.py in the AIHub folder.
//
// The BOOT button switches the screen: robot eyes, robot camera, map
// around the robot. For the camera and the map the assistant sends JPEG
// pictures (box_view.py), only while one of them is shown, and the next
// one only after the box showed the last one ("view_ack").
//
// Tasks:
//   loop()        WiFi / WebSocket, button, sending microphone audio
//   mic_task      reads the I2S microphone stream -> mic_buffer
//   speaker_task  speaker_buffer -> I2S speaker stream

#include <Arduino.h>
#include <ArduinoJson.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Wire.h>

#include <driver/i2s.h>
#include <freertos/stream_buffer.h>

#include "codec.h"
#include "config.h"
#include "display.h"
#include "touch.h"

#include "device_secrets.h"

// ------------------------------------------------------------------
// Globals
// ------------------------------------------------------------------

static const i2s_port_t I2S_PORT = I2S_NUM_0;

static const size_t MIC_FRAME_BYTES = AUDIO_SAMPLE_RATE * MIC_FRAME_MS / 1000 * 2;

static WebSocketsClient ws;

static StreamBufferHandle_t mic_buffer;      // mic_task -> loop()
static StreamBufferHandle_t speaker_buffer;  // loop() -> speaker_task

static volatile bool mic_active = false;
static volatile uint32_t mic_dropped_bytes = 0;   // audio lost because the network was too slow
static volatile uint32_t last_playback_ms = 0;

enum class ServerState { Idle, Processing, Speaking };

static bool server_ready = false;            // "welcome" received
static ServerState server_state = ServerState::Idle;

static bool recording = false;
static uint32_t recording_start_ms = 0;
static uint32_t release_ms = 0;              // 0 = button still held
static bool latched = false;                 // started by a tap: tap again to send
static bool flushing = false;                // input released: sending what is still waiting
static uint32_t flush_start_ms = 0;
static uint32_t busy_until_ms = 0;

// Screen and the picture being received: a "frame" message announces it,
// then it arrives in binary pieces (nothing else in between).
static Screen screen = Screen::Eyes;
static size_t frame_expected = 0;            // bytes of the picture, 0 = none on the way
static size_t frame_got = 0;
static uint8_t *frame_dst = nullptr;         // nullptr = drop the picture
static Screen frame_screen = Screen::Eyes;

// ------------------------------------------------------------------
// Audio level for the eye animation (0 ... 1)
// ------------------------------------------------------------------

static float audio_level(const int16_t *samples, size_t n)
{
    if (n == 0) {
        return 0;
    }

    float sum = 0;

    for (size_t i = 0; i < n; i++) {
        float s = samples[i] / 32768.0f;
        sum += s * s;
    }

    float level = sqrtf(sqrtf(sum / n)) * 2.2f;   // compress dynamics

    return level > 1.0f ? 1.0f : level;
}

// ------------------------------------------------------------------
// I2S (full duplex: speaker out + microphone in, ESP32 is master)
// ------------------------------------------------------------------

static void i2s_setup()
{
    i2s_config_t cfg = {};

    cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
    cfg.sample_rate = AUDIO_SAMPLE_RATE;
    cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
    cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
    cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
    cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
    cfg.dma_buf_count = 6;
    cfg.dma_buf_len = 256;
    cfg.use_apll = false;
    cfg.tx_desc_auto_clear = true;           // silence when nothing to play
    cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;

    i2s_pin_config_t pins = {};

    pins.mck_io_num = PIN_I2S_MCLK;
    pins.bck_io_num = PIN_I2S_BCLK;
    pins.ws_io_num = PIN_I2S_WS;
    pins.data_out_num = PIN_I2S_DOUT;
    pins.data_in_num = PIN_I2S_DIN;

    ESP_ERROR_CHECK(i2s_driver_install(I2S_PORT, &cfg, 0, nullptr));
    ESP_ERROR_CHECK(i2s_set_pin(I2S_PORT, &pins));
    i2s_zero_dma_buffer(I2S_PORT);
}

// ------------------------------------------------------------------
// Audio tasks
// ------------------------------------------------------------------

static void mic_task(void *)
{
    static int16_t frames[256 * 2];          // stereo from the ES7210
    static int16_t mono[256];

    for (;;) {
        size_t got = 0;

        // Always read, so the DMA buffers never overflow.
        if (i2s_read(I2S_PORT, frames, sizeof(frames), &got, portMAX_DELAY) != ESP_OK) {
            continue;
        }

        if (!mic_active) {
            ui_mic_level = 0;
            continue;
        }

        size_t n = got / 4;

        for (size_t i = 0; i < n; i++) {
#if MIC_CHANNEL == 0
            mono[i] = frames[2 * i];
#elif MIC_CHANNEL == 1
            mono[i] = frames[2 * i + 1];
#else
            mono[i] = (int16_t)(((int32_t)frames[2 * i] + frames[2 * i + 1]) / 2);
#endif
        }

        ui_mic_level = audio_level(mono, n);

        // Drop the block if loop() cannot keep up (no blocking here, and
        // never half a block: that would split a sample).
        if (xStreamBufferSpacesAvailable(mic_buffer) >= n * 2) {
            xStreamBufferSend(mic_buffer, mono, n * 2, 0);
        } else {
            mic_dropped_bytes += n * 2;
        }
    }
}

static void speaker_task(void *)
{
    static int16_t mono[256];
    static int16_t frames[256 * 2];

    for (;;) {
        size_t got = xStreamBufferReceive(speaker_buffer, mono, sizeof(mono), pdMS_TO_TICKS(20));

        if (got == 0) {
            ui_speaker_level = 0;
            continue;                        // DMA auto-clear plays silence
        }

        size_t n = got / 2;

        ui_speaker_level = audio_level(mono, n);

        for (size_t i = 0; i < n; i++) {
            frames[2 * i] = mono[i];         // ES8311 is mono, feed both slots
            frames[2 * i + 1] = mono[i];
        }

        size_t written = 0;
        i2s_write(I2S_PORT, frames, n * 4, &written, portMAX_DELAY);

        last_playback_ms = millis();
    }
}

static void queue_speaker_audio(const uint8_t *data, size_t len)
{
    len &= ~(size_t)1;                       // whole samples only

    // The server paces the audio, so space normally frees up quickly.
    uint32_t start = millis();

    while (xStreamBufferSpacesAvailable(speaker_buffer) < len) {
        if (millis() - start > 1000) {
            Serial.println("[AUDIO] Speaker buffer full, chunk dropped");
            return;
        }
        delay(5);
    }

    xStreamBufferSend(speaker_buffer, data, len, 0);
}

static bool is_playing()
{
    return millis() - last_playback_ms < 200;
}

// ------------------------------------------------------------------
// Recording
// ------------------------------------------------------------------

static void drain_mic_buffer()
{
    static uint8_t scratch[512];

    while (xStreamBufferReceive(mic_buffer, scratch, sizeof(scratch), 0) > 0) {
    }
}

// Sends the waiting microphone audio, whole frames only (partial = also
// the rest at the end). On a slow connection the microphone can deliver
// faster than the network takes it: so stop after SEND_BUDGET_MS, to keep
// loop() running (button, WebSocket). Returns false if a send failed.
static bool send_mic_audio(bool partial)
{
    static uint8_t frame[MIC_FRAME_BYTES];

    const uint32_t start = millis();

    while (millis() - start < SEND_BUDGET_MS) {

        size_t waiting = xStreamBufferBytesAvailable(mic_buffer);

        if (waiting < MIC_FRAME_BYTES && !(partial && waiting > 0)) {
            break;
        }

        size_t n = xStreamBufferReceive(mic_buffer, frame, sizeof(frame), 0);

        if (n == 0) {
            break;
        }

        if (!ws.sendBIN(frame, n)) {
            return false;
        }
    }

    return true;
}

static void start_recording()
{
    drain_mic_buffer();

    ws.sendTXT("{\"type\":\"start\"}");

    mic_dropped_bytes = 0;
    flushing = false;
    mic_active = true;
    recording = true;
    recording_start_ms = millis();
    release_ms = 0;
    latched = false;

    Serial.println("[PTT] Recording...");
}

// Press of any push-to-talk input: start recording if the assistant is
// ready, otherwise show "busy". Returns true if recording started.
static bool try_start_recording()
{
    if (!server_ready) {
        Serial.println("[PTT] Not connected to the assistant");
        return false;
    }

    if (server_state != ServerState::Idle || is_playing()) {
        busy_until_ms = millis() + 1000;
        return false;
    }

    start_recording();
    return true;
}

// Release of a push-to-talk input: record a short tail, then stop.
static void release_recording()
{
    if (recording && release_ms == 0) {
        release_ms = millis() | 1;
    }
}

// End of the utterance: the microphone stops, the audio that still waits
// is sent by loop() (at most FLUSH_MAX_MS), then finish_recording().
static void stop_recording()
{
    mic_active = false;
    delay(20);                               // let mic_task finish its block

    flushing = true;
    flush_start_ms = millis();
}

static void finish_recording()
{
    drain_mic_buffer();                      // only left if the connection was too slow

    ws.sendTXT("{\"type\":\"stop\"}");

    recording = false;
    flushing = false;
    latched = false;
    server_state = ServerState::Processing;  // confirmed by the server

    Serial.printf("[PTT] Sent %.1f s of audio\n", (flush_start_ms - recording_start_ms) / 1000.0f);

    if (mic_dropped_bytes) {
        Serial.printf("[PTT] Slow connection: %.1f s of audio were lost\n",
                      mic_dropped_bytes / 2.0f / AUDIO_SAMPLE_RATE);
    }
}

static void abort_recording()
{
    mic_active = false;
    recording = false;
    flushing = false;
    latched = false;
    drain_mic_buffer();
}

// A send failed: the connection is stuck or gone, and a frame may have been
// sent only in part. Close it; the WebSocket client connects again by itself.
static void drop_connection()
{
    Serial.println("[WS] Sending failed - closing the connection");

    abort_recording();
    busy_until_ms = millis() + 1000;

    ws.disconnect();
}

// ------------------------------------------------------------------
// WebSocket
// ------------------------------------------------------------------

static void send_hello()
{
    JsonDocument doc;

    doc["type"] = "hello";
    doc["role"] = "ptt";
    doc["name"] = DEVICE_NAME;
    doc["token"] = SERVER_TOKEN;

    String text;
    serializeJson(doc, text);
    ws.sendTXT(text);
}

static const char *screen_name(Screen s)
{
    return s == Screen::Camera ? "camera" : s == Screen::Map ? "map" : "none";
}

// Tell the assistant what the screen shows: it sends pictures only for
// the camera and the map.
static void send_view()
{
    if (!server_ready) {
        return;
    }

    int w = 0, h = 0;
    display_size(w, h);

    JsonDocument doc;

    doc["type"] = "view";
    doc["screen"] = w > 0 ? screen_name(screen) : "none";
    doc["w"] = w;
    doc["h"] = h;
    doc["round"] = (bool)LCD_ROUND;

    String text;
    serializeJson(doc, text);
    ws.sendTXT(text);
}

static void send_view_ack()
{
    if (server_ready) {
        ws.sendTXT("{\"type\":\"view_ack\"}");
    }
}

static void set_view_info(const char *text)
{
    display_status_lock();
    snprintf(ui_status().view_info, sizeof(ui_status().view_info), "%s", text);
    display_status_unlock();
}

// Eyes -> camera -> map -> eyes
static void next_screen()
{
#if USE_DISPLAY
    screen = screen == Screen::Eyes ? Screen::Camera : screen == Screen::Camera ? Screen::Map : Screen::Eyes;

    Serial.printf("[SCREEN] %s\n", screen == Screen::Eyes ? "eyes" : screen_name(screen));

    display_frame_clear();

    display_status_lock();
    ui_status().screen = screen;
    ui_status().screen_since = millis();
    ui_status().view_info[0] = 0;
    display_status_unlock();

    send_view();
#endif
}

// Binary frame: a piece of the announced picture, or reply audio.
static void handle_binary(const uint8_t *payload, size_t length)
{
    if (frame_expected == 0) {
        queue_speaker_audio(payload, length);
        return;
    }

    size_t n = min(length, frame_expected - frame_got);

    if (frame_dst) {
        memcpy(frame_dst + frame_got, payload, n);
    }
    frame_got += n;

    if (frame_got < frame_expected) {
        return;
    }

    if (frame_dst) {
        display_frame_ready(frame_screen, frame_got);    // acknowledged when shown
    } else {
        send_view_ack();                                 // dropped: ask for the next one
    }

    frame_expected = 0;
    frame_dst = nullptr;
}

static Mood parse_mood(const char *mood)
{
    if (!strcmp(mood, "happy")) {
        return Mood::Happy;
    }
    if (!strcmp(mood, "grumpy")) {
        return Mood::Grumpy;
    }
    return Mood::Neutral;
}

static void set_mood(const char *mood)
{
    Serial.printf("[WS] Robot mood: %s\n", mood);

    display_status_lock();
    ui_status().mood = parse_mood(mood);
    display_status_unlock();
}

static void handle_message(const uint8_t *payload, size_t length)
{
    JsonDocument doc;

    if (deserializeJson(doc, payload, length)) {
        return;
    }

    const char *type = doc["type"] | "";

    if (!strcmp(type, "welcome")) {

        int rate = doc["sample_rate"] | 0;

        if (rate != AUDIO_SAMPLE_RATE) {
            Serial.printf("[WS] WARNING: server uses %d Hz, firmware %d Hz\n", rate, AUDIO_SAMPLE_RATE);
        }

        server_ready = true;
        Serial.printf("[WS] Connected to the assistant. Hold the button to talk%s\n",
                      BOOT_SWITCHES_SCREEN ? ", BOOT switches the screen." : ".");

        if (doc["mood"].is<const char *>()) {
            set_mood(doc["mood"]);
        }

        display_status_lock();
        ui_status().server_connected = true;
        ui_status().server_attempts = 0;
        ui_status().server_error[0] = 0;
        display_status_unlock();

        if (screen != Screen::Eyes) {
            send_view();                     // camera / map shown: pictures again
        }

    } else if (!strcmp(type, "state")) {

        const char *state = doc["state"] | "idle";

        if (!strcmp(state, "processing")) {
            server_state = ServerState::Processing;
        } else if (!strcmp(state, "speaking")) {
            server_state = ServerState::Speaking;
        } else {
            server_state = ServerState::Idle;
        }

        Serial.printf("[WS] Assistant state: %s\n", state);

    } else if (!strcmp(type, "mood")) {

        set_mood(doc["mood"] | "neutral");

    } else if (!strcmp(type, "busy")) {

        Serial.println("[WS] Assistant busy - try again later");
        abort_recording();
        busy_until_ms = millis() + 1000;

    } else if (!strcmp(type, "audio_start")) {

        Serial.printf("[WS] Reply: %.1f s\n", (doc["bytes"] | 0) / 2.0f / AUDIO_SAMPLE_RATE);

    } else if (!strcmp(type, "frame")) {

        const char *name = doc["screen"] | "";

        frame_screen = !strcmp(name, "camera") ? Screen::Camera : !strcmp(name, "map") ? Screen::Map : Screen::Eyes;
        frame_expected = doc["bytes"] | 0;
        frame_got = 0;
        frame_dst = frame_screen == screen ? display_frame_buffer(frame_expected) : nullptr;

        if (frame_expected == 0) {
            send_view_ack();
        }

    } else if (!strcmp(type, "view_info")) {

        if (!strcmp(doc["screen"] | "", screen_name(screen))) {
            set_view_info(doc["text"] | "");
        }

    } else if (!strcmp(type, "error")) {

        const char *message = doc["message"] | "?";

        Serial.printf("[WS] Error from server: %s\n", message);

        display_status_lock();
        snprintf(ui_status().server_error, sizeof(ui_status().server_error), "server: %s", message);
        display_status_unlock();
    }
}

static void on_ws_event(WStype_t type, uint8_t *payload, size_t length)
{
    switch (type) {

    case WStype_CONNECTED:
        Serial.printf("[WS] Connected to ws://%s:%d\n", SERVER_HOST, SERVER_PORT);
        send_hello();
        break;

    case WStype_DISCONNECTED:
        if (server_ready) {
            Serial.println("[WS] Disconnected");
        } else if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("[WS] Cannot connect to ws://%s:%d, retrying\n", SERVER_HOST, SERVER_PORT);
        }

        display_status_lock();
        if (!server_ready && WiFi.status() == WL_CONNECTED) {
            ui_status().server_attempts++;
        }
        ui_status().server_connected = false;
        display_status_unlock();

        server_ready = false;
        server_state = ServerState::Idle;
        abort_recording();

        frame_expected = 0;
        frame_dst = nullptr;
        display_frame_clear();
        set_view_info("");
        break;

    case WStype_TEXT:
        handle_message(payload, length);
        break;

    case WStype_BIN:
        handle_binary(payload, length);
        break;

    default:
        break;
    }
}

// ------------------------------------------------------------------
// Button and status display
// ------------------------------------------------------------------

struct Debounced {
    bool stable = false;
    bool last_raw = false;
    uint32_t changed_ms = 0;

    bool update(bool raw)
    {
        if (raw != last_raw) {
            last_raw = raw;
            changed_ms = millis();
        }

        if (millis() - changed_ms > 25) {
            stable = raw;
        }

        return stable;
    }
};

static bool boot_button_raw()
{
    return digitalRead(PTT_PIN) == (PTT_ACTIVE_LOW ? LOW : HIGH);
}

// Push-to-talk buttons: the external one, and BOOT unless it switches the screen
static bool button_pressed()
{
    static Debounced button;

    bool raw = !BOOT_SWITCHES_SCREEN && boot_button_raw();

#if PTT_PIN_EXT >= 0
    raw = raw || digitalRead(PTT_PIN_EXT) == LOW;    // external button
#endif

    return button.update(raw);
}

// BOOT as screen button: true once per press
static bool screen_button_clicked()
{
#if BOOT_SWITCHES_SCREEN
    static Debounced button;
    static bool was_pressed = false;

    bool pressed = button.update(boot_button_raw());
    bool clicked = pressed && !was_pressed;

    was_pressed = pressed;
    return clicked;
#else
    return false;
#endif
}

#if HAS_TOUCH

// Touching the middle of the screen is the push-to-talk action:
//   hold  -> talk while touching, release to send (like the button)
//   tap   -> recording continues; tap again to send
static void handle_touch()
{
    static bool was_touched = false;
    static bool touch_is_ptt = false;        // this touch started a recording
    static uint32_t touch_start_ms = 0;

    int x, y;
    bool touched = touch_read(x, y);

    if (touched && !was_touched) {

        const int dx = x - 180;              // panel centre (360 x 360)
        const int dy = y - 180;
        const bool centre = dx * dx + dy * dy <= TOUCH_PTT_RADIUS * TOUCH_PTT_RADIUS;

        touch_is_ptt = false;

        if (centre) {
            if (recording && latched) {
                latched = false;             // second tap: send
                release_recording();
            } else if (!recording) {
                touch_is_ptt = try_start_recording();
                touch_start_ms = millis();
            }
        }
    }

    if (!touched && was_touched && touch_is_ptt) {

        touch_is_ptt = false;

        if (recording && !latched) {
            if (millis() - touch_start_ms < TOUCH_TAP_MAX_MS) {
                latched = true;              // short tap: keep listening
                Serial.println("[PTT] Tap - listening until the next tap");
            } else {
                release_recording();         // held: send now
            }
        }
    }

    was_touched = touched;
}

#endif

static void update_ui()
{
    static uint32_t last_wifi_check = 0;
    static bool wifi_connected = false;
    static char ip[16] = "";
    static int rssi = 0;

    // WiFi details only once per second
    if (millis() - last_wifi_check > 1000) {
        last_wifi_check = millis();

        bool connected = WiFi.status() == WL_CONNECTED;

        if (connected != wifi_connected) {
            if (connected) {
                Serial.printf("[WiFi] Connected, IP %s, access point %s, channel %d, %d dBm\n",
                              WiFi.localIP().toString().c_str(), WiFi.BSSIDstr().c_str(),
                              (int)WiFi.channel(), (int)WiFi.RSSI());
            } else {
                Serial.println("[WiFi] Connection lost");
            }
        }

        wifi_connected = connected;
        rssi = connected ? WiFi.RSSI() : 0;
        snprintf(ip, sizeof(ip), "%s", connected ? WiFi.localIP().toString().c_str() : "");
    }

    Face face;

    if (recording && !flushing) {
        face = Face::Listening;
    } else if ((int32_t)(busy_until_ms - millis()) > 0) {
        face = Face::Busy;
    } else if (server_state == ServerState::Speaking || is_playing()) {
        face = Face::Speaking;
    } else if (server_state == ServerState::Processing || flushing) {
        face = Face::Thinking;
    } else {
        face = Face::Idle;
    }

    display_status_lock();
    UiStatus &s = ui_status();
    s.wifi_connected = wifi_connected;
    s.rssi = rssi;
    memcpy(s.ip, ip, sizeof(s.ip));
    s.face = face;
    s.latched = latched;
    display_status_unlock();

#ifdef PIN_LED
    digitalWrite(PIN_LED, recording && !flushing ? LOW : HIGH);    // LED on while listening
#endif
}

// ------------------------------------------------------------------
// Setup / loop
// ------------------------------------------------------------------

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("\nRobofriend push-to-talk (" BOARD_NAME ")");

    pinMode(PTT_PIN, PTT_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);

#if PTT_PIN_EXT >= 0
    pinMode(PTT_PIN_EXT, INPUT_PULLUP);      // external button to GND
#endif

#ifdef PIN_LED
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);             // off
#endif

    display_begin();                         // status screen from now on

    // ---- audio ----
#ifdef PIN_CODEC_POWER
    pinMode(PIN_CODEC_POWER, OUTPUT);        // VoCat v1.2: codec power rail
    digitalWrite(PIN_CODEC_POWER, HIGH);
    delay(50);
#endif

    // Room for MIC_BUFFER_MS of audio while the network is slow.
    mic_buffer = xStreamBufferCreate(AUDIO_SAMPLE_RATE / 1000 * MIC_BUFFER_MS * 2, 1);

    if (mic_buffer == nullptr) {
        mic_buffer = xStreamBufferCreate(MIC_FRAME_BYTES * 4, 1);
    }

    speaker_buffer = xStreamBufferCreate(SPEAKER_BUFFER_BYTES, 1);

    i2s_setup();                             // MCLK must run before codec setup
    delay(50);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000);

#if HAS_TOUCH
    touch_begin();
#endif

    // Right after power-on a codec may not answer yet: try a few times.
    bool dac_ok = false;
    bool adc_ok = false;

    for (int attempt = 1; attempt <= 5 && !(dac_ok && adc_ok); attempt++) {

        if (attempt > 1) {
            Serial.printf("[CODEC] Setup failed, attempt %d\n", attempt);
            delay(100);
        }

        dac_ok = dac_ok || es8311_init(SPEAKER_VOLUME);
        adc_ok = adc_ok || es7210_init(MIC_GAIN_DB);
    }

    display_status_lock();
    ui_status().dac_ok = dac_ok;
    ui_status().adc_ok = adc_ok;
    display_status_unlock();

    Serial.printf("[CODEC] ES8311 (speaker): %s, ES7210 (mic): %s\n", dac_ok ? "OK" : "FAILED", adc_ok ? "OK" : "FAILED");

    pinMode(PIN_POWER_AMP, OUTPUT);
    digitalWrite(PIN_POWER_AMP, HIGH);

    xTaskCreatePinnedToCore(mic_task, "mic", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(speaker_task, "speaker", 4096, nullptr, 5, nullptr, 0);

    // ---- WiFi ----
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(DEVICE_NAME);
    WiFi.setSleep(false);                    // lower latency, steadier streaming
    WiFi.setAutoReconnect(true);

    // Several access points with the same name: look at all channels and
    // take the strongest one (the default is the first one found).
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);

    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
        delay(250);
        Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("\n[WiFi] Connected, IP %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\n[WiFi] Not connected yet, retrying in the background");
    }

    // ---- WebSocket (reconnects automatically) ----
    ws.begin(SERVER_HOST, SERVER_PORT, "/");
    ws.onEvent(on_ws_event);
    ws.setReconnectInterval(1000);
    ws.enableHeartbeat(10000, 4000, 2);      // a dead connection is noticed after about 20 s
}

void loop()
{
    static bool was_pressed = false;

    ws.loop();

    // ---- hardware button: hold to talk ----
    bool pressed = button_pressed();

    if (pressed && !was_pressed && !recording) {
        try_start_recording();
    }

    if (!pressed && was_pressed && !latched) {
        release_recording();
    }

    was_pressed = pressed;

    // ---- BOOT button: next screen (eyes, camera, map) ----
    if (screen_button_clicked()) {
        next_screen();
    }

    // the picture is on the screen: ask for the next one
    if (display_frame_done()) {
        send_view_ack();
    }

    // ---- touch screen (VoCat): hold or tap in the middle ----
#if HAS_TOUCH
    handle_touch();
#endif

    if (recording) {

        if (!send_mic_audio(flushing)) {
            drop_connection();
        } else if (flushing) {
            if (xStreamBufferIsEmpty(mic_buffer) || millis() - flush_start_ms >= FLUSH_MAX_MS) {
                finish_recording();
            }
        } else if (release_ms && millis() - release_ms >= PTT_RELEASE_TAIL_MS) {
            stop_recording();
        } else if (millis() - recording_start_ms >= MAX_RECORDING_MS) {
            Serial.println("[PTT] Maximum recording length reached");
            stop_recording();
        }
    }

    update_ui();

    delay(1);
}
