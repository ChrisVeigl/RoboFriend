// Screen of the box, drawn by its own task:
//   - status screen while WiFi / server are not connected (or on errors)
//   - once connected, one of three screens (BOOT button switches):
//       Eyes    animated robot eyes, following the assistant state and mood
//       Camera  the robot's live camera  } JPEG pictures sent by the
//       Map     the map around the robot } assistant (box_view.py)

#pragma once

#include <Arduino.h>

enum class Face : uint8_t {
    Idle,           // waiting: grumpy look, blinks, glances around
    Listening,      // button held: wide open, pulse with the voice
    Thinking,       // assistant processing: squint, look up, wander
    Speaking,       // reply playing: move with the speech
    Busy,           // request rejected: angry red shake
};

// Robot mood, sent by the assistant ("mood" message). Shown by the eyes:
//   Grumpy  cyan, inner upper lids pulled down
//   Neutral light blue, plain open eyes
//   Happy   light blue, raised cheeks and smile arcs beside the eyes
enum class Mood : uint8_t {
    Grumpy,
    Neutral,
    Happy,
};

enum class Screen : uint8_t {
    Eyes,
    Camera,
    Map,
};

struct UiStatus {
    // WiFi
    bool wifi_connected = false;
    char ip[16] = "";
    int rssi = 0;

    // Assistant server
    bool server_connected = false;
    uint16_t server_attempts = 0;          // failed connection attempts
    char server_error[64] = "";            // last error from the server

    // Audio hardware
    bool dac_ok = true;
    bool adc_ok = true;

    // Robot face
    Face face = Face::Idle;
    Mood mood = Mood::Neutral;
    bool latched = false;                  // tap-started recording (tap again to send)

    // Screen shown while connected, and why the assistant has no picture
    // for it ("" = pictures are coming)
    Screen screen = Screen::Eyes;
    uint32_t screen_since = 0;             // millis() of the last switch
    char view_info[48] = "";
};

void display_begin();                      // init LCD, start display task

// Thread-safe update of the shared status:
//   display_status_lock(); ui_status().xxx = ...; display_status_unlock();
UiStatus &ui_status();
void display_status_lock();
void display_status_unlock();

// Audio levels 0 ... 1, set by the audio tasks (lock-free)
extern volatile float ui_mic_level;
extern volatile float ui_speaker_level;

// ------------------------------------------------------------------
// Pictures for the camera / map screen (called from loop() only)
// ------------------------------------------------------------------

// Size of the screen in pixels (after rotation); 0 x 0 without a display.
void display_size(int &w, int &h);

// Buffer for the next JPEG, or nullptr if the display still decodes the
// last one or len is too big. Fill it, then call display_frame_ready().
uint8_t *display_frame_buffer(size_t len);
void display_frame_ready(Screen screen, size_t len);

// True once after the display showed (or dropped) a picture: time to ask
// the assistant for the next one.
bool display_frame_done();

// Forget the picture (screen switched, connection lost).
void display_frame_clear();
