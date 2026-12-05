// Screen of the box, drawn by its own task:
//   - status screen while WiFi / server are not connected (or on errors)
//   - animated robot eyes once connected, following the assistant state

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
