#pragma once
#include <Arduino.h>
// Firmware update over WiFi: never started in the host tests (OTA_PASSWORD is empty there).
typedef int ota_error_t;
struct ArduinoOTAClass {
  void setHostname(const char*) {} void setPassword(const char*) {}
  void onStart(std::function<void()>) {} void onEnd(std::function<void()>) {}
  void onProgress(std::function<void(unsigned int, unsigned int)>) {} void onError(std::function<void(ota_error_t)>) {}
  void begin() {} void handle() {}
};
extern ArduinoOTAClass ArduinoOTA;
