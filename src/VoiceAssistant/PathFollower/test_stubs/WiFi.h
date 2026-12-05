#pragma once
#include <Arduino.h>
enum WiFiMode_t { WIFI_OFF, WIFI_STA, WIFI_AP, WIFI_AP_STA };
#define WL_CONNECTED 3
struct WiFiClass { void mode(WiFiMode_t); void begin(const char*, const char*); int status(); bool softAP(const char*, const char* = nullptr); bool softAPConfig(IPAddress, IPAddress, IPAddress); IPAddress softAPIP(); IPAddress localIP(); int RSSI(); bool setHostname(const char*); void setAutoReconnect(bool); void setSleep(bool); String SSID(); };
extern WiFiClass WiFi;
