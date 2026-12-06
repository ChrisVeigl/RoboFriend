#pragma once
// Stub of links2004/WebSockets for the host tests: records what the firmware sends and lets the test
// deliver events through the registered callback.
#include <Arduino.h>
#include <functional>
#include <string>
#include <vector>
enum WStype_t { WStype_ERROR, WStype_DISCONNECTED, WStype_CONNECTED, WStype_TEXT, WStype_BIN,
                WStype_FRAGMENT_TEXT_START, WStype_FRAGMENT_BIN_START, WStype_FRAGMENT, WStype_FRAGMENT_FIN,
                WStype_PING, WStype_PONG };
struct WebSocketsClient {
  typedef std::function<void(WStype_t, uint8_t*, size_t)> Ev;
  Ev cb; std::string host; int port = 0; int loops = 0;
  std::vector<std::string> txt; std::vector<std::string> bin;
  void begin(const char* h, int p, const char* = "/") { host = h; port = p; }
  void onEvent(Ev e) { cb = e; }
  void setReconnectInterval(unsigned long) {}
  void enableHeartbeat(uint32_t, uint32_t, uint8_t) {}
  void loop() { loops++; }
  bool sendTXT(const char* p, size_t n = 0) { txt.emplace_back(p, n ? n : strlen(p)); return true; }
  bool sendBIN(const uint8_t* p, size_t n) { bin.emplace_back((const char*)p, n); return true; }
  // test side
  void text(const std::string& s) { std::string c = s; cb(WStype_TEXT, (uint8_t*)c.data(), c.size()); }
  void binary(const std::string& s) { std::string c = s; cb(WStype_BIN, (uint8_t*)c.data(), c.size()); }
  void connect() { cb(WStype_CONNECTED, nullptr, 0); }
  void disconnect() { cb(WStype_DISCONNECTED, nullptr, 0); }
  void clear() { txt.clear(); bin.clear(); }
};
