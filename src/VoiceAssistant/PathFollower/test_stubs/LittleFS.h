#pragma once
#include <Arduino.h>
#include <map>
#include <string>
// In-memory file system for the host tests
struct File {
  std::string* d = nullptr; size_t pos = 0; bool wr = false;
  operator bool() const { return d != nullptr; }
  size_t write(const uint8_t*, size_t); size_t size(); size_t read(uint8_t*, size_t); void close();
};
struct FSX {
  std::map<std::string, std::string> files; bool failWrites = false;
  bool begin(bool); File open(const char*, const char*); bool remove(const char*); bool rename(const char*, const char*);
  bool exists(const char*);
};
extern FSX LittleFS;
