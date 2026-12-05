#pragma once
#include <Arduino.h>
struct File { operator bool() const; size_t write(const uint8_t*,size_t); size_t size(); size_t read(uint8_t*,size_t); void close(); };
struct FSX { bool begin(bool); File open(const char*,const char*); bool remove(const char*); };
extern FSX LittleFS;
