#pragma once
#include <Arduino.h>
struct MDNSResponder { bool begin(const char*); void addService(const char*, const char*, int); };
extern MDNSResponder MDNS;
