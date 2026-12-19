#pragma once
#include <Arduino.h>
struct TwoWire { void begin(int,int); bool begin(int,int,uint32_t); void setClock(uint32_t); void beginTransmission(int); uint8_t endTransmission(); };
extern TwoWire Wire, Wire1;
