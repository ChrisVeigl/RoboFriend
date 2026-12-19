#pragma once
#include <Arduino.h>
#include <Wire.h>
struct VL53L5CX_ResultsData { int16_t distance_mm[64]; uint8_t target_status[64]; };
enum class SF_VL53L5CX_RANGING_MODE { CONTINUOUS = 1, AUTONOMOUS = 3 };
struct SparkFun_VL53L5CX { bool setRangingMode(SF_VL53L5CX_RANGING_MODE); bool begin(uint8_t addr = 0x29, TwoWire& w = Wire); bool setAddress(uint8_t); void setResolution(int); void setRangingFrequency(int); void startRanging(); bool isDataReady(); bool getRangingData(VL53L5CX_ResultsData*); };
