#pragma once
#include <Arduino.h>
struct VL53L5CX_ResultsData { int16_t distance_mm[64]; uint8_t target_status[64]; };
struct SparkFun_VL53L5CX { bool begin(); void setResolution(int); void setRangingFrequency(int); void startRanging(); bool isDataReady(); bool getRangingData(VL53L5CX_ResultsData*); };
