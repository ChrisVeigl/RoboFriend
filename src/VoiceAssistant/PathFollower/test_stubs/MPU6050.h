#pragma once
#include <Arduino.h>
struct I2Cdev { static int8_t readBytes(uint8_t devAddr, uint8_t regAddr, uint8_t length, uint8_t* data, uint16_t timeout = 1000); };
#define MPU6050_GYRO_FS_500 1
#define MPU6050_ACCEL_FS_2 0
#define MPU6050_DLPF_BW_42 3
struct MPU6050 { MPU6050(uint8_t a=0x68); void initialize(); bool testConnection(); void getMotion6(int16_t*,int16_t*,int16_t*,int16_t*,int16_t*,int16_t*); void setFullScaleGyroRange(int); void setFullScaleAccelRange(int); void setDLPFMode(int); };
