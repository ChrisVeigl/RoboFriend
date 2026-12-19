#pragma once
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdarg>
#define PI 3.1415926535897932384626433832795
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
#define IRAM_ATTR
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 5
#define OUTPUT_OPEN_DRAIN 0x13
#define HIGH 1
#define LOW 0
#define CHANGE 3
#define FALLING 2
#define F(x) x
unsigned long millis(); unsigned long micros(); void delay(unsigned long); void delayMicroseconds(unsigned int); long random(long);
#include <algorithm>
using std::min; using std::max;                // the ESP32 core provides min/max as templates too
uint32_t esp_random();
void pinMode(uint8_t,uint8_t); void digitalWrite(uint8_t,uint8_t); int digitalRead(uint8_t); int digitalPinToInterrupt(int);
void attachInterruptArg(uint8_t, void(*)(void*), void*, int); void attachInterrupt(uint8_t, void(*)(), int); void detachInterrupt(uint8_t);
void ledcSetup(int,int,int); void ledcAttachPin(int,int); void ledcWrite(int,uint32_t);
struct portMUX_TYPE { int x; };
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
void xTaskCreatePinnedToCore(void(*)(void*), const char*, int, void*, int, void*, int);
void vTaskDelay(int);
typedef void* TaskHandle_t;
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t); inline TaskHandle_t xTaskGetCurrentTaskHandle(){ return nullptr; }
#define RTC_NOINIT_ATTR
struct SerialClass { void begin(int); int availableForWrite(); size_t write(const uint8_t*, size_t); template<class T> void print(T); void println(); template<class T> void println(T); int available(); int peek(); int read(); };
extern SerialClass Serial;
#include <string>
#include <functional>
#include <map>
struct String {
  std::string s;
  String(){} String(const char* c):s(c?c:""){}
  size_t length() const {return s.size();} const char* c_str() const {return s.c_str();}
  void reserve(size_t){}
  String& operator+=(const char* c){s+=c;return *this;} String& operator+=(char c){s+=c;return *this;} String& operator+=(const String& o){s+=o.s;return *this;}
  long toInt() const {return atol(s.c_str());} float toFloat() const {return (float)atof(s.c_str());}
  String& operator=(const char* c){s=c?c:"";return *this;}
};
#define PGM_P const char*
struct IPAddress { uint8_t a[4]; IPAddress(){} IPAddress(uint8_t a0,uint8_t a1,uint8_t a2,uint8_t a3){a[0]=a0;a[1]=a1;a[2]=a2;a[3]=a3;} String toString() const { char b[20]; snprintf(b,sizeof b,"%d.%d.%d.%d",a[0],a[1],a[2],a[3]); return String(b);} };
struct EspClass { void restart(); uint32_t getFreeHeap(){return 151000;} uint32_t getMaxAllocHeap(){return 98000;} uint32_t getMinFreeHeap(){return 140000;} };
extern EspClass ESP;
#define PROGMEM
