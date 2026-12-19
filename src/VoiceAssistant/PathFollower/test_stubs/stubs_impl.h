#pragma once
// Shared stub implementations for the host tests (the real hardware/WiFi libraries are not available on a PC).
#include <ArduinoOTA.h>
// ---- stubs ----
static unsigned long fakeNow = 1000;
static bool g_delayAdvances = false;          // true: delay() moves the fake clock (for code that waits in a loop)
unsigned long millis(){ return fakeNow; } unsigned long micros(){ return fakeNow*1000; } void delay(unsigned long ms){ if (g_delayAdvances) fakeNow += ms; }
void delayMicroseconds(unsigned int){}
long random(long n){ return rand() % n; }
uint32_t esp_random(){ return (uint32_t)rand() * 2654435761u; }
void pinMode(uint8_t,uint8_t){} void digitalWrite(uint8_t,uint8_t){} int digitalRead(uint8_t){ return HIGH; } int digitalPinToInterrupt(int p){return p;}
void attachInterruptArg(uint8_t, void(*)(void*), void*, int){} void attachInterrupt(uint8_t, void(*)(), int){} void detachInterrupt(uint8_t){}
void ledcSetup(int,int,int){} void ledcAttachPin(int,int){} void ledcWrite(int,uint32_t){}
void xTaskCreatePinnedToCore(void(*)(void*), const char*, int, void*, int, void*, int){} void vTaskDelay(int){}
unsigned uxTaskGetStackHighWaterMark(TaskHandle_t){ return 4096; }
template<class T> void SerialClass::print(T){}
void SerialClass::println(){}
template<class T> void SerialClass::println(T){}
void SerialClass::begin(int){} int SerialClass::available(){return 0;} int SerialClass::peek(){return 0;} int SerialClass::read(){return 0;}
SerialClass Serial; std::string g_serialOut; int g_serialFree = 4096;
int SerialClass::availableForWrite(){ return g_serialFree; }
size_t SerialClass::write(const uint8_t* b, size_t n){ g_serialOut.append((const char*)b, n); return n; }
ArduinoOTAClass ArduinoOTA; TwoWire Wire, Wire1; FSX LittleFS; GPIOdev GPIO; EspClass ESP; WiFiClass WiFi; int g_wifiStatus = 3; int g_restarts = 0;
void EspClass::restart(){ g_restarts++; }
void TwoWire::begin(int,int){} bool TwoWire::begin(int,int,uint32_t){return true;} void TwoWire::setClock(uint32_t){} void TwoWire::beginTransmission(int){} uint8_t TwoWire::endTransmission(){return 2;}
size_t File::write(const uint8_t* b, size_t n){ if(!d||!wr||LittleFS.failWrites) return 0; d->append((const char*)b, n); return n; }
size_t File::size(){ return d ? d->size() : 0; }
size_t File::read(uint8_t* b, size_t n){ if(!d) return 0; size_t m = d->size()-pos; if(m>n) m=n; memcpy(b, d->data()+pos, m); pos+=m; return m; }
void File::close(){ d=nullptr; }
bool FSX::begin(bool){return true;}
File FSX::open(const char* fn, const char* mode){ File f; if(mode[0]=='w'){ files[fn].clear(); f.d=&files[fn]; f.wr=true; } else { auto it=files.find(fn); if(it!=files.end()) f.d=&it->second; } return f; }
bool FSX::remove(const char* fn){ return files.erase(fn)>0; }
bool FSX::rename(const char* a, const char* b){ auto it=files.find(a); if(it==files.end()) return false; files[b]=it->second; files.erase(a); return true; }
bool FSX::exists(const char* fn){ return files.count(fn)>0; }
bool SparkFun_VL53L5CX::begin(uint8_t, TwoWire&){return false;} bool SparkFun_VL53L5CX::setAddress(uint8_t){return true;} bool SparkFun_VL53L5CX::setRangingMode(SF_VL53L5CX_RANGING_MODE){return true;} void SparkFun_VL53L5CX::setResolution(int){} void SparkFun_VL53L5CX::setRangingFrequency(int){} void SparkFun_VL53L5CX::startRanging(){} bool SparkFun_VL53L5CX::isDataReady(){return false;} bool SparkFun_VL53L5CX::getRangingData(VL53L5CX_ResultsData*){return false;}
int8_t I2Cdev::readBytes(uint8_t, uint8_t, uint8_t, uint8_t*, uint16_t){ return -1; }   // no IMU on the PC
MPU6050::MPU6050(uint8_t){} void MPU6050::initialize(){} bool MPU6050::testConnection(){return false;} void MPU6050::getMotion6(int16_t*,int16_t*,int16_t*,int16_t*,int16_t*,int16_t*){} void MPU6050::setFullScaleGyroRange(int){} void MPU6050::setFullScaleAccelRange(int){} void MPU6050::setDLPFMode(int){}
void WiFiClass::mode(WiFiMode_t){} void WiFiClass::begin(const char*, const char*){} int WiFiClass::status(){return g_wifiStatus;} bool WiFiClass::softAP(const char*, const char*){return true;}
bool WiFiClass::softAPConfig(IPAddress, IPAddress, IPAddress){return true;} IPAddress WiFiClass::softAPIP(){return IPAddress(192,168,4,1);} IPAddress WiFiClass::localIP(){return IPAddress(10,0,0,5);}
int WiFiClass::RSSI(){return -60;} bool WiFiClass::setHostname(const char*){return true;} void WiFiClass::setAutoReconnect(bool){} void WiFiClass::setSleep(bool){} String WiFiClass::SSID(){return String("x");}

