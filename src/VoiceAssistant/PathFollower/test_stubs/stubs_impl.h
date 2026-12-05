#pragma once
// Shared stub implementations for the host tests (the real hardware/WiFi libraries are not available on a PC).
// ---- stubs ----
static unsigned long fakeNow = 1000;
unsigned long millis(){ return fakeNow; } unsigned long micros(){ return fakeNow*1000; } void delay(unsigned long){}
long random(long n){ return rand() % n; }
void pinMode(uint8_t,uint8_t){} void digitalWrite(uint8_t,uint8_t){} int digitalPinToInterrupt(int p){return p;}
void attachInterruptArg(uint8_t, void(*)(void*), void*, int){}
void ledcSetup(int,int,int){} void ledcAttachPin(int,int){} void ledcWrite(int,uint32_t){}
void xTaskCreatePinnedToCore(void(*)(void*), const char*, int, void*, int, void*, int){} void vTaskDelay(int){}
template<class T> void SerialClass::print(T){}
void SerialClass::println(){}
template<class T> void SerialClass::println(T){}
void SerialClass::begin(int){} int SerialClass::available(){return 0;} int SerialClass::peek(){return 0;} int SerialClass::read(){return 0;}
SerialClass Serial; SerialClass Serial1; std::string g_uartOut; int g_uartFree = 4096;
void SerialClass::begin(unsigned long, uint32_t, int, int){}
int SerialClass::availableForWrite(){ return g_uartFree; }
size_t SerialClass::write(const uint8_t* b, size_t n){ g_uartOut.append((const char*)b, n); return n; }
TwoWire Wire; FSX LittleFS; GPIOdev GPIO; EspClass ESP; WiFiClass WiFi; MDNSResponder MDNS;
void EspClass::restart(){}
void TwoWire::begin(int,int){} void TwoWire::setClock(uint32_t){}
File::operator bool() const {return false;} size_t File::write(const uint8_t*,size_t){return 0;} size_t File::size(){return 0;} size_t File::read(uint8_t*,size_t){return 0;} void File::close(){}
bool FSX::begin(bool){return true;} File FSX::open(const char*,const char*){return File();} bool FSX::remove(const char*){return true;}
bool SparkFun_VL53L5CX::begin(){return false;} void SparkFun_VL53L5CX::setResolution(int){} void SparkFun_VL53L5CX::setRangingFrequency(int){} void SparkFun_VL53L5CX::startRanging(){} bool SparkFun_VL53L5CX::isDataReady(){return false;} bool SparkFun_VL53L5CX::getRangingData(VL53L5CX_ResultsData*){return false;}
MPU6050::MPU6050(uint8_t){} void MPU6050::initialize(){} bool MPU6050::testConnection(){return false;} void MPU6050::getMotion6(int16_t*,int16_t*,int16_t*,int16_t*,int16_t*,int16_t*){} void MPU6050::setFullScaleGyroRange(int){} void MPU6050::setFullScaleAccelRange(int){} void MPU6050::setDLPFMode(int){}
void WiFiClass::mode(WiFiMode_t){} void WiFiClass::begin(const char*, const char*){} int WiFiClass::status(){return 0;} bool WiFiClass::softAP(const char*, const char*){return true;}
bool WiFiClass::softAPConfig(IPAddress, IPAddress, IPAddress){return true;} IPAddress WiFiClass::softAPIP(){return IPAddress(192,168,4,1);} IPAddress WiFiClass::localIP(){return IPAddress(10,0,0,5);}
int WiFiClass::RSSI(){return -60;} bool WiFiClass::setHostname(const char*){return true;} void WiFiClass::setAutoReconnect(bool){} void WiFiClass::setSleep(bool){} String WiFiClass::SSID(){return String("x");}
void DNSServer::start(int, const char*, IPAddress){} void DNSServer::processNextRequest(){} void DNSServer::setErrorReplyCode(DNSReplyCode){}
bool MDNSResponder::begin(const char*){return true;} void MDNSResponder::addService(const char*, const char*, int){}
void WebServer::on(const char*, THandlerFunction){} void WebServer::on(const char*, HTTPMethod, THandlerFunction){} void WebServer::onNotFound(THandlerFunction){}
void WebServer::begin(){} void WebServer::handleClient(){}
String WebServer::arg(const char* n){ auto it=args.find(n); return String(it==args.end()?"":it->second.c_str()); }
bool WebServer::hasArg(const char* n){ return args.count(n)>0; }
void WebServer::send(int, const char*, const String& c){ out += c.s; } void WebServer::send_P(int, const char*, const char* c){ out += c; }
void WebServer::sendContent(const String& c){ out += c.s; } void WebServer::setContentLength(size_t){} void WebServer::sendHeader(const char*, const char*, bool){}

