#pragma once
#include <Arduino.h>
enum HTTPMethod { HTTP_GET, HTTP_POST };
#define CONTENT_LENGTH_UNKNOWN ((size_t)-1)
struct WebServer {
  typedef std::function<void(void)> THandlerFunction;
  WebServer(int port=80){}
  void on(const char*, THandlerFunction); void on(const char*, HTTPMethod, THandlerFunction); void onNotFound(THandlerFunction);
  void begin(); void handleClient();
  String arg(const char* n); bool hasArg(const char* n);
  void send(int, const char*, const String&); void send_P(int, const char*, const char*);
  void sendContent(const String&); void setContentLength(size_t); void sendHeader(const char*, const char*, bool=false);
  std::string out; std::map<std::string,std::string> args;
};
