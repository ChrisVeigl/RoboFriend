#pragma once
#include <Arduino.h>
enum class DNSReplyCode { NoError };
struct DNSServer { void start(int, const char*, IPAddress); void processNextRequest(); void setErrorReplyCode(DNSReplyCode); };
