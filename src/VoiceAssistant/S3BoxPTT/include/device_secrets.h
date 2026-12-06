// WiFi and hub settings: the shared ../common/robofriend_secrets.h (also used by the PathFollower robot),
// or the older include/secrets.h of this project.

#pragma once

#if __has_include("robofriend_secrets.h")
#include "robofriend_secrets.h"
#elif __has_include("secrets.h")
#include "secrets.h"
#else
#error "WiFi settings missing: copy ../common/robofriend_secrets.h.example to ../common/robofriend_secrets.h and fill it in."
#endif

#ifndef DEVICE_NAME
#define DEVICE_NAME "esp32-s3-box"
#endif
