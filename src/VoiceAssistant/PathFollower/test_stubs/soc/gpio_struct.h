#pragma once
#include <cstdint>
struct GPIOdev { uint32_t in; struct { uint32_t val; } in1; };
extern GPIOdev GPIO;
