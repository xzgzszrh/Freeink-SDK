#pragma once
#include <Arduino.h>
inline void vTaskDelay(unsigned ticks) { fakeNow += ticks; }
