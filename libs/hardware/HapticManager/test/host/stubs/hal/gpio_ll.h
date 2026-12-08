#pragma once
#include <Arduino.h>
#include <CutoffHardware.h>
inline void gpio_ll_set_level(FakeGpio*, uint32_t pin, uint32_t level) { gpioLevels[pin] = level; }
