#pragma once
#include "../../../../../InputManager/test/host/metalio_stubs/freertos/FreeRTOS.h"
using TickType_t = unsigned;
using BaseType_t = int;
constexpr int pdFALSE = 0;
#define portYIELD_FROM_ISR() ((void)0)
