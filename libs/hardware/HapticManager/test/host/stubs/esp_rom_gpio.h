#pragma once
#include <CutoffHardware.h>
inline void esp_rom_gpio_connect_out_signal(unsigned pin, unsigned signal, bool, bool) {
  GPIO.func_out_sel_cfg[pin].val = signal;
}
