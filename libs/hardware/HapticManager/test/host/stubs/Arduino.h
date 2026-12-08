#pragma once
#include <CutoffHardware.h>

#include <cassert>

#include "../../../../InputManager/test/host/metalio_stubs/Arduino.h"
inline void (*writeHook)() = nullptr;
inline bool pwmAttached = false, failAttach = false, failWrite = false;
inline unsigned pwmWrites = 0;
inline uint8_t pwmPin = 0;
inline uint32_t pwmDuty = 0, pwmFrequency = 0;
inline bool ledcAttach(uint8_t pin, uint32_t hz, uint8_t bits) {
  if (failAttach || bits != 8) return false;
  pwmAttached = true;
  pwmPin = pin;
  pwmFrequency = hz;
  pwmDuty = 0;
  GPIO.func_out_sel_cfg[pin].val = kPwmRoute;
  return true;
}
inline bool ledcWrite(uint8_t pin, uint32_t duty) {
  assert(!inHardIsr);
  ++pwmWrites;
  if (writeHook) writeHook();
  if (!pwmAttached || failWrite || pin != pwmPin) return false;
  pwmDuty = duty;
  return true;
}
inline bool ledcDetach(uint8_t pin) {
  pwmAttached = false;
  GPIO.func_out_sel_cfg[pin].val = SIG_GPIO_OUT_IDX;
  return true;
}
inline uint32_t motorDuty() {
  return GPIO.func_out_sel_cfg[pwmPin].val == kPwmRoute ? pwmDuty : (gpioLevels[pwmPin] ? 255 : 0);
}
