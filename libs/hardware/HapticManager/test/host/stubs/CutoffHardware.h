#pragma once
#include <cstdint>

constexpr uint32_t SIG_GPIO_OUT_IDX = 256;
constexpr uint32_t kPwmRoute = 73;
struct FakeRoute {
  uint32_t val = SIG_GPIO_OUT_IDX;
};
struct FakeGpio {
  FakeRoute func_out_sel_cfg[64];
};
inline FakeGpio GPIO;
inline void (*hardwareAdvance)() = nullptr;
inline bool inHardIsr = false;
inline bool hardInterruptsEnabled = true;
inline bool failHardInit = false, failHardRegister = false, failHardEnable = false;
inline unsigned hardInitCalls = 0;
inline void (*hardIsr)(void*) = nullptr;
inline void* hardIsrArg = nullptr;
struct FakeTimerHardware {
  bool running = false, alarm = false;
  uint32_t status = 0;
  uint64_t alarmValue = 0;
  int64_t startedAt = 0;
};
inline FakeTimerHardware hardTimer;
