#pragma once
#include <CutoffHardware.h>
#include <esp_timer.h>

#include <cassert>

constexpr int TIMER_GROUP_0 = 0, TIMER_1 = 1;
constexpr int TIMER_ALARM_DIS = 0, TIMER_PAUSE = 0, TIMER_INTR_LEVEL = 0;
constexpr int TIMER_COUNT_UP = 1, TIMER_AUTORELOAD_DIS = 0, TIMER_SRC_CLK_XTAL = 1;
constexpr int ESP_INTR_FLAG_IRAM = 0x400, ESP_INTR_FLAG_LEVEL3 = 8;
using timer_isr_handle_t = void*;
struct timer_config_t {
  int alarm_en, counter_en, intr_type, counter_dir, auto_reload, clk_src;
  uint32_t divider;
};
inline void serviceHardware() {
  if (hardTimer.running && hardTimer.alarm &&
      esp_timer_get_time() >= hardTimer.startedAt + int64_t(hardTimer.alarmValue)) {
    hardTimer.alarm = false;
    hardTimer.status = 2;
  }
  if (hardTimer.status && hardInterruptsEnabled && hardIsr) {
    inHardIsr = true;
    hardIsr(hardIsrArg);
    inHardIsr = false;
  }
}
inline int timer_init(int group, int timer, const timer_config_t* config) {
  assert(group == 0 && timer == 1 && config->divider == 40 && config->clk_src == TIMER_SRC_CLK_XTAL);
  ++hardInitCalls;
  hardwareAdvance = serviceHardware;
  return failHardInit ? -1 : ESP_OK;
}
inline int timer_isr_register(int, int, void (*callback)(void*), void* arg, int flags, timer_isr_handle_t* handle) {
  assert(flags == (ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3));
  if (failHardRegister) return -1;
  hardIsr = callback;
  hardIsrArg = arg;
  *handle = &hardTimer;
  return ESP_OK;
}
inline int timer_enable_intr(int, int) { return failHardEnable ? -1 : ESP_OK; }
inline int timer_deinit(int, int) {
  hardTimer = {};
  return ESP_OK;
}
inline int esp_intr_free(void*) {
  hardIsr = nullptr;
  return ESP_OK;
}
inline void advanceHardware(unsigned ms) {
  fakeNow += ms;
  serviceHardware();
}
