#pragma once
#include <CutoffHardware.h>
#include <esp_timer.h>
#define TIMER_LL_EVENT_ALARM(timer) (1u << (timer))
#define TIMER_LL_GET_HW(group) (&hardTimer)
inline void timer_ll_enable_counter(FakeTimerHardware* hw, unsigned, bool en) {
  hw->running = en;
  if (en) hw->startedAt = esp_timer_get_time();
}
inline void timer_ll_enable_alarm(FakeTimerHardware* hw, unsigned, bool en) { hw->alarm = en; }
inline void timer_ll_clear_intr_status(FakeTimerHardware* hw, uint32_t mask) { hw->status &= ~mask; }
inline uint32_t timer_ll_get_intr_status(FakeTimerHardware* hw) { return hw->status; }
inline void timer_ll_set_reload_value(FakeTimerHardware*, unsigned, uint64_t) {}
inline void timer_ll_trigger_soft_reload(FakeTimerHardware*, unsigned) {}
inline void timer_ll_set_alarm_value(FakeTimerHardware* hw, unsigned, uint64_t value) { hw->alarmValue = value; }
