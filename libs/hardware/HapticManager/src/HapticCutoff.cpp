#include <BoardConfig.h>

#if FREEINK_CAP_HAPTIC && CONFIG_IDF_TARGET_ESP32S3
#include "HapticCutoff.h"

// The prebuilt S3 core has neither esp_timer ISR dispatch nor cache-safe
// GPTimer interrupts. Reserve TG0/T1 through the legacy driver so the interrupt
// can explicitly be IRAM-safe. Do not mix this backend with the GPTimer driver.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include <driver/timer.h>
#pragma GCC diagnostic pop
#include <esp_attr.h>
#include <esp_intr_alloc.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <hal/gpio_ll.h>
#include <hal/timer_ll.h>
#include <soc/gpio_sig_map.h>

namespace freeink::haptic_cutoff {
namespace {
constexpr auto kGroup = TIMER_GROUP_0;
constexpr auto kTimer = TIMER_1;
constexpr uint32_t kEvent = TIMER_LL_EVENT_ALARM(kTimer);
struct Cutoff {
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
  timer_isr_handle_t interrupt = nullptr;
  int64_t deadline = 0;
  uint32_t pwmRoute = 0;
  uint32_t generation = 0;
  uint32_t cutoffs = 0;
  uint32_t maxLateUs = 0;
  uint8_t pin = 0;
  uint8_t inactive = 0;
  bool configured = false;
  bool ready = false;
};
// Neither the ISR nor its context may depend on the flash/PSRAM cache.
DRAM_ATTR Cutoff gate;

void IRAM_ATTR disconnectLocked() {
  gpio_ll_set_level(&GPIO, gate.pin, gate.inactive);
  esp_rom_gpio_connect_out_signal(gate.pin, SIG_GPIO_OUT_IDX, false, false);
}

void IRAM_ATTR disarmLocked() {
  auto* hw = TIMER_LL_GET_HW(kGroup);
  timer_ll_enable_counter(hw, kTimer, false);
  timer_ll_enable_alarm(hw, kTimer, false);
  timer_ll_clear_intr_status(hw, kEvent);
  gate.deadline = 0;
}

void IRAM_ATTR deadlineIsr(void*) {
  portENTER_CRITICAL_ISR(&gate.mux);
  auto* hw = TIMER_LL_GET_HW(kGroup);
  // A stopped/replaced alarm can already be pending on this CPU. Only an
  // uncleared peripheral event belongs to the currently armed deadline.
  if (timer_ll_get_intr_status(hw) & kEvent) {
    disconnectLocked();
    const int64_t late = esp_timer_get_time() - gate.deadline;
    ++gate.cutoffs;
    const uint32_t bounded = late <= 0 ? 0 : (late > UINT32_MAX ? UINT32_MAX : uint32_t(late));
    if (bounded > gate.maxLateUs) gate.maxLateUs = bounded;
    disarmLocked();
  }
  portEXIT_CRITICAL_ISR(&gate.mux);
}
}  // namespace

bool begin(uint8_t pin, bool activeHigh) {
  // Called after LEDC attachment, with its initial inactive duty. Capture the
  // route once; subsequent OFF writes deliberately do not detach PWM ownership.
  portENTER_CRITICAL(&gate.mux);
  gate.pin = pin;
  gate.inactive = activeHigh ? 0 : 1;
  gate.pwmRoute = GPIO.func_out_sel_cfg[pin].val;
  gate.configured = true;
  disconnectLocked();
  portEXIT_CRITICAL(&gate.mux);
  if (gate.ready) return true;

  timer_config_t config{};
  config.alarm_en = TIMER_ALARM_DIS;
  config.counter_en = TIMER_PAUSE;
  config.intr_type = TIMER_INTR_LEVEL;
  config.counter_dir = TIMER_COUNT_UP;
  config.auto_reload = TIMER_AUTORELOAD_DIS;
  config.clk_src = TIMER_SRC_CLK_XTAL;
  config.divider = 40;  // S3's 40 MHz crystal: 1 us ticks, independent of APB DFS.
  if (timer_init(kGroup, kTimer, &config) != ESP_OK) return false;
  if (timer_isr_register(kGroup, kTimer, deadlineIsr, nullptr, ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3,
                         &gate.interrupt) != ESP_OK) {
    timer_deinit(kGroup, kTimer);
    return false;
  }
  if (timer_enable_intr(kGroup, kTimer) != ESP_OK) {
    esp_intr_free(gate.interrupt);
    gate.interrupt = nullptr;
    timer_deinit(kGroup, kTimer);
    return false;
  }
  gate.ready = true;
  return true;
}

uint32_t IRAM_ATTR prepare() {
  portENTER_CRITICAL(&gate.mux);
  if (gate.configured) disconnectLocked();
  if (gate.ready) disarmLocked();
  const uint32_t generation = ++gate.generation;
  portEXIT_CRITICAL(&gate.mux);
  return generation;
}

void IRAM_ATTR stop() { (void)prepare(); }

bool IRAM_ATTR start(int64_t deadlineUs, uint32_t generation) {
  portENTER_CRITICAL(&gate.mux);
  const int64_t remaining = deadlineUs - esp_timer_get_time();
  bool started = false;
  if (gate.ready && remaining > 0 && generation == gate.generation) {
    auto* hw = TIMER_LL_GET_HW(kGroup);
    disarmLocked();
    timer_ll_set_reload_value(hw, kTimer, 0);
    timer_ll_trigger_soft_reload(hw, kTimer);
    timer_ll_set_alarm_value(hw, kTimer, uint64_t(remaining));
    gate.deadline = deadlineUs;
    timer_ll_enable_alarm(hw, kTimer, true);
    timer_ll_enable_counter(hw, kTimer, true);
    // Arm before reconnecting PWM. All blocking LEDC work ran with the pad OFF.
    GPIO.func_out_sel_cfg[gate.pin].val = gate.pwmRoute;
    started = true;
  } else {
    if (gate.configured) disconnectLocked();
    if (gate.ready) disarmLocked();
  }
  portEXIT_CRITICAL(&gate.mux);
  return started;
}

void diagnostics(uint32_t& cutoffs, uint32_t& maxLateUs) {
  portENTER_CRITICAL(&gate.mux);
  cutoffs = gate.cutoffs;
  maxLateUs = gate.maxLateUs;
  portEXIT_CRITICAL(&gate.mux);
}
}  // namespace freeink::haptic_cutoff
#endif
