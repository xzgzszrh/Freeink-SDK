#pragma once
#include <esp_err.h>

#include <cstdint>
using gpio_num_t = int;
enum {
  GPIO_NUM_0 = 0,
  GPIO_NUM_1,
  GPIO_NUM_2,
  GPIO_NUM_3,
  GPIO_NUM_4,
  GPIO_NUM_5,
  GPIO_NUM_6,
  GPIO_NUM_7,
  GPIO_NUM_8,
  GPIO_NUM_9,
  GPIO_NUM_10,
  GPIO_NUM_11,
  GPIO_NUM_12,
  GPIO_NUM_13,
  GPIO_NUM_14,
  GPIO_NUM_15,
  GPIO_NUM_16,
  GPIO_NUM_17,
  GPIO_NUM_18,
  GPIO_NUM_19,
  GPIO_NUM_20,
  GPIO_NUM_21,
  GPIO_NUM_22,
  GPIO_NUM_23,
  GPIO_NUM_24,
  GPIO_NUM_25,
  GPIO_NUM_35 = 35,
  GPIO_NUM_37 = 37,
  GPIO_NUM_40 = 40
};
constexpr int GPIO_MODE_INPUT_OUTPUT_OD = 0, GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2;
constexpr int GPIO_PULLUP_ENABLE = 1, GPIO_PULLDOWN_DISABLE = 0, GPIO_INTR_DISABLE = 0, GPIO_INTR_NEGEDGE = 1;
constexpr int ESP_INTR_FLAG_EDGE = 1;
struct gpio_config_t {
  uint64_t pin_bit_mask;
  int mode, pull_up_en, pull_down_en, intr_type;
};
inline void gpio_hold_dis(int) {}
inline void gpio_hold_en(int) {}
inline void gpio_config(const gpio_config_t*) {}
inline void gpio_set_level(int, int) {}
inline int gpio_get_level(int) { return 1; }
inline void gpio_reset_pin(int) {}
inline void gpio_set_direction(int, int) {}
inline int gpio_install_isr_service(int) { return ESP_OK; }
inline void gpio_isr_handler_add(int, void (*)(void*), void*) {}
