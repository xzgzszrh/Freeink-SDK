#pragma once
#include <cstdint>
using gpio_num_t=int;
enum gpio_mode_t { GPIO_MODE_INPUT = 1 };
enum gpio_pullup_t { GPIO_PULLUP_DISABLE = 0 };
enum gpio_pulldown_t { GPIO_PULLDOWN_ENABLE = 1 };
enum gpio_int_type_t { GPIO_INTR_DISABLE = 0 };
struct gpio_config_t {
  uint64_t pin_bit_mask;
  gpio_mode_t mode;
  gpio_pullup_t pull_up_en;
  gpio_pulldown_t pull_down_en;
  gpio_int_type_t intr_type;
};
inline int gpio_config(const gpio_config_t*) { return 0; }
inline void gpio_hold_dis(int) {}
inline void gpio_hold_en(int) {}
