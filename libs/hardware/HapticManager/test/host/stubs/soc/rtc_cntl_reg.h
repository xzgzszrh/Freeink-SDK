#pragma once
#include <cstdint>

// Host register storage; only the distinct masks used for USB PHY routing matter here.
inline uint32_t RTC_CNTL_USB_CONF_REG = 0;
constexpr uint32_t RTC_CNTL_SW_HW_USB_PHY_SEL = 1u << 0;
constexpr uint32_t RTC_CNTL_SW_USB_PHY_SEL = 1u << 1;
constexpr uint32_t RTC_CNTL_USB_PAD_ENABLE = 1u << 2;

inline uint32_t REG_READ(const uint32_t& reg) { return reg; }
inline void CLEAR_PERI_REG_MASK(uint32_t& reg, uint32_t mask) { reg &= ~mask; }
inline void SET_PERI_REG_MASK(uint32_t& reg, uint32_t mask) { reg |= mask; }
