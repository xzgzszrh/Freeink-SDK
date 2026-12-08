#pragma once
#include <cstdint>

inline uint32_t USB_SERIAL_JTAG_CONF0_REG = 0;
constexpr uint32_t USB_SERIAL_JTAG_PHY_SEL = 1u << 0;
constexpr uint32_t USB_SERIAL_JTAG_USB_PAD_ENABLE = 1u << 1;
