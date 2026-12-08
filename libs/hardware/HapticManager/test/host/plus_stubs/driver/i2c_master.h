#pragma once
#include <CutoffHardware.h>
#include <esp_err.h>

#include <cassert>
#include <cstddef>
#include <cstdint>
using i2c_master_bus_handle_t = void*;
using i2c_master_dev_handle_t = void*;
constexpr int I2C_ADDR_BIT_LEN_7 = 0;
struct i2c_device_config_t {
  int dev_addr_length = 0;
  uint8_t device_address = 0;
  uint32_t scl_speed_hz = 0;
};
inline uint8_t fakeTca[256]{};
inline unsigned outputWrites = 0, motorOnWrites = 0;
inline int failOutputWrites = 0;
inline bool failOff = false, applyFailedWrite = false;
inline void (*motorOnHook)() = nullptr;
inline int i2c_master_bus_add_device(i2c_master_bus_handle_t, const i2c_device_config_t* cfg,
                                     i2c_master_dev_handle_t* out) {
  *out = reinterpret_cast<void*>(uintptr_t(cfg->device_address));
  return ESP_OK;
}
inline int i2c_master_transmit(i2c_master_dev_handle_t dev, const uint8_t* buf, size_t size, int timeout) {
  assert(!inHardIsr);
  assert(size == 2 && timeout == 50);
  if (uintptr_t(dev) != 0x20) return ESP_OK;
  const bool output = buf[0] == 2 || buf[0] == 3;
  if (output) ++outputWrites;
  if (buf[0] == 2 && (buf[1] & 8)) {
    ++motorOnWrites;
    if (motorOnHook) motorOnHook();
  }
  const bool failed = output && (failOutputWrites > 0 || (failOff && buf[0] == 2 && !(buf[1] & 8)));
  if (failOutputWrites > 0 && output) --failOutputWrites;
  if (!failed || applyFailedWrite) fakeTca[buf[0]] = buf[1];
  return failed ? -1 : ESP_OK;
}
inline int i2c_master_transmit_receive(i2c_master_dev_handle_t, const uint8_t* reg, size_t, uint8_t* out, size_t, int) {
  *out = fakeTca[*reg];
  return ESP_OK;
}
inline int i2c_master_probe(i2c_master_bus_handle_t, uint8_t, int) { return ESP_OK; }
