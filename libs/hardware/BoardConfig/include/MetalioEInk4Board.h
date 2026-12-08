#pragma once

// Metalio E-Ink 4, TCA9555 at 0x20 on SDA41/SCL42.
// Expander indices 8..15 mean P1.0..P1.7, not ESP GPIO numbers.
#include <Arduino.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <mutex>

#include "I2cBusLock.h"
#if CONFIG_IDF_TARGET_ESP32S3
#include <soc/rtc_cntl_reg.h>
#include <soc/usb_serial_jtag_reg.h>
#endif

namespace freeink {
namespace metalio {
constexpr uint8_t EXPANDER_ADDR = 0x20;
// P0.0 drives the FSUSB42 switch in front of the only USB port's D+/D-: low =
// the optional USB camera, high = the USB-C connector (console, USB drive).
constexpr uint8_t PIN_USB_MUX = 0;
constexpr uint8_t PIN_AMP_SELECT = 1;
constexpr uint8_t PIN_AMP_ENABLE = 4;
constexpr uint8_t PIN_SCREEN_SD_POWER = 5;
constexpr uint8_t PIN_MAIN_POWER = 6;
constexpr uint8_t PIN_VOLUME_DOWN = 7;
constexpr uint8_t PIN_VOLUME_UP = 8;
constexpr uint8_t PIN_TOUCH_RESET = 9;
constexpr uint8_t PIN_POWER_PULSE = 11;
constexpr int VIBRATION_GPIO = 44;
constexpr int SD_DAT3_GPIO = 46;  // input-only; held high even with 1-bit SDMMC
constexpr int EXPANDER_INT_GPIO = 2;  // TCA9555 INT: low while an input change is unread
constexpr uint8_t TOUCH_ADDR = 0x15;  // CST816S
// The Bluetooth audio module's pads (vendor config.h): UART RX 47 / TX 48, I2S BCLK 6, WS 43, DOUT 7,
// DIN 17. Out of reset GPIO43 is UART0 TX (idles high).
constexpr int MODULE_PADS[] = {47, 48, 6, 43, 7, 17};

inline bool writeRegister(uint8_t reg, uint16_t value) {
  const freeink::I2cBusLock busLock;  // upstream freeink-sdk c30fc13
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>(value));
  Wire.write(static_cast<uint8_t>(value >> 8));
  return Wire.endTransmission() == 0;
}

inline bool readRegister(uint8_t reg, uint16_t& value) {
  const freeink::I2cBusLock busLock;  // upstream freeink-sdk c30fc13
  Wire.beginTransmission(EXPANDER_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(EXPANDER_ADDR, uint8_t(2), uint8_t(true)) != 2) return false;
  const uint8_t lo = Wire.read();
  value = lo | (static_cast<uint16_t>(Wire.read()) << 8);
  return true;
}

// Read/modify/write preserves unrelated expander outputs. Call board functions
// from the firmware's hardware task, never an ISR.
inline bool setOutput(uint8_t pin, bool high) {
  if (pin > 15) return false;
  static std::mutex outputMutex;
  std::lock_guard<std::mutex> lock(outputMutex);
  uint16_t value;
  if (!readRegister(2, value)) return false;
  const uint16_t mask = uint16_t(1) << pin;
  return writeRegister(2, high ? value | mask : value & ~mask);
}

// A device reset mid-transfer can hold SDA low; clock it free and send STOP. Call with the
// bus stopped (Wire.end()), since it drives the pins directly. From upstream freeink-sdk c30fc13 (MIT).
inline void clearBus() {
  constexpr int SDA_PIN = 41, SCL_PIN = 42;
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);
  for (int i = 0; i < 9 && digitalRead(SDA_PIN) == LOW; ++i) {
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);  // STOP: SDA rises while SCL is high
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(SDA_PIN, HIGH);
  delayMicroseconds(5);
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
}

// From upstream freeink-sdk 29ae30b (MIT): on some boards (the Wi-Fi revision) the I2C bus cannot
// start until ~2 s after power-up, so each failed attempt restarts the bus (and, c30fc13, clears a
// stuck SDA). waitMs bounds how long this call retries; callers passing 0 retry at most every
// RETRY_GAP_MS, so a missing expander does not stall every poll.
inline bool ensureBooted(uint32_t waitMs = 0) {
  constexpr unsigned long RETRY_GAP_MS = 500;
  static bool ready = false;
  static bool tried = false;
  static unsigned long lastFailure = 0;
  if (ready) return true;
  // 1cf1a8b: the first call runs in setup() (holdPowerRails), before the render task exists.
  freeink::enableI2cBusLock();
  if (waitMs == 0 && tried && millis() - lastFailure < RETRY_GAP_MS) return false;
  tried = true;
#if CONFIG_IDF_TARGET_ESP32S3
  // The internal USB PHY back to USB-Serial-JTAG (the console): a camera capture
  // moves it to USB-OTG with RTC bits that a restart or a panic keeps.
  if (REG_READ(RTC_CNTL_USB_CONF_REG) & RTC_CNTL_SW_USB_PHY_SEL) {
    CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG,
                        RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE);
    CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PHY_SEL);
    SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
  }
#endif
  constexpr uint16_t outputs = (1u << PIN_AMP_SELECT) | (1u << PIN_AMP_ENABLE) |
      (1u << PIN_SCREEN_SD_POWER) | (1u << PIN_MAIN_POWER) |
      (1u << PIN_TOUCH_RESET) | (1u << PIN_POWER_PULSE) | (1u << PIN_USB_MUX);
  constexpr uint16_t inputs = (1u << PIN_VOLUME_DOWN) | (1u << PIN_VOLUME_UP) | (1u << 12);
  uint16_t latch, config, polarity;
  const unsigned long start = millis();
  for (;;) {
    {
      const freeink::I2cBusLock busLock;  // begin/end must not race a transfer
      if (Wire.begin(41, 42, 400000)) {
        Wire.setTimeOut(10);
        if (readRegister(2, latch) && readRegister(6, config) && readRegister(4, polarity)) break;
      }
      Wire.end();
      clearBus();
    }
    if (millis() - start >= waitMs) {
      lastFailure = millis();
      return false;
    }
    delay(50);
  }
  // Set safe levels BEFORE switching directions: no shutdown pulse or amp pop.
  // The USB port on the connector: a reset during a camera capture hands it back.
  latch = (latch & ~outputs) | (1u << PIN_MAIN_POWER) | (1u << PIN_POWER_PULSE) | (1u << PIN_USB_MUX);
  if (!writeRegister(2, latch) || !writeRegister(6, (config & ~outputs) | inputs) ||
      !writeRegister(4, polarity & ~inputs)) return false;
  if (!setOutput(PIN_SCREEN_SD_POWER, true)) return false;
  delay(10);
  if (!setOutput(PIN_TOUCH_RESET, true)) return false;
  delay(120);
  pinMode(EXPANDER_INT_GPIO, INPUT_PULLUP);
  pinMode(VIBRATION_GPIO, OUTPUT);
  digitalWrite(VIBRATION_GPIO, LOW);
  ready = true;
  return true;
}

// Isolated failed reads keep the last good sample, as the vendor firmware does. Reads failing
// for longer than HOLD_MS release the keys instead of retaining a stale pressed state.
// From upstream freeink-sdk c30fc13 (MIT).
inline uint16_t readButtons(bool* reliable = nullptr) {
  constexpr unsigned long HOLD_MS = 100;
  static unsigned long sampledAt = 0;
  static unsigned long goodAt = 0;
  static uint16_t value = 0xFFFF;
  static bool sampled = false;
  const unsigned long now = millis();
  static bool good = false;
  if (sampled && now - sampledAt < 20) {
    if (reliable) *reliable = good;
    return value;
  }
  sampled = true;
  sampledAt = now;
  uint16_t fresh;
  good = ensureBooted() && readRegister(0, fresh);
  if (reliable) *reliable = good;
  if (good) {
    value = fresh;
    goodAt = now;
  } else if (now - goodAt > HOLD_MS) {
    value = 0xFFFF;
  }
  return value;
}

inline bool setAmplifier(bool enabled) {
  return ensureBooted() && setOutput(PIN_AMP_SELECT, false) && setOutput(PIN_AMP_ENABLE, enabled);
}

// Legacy blocking GPIO pulse. Prefer HapticManager for new consumers.
// Do not mix this helper with an attached HapticManager PWM output.
inline void vibrate(uint16_t durationMs = 35) {
  if (!ensureBooted()) return;
  digitalWrite(VIBRATION_GPIO, HIGH);
  delay(durationMs);
  digitalWrite(VIBRATION_GPIO, LOW);
}

// Call only after display.deepSleep() and storage shutdown. Keep the shared
// screen/card rail on while the panel's high-voltage supplies discharge.
// Pulses P1.3 low for 100 ms, 100 ms apart (the vendor's PwrOffTask), up to
// `pulses` times: returning at all means the power stayed on.
inline bool powerOff(int pulses = 1) {
  if (!ensureBooted() || !setAmplifier(false)) return false;
  delay(280);
  for (int i = 0; i < pulses; ++i) {
    if (!setOutput(PIN_POWER_PULSE, false)) return false;
    delay(100);
    if (!setOutput(PIN_POWER_PULSE, true)) return false;
    delay(100);
  }
  return true;
}

// Before a deep sleep (a lock, or a power-off the pulses did not cut): the
// touch controller into deep sleep (0xA5 = 0x03; the reset in
// ensureBooted() wakes it), the amplifier and MAIN_PWR (Bluetooth audio
// module) off. The screen/SD rail stays up: the vendor warns that a slave left
// unpowered on the shared I2C bus can clamp SDA so the next boot cannot reach
// the expander (IOExpander.hpp). False when the touch did not take the command.
// Before MAIN_PWR goes off: the module's pads leave the UART / I2S (output disabled, the signal routed
// away) and rest as inputs pulled low. The S3 holds every digital pad as it is through deep sleep
// (gpio_deep_sleep_hold_en), so a UART TX idling high - or GPIO43 left as UART0 TX - fed the unpowered
// module through its pin all night.
inline void releaseModulePads() {
  for (const int pin : MODULE_PADS) {
    gpio_hold_dis(static_cast<gpio_num_t>(pin));
    gpio_config_t conf = {};
    conf.pin_bit_mask = 1ULL << pin;
    conf.mode = GPIO_MODE_INPUT;
    conf.pull_up_en = GPIO_PULLUP_DISABLE;
    conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&conf);
  }
}

inline bool sleepPeripherals() {
  bool touch = false;
  {
    // A direct transfer: the bus lock (c30fc13) for it alone, never around setOutput()'s mutex.
    const freeink::I2cBusLock busLock;
    Wire.beginTransmission(TOUCH_ADDR);
    Wire.write(0xA5);
    Wire.write(0x03);
    touch = Wire.endTransmission() == 0;
  }
  setAmplifier(false);
  releaseModulePads();
  setOutput(PIN_MAIN_POWER, false);
  return touch;
}
}  // namespace metalio
}  // namespace freeink
