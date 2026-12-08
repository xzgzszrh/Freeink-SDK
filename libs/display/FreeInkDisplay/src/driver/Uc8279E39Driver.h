#pragma once

// UC8279-family panel driver for the E39P1 board (ESP32-S3, no PSRAM), both glasses:
//   * E39P1     3.98" NZ12, controller frame 768x552 (portrait 552x768), UC8279;
//   * E39P1_42  4.2" SE0450NQW03, controller frame 800x480, UC81xx command set
//               (600 gate lines declared, 480 shown).
// The recipe is chosen from BoardConfig::ACTIVE.displayController.
//
// Ported from the vendor's ai-reader-main firmware (MIT, CrossPoint lineage):
// freeink-sdk/libs/display/FreeInkDisplay/src/driver/Uc8279Driver.{h,cpp} (3.98") and
// SSD1680_42Driver.{h,cpp} (4.2"; "SSD1680" is the vendor's name, the commands are
// UC81xx). Only the product path is ported: register init, the GC (full) and DU
// (differential) waveforms, the old/new RAM writes, the column-band window refresh,
// the per-frame park and deep sleep. The vendor's LUT experiments, soft/deep/double
// clears, black-base mode, low-battery PLL and its 4-gray placeholder are left out.
//
// Both panels are black/white only (the vendor reports no 4-gray on this IC):
// grayscaleCapabilities() stays the default {} and the host renders 1-bit.
// Both need SPI mode 3 and an active-low BUSY. GPIO12 (profile powerEnable) supplies
// the panel; EpdBus raises it at begin() and the vendor keeps it high between frames.
// Rows go out bottom-up (framebuffer row h-1 first), as the vendor sends them.
//
// Refresh modes (PanelDriver RefreshMode):
//   Full / Half  GC waveform, old RAM = `prev` or all white: every pixel is driven.
//   Fast         DU waveform, old RAM = `prev` (differential) or all white.
// The 3.98" parks "warm" after each frame (charge pump off, controller awake with
// its registers) and wakes fast on the next one; deepSleep() puts it to sleep. The
// 4.2" resets and reconfigures on every frame and powers its pump off afterwards.

#include "PanelDriver.h"

namespace freeink {

class Uc8279E39Driver : public PanelDriver {
 public:
  Uc8279E39Driver();

  const char* controllerName() const override { return _is42 ? "UC81xx" : "UC8279"; }
  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  uint8_t spiMode() const override { return 3; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // DU refresh of the full-height column band holding [x, x + w); y and h are not
  // used (the controller's Y window is 9 bits, the 3.98" has 552 rows).
  void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                     uint16_t h, bool turnOff) override;

 private:
  // Brings the controller to a configured, awake state for the next waveform.
  void wake(EpdBus& bus);
  void powerOn(EpdBus& bus);
  void sendConfig(EpdBus& bus);
  void sendPowerSetting(EpdBus& bus);
  // 0x04 POWER ON and its BUSY wait; false when the 4.2" pump stayed stuck after a
  // power-cycle retry (the frame is then skipped and the panel keeps its image).
  bool pumpOn(EpdBus& bus, const char* tag);
  void loadLut(EpdBus& bus, bool gc);
  void writeOldRam(EpdBus& bus, const uint8_t* prev);
  void writeBand(EpdBus& bus, uint8_t ramCmd, const uint8_t* plane, uint16_t x0b, uint16_t bandBytes);
  void trigger(EpdBus& bus, const char* tag);
  // After a waveform: 3.98" warm park (pump off, controller awake); 4.2" pump off.
  void park(EpdBus& bus);

  uint16_t _w;
  uint16_t _h;
  uint16_t _wb;
  uint32_t _bufferSize;
  bool _is42;
  bool _warm = false;         // 3.98": pump off, controller awake and configured
  bool _inDeepSleep = false;  // controller in 0x07/0xA5 deep sleep
};

PanelDriver& uc8279E39Driver();

}  // namespace freeink
