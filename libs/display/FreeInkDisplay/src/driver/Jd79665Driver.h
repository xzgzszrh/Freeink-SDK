#pragma once

// JD79665 panel driver for the JianShu Y1 (HKC HED0364CT01, 568x758 portrait).
//
// The controller frame is 760x568 at 2 bpp (four pixels per byte, high field
// first; codes 0 black, 1 white, 2 dark gray, 3 light gray). The facade keeps a
// 1-bit 760x568 framebuffer in that native orientation: GfxRenderer's Portrait
// mapping (x, y) -> (y, 567 - x) is the vendor's documented portrait transform,
// and native columns 758-759 are padding the glass does not show (the profile's
// bottom inset). Each 1-bit row is expanded to 2 bpp on the way out.
//
// Refresh: the panel's OTP waveforms. Full and Fast both run the GC (full)
// waveform until the panel's DU mode and its waveform version are confirmed;
// four-gray images go out as one absolute 2-bpp frame.

#include "PanelDriver.h"

namespace freeink {

class Jd79665Driver : public PanelDriver {
 public:
  const char* controllerName() const override { return "JD79665"; }
  Jd79665Driver();

  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void powerOffBetweenFrames(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;

  // Absolute four-gray: the host's LSB/MSB planes pick each pixel's level and
  // the panel draws all four in one refresh.
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override;
  void beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback, bool turnOff) override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  void cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) override;

 private:
  void initController(EpdBus& bus);
  void powerOn(EpdBus& bus);
  void powerOff(EpdBus& bus);
  void refresh(EpdBus& bus, bool turnOff);
  void writeFrame(EpdBus& bus, const uint8_t* fb, const uint8_t* lsb, const uint8_t* msb);
  uint8_t* plane(uint8_t*& p);

  uint16_t _fbW;
  uint16_t _fbH;
  uint16_t _fbWb;
  bool _initialized = false;
  bool _poweredOn = false;
  GrayscaleMode _grayMode = GrayscaleMode::Overlay;
  uint8_t* _lsb = nullptr;
  uint8_t* _msb = nullptr;
  bool _lsbStaged = false;
  bool _msbStaged = false;
};

PanelDriver& jd79665Driver();

}  // namespace freeink
