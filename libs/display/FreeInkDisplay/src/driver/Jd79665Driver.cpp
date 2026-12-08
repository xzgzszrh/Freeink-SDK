#include "Jd79665Driver.h"

#include <BoardConfig.h>
#include <esp_heap_caps.h>
#include <stdlib.h>
#include <string.h>

namespace freeink {
namespace {
constexpr uint8_t CMD_PSR = 0x00;
constexpr uint8_t CMD_POF = 0x02;
constexpr uint8_t CMD_PON = 0x04;
constexpr uint8_t CMD_DSLP = 0x07;
constexpr uint8_t CMD_DTM = 0x10;
constexpr uint8_t CMD_DRF = 0x12;
constexpr uint8_t CMD_CDI = 0x50;
constexpr uint8_t CMD_TRES = 0x61;

// 2-bpp pixel codes of the HED0364CT01 (vendor's measured mapping).
constexpr uint8_t CODE_BLACK = 0;
constexpr uint8_t CODE_WHITE = 1;
constexpr uint8_t CODE_DARK = 2;
constexpr uint8_t CODE_LIGHT = 3;

// Controller init. Each entry: command, data length, data.
// TRES and CDI alone (drive voltages, booster and waveforms left to the panel's OTP) lit nothing on a
// real Y1: PON ran, but DRF returned at once. The vendor's driver (Jd79665Panel) is not public; its
// factory firmware keeps the data of four commands as strings next to its "[EPD]" log messages, in this
// order: 07 29 / 0D 12 30 20 19 34 10 / 10 54 44 / 02 F8 02 38. Those are PSR, BTST, POFS and TRES (the
// lengths and values match the JD796xx family). 0x4D 0x78 and 0xE9 0x01 are the family's usual extra
// registers (GxEPD2's JD7966x panels), not read from the vendor image.
constexpr uint8_t CMD_POFS = 0x03;
constexpr uint8_t CMD_BTST = 0x06;
struct InitStep {
  uint8_t cmd;
  uint8_t len;
  uint8_t data[8];
};
constexpr InitStep kInit[] = {
    {0x4D, 1, {0x78}},                                         // family default (not from the vendor image)
    {CMD_PSR, 2, {0x07, 0x29}},                                // vendor
    {CMD_BTST, 7, {0x0D, 0x12, 0x30, 0x20, 0x19, 0x34, 0x10}},  // vendor: booster soft start
    {CMD_POFS, 3, {0x10, 0x54, 0x44}},                         // vendor: power-off sequence
    // TRES: 760 sources x 568 gates (the controller frame of the portrait 568x758 glass). Vendor.
    {CMD_TRES, 4, {0x02, 0xF8, 0x02, 0x38}},
    // CDI: border floating white, default data interval.
    {CMD_CDI, 1, {0x37}},
    {0xE9, 1, {0x01}},                                         // family default (not from the vendor image)
};

// One 1-bit framebuffer byte (MSB = leftmost pixel, 1 = white) -> two 2-bpp bytes.
uint16_t expandBw(uint8_t bits) {
  uint16_t out = 0;
  for (int i = 0; i < 8; i++) {
    const uint8_t code = (bits & (0x80u >> i)) ? CODE_WHITE : CODE_BLACK;
    out = static_cast<uint16_t>(out | (code << (14 - 2 * i)));
  }
  return out;
}

// Pixel code from the B/W base bit and the host's grayscale planes.
// Absolute planes (LSB, MSB): black 00, dark 10, light 01, white 11.
// Overlay masks: 00 keeps the base pixel, dark 11, light 01.
inline uint8_t grayCode(bool base, bool lsb, bool msb, bool absolute) {
  if (absolute) {
    if (lsb && msb) return CODE_WHITE;
    if (lsb) return CODE_DARK;
    if (msb) return CODE_LIGHT;
    return CODE_BLACK;
  }
  if (msb) return lsb ? CODE_DARK : CODE_LIGHT;
  return base ? CODE_WHITE : CODE_BLACK;
}
}  // namespace

Jd79665Driver::Jd79665Driver()
    : _fbW(BoardConfig::ACTIVE.displayWidth),
      _fbH(BoardConfig::ACTIVE.displayHeight),
      _fbWb(static_cast<uint16_t>((BoardConfig::ACTIVE.displayWidth + 7) / 8)) {}

uint32_t Jd79665Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 10000000;
}

PanelGeometry Jd79665Driver::geometry() const {
  return {_fbW, _fbH, _fbWb, static_cast<uint32_t>(_fbWb) * _fbH};
}

void Jd79665Driver::initController(EpdBus& bus) {
  bus.reset(20);
  bus.waitBusy(" JD_RST");
  for (const InitStep& s : kInit) bus.cmdData(s.cmd, s.data, s.len);
  _poweredOn = false;
  _initialized = true;
}

void Jd79665Driver::powerOn(EpdBus& bus) {
  if (_poweredOn) return;
  bus.cmd(CMD_PON);
  bus.waitBusy(" JD_PON");
  _poweredOn = true;
}

void Jd79665Driver::powerOff(EpdBus& bus) {
  if (!_poweredOn) return;
  bus.cmd(CMD_POF);
  bus.data(0x00);
  bus.waitBusy(" JD_POF");
  _poweredOn = false;
}

void Jd79665Driver::begin(EpdBus& bus) {
  _initialized = false;
  initController(bus);
}

void Jd79665Driver::writeFrame(EpdBus& bus, const uint8_t* fb, const uint8_t* lsb, const uint8_t* msb) {
  const bool gray = lsb != nullptr && msb != nullptr;
  const bool absolute = _grayMode != GrayscaleMode::Overlay;
  const uint16_t outWb = static_cast<uint16_t>(_fbWb * 2);
  uint8_t row[192];  // 760 px at 2 bpp = 190 bytes
  if (outWb > sizeof(row)) return;
  bus.cmd(CMD_DTM);
  auto txn = bus.beginTxn();
  for (uint16_t y = 0; y < _fbH; y++) {
    const size_t off = static_cast<size_t>(y) * _fbWb;
    for (uint16_t b = 0; b < _fbWb; b++) {
      uint16_t two;
      if (!gray) {
        two = expandBw(fb[off + b]);
      } else {
        two = 0;
        for (int i = 0; i < 8; i++) {
          const uint8_t m = 0x80u >> i;
          const uint8_t code =
              grayCode((fb[off + b] & m) != 0, (lsb[off + b] & m) != 0, (msb[off + b] & m) != 0, absolute);
          two = static_cast<uint16_t>(two | (code << (14 - 2 * i)));
        }
      }
      row[2 * b] = static_cast<uint8_t>(two >> 8);
      row[2 * b + 1] = static_cast<uint8_t>(two & 0xFF);
    }
    txn.writeBytes(row, outWb);
  }
}

void Jd79665Driver::refresh(EpdBus& bus, bool turnOff) {
  powerOn(bus);
  bus.cmd(CMD_DRF);
  bus.data(0x00);
  bus.waitRefreshComplete(" JD_DRF");
  if (turnOff) powerOff(bus);
}

void Jd79665Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)prev;
  (void)mode;  // GC for every mode until the panel's DU waveform is confirmed
  if (!_initialized) initController(bus);
  writeFrame(bus, fb, nullptr, nullptr);
  refresh(bus, turnOff);
}

void Jd79665Driver::powerOffBetweenFrames(EpdBus& bus) { powerOff(bus); }

GrayscaleCapabilities Jd79665Driver::grayscaleCapabilities(GrayscaleMode mode) const {
  // Overlay: the B/W base goes out first, then base + masks as one 2-bpp frame.
  // Absolute/Direct: the planes carry every pixel, one refresh.
  if (mode == GrayscaleMode::Overlay) return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, false, false, false};
  return {GrayscaleEncoding::AbsolutePlanes, GrayscaleBase::Combined, false, false, false};
}

void Jd79665Driver::beginGrayscale(EpdBus& bus, const uint8_t* fb, GrayscaleMode mode, RefreshMode fallback,
                                   bool turnOff) {
  _grayMode = mode;
  if (mode == GrayscaleMode::Overlay) PanelDriver::beginGrayscale(bus, fb, mode, fallback, turnOff);
}

uint8_t* Jd79665Driver::plane(uint8_t*& p) {
  if (!p) {
    const size_t size = static_cast<size_t>(_fbWb) * _fbH;
    p = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM));
    if (!p) p = static_cast<uint8_t*>(malloc(size));
  }
  return p;
}

void Jd79665Driver::copyGrayscaleLsb(EpdBus&, const uint8_t* lsb) {
  _msbStaged = false;
  _lsbStaged = lsb != nullptr && plane(_lsb) != nullptr;
  if (_lsbStaged) memcpy(_lsb, lsb, static_cast<size_t>(_fbWb) * _fbH);
}

void Jd79665Driver::copyGrayscaleMsb(EpdBus&, const uint8_t* msb) {
  _msbStaged = _lsbStaged && msb != nullptr && plane(_msb) != nullptr;
  if (_msbStaged) memcpy(_msb, msb, static_cast<size_t>(_fbWb) * _fbH);
}

void Jd79665Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char*, bool) {
  const bool staged = _lsbStaged && _msbStaged;
  _lsbStaged = _msbStaged = false;
  if (!staged || fb == nullptr) return;
  if (!_initialized) initController(bus);
  writeFrame(bus, fb, _lsb, _msb);
  refresh(bus, turnOff);
}

void Jd79665Driver::cleanupGrayscaleBuffers(EpdBus&, const uint8_t*) {
  free(_lsb);
  free(_msb);
  _lsb = _msb = nullptr;
  _lsbStaged = _msbStaged = false;
}

void Jd79665Driver::deepSleep(EpdBus& bus) {
  powerOff(bus);
  bus.cmd(CMD_DSLP);
  bus.data(0xA5);
  _initialized = false;
}

PanelDriver& jd79665Driver() {
  static Jd79665Driver instance;
  return instance;
}

}  // namespace freeink
