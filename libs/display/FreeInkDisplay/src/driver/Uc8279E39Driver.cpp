#include "Uc8279E39Driver.h"

// Ported from the vendor's ai-reader-main firmware (MIT, CrossPoint lineage):
// Uc8279Driver.cpp (3.98" NZ12) and SSD1680_42Driver.cpp (4.2" SE0450NQW03).
// See the header for what was ported and what was left out.

#include <BoardConfig.h>
#include <string.h>

// Only the E39P1 builds compile this driver; every other board links nothing from it.
#if FREEINK_DRIVER_UC8279_E39

namespace freeink {
namespace {

constexpr uint8_t CMD_PSR = 0x00;
constexpr uint8_t CMD_PWR = 0x01;
constexpr uint8_t CMD_POF = 0x02;
constexpr uint8_t CMD_POWER_OFF_SEQUENCE = 0x03;
constexpr uint8_t CMD_PON = 0x04;
constexpr uint8_t CMD_BTST = 0x06;
constexpr uint8_t CMD_DSLP = 0x07;
constexpr uint8_t CMD_DTM1 = 0x10;  // old RAM
constexpr uint8_t CMD_DRF = 0x12;   // 3.98" refresh
constexpr uint8_t CMD_DTM2 = 0x13;  // new RAM
constexpr uint8_t CMD_REFRESH_42 = 0x17;  // 4.2" refresh, data 0xA5
constexpr uint8_t CMD_LUT_VCOM = 0x20;    // 0x20..0x24: VCOM, WW, BW, WB, BB
constexpr uint8_t CMD_PLL = 0x30;
constexpr uint8_t CMD_RAM_X_START = 0x44;
constexpr uint8_t CMD_RAM_X_END = 0x45;
constexpr uint8_t CMD_CDI = 0x50;
constexpr uint8_t CMD_TRES = 0x61;
constexpr uint8_t CMD_GSST = 0x65;
constexpr uint8_t CMD_VCOM_DC = 0x82;
constexpr uint8_t CMD_PROGRAM_MODE = 0x91;
constexpr uint8_t CMD_PROGRAM_WINDOW = 0x90;
constexpr uint8_t CMD_TCON = 0xE1;

constexpr int LUT_GROUPS = 5;
constexpr int LUT_GROUP_398 = 49;  // 7 rows x 7 bytes per 0x20..0x24 register
constexpr int LUT_GROUP_42 = 42;   // the 4.2" takes the first 6 rows only

// 4.2" gate lines: the controller must be told 600 although 480 are visible
// (vendor, measured 2026-09-03: declaring 480 ghosts the whole panel).
constexpr uint16_t GATES_42 = 600;

// 3.98": let the particles settle before the pump is switched off (vendor
// 2026-11-20, against noise appearing a few hundred ms after a refresh).
constexpr uint32_t POWER_OFF_SETTLE_MS = 150;
// 4.2": 0x04 normally completes in 30-450 ms; longer means a stuck booster
// (vendor 2026-10-23).
constexpr unsigned long PUMP_STUCK_MS = 2000;

// GC (global clear): every pixel driven, used for Full/Half.
const uint8_t LUT_GC[LUT_GROUPS * LUT_GROUP_398] = {
    // VCOM
    0x01, 0x18, 0x04, 0x0E, 0x0A, 0x01, 0x01,  //
    0x01, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // WW
    0x01, 0x58, 0x04, 0x8E, 0x8A, 0x01, 0x01,  //
    0x01, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // BW
    0x01, 0x18, 0x04, 0x8E, 0x8A, 0x01, 0x01,  //
    0x01, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // WB
    0x01, 0x18, 0x04, 0x4E, 0x0A, 0x01, 0x01,  //
    0x01, 0x4A, 0x00, 0x00, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // BB
    0x01, 0x98, 0x04, 0x4E, 0x0A, 0x01, 0x01,  //
    0x01, 0x4A, 0x00, 0x00, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
};

// DU (differential update): fast page turn, old RAM vs new RAM.
const uint8_t LUT_DU[LUT_GROUPS * LUT_GROUP_398] = {
    // VCOM
    0x01, 0x06, 0x01, 0x06, 0x06, 0x01, 0x01,  //
    0x01, 0x04, 0x01, 0x01, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // WW
    0x01, 0x06, 0x81, 0x06, 0x06, 0x01, 0x01,  //
    0x01, 0x04, 0x01, 0x01, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // BW
    0x01, 0x86, 0x81, 0x86, 0x86, 0x01, 0x01,  //
    0x01, 0x84, 0x81, 0x01, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // WB
    0x01, 0x46, 0x41, 0x46, 0x46, 0x01, 0x01,  //
    0x01, 0x44, 0x41, 0x01, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    // BB
    0x01, 0x06, 0x01, 0x06, 0x06, 0x01, 0x01,  //
    0x01, 0x04, 0x01, 0x41, 0x00, 0x01, 0x01,  //
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  //
};

// The vendor's 4.2" tables (lut_R20..R24 GC/DU of the SE0450NQW03 reference) are
// byte-identical to the first 42 bytes of each group above, so both glasses share
// them; the 4.2" just sends LUT_GROUP_42 bytes per register.

}  // namespace

Uc8279E39Driver::Uc8279E39Driver()
    : _w(BoardConfig::ACTIVE.displayWidth),
      _h(BoardConfig::ACTIVE.displayHeight),
      _wb(static_cast<uint16_t>(BoardConfig::ACTIVE.displayWidth / 8)),
      _bufferSize(static_cast<uint32_t>(BoardConfig::ACTIVE.displayWidth / 8) * BoardConfig::ACTIVE.displayHeight),
      _is42(BoardConfig::ACTIVE.displayController == BoardConfig::DisplayController::UC8279E39_42) {}

uint32_t Uc8279E39Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 10000000;
}

PanelGeometry Uc8279E39Driver::geometry() const { return {_w, _h, _wb, _bufferSize}; }

void Uc8279E39Driver::powerOn(EpdBus& bus) {
  const int8_t pe = bus.pins().powerEnable;
  if (pe >= 0) {
    digitalWrite(pe, HIGH);
    delay(50);  // the vendor waits 50 ms after the panel supply before reset
  }
}

void Uc8279E39Driver::sendPowerSetting(EpdBus& bus) {
  static const uint8_t power[] = {0x43, 0x00, 0x78, 0x78, 0x17};  // 0x43: internal VDG DC-DC on
  static const uint8_t booster[] = {0x25, 0x25, 0x3C};
  bus.cmdData(CMD_PWR, power, sizeof(power));
  bus.cmdData(CMD_BTST, booster, sizeof(booster));
}

void Uc8279E39Driver::sendConfig(EpdBus& bus) {
  // PSR byte 1: SHL (bit 2) mirrors the source/column order, UD (bit 3) the gate/row
  // order (UD = 0 flips). The vendor's measured E39P1 mount is mirrorY -> 0x42.
  uint8_t psr1 = 0x4A;
  if (BoardConfig::ACTIVE.orientation.mirrorX) psr1 |= 0x04;
  if (BoardConfig::ACTIVE.orientation.mirrorY) psr1 &= static_cast<uint8_t>(~0x08);
  bus.cmdData2(CMD_PSR, 0x3F, psr1);

  if (_is42) {
    // TRES: sources from the profile (800), 600 gate lines; scan start 0.
    const uint8_t tres[] = {static_cast<uint8_t>(_w >> 8), static_cast<uint8_t>(_w & 0xFF),
                            static_cast<uint8_t>(GATES_42 >> 8), static_cast<uint8_t>(GATES_42 & 0xFF)};
    static const uint8_t gsst[] = {0x00, 0x00, 0x00, 0x00};
    bus.cmdData(CMD_TRES, tres, sizeof(tres));
    bus.cmdData(CMD_GSST, gsst, sizeof(gsst));
  } else {
    // NZ12 program-mode scan window in place of TRES: sources 0..767, gates 0..551.
    static const uint8_t window[] = {0x00, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x02, 0x27, 0x01};
    bus.cmd(CMD_PROGRAM_MODE);
    bus.cmdData(CMD_PROGRAM_WINDOW, window, sizeof(window));
    const uint8_t powerOffSequence = 0x20;
    bus.cmdData(CMD_POWER_OFF_SEQUENCE, &powerOffSequence, 1);
  }
  sendPowerSetting(bus);
  const uint8_t vcom = _is42 ? 0x2A : 0x3A;
  bus.cmdData(CMD_VCOM_DC, &vcom, 1);
  const uint8_t pll = 0x0F;
  bus.cmdData(CMD_PLL, &pll, 1);
  const uint8_t tcon = 0x02;
  bus.cmdData(CMD_TCON, &tcon, 1);
}

void Uc8279E39Driver::begin(EpdBus& bus) {
  // EpdBus::begin() has already raised the panel supply.
  bus.reset();
  sendConfig(bus);
  _warm = false;
  _inDeepSleep = false;
}

void Uc8279E39Driver::wake(EpdBus& bus) {
  if (!_is42 && _warm) {
    // Warm park kept the controller awake and configured: only re-enable the pump
    // supply (0x01/0x06) and the PLL; the 0x04 that follows powers the panel.
    sendPowerSetting(bus);
    const uint8_t pll = 0x0F;
    bus.cmdData(CMD_PLL, &pll, 1);
    _warm = false;
    return;
  }
  powerOn(bus);
  if (!_is42) {
    // Leave 0x07/0xA5 deep sleep explicitly: with the supply held high a reset
    // pulse alone did not wake the vendor's units reliably.
    const uint8_t wakeCode = 0x00;
    bus.cmdData(CMD_DSLP, &wakeCode, 1);
    delay(5);
  }
  bus.reset();
  sendConfig(bus);
  _inDeepSleep = false;
  _warm = false;
}

bool Uc8279E39Driver::pumpOn(EpdBus& bus, const char* tag) {
  bus.cmd(CMD_PON);
  const unsigned long start = millis();
  bus.waitBusy(tag);
  return !_is42 || millis() - start <= PUMP_STUCK_MS;
}

void Uc8279E39Driver::loadLut(EpdBus& bus, const bool gc) {
  const uint8_t* lut = gc ? LUT_GC : LUT_DU;
  const uint8_t cdi = _is42 ? 0xD7 : (gc ? 0x97 : 0xD7);
  const uint16_t groupBytes = _is42 ? LUT_GROUP_42 : LUT_GROUP_398;
  bus.cmdData(CMD_CDI, &cdi, 1);
  for (int i = 0; i < LUT_GROUPS; i++) {
    bus.cmdData(static_cast<uint8_t>(CMD_LUT_VCOM + i), lut + i * LUT_GROUP_398, groupBytes);
  }
}

void Uc8279E39Driver::writeOldRam(EpdBus& bus, const uint8_t* prev) {
  if (prev != nullptr) {
    bus.sendPlaneFlipped(CMD_DTM1, prev, _h, _wb);
  } else {
    bus.fillPlane(CMD_DTM1, 0xFF, _h, _wb);  // no previous frame: white baseline
  }
}

void Uc8279E39Driver::writeBand(EpdBus& bus, const uint8_t ramCmd, const uint8_t* plane, const uint16_t x0b,
                                const uint16_t bandBytes) {
  static uint8_t white[128];
  static bool whiteReady = false;
  if (!whiteReady) {
    memset(white, 0xFF, sizeof(white));
    whiteReady = true;
  }
  bus.cmd(ramCmd);
  for (uint32_t row = 0; row < _h; ++row) {
    const uint8_t* rowPtr = plane != nullptr ? plane + static_cast<uint32_t>(_h - 1 - row) * _wb + x0b : white;
    bus.data(rowPtr, bandBytes);
  }
}

void Uc8279E39Driver::trigger(EpdBus& bus, const char* tag) {
  if (_is42) {
    const uint8_t go = 0xA5;
    bus.cmdData(CMD_REFRESH_42, &go, 1);
  } else {
    bus.cmd(CMD_DRF);
  }
  bus.waitRefreshComplete(tag);
}

void Uc8279E39Driver::park(EpdBus& bus) {
  if (_is42) {
    bus.cmd(CMD_POF);
    bus.waitBusy("e39-42 power-off");
    return;
  }
  if (_inDeepSleep || _warm) return;
  delay(POWER_OFF_SETTLE_MS);
  bus.cmd(CMD_POF);
  bus.waitBusy("e39 power-off");
  _warm = true;
}

void Uc8279E39Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)turnOff;
  const bool gc = mode != RefreshMode::Fast;
  wake(bus);
  writeOldRam(bus, prev);
  if (!pumpOn(bus, "e39 power-on")) {
    // 4.2" booster stuck in its soft start: running the waveform now paints dark
    // bands. Power-cycle the panel, reconfigure and retry once; if it is still
    // stuck, skip the frame so the panel keeps its image (vendor 2026-10-23).
    const int8_t pe = bus.pins().powerEnable;
    if (pe >= 0) {
      digitalWrite(pe, LOW);
      delay(120);
      digitalWrite(pe, HIGH);
      delay(50);
    }
    bus.reset();
    sendConfig(bus);
    writeOldRam(bus, prev);  // the power cycle lost the controller RAM
    if (!pumpOn(bus, "e39 power-on retry")) return;
  }
  loadLut(bus, gc);
  bus.sendPlaneFlipped(CMD_DTM2, fb, _h, _wb);
  trigger(bus, "e39 refresh");
  park(bus);
}

void Uc8279E39Driver::displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, const uint16_t x,
                                    const uint16_t y, const uint16_t w, const uint16_t h, const bool turnOff) {
  (void)y;
  (void)h;
  (void)turnOff;
  if (w == 0 || x / 8 >= _wb) return;
  const uint16_t x0b = static_cast<uint16_t>(x / 8);
  uint16_t x1b = static_cast<uint16_t>((x + w - 1) / 8);
  if (x1b >= _wb) x1b = static_cast<uint16_t>(_wb - 1);
  const uint16_t bandBytes = static_cast<uint16_t>(x1b - x0b + 1);

  wake(bus);
  const uint8_t start = static_cast<uint8_t>(x0b);
  const uint8_t end = static_cast<uint8_t>(x1b);
  bus.cmdData(CMD_RAM_X_START, &start, 1);
  bus.cmdData(CMD_RAM_X_END, &end, 1);
  // Old RAM: the previous frame's band, or white without one. (The vendor sent the
  // new frame here when there was no previous frame, which leaves DU nothing to do.)
  writeBand(bus, CMD_DTM1, prev, x0b, bandBytes);
  pumpOn(bus, "e39 window power-on");
  loadLut(bus, false);
  writeBand(bus, CMD_DTM2, fb, x0b, bandBytes);
  trigger(bus, "e39 window refresh");
  // Back to the full width for the next full-frame write.
  const uint8_t fullStart = 0;
  const uint8_t fullEnd = static_cast<uint8_t>(_wb - 1);
  bus.cmdData(CMD_RAM_X_START, &fullStart, 1);
  bus.cmdData(CMD_RAM_X_END, &fullEnd, 1);
  park(bus);
}

void Uc8279E39Driver::deepSleep(EpdBus& bus) {
  // A sleeping controller ignores 0x02 and holds BUSY low until the wait times out.
  if (_inDeepSleep) return;
  if (!_warm && !_is42) delay(POWER_OFF_SETTLE_MS);
  // Switch the pump off under control before sleeping, or the stored charge leaks
  // through the panel and fades the image (vendor 2026-08-20).
  bus.cmd(CMD_POF);
  bus.waitBusy("e39 power-off");
  const uint8_t sleepCode = 0xA5;
  bus.cmdData(CMD_DSLP, &sleepCode, 1);
  _inDeepSleep = true;
  _warm = false;
}

PanelDriver& uc8279E39Driver() {
  static Uc8279E39Driver instance;
  return instance;
}

}  // namespace freeink

#endif  // FREEINK_DRIVER_UC8279_E39
