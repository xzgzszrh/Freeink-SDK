#pragma once

namespace freeink {
namespace metalioplus {

// The vendor firmware's user setting 黑色深度 ("black depth"), Metalio-E-INK4-Plus
// v2.0.77: main/display/epd_refresh.cc kBlackDepthMv {1200, 1600, 2000} (default,
// medium, strong; absolute millivolts of the negative VCOM) and main/display/README.md
// "黑色深度". Those three are the only values accepted at run time. The target lives
// in RAM; the power-up sequence writes TPS65185 VCOM1/VCOM2 (PROG bit clear) on the
// next refresh, so nothing is ever programmed into the PMIC's EEPROM. The application
// keeps the user's choice and re-applies it at every boot.
//
// BoBoOS 2.6 (R6): five levels, the vendor's 1.2-1.6 V range in 0.1 V steps (the
// user's decision; the TPS65185 VCOM register has 10 mV resolution). 2.0 V, the
// v2.0.77 "strong" preset, is no longer accepted; the application migrates a
// stored "strong" to 1.6 V. Index 0 stays the board default.
constexpr int BLACK_DEPTH_COUNT = 5;
constexpr int BLACK_DEPTH_MV[BLACK_DEPTH_COUNT] = {1200, 1300, 1400, 1500, 1600};
constexpr bool validBlackDepthMv(int mv) {
  for (int i = 0; i < BLACK_DEPTH_COUNT; ++i)
    if (mv == BLACK_DEPTH_MV[i]) return true;
  return false;
}

// Caller serializes with screen updates. Target in RAM, not a measurement:
// the existing power-on sequence writes VCOM1/2 on the next refresh.
int panelVcomTargetMv();
int panelVcomDefaultMv();
// One of BLACK_DEPTH_MV; anything else is refused (returns false, target unchanged).
bool requestPanelVcom(int mv);

}  // namespace metalioplus
}  // namespace freeink
