#pragma once

// Metalio E-Ink4-Plus panel board for the EPDiy core.
//
// From freeink-sdk (https://github.com/Free-Ink/freeink-sdk, MIT, FreeInk SDK
// Contributors), libs/hardware/MetalioPlusBoard at fa39f60f (PR #166, Aryeh95 /
// Justin Mitchell). BoBoOS: the TCA9555 and the TPS65185 are reached through
// this library's mplus_* API (MetalioPlusBoard.h), which owns the expander for
// the whole firmware (audio, haptics and keys share it), instead of upstream's
// Wire-based MetalioEInk4PlusBoard.h.
//
// The panel has no controller: the S31 LCD peripheral clocks the source data,
// and a TPS65185 makes the panel rails. Pins follow the vendor's rev 1.3/1.4
// config.h (XSTL on GPIO4, MODE on GPIO19).

#include <MetalioPlusBoard.h>
#include <stdint.h>

extern "C" {
#include <epd_board.h>
}

namespace freeink {
namespace metalioplus {

constexpr uint8_t TPS65185_ADDR = MPLUS_ADDR_TPS65185;
constexpr int DEFAULT_VCOM_MV = MPLUS_EPD_VCOM_MV;

// EPDiy board definition. Pass it to epd_init() with the E0470A14_AF display.
const EpdBoardDefinition& epdBoard();

// True after the last epd_poweron() brought the TPS65185 rails up.
bool panelPowerGood();

}  // namespace metalioplus
}  // namespace freeink
