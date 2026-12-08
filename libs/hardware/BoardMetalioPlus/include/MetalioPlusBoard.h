#pragma once

// Metalio E-Ink 4 Plus (ESP32-S31) board support.
//
// One I2C bus (SDA0/SCL1) carries the TCA9555 expander, the TPS65185 panel
// PMIC, the FT6336U touch controller, the BQ27220 gauge, the CX25601N charger,
// the PCF8563 RTC and the SC7A20H accelerometer. Arduino's Wire owns the bus;
// this module adds native ESP-IDF i2c_master devices to the same bus handle, so
// Wire-based drivers and the IDF code here serialize on one controller.
//
// Expander indices: 0..7 are P0.0..P0.7, 8..15 are P1.0..P1.7.
//
// The API is plain C so the EPDiy board definition (C) can drive the panel
// power rails through it.

#include <esp_err.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// --- ESP32-S31 GPIOs ---------------------------------------------------------
#define MPLUS_I2C_SDA 0
#define MPLUS_I2C_SCL 1
#define MPLUS_I2C_HZ 100000     // BQ27220 clock-stretches; the factory firmware runs 100 kHz
#define MPLUS_IOEXP_INT_GPIO 2  // TCA9555 INT, wire-ANDed with SC7A20H INT1 (open drain, low)
#define MPLUS_EPD_XSTL_GPIO 4
#define MPLUS_TOUCH_INT_GPIO 5
#define MPLUS_FL_COOL_GPIO 6
#define MPLUS_FL_WARM_GPIO 7
#define MPLUS_EPD_D0_GPIO 8  // D0..D7 = GPIO8..15 (S31 LCD_DATA IOMUX pads)
#define MPLUS_EPD_XCL_GPIO 16
#define MPLUS_EPD_XLE_GPIO 17
#define MPLUS_EPD_XOE_GPIO 18
#define MPLUS_EPD_MODE_GPIO 19
#define MPLUS_SD_D0_GPIO 20
#define MPLUS_SD_D1_GPIO 21
#define MPLUS_SD_D2_GPIO 22
#define MPLUS_SD_D3_GPIO 23
#define MPLUS_SD_CLK_GPIO 24
#define MPLUS_SD_CMD_GPIO 25
#define MPLUS_EPD_SPV_GPIO 35
#define MPLUS_ANA_SW_GPIO 36  // high = USB to USB-Serial/JTAG; low = HS OTG PHY (USB drive)
#define MPLUS_EPD_BORDER_GPIO 37
#define MPLUS_BT_UART_RX_GPIO 38
#define MPLUS_BT_UART_TX_GPIO 39
#define MPLUS_EPD_CKV_GPIO 40
#define MPLUS_I2S_BCLK_GPIO 42
#define MPLUS_I2S_WS_GPIO 43
#define MPLUS_I2S_DOUT_GPIO 44
#define MPLUS_I2S_DIN_GPIO 45
#define MPLUS_BOOT_GPIO 61

// --- I2C addresses -----------------------------------------------------------
#define MPLUS_ADDR_TCA9555 0x20
#define MPLUS_ADDR_FT6336U 0x38
#define MPLUS_ADDR_BQ27220 0x55
#define MPLUS_ADDR_PCF8563 0x51
#define MPLUS_ADDR_SC7A20H 0x19
#define MPLUS_ADDR_TPS65185 0x68
#define MPLUS_ADDR_CX25601N 0x6B

// --- TCA9555 pin map ---------------------------------------------------------
#define MPLUS_IO_TPS_VCOM_CTRL 0
#define MPLUS_IO_TPS_PWRUP 1
#define MPLUS_IO_TPS_WAKEUP 2
#define MPLUS_IO_MOTOR 3       // vibration motor, active high
#define MPLUS_IO_PA_EN 4       // NS4150B speaker amp, active high
#define MPLUS_IO_CAM_SCR_EN 5  // screen/camera rail, active high
#define MPLUS_IO_TPS_PWR_GOOD 7
#define MPLUS_IO_VOL_UP 8      // active low
#define MPLUS_IO_VOL_DOWN 9    // active low
#define MPLUS_IO_TP_RST 10     // touch reset / power, active high
#define MPLUS_IO_PWR_PULSE 11  // power-IC shutdown pulse
#define MPLUS_IO_VOUT_EN 12    // BT + amp + frontlight driver rail, active high
#define MPLUS_IO_RTC_INT 14    // PCF8563 INT, active low
#define MPLUS_IO_POWER_KEY 15  // active low

#define MPLUS_KEY_VOL_UP (1u << 0)
#define MPLUS_KEY_VOL_DOWN (1u << 1)
#define MPLUS_KEY_POWER (1u << 2)
#define MPLUS_KEY_BOOT (1u << 3)

// Panel common voltage in mV (absolute value; the panel runs at -1.2 V).
#define MPLUS_EPD_VCOM_MV 1200

// Bring up the shared I2C bus and the expander. Idempotent; safe to call from
// every consumer that needs the board (holdPowerRails, display, input).
bool mplus_board_begin(void);
bool mplus_board_ready(void);

// i2c_master bus handle (i2c_master_bus_handle_t) shared with Wire, or NULL.
void* mplus_i2c_bus(void);

// --- TCA9555 -----------------------------------------------------------------
// Drive one expander output; unrelated outputs keep their latched level.
bool mplus_io_set(uint8_t io, bool high);
// Update several Port 0 outputs at once (`mask` selects bits, `bits` their levels).
bool mplus_io_p0_update(uint8_t mask, uint8_t bits);
// Read an expander input port (0 or 1). Also clears the expander's INT.
bool mplus_io_read_port(uint8_t port, uint8_t* value);
// True when the TPS65185 PWR_GOOD line (P0.7) is high.
bool mplus_tps_power_good(void);
// Debounce-free snapshot of the physical keys as MPLUS_KEY_* bits (1 = pressed).
uint8_t mplus_read_keys(void);
// Same snapshot (including BOOT on failure); false = no expander sample.
bool mplus_try_read_keys(uint8_t* keys);
// The expander keys (MPLUS_KEY_* without BOOT) as mplus_board_begin() first read them - the start of
// setup(), the earliest sample of a press that woke the chip; false = no such read.
bool mplus_boot_keys(uint8_t* keys);
// Block until the expander raises INT (key/RTC change) or the timeout expires.
bool mplus_io_wait_irq(uint32_t timeoutMs);

// --- TPS65185 ----------------------------------------------------------------
esp_err_t mplus_tps_probe(void);
esp_err_t mplus_tps_write(uint8_t reg, uint8_t value);
esp_err_t mplus_tps_read(uint8_t reg, uint8_t* value);

// --- Board functions ---------------------------------------------------------
void mplus_touch_reset(void);
// Confirms the latch write; false leaves the hardware state unknown.
// Task context only; bounded lock wait and I2C transaction, safe for timer tasks.
bool mplus_set_motor(bool on);
void mplus_set_amplifier(bool on);
void mplus_set_usb_drive_path(bool usbDrive);
// Gate the rails that sleep cuts (screen/camera P0.5, then BT/amp/frontlight P1.4).
void mplus_set_peripheral_rails(bool on);
// Prepare the expander for deep sleep: TPS lines low, everything else driven
// to its idle level, and only the power key left as an input so INT (GPIO2)
// can wake the chip.
void mplus_prepare_deep_sleep(void);
// GPIO2 (the shared INT line) now: 1 released, 0 held low by the expander or the SC7A20H.
int mplus_shared_int_level(void);
// Let go of the shared INT line before deep sleep, as the vendor's SilenceSharedInt() does but never
// push-pull: the SC7A20H with nothing routed to INT1, INT1 open drain / active low, a latched event read
// off, sampling stopped without power-down; then both expander ports read (that releases the TCA9555's
// INT). True when GPIO2 then reads high.
bool mplus_release_shared_int(void);
// Ask the power IC to cut the battery. Returns only if power stays on (USB).
void mplus_power_off(void);

#ifdef __cplusplus
}
#endif
