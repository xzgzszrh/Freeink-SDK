#include "MetalioPlusBoard.h"

#include <Wire.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp32-hal-i2c.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <atomic>

namespace {

constexpr const char* TAG = "mplus";

// TCA9555 registers (one per port; port 1 is reg + 1).
constexpr uint8_t REG_INPUT = 0x00;
constexpr uint8_t REG_OUTPUT = 0x02;
constexpr uint8_t REG_CONFIG = 0x06;  // 1 = input

constexpr uint8_t bitOf(uint8_t io) { return static_cast<uint8_t>(1u << (io & 7u)); }
constexpr uint8_t portOf(uint8_t io) { return static_cast<uint8_t>(io >> 3); }

constexpr uint8_t P0_OUTPUTS = bitOf(MPLUS_IO_TPS_VCOM_CTRL) | bitOf(MPLUS_IO_TPS_PWRUP) | bitOf(MPLUS_IO_TPS_WAKEUP) |
                               bitOf(MPLUS_IO_MOTOR) | bitOf(MPLUS_IO_PA_EN) | bitOf(MPLUS_IO_CAM_SCR_EN);
constexpr uint8_t P1_OUTPUTS = bitOf(MPLUS_IO_TP_RST) | bitOf(MPLUS_IO_PWR_PULSE) | bitOf(MPLUS_IO_VOUT_EN);
constexpr uint8_t P1_KEYS = bitOf(MPLUS_IO_VOL_UP) | bitOf(MPLUS_IO_VOL_DOWN) | bitOf(MPLUS_IO_POWER_KEY);

i2c_master_bus_handle_t g_bus = nullptr;
i2c_master_dev_handle_t g_tca = nullptr;
i2c_master_dev_handle_t g_tps = nullptr;
i2c_master_dev_handle_t g_imu = nullptr;  // SC7A20H, only for mplus_release_shared_int()
SemaphoreHandle_t g_ioLock = nullptr;  // guards the output latches below
SemaphoreHandle_t g_irqSem = nullptr;
std::atomic<bool> g_ready{false};
uint8_t g_out[2] = {bitOf(MPLUS_IO_CAM_SCR_EN), bitOf(MPLUS_IO_TP_RST) | bitOf(MPLUS_IO_VOUT_EN)};
// Desired latches are not proof of the device state after a failed transfer.
bool g_outDirty[2] = {true, true};
// Port 1 as the first configureExpander() read it: the keys at the start of setup(), for a wake check
// that comes later (mplus_boot_keys()).
uint8_t g_bootP1 = 0xFF;
bool g_bootP1Valid = false;

// Generous per-transaction timeout: the BQ27220 on this bus may stretch SCL for ms.
constexpr int I2C_TIMEOUT_MS = 50;

const gpio_num_t kHeldPins[] = {
    GPIO_NUM_8,  GPIO_NUM_9,  GPIO_NUM_10, GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_15, GPIO_NUM_16,
    GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_19, GPIO_NUM_4,  GPIO_NUM_35, GPIO_NUM_40, GPIO_NUM_37, GPIO_NUM_20, GPIO_NUM_21,
    GPIO_NUM_22, GPIO_NUM_23, GPIO_NUM_24, GPIO_NUM_25, GPIO_NUM_0,  GPIO_NUM_1,  GPIO_NUM_6,  GPIO_NUM_7,
};

class IoLock {
 public:
  explicit IoLock(TickType_t timeout = portMAX_DELAY)
      : locked_(g_ioLock && xSemaphoreTakeRecursive(g_ioLock, timeout) == pdTRUE) {}
  ~IoLock() {
    if (locked_) xSemaphoreGiveRecursive(g_ioLock);
  }
  explicit operator bool() const { return locked_; }

 private:
  bool locked_;
};

esp_err_t tcaWrite(uint8_t reg, uint8_t value) {
  const uint8_t buf[2] = {reg, value};
  return i2c_master_transmit(g_tca, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t tcaRead(uint8_t reg, uint8_t* value) {
  return i2c_master_transmit_receive(g_tca, &reg, 1, value, 1, I2C_TIMEOUT_MS);
}

esp_err_t writeLatch(uint8_t port) {
  const esp_err_t result = tcaWrite(REG_OUTPUT + port, g_out[port]);
  g_outDirty[port] = result != ESP_OK;
  return result;
}

bool updateLatch(uint8_t port, uint8_t mask, uint8_t bits) {
  const uint8_t prev = g_out[port];
  g_out[port] = static_cast<uint8_t>((prev & ~mask) | (bits & mask));
  if (g_out[port] == prev && !g_outDirty[port]) return true;
  return writeLatch(port) == ESP_OK;
}

// A peripheral that lost power mid-transfer can hold SDA low; clock it free
// before the controller claims the pins.
void recoverBus() {
  const gpio_config_t conf = {
      .pin_bit_mask = (1ULL << MPLUS_I2C_SDA) | (1ULL << MPLUS_I2C_SCL),
      .mode = GPIO_MODE_INPUT_OUTPUT_OD,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  gpio_config(&conf);
  gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SDA), 1);
  gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SCL), 1);
  esp_rom_delay_us(20);
  for (int i = 0; i < 9 && gpio_get_level(static_cast<gpio_num_t>(MPLUS_I2C_SDA)) == 0; ++i) {
    gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SCL), 0);
    esp_rom_delay_us(5);
    gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SCL), 1);
    esp_rom_delay_us(5);
  }
  // STOP condition.
  gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SDA), 0);
  esp_rom_delay_us(5);
  gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SCL), 1);
  esp_rom_delay_us(5);
  gpio_set_level(static_cast<gpio_num_t>(MPLUS_I2C_SDA), 1);
  esp_rom_delay_us(5);
  gpio_reset_pin(static_cast<gpio_num_t>(MPLUS_I2C_SDA));
  gpio_reset_pin(static_cast<gpio_num_t>(MPLUS_I2C_SCL));
}

i2c_master_dev_handle_t addDevice(uint8_t addr) {
  i2c_device_config_t cfg = {};
  cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  cfg.device_address = addr;
  cfg.scl_speed_hz = MPLUS_I2C_HZ;
  i2c_master_dev_handle_t dev = nullptr;
  if (i2c_master_bus_add_device(g_bus, &cfg, &dev) != ESP_OK) return nullptr;
  return dev;
}

void IRAM_ATTR ioexpIsr(void*) {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(g_irqSem, &woken);
  if (woken == pdTRUE) portYIELD_FROM_ISR();
}

bool configureExpander() {
  // Latch safe levels before switching pins to outputs: no shutdown pulse, no
  // motor or amp, TPS asleep, rails on.
  if (writeLatch(0) != ESP_OK || writeLatch(1) != ESP_OK) return false;
  if (tcaWrite(REG_CONFIG + 0, static_cast<uint8_t>(~P0_OUTPUTS)) != ESP_OK) return false;
  if (tcaWrite(REG_CONFIG + 1, static_cast<uint8_t>(~P1_OUTPUTS)) != ESP_OK) return false;
  uint8_t dummy;
  tcaRead(REG_INPUT + 0, &dummy);  // reading both ports releases a stale INT
  uint8_t p1 = 0xFF;
  if (tcaRead(REG_INPUT + 1, &p1) == ESP_OK && !g_bootP1Valid) {
    g_bootP1 = p1;
    g_bootP1Valid = true;
  }
  return true;
}

}  // namespace

extern "C" {

bool mplus_board_begin(void) {
  if (g_ready.load()) return true;
  static std::atomic<bool> starting{false};
  bool expected = false;
  if (!starting.compare_exchange_strong(expected, true)) {
    while (!g_ready.load() && starting.load()) vTaskDelay(1);
    return g_ready.load();
  }

  // Deep-sleep pad holds survive a CPU reset; a held-low parallel bus stops the
  // TPS65185 from starting its boost converters.
  for (const gpio_num_t pin : kHeldPins) gpio_hold_dis(pin);

  if (!g_ioLock) g_ioLock = xSemaphoreCreateRecursiveMutex();
  if (!g_irqSem) g_irqSem = xSemaphoreCreateBinary();
  if (!g_ioLock || !g_irqSem) {
    ESP_LOGE(TAG, "board synchronization allocation failed");
    starting = false;
    return false;
  }

  recoverBus();
  if (!Wire.begin(MPLUS_I2C_SDA, MPLUS_I2C_SCL, MPLUS_I2C_HZ)) {
    ESP_LOGE(TAG, "I2C bus start failed");
    starting = false;
    return false;
  }
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  g_bus = static_cast<i2c_master_bus_handle_t>(i2cBusHandle(0));
  if (!g_bus) {
    ESP_LOGE(TAG, "no i2c_master bus handle");
    starting = false;
    return false;
  }
  g_tca = addDevice(MPLUS_ADDR_TCA9555);
  g_tps = addDevice(MPLUS_ADDR_TPS65185);
  if (!g_tca || !g_tps) {
    ESP_LOGE(TAG, "i2c device add failed");
    starting = false;
    return false;
  }

  bool expanderOk = false;
  for (int attempt = 0; attempt < 3 && !expanderOk; ++attempt) {
    IoLock lock;
    expanderOk = configureExpander();
    if (!expanderOk) vTaskDelay(pdMS_TO_TICKS(10));
  }
  if (!expanderOk) {
    ESP_LOGE(TAG, "TCA9555 not responding at 0x%02X", MPLUS_ADDR_TCA9555);
    starting = false;
    return false;
  }
  // Rails came up with the latch writes above; let them settle before the
  // panel PMIC or touch controller is touched.
  vTaskDelay(pdMS_TO_TICKS(80));

  mplus_set_usb_drive_path(false);

  const gpio_config_t intConf = {
      .pin_bit_mask = 1ULL << MPLUS_IOEXP_INT_GPIO,
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_NEGEDGE,
  };
  gpio_config(&intConf);
  const esp_err_t isr = gpio_install_isr_service(ESP_INTR_FLAG_EDGE);
  if (isr == ESP_OK || isr == ESP_ERR_INVALID_STATE) {
    gpio_isr_handler_add(static_cast<gpio_num_t>(MPLUS_IOEXP_INT_GPIO), ioexpIsr, nullptr);
  }

  const gpio_config_t bootConf = {
      .pin_bit_mask = 1ULL << MPLUS_BOOT_GPIO,
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_DISABLE,
  };
  gpio_config(&bootConf);

  g_ready = true;
  ESP_LOGI(TAG, "board ready (TCA9555 0x%02X, I2C %d Hz)", MPLUS_ADDR_TCA9555, MPLUS_I2C_HZ);
  return true;
}

bool mplus_board_ready(void) { return g_ready.load(); }

void* mplus_i2c_bus(void) { return g_bus; }

bool mplus_io_set(uint8_t io, bool high) {
  if (!g_ready.load() || io > 15) return false;
  IoLock lock;
  return lock && updateLatch(portOf(io), bitOf(io), high ? bitOf(io) : 0);
}

bool mplus_io_p0_update(uint8_t mask, uint8_t bits) {
  if (!g_ready.load()) return false;
  IoLock lock;
  return lock && updateLatch(0, mask, bits);
}

bool mplus_io_read_port(uint8_t port, uint8_t* value) {
  if (!g_ready.load() || port > 1 || !value) return false;
  return tcaRead(REG_INPUT + port, value) == ESP_OK;
}

bool mplus_tps_power_good(void) {
  uint8_t p0 = 0;
  return mplus_io_read_port(0, &p0) && (p0 & bitOf(MPLUS_IO_TPS_PWR_GOOD)) != 0;
}

bool mplus_try_read_keys(uint8_t* out) {
  uint8_t keys = 0;
  uint8_t p1 = 0xFF;
  const bool ok = mplus_io_read_port(1, &p1);
  if (ok) {
    if (!(p1 & bitOf(MPLUS_IO_VOL_UP))) keys |= MPLUS_KEY_VOL_UP;
    if (!(p1 & bitOf(MPLUS_IO_VOL_DOWN))) keys |= MPLUS_KEY_VOL_DOWN;
    if (!(p1 & bitOf(MPLUS_IO_POWER_KEY))) keys |= MPLUS_KEY_POWER;
  }
  if (gpio_get_level(static_cast<gpio_num_t>(MPLUS_BOOT_GPIO)) == 0) keys |= MPLUS_KEY_BOOT;
  *out = keys;
  return ok;
}

bool mplus_boot_keys(uint8_t* out) {
  uint8_t keys = 0;
  if (g_bootP1Valid) {
    if (!(g_bootP1 & bitOf(MPLUS_IO_VOL_UP))) keys |= MPLUS_KEY_VOL_UP;
    if (!(g_bootP1 & bitOf(MPLUS_IO_VOL_DOWN))) keys |= MPLUS_KEY_VOL_DOWN;
    if (!(g_bootP1 & bitOf(MPLUS_IO_POWER_KEY))) keys |= MPLUS_KEY_POWER;
  }
  *out = keys;
  return g_bootP1Valid;
}

uint8_t mplus_read_keys(void) {
  uint8_t keys;
  mplus_try_read_keys(&keys);
  return keys;
}

bool mplus_io_wait_irq(uint32_t timeoutMs) {
  if (!g_irqSem) {
    vTaskDelay(pdMS_TO_TICKS(timeoutMs ? timeoutMs : 1));
    return false;
  }
  return xSemaphoreTake(g_irqSem, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

esp_err_t mplus_tps_probe(void) {
  if (!g_bus) return ESP_ERR_INVALID_STATE;
  return i2c_master_probe(g_bus, MPLUS_ADDR_TPS65185, I2C_TIMEOUT_MS);
}

esp_err_t mplus_tps_write(uint8_t reg, uint8_t value) {
  if (!g_tps) return ESP_ERR_INVALID_STATE;
  const uint8_t buf[2] = {reg, value};
  return i2c_master_transmit(g_tps, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t mplus_tps_read(uint8_t reg, uint8_t* value) {
  if (!g_tps) return ESP_ERR_INVALID_STATE;
  return i2c_master_transmit_receive(g_tps, &reg, 1, value, 1, I2C_TIMEOUT_MS);
}

void mplus_touch_reset(void) {
  // FT6336U: reset low >= 5 ms, then >= 300 ms before the first register access.
  mplus_io_set(MPLUS_IO_TP_RST, false);
  vTaskDelay(pdMS_TO_TICKS(10));
  mplus_io_set(MPLUS_IO_TP_RST, true);
  vTaskDelay(pdMS_TO_TICKS(300));
}

bool mplus_set_motor(bool on) {
  if (!g_ready.load()) return false;
  // The shared timer task must not wait indefinitely behind panel/rail users.
  IoLock lock(0);
  return lock && updateLatch(0, bitOf(MPLUS_IO_MOTOR), on ? bitOf(MPLUS_IO_MOTOR) : 0);
}

void mplus_set_amplifier(bool on) { mplus_io_set(MPLUS_IO_PA_EN, on); }

void mplus_set_usb_drive_path(bool usbDrive) {
  static bool configured = false;
  const auto pin = static_cast<gpio_num_t>(MPLUS_ANA_SW_GPIO);
  if (!configured) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    configured = true;
  }
  gpio_set_level(pin, usbDrive ? 0 : 1);
}

void mplus_set_peripheral_rails(bool on) {
  if (on) {
    mplus_io_set(MPLUS_IO_VOUT_EN, true);
    mplus_io_set(MPLUS_IO_CAM_SCR_EN, true);
  } else {
    mplus_io_set(MPLUS_IO_CAM_SCR_EN, false);
    mplus_io_set(MPLUS_IO_VOUT_EN, false);
  }
}

void mplus_prepare_deep_sleep(void) {
  if (!g_ready.load()) return;
  IoLock lock;
  // Port 0: TPS asleep, motor and amp off, every pin an output so nothing floats.
  g_out[0] = static_cast<uint8_t>(g_out[0] & bitOf(MPLUS_IO_CAM_SCR_EN));
  writeLatch(0);
  tcaWrite(REG_CONFIG + 0, 0x00);
  // Port 1: rails as latched, keys driven to their idle-high level, then only
  // the power key returns to input so its press pulls INT (GPIO2) low.
  g_out[1] = static_cast<uint8_t>((g_out[1] & (bitOf(MPLUS_IO_TP_RST) | bitOf(MPLUS_IO_VOUT_EN))) | P1_KEYS |
                                  bitOf(MPLUS_IO_RTC_INT));
  writeLatch(1);
  tcaWrite(REG_CONFIG + 1, bitOf(MPLUS_IO_POWER_KEY));
  uint8_t dummy;
  tcaRead(REG_INPUT + 0, &dummy);
  tcaRead(REG_INPUT + 1, &dummy);
}

int mplus_shared_int_level(void) { return gpio_get_level(static_cast<gpio_num_t>(MPLUS_IOEXP_INT_GPIO)); }

bool mplus_release_shared_int(void) {
  if (!g_ready.load()) return mplus_shared_int_level() != 0;
  IoLock lock;
  if (!g_imu) {
    const uint8_t addrs[] = {MPLUS_ADDR_SC7A20H, 0x18};  // SA0 high on the boards seen; low is the alternate
    for (const uint8_t addr : addrs) {
      if (i2c_master_probe(g_bus, addr, I2C_TIMEOUT_MS) != ESP_OK) continue;
      g_imu = addDevice(addr);
      break;
    }
  }
  if (g_imu) {
    // The vendor's WriteSilenceRegs() (sc7a20h.cc) minus its push-pull CTRL6: no AOI1 event, nothing routed
    // to INT1, no latch, INT1 open drain / active low; INT1_SRC read to drop a latched event; then ODR 1 Hz
    // with X/Y/Z off ("not power-down: it can clamp the shared INT", the vendor's note).
    const uint8_t silence[][2] = {{0x30, 0x00}, {0x22, 0x00}, {0x24, 0x00}, {0x25, 0x03}};
    for (const auto& w : silence) i2c_master_transmit(g_imu, w, sizeof(w), I2C_TIMEOUT_MS);
    const uint8_t srcReg = 0x31;
    uint8_t src = 0;
    i2c_master_transmit_receive(g_imu, &srcReg, 1, &src, 1, I2C_TIMEOUT_MS);
    const uint8_t quiet[2] = {0x20, 0x10};
    i2c_master_transmit(g_imu, quiet, sizeof(quiet), I2C_TIMEOUT_MS);
  }
  uint8_t dummy;
  tcaRead(REG_INPUT + 0, &dummy);  // reading both ports releases the expander's INT
  tcaRead(REG_INPUT + 1, &dummy);
  esp_rom_delay_us(500);  // the line's pull-up recharging it
  return mplus_shared_int_level() != 0;
}

void mplus_power_off(void) {
  // The power IC latches off after a train of pulses on P1.3; on USB power it
  // may stay on, in which case the caller falls back to deep sleep.
  mplus_set_amplifier(false);
  mplus_set_motor(false);
  for (int i = 0; i < 15; ++i) {
    mplus_io_set(MPLUS_IO_PWR_PULSE, true);
    vTaskDelay(pdMS_TO_TICKS(100));
    mplus_io_set(MPLUS_IO_PWR_PULSE, false);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

}  // extern "C"
