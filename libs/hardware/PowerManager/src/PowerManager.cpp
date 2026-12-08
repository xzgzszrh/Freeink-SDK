#include "PowerManager.h"

#include <Arduino.h>
#include <BoardConfig.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <soc/soc_caps.h>
#if FREEINK_DEVICE_WS397
#include <Axp2101.h>
#endif
#if FREEINK_DEVICE_METALIO_EINK4PLUS
#include <driver/rtc_io.h>
#endif

namespace freeink {
namespace {
int8_t powerPin() { return BoardConfig::ACTIVE.input.power; }
bool powerActiveHigh() { return BoardConfig::ACTIVE.input.powerActiveHigh; }

// Records a deepSleep() abort (see deepSleep()) across the esp_restart() that
// follows it, so the next boot can report it via takeAbortedSleepInfo().
// RTC_NOINIT_ATTR survives esp_restart() (a warm reset, same RTC-memory domain)
// but is garbage on a cold boot -- magic-guarded like main.cpp's silentRebootMagic.
constexpr uint32_t ABORTED_SLEEP_MAGIC = 0x41424f52;  // 'ABOR'

struct AbortedSleepRecord {
  bool aborted;
  int wakeupCause;
  int wakePinLevel;
};
}  // namespace

RTC_NOINIT_ATTR uint32_t abortedSleepMagic;
RTC_NOINIT_ATTR AbortedSleepRecord abortedSleepRecord;

namespace {
// What each deep sleep was armed for (lastSleepArm()), and the Plus's shared-INT retries, across the
// sleeps; magic-guarded like the record above (garbage on a cold boot).
constexpr uint32_t SLEEP_RECORD_MAGIC = 0x534c5052;  // 'SLPR'

struct SleepRecord {
  uint8_t arm;
  uint32_t sharedIntLowSleeps;
};
}  // namespace

RTC_NOINIT_ATTR uint32_t sleepRecordMagic;
RTC_NOINIT_ATTR SleepRecord sleepRecord;

namespace {
SleepRecord& record() {
  if (sleepRecordMagic != SLEEP_RECORD_MAGIC) {
    sleepRecord = SleepRecord{};
    sleepRecordMagic = SLEEP_RECORD_MAGIC;
  }
  return sleepRecord;
}

void noteArm(const PowerManager::SleepArm arm) { record().arm = static_cast<uint8_t>(arm); }

#if FREEINK_DEVICE_METALIO_EINK4PLUS
constexpr const char* kTag = "PowerManager";

// The Plus wakes on GPIO2 low: the TCA9555's INT (the power key, its only input in sleep) wired-AND with
// the SC7A20H's INT1. A line already low would end the sleep at once and every one after it (the device
// never sleeps), so it is armed only once it reads high; otherwise a retry timer is.
bool armSharedIntWake(const PowerManager::SleepArm arm) {
  mplus_prepare_deep_sleep();  // also reads both ports: the expander lets go of INT
  const auto intPin = static_cast<gpio_num_t>(MPLUS_IOEXP_INT_GPIO);
  if (mplus_shared_int_level() == 0 && !mplus_release_shared_int()) {
    ++record().sharedIntLowSleeps;
    ESP_LOGW(kTag, "GPIO2 (shared INT) held low after the expander read and the SC7A20H release: "
                  "not armed, timer wake in %u s (%u so far)",
             static_cast<unsigned>(PowerManager::kSharedIntRetrySeconds),
             static_cast<unsigned>(record().sharedIntLowSleeps));
    esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(PowerManager::kSharedIntRetrySeconds) * 1000000ULL);
    noteArm(PowerManager::SleepArm::IntRetry);
    return true;
  }
  rtc_gpio_pullup_en(intPin);
  rtc_gpio_pulldown_dis(intPin);
  PowerManager::armWakeOnPins(1ULL << MPLUS_IOEXP_INT_GPIO, /*wakeLow=*/true);
  noteArm(arm);
  return true;
}
#endif
}  // namespace

PowerManager::SleepArm PowerManager::lastSleepArm() { return static_cast<SleepArm>(record().arm); }

uint32_t PowerManager::sharedIntLowSleeps() { return record().sharedIntLowSleeps; }

void PowerManager::armWakeOnPins(uint64_t gpioMask, bool wakeLow) {
#if SOC_PM_SUPPORT_EXT1_WAKEUP
  // Xtensa (S3/S2, classic ESP32): RTC ext1. Pins must be RTC GPIOs.
  //
  // The classic ESP32 RTC has no "any low" mode — only ESP_EXT1_WAKEUP_ALL_LOW
  // ("wake when ALL selected pins are low"). For a single wake pin (the common
  // power-button case) ALL_LOW and ANY_LOW are identical; a multi-pin low wake on
  // classic ESP32 fires only when every pin is low. S2/S3 expose ANY_LOW directly.
#if defined(CONFIG_IDF_TARGET_ESP32)
  const esp_sleep_ext1_wakeup_mode_t lowMode = ESP_EXT1_WAKEUP_ALL_LOW;
#else
  const esp_sleep_ext1_wakeup_mode_t lowMode = ESP_EXT1_WAKEUP_ANY_LOW;
#endif
  esp_sleep_enable_ext1_wakeup(gpioMask, wakeLow ? lowMode : ESP_EXT1_WAKEUP_ANY_HIGH);
#elif SOC_GPIO_SUPPORT_DEEPSLEEP_WAKEUP
  // RISC-V (C3/C6/H2): the deep-sleep "gpio" wakeup source.
  esp_deep_sleep_enable_gpio_wakeup(gpioMask, wakeLow ? ESP_GPIO_WAKEUP_GPIO_LOW : ESP_GPIO_WAKEUP_GPIO_HIGH);
#else
#error "FreeInk PowerManager: target has no supported deep-sleep GPIO wakeup source"
#endif
}

bool PowerManager::armPowerButtonWakeup() {
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (BoardConfig::isMetalioEInk4Plus()) {
    // The power key is a TCA9555 input; its press pulls the expander's
    // open-drain INT (LP GPIO2) low. Leave it the only expander input.
    return armSharedIntWake(SleepArm::KeyPress);
  }
#endif
  const int8_t pin = powerPin();
  if (pin < 0) return false;
  const bool activeHigh = powerActiveHigh();

  // Hold the idle level with the opposite pull so the line is defined in sleep.
  pinMode(pin, activeHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
  armWakeOnPins(1ULL << pin, /*wakeLow=*/!activeHigh);
  noteArm(SleepArm::KeyPress);
  return true;
}

bool PowerManager::armPowerButtonReleaseWakeup() {
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (BoardConfig::isMetalioEInk4Plus()) {
    // Read with the key down, the expander's INT fires when it comes up.
    return armSharedIntWake(SleepArm::KeyRelease);
  }
#endif
  const int8_t pin = powerPin();
  if (pin < 0) return false;
  const bool activeHigh = powerActiveHigh();
  pinMode(pin, activeHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
  armWakeOnPins(1ULL << pin, /*wakeLow=*/activeHigh);  // the idle level: the release
  noteArm(SleepArm::KeyRelease);
  return true;
}

bool PowerManager::waitForPowerButtonRelease(const uint32_t maxMs) {
  // Up for kSettleMs in a row: a release that bounces after the wake line was cleared would end the sleep.
  constexpr uint32_t kPollMs = 20;
  constexpr uint32_t kSettleMs = 60;
  bool plus = false;
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  plus = BoardConfig::isMetalioEInk4Plus();
#endif
  const int8_t pin = powerPin();
  if (!plus && pin < 0) return true;
  const bool activeHigh = powerActiveHigh();
  if (!plus) pinMode(pin, activeHigh ? INPUT_PULLDOWN : INPUT_PULLUP);
  const uint32_t start = millis();
  uint32_t upSince = 0;
  bool up = false;
  for (;;) {
    bool down = false;
#if FREEINK_DEVICE_METALIO_EINK4PLUS
    uint8_t keys = 0;
    // A failed expander read counts as up, as before.
    if (plus) down = mplus_try_read_keys(&keys) && (keys & MPLUS_KEY_POWER);
#endif
    if (!plus) down = digitalRead(pin) == (activeHigh ? HIGH : LOW);
    const uint32_t now = millis();
    if (down) {
      up = false;
    } else {
      if (!up) upSince = now;
      up = true;
      if (now - upSince >= kSettleMs) return true;
    }
    if (now - start >= maxMs) return false;
    delay(kPollMs);  // a task delay: the CPU idles between samples
  }
}

namespace {
// Drive a rail-enable pin to `offLevel` and latch it so the level survives deep
// sleep (requires gpio_deep_sleep_hold_en(), done in deepSleep()). gpio_hold_dis
// first: a hold left over from a previous cycle would make the writes no-ops.
void holdRailOff(int8_t pin, uint8_t offLevel) {
  if (pin < 0) return;
  const auto g = static_cast<gpio_num_t>(pin);
  gpio_hold_dis(g);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, offLevel);
  gpio_hold_en(g);
}
}  // namespace

void PowerManager::powerDownRailsForSleep() {
  const auto& b = BoardConfig::ACTIVE;
#if FREEINK_DEVICE_METALIO_EINK4
  if (BoardConfig::isMetalioEInk4()) {
    metalio::setAmplifier(false);
    // Not digitalWrite(): HapticManager's LEDC owns the pad ("IO 44 is not set
    // as GPIO"). Between pulses its cutoff parks the pad on the plain GPIO
    // output, so the output latch low keeps the motor off.
    gpio_set_level(static_cast<gpio_num_t>(metalio::VIBRATION_GPIO), 0);
    // Keep the shared display/SD rail up, as required by the vendor shutdown.
  }
#endif
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (BoardConfig::isMetalioEInk4Plus()) {
    // Panel rails are already down (display deepSleep). Cut the touch
    // controller, then the screen/camera rail and the BT/amp/frontlight rail,
    // in the factory firmware's order.
    mplus_set_amplifier(false);
    mplus_set_motor(false);
    mplus_io_set(MPLUS_IO_TP_RST, false);
    mplus_set_peripheral_rails(false);
  }
#endif
#if FREEINK_DEVICE_WS397
  // The EPD rail is an AXP2101 LDO, not a GPIO, so holdRailOff() below cannot
  // reach it — drop it here or the panel stays powered all through deep sleep.
  axp2101::setEpdPower(false);
#endif
  // Keep RESET defined through deep sleep, but never drive an unpowered panel's
  // input HIGH: on boards with a gated EPD rail (Sticky), that can back-power the
  // controller through its RESET protection diode and turn sleep into a
  // milliamp-level drain. Hold RESET LOW alongside a switched-off rail. Boards
  // whose panel rail remains powered (X4 Pro) keep RESET HIGH so a UC8179 cannot
  // drift out of DSLP and restart its analog booster. EpdBus and XteinkDetect
  // release the hold before issuing a reset pulse on wake.
  const uint8_t resetSleepLevel = b.display.powerEnable >= 0 ? LOW : HIGH;
  holdRailOff(b.display.rst, resetSleepLevel);
  holdRailOff(b.display.powerEnable, LOW);
  // SD enable OFF = the inactive level: LOW for active-high enables, HIGH for the
  // active-low ones (e.g. X4 Pro's GPIO5, which powers the card while held LOW).
  holdRailOff(b.sd.powerEnable, b.sd.powerActiveHigh ? LOW : HIGH);
  holdRailOff(b.touch.powerEnable, b.touch.powerEnableActiveHigh ? LOW : HIGH);
  // The mic enable also carries a polarity flag; OFF is the inactive level.
  holdRailOff(b.mic.enable, b.mic.enableActiveHigh ? LOW : HIGH);
  // A discrete status LED (LedConfig::rgbPins) dark through deep sleep and a power-off
  // that falls back to it on USB: isolated pads float, and a floating channel of a
  // common-anode LED can glow. BoardConfig::holdPowerRails() releases the hold.
  for (const int8_t pin : b.leds.rgbPins) holdRailOff(pin, b.leds.rgbActiveLow ? HIGH : LOW);
}

void PowerManager::deepSleep() {
  esp_sleep_config_gpio_isolate();
#if !SOC_GPIO_SUPPORT_HOLD_SINGLE_IO_IN_DSLP
  // Chips without per-pad deep-sleep hold (C3/S3 era) need the global switch;
  // on C61/S31 each gpio_hold_en() pad already persists through deep sleep.
  gpio_deep_sleep_hold_en();
#endif
  esp_deep_sleep_start();
  // esp_deep_sleep_start() does not return in normal operation -- reaching
  // this line means sleep entry was rejected/aborted by the SoC rather than
  // the next boot being a fresh wake. A busy-loop here draws full-clock
  // current (~20-30mA) indefinitely and never responds to the power button,
  // making an aborted sleep entry indistinguishable from a real drain bug.
  // Record the abort (RTC_NOINIT_ATTR survives the reset below) so the next
  // boot can report it via takeAbortedSleepInfo(), then reset for real via
  // esp_restart() -- itself [[noreturn]], satisfying this function's contract.
  const int8_t pin = powerPin();
  abortedSleepRecord.aborted = true;
  abortedSleepRecord.wakeupCause = static_cast<int>(esp_sleep_get_wakeup_cause());
  abortedSleepRecord.wakePinLevel = pin >= 0 ? digitalRead(pin) : -1;
  abortedSleepMagic = ABORTED_SLEEP_MAGIC;
  esp_restart();
}

void PowerManager::deepSleepUntilPowerButton() {
  if (waitForPowerButtonRelease()) {
    armPowerButtonWakeup();
  } else {
    // Held for kReleaseWaitMs (a bag, a case lid): sleep now and wake on the release, which goes back to
    // sleep (lastSleepArm() == KeyRelease), instead of waiting at full clock for as long as it is pressed.
    armPowerButtonReleaseWakeup();
  }
  deepSleep();
}

PowerManager::AbortedSleepInfo PowerManager::takeAbortedSleepInfo() {
  AbortedSleepInfo info;
  if (abortedSleepMagic == ABORTED_SLEEP_MAGIC && abortedSleepRecord.aborted) {
    info.aborted = true;
    info.wakeupCause = abortedSleepRecord.wakeupCause;
    info.wakePinLevel = abortedSleepRecord.wakePinLevel;
  }
  // Clear so a stale record doesn't get reported again on a later boot, and
  // re-stamp the magic so an uninitialized cold-boot read still reports false
  // rather than following a garbage `aborted` bit.
  abortedSleepRecord.aborted = false;
  abortedSleepMagic = ABORTED_SLEEP_MAGIC;
  return info;
}

}  // namespace freeink
