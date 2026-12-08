#include "HapticManager.h"

#include <BoardConfig.h>

#if FREEINK_CAP_HAPTIC
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <atomic>

#if CONFIG_IDF_TARGET_ESP32S3
#include "HapticCutoff.h"
#endif

namespace freeink {
namespace {
constexpr uint8_t kOffRetries = 3;
constexpr uint64_t kOffRetryUs = 20000;
struct State {
  SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
  esp_timer_handle_t timer = nullptr;
  BoardConfig::HapticConfig config{};
  HapticManager::Step steps[HapticManager::kMaxPatternSteps]{};
  size_t count = 0;
  uint16_t repeats = 0;
  uint64_t patternUs = 0;
  int64_t startedAt = 0;
  int64_t callbackAt = 0;
  int64_t lastReportAt = 0;
  uint32_t lateCallbacks = 0;
  uint32_t maxCallbackLateUs = 0;
  uint32_t outputFailures = 0;
  std::atomic<uint32_t> busyDrops{0};
  bool begun = false;
  bool playing = false;
  bool offPending = false;
  uint8_t offRetries = 0;
  std::atomic<bool> stopRequested{false};
  std::atomic<uint8_t> lockRetries{kOffRetries};
  bool enabled = true;
  uint8_t gain = 255;
  uint8_t stepIntensity = 0;
};

// Singleton lifetime: timer callbacks never refer to a destroyed consumer object.
// Keep the timer/mutex across end()/begin(); end() releases the PWM channel.
State& state() {
  static State s;
  return s;
}

bool stopLocked(State& s);

class Lock {
 public:
  explicit Lock(State& s, uint32_t wait = portMAX_DELAY) : state_(s), mutex_(s.mutex) {
    locked_ = mutex_ && xSemaphoreTake(mutex_, wait) == pdTRUE;
  }
  ~Lock() {
    if (!locked_) return;
    // A callback can exhaust its nonblocking lock retries while this owner is
    // in an output driver. Drain cancellation before releasing ownership.
    if (state_.stopRequested && !state_.offPending) stopLocked(state_);
    xSemaphoreGive(mutex_);
    // stop() can latch after that check while its own nonblocking take fails.
    // Retry once without waiting; otherwise the next owner or callback drains it.
    if (!state_.stopRequested || xSemaphoreTake(mutex_, 0) != pdTRUE) return;
    if (state_.stopRequested && !state_.offPending) stopLocked(state_);
    xSemaphoreGive(mutex_);
  }
  explicit operator bool() const { return locked_; }

 private:
  State& state_;
  SemaphoreHandle_t mutex_;
  bool locked_;
};

uint32_t duty(const State& s, uint8_t level) {
  const uint32_t scaled = (uint32_t(level) * s.gain + 127) / 255;
  return s.config.activeHigh ? scaled : 255 - scaled;
}

#if FREEINK_DEVICE_METALIO_EINK4PLUS
// The Plus motor is an on/off TCA9555 output (P0.3); any audible step drives it.
bool expanderMotor() { return BoardConfig::isMetalioEInk4Plus(); }
#else
constexpr bool expanderMotor() { return false; }
#endif

bool writeOutput(State& s, uint8_t level, int64_t deadlineUs) {
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (expanderMotor()) {
    const bool on = (uint32_t(level) * s.gain + 127) / 255 > 0;
    const bool written = mplus_set_motor(on);
    return written && !s.stopRequested && (!on || esp_timer_get_time() < deadlineUs);
  }
#endif
#if CONFIG_IDF_TARGET_ESP32S3
  // Gate OFF before any possibly blocking LEDC call. Reconnect only after
  // arming a separate IRAM deadline, and never after the step has expired.
  const uint32_t generation = haptic_cutoff::prepare();
  if (!level || !s.gain) return true;
  if (!ledcWrite(s.config.gpio, duty(s, level))) {
    ledcDetach(s.config.gpio);
    s.begun = false;
    return false;
  }
  if (s.stopRequested) return false;
  return haptic_cutoff::start(deadlineUs, generation);
#else
  (void)deadlineUs;
  return ledcWrite(s.config.gpio, duty(s, level));
#endif
}

bool off(State& s) {
  if (!s.begun && !s.offPending) return true;
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (expanderMotor()) {
    s.offPending = !mplus_set_motor(false);
    if (s.offPending) ++s.outputFailures;
    return !s.offPending;
  }
#endif
#if CONFIG_IDF_TARGET_ESP32S3
  // Physical OFF does not enter Arduino/LEDC, wait for a fade, or allocate.
  haptic_cutoff::stop();
#else
  if (!ledcWrite(s.config.gpio, s.config.activeHigh ? 0 : 255)) {
    // If PWM ownership was lost, leave a plain inactive GPIO instead.
    ledcDetach(s.config.gpio);
    pinMode(s.config.gpio, OUTPUT);
    digitalWrite(s.config.gpio, s.config.activeHigh ? LOW : HIGH);
    s.begun = false;
  }
#endif
  s.offPending = false;
  return true;
}

void scheduleOffRetry(State& s) {
  // One bounded I2C attempt per callback, never a retry loop on ESP_TIMER_TASK.
  // Keep the fault latched even if the timer cannot be armed or retries run out.
  if (s.offRetries && esp_timer_start_once(s.timer, kOffRetryUs) == ESP_OK) return;
  s.offRetries = 0;
  // The task-context diagnostic snapshot reports the latched OFF fault.
}

bool stopLocked(State& s) {
  s.stopRequested = false;
  s.lockRetries = kOffRetries;
  s.playing = false;
  s.stepIntensity = 0;
  if (s.timer) esp_timer_stop(s.timer);
  s.offRetries = kOffRetries;
  if (off(s)) {
    s.offRetries = 0;
    return true;
  }
  scheduleOffRetry(s);
  return false;
}

// Resolve against elapsed time rather than replaying expired steps if the timer
// task runs late. A queued callback from an older request sees the new timeline,
// so it cannot turn off or advance a replacement pattern prematurely.
bool serviceLocked(State& s) {
  if (s.stopRequested) {
    stopLocked(s);
    return false;
  }
  if (!s.playing) return false;
  const uint64_t elapsed = static_cast<uint64_t>(esp_timer_get_time() - s.startedAt);
  if (elapsed >= s.patternUs * s.repeats) {
    stopLocked(s);
    return true;
  }
  const uint64_t position = elapsed % s.patternUs;
  uint64_t boundary = 0;
  for (size_t i = 0; i < s.count; ++i) {
    boundary += uint64_t(s.steps[i].durationMs) * 1000;
    if (position >= boundary) continue;
    s.stepIntensity = s.steps[i].intensity;
    esp_timer_stop(s.timer);
    const int64_t deadline = s.startedAt + int64_t(elapsed + boundary - position);
    s.callbackAt = deadline;
    if (esp_timer_start_once(s.timer, boundary - position) != ESP_OK || !writeOutput(s, s.stepIntensity, deadline)) {
      ++s.outputFailures;
      stopLocked(s);
      return false;
    }
    return true;
  }
  stopLocked(s);
  return false;
}

void timerCallback(void*) {
  auto& s = state();
  Lock lock(s, 0);
  if (!lock) {
    // Never block the shared timer task on another caller. Latch cancellation
    // and make only a bounded number of attempts to regain the manager lock.
    s.stopRequested = true;
    ++s.busyDrops;
#if CONFIG_IDF_TARGET_ESP32S3
    haptic_cutoff::stop();
#endif
    const uint8_t remaining = s.lockRetries.load();
    if (remaining) {
      s.lockRetries = remaining - 1;
      // A concurrent caller may already have armed the timer; do not stop it.
      esp_timer_start_once(s.timer, kOffRetryUs);
    }
    return;
  }
  s.lockRetries = kOffRetries;
  if (s.playing && s.callbackAt) {
    const int64_t late = esp_timer_get_time() - s.callbackAt;
    if (late > 1000) {
      ++s.lateCallbacks;
      const uint32_t bounded = late > UINT32_MAX ? UINT32_MAX : uint32_t(late);
      if (bounded > s.maxCallbackLateUs) s.maxCallbackLateUs = bounded;
    }
  }
  if (s.stopRequested && !s.offPending) {
    stopLocked(s);
    return;
  }
  if (s.offPending) {
    s.stopRequested = false;
    // Exhaustion is a latched fault, not permission to energize the motor.
    if (!s.offRetries) return;
    --s.offRetries;
    if (off(s)) {
      s.offRetries = 0;
    } else {
      scheduleOffRetry(s);
    }
    return;
  }
  serviceLocked(s);
}
}  // namespace

HapticManager& HapticManager::getInstance() {
  static HapticManager manager;
  return manager;
}

bool HapticManager::supported() const {
  if (expanderMotor()) return true;
  return BoardConfig::ACTIVE.haptic.gpio >= 0 && BoardConfig::ACTIVE.haptic.pwmFrequency > 0;
}

bool HapticManager::begin() {
  auto& s = state();
  Lock lock(s);
  if (!lock) return false;
  if (s.stopRequested && !stopLocked(s)) return false;
  if (s.offPending) {
    if (s.offRetries || !stopLocked(s)) return false;
  }
  if (s.begun) return true;
  if (!supported()) return false;
#if FREEINK_DEVICE_METALIO_EINK4
  // Finish board initialization before attaching PWM: the legacy board startup
  // configures the motor pad LOW. Later managers must not reset our PWM pin.
  if (BoardConfig::isMetalioEInk4() && !metalio::ensureBooted()) return false;
#endif
  s.config = BoardConfig::ACTIVE.haptic;
  if (!s.timer) {
    esp_timer_create_args_t args{};
    args.callback = timerCallback;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "freeink_haptic";
    if (esp_timer_create(&args, &s.timer) != ESP_OK) return false;
  }
#if FREEINK_DEVICE_METALIO_EINK4PLUS
  if (expanderMotor()) {
    if (!mplus_board_begin()) return false;
    s.begun = true;
    return stopLocked(s);
  }
#endif
  pinMode(s.config.gpio, OUTPUT);
  digitalWrite(s.config.gpio, s.config.activeHigh ? LOW : HIGH);
  if (!ledcAttach(s.config.gpio, s.config.pwmFrequency, 8)) return false;
#if CONFIG_IDF_TARGET_ESP32S3
  // Never fall back to task-only timing if the independent cutoff is unavailable.
  if (!haptic_cutoff::begin(s.config.gpio, s.config.activeHigh)) {
    ledcDetach(s.config.gpio);
    pinMode(s.config.gpio, OUTPUT);
    digitalWrite(s.config.gpio, s.config.activeHigh ? LOW : HIGH);
    ++s.outputFailures;
    ESP_LOGE("haptic", "Independent cutoff unavailable; motor disabled");
    return false;
  }
#endif
  s.begun = true;
  off(s);
  return s.begun;
}

bool HapticManager::present() const {
  auto& s = state();
  Lock lock(s);
  return lock && s.begun && !s.offPending && !s.stopRequested;
}

void HapticManager::end() {
  auto& s = state();
  Lock lock(s);
  if (!lock) return;
  stopLocked(s);
  if (!s.begun) return;
  if (expanderMotor()) {
    s.begun = false;
    return;
  }
  ledcDetach(s.config.gpio);
  pinMode(s.config.gpio, OUTPUT);
  digitalWrite(s.config.gpio, s.config.activeHigh ? LOW : HIGH);
  s.begun = false;
}

bool HapticManager::pulse(uint32_t durationMs, uint8_t level) {
  const Step step{durationMs, level};
  return play(&step, 1);
}

bool HapticManager::play(const Step* steps, size_t count, uint16_t repeats) {
  if (!steps || count == 0 || count > kMaxPatternSteps || repeats == 0) return false;
  uint64_t duration = 0;
  for (size_t i = 0; i < count; ++i) {
    if (steps[i].durationMs == 0) return false;
    duration += uint64_t(steps[i].durationMs) * 1000;
  }
  auto& s = state();
  Lock lock(s, 0);
  if (!lock) {
    ++s.busyDrops;
    return false;
  }
  if (!s.begun || !s.enabled || s.offPending || s.stopRequested) return false;
  if (!stopLocked(s) || !s.begun) return false;
  for (size_t i = 0; i < count; ++i) s.steps[i] = steps[i];
  s.count = count;
  s.repeats = repeats;
  s.patternUs = duration;
  s.startedAt = esp_timer_get_time();
  s.playing = true;
  return serviceLocked(s);
}

void HapticManager::stop() {
  auto& s = state();
  s.stopRequested = true;
#if CONFIG_IDF_TARGET_ESP32S3
  haptic_cutoff::stop();
#endif
  Lock lock(s, 0);
  if (lock) stopLocked(s);  // Otherwise the current owner drains cancellation.
}

bool HapticManager::isPlaying() const {
  auto& s = state();
  Lock lock(s);
  return lock && s.playing;
}

void HapticManager::setEnabled(bool enabled) {
  auto& s = state();
  Lock lock(s);
  if (!lock) return;
  s.enabled = enabled;
  if (!enabled) stopLocked(s);
}

bool HapticManager::enabled() const {
  auto& s = state();
  Lock lock(s);
  return lock && s.enabled;
}

void HapticManager::setIntensity(uint8_t gain) {
  auto& s = state();
  Lock lock(s);
  if (!lock) return;
  s.gain = gain;
  if (s.playing) serviceLocked(s);
}

uint8_t HapticManager::intensity() const {
  auto& s = state();
  Lock lock(s);
  return lock ? s.gain : 0;
}

bool HapticManager::diagnostics(Diagnostics& out) {
  auto& s = state();
  Lock lock(s, 0);
  const int64_t now = esp_timer_get_time();
  if (!lock || (!s.begun && !s.offPending) || s.playing || now - s.lastReportAt < 5000000) return false;
  s.lastReportAt = now;
  out = {};
#if CONFIG_IDF_TARGET_ESP32S3
  haptic_cutoff::diagnostics(out.cutoffs, out.maxCutoffLateUs);
#endif
  out.lateCallbacks = s.lateCallbacks;
  out.maxCallbackLateUs = s.maxCallbackLateUs;
  out.outputFailures = s.outputFailures;
  out.busyDrops = s.busyDrops.load();
  out.offPending = s.offPending;
  return true;
}
}  // namespace freeink

#else
#include <atomic>
namespace freeink {
namespace {
std::atomic<bool> userEnabled{true};
std::atomic<uint8_t> userGain{255};
}  // namespace
HapticManager& HapticManager::getInstance() {
  static HapticManager manager;
  return manager;
}
bool HapticManager::supported() const { return false; }
bool HapticManager::begin() { return false; }
bool HapticManager::present() const { return false; }
void HapticManager::end() {}
bool HapticManager::pulse(uint32_t, uint8_t) { return false; }
bool HapticManager::play(const Step*, size_t, uint16_t) { return false; }
void HapticManager::stop() {}
bool HapticManager::isPlaying() const { return false; }
void HapticManager::setEnabled(bool enabled) { userEnabled = enabled; }
bool HapticManager::enabled() const { return userEnabled; }
void HapticManager::setIntensity(uint8_t gain) { userGain = gain; }
uint8_t HapticManager::intensity() const { return userGain; }
bool HapticManager::diagnostics(Diagnostics&) { return false; }
}  // namespace freeink
#endif
