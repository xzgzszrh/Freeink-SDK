#include <Arduino.h>
#include <BoardConfig.h>
#include <HapticManager.h>
#include <InputManager.h>

#include <algorithm>
#include <cassert>
#include <climits>
#include <cstdio>

#include "AllocationCounter.h"
#if FREEINK_CAP_HAPTIC
#include <driver/timer.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/semphr.h>

#include "../../src/HapticCutoff.h"

static SemaphoreHandle_t managerMutex = nullptr;
#endif

int main(int argc, char**) {
  auto& haptic = HapticManager::getInstance();
#if FREEINK_CAP_HAPTIC
  if (argc > 1) {
    failMutex = true;
    assert(!haptic.begin());
    assert(!haptic.pulse());
    haptic.stop();
    haptic.end();
    haptic.setEnabled(false);
    assert(!haptic.present() && !haptic.isPlaying());
    std::puts("Haptic mutex allocation failure passed");
    return 0;
  }
  // Simulate restart with the camera's USB route still selected. Board boot
  // must restore the console without overwriting unrelated register bits.
  constexpr uint32_t unrelated = 1u << 31;
  RTC_CNTL_USB_CONF_REG = unrelated | RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE;
  USB_SERIAL_JTAG_CONF0_REG = unrelated | USB_SERIAL_JTAG_PHY_SEL;
  static_assert(BoardConfig::METALIO_EINK4.haptic.gpio == 44);
  assert(haptic.supported() && !haptic.present());
  assert(!haptic.pulse());  // explicit init
  failCreate = true;
  assert(!haptic.begin() && gpioLevels[44] == LOW);
  failCreate = false;
  failAttach = true;
  assert(!haptic.begin());
  failAttach = false;
  failHardInit = true;
  assert(!haptic.begin() && gpioLevels[44] == LOW && !pwmAttached);
  failHardInit = false;
  failHardRegister = true;
  assert(!haptic.begin() && gpioLevels[44] == LOW && !pwmAttached);
  failHardRegister = false;
  failHardEnable = true;
  assert(!haptic.begin() && gpioLevels[44] == LOW && !pwmAttached);
  failHardEnable = false;
  assert(haptic.begin());
  assert(pwmAttached && pwmPin == 44 && pwmFrequency == 20000 && motorDuty() == 0);

  const size_t allocations = allocationCalls;
  for (int i = 0; i < 100; ++i) {
    assert(haptic.pulse(12));
    advance(12);
  }
  assert(allocationCalls == allocations);

  // Consumer policy: neither screen touches nor cover keys start a pulse.
  std::fill(std::begin(gpioLevels), std::end(gpioLevels), HIGH);
  gpioLevels[44] = LOW;  // The input fixture must not change the motor output.
  InputManager input;
  input.begin();
  assert(RTC_CNTL_USB_CONF_REG == unrelated);
  assert(USB_SERIAL_JTAG_CONF0_REG == (unrelated | USB_SERIAL_JTAG_USB_PAD_ENABLE));
  const auto beforeTouch = pwmWrites;
  for (const auto y : {100, 900}) {
    Wire.touch = {1, 0, 80, uint8_t(y >> 8), uint8_t(y)};
    touchIsr();
    fakeNow += 25;
    input.update();
    Wire.touch[0] = 0;
    touchIsr();
    fakeNow += 25;
    input.update();
  }
  assert(pwmWrites == beforeTouch && motorDuty() == 0 && !haptic.isPlaying());

  const auto start = fakeNow;
  assert(haptic.pulse());
  assert(fakeNow == start && motorDuty() == 255 && haptic.isPlaying());
  advance(34);
  assert(motorDuty() == 255);
  advance(1);
  assert(motorDuty() == 0 && !haptic.isPlaying());

  haptic.setIntensity(128);
  assert(haptic.pulse(50, 128) && motorDuty() == 64);
  haptic.setIntensity(255);
  assert(motorDuty() == 128);
  haptic.setIntensity(0);
  assert(motorDuty() == 0 && haptic.isPlaying());
  haptic.stop();
  haptic.setIntensity(255);

  HapticManager::Step pattern[] = {{20, 100}, {30, 0}, {40, 200}};
  assert(haptic.play(pattern, 3, 2));
  pattern[0].intensity = 1;  // playback owns its copy
  advance(20);
  assert(motorDuty() == 0 && haptic.isPlaying());
  advance(30);
  assert(motorDuty() == 200);
  advance(40);
  assert(motorDuty() == 100);  // repeat uses original copied value
  advance(90);
  assert(motorDuty() == 0 && !haptic.isPlaying());

  assert(haptic.pulse(100, 50));
  advance(10);
  assert(haptic.pulse(60, 200));
  const auto replacementDue = fakeTimer.due;
  fakeTimer.callback(fakeTimer.arg);  // queued callback from replaced pattern
  assert(motorDuty() == 200 && fakeTimer.due == replacementDue);
  advance(60);
  assert(motorDuty() == 0);

  const HapticManager::Step delayed[] = {{10, 255}, {10, 0}, {100, 128}};
  assert(haptic.play(delayed, 3, 2));
  advance(150);
  assert(motorDuty() == 128);  // skip expired phases, including a repeat
  advance(100);
  assert(!haptic.isPlaying() && motorDuty() == 0);

  assert(haptic.pulse(100));
  const auto due = fakeTimer.due;
  const HapticManager::Step invalid{0, 255};
  assert(!haptic.play(nullptr, 1));
  assert(!haptic.play(&invalid, 1));
  assert(!haptic.play(delayed, 0));
  assert(!haptic.play(delayed, 33));
  assert(!haptic.play(delayed, 3, 0));
  assert(!haptic.pulse(0));
  assert(motorDuty() == 255 && fakeTimer.due == due);
  haptic.setEnabled(false);
  assert(!haptic.isPlaying() && motorDuty() == 0 && !haptic.pulse());
  haptic.setEnabled(true);
  assert(!haptic.isPlaying());

  failStart = true;
  assert(!haptic.pulse() && !haptic.isPlaying() && motorDuty() == 0);
  failStart = false;
  assert(haptic.play(delayed, 3));
  failStart = true;
  advance(10);  // failure when transitioning to the next step
  assert(!haptic.isPlaying() && motorDuty() == 0);
  failStart = false;
  failWrite = true;
  assert(!haptic.pulse() && !haptic.present() && !pwmAttached && gpioLevels[44] == LOW);
  failWrite = false;
  assert(haptic.begin());

  // No shared timer task runs for 2 seconds. Physical OFF is independent of
  // that task, while the pattern state is cleaned up only when it resumes.
  assert(haptic.pulse(16));
  const auto writesBeforeDeadline = pwmWrites;
  advanceHardware(15);
  assert(motorDuty() == 255);
  advanceHardware(1);
  assert(motorDuty() == 0 && pwmWrites == writesBeforeDeadline && haptic.isPlaying());
  advanceHardware(2000);
  assert(motorDuty() == 0);
  advance(0);
  assert(!haptic.isPlaying());

  // A contended manager mutex cannot delay the cutoff or resurrect the output.
  assert(haptic.pulse(12));
  failTake = true;
  advanceHardware(12);
  assert(motorDuty() == 0);
  advance(0);
  for (int i = 0; i < 3; ++i) advance(20);
  assert(!fakeTimer.armed && motorDuty() == 0 && !haptic.pulse(12));
  failTake = false;
  assert(haptic.begin() && !haptic.isPlaying());

  // The LEDC API is allowed to block only behind an inactive pad. A write that
  // returns after the absolute deadline must never energize an expired step.
  writeHook = [] {
    assert(motorDuty() == 0);
    advanceHardware(500);
    assert(motorDuty() == 0);
  };
  assert(!haptic.pulse(12) && motorDuty() == 0 && !haptic.isPlaying());
  writeHook = nullptr;
  assert(haptic.pulse(12));
  advance(12);

  // Real lock owner: callbacks run while play() is still inside ledcWrite().
  // Exhausting callback retries must not strand a cancellation on owner exit.
  writeHook = [] {
    assert(motorDuty() == 0);
    advance(12);
    for (int i = 0; i < 3; ++i) advance(20);
    assert(!fakeTimer.armed && motorDuty() == 0);
  };
  assert(!haptic.pulse(12) && !haptic.isPlaying() && motorDuty() == 0);
  writeHook = nullptr;
  assert(haptic.begin());

  // An explicit stop racing with the end of a prepared PWM write invalidates
  // its generation, even if the old deadline is still in the future.
  const auto generation = freeink::haptic_cutoff::prepare();
  haptic.stop();
  assert(!freeink::haptic_cutoff::start(esp_timer_get_time() + 100000, generation));
  assert(motorDuty() == 0);
  writeHook = [] { HapticManager::getInstance().stop(); };
  assert(!haptic.pulse(100) && motorDuty() == 0);
  writeHook = nullptr;

  // stop() latching after the owner's exit check, just before its release,
  // must not leave the pattern running or reject the next request.
  giveHook = [](SemaphoreHandle_t mutex) { managerMutex = mutex; };
  assert(!haptic.isPlaying() && managerMutex);
  giveHook = [](SemaphoreHandle_t mutex) {
    if (mutex != managerMutex) return;
    giveHook = nullptr;
    failTake = true;  // The owner still holds the lock.
    HapticManager::getInstance().stop();
    failTake = false;
  };
  assert(haptic.pulse(100) && !giveHook);
  assert(motorDuty() == 0 && !fakeTimer.armed && !haptic.isPlaying());
  assert(haptic.pulse(12) && motorDuty() == 255);
  advance(12);
  assert(motorDuty() == 0);
  assert(haptic.pulse(100));
  advanceHardware(10);
  assert(haptic.pulse(22));
  hardIsr(hardIsrArg);  // stale pending CPU interrupt, peripheral event cleared
  assert(motorDuty() == 255);
  advanceHardware(22);
  assert(motorDuty() == 0);
  advance(0);

  // If interrupts themselves are masked, record lateness; never claim a hard
  // bound under global interrupt masking. The ISR shuts off as soon as allowed.
  assert(haptic.pulse(12));
  hardInterruptsEnabled = false;
  advanceHardware(20);
  assert(motorDuty() == 255);
  hardInterruptsEnabled = true;
  serviceHardware();
  assert(motorDuty() == 0);
  uint32_t cutoffs = 0, cutoffLate = 0;
  freeink::haptic_cutoff::diagnostics(cutoffs, cutoffLate);
  assert(cutoffs > 100 && cutoffLate >= 8000);
  advance(0);

  // The consumer gets a bounded idle snapshot and logs after the lock release.
  advance(5000);
  HapticManager::Diagnostics diagnostics;
  assert(haptic.pulse(12));
  assert(!haptic.diagnostics(diagnostics));
  advance(12);
  assert(haptic.diagnostics(diagnostics));
  assert(!haptic.isPlaying() && motorDuty() == 0);
  assert(diagnostics.cutoffs > 100 && diagnostics.maxCutoffLateUs >= 8000);
  assert(diagnostics.lateCallbacks > 0 && diagnostics.maxCallbackLateUs >= 2000000);
  assert(diagnostics.outputFailures > 0 && diagnostics.busyDrops > 0);
  assert(!haptic.diagnostics(diagnostics));

  // Large durations use 64-bit microsecond arithmetic.
  const HapticManager::Step large{UINT32_MAX, 255};
  assert(haptic.play(&large, 1, 65535));
  assert(fakeTimer.due - esp_timer_get_time() == uint64_t(UINT32_MAX) * 1000);
  haptic.end();
  assert(!pwmAttached && gpioLevels[44] == LOW && !haptic.present());
  fakeTimer.callback(fakeTimer.arg);  // end prevents queued callbacks from driving pin
  assert(!pwmAttached && gpioLevels[44] == LOW);

  BoardConfig::ACTIVE.haptic = {-1, true, 20000};
  assert(!haptic.supported() && !haptic.begin());
  BoardConfig::ACTIVE.haptic = {44, false, 20000};
  assert(haptic.begin() && motorDuty() == 255);
  assert(haptic.pulse(10, 128) && motorDuty() == 127);
  advance(10);
  assert(motorDuty() == 255);
  haptic.end();
  assert(gpioLevels[44] == HIGH);
  std::puts("Haptic pulses, intensity, copied patterns, repeats, replacement, timing, failures and lifecycle passed");
#else
  assert(!haptic.supported() && !haptic.begin() && !haptic.present());
  assert(!haptic.pulse() && !haptic.play(nullptr, 1));
  haptic.setEnabled(false);
  assert(!haptic.enabled());
  haptic.setIntensity(100);
  assert(haptic.intensity() == 100);
  haptic.stop();
  haptic.end();
  assert(!haptic.isPlaying() && !pwmAttached && pwmWrites == 0);
  std::puts("Disabled haptic backend passed without timer or PWM dependencies");
#endif
}
