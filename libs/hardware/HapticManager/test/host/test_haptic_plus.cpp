#include <Arduino.h>
#include <HapticManager.h>
#include <MetalioPlusBoard.h>
#include <driver/i2c_master.h>
#include <esp_timer.h>
#include <freertos/semphr.h>

#include <cassert>
#include <cstdio>

#include "AllocationCounter.h"

static bool motorOn() { return (fakeTca[2] & 8) != 0; }
static SemaphoreHandle_t managerMutex = nullptr;

int main() {
  auto& haptic = HapticManager::getInstance();
  assert(haptic.supported() && !haptic.present());
  assert(!mplus_set_motor(true));
  assert(haptic.begin() && !motorOn() && !pwmAttached);

  const size_t allocations = allocationCalls;
  for (int i = 0; i < 100; ++i) {
    assert(haptic.pulse(12));
    advance(12);
  }
  assert(allocationCalls == allocations);

  // Actual BoardMetalioPlus implementation: cache misses, uncertain writes,
  // masked writes, same-value retries, and unrelated output preservation.
  assert(mplus_io_set(MPLUS_IO_PA_EN, true));
  assert(mplus_set_motor(true) && motorOn());
  auto before = outputWrites;
  failOutputWrites = 1;
  assert(!mplus_set_motor(false) && motorOn());
  assert(outputWrites == before + 1);
  assert(mplus_set_motor(false) && !motorOn());
  assert(outputWrites == before + 2 && (fakeTca[2] & 16));
  assert(mplus_set_motor(false) && outputWrites == before + 2);

  applyFailedWrite = true;
  failOutputWrites = 1;
  assert(!mplus_set_motor(true) && motorOn());  // NACK/timeout does not imply no write
  before = outputWrites;
  assert(mplus_set_motor(true) && outputWrites == before + 1);
  assert(mplus_set_motor(false) && !motorOn());
  applyFailedWrite = false;
  failOutputWrites = 1;
  assert(!mplus_io_p0_update(16, 0));
  before = outputWrites;
  assert(mplus_io_p0_update(16, 0) && outputWrites == before + 1);
  assert(!(fakeTca[2] & 16));
  assert(!mplus_io_set(16, true));

  // Same timeline as PWM: independent stop, copied pattern, pauses and repeats.
  assert(haptic.pulse(12) && motorOn());
  advance(11);
  assert(motorOn());
  advance(1);
  assert(!motorOn() && !haptic.isPlaying());
  HapticManager::Step pattern[] = {{16, 255}, {35, 0}, {16, 255}};
  assert(haptic.play(pattern, 3, 2));
  pattern[0].intensity = 0;
  advance(16);
  assert(!motorOn() && haptic.isPlaying());
  advance(35);
  assert(motorOn());
  advance(16);
  assert(motorOn());
  advance(67);
  assert(!motorOn() && !haptic.isPlaying());
  assert(haptic.pulse(100));
  advance(10);
  assert(haptic.pulse(22));
  const auto due = fakeTimer.due;
  fakeTimer.callback(nullptr);
  assert(motorOn() && fakeTimer.due == due);
  advance(22);
  assert(!motorOn());

  // ON succeeds, OFF fails: no new ON, then an actual same-value bus retry.
  assert(haptic.pulse(16));
  failOff = true;
  advance(16);
  assert(motorOn() && !haptic.isPlaying() && !haptic.present() && fakeTimer.armed);
  const auto onWrites = motorOnWrites;
  before = outputWrites;
  assert(!haptic.pulse(12) && !haptic.begin());
  assert(outputWrites == before && motorOnWrites == onWrites);
  advance(20);
  assert(outputWrites == before + 1 && motorOn());
  failOff = false;
  advance(20);
  assert(outputWrites == before + 2 && !motorOn() && haptic.present());
  assert(!fakeTimer.armed && haptic.pulse(12));
  advance(12);

  // Exhaustion is finite and remains fail-closed until explicit recovery.
  assert(haptic.pulse(12));
  failOff = true;
  advance(12);
  before = outputWrites;
  for (int i = 0; i < 3; ++i) advance(20);
  assert(outputWrites == before + 3 && !fakeTimer.armed && !haptic.present());
  advance(1000);
  assert(outputWrites == before + 3);
  assert(!haptic.pulse(12));
  failOff = false;
  assert(haptic.begin() && !motorOn());

  // Interleaving manager contention must not replenish the OFF retry budget.
  assert(haptic.pulse(12));
  failOff = true;
  advance(12);
  before = outputWrites;
  for (int i = 0; i < 3; ++i) {
    failTake = true;
    advance(20);
    failTake = false;
    advance(20);
  }
  assert(outputWrites == before + 3 && !fakeTimer.armed && !haptic.present());
  failOff = false;
  assert(haptic.begin() && !motorOn());

  // Board lock contention is bounded and never silently acknowledged.
  assert(haptic.pulse(12));
  failRecursiveTake = true;
  advance(12);
  assert(motorOn() && !haptic.present());
  assert(!haptic.pulse(12));
  failRecursiveTake = false;
  advance(20);
  assert(!motorOn() && haptic.present());

  // Manager lock contention must not block ESP_TIMER_TASK either.
  assert(haptic.pulse(12));
  failTake = true;
  advance(12);
  for (int i = 0; i < 3; ++i) advance(20);
  assert(!fakeTimer.armed && motorOn());
  failTake = false;
  assert(!haptic.present());  // Snapshot sees cancellation; lock exit drains OFF.
  assert(!motorOn());
  assert(haptic.begin() && !motorOn());

  // An ON transaction returning after its deadline immediately goes back OFF,
  // without waiting for the shared timer task to get another turn.
  motorOnHook = [] { fakeNow += 100; };
  assert(!haptic.pulse(12) && !motorOn() && !haptic.isPlaying());
  motorOnHook = nullptr;

  // Model the manager lock held by this production play() call while its bus
  // write stalls; cancellation must be drained on the owner's task-context exit.
  motorOnHook = [] {
    failTake = true;
    advance(12);
    for (int i = 0; i < 3; ++i) advance(20);
    assert(!fakeTimer.armed);
    failTake = false;
  };
  assert(!haptic.pulse(12) && !motorOn() && !haptic.isPlaying());
  motorOnHook = nullptr;
  assert(haptic.begin());

  // stop() latching after the owner's exit check, just before its release,
  // turns the motor OFF on that exit instead of at the step deadline.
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
  assert(!motorOn() && !fakeTimer.armed && !haptic.isPlaying());
  assert(haptic.pulse(12) && motorOn());
  advance(12);
  assert(!motorOn());

  // Unknown ON outcome must still force OFF, including when OFF also fails.
  applyFailedWrite = true;
  failOutputWrites = 2;
  assert(!haptic.pulse(12) && !haptic.isPlaying() && !haptic.present());
  assert(!haptic.pulse(12));
  applyFailedWrite = false;
  advance(20);
  assert(!motorOn() && haptic.present());

  // A pause failure cancels the rest of the pattern, not a later ON step.
  const HapticManager::Step pause[] = {{12, 255}, {35, 0}, {12, 255}};
  assert(haptic.play(pause, 3));
  failOff = true;
  advance(12);
  const auto pauseOnWrites = motorOnWrites;
  failOff = false;
  advance(20);
  advance(100);
  assert(!motorOn() && !haptic.isPlaying() && motorOnWrites == pauseOnWrites);

  assert(haptic.pulse(12));
  failOff = true;
  haptic.setEnabled(false);
  assert(!haptic.isPlaying() && !haptic.pulse(12));
  haptic.setEnabled(true);
  assert(!haptic.pulse(12));
  failOff = false;
  advance(20);
  assert(!motorOn());

  // end() preserves OFF recovery even though the public lifecycle is closed.
  assert(haptic.pulse(12));
  failOff = true;
  haptic.end();
  assert(!haptic.present() && fakeTimer.armed && !haptic.begin());
  failOff = false;
  advance(20);
  assert(!motorOn() && !haptic.present() && haptic.begin());
  fakeTimer.callback(nullptr);
  assert(!motorOn());

  // Timer failures never authorize ON and must retain an unconfirmed OFF fault.
  failStart = true;
  const auto starts = motorOnWrites;
  assert(!haptic.pulse(12) && !motorOn() && motorOnWrites == starts);
  failStart = false;
  assert(haptic.pulse(12));
  failOff = true;
  failStart = true;
  advance(12);
  assert(!fakeTimer.armed && !haptic.present() && !haptic.pulse(12));
  failOff = failStart = false;
  assert(haptic.begin() && !motorOn());

  // Re-begin must confirm OFF, including a board latch dirtied by another user.
  haptic.end();
  assert(mplus_set_motor(true));
  failOff = true;
  assert(!haptic.begin() && !haptic.present() && !haptic.pulse(12));
  failOff = false;
  advance(20);
  assert(haptic.begin() && !motorOn());
  haptic.end();
  assert(!pwmAttached && pwmWrites == 0);
  std::puts("S31 actual board/cache + haptic timer, fault, bounded retry and lifecycle tests passed");
}
