#pragma once

#include <cstdint>

namespace freeink::haptic_cutoff {
// S3-only PWM gate. Task callers are serialized by the manager; the deadline
// ISR shares only a short register-update critical section, never its mutex.
bool begin(uint8_t pin, bool activeHigh);
void stop();
uint32_t prepare();
bool start(int64_t deadlineUs, uint32_t generation);
void diagnostics(uint32_t& cutoffs, uint32_t& maxLateUs);
}  // namespace freeink::haptic_cutoff
