#pragma once
#include <freertos/FreeRTOS.h>

#include <cassert>
#include <mutex>
using SemaphoreHandle_t = std::recursive_mutex*;
constexpr unsigned portMAX_DELAY = ~0u;
inline bool failMutex = false;
inline bool failTake = false;
inline bool failRecursiveTake = false;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return failMutex ? nullptr : new std::recursive_mutex; }
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return xSemaphoreCreateMutex(); }
inline SemaphoreHandle_t xSemaphoreCreateBinary() { return xSemaphoreCreateMutex(); }
inline int xSemaphoreTake(SemaphoreHandle_t mutex, unsigned) {
  if (failTake) return pdFALSE;
  mutex->lock();
  return pdTRUE;
}
// Runs while the caller still owns `mutex`, just before the release.
inline void (*giveHook)(SemaphoreHandle_t) = nullptr;
inline void xSemaphoreGive(SemaphoreHandle_t mutex) {
  if (giveHook) giveHook(mutex);
  mutex->unlock();
}
inline int xSemaphoreTakeRecursive(SemaphoreHandle_t mutex, unsigned wait) {
  if (failRecursiveTake) {
    // The motor must not wait on the board lock in the timer task.
    assert(wait == 0);
    return pdFALSE;
  }
  return xSemaphoreTake(mutex, wait);
}
inline void xSemaphoreGiveRecursive(SemaphoreHandle_t mutex) { xSemaphoreGive(mutex); }
inline void xSemaphoreGiveFromISR(SemaphoreHandle_t, BaseType_t*) {}
