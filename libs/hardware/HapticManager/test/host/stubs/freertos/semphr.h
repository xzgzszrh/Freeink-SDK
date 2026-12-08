#pragma once
#include <freertos/FreeRTOS.h>

#include <mutex>
using SemaphoreHandle_t = std::mutex*;
constexpr unsigned portMAX_DELAY = ~0u;
inline bool failMutex = false;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return failMutex ? nullptr : new std::mutex; }
inline bool failTake = false;
inline int xSemaphoreTake(SemaphoreHandle_t mutex, unsigned wait) {
  if (failTake) return 0;
  if (!wait) return mutex->try_lock() ? pdTRUE : 0;
  mutex->lock();
  return pdTRUE;
}
// Runs while the caller still owns `mutex`, just before the release.
inline void (*giveHook)(SemaphoreHandle_t) = nullptr;
inline void xSemaphoreGive(SemaphoreHandle_t mutex) {
  if (giveHook) giveHook(mutex);
  mutex->unlock();
}
