#pragma once
#include <cstddef>
#include <cstdlib>
#include <new>

// Included by the test TU only: catch regressions that heap-allocate per pulse.
size_t allocationCalls = 0;
void* operator new(size_t n) {
  ++allocationCalls;
  if (void* p = std::malloc(n ? n : 1)) return p;
  std::abort();
}
void* operator new[](size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }
void operator delete[](void* p, size_t) noexcept { std::free(p); }
