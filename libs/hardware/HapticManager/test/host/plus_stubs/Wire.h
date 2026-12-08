#pragma once
#include <cstdint>
struct FakeWire {
  bool begin(int, int, uint32_t) { return true; }
  void setTimeOut(int) {}
};
inline FakeWire Wire;
