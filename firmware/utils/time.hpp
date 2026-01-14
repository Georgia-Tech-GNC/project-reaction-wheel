#pragma once
#include <cstdint>
#include "FreeRTOS.h"

uint64_t getMs();

// Rounded to nearest tick, clamped to >= 1 tick.
constexpr inline TickType_t frequencyToTickPeriod(uint32_t freq) {
  // ticks_per_period = tick_rate / freq
  // round: (tick_rate + freq/2) / freq
  const uint32_t tickRate = configTICK_RATE_HZ;
  TickType_t ticks = (tickRate + (freq / 2u)) / freq;
  return (ticks == 0) ? 1 : ticks;
}