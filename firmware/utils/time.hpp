#pragma once
#include <cstdint>
#include "FreeRTOS.h"

uint64_t getMs();
// Will round down if the frequency does not evenly divide the tick rate
constexpr TickType_t frequencyToTickPeriod(uint32_t freq);