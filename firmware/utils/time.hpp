#pragma once

#include <cstdint>

#include "FreeRTOS.h"

TickType_t frequencyToTickPeriod(uint32_t freq);
bool initHighResolutionTimebase();
uint32_t highResolutionTimeUs();
