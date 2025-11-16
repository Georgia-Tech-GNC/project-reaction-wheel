#pragma once

#include "stm32h7xx_hal.h"
#include <stdint.h>

struct PyroChannel {
    GPIO_TypeDef* port;
    uint16_t pin;
    bool armed;
    bool spent;
};

void pyro_init(PyroChannel& ch);
bool pyro_fire(PyroChannel& ch, uint32_t duration_ms);