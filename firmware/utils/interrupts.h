#pragma once
#include <cstdint>

#define IMU_INTERRUPT_PIN GPIO_PIN_0

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);