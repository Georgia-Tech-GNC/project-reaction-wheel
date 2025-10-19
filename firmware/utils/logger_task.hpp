#ifndef LOGGER_TASK_H
#define LOGGER_TASK_H

#include "FreeRTOS.h"
#include <cstdint>
#include "ring_buffer.hpp"
#include "rocket_state.hpp"
#include "task.h"

constexpr int LOG_BUFFER_SIZE = 256;
constexpr int LOG_HZ = 50;

// Ring buffer for storing RocketState pointers
static const RocketState* logBuffer[LOG_BUFFER_SIZE];

void RocketLoggerTask(void* pvParameters) {
    uint16_t head = 0; 
    auto* buffer = static_cast<RocketStateBuffer*>(pvParameters);

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t delayTicks = pdMS_TO_TICKS(1000 / LOG_HZ);

    while (1) {
        const RocketState* snap = buffer->read();
        const RocketState* currentState = snap;
        logBuffer[head] = currentState;
        head = (head + 1) % LOG_BUFFER_SIZE;
        vTaskDelayUntil(&lastWakeTime, delayTicks);
    }
}

#endif