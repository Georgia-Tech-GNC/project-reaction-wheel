#include "FreeRTOS.h"
#include <cstdint>

#define LOG_BUFFER_SIZE 256
#define LOG_HZ 50

// Ring buffer for storing RocketState pointers
const RocketStateBuffer* logBuffer[LOG_BUFFER_SIZE];
volatile uint16_t head = 0; // head index of the ring buffer

// Logger task
void RocketLoggerTask(void* pvParameters) {
    (void) pvParameters;

    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t delayTicks = pdMS_TO_TICKS(1000 / LOG_HZ);

    while (1) {
        const RocketState* currentState = rocketBuffer.read();
        logBuffer[head] = currentState;
        head = (head + 1) % LOG_BUFFER_SIZE;
        vTaskDelayUntil(&lastWakeTime, delayTicks);
    }
}