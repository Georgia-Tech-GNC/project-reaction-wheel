#include "tasks.hpp"
#include <stdio.h>
#include <cstdio>
#include <cstring>

constexpr TickType_t period = frequencyToTickPeriod(100);
constexpr uint8_t str_buffer_size = 32;

static void controlTask (void* pvParameters) {
  MessageBufferHandle_t task = static_cast<MessageBufferHandle_t>(pvParameters);
  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Control loop tick\n");

    char str[str_buffer_size];
    std::snprintf(str, sizeof(str), "%lld", getMs());
    xMessageBufferSend(task, str, std::strlen(str), 0);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 256;
constexpr UBaseType_t priority = 1;

void createControlTask(MessageBufferHandle_t supervisorMessageBuffer) {
  xTaskCreate(
    controlTask,
    "control",
    stackSize,
    supervisorMessageBuffer,
    priority,
    nullptr
  );
}