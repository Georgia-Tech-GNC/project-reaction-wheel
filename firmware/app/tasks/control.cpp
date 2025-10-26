#include "tasks.hpp"
#include <stdio.h>
#include <cstdio>
#include <cstring>
#include <inttypes.h>
#include "message_buffer.h"
#include "utils/time.hpp"
#include "FreeRTOS.h"

constexpr TickType_t period = frequencyToTickPeriod(100);
constexpr uint8_t str_buffer_size = 32;

static void controlTask (void* pvParameters) {
  MessageBufferHandle_t supervisorMessageBuffer = static_cast<MessageBufferHandle_t>(pvParameters);
  TickType_t lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Control loop tick\n");

    char str[str_buffer_size];
    std::snprintf(str, sizeof(str), "%" PRIu64, getMs());
    xMessageBufferSend(supervisorMessageBuffer, str, std::strlen(str), 0);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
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