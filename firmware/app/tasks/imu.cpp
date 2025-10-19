#include "tasks.hpp"
#include "utils/time.hpp"
#include <stdio.h>
#include <cstdio>
#include <cstring>
#include <cstdint>

constexpr TickType_t period = frequencyToTickPeriod(200);
constexpr uint8_t str_buffer_size = 32;

static void imuTask (void* pvParameters) {
  MessageBufferHandle_t task = static_cast<MessageBufferHandle_t>(pvParameters);
  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Roll rate: 1.0\n");

    char str[str_buffer_size];
    std::snprintf(str, sizeof(str), "%lld", getMs());
    xMessageBufferSend(*task, str, std::strlen(str), 0);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 256;
constexpr UBaseType_t priority = 1;

void createImuTask(MessageBufferHandle_t supervisorMessageBuffer) {
  xTaskCreate(
    imuTask,
    "imu",
    stackSize,
    supervisorMessageBuffer,
    priority,
    nullptr
  );
}