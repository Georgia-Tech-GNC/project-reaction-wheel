#include "tasks.hpp"
#include "utils/time.hpp"
#include <stdio.h>
#include <cstdio>

const TickType_t period = frequencyToPeriod(200);

static void imuTask (void* pvParameters) {
  MessageBufferHandle_t task = static_cast<MessageBufferHandle_t>(pvParameters);
  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Roll rate: 1.0");

    char* str = new char[32];
    std::snprintf(str, 32, "%lld", getMs());
    xMessageBufferSend(*task, str, std::strLen(str), 0);
    delete[] str;

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

uint stackSize = 256;
uint priority = 1;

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