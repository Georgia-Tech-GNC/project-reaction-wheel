#include "tasks.hpp"
#include <iostream>
#include <stdio.h>
#include <cstdio>

const TickType_t period = frequencyToPeriod(100);

static void controlTask (void* pvParameters) {
  MessageBufferHandle_t task = static_cast<MessageBufferHandle_t>(pvParameters);
  TickType_t lastWakeTime;

  lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Control loop tick\n");

    char* str;
    std::snprintf(char, sizeof(long long), "%lld", getMs());
    xMessageBufferSend(*task, str, std::strLen(str), 0);
    
    vTaskDelayUntil(&lastWakeTime, period);
  }
}

uint stackSize = 256;
uint priority = 1;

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