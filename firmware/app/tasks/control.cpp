#include "tasks.hpp"
#include <stdio.h>
#include <cstdio>
#include <cstring>
#include <inttypes.h>
#include "message_buffer.h"
#include "utils/time.hpp"
#include "FreeRTOS.h"

constexpr TickType_t period = frequencyToTickPeriod(100);

static void controlTask (void* pvParameters) {
  auto* heartbeatMutex = static_cast<SemaphoreHandle_t*>(pvParameters[0]);
  auto* heartbeats = static_cast<SupervisorHeartbeats*>(pvParameters[1]);

  TickType_t lastWakeTime = xTaskGetTickCount();

  while(true) {
    std::printf("Control loop tick\n");

    xSemaphoreTake(*heartbeatMutex, portMAX_DELAY);
    heartbeats->control = true;
    xSemaphoreGive(*heartbeatMutex);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

void createControlTask(SupervisorHeartbeats* heartbeats, SemaphoreHandle_t* heartbeatMutex) {
  void* params[2] = {heartbeatMutex, heartbeats};

  xTaskCreate(
    controlTask,
    "control",
    stackSize,
    params,
    priority,
    nullptr
  );
}