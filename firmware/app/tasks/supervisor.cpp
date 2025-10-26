#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdlib>
#include <stdio.h>
#include <vector>
#include <cstdint>
#include <inttypes.h>
#include "message_buffer.h"
#include "FreeRTOS.h"

constexpr TickType_t period = frequencyToTickPeriod(10);

constexpr TickType_t bufferReceiveTimeoutTicks = pdMS_TO_TICKS(10);

static void resetHeartbeats(SupervisorHeartbeats* heartbeats) {
  heartbeats->control = false;
  heartbeats->imu = false;
}

static void supervisorTask (void* pvParameters) {
  auto* heartbeatMutex = static_cast<SemaphoreHandle_t*>(pvParameters[0]);
  auto* heartbeats = static_cast<SupervisorHeartbeats*>(pvParameters[1]);
  TaskHandle_t controlTask = xTaskGetHandle("control"), imuTask = xTaskGetHandle("imu");

  TickType_t lastWakeTime = xTaskGetTickCount();

  char receivedStr[32];
  char* endChar;

  int iteration = 0;

  while(true) {
    iteration++;

    xSemaphoreTake(*heartbeatMutex, portMAX_DELAY);
    if (!heartbeats->control || !heartbeats->imu) {
      resetHeartbeats(heartbeats);
      xSemaphoreGive(*heartbeatMutex);
      continue;
    }

    resetHeartbeats(heartbeats);
    xSemaphoreGive(*heartbeatMutex);

    if (iteration == 10) {
      iteration = 0;
      std::printf("Supervisor alive.\n");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

void createSupervisorTask(SupervisorHeartbeats* heartbeats, SemaphoreHandle_t* heartbeatMutex) {
  void* params[2] = {heartbeatMutex, heartbeats};

  xTaskCreate(
    supervisorTask,
    "supervisor",
    stackSize,
    params,
    priority,
    nullptr
  );
}