#include "tasks.hpp"
#include "utils/time.hpp"
#include <stdio.h>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <inttypes.h>
#include "message_buffer.h"
#include "FreeRTOS.h"
#include "semaphore.h"

constexpr TickType_t period = frequencyToTickPeriod(200);

static void imuTask (void* pvParameters) {
  auto* heartbeatMutex = static_cast<SemaphoreHandle_t*>(pvParameters[0]);
  auto* heartbeats = static_cast<SupervisorHeartbeats*>(pvParameters[1]);
  ImuDriver imuDriver(&hspi1, IMU_CS_GPIO_Port, IMU_CS_Pin, IMU_INT_GPIO_Port, IMU_INT_Pin);

  TickType_t lastWakeTime = xTaskGetTickCount();

  while(true) {
    xSemaphoreTake(imuDataReadySemaphore, portMAX_DELAY);
    imuDriver.update();

    std::printf("Roll rate: 1.0\n");

    xSemaphoreTake(*heartbeatMutex, portMAX_DELAY);
    heartbeats->imu = true;
    xSemaphoreGive(*heartbeatMutex);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

void createImuTask(SupervisorHeartbeats* heartbeats, SemaphoreHandle_t* heartbeatMutex) {
  void* params[2] = {heartbeatMutex, heartbeats};

  xTaskCreate(
    imuTask,
    "imu",
    stackSize,
    params,
    priority,
    nullptr
  );
}