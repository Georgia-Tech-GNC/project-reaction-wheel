#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "RocketState.hpp"
#include <cstdint>

// Each producer task sets its bit in the supervisor's notification value.
constexpr uint32_t SUPERVISOR_NOTIFY_CONTROL_BIT = (1u << 0);
constexpr uint32_t SUPERVISOR_NOTIFY_IMU_BIT     = (1u << 1);

struct ImuTaskParams {
  TaskHandle_t supervisorHandle;
  xSemaphoreHandle rocketStateMutex;
  RocketState* rocketState;
};

// Create supervisor first to pass its handle to other tasks.
TaskHandle_t createSupervisorTask();

// Other tasks notify the supervisor directly
void createControlTask(TaskHandle_t supervisorHandle);
void createImuTask(ImuTaskParams params);