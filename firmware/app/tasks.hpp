#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "RocketState.hpp"
#include "drivers/vesc/vesc.hpp"
#include <cstdint>

// Each producer task sets its bit in the supervisor's notification value.
constexpr uint32_t SPR_NOTIFY_CONTROL_BIT = (1u << 0);
constexpr uint32_t SPR_NOTIFY_IMU_BIT     = (1u << 1);

struct ControlTaskParams {
  TaskHandle_t supervisorHandle;
  RocketState* rocketState;
  xSemaphoreHandle rocketStateMutex;
  Vesc* vesc;
};

// Create supervisor first to pass its handle to other tasks.
TaskHandle_t createSupervisorTask();

// Other tasks notify the supervisor directly
void createControlTask(ControlTaskParams* params);
void createImuTask(TaskHandle_t supervisorHandle);