#pragma once

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <cstdint>
#include "RocketState.hpp"

// Each producer task sets its bit in the supervisor's notification value.
constexpr uint32_t SPR_NOTIFY_CONTROL_BIT = (1u << 0);
constexpr uint32_t SPR_NOTIFY_IMU_BIT     = (1u << 1);
constexpr uint32_t kStorageNotifyForceTransfer = (1u << 2);

struct BaroTaskParams {
    TaskHandle_t supervisorHandle;
    SemaphoreHandle_t rocketStateMutex;
    RocketState* rocketState;
};

struct StorageTaskParams {
    TaskHandle_t supervisorHandle;
    SemaphoreHandle_t rocketStateMutex;
    RocketState* rocketState;
};

// Create supervisor first to pass its handle to other tasks.
TaskHandle_t createSupervisorTask();

// Other tasks notify the supervisor directly
void createControlTask(TaskHandle_t supervisorHandle);
void createImuTask(TaskHandle_t supervisorHandle);
void createBmp390Task(BaroTaskParams* params);
void createStorageTask(StorageTaskParams* params);