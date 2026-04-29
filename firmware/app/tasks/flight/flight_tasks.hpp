#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "utils/time.hpp"
#include <cstdint>

// Each producer task sets its bit in the supervisor's notification value.
constexpr uint32_t SPR_NOTIFY_CONTROL_BIT = (1u << 0);
constexpr uint32_t SPR_NOTIFY_IMU_BIT     = (1u << 1);
constexpr uint32_t SPR_NOTIFY_BARO_BIT    = (1u << 2);

inline const TickType_t FLIGHT_TASK_CONTROL_PERIOD = frequencyToTickPeriod(100);
inline const TickType_t FLIGHT_TASK_IMU_PERIOD = frequencyToTickPeriod(100);
inline const TickType_t FLIGHT_TASK_BARO_PERIOD = frequencyToTickPeriod(10);
inline const TickType_t FLIGHT_TASK_SUPERVISOR_PERIOD = frequencyToTickPeriod(10);

// Create supervisor first to pass its handle to other tasks.
TaskHandle_t createSupervisorTask();

// Other tasks notify the supervisor directly
void createControlTask(TaskHandle_t supervisorHandle);
void createImuTask(TaskHandle_t supervisorHandle);
void createBaroTask(TaskHandle_t supervisorHandle);
