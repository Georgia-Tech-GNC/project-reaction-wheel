#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>

constexpr TickType_t period = frequencyToTickPeriod(100);

static void imuTask(void* pvParameters) {
  auto supervisorHandle = static_cast<TaskHandle_t>(pvParameters);
  TickType_t lastWakeTime = xTaskGetTickCount();

  float rollRate = 1.0f;

  while (true) {
    std::printf("Roll rate: %.2f\n", rollRate);
    rollRate += 0.01f;

    // Heartbeat pulse: set IMU bit in supervisor's notification value.
    xTaskNotify(supervisorHandle, SPR_NOTIFY_IMU_BIT, eSetBits);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;

void createImuTask(TaskHandle_t supervisorHandle) {
  xTaskCreate(
    imuTask,
    "imu",
    stackSize,
    static_cast<void*>(supervisorHandle),
    priority,
    nullptr
  );
}