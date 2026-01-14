#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>

// update these as needed
constexpr TickType_t period = frequencyToTickPeriod(10);
constexpr TickType_t freshnessWindow = pdMS_TO_TICKS(200);

static void supervisorTask(void* /*pvParameters*/) {
  TickType_t lastWakeTime = xTaskGetTickCount();

  // 0 means "never seen"; system will report not-alive until first pulses arrive.
  TickType_t lastControlTick = 0;
  TickType_t lastImuTick     = 0;

  while (true) {
    const TickType_t now = xTaskGetTickCount();

    // Read bits that have been set since last time and clear what we read
    uint32_t notifiedBits = 0;
    (void) xTaskNotifyWait(
      0u,            // clear no bits on entry
      0xFFFFFFFFu,   // clear all bits on exit
      &notifiedBits,
      0              // non-blocking
    );

    if (notifiedBits & SUPERVISOR_NOTIFY_CONTROL_BIT) {
      lastControlTick = now;
    }
    if (notifiedBits & SUPERVISOR_NOTIFY_IMU_BIT) {
      lastImuTick = now;
    }

    const bool controlFresh = (lastControlTick != 0) && ((now - lastControlTick) <= freshnessWindow);
    const bool imuFresh     = (lastImuTick     != 0) && ((now - lastImuTick)     <= freshnessWindow);

    if (controlFresh && imuFresh) {
      std::printf("Supervisor alive\n");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 1;

TaskHandle_t createSupervisorTask() {
  TaskHandle_t handle = nullptr;

  xTaskCreate(
    supervisorTask,
    "supervisor",
    stackSize,
    nullptr,
    priority,
    &handle
  );

  return handle;
}