#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>

constexpr TickType_t period = frequencyToTickPeriod(100);

static void controlTask(void* pvParameters) {
  auto supervisorHandle = static_cast<TaskHandle_t>(pvParameters);
  TickType_t lastWakeTime = xTaskGetTickCount();

  while (true) {
    std::printf("Control loop tick\n");

    // Heartbeat pulse: set CONTROL bit in supervisor's notification value.
    xTaskNotify(supervisorHandle, SPR_NOTIFY_CONTROL_BIT, eSetBits);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;

void createControlTask(TaskHandle_t supervisorHandle) {
  xTaskCreate(
    controlTask,
    "control",
    stackSize,
    static_cast<void*>(supervisorHandle),
    priority,
    nullptr
  );
}