#include "flight_tasks.hpp"
#include "utils/config.hpp"
#include "utils/time.hpp"
#include <cstdio>

const TickType_t period = FLIGHT_TASK_CONTROL_PERIOD;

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

void createControlTask(TaskHandle_t supervisorHandle) {
  xTaskCreate(
    controlTask,
    "control",
    cfg::task::controlStackWords,
    static_cast<void*>(supervisorHandle),
    cfg::task::controlPriority,
    nullptr
  );
}
