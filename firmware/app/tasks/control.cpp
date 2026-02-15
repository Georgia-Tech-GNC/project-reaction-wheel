#include "tasks.hpp"
#include "utils/time.hpp"
#include "utils/config.hpp"
#include "PIDController.hpp"
#include <cstdio>

constexpr TickType_t period = frequencyToTickPeriod(100);
constexpr TickType_t BLOCK_TIME = 5;

static void controlTask(void* pvParameters) {
  auto params = static_cast<ControlTaskParams*>(pvParameters);

  auto supervisorHandle = params->supervisorHandle;
  auto rocketState = params->rocketState;
  auto rocketStateMutex = params->rocketStateMutex;
  auto vesc = params->vesc;

  TickType_t lastWakeTime = xTaskGetTickCount();

  PIDController pid(ControlConfig::KP, ControlConfig::KI, ControlConfig::KD);

  while (true) {
    std::printf("Control loop tick\n");

    xSemaphoreTake(rocketStateMutex, BLOCK_TIME);
    RocketState rocket = *rocketState;
    xSemaphoreGive(rocketStateMutex);

    if (rocket.state != FlightState::ASCENT || !rocket.vescArmed) {
      // Control is disabled
      pid.reset();
      vesc->setCurrentCommand(0)
    }

    // Heartbeat pulse: set CONTROL bit in supervisor's notification value.
    xTaskNotify(supervisorHandle, SPR_NOTIFY_CONTROL_BIT, eSetBits);

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;

void createControlTask(ControlTaskParams* params) {
  xTaskCreate(
    controlTask,
    "control",
    stackSize,
    static_cast<void*>(params),
    priority,
    nullptr
  );
}