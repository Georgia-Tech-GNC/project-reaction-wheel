#include "tasks.hpp"
#include "utils/time.hpp"
#include "utils/config.hpp"
#include "PIDController.hpp"
#include <cstdio>
#include <algorithm>

constexpr uint32_t FREQUENCY = 100;
constexpr TickType_t PERIOD = frequencyToTickPeriod(FREQUENCY);
constexpr TickType_t BLOCK_TIME = 5;

static void controlTask(void* pvParameters) {
  auto params = static_cast<ControlTaskParams*>(pvParameters);

  auto supervisorHandle = params->supervisorHandle;
  auto rocketState = params->rocketState;
  auto rocketStateMutex = params->rocketStateMutex;
  auto vesc = params->vesc;

  TickType_t lastWakeTime = xTaskGetTickCount();

  PIDController pid(ControlConfig::KP, ControlConfig::KI, ControlConfig::KD, -ControlConfig::TAU_MAX, ControlConfig::TAU_MAX);

  while (true) {
    // Heartbeat pulse: set CONTROL bit in supervisor's notification value.
    xTaskNotify(supervisorHandle, SPR_NOTIFY_CONTROL_BIT, eSetBits);

    xSemaphoreTake(rocketStateMutex, BLOCK_TIME);
    RocketState rocket = *rocketState;
    xSemaphoreGive(rocketStateMutex);

    float now = getMs();

    if (rocket.state != FlightState::ASCENT || !rocket.vescArmed) {
      // Control is disabled
      pid.reset();
      vesc->setCurrentCommand(0, now);

      xSemaphoreTake(rocketStateMutex, BLOCK_TIME);
      rocketState->currentCmd = 0;
      xSemaphoreGive(rocketStateMutex);

      vTaskDelayUntil(&lastWakeTime, PERIOD);
      continue;
    }

    float error =  -rocket.rollRate;
    float tau_cmd = pid.compute(error, PERIOD);

    float speed = abs(rocket.wheelSpeed);
    if (speed >= ControlConfig::W_MAX)
      tau_cmd = 0;
    else if (ControlConfig::W_SOFT <= speed && speed <= ControlConfig::W_MAX) {
      float mult = 1 - (speed - ControlConfig::W_SOFT) / (ControlConfig::W_MAX - ControlConfig::W_SOFT);
      tau_cmd *= mult;
    }

    float tau_wheel = -tau_cmd;
    float i_cmd = tau_wheel / ControlConfig::KT_NM_PER_A;
    float current = std::max(std::min(i_cmd, ControlConfig::I_MAX_A), -ControlConfig::I_MAX_A);

    vesc->setCurrentCommand(i_cmd, now);
    bool success = vesc->sendCurrent(now);

    if (!success) {
      // Uh oh
    }

    xSemaphoreTake(rocketStateMutex, BLOCK_TIME);
    rocketState->currentCmd = i_cmd;
    xSemaphoreGive(rocketStateMutex);

    vTaskDelayUntil(&lastWakeTime, PERIOD);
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