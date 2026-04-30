#include "flight_tasks.hpp"
#include "flight_data.hpp"
#include "preflight.hpp"
#include "state_machine.hpp"
#include "utils/FlightState.hpp"
#include "utils/PreflightCommandParser.hpp"
#include "utils/config.hpp"
#include "utils/time.hpp"

#include "main.h"

#include "stm32h7xx_nucleo.h"

#include <cstdint>
#include <array>
#include <cstdio>
#include <cstring>

// update these as needed
const TickType_t period = FLIGHT_TASK_SUPERVISOR_PERIOD;
constexpr TickType_t freshnessWindow =
  pdMS_TO_TICKS(cfg::task::supervisorFreshMs);

struct Supervised {
  uint32_t   bit;        // notification bit the task sets
  const char* name;      // for debugging/logging
  TickType_t window;     // freshness window in ticks
  TickType_t lastSeen;   // (0 => never seen)
};

// add more supervised tasks here when needed
static std::array<Supervised, 3> supervised = {{
  { SPR_NOTIFY_CONTROL_BIT, "control", freshnessWindow, 0 },
  { SPR_NOTIFY_IMU_BIT,     "imu",     freshnessWindow, 0 },
  { SPR_NOTIFY_BARO_BIT,    "baro",    freshnessWindow, 0 },
}};

const char* processStateString(PreflightProcessState state) {
  switch (state) {
    case PreflightProcessState::NotStarted:
      return "not_started";
    case PreflightProcessState::Requested:
      return "requested";
    case PreflightProcessState::InProgress:
      return "in_progress";
    case PreflightProcessState::Complete:
      return "complete";
    case PreflightProcessState::Failed:
      return "failed";
  }

  return "unknown";
}

UART_HandleTypeDef* consoleUart() {
  return &hcom_uart[COM1];
}

void consoleWrite(const char* text) {
  if (text == nullptr) {
    return;
  }

  auto* uart = consoleUart();
  if (uart == nullptr) {
    return;
  }

  const auto length = std::strlen(text);

  if (length == 0u) {
    return;
  }

  HAL_UART_Transmit(
    uart,
    reinterpret_cast<const uint8_t*>(text),
    static_cast<uint16_t>(length),
    cfg::console::txTimeoutMs
  );
}

void printPreflightStatus() {
  PreflightStatus status{};
  bool armable = false;

  if (!preflightReadStatus(status) || !preflightIsArmable(armable)) {
    consoleWrite("ERR: preflight status unavailable\r\n");
    return;
  }

  char buffer[192]{};
  std::snprintf(
    buffer,
    sizeof(buffer),
    "STATUS: baro_init=%s imu_init=%s baro=%s imu=%s armable=%s\r\n",
    status.baroSensorInitialized ? "yes" : "no",
    status.imuSensorInitialized ? "yes" : "no",
    processStateString(status.baroTareState),
    processStateString(status.imuBiasCalibrationState),
    armable ? "yes" : "no"
  );
  consoleWrite(buffer);
}

void handleIdleCommand(PreflightCommand command) {
  switch (command) {
    case PreflightCommand::TareBaro:
      if (preflightRequestBaroTare()) {
        consoleWrite("OK: baro tare requested\r\n");
      } else {
        consoleWrite("ERR: baro tare request rejected\r\n");
      }
      break;

    case PreflightCommand::TareImu:
      if (preflightRequestImuBiasCalibration()) {
        consoleWrite("OK: imu bias calibration requested\r\n");
      } else {
        consoleWrite("ERR: imu bias calibration request rejected\r\n");
      }
      break;

    case PreflightCommand::Status:
      printPreflightStatus();
      break;

    case PreflightCommand::Arm: {
      bool armable = false;
      if (!preflightIsArmable(armable)) {
        consoleWrite("ERR: armability unavailable\r\n");
      } else if (!armable) {
        consoleWrite("ERR: preflight incomplete\r\n");
      } else if (!flightDataSetFlightState(FlightState::Armed)) {
        consoleWrite("ERR: failed to enter armed state\r\n");
      } else {
        consoleWrite("OK: state set to armed\r\n");
      }
      break;
    }

    case PreflightCommand::Unknown:
    default:
      consoleWrite("ERR: unknown command\r\n");
      break;
  }
}

void processIdleConsole() {
  auto* uart = consoleUart();
  if (uart == nullptr) {
    return;
  }

  static char commandBuffer[64]{};
  static std::size_t commandLength = 0u;

  uint8_t rxByte = 0u;
  const HAL_StatusTypeDef rxStatus = HAL_UART_Receive(
    uart,
    &rxByte,
    1u,
    cfg::console::rxTimeoutMs
  );

  if (rxStatus != HAL_OK) {
    return;
  }

  if ((rxByte == '\r') || (rxByte == '\n')) {
    if (commandLength == 0u) {
      return;
    }

    commandBuffer[commandLength] = '\0';
    const PreflightCommand command = parsePreflightCommand(commandBuffer);
    handleIdleCommand(command);
    commandLength = 0u;
    commandBuffer[0] = '\0';
    return;
  }

  if (commandLength < (sizeof(commandBuffer) - 1u)) {
    commandBuffer[commandLength] = static_cast<char>(rxByte);
    ++commandLength;
    commandBuffer[commandLength] = '\0';
  } else {
    commandLength = 0u;
    commandBuffer[0] = '\0';
    consoleWrite("ERR: command too long\r\n");
  }
}

static void supervisorTask(void* /*pvParameters*/) {
  TickType_t lastWakeTime = xTaskGetTickCount();

  if (!flightDataInit() || !preflightInit() || !stateMachineInit()) {
    consoleWrite("ERR: supervisor init failed\r\n");
  } else {
    consoleWrite("READY: idle preflight console\r\n");
  }

  // Compute once at startup (runtime-once mask)
  uint32_t supervisorNotifyMask = 0;
  for (const auto& s : supervised) {
    supervisorNotifyMask |= s.bit;
  }

  while (true) {
    const TickType_t now = xTaskGetTickCount();

    FlightState flightState{};
    if (!flightDataGetFlightState(flightState)) {
      vTaskDelayUntil(&lastWakeTime, period);
      continue;
    }

    if (flightState == FlightState::Idle) {
      processIdleConsole();
      vTaskDelayUntil(&lastWakeTime, period);
      continue;
    }

    /*
    EXPLANATION OF xTaskNotifyWait:
    - "notify_value" is a u32 internal to the supervisor task
    - first arg: bits to clear from notify_value on entry to this call
      - we don't want to clear any bits from notify_value yet, hence 0u
    - second arg: bits to clear from notify_value on exit from this call
      - we want to clear the mask bits from notify_value now; if the other
        tasks are working properly, they will repopulate these bits when
        calling "xTaskNotify"
    - third arg: between entry and exit, populate this variable with the
      current value of notify_value
      - this allows us to work with "notify_value" in the body of supervisorTask
        even after clearing "notify_value"
    - fourth arg: block time (time this call waits for a pending notification)
      - we don't want this call to block the task, hence 0s
    */
    uint32_t notifiedBits = 0;
    (void)xTaskNotifyWait(
      0u,                    
      supervisorNotifyMask,  
      &notifiedBits,
      0                      
    );

    // Update last-seen timestamps for any tasks that pinged.
    for (auto& s : supervised) {
      if (notifiedBits & s.bit) {
        s.lastSeen = now; // timestamp when supervisor observed the ping
      }
    }

    // Compute freshness for all supervised tasks.
    bool allFresh = true;
    for (const auto& s : supervised) {
      const bool fresh =
        (s.lastSeen != 0) &&
        ((now - s.lastSeen) <= s.window);
      allFresh &= fresh;
    }

    if (allFresh) {
      consoleWrite("Supervisor alive\r\n");
    }

    vTaskDelayUntil(&lastWakeTime, period);
  }
}

TaskHandle_t createSupervisorTask() {
  TaskHandle_t handle = nullptr;

  xTaskCreate(
    supervisorTask,
    "supervisor",
    cfg::task::supervisorStackWords,
    nullptr,
    cfg::task::supervisorPriority,
    &handle
  );

  return handle;
}
