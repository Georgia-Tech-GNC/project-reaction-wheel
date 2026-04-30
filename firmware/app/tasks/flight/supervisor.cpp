#include "flight_tasks.hpp"

#include <array>
#include <cstdint>
#include <cstdio>

#include "flight_data.hpp"
#include "platform/stm32h7/console.hpp"
#include "preflight.hpp"
#include "state_machine.hpp"
#include "utils/FlightState.hpp"
#include "utils/PreflightConsoleParser.hpp"
#include "utils/RocketFaultFlags.hpp"
#include "utils/config.hpp"
#include "utils/time.hpp"

const TickType_t period = FLIGHT_TASK_SUPERVISOR_PERIOD;
constexpr TickType_t freshnessWindow =
    pdMS_TO_TICKS(cfg::task::supervisorFreshMs);
constexpr uint32_t kMaxConsoleBytesPerCycle = 16u;

struct PreflightFailureTracker {
    PreflightStatus previous{};
    bool hasPrevious{false};
};

enum class FaultPolicy : uint8_t {
    CriticalNoControl = 0,
    RecordOnly,
};

struct Supervised {
    uint32_t bit;
    uint32_t faultBit;
    const char* name;
    TickType_t window;
    TickType_t lastSeen;
    bool wasStale;
    FaultPolicy launchedPolicy;
};

static std::array<Supervised, 3> supervised = {{
    { SPR_NOTIFY_CONTROL_BIT, Fault_ControlHeartbeatStale, "control",
      freshnessWindow, 0, false, FaultPolicy::CriticalNoControl },
    { SPR_NOTIFY_IMU_BIT, Fault_ImuHeartbeatStale, "imu",
      freshnessWindow, 0, false, FaultPolicy::CriticalNoControl },
    { SPR_NOTIFY_BARO_BIT, Fault_BaroHeartbeatStale, "baro",
      freshnessWindow, 0, false, FaultPolicy::RecordOnly },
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

bool consoleAllowed(FlightState state) {
    return (state == FlightState::Idle) || (state == FlightState::Armed);
}

bool isLaunched(FlightState state) {
    return (state != FlightState::Idle) && (state != FlightState::Armed);
}

void consoleWrite(const char* text) {
    platform::stm32h7::console::write(text);
}

void recordFault(uint32_t faultMask) {
    if (faultMask == 0u) {
        return;
    }

    flightDataSetFault(faultMask, highResolutionTimeUs());
}

void resetSupervisionGrace(TickType_t now) {
    for (auto& s : supervised) {
        s.lastSeen = now;
        s.wasStale = false;
    }
}

void printPreflightStatus() {
    PreflightStatus status{};
    RocketState snapshot{};
    bool armable = false;

    if (!preflightReadStatus(status) ||
        !preflightIsArmable(armable) ||
        !flightDataReadSnapshot(snapshot)) {
        consoleWrite("ERR: preflight status unavailable\r\n");
        return;
    }

    char buffer[256]{};
    std::snprintf(
        buffer,
        sizeof(buffer),
        "STATUS: baro_init=%s imu_init=%s baro_tare=%s imu_calibration=%s armable=%s faults=0x%08lx last_fault_us=%lu\r\n",
        status.baroSensorInitialized ? "yes" : "no",
        status.imuSensorInitialized ? "yes" : "no",
        processStateString(status.baroTareState),
        processStateString(status.imuCalibrationState),
        armable ? "yes" : "no",
        static_cast<unsigned long>(snapshot.faultFlags),
        static_cast<unsigned long>(snapshot.lastFaultTimeUs)
    );
    consoleWrite(buffer);
}

void printFaults() {
    RocketState snapshot{};
    if (!flightDataReadSnapshot(snapshot)) {
        consoleWrite("ERR: faults unavailable\r\n");
        return;
    }

    char header[96]{};
    std::snprintf(
        header,
        sizeof(header),
        "FAULTS: mask=0x%08lx last_fault_us=%lu\r\n",
        static_cast<unsigned long>(snapshot.faultFlags),
        static_cast<unsigned long>(snapshot.lastFaultTimeUs)
    );
    consoleWrite(header);

    if (snapshot.faultFlags == 0u) {
        consoleWrite("FAULTS: none\r\n");
        return;
    }

    constexpr std::array<uint32_t, 11> faultBits = {{
        Fault_ControlHeartbeatStale,
        Fault_ImuHeartbeatStale,
        Fault_BaroHeartbeatStale,
        Fault_StorageHeartbeatStale,
        Fault_PyroHeartbeatStale,
        Fault_SupervisorForcedNoControl,
        Fault_SupervisorDisarmedFromArmed,
        Fault_BaroTareFailed,
        Fault_ImuCalibrationFailed,
        Fault_ImuTareFailed,
        Fault_ConsoleRxOverflow,
    }};

    for (const uint32_t faultBit : faultBits) {
        if ((snapshot.faultFlags & faultBit) != 0u) {
            char line[80]{};
            std::snprintf(
                line,
                sizeof(line),
                "FAULT: %s\r\n",
                rocketFaultFlagName(faultBit)
            );
            consoleWrite(line);
        }
    }
}

void resetPreflightFailureTracker(PreflightFailureTracker& tracker) {
    tracker.previous = {};
    tracker.hasPrevious = false;
}

void recordPreflightFailureTransition(const char* message,
                                      uint32_t faultMask) {
    recordFault(faultMask);
    consoleWrite(message);
}

void processPreflightFailureTransitions(PreflightFailureTracker& tracker) {
    PreflightStatus current{};
    if (!preflightReadStatus(current)) {
        return;
    }

    if (!tracker.hasPrevious) {
        tracker.previous = current;
        tracker.hasPrevious = true;
        return;
    }

    if ((tracker.previous.baroTareState != PreflightProcessState::Failed) &&
        (current.baroTareState == PreflightProcessState::Failed)) {
        recordPreflightFailureTransition(
            "ERR: baro tare failed\r\n",
            Fault_BaroTareFailed
        );
    }

    if ((tracker.previous.imuCalibrationState != PreflightProcessState::Failed) &&
        (current.imuCalibrationState == PreflightProcessState::Failed)) {
        recordPreflightFailureTransition(
            "ERR: imu calibration failed\r\n",
            Fault_ImuCalibrationFailed
        );
    }

    tracker.previous = current;
}

void disarmAndResetPreflightFromFault() {
    const bool disarmed = disarmFromSupervisor();
    const bool reset = preflightResetAll();

    recordFault(Fault_SupervisorDisarmedFromArmed);

    if (disarmed && reset) {
        consoleWrite("ERR: task fault detected; disarmed and reset preflight\r\n");
    } else {
        consoleWrite("ERR: task fault detected; disarm/reset failed\r\n");
    }
}

void handlePreflightCommand(PreflightConsoleCommand command,
                            FlightState flightState) {
    switch (command) {
        case PreflightConsoleCommand::TareBaro:
            if (flightState != FlightState::Idle) {
                consoleWrite("ERR: tare_baro only allowed in idle\r\n");
            } else if (preflightRequestBaroTare()) {
                consoleWrite("OK: baro tare requested\r\n");
            } else {
                consoleWrite("ERR: baro tare request rejected\r\n");
            }
            break;

        case PreflightConsoleCommand::CalibrateImu:
            if (flightState != FlightState::Idle) {
                consoleWrite("ERR: calibrate_imu only allowed in idle\r\n");
            } else if (preflightRequestImuCalibration()) {
                consoleWrite("OK: imu calibration requested\r\n");
            } else {
                consoleWrite("ERR: imu calibration request rejected\r\n");
            }
            break;

        case PreflightConsoleCommand::Status:
            printPreflightStatus();
            break;

        case PreflightConsoleCommand::ReadFaults:
            printFaults();
            break;

        case PreflightConsoleCommand::ClearFaults:
            if (flightState != FlightState::Idle) {
                consoleWrite("ERR: clear_faults only allowed in idle\r\n");
            } else if (flightDataResetFaults()) {
                consoleWrite("OK: faults cleared\r\n");
            } else {
                consoleWrite("ERR: failed to clear faults\r\n");
            }
            break;

        case PreflightConsoleCommand::Arm: {
            if (flightState != FlightState::Idle) {
                consoleWrite("ERR: arm only allowed in idle\r\n");
                break;
            }

            bool armable = false;
            if (!preflightIsArmable(armable)) {
                consoleWrite("ERR: armability unavailable\r\n");
            } else if (!armable) {
                consoleWrite("ERR: preflight incomplete\r\n");
            } else if (!armFromSupervisor()) {
                consoleWrite("ERR: failed to enter armed state\r\n");
            } else {
                consoleWrite("OK: state set to armed\r\n");
            }
            break;
        }

        case PreflightConsoleCommand::Disarm:
            if (flightState != FlightState::Armed) {
                consoleWrite("ERR: disarm only allowed in armed\r\n");
            } else if (!disarmFromSupervisor()) {
                consoleWrite("ERR: failed to disarm\r\n");
            } else if (!preflightResetAll()) {
                consoleWrite("ERR: disarmed; failed to reset preflight\r\n");
            } else {
                consoleWrite("OK: disarmed; preflight reset\r\n");
            }
            break;

        case PreflightConsoleCommand::LineOverflow:
            recordFault(Fault_ConsoleRxOverflow);
            consoleWrite("ERR: command too long\r\n");
            break;

        case PreflightConsoleCommand::Unknown:
        default:
            consoleWrite("ERR: unknown command\r\n");
            break;
    }
}

void processConsole(PreflightConsoleParser& parser, FlightState& flightState) {
    for (uint32_t i = 0; i < kMaxConsoleBytesPerCycle; ++i) {
        uint8_t rxByte = 0u;
        if (!platform::stm32h7::console::readByte(rxByte)) {
            return;
        }

        PreflightConsoleCommand command{};
        if (parser.ingestByte(rxByte, command)) {
            handlePreflightCommand(command, flightState);
            flightDataGetFlightState(flightState);
        }
    }
}

void handleStaleTask(Supervised& task, FlightState flightState) {
    recordFault(task.faultBit);

    char line[96]{};
    std::snprintf(
        line,
        sizeof(line),
        "ERR: %s heartbeat stale\r\n",
        task.name
    );

    if (consoleAllowed(flightState)) {
        consoleWrite(line);
    }

    if (flightState == FlightState::Armed) {
        disarmAndResetPreflightFromFault();
        return;
    }

    if (isLaunched(flightState) &&
        (task.launchedPolicy == FaultPolicy::CriticalNoControl)) {
        recordFault(Fault_SupervisorForcedNoControl);
        forceNoControlFromSupervisor();
    }
}

void processSupervisorHeartbeats(FlightState flightState,
                                 TickType_t now,
                                 uint32_t supervisorNotifyMask) {
    uint32_t notifiedBits = 0;
    (void)xTaskNotifyWait(
        0u,
        supervisorNotifyMask,
        &notifiedBits,
        0
    );

    for (auto& s : supervised) {
        if ((notifiedBits & s.bit) != 0u) {
            s.lastSeen = now;
        }
    }

    for (auto& s : supervised) {
        const bool stale =
            (s.lastSeen == 0u) ||
            ((now - s.lastSeen) > s.window);

        if (stale && !s.wasStale) {
            handleStaleTask(s, flightState);
            if (flightState == FlightState::Armed) {
                return;
            }
        }

        s.wasStale = stale;
    }
}

static void supervisorTask(void* /*pvParameters*/) {
    TickType_t lastWakeTime = xTaskGetTickCount();
    PreflightConsoleParser consoleParser{};
    PreflightFailureTracker preflightFailureTracker{};
    FlightState previousFlightState = FlightState::Idle;

    if (!flightDataInit() || !preflightInit() || !stateMachineInit()) {
        consoleWrite("ERR: supervisor init failed\r\n");
    } else {
        consoleWrite("READY: idle preflight console\r\n");
    }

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

        if (flightState != previousFlightState) {
            resetSupervisionGrace(now);
            consoleParser.reset();
            resetPreflightFailureTracker(preflightFailureTracker);
            previousFlightState = flightState;
        }

        if (consoleAllowed(flightState)) {
            processPreflightFailureTransitions(preflightFailureTracker);
            processConsole(consoleParser, flightState);
            if (flightState != previousFlightState) {
                resetSupervisionGrace(now);
                consoleParser.reset();
                resetPreflightFailureTracker(preflightFailureTracker);
                previousFlightState = flightState;
            }
        }

        if (flightState != FlightState::Idle) {
            processSupervisorHeartbeats(
                flightState,
                now,
                supervisorNotifyMask
            );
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
