#pragma once

#include <cstdint>

enum RocketFaultFlags : uint32_t {
    Fault_None = 0u,

    Fault_ControlHeartbeatStale = 1u << 0,
    Fault_ImuHeartbeatStale = 1u << 1,
    Fault_BaroHeartbeatStale = 1u << 2,
    Fault_StorageHeartbeatStale = 1u << 3,
    Fault_PyroHeartbeatStale = 1u << 4,

    Fault_SupervisorForcedNoControl = 1u << 5,
    Fault_SupervisorDisarmedFromArmed = 1u << 6,

    Fault_BaroTareFailed = 1u << 7,
    Fault_ImuCalibrationFailed = 1u << 8,
    Fault_ImuTareFailed = 1u << 9,

    Fault_ConsoleRxOverflow = 1u << 10,
};

const char* rocketFaultFlagName(uint32_t faultFlag);
