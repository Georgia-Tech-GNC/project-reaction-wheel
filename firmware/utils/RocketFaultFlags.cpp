#include "RocketFaultFlags.hpp"

const char* rocketFaultFlagName(uint32_t faultFlag) {
    switch (faultFlag) {
        case Fault_ControlHeartbeatStale:
            return "control_heartbeat_stale";
        case Fault_ImuHeartbeatStale:
            return "imu_heartbeat_stale";
        case Fault_BaroHeartbeatStale:
            return "baro_heartbeat_stale";
        case Fault_StorageHeartbeatStale:
            return "storage_heartbeat_stale";
        case Fault_PyroHeartbeatStale:
            return "pyro_heartbeat_stale";
        case Fault_SupervisorForcedNoControl:
            return "supervisor_forced_no_control";
        case Fault_SupervisorDisarmedFromArmed:
            return "supervisor_disarmed_from_armed";
        case Fault_BaroTareFailed:
            return "baro_tare_failed";
        case Fault_ImuCalibrationFailed:
            return "imu_calibration_failed";
        case Fault_ImuTareFailed:
            return "imu_tare_failed";
        case Fault_ConsoleRxOverflow:
            return "console_rx_overflow";
        default:
            return "unknown_fault";
    }
}
