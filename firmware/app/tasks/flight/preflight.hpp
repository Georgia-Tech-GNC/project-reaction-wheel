#pragma once

#include "FreeRTOS.h"
#include <cstdint>

enum class PreflightAction : uint8_t {
    None = 0,
    BaroTare,
    ImuBiasCalibration,
};

enum class PreflightProcessState : uint8_t {
    NotStarted = 0,
    Requested,
    InProgress,
    Complete,
    Failed,
};

struct PreflightStatus {
    PreflightAction activeAction{PreflightAction::None};
    bool baroSensorInitialized{false};
    bool imuSensorInitialized{false};
    PreflightProcessState baroTareState{PreflightProcessState::NotStarted};
    PreflightProcessState imuBiasCalibrationState{PreflightProcessState::NotStarted};
};

/**
 * @brief Initializes shared preflight coordination state.
 *
 * @return True on success.
 */
bool preflightInit();

/**
 * @brief Requests operator-driven barometer tare.
 *
 * @return True if the request was accepted.
 */
bool preflightRequestBaroTare();

/**
 * @brief Requests operator-driven IMU bias calibration.
 *
 * @return True if the request was accepted.
 */
bool preflightRequestImuBiasCalibration();

/**
 * @brief Publishes whether the barometer driver has initialized successfully.
 *
 * @param initialized True after successful driver initialization.
 * @return True on successful status access.
 */
bool preflightSetBaroSensorInitialized(bool initialized);

/**
 * @brief Publishes whether the IMU driver has initialized successfully.
 *
 * @param initialized True after successful driver initialization.
 * @return True on successful status access.
 */
bool preflightSetImuSensorInitialized(bool initialized);

/**
 * @brief Attempts to begin the requested barometer tare.
 *
 * @param outShouldStart True if the barometer task should start tare now.
 * @return True on successful status access.
 */
bool preflightTryBeginBaroTare(bool& outShouldStart);

/**
 * @brief Attempts to begin the requested IMU bias calibration.
 *
 * @param outShouldStart True if the IMU task should start calibration now.
 * @return True on successful status access.
 */
bool preflightTryBeginImuBiasCalibration(bool& outShouldStart);

/**
 * @brief Marks barometer tare complete.
 *
 * @return True if the completion was accepted.
 */
bool preflightCompleteBaroTare();

/**
 * @brief Marks IMU bias calibration complete.
 *
 * @return True if the completion was accepted.
 */
bool preflightCompleteImuBiasCalibration();

/**
 * @brief Marks barometer tare failed.
 *
 * @return True if the failure was accepted.
 */
bool preflightFailBaroTare();

/**
 * @brief Marks IMU bias calibration failed.
 *
 * @return True if the failure was accepted.
 */
bool preflightFailImuBiasCalibration();

/**
 * @brief Reads the current preflight status snapshot.
 *
 * @param out Current preflight status.
 * @return True on success.
 */
bool preflightReadStatus(PreflightStatus& out);

/**
 * @brief Reports whether preflight requirements for arming are satisfied.
 *
 * @param outArmable True when sensors are initialized, baro tare is complete,
 * and IMU bias calibration is complete.
 * @return True on success.
 */
bool preflightIsArmable(bool& outArmable);
