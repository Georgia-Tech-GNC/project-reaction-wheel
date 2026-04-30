#include "flight_tasks.hpp"

#include "flight_data.hpp"
#include "preflight.hpp"
#include "state_machine.hpp"
#include "utils/FlightState.hpp"
#include "utils/ImuBiasCalibrator.hpp"
#include "utils/Quaternion.hpp"
#include "utils/Vector3.hpp"
#include "utils/config.hpp"
#include "utils/constants.hpp"
#include "utils/time.hpp"

#include "drivers/BNO085.hpp"
#include "main.h"
#include "platform/stm32h7/config.hpp"
#include "platform/stm32h7/bno085_sh2_hal.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

namespace {

using drivers::BNO085;
using drivers::BNO085_ReportConfig;
using platform::stm32h7::Bno085Sh2Hal;
using platform::stm32h7::SpiTransferDev;

constexpr TickType_t kInitRetryDelay =
    pdMS_TO_TICKS(cfg::task::sensorInitRetryMs);
constexpr uint32_t kIdleInitPublishIntervalLoops = 10u;

bool initializeImu(BNO085& imu, const BNO085_ReportConfig& reportConfig) {
    return imu.initialize(reportConfig);
}

void serviceAvailableReports(BNO085& imu) {
    for (uint32_t i = 0; i < cfg::bno::maxPacketsPerService; ++i) {
        if (!imu.dataReady()) {
            break;
        }

        imu.service();
    }
}

Vector3 biasCorrectedGyro(const Vector3& gyroRadS,
                          const ImuBiasCalibrator& biasCalibrator) {
    if (!biasCalibrator.isCalibrationComplete()) {
        return gyroRadS;
    }

    const Vector3& biasRadS = biasCalibrator.gyroBiasRadS();
    return {
        .x = gyroRadS.x - biasRadS.x,
        .y = gyroRadS.y - biasRadS.y,
        .z = gyroRadS.z - biasRadS.z,
    };
}

void imuTask(void* pvParameters) {
    auto supervisorHandle = static_cast<TaskHandle_t>(pvParameters);

    SpiTransferDev spi({
        .hspi = platform::stm32h7::flightImuSpi(),
        .cs_port = platform::stm32h7::flightImuCsPort(),
        .cs_pin = platform::stm32h7::flightImuCsPin(),
        .spi_timeout_ms = 100,
    });

    Bno085Sh2Hal hal({
        .spi = &spi,
        .hintn_port = platform::stm32h7::flightImuHintnPort(),
        .hintn_pin = platform::stm32h7::flightImuHintnPin(),
        .rst_port = platform::stm32h7::flightImuRstPort(),
        .rst_pin = platform::stm32h7::flightImuRstPin(),
    });

    BNO085 imu(hal);

    BNO085_ReportConfig reportConfig{};
    reportConfig.interval_us = cfg::bno::reportIntervalUs;
    reportConfig.rotation_vector = true;
    reportConfig.accel = true;
    reportConfig.gyro = true;
    reportConfig.mag = false;
    reportConfig.linear_accel = false;
    reportConfig.gravity = false;
    reportConfig.game_rotation_vector = false;

    ImuBiasCalibrator biasCalibrator;
    const bool calibratorInitialized = biasCalibrator.initialize();

    bool imuInitialized = false;
    uint32_t idleInitPublishCounter = 0u;
    TickType_t lastInitAttempt = xTaskGetTickCount() - kInitRetryDelay;
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        const TickType_t nowTicks = xTaskGetTickCount();

        FlightState flightState{};
        if (!flightDataGetFlightState(flightState)) {
            vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_IMU_PERIOD);
            continue;
        }

        if (flightState == FlightState::Idle) {
            if (!imuInitialized && ((nowTicks - lastInitAttempt) >= kInitRetryDelay)) {
                imuInitialized = initializeImu(imu, reportConfig);
                preflightSetImuSensorInitialized(imuInitialized);
                idleInitPublishCounter = 0u;
                lastInitAttempt = nowTicks;
            }

            if (imuInitialized) {
                if (idleInitPublishCounter == 0u) {
                    preflightSetImuSensorInitialized(true);
                }
                idleInitPublishCounter =
                    (idleInitPublishCounter + 1u) % kIdleInitPublishIntervalLoops;
            }

            if (imuInitialized) {
                serviceAvailableReports(imu);

                Quaternion attitude{};
                Vector3 gyroRadS{};
                Vector3 accelMps2{};

                const bool newAttitude = imu.readQuaternion(attitude);
                const bool newGyro = imu.readGyro(gyroRadS);
                const bool newAccel = imu.readAccel(accelMps2);

                if (newAttitude && newGyro && newAccel) {
                    const Vector3 correctedGyroRadS =
                        biasCorrectedGyro(gyroRadS, biasCalibrator);
                    const uint32_t updateUs = highResolutionTimeUs();
                    flightDataUpdateImu(
                        correctedGyroRadS.x,
                        attitude,
                        accelMps2,
                        updateUs
                    );
                }

                bool shouldBeginCalibration = false;
                if (calibratorInitialized &&
                    preflightTryBeginImuCalibration(shouldBeginCalibration) &&
                    shouldBeginCalibration) {
                    biasCalibrator.beginCalibration();
                }

                if (calibratorInitialized &&
                    biasCalibrator.calibrationInProgress() &&
                    newGyro &&
                    newAccel) {
                    if (biasCalibrator.addSample(gyroRadS, accelMps2) &&
                        biasCalibrator.isCalibrationComplete()) {
                        preflightCompleteImuCalibration();
                    }
                }
            }
        } else {
            serviceAvailableReports(imu);

            Quaternion attitude{};
            Vector3 gyroRadS{};
            Vector3 accelMps2{};

            const bool newAttitude = imu.readQuaternion(attitude);
            const bool newGyro = imu.readGyro(gyroRadS);
            const bool newAccel = imu.readAccel(accelMps2);

            if (newAttitude && newGyro && newAccel) {
                const uint32_t updateUs = highResolutionTimeUs();
                const Vector3 correctedGyroRadS =
                    biasCorrectedGyro(gyroRadS, biasCalibrator);
                const float accelG = magnitude(accelMps2) / constants::kStandardGravityMps2;
                const float tiltDeg = tiltFromBodyXToWorldVerticalDeg(attitude);

                if (flightDataUpdateImu(
                        correctedGyroRadS.x,
                        attitude,
                        accelMps2,
                        updateUs
                    ) &&
                    updateFlightStateFromImu(accelG, tiltDeg)) {
                    xTaskNotify(supervisorHandle, SPR_NOTIFY_IMU_BIT, eSetBits);
                }
            }
        }
        
        vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_IMU_PERIOD);
    }
}

} // namespace

void createImuTask(TaskHandle_t supervisorHandle) {
    xTaskCreate(
        imuTask,
        "imu",
        cfg::task::imuStackWords,
        static_cast<void*>(supervisorHandle),
        cfg::task::imuPriority,
        nullptr
    );
}
