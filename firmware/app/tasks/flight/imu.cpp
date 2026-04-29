#include "flight_tasks.hpp"

#include "flight_data.hpp"
#include "preflight.hpp"
#include "utils/FlightState.hpp"
#include "utils/ImuBiasCalibrator.hpp"
#include "utils/time.hpp"

#include "drivers/BNO085.hpp"
#include "main.h"
#include "platform/stm32h7/flight_sensor_config.hpp"
#include "platform/stm32h7/bno085_sh2_hal.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

namespace {

using drivers::BNO085;
using drivers::BNO085_EulerDeg;
using drivers::BNO085_ReportConfig;
using drivers::BNO085_Vec3;
using platform::stm32h7::Bno085Sh2Hal;
using platform::stm32h7::SpiTransferDev;

constexpr TickType_t kInitRetryDelay = pdMS_TO_TICKS(1000);

constexpr uint32_t kStackWords = 3072;
constexpr UBaseType_t kPriority = 3;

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
    reportConfig.interval_us = 10000;
    reportConfig.rotation_vector = true;
    reportConfig.accel = true;
    reportConfig.gyro = true;
    reportConfig.mag = false;
    reportConfig.linear_accel = false;
    reportConfig.gravity = false;
    reportConfig.game_rotation_vector = false;

    ImuBiasCalibrator biasCalibrator;
    const bool calibratorInitialized = biasCalibrator.initialize();

    bool imuInitialized = imu.initialize(reportConfig);
    TickType_t lastInitAttempt = xTaskGetTickCount();
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (true) {
        const TickType_t nowTicks = xTaskGetTickCount();

        if (!imuInitialized && ((nowTicks - lastInitAttempt) >= kInitRetryDelay)) {
            imuInitialized = imu.initialize(reportConfig);
            lastInitAttempt = nowTicks;

            if (!imuInitialized) {
                vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_IMU_PERIOD);
                continue;
            }
        }

        FlightState flightState{};
        if (!flightDataGetFlightState(flightState)) {
            vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_IMU_PERIOD);
            continue;
        }

        if (flightState == FlightState::Idle) {
            if (imuInitialized) {
                imu.service();

                BNO085_EulerDeg eulerDeg{};
                BNO085_Vec3 gyroRadS{};
                BNO085_Vec3 accelMps2{};

                const bool haveEuler = imu.readEulerDeg(eulerDeg);
                const bool haveGyro = imu.readGyro(gyroRadS);
                const bool haveAccel = imu.readAccel(accelMps2);

                if (haveEuler && haveGyro) {
                    const uint32_t updateUs = highResolutionTimeUs();
                    flightDataUpdateImu(
                        gyroRadS.x,
                        eulerDeg.roll,
                        eulerDeg.pitch,
                        eulerDeg.yaw,
                        updateUs
                    );
                }

                bool shouldBeginCalibration = false;
                if (calibratorInitialized &&
                    preflightTryBeginImuBiasCalibration(shouldBeginCalibration) &&
                    shouldBeginCalibration) {
                    biasCalibrator.beginCalibration();
                }

                if (calibratorInitialized &&
                    biasCalibrator.calibrationInProgress() &&
                    haveGyro &&
                    haveAccel) {
                    if (biasCalibrator.addSample(gyroRadS, accelMps2) &&
                        biasCalibrator.isCalibrationComplete()) {
                        preflightCompleteImuBiasCalibration();
                    }
                }
            }
        } else {
            // Flight-mode IMU sampling and state-machine updates will go here.
            xTaskNotify(supervisorHandle, SPR_NOTIFY_IMU_BIT, eSetBits);
        }
        
        vTaskDelayUntil(&lastWakeTime, FLIGHT_TASK_IMU_PERIOD);
    }
}

} // namespace

void createImuTask(TaskHandle_t supervisorHandle) {
    xTaskCreate(
        imuTask,
        "imu",
        kStackWords,
        static_cast<void*>(supervisorHandle),
        kPriority,
        nullptr
    );
}
