#include "state_machine.hpp"

#include <cmath>

#include "FreeRTOS.h"
#include "semphr.h"

#include "flight_data.hpp"
#include "utils/FlightState.hpp"

namespace {

struct StateMachineData {
    uint32_t launchDetectCount{0};
    uint32_t unsafeAttitudeCount{0};
    uint32_t apogeeDetectCount{0};
    uint32_t landedDetectCount{0};
    float maxAltitudeM{0.0f};
    float landedBaselineAltitudeM{0.0f};
};

StateMachineData g_stateMachineData{};
SemaphoreHandle_t g_stateMachineMutex{nullptr};

/**
 * @brief IMU launch-detect threshold.
 *
 * The launch condition is acceleration magnitude above 2.0 g for
 * 50 ms. At 100 Hz, this corresponds to 5 consecutive IMU updates.
 */
constexpr float kLaunchAccelThresholdG = 2.0f;
constexpr uint32_t kLaunchDetectCountRequired = 5;

/**
 * @brief Unsafe-attitude threshold during ascent.
 *
 * The unsafe-attitude condition is tilt above 45 deg for 120 ms.
 * At 100 Hz, this corresponds to 12 consecutive IMU updates.
 */
constexpr float kUnsafeTiltThresholdDeg = 45.0f;
constexpr uint32_t kUnsafeTiltCountRequired = 12;

/**
 * @brief Barometric apogee-detect threshold.
 *
 * The apogee condition is a drop of at least 8 m below the running
 * max altitude for 120 ms. At 50 Hz, this corresponds to 6 consecutive
 * barometer updates. Apogee detection is inhibited until altitude has
 * exceeded 100 m.
 */
constexpr float kApogeeDropThresholdM = 8.0f;
constexpr float kApogeeEnableAltitudeM = 100.0f;
constexpr uint32_t kApogeeDetectCountRequired = 6;

/**
 * @brief Barometric landed-detect threshold.
 *
 * The landed condition is altitude remaining within +/-2 m of a
 * fixed baseline for 3 s. At 50 Hz, this corresponds to 150 consecutive
 * barometer updates.
 */
constexpr float kLandedWindowHalfWidthM = 2.0f;
constexpr uint32_t kLandedDetectCountRequired = 150;

void resetImuCounters(StateMachineData& data) {
    data.launchDetectCount = 0;
    data.unsafeAttitudeCount = 0;
}

void resetBaroCounters(StateMachineData& data) {
    data.apogeeDetectCount = 0;
    data.landedDetectCount = 0;
}

bool publishFlightState(FlightState nextState) {
    return flightDataSetFlightState(nextState);
}

bool transitionToRecovery(StateMachineData& data, float altitudeM) {
    resetBaroCounters(data);
    data.landedBaselineAltitudeM = altitudeM;
    return publishFlightState(FlightState::Recovery);
}

} // namespace

bool stateMachineInit() {
    if (g_stateMachineMutex == nullptr) {
        g_stateMachineMutex = xSemaphoreCreateMutex();
        if (g_stateMachineMutex == nullptr) {
            return false;
        }
    }

    configASSERT(g_stateMachineMutex != nullptr);

    if (xSemaphoreTake(g_stateMachineMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_stateMachineData = StateMachineData{};

    const bool ok = publishFlightState(FlightState::Idle);

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool updateFlightStateFromImu(float accelMagnitudeG, float tiltDeg) {
    FlightState flightState{};
    if (!flightDataGetFlightState(flightState)) {
        return false;
    }

    configASSERT(g_stateMachineMutex != nullptr);

    if (xSemaphoreTake(g_stateMachineMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = true;

    if (flightState == FlightState::Armed) {
        if (accelMagnitudeG > kLaunchAccelThresholdG) {
            ++g_stateMachineData.launchDetectCount;
        } else {
            g_stateMachineData.launchDetectCount = 0;
        }

        if (g_stateMachineData.launchDetectCount >= kLaunchDetectCountRequired) {
            resetImuCounters(g_stateMachineData);
            resetBaroCounters(g_stateMachineData);
            g_stateMachineData.maxAltitudeM = 0.0f;
            g_stateMachineData.landedBaselineAltitudeM = 0.0f;
            ok = publishFlightState(FlightState::Ascent);
        }
    } else if (flightState == FlightState::Ascent) {
        if (tiltDeg > kUnsafeTiltThresholdDeg) {
            ++g_stateMachineData.unsafeAttitudeCount;
        } else {
            g_stateMachineData.unsafeAttitudeCount = 0;
        }

        if (g_stateMachineData.unsafeAttitudeCount >= kUnsafeTiltCountRequired) {
            resetImuCounters(g_stateMachineData);
            ok = publishFlightState(FlightState::NoControl);
        }
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool updateFlightStateFromBaro(float altitudeM) {
    FlightState flightState{};
    if (!flightDataGetFlightState(flightState)) {
        return false;
    }

    configASSERT(g_stateMachineMutex != nullptr);

    if (xSemaphoreTake(g_stateMachineMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = true;

    if ((flightState == FlightState::Ascent) ||
        (flightState == FlightState::NoControl)) {
        if (altitudeM > g_stateMachineData.maxAltitudeM) {
            g_stateMachineData.maxAltitudeM = altitudeM;
            g_stateMachineData.apogeeDetectCount = 0;
        } else {
            const float altitudeDropM = g_stateMachineData.maxAltitudeM - altitudeM;
            const bool apogeeEnabled = g_stateMachineData.maxAltitudeM >= kApogeeEnableAltitudeM;

            if (apogeeEnabled && (altitudeDropM >= kApogeeDropThresholdM)) {
                ++g_stateMachineData.apogeeDetectCount;
            } else {
                g_stateMachineData.apogeeDetectCount = 0;
            }
        }

        if (g_stateMachineData.apogeeDetectCount >= kApogeeDetectCountRequired) {
            ok = transitionToRecovery(g_stateMachineData, altitudeM);
        }
    } else if (flightState == FlightState::Recovery) {
        const float altitudeErrorM =
            std::fabs(altitudeM - g_stateMachineData.landedBaselineAltitudeM);

        if (altitudeErrorM <= kLandedWindowHalfWidthM) {
            ++g_stateMachineData.landedDetectCount;
        } else {
            g_stateMachineData.landedBaselineAltitudeM = altitudeM;
            g_stateMachineData.landedDetectCount = 1;
        }

        if (g_stateMachineData.landedDetectCount >= kLandedDetectCountRequired) {
            ok = publishFlightState(FlightState::Landed);
        }
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool forceNoControl() {
    FlightState flightState{};
    if (!flightDataGetFlightState(flightState)) {
        return false;
    }

    configASSERT(g_stateMachineMutex != nullptr);

    if (xSemaphoreTake(g_stateMachineMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = true;

    if ((flightState == FlightState::Armed) ||
        (flightState == FlightState::Ascent)) {
        resetImuCounters(g_stateMachineData);
        ok = publishFlightState(FlightState::NoControl);
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}
