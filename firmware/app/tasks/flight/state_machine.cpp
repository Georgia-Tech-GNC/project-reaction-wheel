#include "state_machine.hpp"

#include <cmath>

#include "FreeRTOS.h"
#include "semphr.h"

#include "flight_data.hpp"
#include "utils/FlightState.hpp"
#include "utils/config.hpp"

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
        if (accelMagnitudeG > cfg::fsm::launchAccelG) {
            ++g_stateMachineData.launchDetectCount;
        } else {
            g_stateMachineData.launchDetectCount = 0;
        }

        if (g_stateMachineData.launchDetectCount >= cfg::fsm::launchCount) {
            resetImuCounters(g_stateMachineData);
            resetBaroCounters(g_stateMachineData);
            g_stateMachineData.maxAltitudeM = 0.0f;
            g_stateMachineData.landedBaselineAltitudeM = 0.0f;
            ok = publishFlightState(FlightState::Ascent);
        }
    } else if (flightState == FlightState::Ascent) {
        if (tiltDeg > cfg::fsm::unsafeTiltDeg) {
            ++g_stateMachineData.unsafeAttitudeCount;
        } else {
            g_stateMachineData.unsafeAttitudeCount = 0;
        }

        if (g_stateMachineData.unsafeAttitudeCount >= cfg::fsm::unsafeTiltCount) {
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
            const bool apogeeEnabled =
                g_stateMachineData.maxAltitudeM >= cfg::fsm::apogeeEnableM;

            if (apogeeEnabled && (altitudeDropM >= cfg::fsm::apogeeDropM)) {
                ++g_stateMachineData.apogeeDetectCount;
            } else {
                g_stateMachineData.apogeeDetectCount = 0;
            }
        }

        if (g_stateMachineData.apogeeDetectCount >= cfg::fsm::apogeeCount) {
            ok = transitionToRecovery(g_stateMachineData, altitudeM);
        }
    } else if (flightState == FlightState::Recovery) {
        const float altitudeErrorM =
            std::fabs(altitudeM - g_stateMachineData.landedBaselineAltitudeM);

        if (altitudeErrorM <= cfg::fsm::landedWindowM) {
            ++g_stateMachineData.landedDetectCount;
        } else {
            g_stateMachineData.landedBaselineAltitudeM = altitudeM;
            g_stateMachineData.landedDetectCount = 1;
        }

        if (g_stateMachineData.landedDetectCount >= cfg::fsm::landedCount) {
            ok = publishFlightState(FlightState::Landed);
        }
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool armFromSupervisor() {
    FlightState flightState{};
    if (!flightDataGetFlightState(flightState)) {
        return false;
    }

    configASSERT(g_stateMachineMutex != nullptr);

    if (xSemaphoreTake(g_stateMachineMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = true;

    if (flightState == FlightState::Idle) {
        resetImuCounters(g_stateMachineData);
        resetBaroCounters(g_stateMachineData);
        g_stateMachineData.maxAltitudeM = 0.0f;
        g_stateMachineData.landedBaselineAltitudeM = 0.0f;
        ok = publishFlightState(FlightState::Armed);
    } else {
        ok = false;
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool disarmFromSupervisor() {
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
        resetImuCounters(g_stateMachineData);
        resetBaroCounters(g_stateMachineData);
        g_stateMachineData.maxAltitudeM = 0.0f;
        g_stateMachineData.landedBaselineAltitudeM = 0.0f;
        ok = publishFlightState(FlightState::Idle);
    } else {
        ok = false;
    }

    xSemaphoreGive(g_stateMachineMutex);
    return ok;
}

bool forceNoControlFromSupervisor() {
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
