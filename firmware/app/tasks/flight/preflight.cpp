#include "preflight.hpp"

#include "FreeRTOS.h"
#include "semphr.h"

namespace {

SemaphoreHandle_t g_preflightMutex{nullptr};
PreflightStatus g_preflightStatus{};

bool requestAction(PreflightAction action, PreflightProcessState& processState) {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = false;

    if ((g_preflightStatus.activeAction == PreflightAction::None) &&
        (processState != PreflightProcessState::InProgress)) {
        g_preflightStatus.activeAction = action;
        processState = PreflightProcessState::Requested;
        ok = true;
    }

    xSemaphoreGive(g_preflightMutex);

    return ok;
}

bool tryBeginAction(PreflightAction action,
                    PreflightProcessState& processState,
                    bool& outShouldStart) {
    outShouldStart = false;

    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    if ((g_preflightStatus.activeAction == action) &&
        (processState == PreflightProcessState::Requested)) {
        processState = PreflightProcessState::InProgress;
        outShouldStart = true;
    }

    xSemaphoreGive(g_preflightMutex);

    return true;
}

bool finishAction(PreflightAction action,
                  PreflightProcessState& processState,
                  PreflightProcessState finishedState) {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    bool ok = false;

    if ((g_preflightStatus.activeAction == action) &&
        (processState == PreflightProcessState::InProgress)) {
        processState = finishedState;
        g_preflightStatus.activeAction = PreflightAction::None;
        ok = true;
    }

    xSemaphoreGive(g_preflightMutex);

    return ok;
}

bool setSensorInitialized(bool& sensorInitialized, bool initialized) {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    sensorInitialized = initialized;

    xSemaphoreGive(g_preflightMutex);

    return true;
}

} // namespace

bool preflightInit() {
    if (g_preflightMutex != nullptr) {
        return true;
    }

    g_preflightMutex = xSemaphoreCreateMutex();

    if (g_preflightMutex == nullptr) {
        return false;
    }

    g_preflightStatus = {};

    return true;
}

bool preflightResetAll() {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    g_preflightStatus = {};

    xSemaphoreGive(g_preflightMutex);
    return true;
}

bool preflightRequestBaroTare() {
    return requestAction(PreflightAction::BaroTare, g_preflightStatus.baroTareState);
}

bool preflightRequestImuCalibration() {
    return requestAction(PreflightAction::ImuCalibration,
                         g_preflightStatus.imuCalibrationState);
}

bool preflightSetBaroSensorInitialized(bool initialized) {
    return setSensorInitialized(g_preflightStatus.baroSensorInitialized, initialized);
}

bool preflightSetImuSensorInitialized(bool initialized) {
    return setSensorInitialized(g_preflightStatus.imuSensorInitialized, initialized);
}

bool preflightTryBeginBaroTare(bool& outShouldStart) {
    return tryBeginAction(PreflightAction::BaroTare,
                          g_preflightStatus.baroTareState,
                          outShouldStart);
}

bool preflightTryBeginImuCalibration(bool& outShouldStart) {
    return tryBeginAction(PreflightAction::ImuCalibration,
                          g_preflightStatus.imuCalibrationState,
                          outShouldStart);
}

bool preflightCompleteBaroTare() {
    return finishAction(PreflightAction::BaroTare,
                        g_preflightStatus.baroTareState,
                        PreflightProcessState::Complete);
}

bool preflightCompleteImuCalibration() {
    return finishAction(PreflightAction::ImuCalibration,
                        g_preflightStatus.imuCalibrationState,
                        PreflightProcessState::Complete);
}

bool preflightFailBaroTare() {
    return finishAction(PreflightAction::BaroTare,
                        g_preflightStatus.baroTareState,
                        PreflightProcessState::Failed);
}

bool preflightFailImuCalibration() {
    return finishAction(PreflightAction::ImuCalibration,
                        g_preflightStatus.imuCalibrationState,
                        PreflightProcessState::Failed);
}

bool preflightReadStatus(PreflightStatus& out) {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    out = g_preflightStatus;

    xSemaphoreGive(g_preflightMutex);

    return true;
}

bool preflightIsArmable(bool& outArmable) {
    if (g_preflightMutex == nullptr) {
        return false;
    }

    if (xSemaphoreTake(g_preflightMutex, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    outArmable =
        g_preflightStatus.baroSensorInitialized &&
        g_preflightStatus.imuSensorInitialized &&
        (g_preflightStatus.baroTareState == PreflightProcessState::Complete) &&
        (g_preflightStatus.imuCalibrationState == PreflightProcessState::Complete) &&
        (g_preflightStatus.activeAction == PreflightAction::None);

    xSemaphoreGive(g_preflightMutex);

    return true;
}
