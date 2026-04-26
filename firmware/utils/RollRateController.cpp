#include "RollRateController.hpp"

#include <algorithm>

namespace {

float clampSymmetric(float value, float maxMagnitude) {
    return std::clamp(value, -maxMagnitude, maxMagnitude);
}

} // namespace

void RollRateController::setKP(float kP) {
    config_.kP = kP;
    invalidateInitialization();
}

void RollRateController::setKI(float kI) {
    config_.kI = kI;
    invalidateInitialization();
}

void RollRateController::setKD(float kD) {
    config_.kD = kD;
    invalidateInitialization();
}

void RollRateController::setGains(float kP, float kI, float kD) {
    config_.kP = kP;
    config_.kI = kI;
    config_.kD = kD;
    invalidateInitialization();
}

void RollRateController::setBeta(float beta) {
    config_.beta = beta;
    invalidateInitialization();
}

void RollRateController::setGamma(float gamma) {
    config_.gamma = gamma;
    invalidateInitialization();
}

void RollRateController::setDesiredRollRateRadS(float desiredRollRateRadS) {
    config_.desiredRollRateRadS = desiredRollRateRadS;
    invalidateInitialization();
}

void RollRateController::setMotorTorqueConstantKt(float motorTorqueConstantKt) {
    config_.motorTorqueConstantKt = motorTorqueConstantKt;
    invalidateInitialization();
}

bool RollRateController::initialize() {
    initStatus_ = RollRateControllerInitStatus::NotInitialized;
    lastStepStatus_ = RollRateControllerStepStatus::NotInitialized;
    integralEnabled_ = false;
    hasPreviousStart_ = false;
    prevStartUs_ = 0;
    prevError_ = 0.0f;
    filteredErrorDot_ = 0.0f;
    integratorState_ = 0.0f;
    prevTauMaxNm_ = 0.0f;

    if ((config_.kP < 0.0f) || (config_.kI < 0.0f) || (config_.kD < 0.0f)) {
        initStatus_ = RollRateControllerInitStatus::NegativeGain;
        return false;
    }

    if ((config_.beta < 0.0f) || (config_.beta > 1.0f)) {
        initStatus_ = RollRateControllerInitStatus::InvalidBeta;
        return false;
    }

    if (config_.motorTorqueConstantKt <= 0.0f) {
        initStatus_ = RollRateControllerInitStatus::InvalidMotorTorqueConstant;
        return false;
    }

    integralEnabled_ = config_.kI > 0.0f;
    if (integralEnabled_ && ((config_.gamma <= 0.0f) || (config_.gamma >= 1.0f))) {
        initStatus_ = RollRateControllerInitStatus::InvalidGamma;
        return false;
    }

    initStatus_ = RollRateControllerInitStatus::Ok;
    lastStepStatus_ = RollRateControllerStepStatus::Ok;
    return true;
}

void RollRateController::reset() {
    hasPreviousStart_ = false;
    prevStartUs_ = 0;
    prevError_ = 0.0f;
    filteredErrorDot_ = 0.0f;
    integratorState_ = 0.0f;
    prevTauMaxNm_ = 0.0f;
    lastStepStatus_ = (initStatus_ == RollRateControllerInitStatus::Ok)
                          ? RollRateControllerStepStatus::Ok
                          : RollRateControllerStepStatus::NotInitialized;
}

bool RollRateController::step(uint32_t startUs,
                              float measuredRollRateRadS,
                              float tauMaxNm,
                              RollRateControllerOutput& out) {
    out = RollRateControllerOutput{};

    if (initStatus_ != RollRateControllerInitStatus::Ok) {
        lastStepStatus_ = RollRateControllerStepStatus::NotInitialized;
        return false;
    }

    if (tauMaxNm < 0.0f) {
        lastStepStatus_ = RollRateControllerStepStatus::InvalidTauMax;
        return false;
    }

    const float error = config_.desiredRollRateRadS - measuredRollRateRadS;

    float dtS = 0.0f;
    float filteredErrorDot = 0.0f;

    if (!hasPreviousStart_) {
        hasPreviousStart_ = true;
        prevStartUs_ = startUs;
    } else {
        const uint32_t dtUs = startUs - prevStartUs_;
        if (dtUs == 0U) {
            lastStepStatus_ = RollRateControllerStepStatus::InvalidDt;
            return false;
        }

        dtS = static_cast<float>(dtUs) * 1.0e-6f;

        const float rawErrorDot = (error - prevError_) / dtS;
        filteredErrorDot =
            (config_.beta * filteredErrorDot_) + ((1.0f - config_.beta) * rawErrorDot);
    }

    float tauCmd = 0.0f;

    if (!integralEnabled_) {
        const float tauPre =
            (config_.kP * error) + (config_.kD * filteredErrorDot);
        tauCmd = clampSymmetric(tauPre, tauMaxNm);
        integratorState_ = 0.0f;
    } else {
        const float tauIMax = config_.gamma * tauMaxNm;
        const float xIMax = tauIMax / config_.kI;

        const float xI0 = clampSymmetric(integratorState_, xIMax);
        const float tauPre =
            (config_.kP * error) + (config_.kI * xI0) + (config_.kD * filteredErrorDot);

        tauCmd = clampSymmetric(tauPre, tauMaxNm);

        float xIClamped = xI0;
        if (dtS > 0.0f) {
            const float xICandidate = xI0 + (error * dtS);
            xIClamped = clampSymmetric(xICandidate, xIMax);
        }

        const bool windupHigh = (tauPre > tauMaxNm) && (error > 0.0f);
        const bool windupLow = (tauPre < -tauMaxNm) && (error < 0.0f);

        integratorState_ = (windupHigh || windupLow) ? xI0 : xIClamped;
    }

    const float motorCurrentCmdA = -tauCmd / config_.motorTorqueConstantKt;

    prevStartUs_ = startUs;
    prevError_ = error;
    filteredErrorDot_ = filteredErrorDot;
    prevTauMaxNm_ = tauMaxNm;
    lastStepStatus_ = RollRateControllerStepStatus::Ok;

    out.dtS = dtS;
    out.errorRadS = error;
    out.filteredErrorDotRadS2 = filteredErrorDot;
    out.tauMaxNm = tauMaxNm;
    out.tauCmdNm = tauCmd;
    out.motorCurrentCmdA = motorCurrentCmdA;
    return true;
}

bool RollRateController::isInitialized() const {
    return initStatus_ == RollRateControllerInitStatus::Ok;
}

bool RollRateController::integralEnabled() const {
    return integralEnabled_;
}

RollRateControllerInitStatus RollRateController::initStatus() const {
    return initStatus_;
}

RollRateControllerStepStatus RollRateController::lastStepStatus() const {
    return lastStepStatus_;
}

float RollRateController::kP() const {
    return config_.kP;
}

float RollRateController::kI() const {
    return config_.kI;
}

float RollRateController::kD() const {
    return config_.kD;
}

float RollRateController::beta() const {
    return config_.beta;
}

float RollRateController::gamma() const {
    return config_.gamma;
}

float RollRateController::desiredRollRateRadS() const {
    return config_.desiredRollRateRadS;
}

float RollRateController::motorTorqueConstantKt() const {
    return config_.motorTorqueConstantKt;
}

uint32_t RollRateController::previousStartUs() const {
    return prevStartUs_;
}

float RollRateController::previousTauMaxNm() const {
    return prevTauMaxNm_;
}

void RollRateController::invalidateInitialization() {
    integralEnabled_ = false;
    initStatus_ = RollRateControllerInitStatus::NotInitialized;
    lastStepStatus_ = RollRateControllerStepStatus::NotInitialized;
}
