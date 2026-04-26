#include "ImuBiasCalibrator.hpp"

#include <algorithm>
#include <cmath>

namespace {

constexpr float kGyroWindowSpreadLimitRadS = 0.05f;
constexpr float kAccelWindowSpreadLimitMps2 = 0.30f;
constexpr float kAccelMagnitudeMinMps2 = 8.8f;
constexpr float kAccelMagnitudeMaxMps2 = 10.8f;
constexpr float kGyroConvergenceDeltaRadS = 0.01f;
constexpr float kAccelConvergenceDeltaMps2 = 0.10f;

} // namespace

void ImuBiasCalibrator::setWindowSampleCount(uint32_t sampleCount) {
    windowSampleCount_ = sampleCount;
    invalidateInitialization();
}

void ImuBiasCalibrator::setRequiredConvergedWindows(uint32_t windowCount) {
    requiredConvergedWindows_ = windowCount;
    invalidateInitialization();
}

bool ImuBiasCalibrator::initialize() {
    if (windowSampleCount_ == 0u) {
        initStatus_ = ImuBiasCalibratorInitStatus::InvalidWindowSampleCount;
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::NotInitialized;
        return false;
    }

    if (requiredConvergedWindows_ == 0u) {
        initStatus_ = ImuBiasCalibratorInitStatus::InvalidRequiredConvergedWindows;
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::NotInitialized;
        return false;
    }

    reset();
    initStatus_ = ImuBiasCalibratorInitStatus::Ok;
    lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Ok;
    return true;
}

void ImuBiasCalibrator::reset() {
    calibrationInProgress_ = false;
    calibrationComplete_ = false;
    convergedWindowCount_ = 0u;
    hasPreviousAcceptedWindow_ = false;
    previousAcceptedGyroMean_ = {};
    previousAcceptedAccelMean_ = {};
    gyroBiasRadS_ = {};
    accelBaselineMps2_ = {};
    resetWindow();
}

void ImuBiasCalibrator::beginCalibration() {
    if (!isInitialized()) {
        return;
    }

    calibrationInProgress_ = true;
    calibrationComplete_ = false;
    convergedWindowCount_ = 0u;
    hasPreviousAcceptedWindow_ = false;
    previousAcceptedGyroMean_ = {};
    previousAcceptedAccelMean_ = {};
    gyroBiasRadS_ = {};
    accelBaselineMps2_ = {};
    resetWindow();
    lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Ok;
}

bool ImuBiasCalibrator::addSample(const drivers::BNO085_Vec3& gyroRadS,
                                  const drivers::BNO085_Vec3& accelMps2) {
    if (!isInitialized()) {
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::NotInitialized;
        return false;
    }

    if (!calibrationInProgress_) {
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::CalibrationNotInProgress;
        return false;
    }

    currentWindow_.gyroSum.x += gyroRadS.x;
    currentWindow_.gyroSum.y += gyroRadS.y;
    currentWindow_.gyroSum.z += gyroRadS.z;

    currentWindow_.accelSum.x += accelMps2.x;
    currentWindow_.accelSum.y += accelMps2.y;
    currentWindow_.accelSum.z += accelMps2.z;

    if (!currentWindow_.hasFirstSample) {
        currentWindow_.gyroMin = gyroRadS;
        currentWindow_.gyroMax = gyroRadS;
        currentWindow_.accelMin = accelMps2;
        currentWindow_.accelMax = accelMps2;
        currentWindow_.hasFirstSample = true;
    } else {
        currentWindow_.gyroMin.x = std::min(currentWindow_.gyroMin.x, gyroRadS.x);
        currentWindow_.gyroMin.y = std::min(currentWindow_.gyroMin.y, gyroRadS.y);
        currentWindow_.gyroMin.z = std::min(currentWindow_.gyroMin.z, gyroRadS.z);

        currentWindow_.gyroMax.x = std::max(currentWindow_.gyroMax.x, gyroRadS.x);
        currentWindow_.gyroMax.y = std::max(currentWindow_.gyroMax.y, gyroRadS.y);
        currentWindow_.gyroMax.z = std::max(currentWindow_.gyroMax.z, gyroRadS.z);

        currentWindow_.accelMin.x = std::min(currentWindow_.accelMin.x, accelMps2.x);
        currentWindow_.accelMin.y = std::min(currentWindow_.accelMin.y, accelMps2.y);
        currentWindow_.accelMin.z = std::min(currentWindow_.accelMin.z, accelMps2.z);

        currentWindow_.accelMax.x = std::max(currentWindow_.accelMax.x, accelMps2.x);
        currentWindow_.accelMax.y = std::max(currentWindow_.accelMax.y, accelMps2.y);
        currentWindow_.accelMax.z = std::max(currentWindow_.accelMax.z, accelMps2.z);
    }

    ++currentWindow_.sampleCount;

    if (currentWindow_.sampleCount < windowSampleCount_) {
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Ok;
        return true;
    }

    return finalizeWindow();
}

bool ImuBiasCalibrator::isInitialized() const {
    return initStatus_ == ImuBiasCalibratorInitStatus::Ok;
}

bool ImuBiasCalibrator::calibrationInProgress() const {
    return calibrationInProgress_;
}

bool ImuBiasCalibrator::isCalibrationComplete() const {
    return calibrationComplete_;
}

uint32_t ImuBiasCalibrator::windowSampleCount() const {
    return windowSampleCount_;
}

uint32_t ImuBiasCalibrator::currentWindowSampleCount() const {
    return currentWindow_.sampleCount;
}

uint32_t ImuBiasCalibrator::requiredConvergedWindows() const {
    return requiredConvergedWindows_;
}

uint32_t ImuBiasCalibrator::convergedWindowCount() const {
    return convergedWindowCount_;
}

const drivers::BNO085_Vec3& ImuBiasCalibrator::gyroBiasRadS() const {
    return gyroBiasRadS_;
}

const drivers::BNO085_Vec3& ImuBiasCalibrator::accelBaselineMps2() const {
    return accelBaselineMps2_;
}

ImuBiasCalibratorInitStatus ImuBiasCalibrator::initStatus() const {
    return initStatus_;
}

ImuBiasCalibratorSampleStatus ImuBiasCalibrator::lastSampleStatus() const {
    return lastSampleStatus_;
}

float ImuBiasCalibrator::accelMagnitude(const drivers::BNO085_Vec3& accelMps2) {
    return std::sqrt(
        (accelMps2.x * accelMps2.x) +
        (accelMps2.y * accelMps2.y) +
        (accelMps2.z * accelMps2.z)
    );
}

float ImuBiasCalibrator::axisSpread(float minValue, float maxValue) {
    return std::fabs(maxValue - minValue);
}

float ImuBiasCalibrator::axisDelta(float lhs, float rhs) {
    return std::fabs(lhs - rhs);
}

drivers::BNO085_Vec3 ImuBiasCalibrator::computeMean(const drivers::BNO085_Vec3& sum,
                                                    uint32_t sampleCount) {
    const float invCount = 1.0f / static_cast<float>(sampleCount);

    drivers::BNO085_Vec3 mean{};
    mean.x = sum.x * invCount;
    mean.y = sum.y * invCount;
    mean.z = sum.z * invCount;
    return mean;
}

void ImuBiasCalibrator::invalidateInitialization() {
    initStatus_ = ImuBiasCalibratorInitStatus::NotInitialized;
    lastSampleStatus_ = ImuBiasCalibratorSampleStatus::NotInitialized;
    reset();
}

void ImuBiasCalibrator::resetWindow() {
    currentWindow_ = {};
}

bool ImuBiasCalibrator::finalizeWindow() {
    const drivers::BNO085_Vec3 meanGyro =
        computeMean(currentWindow_.gyroSum, currentWindow_.sampleCount);
    const drivers::BNO085_Vec3 meanAccel =
        computeMean(currentWindow_.accelSum, currentWindow_.sampleCount);

    if (!windowPassesStabilityChecks(meanGyro, meanAccel)) {
        convergedWindowCount_ = 0u;
        hasPreviousAcceptedWindow_ = false;
        resetWindow();
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::WindowRejected;
        return true;
    }

    if (!hasPreviousAcceptedWindow_) {
        previousAcceptedGyroMean_ = meanGyro;
        previousAcceptedAccelMean_ = meanAccel;
        hasPreviousAcceptedWindow_ = true;
        convergedWindowCount_ = 0u;
        resetWindow();
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Ok;
        return true;
    }

    if (windowPassesConvergenceChecks(meanGyro, meanAccel)) {
        ++convergedWindowCount_;
    } else {
        convergedWindowCount_ = 0u;
    }

    previousAcceptedGyroMean_ = meanGyro;
    previousAcceptedAccelMean_ = meanAccel;

    if (convergedWindowCount_ >= requiredConvergedWindows_) {
        gyroBiasRadS_ = meanGyro;
        accelBaselineMps2_ = meanAccel;
        calibrationInProgress_ = false;
        calibrationComplete_ = true;
        resetWindow();
        lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Converged;
        return true;
    }

    resetWindow();
    lastSampleStatus_ = ImuBiasCalibratorSampleStatus::Ok;
    return true;
}

bool ImuBiasCalibrator::windowPassesStabilityChecks(
    const drivers::BNO085_Vec3& meanGyro,
    const drivers::BNO085_Vec3& meanAccel) const {
    (void)meanGyro;

    const float accelMagnitudeMps2 = accelMagnitude(meanAccel);
    if ((accelMagnitudeMps2 < kAccelMagnitudeMinMps2) ||
        (accelMagnitudeMps2 > kAccelMagnitudeMaxMps2)) {
        return false;
    }

    if (axisSpread(currentWindow_.gyroMin.x, currentWindow_.gyroMax.x) >=
        kGyroWindowSpreadLimitRadS) {
        return false;
    }

    if (axisSpread(currentWindow_.gyroMin.y, currentWindow_.gyroMax.y) >=
        kGyroWindowSpreadLimitRadS) {
        return false;
    }

    if (axisSpread(currentWindow_.gyroMin.z, currentWindow_.gyroMax.z) >=
        kGyroWindowSpreadLimitRadS) {
        return false;
    }

    if (axisSpread(currentWindow_.accelMin.x, currentWindow_.accelMax.x) >=
        kAccelWindowSpreadLimitMps2) {
        return false;
    }

    if (axisSpread(currentWindow_.accelMin.y, currentWindow_.accelMax.y) >=
        kAccelWindowSpreadLimitMps2) {
        return false;
    }

    if (axisSpread(currentWindow_.accelMin.z, currentWindow_.accelMax.z) >=
        kAccelWindowSpreadLimitMps2) {
        return false;
    }

    return true;
}

bool ImuBiasCalibrator::windowPassesConvergenceChecks(
    const drivers::BNO085_Vec3& meanGyro,
    const drivers::BNO085_Vec3& meanAccel) const {
    if (axisDelta(meanGyro.x, previousAcceptedGyroMean_.x) >=
        kGyroConvergenceDeltaRadS) {
        return false;
    }

    if (axisDelta(meanGyro.y, previousAcceptedGyroMean_.y) >=
        kGyroConvergenceDeltaRadS) {
        return false;
    }

    if (axisDelta(meanGyro.z, previousAcceptedGyroMean_.z) >=
        kGyroConvergenceDeltaRadS) {
        return false;
    }

    if (axisDelta(meanAccel.x, previousAcceptedAccelMean_.x) >=
        kAccelConvergenceDeltaMps2) {
        return false;
    }

    if (axisDelta(meanAccel.y, previousAcceptedAccelMean_.y) >=
        kAccelConvergenceDeltaMps2) {
        return false;
    }

    if (axisDelta(meanAccel.z, previousAcceptedAccelMean_.z) >=
        kAccelConvergenceDeltaMps2) {
        return false;
    }

    return true;
}
