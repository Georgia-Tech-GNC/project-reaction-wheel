#pragma once

#include <cstdint>

#include "Vector3.hpp"

enum class ImuBiasCalibratorInitStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    InvalidWindowSampleCount,
    InvalidRequiredConvergedWindows,
};

enum class ImuBiasCalibratorSampleStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    CalibrationNotInProgress,
    WindowRejected,
    Converged,
};

class ImuBiasCalibrator {
public:
    void setWindowSampleCount(uint32_t sampleCount);
    void setRequiredConvergedWindows(uint32_t windowCount);
    bool initialize();
    void reset();
    void beginCalibration();
    bool addSample(const Vector3& gyroRadS,
                   const Vector3& accelMps2);

    bool isInitialized() const;
    bool calibrationInProgress() const;
    bool isCalibrationComplete() const;

    uint32_t windowSampleCount() const;
    uint32_t currentWindowSampleCount() const;
    uint32_t requiredConvergedWindows() const;
    uint32_t convergedWindowCount() const;

    const Vector3& gyroBiasRadS() const;
    const Vector3& accelBaselineMps2() const;

    ImuBiasCalibratorInitStatus initStatus() const;
    ImuBiasCalibratorSampleStatus lastSampleStatus() const;

private:
    struct WindowStats {
        uint32_t sampleCount{0};
        Vector3 gyroSum{};
        Vector3 accelSum{};
        Vector3 gyroMin{};
        Vector3 gyroMax{};
        Vector3 accelMin{};
        Vector3 accelMax{};
        bool hasFirstSample{false};
    };

    static float accelMagnitude(const Vector3& accelMps2);
    static float axisSpread(float minValue, float maxValue);
    static float axisDelta(float lhs, float rhs);
    static Vector3 computeMean(const Vector3& sum, uint32_t sampleCount);

    void invalidateInitialization();
    void resetWindow();
    bool finalizeWindow();
    bool windowPassesStabilityChecks(const Vector3& meanGyro,
                                     const Vector3& meanAccel) const;
    bool windowPassesConvergenceChecks(const Vector3& meanGyro,
                                       const Vector3& meanAccel) const;

    uint32_t windowSampleCount_{50};
    uint32_t requiredConvergedWindows_{4};
    bool calibrationInProgress_{false};
    bool calibrationComplete_{false};
    uint32_t convergedWindowCount_{0};
    bool hasPreviousAcceptedWindow_{false};
    WindowStats currentWindow_{};
    Vector3 previousAcceptedGyroMean_{};
    Vector3 previousAcceptedAccelMean_{};
    Vector3 gyroBiasRadS_{};
    Vector3 accelBaselineMps2_{};
    ImuBiasCalibratorInitStatus initStatus_{ImuBiasCalibratorInitStatus::NotInitialized};
    ImuBiasCalibratorSampleStatus lastSampleStatus_{ImuBiasCalibratorSampleStatus::NotInitialized};
};
