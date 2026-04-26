#pragma once

#include <cstdint>

#include "drivers/BNO085.hpp"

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
    bool addSample(const drivers::BNO085_Vec3& gyroRadS,
                   const drivers::BNO085_Vec3& accelMps2);

    bool isInitialized() const;
    bool calibrationInProgress() const;
    bool isCalibrationComplete() const;

    uint32_t windowSampleCount() const;
    uint32_t currentWindowSampleCount() const;
    uint32_t requiredConvergedWindows() const;
    uint32_t convergedWindowCount() const;

    const drivers::BNO085_Vec3& gyroBiasRadS() const;
    const drivers::BNO085_Vec3& accelBaselineMps2() const;

    ImuBiasCalibratorInitStatus initStatus() const;
    ImuBiasCalibratorSampleStatus lastSampleStatus() const;

private:
    struct WindowStats {
        uint32_t sampleCount{0};
        drivers::BNO085_Vec3 gyroSum{};
        drivers::BNO085_Vec3 accelSum{};
        drivers::BNO085_Vec3 gyroMin{};
        drivers::BNO085_Vec3 gyroMax{};
        drivers::BNO085_Vec3 accelMin{};
        drivers::BNO085_Vec3 accelMax{};
        bool hasFirstSample{false};
    };

    static float accelMagnitude(const drivers::BNO085_Vec3& accelMps2);
    static float axisSpread(float minValue, float maxValue);
    static float axisDelta(float lhs, float rhs);
    static drivers::BNO085_Vec3 computeMean(const drivers::BNO085_Vec3& sum, uint32_t sampleCount);

    void invalidateInitialization();
    void resetWindow();
    bool finalizeWindow();
    bool windowPassesStabilityChecks(const drivers::BNO085_Vec3& meanGyro,
                                     const drivers::BNO085_Vec3& meanAccel) const;
    bool windowPassesConvergenceChecks(const drivers::BNO085_Vec3& meanGyro,
                                       const drivers::BNO085_Vec3& meanAccel) const;

    uint32_t windowSampleCount_{50};
    uint32_t requiredConvergedWindows_{4};
    bool calibrationInProgress_{false};
    bool calibrationComplete_{false};
    uint32_t convergedWindowCount_{0};
    bool hasPreviousAcceptedWindow_{false};
    WindowStats currentWindow_{};
    drivers::BNO085_Vec3 previousAcceptedGyroMean_{};
    drivers::BNO085_Vec3 previousAcceptedAccelMean_{};
    drivers::BNO085_Vec3 gyroBiasRadS_{};
    drivers::BNO085_Vec3 accelBaselineMps2_{};
    ImuBiasCalibratorInitStatus initStatus_{ImuBiasCalibratorInitStatus::NotInitialized};
    ImuBiasCalibratorSampleStatus lastSampleStatus_{ImuBiasCalibratorSampleStatus::NotInitialized};
};
