#pragma once

#include <cstdint>

enum class BaroAltitudeEstimatorInitStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    InvalidRequiredTareSamples,
};

enum class BaroAltitudeEstimatorSampleStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    TareNotComplete,
    TareNotInProgress,
    InvalidPressure,
};

class BaroAltitudeEstimator {
public:
    void setRequiredTareSamples(uint32_t requiredTareSamples);

    bool initialize();
    void reset();

    void beginTare();
    bool addTareSample(float pressurePa);

    bool isInitialized() const;
    bool tareInProgress() const;
    bool isTareComplete() const;

    uint32_t requiredTareSamples() const;
    uint32_t tareSampleCount() const;
    float referencePressurePa() const;
    float lastAltitudeM() const;

    BaroAltitudeEstimatorInitStatus initStatus() const;
    BaroAltitudeEstimatorSampleStatus lastSampleStatus() const;

    bool processSample(float pressurePa, float& altitudeM);

private:
    void invalidateInitialization();

    uint32_t requiredTareSamples_{50};
    BaroAltitudeEstimatorInitStatus initStatus_{BaroAltitudeEstimatorInitStatus::NotInitialized};
    BaroAltitudeEstimatorSampleStatus lastSampleStatus_{BaroAltitudeEstimatorSampleStatus::NotInitialized};
    bool tareInProgress_{false};
    bool tareComplete_{false};
    uint32_t tareSampleCount_{0};
    float tarePressureSumPa_{0.0f};
    float referencePressurePa_{0.0f};
    float lastAltitudeM_{0.0f};
};
