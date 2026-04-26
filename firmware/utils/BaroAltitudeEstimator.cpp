#include "BaroAltitudeEstimator.hpp"

#include <cmath>

namespace {

constexpr float kStandardAtmosphereScaleHeightM = 44330.0f;
constexpr float kPressureExponent = 0.190294957f;

} // namespace

void BaroAltitudeEstimator::setRequiredTareSamples(uint32_t requiredTareSamples) {
    requiredTareSamples_ = requiredTareSamples;
    invalidateInitialization();
}

bool BaroAltitudeEstimator::initialize() {
    initStatus_ = BaroAltitudeEstimatorInitStatus::NotInitialized;
    lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::NotInitialized;
    tareInProgress_ = false;
    tareComplete_ = false;
    tareSampleCount_ = 0;
    tarePressureSumPa_ = 0.0f;
    referencePressurePa_ = 0.0f;
    lastAltitudeM_ = 0.0f;

    if (requiredTareSamples_ == 0U) {
        initStatus_ = BaroAltitudeEstimatorInitStatus::InvalidRequiredTareSamples;
        return false;
    }

    initStatus_ = BaroAltitudeEstimatorInitStatus::Ok;
    lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::TareNotComplete;
    return true;
}

void BaroAltitudeEstimator::reset() {
    tareInProgress_ = false;
    tareComplete_ = false;
    tareSampleCount_ = 0;
    tarePressureSumPa_ = 0.0f;
    referencePressurePa_ = 0.0f;
    lastAltitudeM_ = 0.0f;
    lastSampleStatus_ = (initStatus_ == BaroAltitudeEstimatorInitStatus::Ok)
                            ? BaroAltitudeEstimatorSampleStatus::TareNotComplete
                            : BaroAltitudeEstimatorSampleStatus::NotInitialized;
}

void BaroAltitudeEstimator::beginTare() {
    tareInProgress_ = initStatus_ == BaroAltitudeEstimatorInitStatus::Ok;
    tareComplete_ = false;
    tareSampleCount_ = 0;
    tarePressureSumPa_ = 0.0f;
    referencePressurePa_ = 0.0f;
    lastAltitudeM_ = 0.0f;
    lastSampleStatus_ = (initStatus_ == BaroAltitudeEstimatorInitStatus::Ok)
                            ? BaroAltitudeEstimatorSampleStatus::TareNotComplete
                            : BaroAltitudeEstimatorSampleStatus::NotInitialized;
}

bool BaroAltitudeEstimator::addTareSample(float pressurePa) {
    if (initStatus_ != BaroAltitudeEstimatorInitStatus::Ok) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::NotInitialized;
        return false;
    }

    if (!tareInProgress_) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::TareNotInProgress;
        return false;
    }

    if (pressurePa <= 0.0f) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::InvalidPressure;
        return false;
    }

    tarePressureSumPa_ += pressurePa;
    ++tareSampleCount_;

    if (tareSampleCount_ >= requiredTareSamples_) {
        referencePressurePa_ =
            tarePressureSumPa_ / static_cast<float>(tareSampleCount_);
        tareInProgress_ = false;
        tareComplete_ = true;
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::Ok;
    } else {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::TareNotComplete;
    }

    return true;
}

bool BaroAltitudeEstimator::isInitialized() const {
    return initStatus_ == BaroAltitudeEstimatorInitStatus::Ok;
}

bool BaroAltitudeEstimator::tareInProgress() const {
    return tareInProgress_;
}

bool BaroAltitudeEstimator::isTareComplete() const {
    return tareComplete_;
}

uint32_t BaroAltitudeEstimator::requiredTareSamples() const {
    return requiredTareSamples_;
}

uint32_t BaroAltitudeEstimator::tareSampleCount() const {
    return tareSampleCount_;
}

float BaroAltitudeEstimator::referencePressurePa() const {
    return referencePressurePa_;
}

float BaroAltitudeEstimator::lastAltitudeM() const {
    return lastAltitudeM_;
}

BaroAltitudeEstimatorInitStatus BaroAltitudeEstimator::initStatus() const {
    return initStatus_;
}

BaroAltitudeEstimatorSampleStatus BaroAltitudeEstimator::lastSampleStatus() const {
    return lastSampleStatus_;
}

bool BaroAltitudeEstimator::processSample(float pressurePa, float& altitudeM) {
    altitudeM = 0.0f;

    if (initStatus_ != BaroAltitudeEstimatorInitStatus::Ok) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::NotInitialized;
        return false;
    }

    if (!tareComplete_) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::TareNotComplete;
        return false;
    }

    if ((pressurePa <= 0.0f) || (referencePressurePa_ <= 0.0f)) {
        lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::InvalidPressure;
        return false;
    }

    const float pressureRatio = pressurePa / referencePressurePa_;
    altitudeM =
        kStandardAtmosphereScaleHeightM *
        (1.0f - std::pow(pressureRatio, kPressureExponent));

    lastAltitudeM_ = altitudeM;
    lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::Ok;
    return true;
}

void BaroAltitudeEstimator::invalidateInitialization() {
    initStatus_ = BaroAltitudeEstimatorInitStatus::NotInitialized;
    lastSampleStatus_ = BaroAltitudeEstimatorSampleStatus::NotInitialized;
    tareInProgress_ = false;
    tareComplete_ = false;
    tareSampleCount_ = 0;
    tarePressureSumPa_ = 0.0f;
    referencePressurePa_ = 0.0f;
    lastAltitudeM_ = 0.0f;
}
