#pragma once

#include <cstdint>

struct RollRateControllerConfig {
    float kP{0.0f};
    float kI{0.0f};
    float kD{0.0f};
    float beta{0.8f};
    float gamma{0.5f};
    float desiredRollRateRadS{0.0f};
    float motorTorqueConstantKt{0.0f};
};

struct RollRateControllerOutput {
    float dtS{0.0f};
    float errorRadS{0.0f};
    float filteredErrorDotRadS2{0.0f};
    float tauMaxNm{0.0f};
    float tauCmdNm{0.0f};
    float motorCurrentCmdA{0.0f};
};

enum class RollRateControllerInitStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    NegativeGain,
    InvalidBeta,
    InvalidGamma,
    InvalidMotorTorqueConstant,
};

enum class RollRateControllerStepStatus : uint8_t {
    Ok = 0,
    NotInitialized,
    InvalidDt,
    InvalidTauMax,
};

class RollRateController {
public:
    void setKP(float kP);
    void setKI(float kI);
    void setKD(float kD);
    void setGains(float kP, float kI, float kD);
    void setBeta(float beta);
    void setGamma(float gamma);
    void setDesiredRollRateRadS(float desiredRollRateRadS);
    void setMotorTorqueConstantKt(float motorTorqueConstantKt);

    bool initialize();
    void reset();

    bool step(uint32_t startUs,
              float measuredRollRateRadS,
              float tauMaxNm,
              RollRateControllerOutput& out);

    bool isInitialized() const;
    bool integralEnabled() const;

    RollRateControllerInitStatus initStatus() const;
    RollRateControllerStepStatus lastStepStatus() const;

    float kP() const;
    float kI() const;
    float kD() const;
    float beta() const;
    float gamma() const;
    float desiredRollRateRadS() const;
    float motorTorqueConstantKt() const;

    uint32_t previousStartUs() const;
    float previousTauMaxNm() const;

private:
    void invalidateInitialization();

    RollRateControllerConfig config_{};
    RollRateControllerInitStatus initStatus_{RollRateControllerInitStatus::NotInitialized};
    RollRateControllerStepStatus lastStepStatus_{RollRateControllerStepStatus::NotInitialized};
    bool integralEnabled_{false};
    bool hasPreviousStart_{false};
    uint32_t prevStartUs_{0};
    float prevError_{0.0f};
    float filteredErrorDot_{0.0f};
    float integratorState_{0.0f};
    float prevTauMaxNm_{0.0f};
};
