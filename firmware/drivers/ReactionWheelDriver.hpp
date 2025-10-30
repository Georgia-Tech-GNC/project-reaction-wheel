#pragma once
#include <cstdint>
#include "stm32h7xx_hal_tim.h"

struct ReactionWheelStatus {
    float commanded_duty;
    float commanded_rpm;
    bool enabled;
    bool fault;
};

class ReactionWheelDriver {
public:
    void init();
    void enable(bool en);
    void setDuty(float duty);
    void setTargetRPM(float rpm);
    ReactionWheelStatus getStatus() const;

private:
    ReactionWheelStatus status_;
    float min_duty_ = 0.0f;
    float max_duty_ = 1.0f;

    TIM_HandleTypeDef* pwm_timer_ = nullptr;
    uint32_t pwm_channel_ = 0;

    void updatePWM(float duty);
};