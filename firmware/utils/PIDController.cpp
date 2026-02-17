#include "PIDController.hpp"
#include <algorithm>

PIDController::PIDController(float kp, float ki, float kd,
                             float base_u_min, float base_u_max, float gamma)
  : kP{kp}, kI{ki}, kD{kd},
    base_u_min{base_u_min}, base_u_max{base_u_max},
    gamma{gamma}, prevError{0.0f}, I_stored{0.0f} {

}

float PIDController::getkP() const {
    return kP;
}

float PIDController::getkI() const {
    return kI;
}

float PIDController::getkD() const {
    return kD;
}

float PIDController::getMinOutClamp() const {
    return base_u_min;
}

float PIDController::getMaxOutClamp() const{
    return base_u_max;
}

float PIDController::getGamma() const {
    return gamma;
}


void PIDController::setkP(float newkP){
    kP = newkP;
} 

void PIDController::setkI(float newkI){
    kI = newkI;
} 

void PIDController::setkD(float newkD){
    kD = newkD;
} 

void PIDController::setGains(float newkP, float newkI, float newkD) {
    kP = newkP;
    kI = newkI;
    kD = newkD;
}

void PIDController::setMinOutClamp(float newMinClamp) {
    base_u_min = newMinClamp;
}

void PIDController::setMaxOutClamp(float newMaxClamp) {
    base_u_max = newMaxClamp;
}

void PIDController::setGamma(float newGamma) {
    gamma = newGamma;
}

void PIDController::reset() {
    I_stored = 0;
    prevError = 0;
}

// assumes dt_s is positive
float PIDController::compute(float error, float dt_s, float alpha) {

    alpha = std::clamp(alpha, 0.0f, 1.0f);

    // Actuator torque limits after derating
    const float u_min = alpha * base_u_min;
    const float u_max = alpha * base_u_max;

    // Integral contribution budget as fraction of available torque authority
    // "gamma" is that fraction, typically 0.3-0.7
    const float I_max = gamma * u_max;
    const float I_min = gamma * u_min;

    I_stored = std::clamp(I_stored, I_min, I_max);
    
    const float P = kP * error;
    const float I = std::clamp(I_stored + (kI * error * dt_s), I_min, I_max);
    const float D = kD * ((error - prevError) / dt_s);

    float unclamped = P + I + D;
    float clamped = std::clamp(unclamped, u_min, u_max);

    // The stored I would "wind up high" if:
    // 1) the unclamped commanded torque is greater than the max allowed torque (after derating)
    // 2) error > 0, which implies the measured roll-rate is less than desired.
    bool windup_high = (unclamped > u_max) && (error > 0);

    // The stored I would "wind up low" if:
    // 1) the unclamped commanded torque is less than the min allowed torque (after derating)
    // 2) error < 0, which implies the measured roll-rate is greater than desired.
    bool windup_low  = (unclamped < u_min) && (error < 0);

    if (!windup_high && !windup_low) {
        I_stored = I;
    }

    prevError = error;
    return clamped;
}


