#include "PIDController.hpp"
#include <algorithm>

PIDController::PIDController(float kp, float ki, float kd) 
    : PIDController(kp, ki, kd, -1.0f, 1.0f) {
}

PIDController::PIDController(float kp, float ki, float kd, float min_u, float max_u)
    : kP{kp}, kI{ki}, kD{kd}, min_u{min_u}, max_u{max_u}, integTerm{0}, prevError{0} {
}

PIDController::PIDController(float kp, float ki, float kd,
                             float min_u, float max_u,
                             float min_int, float max_int)
  : kP{kp}, kI{ki}, kD{kd},
    min_u{min_u}, max_u{max_u},
    min_integral{min_int}, max_integral{max_int},
    prevError{0.0f}, integTerm{0.0f} {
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
    return min_u;
}

float PIDController::getMaxOutClamp() const{
    return max_u;
}

float PIDController::getMinIntegralClamp() const {
    return min_integral;
}

float PIDController::getMaxIntegralClamp() const{
    return max_integral;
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
    min_u = newMinClamp;
}

void PIDController::setMaxOutClamp(float newMaxClamp) {
    max_u = newMaxClamp;
}

void PIDController::setMinIntegralClamp(float newMinClamp) {
    min_integral = newMinClamp;
}

void PIDController::setMaxIntegralClamp(float newMaxClamp) {
    max_integral = newMaxClamp;
}

void PIDController::reset() {
    integTerm = 0;
    prevError = 0;
}

float PIDController::compute(float error, float dt_s) {

    float newIntegTerm = integTerm + error * dt_s;
    newIntegTerm = std::clamp(newIntegTerm, min_integral, max_integral);

    float P = kP * error;
    float I = kI * newIntegTerm;
    float D = (dt_s > 0.0f) ? kD * ((error - prevError) / dt_s) : 0.0f;

    float unclamped = P + I + D;
    float clamped = std::clamp(unclamped, min_u, max_u);

    bool sat_high = (unclamped > max_u) && (error > 0);
    bool sat_low  = (unclamped < min_u) && (error < 0);

    if (!sat_high && !sat_low) {
        integTerm = newIntegTerm; // already clamped
    }

    prevError = error;
    return clamped;
}


