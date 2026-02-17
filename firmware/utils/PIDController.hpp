#pragma once

class PIDController {
    
    private:
        float kP, kI, kD;
        float base_u_min, base_u_max;   // output clamp
        float gamma;                    // integral clamp = gamma * output clamp
        float prevError;
        float I_stored;
    
    public:
        PIDController(float kP, float kI, float kD,
              float base_u_min, float base_u_max, float gamma);
        float getkP() const;
        void setkP(float newkP);
        float getkI() const;
        void setkI(float newkI);
        float getkD() const;
        void setkD(float newkD);
        void setMinOutClamp(float newMinClamp);
        float getMinOutClamp() const;
        void setMaxOutClamp(float newMaxClamp);
        float getMaxOutClamp() const;
        void setGamma(float newGamma);
        float getGamma() const;
        void reset();
        void setGains(float newkP, float newkI, float newkD);
        float compute(float error, float dt_s, float alpha);

};