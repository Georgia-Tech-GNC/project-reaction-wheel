#pragma once
#include <cstdint>
#include "stm32h7xx_hal.h"

struct PyroStatus {
    bool armed;
    bool fired[4];
};

class PyroDriver {
public:
    void init();
    void arm(bool en);
    void fire(uint8_t channel);
    void disarmAll();
    PyroStatus getStatus() const;

private:
    static constexpr uint8_t kNumChannels = 4;
    GPIO_TypeDef* ports_[kNumChannels];
    uint16_t pins_[kNumChannels];
    PyroStatus status_{};
};