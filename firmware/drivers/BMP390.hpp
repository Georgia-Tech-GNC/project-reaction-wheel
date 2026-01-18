#pragma once

#include <cstddef>
#include <cstdint>
#include <concepts>

// --------------
// RELEVANT ENUMS
// --------------

enum class BMP390_OVERSAMPLING : uint8_t {
    BMP390_OVERSAMPLING_x1  = 0b000,
    BMP390_OVERSAMPLING_x2  = 0b001,
    BMP390_OVERSAMPLING_x4  = 0b010,
    BMP390_OVERSAMPLING_x8  = 0b011,
    BMP390_OVERSAMPLING_x16 = 0b100,
    BMP390_OVERSAMPLING_x32 = 0b101,
};

enum class BMP390_IIR_COEFFICIENTS : uint8_t {
    BMP390_IIR_COEFFICIENTS_0   = 0b000,
    BMP390_IIR_COEFFICIENTS_1   = 0b001,
    BMP390_IIR_COEFFICIENTS_3   = 0b010,
    BMP390_IIR_COEFFICIENTS_7   = 0b011,
    BMP390_IIR_COEFFICIENTS_15  = 0b100,
    BMP390_IIR_COEFFICIENTS_31  = 0b101,
    BMP390_IIR_COEFFICIENTS_63  = 0b110,
    BMP390_IIR_COEFFICIENTS_127 = 0b111,
};

enum class BMP390_ODR : uint8_t {
    BMP390_ODR_200Hz    = 0x00,
    BMP390_ODR_100Hz    = 0x01,
    BMP390_ODR_50Hz     = 0x02,
    BMP390_ODR_25Hz     = 0x03,
    BMP390_ODR_12p5Hz   = 0x04,
    BMP390_ODR_6p25Hz   = 0x05,
    BMP390_ODR_3p1Hz    = 0x06,
    BMP390_ODR_1p5Hz    = 0x07,
    BMP390_ODR_0p78Hz   = 0x08,
    BMP390_ODR_0p39Hz   = 0x09,
    BMP390_ODR_0p2Hz    = 0x0A,
    BMP390_ODR_0p1Hz    = 0x0B,
    BMP390_ODR_0p05Hz   = 0x0C,
    BMP390_ODR_0p02Hz   = 0x0D,
    BMP390_ODR_0p01Hz   = 0x0E,
    BMP390_ODR_0p006Hz  = 0x0F,
    BMP390_ODR_0p003Hz  = 0x10,
    BMP390_ODR_0p0015Hz = 0x11,
};


// -------------------
// SPI DEVICE CONTRACT
// -------------------

template <class T>
concept SpiDev = requires(T dev, uint8_t reg, uint8_t val, uint8_t* buf, std::size_t len, uint32_t ms) {
    
    // register API
    { dev.write_reg(reg, val) } -> std::same_as<bool>;
    { dev.read_reg(reg) } -> std::same_as<uint8_t>;
    { dev.read_regs(reg, buf, len) } -> std::same_as<bool>;

    // Timing delay used during reset/polling
    { dev.delay_ms(ms) } -> std::same_as<void>;
};


// -------------
// BMP390 Driver
// -------------

template <SpiDev Dev>
class BMP390 {
public:
    explicit BMP390(Dev& dev);

    bool initialize(BMP390_OVERSAMPLING oversampling_temp,
                    BMP390_OVERSAMPLING oversampling_press,
                    BMP390_IIR_COEFFICIENTS iir_coeff,
                    BMP390_ODR odr);

    bool  readAll();
    float readPressure();
    float readTemperature();

private:
    Dev& spi;

    struct {
        uint16_t T1;
        uint16_t T2;
        int8_t   T3;
        int16_t  P1;
        int16_t  P2;
        int8_t   P3;
        int8_t   P4;
        uint16_t P5;
        uint16_t P6;
        int8_t   P7;
        int8_t   P8;
        int16_t  P9;
        int8_t   P10;
        int8_t   P11;
    } raw_calib{};

    struct {
        float T1;
        float T2;
        float T3;
        float P1;
        float P2;
        float P3;
        float P4;
        float P5;
        float P6;
        float P7;
        float P8;
        float P9;
        float P10;
        float P11;
    } calib{};

    int32_t raw_press = 0;
    int32_t raw_temp  = 0;

    float t_lin       = 0.0f;
    float temperature = 0.0f;
    float pressure    = 0.0f;

    void  parseCalibrationData(uint8_t* data);
    void  correctCalibrationData();
    float compensateTemperature(int32_t raw_temp);
    float compensatePressure(int32_t raw_press);
};

#include "BMP390.tpp"