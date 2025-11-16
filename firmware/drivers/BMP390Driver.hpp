#ifndef BMP390DRIVER_HPP
#define BMP390DRIVER_HPP

#include <cstdint>

enum class BMP390_OVERSAMPLING : uint8_t {
    BMP390_OVERSAMPLING_x1 = 0b000,
    BMP390_OVERSAMPLING_x2 = 0b001,
    BMP390_OVERSAMPLING_x4 = 0b010,
    BMP390_OVERSAMPLING_x8 = 0b011,
    BMP390_OVERSAMPLING_x16 = 0b100,
    BMP390_OVERSAMPLING_x32 = 0b101,
};

enum class BMP390_IIR_COEFFICIENTS : uint8_t {
    BMP390_IIR_COEFFICIENTS_0 = 0b000,
    BMP390_IIR_COEFFICIENTS_1 = 0b001,
    BMP390_IIR_COEFFICIENTS_3 = 0b010,
    BMP390_IIR_COEFFICIENTS_7 = 0b011,
    BMP390_IIR_COEFFICIENTS_15 = 0b100,
    BMP390_IIR_COEFFICIENTS_31 = 0b101,
    BMP390_IIR_COEFFICIENTS_63 = 0b110,
    BMP390_IIR_COEFFICIENTS_127 = 0b111,
};

enum class BMP390_ODR : uint8_t {
    BMP390_ODR_200Hz = 0b0000,
    BMP390_ODR_100Hz = 0b0001,
    BMP390_ODR_50Hz  = 0b0010,
    BMP390_ODR_25Hz  = 0b0011,
    BMP390_ODR_12p5Hz= 0b0100,
    BMP390_ODR_6p25Hz= 0b0101,
    BMP390_ODR_3p125Hz=0b0110,
    BMP390_ODR_1p562Hz=0b0111,
    BMP390_ODR_07812Hz=0b1000,
    BMP390_ODR_0p390Hz=0b1001,
    BMP390_ODR_0p195Hz=0b1010,
    BMP390_ODR_0p097Hz=0b1011,
    BMP390_ODR_0p048Hz=0b1100,
    BMP390_ODR_0p244Hz=0b1101,
    BMP390_ODR_0p012Hz=0b1110,
    BMP390_ODR_0p006Hz=0b1111,
};

class BMP390Driver {
    public:
        explicit BMP390Driver(SPIBus& spiBus);
        bool initialize(BMP390_OVERSAMPLING oversampling_temp, BMP390_OVERSAMPLING oversampling_press, BMP390_IIR_COEFFICIENTS iir_coeff, BMP390_ODR odr);
        bool readAll();
        float readPressure();
        float readTemperature();

    private:
        SPIBus& spi;

        struct {
            uint16_t T1;
            uint16_t T2;
            int8_t  T3;
            int16_t P1;
            int16_t P2;
            int8_t  P3;
            int8_t  P4;
            uint16_t P5;
            uint16_t P6;
            int8_t  P7;
            int8_t  P8;
            int16_t P9;
            int8_t  P10;
            int8_t  P11;
        } raw_calib;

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
        } calib;

        int32_t rawPressure;
        int32_t rawTemperature;
        float t_lin;
        float temperature;
        float pressure;

        void parseCalibrationData(uint8_t* data);
        float compensateTemperature(int32_t raw_Temperature);
        float compensatePressure(int32_t raw_Pressure);
};
#endif