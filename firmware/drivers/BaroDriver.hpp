#pragma once
#include "stm32h7xx_hal.h"
#include <cstdint>

/**
 * @brief BMP390 barometer driver (SPI).
 *
 * Provides initialization, calibration loading, and compensated
 * temperature/pressure readings. Uses STM32 HAL SPI and GPIO.
 */
class BaroDriver {
public:
    /**
     * @brief Construct driver with SPI handle and CS pin.
     */
    BaroDriver(SPI_HandleTypeDef* spiHandle, GPIO_TypeDef* csPort, uint16_t csPin);

    /**
     * @brief Reset, verify chip ID, load calibration, and configure sensor.
     */
    bool initialize();

    /**
     * @brief Read compensated pressure in Pascals.
     */
    bool readPressure(float& pressurePa);

    /**
     * @brief Read compensated temperature in Celsius.
     */
    bool readTemperature(float& temperatureC);

    /**
     * @brief Read both pressure and temperature in one transaction.
     */
    bool readAll(float& pressurePa, float& temperatureC);

private:
    //-----------------------------------------------------------------------
    // Hardware
    //-----------------------------------------------------------------------
    SPI_HandleTypeDef* hspi;   ///< SPI handle.
    GPIO_TypeDef* csPort;      ///< Chip-select GPIO port.
    uint16_t csPin;            ///< Chip-select GPIO pin.

    //-----------------------------------------------------------------------
    // Calibration and raw data
    //-----------------------------------------------------------------------
    struct CalibrationData {
        uint16_t T1, T2;
        int8_t   T3;
        int16_t  P1, P2;
        int8_t   P3, P4;
        uint16_t P5, P6;
        int8_t   P7, P8;
        int16_t  P9;
        int8_t   P10, P11;
    } calib{};

    uint32_t rawPressure = 0;
    uint32_t rawTemperature = 0;
    double   t_lin = 0.0;  ///< Used internally for pressure compensation.

    //-----------------------------------------------------------------------
    // SPI helpers
    //-----------------------------------------------------------------------
    void chipSelect(bool select);
    void writeRegister(uint8_t reg, uint8_t value);
    uint8_t readRegister(uint8_t reg);
    void readRegisters(uint8_t reg, uint8_t* buf, uint16_t len);

    //-----------------------------------------------------------------------
    // Sensor logic
    //-----------------------------------------------------------------------
    bool readCalibrationData();
    float compensateTemperature(uint32_t adc_T);
    float compensatePressure(uint32_t adc_P);
};