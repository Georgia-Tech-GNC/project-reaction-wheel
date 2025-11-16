#include "BMP390Driver.hpp"
#include <cmath>
#include <cstdint>
#include <thread>
#include <chrono>

#define BMP390_REG_CHIP_ID            0x00
#define BMP390_REG_ERR_REG            0x02
#define BMP390_REG_STATUS             0x03
#define BMP390_REG_DATA_P_MSB         0x04 
#define BMP390_REG_DATA_T_MSB         0x07
#define BMP390_REG_EVENT              0x10
#define BMP390_REG_PWR_CTRL           0x1B
#define BMP390_REG_OSR                0x1C
#define BMP390_REG_ODR                0x1D
#define BMP390_REG_CONFIG             0x1F
#define BMP390_REG_CMD                0x7E

#define BMP390_CMD_SOFTRESET          0xB6
#define BMP390_CHIP_ID_VALUE          0x60

#define BMP390_REG_CALIB_START        0x31
#define BMP390_CALIB_DATA_LEN         21  

#define BMP390_PRESS_EN               (0x01)
#define BMP390_TEMP_EN                (0x02)
#define BMP390_MODE_SLEEP             (0x00)
#define BMP390_MODE_FORCED            (0x01)
#define BMP390_MODE_NORMAL            (0x03)

BMP390Driver::BMP390Driver(SPIBus& spiBus) : spi(spiBus) {}

bool BMP390Driver::initialize(BMP390_OVERSAMPLING oversampling_temp, BMP390_OVERSAMPLING oversampling_press, BMP390_IIR_COEFFICIENTS iir_coeff, BMP390_ODR odr) {
    spi.spiWriteRegister(BMP390_REG_CMD, BMP390_CMD_SOFTRESET);

    uint8_t chipID = spi.spiReadRegister(BMP390_REG_CHIP_ID);
    if (chipID != BMP390_CHIP_ID_VALUE) {
        return false;
    }

    spi.spiWriteRegister(BMP390_REG_PWR_CTRL, BMP390_PRESS_EN | BMP390_TEMP_EN | BMP390_MODE_SLEEP);

    spi.spiWriteRegister(BMP390_REG_OSR,  static_cast<uint8_t>(oversampling_temp) << 3 | static_cast<uint8_t>(oversampling_press));
    spi.spiWriteRegister(BMP390_REG_CONFIG, static_cast<uint8_t>(iir_coeff) << 1);
    spi.spiWriteRegister(BMP390_REG_ODR, static_cast<uint8_t>(odr));
    uint8_t calibData[BMP390_CALIB_DATA_LEN];
    spi.spiReadRegister(BMP390_REG_CALIB_START, calibData, BMP390_CALIB_DATA_LEN);
    parseCalibrationData(calibData);

    spi.spiWriteRegister(BMP390_REG_PWR_CTRL, BMP390_PRESS_EN | BMP390_TEMP_EN | BMP390_MODE_NORMAL);

    return true;
}

void BMP390Driver::parseCalibrationData(uint8_t* data) {
    raw_calib.T1 = (uint16_t)((data[1] << 8) | data[0]);
    raw_calib.T2 = (uint16_t)((data[3] << 8) | data[2]);
    raw_calib.T3 = (int8_t)data[4];
    raw_calib.P1 = (int16_t)((data[6] << 8) | data[5]);
    raw_calib.P2 = (int16_t)((data[8] << 8) | data[7]);
    raw_calib.P3 = (int8_t)data[9];
    raw_calib.P4 = (int8_t)data[10];
    raw_calib.P5 = (uint16_t)((data[12] << 8) | data[11]);
    raw_calib.P6 = (uint16_t)((data[14] << 8) | data[13]);
    raw_calib.P7 = (int8_t)data[15];
    raw_calib.P8 = (int8_t)data[16];
    raw_calib.P9 = (int16_t)((data[18] << 8) | data[17]);
    raw_calib.P10 = (int8_t)data[19];
    raw_calib.P11 = (int8_t)data[20];
}

void BMP390Driver::correctCalibrationData() {
    calib.T1 = (float)raw_calib.T1 * (1 << 8) * 1.0f;
    calib.T2 = (float)raw_calib.T2 / ((1 << 30) * 1.0f);
    calib.T3 = (float)raw_calib.T3 / ((1 << 48) * 1.0f);
    calib.P1 = ((float)raw_calib.P1 - (1 << 14)) / ((1 << 20) * 1.0f);
    calib.P2 = ((float)raw_calib.P2 - (1 << 14)) / ((1 << 29) * 1.0f);
    calib.P3 = (float)raw_calib.P3 / ((1 << 32) * 1.0f);
    calib.P4 = (float)raw_calib.P4 / ((1 << 37) * 1.0f);
    calib.P5 = (float)raw_calib.P5 * (1 << 3) * 1.0f;
    calib.P6 = (float)raw_calib.P6 / ((1 << 6) * 1.0f);
    calib.P7 = (float)raw_calib.P7 / ((1 << 8) * 1.0f);
    calib.P8 = (float)raw_calib.P8 / ((1 << 15) * 1.0f);
    calib.P9 = (float)raw_calib.P9 / ((1 << 48) * 1.0f);
    calib.P10 = (float)raw_calib.P10 / ((1 << 48) * 1.0f);
    calib.P11 = (float)raw_calib.P11 / ((1 << 65) * 1.0f);
}

bool BMP390Driver::readAll() {
    uint8_t status = spi.spiReadRegister(BMP390_REG_STATUS);

    bool press_ready = status & (1 << 4);
    bool temp_ready  = status & (1 << 5);

    if (!press_ready || !temp_ready) {
        return false;
    }
    uint8_t rawData[6];
    spi.spiReadRegister(BMP390_REG_DATA_P_MSB, rawData, 6);

    rawPressure = ((uint32_t)rawData[2] << 16) | ((uint32_t)rawData[1] << 8) | rawData[0];
    rawTemperature = ((uint32_t)rawData[5] << 16) | ((uint32_t)rawData[4] << 8) | rawData[3];

    temperature = compensateTemperature(rawTemperature);
    pressure = compensatePressure(rawPressure);

    return true;
}

float BMP390Driver::compensateTemperature(int32_t raw_Temperature) {
    float partial_data1 = (float)(raw_Temperature - calib.T1));
    float partial_data2 = calib.T2 * partial_data1;
    t_lin = partial_data2 + (partial_data1 * partial_data1) * calib.T3;
    return t_lin;
}

float BMP390Driver::compensatePressure(int32_t raw_Pressure) {
    float partial_data1 = calib.P6 * t_lin;
    float partial_data2 = calib.P7 * (t_lin * t_lin);
    float partial_data3 = calib.P8 * (t_lin * t_lin * t_lin);
    float partial_out1 = calib.P5 + partial_data1 + partial_data2 + partial_data3;

    partial_data1 = calib.P2 * t_lin;
    partial_data2 = calib.P3 * (t_lin * t_lin);
    partial_data3 = calib.P4 * (t_lin * t_lin * t_lin);
    float partial_out2 = raw_Pressure * (calib.P1 + partial_data1 + partial_data2 + partial_data3);

    partial_data1 = (float)raw_Pressure * (float)raw_Pressure;
    partial_data2 = calib.P9 + calib.P10 * t_lin;
    partial_data3 = partial_data1 * partial_data2;
    float partial_data4 = partial_data3 + ((float)raw_Pressure * (float)raw_Pressure * (float)raw_Pressure) * calib.P11;

    return partial_out1 + partial_out2 + partial_data4;
}

float BMP390Driver::readPressure() {
    bool status = readAll();
    if (!status) {
        return NAN;
    }
    return pressure;
}

float BMP390Driver::readTemperature() {
    bool status = readAll();
    if (!status) {
        return NAN;
    }
    return temperature;
}