#pragma once

#include <cmath> // ldexpf, NAN

#include "drivers/spi_reg_ops.hpp" // read_reg/write_reg/read_regs

namespace drivers {

// BMP390 policy:
// - command byte: bit7=1 for read, bit7=0 for write
// - register address uses 7 bits
// - reads require 1 dummy byte before data
struct Bmp390RegPolicy {
    static inline constexpr uint8_t     kReadMask   = 0x80;
    static inline constexpr uint8_t     kAddrMask   = 0x7F;
    static inline constexpr std::size_t kDummyBytes = 1;
    static inline constexpr std::size_t kMaxBurst   = 32;
};

namespace bmp390_detail {
    inline constexpr uint8_t REG_CHIP_ID   = 0x00;
    inline constexpr uint8_t REG_STATUS    = 0x03;
    inline constexpr uint8_t REG_PWR_CTRL  = 0x1B;
    inline constexpr uint8_t REG_OSR       = 0x1C;
    inline constexpr uint8_t REG_ODR       = 0x1D;
    inline constexpr uint8_t REG_CONFIG    = 0x1F;
    inline constexpr uint8_t REG_CMD       = 0x7E;

    inline constexpr uint8_t CMD_SOFTRESET = 0xB6;
    inline constexpr uint8_t CHIP_ID_VALUE = 0x60;

    inline constexpr uint8_t PRESS_EN      = 0x01;
    inline constexpr uint8_t TEMP_EN       = 0x02;

    inline constexpr uint8_t REG_DATA_P_XLSB = 0x04; // burst read 0x04..0x09
    inline constexpr uint8_t REG_CALIB_START = 0x31;
    inline constexpr uint8_t CALIB_DATA_LEN  = 21;

    inline constexpr uint8_t MODE_SLEEP  = static_cast<uint8_t>(0b00u << 4);
    inline constexpr uint8_t MODE_NORMAL = static_cast<uint8_t>(0b11u << 4);

    inline constexpr uint8_t STATUS_CMD_RDY    = static_cast<uint8_t>(1u << 4);
    inline constexpr uint8_t STATUS_DRDY_PRESS = static_cast<uint8_t>(1u << 5);
    inline constexpr uint8_t STATUS_DRDY_TEMP  = static_cast<uint8_t>(1u << 6);
} // namespace bmp390_detail

template <drivers::spi::TransferDev Dev>
BMP390<Dev>::BMP390(Dev& dev) : spi(dev) {}

template <drivers::spi::TransferDev Dev>
bool BMP390<Dev>::initialize(BMP390_OVERSAMPLING oversampling_temp,
                             BMP390_OVERSAMPLING oversampling_press,
                             BMP390_IIR_COEFFICIENTS iir_coeff,
                             BMP390_ODR odr) {
    using namespace bmp390_detail;
    using Policy = Bmp390RegPolicy;

    if (!drivers::spi::write_reg<Dev, Policy>(spi, REG_CMD, CMD_SOFTRESET)) {
        return false;
    }

    spi.delay_ms(2);

    constexpr int MAX_TRIES = 20;
    bool ready = false;
    for (int i = 0; i < MAX_TRIES; ++i) {
        uint8_t status = 0;
        if (!drivers::spi::read_reg<Dev, Policy>(spi, REG_STATUS, status)) {
            return false;
        }
        if ((status & STATUS_CMD_RDY) != 0) {
            ready = true;
            break;
        }
        spi.delay_ms(1);
    }
    if (!ready) {
        return false;
    }

    uint8_t chipID = 0;
    if (!drivers::spi::read_reg<Dev, Policy>(spi, REG_CHIP_ID, chipID)) {
        return false;
    }
    if (chipID != CHIP_ID_VALUE) {
        return false;
    }

    // Enable sensors in sleep mode for configuration
    if (!drivers::spi::write_reg<Dev, Policy>(
            spi, REG_PWR_CTRL, static_cast<uint8_t>(PRESS_EN | TEMP_EN | MODE_SLEEP))) {
        return false;
    }

    const uint8_t osr =
        static_cast<uint8_t>((static_cast<uint8_t>(oversampling_temp) << 3) |
                             static_cast<uint8_t>(oversampling_press));
    if (!drivers::spi::write_reg<Dev, Policy>(spi, REG_OSR, osr)) {
        return false;
    }

    const uint8_t cfg = static_cast<uint8_t>(static_cast<uint8_t>(iir_coeff) << 1);
    if (!drivers::spi::write_reg<Dev, Policy>(spi, REG_CONFIG, cfg)) {
        return false;
    }

    if (!drivers::spi::write_reg<Dev, Policy>(spi, REG_ODR, static_cast<uint8_t>(odr))) {
        return false;
    }

    uint8_t calibData[CALIB_DATA_LEN]{};
    if (!drivers::spi::read_regs<Dev, Policy>(spi, REG_CALIB_START, calibData, CALIB_DATA_LEN)) {
        return false;
    }
    parseCalibrationData(calibData);
    correctCalibrationData();

    // Switch to normal mode
    if (!drivers::spi::write_reg<Dev, Policy>(
            spi, REG_PWR_CTRL, static_cast<uint8_t>(PRESS_EN | TEMP_EN | MODE_NORMAL))) {
        return false;
    }

    return true;
}

template <drivers::spi::TransferDev Dev>
void BMP390<Dev>::parseCalibrationData(uint8_t* data) {
    raw_calib.T1  = static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[0]);
    raw_calib.T2  = static_cast<uint16_t>((static_cast<uint16_t>(data[3]) << 8) | data[2]);
    raw_calib.T3  = static_cast<int8_t>(data[4]);

    raw_calib.P1  = static_cast<int16_t>((static_cast<int16_t>(data[6]) << 8) | data[5]);
    raw_calib.P2  = static_cast<int16_t>((static_cast<int16_t>(data[8]) << 8) | data[7]);
    raw_calib.P3  = static_cast<int8_t>(data[9]);
    raw_calib.P4  = static_cast<int8_t>(data[10]);

    raw_calib.P5  = static_cast<uint16_t>((static_cast<uint16_t>(data[12]) << 8) | data[11]);
    raw_calib.P6  = static_cast<uint16_t>((static_cast<uint16_t>(data[14]) << 8) | data[13]);
    raw_calib.P7  = static_cast<int8_t>(data[15]);
    raw_calib.P8  = static_cast<int8_t>(data[16]);

    raw_calib.P9  = static_cast<int16_t>((static_cast<int16_t>(data[18]) << 8) | data[17]);
    raw_calib.P10 = static_cast<int8_t>(data[19]);
    raw_calib.P11 = static_cast<int8_t>(data[20]);
}

template <drivers::spi::TransferDev Dev>
void BMP390<Dev>::correctCalibrationData() {
    calib.T1  = ldexpf(static_cast<float>(raw_calib.T1), 8);
    calib.T2  = ldexpf(static_cast<float>(raw_calib.T2), -30);
    calib.T3  = ldexpf(static_cast<float>(raw_calib.T3), -48);

    calib.P1  = ldexpf(static_cast<float>(raw_calib.P1) - 16384.0f, -20);
    calib.P2  = ldexpf(static_cast<float>(raw_calib.P2) - 16384.0f, -29);
    calib.P3  = ldexpf(static_cast<float>(raw_calib.P3), -32);
    calib.P4  = ldexpf(static_cast<float>(raw_calib.P4), -37);

    calib.P5  = ldexpf(static_cast<float>(raw_calib.P5), 3);
    calib.P6  = ldexpf(static_cast<float>(raw_calib.P6), -6);
    calib.P7  = ldexpf(static_cast<float>(raw_calib.P7), -8);
    calib.P8  = ldexpf(static_cast<float>(raw_calib.P8), -15);

    calib.P9  = ldexpf(static_cast<float>(raw_calib.P9), -48);
    calib.P10 = ldexpf(static_cast<float>(raw_calib.P10), -48);
    calib.P11 = ldexpf(static_cast<float>(raw_calib.P11), -65);
}

template <drivers::spi::TransferDev Dev>
bool BMP390<Dev>::sample() {
    using namespace bmp390_detail;
    using Policy = Bmp390RegPolicy;

    uint8_t status = 0;
    if (!drivers::spi::read_reg<Dev, Policy>(spi, REG_STATUS, status)) {
        return false;
    }

    const bool press_ready = (status & STATUS_DRDY_PRESS) != 0;
    const bool temp_ready  = (status & STATUS_DRDY_TEMP)  != 0;
    if (!press_ready || !temp_ready) {
        return false;
    }

    uint8_t rawData[6]{};
    if (!drivers::spi::read_regs<Dev, Policy>(spi, REG_DATA_P_XLSB, rawData, 6)) {
        return false;
    }

    raw_press = (static_cast<uint32_t>(rawData[2]) << 16) |
                (static_cast<uint32_t>(rawData[1]) <<  8) |
                 static_cast<uint32_t>(rawData[0]);

    raw_temp  = (static_cast<uint32_t>(rawData[5]) << 16) |
                (static_cast<uint32_t>(rawData[4]) <<  8) |
                 static_cast<uint32_t>(rawData[3]);

    temperature = compensateTemperature(raw_temp);
    pressure    = compensatePressure(raw_press);

    has_sample_ = true;
    return true;
}

template <drivers::spi::TransferDev Dev>
bool BMP390<Dev>::read(float& p_out, float& t_out) {
    if (!sample()) return false;
    p_out = pressure;
    t_out = temperature;
    return true;
}

template <drivers::spi::TransferDev Dev>
float BMP390<Dev>::compensateTemperature(int32_t raw_temp_in) {
    const float partial_data1 = static_cast<float>(raw_temp_in) - calib.T1;
    const float partial_data2 = calib.T2 * partial_data1;
    t_lin = partial_data2 + (partial_data1 * partial_data1) * calib.T3;
    return t_lin;
}

template <drivers::spi::TransferDev Dev>
float BMP390<Dev>::compensatePressure(int32_t raw_press_in) {
    float partial_data1 = calib.P6 * t_lin;
    float partial_data2 = calib.P7 * (t_lin * t_lin);
    float partial_data3 = calib.P8 * (t_lin * t_lin * t_lin);
    const float partial_out1 = calib.P5 + partial_data1 + partial_data2 + partial_data3;

    partial_data1 = calib.P2 * t_lin;
    partial_data2 = calib.P3 * (t_lin * t_lin);
    partial_data3 = calib.P4 * (t_lin * t_lin * t_lin);
    const float partial_out2 =
        static_cast<float>(raw_press_in) * (calib.P1 + partial_data1 + partial_data2 + partial_data3);

    partial_data1 = static_cast<float>(raw_press_in) * static_cast<float>(raw_press_in);
    partial_data2 = calib.P9 + calib.P10 * t_lin;
    partial_data3 = partial_data1 * partial_data2;
    const float partial_data4 =
        partial_data3 + (static_cast<float>(raw_press_in) * static_cast<float>(raw_press_in) *
                         static_cast<float>(raw_press_in)) * calib.P11;

    return partial_out1 + partial_out2 + partial_data4;
}

template <drivers::spi::TransferDev Dev>
float BMP390<Dev>::pressure_pa() const { return pressure; }

template <drivers::spi::TransferDev Dev>
float BMP390<Dev>::temperature_c() const { return temperature; }

template <drivers::spi::TransferDev Dev>
bool BMP390<Dev>::has_sample() const { return has_sample_; }

} // namespace drivers