// drivers/compile_checks.cpp
#include <cstddef>
#include <cstdint>

#include "drivers/spi_concepts.hpp"
#include "drivers/BNO085.hpp"
#include "drivers/BMP390.hpp"

namespace {

// Satisfies drivers::spi::TransferDev
struct DummySpiDev {
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
        (void)tx; (void)rx; (void)len;
        return true;
    }
    void delay_ms(uint32_t ms) { (void)ms; }
};

// Satisfy whatever your BNO085_IrqSource concept requires.
// Keep this aligned with BNO085.hpp.
struct DummyIrq {
    void clear_latched() {}
    bool data_ready() const { return false; }
    void latch() {}
};

static void bno085_compile_smoke_test() {
    DummySpiDev dev{};
    DummyIrq    irq{};

    drivers::BNO085_ReportConfig cfg{};
    drivers::BNO085<DummySpiDev, DummyIrq> imu(dev, irq);

    (void)imu.initialize(cfg);
    (void)imu.service();

    drivers::BNO085_Quat q{};
    (void)imu.readQuaternion(q);
}

static void bmp390_compile_smoke_test() {
    DummySpiDev dev{};

    drivers::BMP390<DummySpiDev> baro(dev);

    (void)baro.initialize(
        drivers::BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x1,
        drivers::BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x1,
        drivers::BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_0,
        drivers::BMP390_ODR::BMP390_ODR_50Hz
    );

    (void)baro.readAll();
    (void)baro.readPressure();
    (void)baro.readTemperature();
}

} // namespace