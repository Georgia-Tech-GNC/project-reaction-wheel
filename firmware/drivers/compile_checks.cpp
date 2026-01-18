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

struct DummyIrq {
    bool data_ready() { return false; }
    void latch_from_isr() {}
    void clear_latch() {}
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

    // New API: one I/O call that updates the cache
    (void)baro.sample();

    // Cached getters (no SPI)
    (void)baro.pressure_pa();
    (void)baro.temperature_c();

    // explicit I/O read into outputs
    float p = 0.0f, t = 0.0f;
    (void)baro.read(p, t);

    // validity check
    (void)baro.has_sample();
}

} // namespace