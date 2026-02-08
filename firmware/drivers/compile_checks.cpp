// drivers/compile_checks.cpp
#include <cstddef>
#include <cstdint>

#include "drivers/spi_concepts.hpp"
#include "drivers/BNO085.hpp"
#include "drivers/BMP390.hpp"
#include "drivers/qspi_concepts.hpp"
#include "drivers/W25Q32JV.hpp"

namespace {

// Satisfies drivers::spi::TransferDev
struct DummySpiDev {
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
        (void)tx; (void)rx; (void)len;
        return true;
    }
    void delay_ms(uint32_t ms) { (void)ms; }
};

struct DummyQspiDev {
    bool exec(const drivers::qspi::Command& cmd, const uint8_t* tx, uint8_t* rx, std::size_t len, uint32_t timeout_ms) {
        (void)cmd; (void)tx; (void)rx; (void)len; (void)timeout_ms;
        return true;
    }
};

static void bno085_compile_smoke_test() {
    DummySpiDev dev{};

    drivers::BNO085_ReportConfig cfg{};
    drivers::BNO085<DummySpiDev> imu(dev);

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

static void w25q32jv_compile_smoke_test() {
    DummyQspiDev dev{};
    drivers::W25Q32JV<DummyQspiDev> flash(dev);
    (void)flash.software_reset();
    (void)flash.initialize();
    uint8_t mf = 0, id_hi = 0, id_lo = 0;
    (void)flash.read_jedec_id(mf, id_hi, id_lo);
    (void)flash.is_busy();
    uint32_t address = 0xABCDEF;
    uint8_t out = 0xFF;
    (void)flash.quad_page_program(address, &out, 2);
    (void)flash.fast_read_quad_io(address, &out, 2);
    (void)flash.sector_erase_4k(0);
}
} // namespace