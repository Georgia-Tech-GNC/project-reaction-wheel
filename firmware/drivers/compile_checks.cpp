// drivers/compile_checks.cpp
#include <cstddef>
#include <cstdint>

#include "drivers/spi_concepts.hpp"
#include "drivers/BNO085.hpp"
#include "drivers/BMP390.hpp"
#include "drivers/sd_block_device.hpp"
#include "sd_types.hpp"
#include <span>

namespace {

// Satisfies drivers::spi::TransferDev
struct DummySpiDev {
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
        (void)tx; (void)rx; (void)len;
        return true;
    }
    void delay_ms(uint32_t ms) { (void)ms; }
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

struct DummySdTransport {
    SdStatus init() {
        return SdStatus.Ok;
    }

    uint32_t block_size_bytes() {
        return 0;
    }

    uint32_t block_count() {
        return 0;
    }

    SdStatus read_blocks(uint32_t lba, uint32_t nblocks, std::span<std::byte> out) {
        return SdStatus.Ok;
    }

    SdStatus write_blocks(uint32_t lba, uint32_t nblocks, std::span<const std::byte> in) {
        return SdStatus.Ok;
    }
};

static void sd_block_device_smoke_test() {
    DummySdTransport transport;
    drivers::sd::SdBlockDevice<DummySdTransport> sd(transport);

    (void)sd.init();
}

} // namespace