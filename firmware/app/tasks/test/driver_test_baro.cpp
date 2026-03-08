#include "test_tasks.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "drivers/BMP390.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"
#include "nucleo_h723_test_config.hpp"

#include <cmath>
#include <cstdio>
#include <cstdint>

namespace {

using drivers::BMP390;
using drivers::BMP390_IIR_COEFFICIENTS;
using drivers::BMP390_ODR;
using drivers::BMP390_OVERSAMPLING;
using platform::stm32h7::SpiTransferDev;

constexpr uint32_t kStackWords = 2048;
constexpr UBaseType_t kPriority = 2;

constexpr TickType_t kSamplePeriod = pdMS_TO_TICKS(100);
constexpr TickType_t kRetryDelay   = pdMS_TO_TICKS(1000);

// Reinitialize if we go too long without a successful sample.
constexpr uint32_t kMaxConsecutiveMisses = 30;

static long scaled_centivalue(float x) {
    return static_cast<long>(std::lround(x * 100.0f));
}

static long abs_long(long x) {
    return (x < 0) ? -x : x;
}

static void print_temp_and_pressure(float temperature_c, float pressure_pa) {
    const long temp_centi = scaled_centivalue(temperature_c);
    const long press_pa   = static_cast<long>(std::lround(pressure_pa));

    std::printf("[BMP390] T=%ld.%02ld C, P=%ld Pa\r\n",
                temp_centi / 100,
                abs_long(temp_centi % 100),
                press_pa);
}

static void driverTestBaroTask(void* /*pvParameters*/) {
    app::test::initDriverTestChipSelectPins();

    SpiTransferDev spi({
        .hspi = app::test::kSensorSpi,
        .cs_port = app::test::kBaroCsPort,
        .cs_pin = app::test::kBaroCsPin,
        .spi_timeout_ms = app::test::kSpiTimeoutMs,
    });

    BMP390<SpiTransferDev> baro(spi);

    std::printf("\r\n=== BMP390 driver test task starting ===\r\n");
    std::printf("[BMP390] SPI1 + CS=PA4, console over USART3/ST-LINK\r\n");

    while (true) {
        std::printf("[BMP390] Initializing...\r\n");

        const bool init_ok = baro.initialize(
            BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x2,   // temp
            BMP390_OVERSAMPLING::BMP390_OVERSAMPLING_x8,   // pressure
            BMP390_IIR_COEFFICIENTS::BMP390_IIR_COEFFICIENTS_3,
            BMP390_ODR::BMP390_ODR_12p5Hz
        );

        if (!init_ok) {
            std::printf("[BMP390] Initialization failed; retrying in 1 s\r\n");
            vTaskDelay(kRetryDelay);
            continue;
        }

        std::printf("[BMP390] Initialization OK\r\n");

        TickType_t lastWake = xTaskGetTickCount();
        uint32_t consecutiveMisses = 0;

        while (true) {
            const bool sample_ok = baro.sample();
            if (sample_ok && baro.has_sample()) {
                consecutiveMisses = 0;
                print_temp_and_pressure(baro.temperature_c(), baro.pressure_pa());
            } else {
                ++consecutiveMisses;

                if ((consecutiveMisses % 10u) == 0u) {
                    std::printf("[BMP390] No fresh sample yet (%lu misses)\r\n",
                                static_cast<unsigned long>(consecutiveMisses));
                }

                if (consecutiveMisses >= kMaxConsecutiveMisses) {
                    std::printf("[BMP390] Too many misses; reinitializing\r\n");
                    break;
                }
            }

            vTaskDelayUntil(&lastWake, kSamplePeriod);
        }
    }
}

} // namespace

void createDriverTestBaroTask() {
    xTaskCreate(
        driverTestBaroTask,
        "drv_test_baro",
        kStackWords,
        nullptr,
        kPriority,
        nullptr
    );
}