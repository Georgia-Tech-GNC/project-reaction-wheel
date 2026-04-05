#include "test_tasks.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "drivers/BNO085.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"
#include "nucleo_h723_test_config.hpp"

#include <cmath>
#include <cstdio>
#include <cstdint>

namespace {

using drivers::BNO085;
using drivers::BNO085_EulerDeg;
using drivers::BNO085_InitStatus;
using drivers::BNO085_ReportConfig;
using drivers::BNO085_Vec3;
using platform::stm32h7::SpiTransferDev;

struct ImuHostControl {
    void delay_ms(uint32_t ms) const {
        if (ms == 0U) {
            return;
        }

        const TickType_t ticks = pdMS_TO_TICKS(ms);
        vTaskDelay((ticks > 0U) ? ticks : 1U);
    }

    bool hintn_is_asserted() const {
        return HAL_GPIO_ReadPin(app::test::kImuHintnPort, app::test::kImuHintnPin) == GPIO_PIN_RESET;
    }

    void set_wake(bool high) const {
        HAL_GPIO_WritePin(app::test::kImuWakePort,
                          app::test::kImuWakePin,
                          high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
};

constexpr uint32_t kStackWords = 3072;
constexpr UBaseType_t kPriority = 2;

constexpr TickType_t kServicePeriod = pdMS_TO_TICKS(5);
constexpr TickType_t kRetryDelay    = pdMS_TO_TICKS(1000);
constexpr TickType_t kPrintPeriod   = pdMS_TO_TICKS(100);

// If we see no fresh data for too long, restart the device init.
constexpr TickType_t kQuietTimeout  = pdMS_TO_TICKS(2000);

static long scaled_centivalue(float x) {
    return static_cast<long>(std::lround(x * 100.0f));
}

static long scaled_millivalue(float x) {
    return static_cast<long>(std::lround(x * 1000.0f));
}

static long abs_long(long x) {
    return (x < 0) ? -x : x;
}

static void print_euler_and_gyro(const BNO085_EulerDeg& euler_deg,
                                 const BNO085_Vec3& gyro_rad_s,
                                 const BNO085_Vec3& accel_mps2) {
    const long roll_cdeg  = scaled_centivalue(euler_deg.roll);
    const long pitch_cdeg = scaled_centivalue(euler_deg.pitch);
    const long yaw_cdeg   = scaled_centivalue(euler_deg.yaw);

    const long gx_mrad = scaled_millivalue(gyro_rad_s.x);
    const long gy_mrad = scaled_millivalue(gyro_rad_s.y);
    const long gz_mrad = scaled_millivalue(gyro_rad_s.z);

    const long ax_milli = scaled_millivalue(accel_mps2.x);
    const long ay_milli = scaled_millivalue(accel_mps2.y);
    const long az_milli = scaled_millivalue(accel_mps2.z);

    std::printf(
        "[BNO085] Euler(deg) R=%ld.%02ld P=%ld.%02ld Y=%ld.%02ld | "
        "Gyro(rad/s) x=%ld.%03ld y=%ld.%03ld z=%ld.%03ld | "
        "Accel(m/s^2) x=%ld.%03ld y=%ld.%03ld z=%ld.%03ld\r\n",
        roll_cdeg / 100,  abs_long(roll_cdeg % 100),
        pitch_cdeg / 100, abs_long(pitch_cdeg % 100),
        yaw_cdeg / 100,   abs_long(yaw_cdeg % 100),

        gx_mrad / 1000, abs_long(gx_mrad % 1000),
        gy_mrad / 1000, abs_long(gy_mrad % 1000),
        gz_mrad / 1000, abs_long(gz_mrad % 1000),

        ax_milli / 1000, abs_long(ax_milli % 1000),
        ay_milli / 1000, abs_long(ay_milli % 1000),
        az_milli / 1000, abs_long(az_milli % 1000)
    );
}

static void print_init_failure(const BNO085<SpiTransferDev, ImuHostControl>& imu) {
    const BNO085_InitStatus status = imu.lastInitStatus();
    std::printf("[BNO085] Initialization failed: status=%s stage=%s poll_packets=%u last_ch=%u last_len=%u last_rid=0x%02X; retrying in 1 s\r\n",
                BNO085<SpiTransferDev, ImuHostControl>::initStatusToString(status),
                imu.lastInitStage(),
                static_cast<unsigned>(imu.productIdPollPacketCount()),
                static_cast<unsigned>(imu.lastObservedChannel()),
                static_cast<unsigned>(imu.lastObservedLength()),
                static_cast<unsigned>(imu.lastObservedReportId()));
}

static void driverTestImuTask(void* /*pvParameters*/) {
    app::test::initDriverTestChipSelectPins();

    SpiTransferDev spi({
        .hspi = app::test::kSensorSpi,
        .cs_port = app::test::kImuCsPort,
        .cs_pin = app::test::kImuCsPin,
        .spi_timeout_ms = app::test::kSpiTimeoutMs,
    });
    ImuHostControl host{};

    BNO085<SpiTransferDev, ImuHostControl> imu(spi, host);

    BNO085_ReportConfig cfg{};
    cfg.interval_us = 10000;        // 100 Hz reports
    cfg.rotation_vector = true;
    cfg.accel = true;
    cfg.gyro = true;
    cfg.mag = false;
    cfg.linear_accel = false;
    cfg.gravity = false;
    cfg.game_rotation_vector = false;

    std::printf("\r\n=== BNO085 driver test task starting ===\r\n");
    std::printf("[BNO085] SPI1 + CS=PB0, console over USART3/ST-LINK\r\n");

    while (true) {
        std::printf("[BNO085] Initializing...\r\n");

        if (!imu.initialize(cfg)) {
            print_init_failure(imu);
            vTaskDelay(kRetryDelay);
            continue;
        }

        std::printf("[BNO085] Initialization OK\r\n");

        TickType_t lastWake = xTaskGetTickCount();
        TickType_t lastPrint = lastWake;
        TickType_t lastUpdate = lastWake;

        BNO085_EulerDeg latestEuler{};
        BNO085_Vec3 latestGyro{};
        BNO085_Vec3 latestAccel{};

        bool haveEuler = false;
        bool haveGyro = false;
        bool haveAccel = false;

        while (true) {
            const bool any_new = imu.service();
            const TickType_t now = xTaskGetTickCount();

            if (any_new) {
                lastUpdate = now;

                BNO085_EulerDeg e{};
                if (imu.readEulerDeg(e)) {
                    latestEuler = e;
                    haveEuler = true;
                }

                BNO085_Vec3 g{};
                if (imu.readGyro(g)) {
                    latestGyro = g;
                    haveGyro = true;
                }

                BNO085_Vec3 a{};
                if (imu.readAccel(a)) {
                    latestAccel = a;
                    haveAccel = true;
                }
            }

            if ((now - lastPrint) >= kPrintPeriod) {
                lastPrint = now;

                if (haveEuler && haveGyro && haveAccel) {
                    print_euler_and_gyro(latestEuler, latestGyro, latestAccel);
                } else {
                    std::printf("[BNO085] Waiting for complete report set...\r\n");
                }
            }

            if ((now - lastUpdate) >= kQuietTimeout) {
                std::printf("[BNO085] No fresh data for 2 s; reinitializing\r\n");
                break;
            }

            vTaskDelayUntil(&lastWake, kServicePeriod);
        }
    }
}

} // namespace

void createDriverTestImuTask() {
    xTaskCreate(
        driverTestImuTask,
        "drv_test_imu",
        kStackWords,
        nullptr,
        kPriority,
        nullptr
    );
}
