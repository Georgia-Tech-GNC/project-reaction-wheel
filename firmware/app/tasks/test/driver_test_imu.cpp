#include "test_tasks.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "drivers/BNO085.hpp"
#include "platform/stm32h7/bno085_sh2_hal.hpp"
#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"
#include "utils/Quaternion.hpp"
#include "utils/Vector3.hpp"
#include "utils/config.hpp"
#include "nucleo_h723_test_config.hpp"

#include <cmath>
#include <cstdio>
#include <cstdint>

namespace {

using drivers::BNO085;
using drivers::BNO085_InitStatus;
using drivers::BNO085_ReportConfig;
using platform::stm32h7::Bno085Sh2Hal;
using platform::stm32h7::SpiTransferDev;

constexpr uint32_t kStackWords = 3072;
constexpr UBaseType_t kPriority = 2;

constexpr TickType_t kServicePeriod = pdMS_TO_TICKS(5);
constexpr TickType_t kRetryDelay    = pdMS_TO_TICKS(1000);
constexpr TickType_t kPrintPeriod   = pdMS_TO_TICKS(100);
constexpr TickType_t kQuietTimeout  = pdMS_TO_TICKS(2000);

static long scaled_millivalue(float x) {
    return static_cast<long>(std::lround(x * 1000.0f));
}

static long abs_long(long x) {
    return (x < 0) ? -x : x;
}

static void print_quaternion_and_gyro(const Quaternion& attitude,
                                      const Vector3& gyro_rad_s,
                                      const Vector3& accel_mps2) {
    const long qw_milli = scaled_millivalue(attitude.attitudeQw);
    const long qx_milli = scaled_millivalue(attitude.attitudeQx);
    const long qy_milli = scaled_millivalue(attitude.attitudeQy);
    const long qz_milli = scaled_millivalue(attitude.attitudeQz);
    const long gx_mrad = scaled_millivalue(gyro_rad_s.x);
    const long gy_mrad = scaled_millivalue(gyro_rad_s.y);
    const long gz_mrad = scaled_millivalue(gyro_rad_s.z);

    const long ax_milli = scaled_millivalue(accel_mps2.x);
    const long ay_milli = scaled_millivalue(accel_mps2.y);
    const long az_milli = scaled_millivalue(accel_mps2.z);

    std::printf(
        "[BNO085] Quat w=%ld.%03ld x=%ld.%03ld y=%ld.%03ld z=%ld.%03ld | "
        "Gyro(rad/s) x=%ld.%03ld y=%ld.%03ld z=%ld.%03ld | "
        "Accel(m/s^2) x=%ld.%03ld y=%ld.%03ld z=%ld.%03ld\r\n",
        qw_milli / 1000, abs_long(qw_milli % 1000),
        qx_milli / 1000, abs_long(qx_milli % 1000),
        qy_milli / 1000, abs_long(qy_milli % 1000),
        qz_milli / 1000, abs_long(qz_milli % 1000),

        gx_mrad / 1000, abs_long(gx_mrad % 1000),
        gy_mrad / 1000, abs_long(gy_mrad % 1000),
        gz_mrad / 1000, abs_long(gz_mrad % 1000),

        ax_milli / 1000, abs_long(ax_milli % 1000),
        ay_milli / 1000, abs_long(ay_milli % 1000),
        az_milli / 1000, abs_long(az_milli % 1000)
    );
}

static void print_init_failure(const BNO085& imu) {
    const BNO085_InitStatus status = imu.lastInitStatus();
    const bool hintn_asserted = HAL_GPIO_ReadPin(app::test::kImuHintnPort, app::test::kImuHintnPin) == GPIO_PIN_RESET;
    const bool rst_asserted = HAL_GPIO_ReadPin(app::test::kImuRstPort, app::test::kImuRstPin) == GPIO_PIN_RESET;

    std::printf("[BNO085] Initialization failed\r\n");
    std::printf("  status : %s\r\n", BNO085::initStatusToString(status));
    std::printf("  stage  : %s\r\n", imu.lastInitStage());
    std::printf("  sh2    : %s (%d)\r\n",
                BNO085::sh2ErrorToString(imu.lastSh2Error()),
                imu.lastSh2Error());
    std::printf("  event  : async=%s shtp=%s\r\n",
                BNO085::asyncEventToString(imu.lastAsyncEventId()),
                BNO085::shtpEventToString(imu.lastShtpEvent()));
    std::printf("  read   : %s len=%u\r\n",
                imu.lastHalReadStatus(),
                static_cast<unsigned>(imu.lastHalTransferLength()));
    std::printf("  header : %02X %02X %02X %02X\r\n",
                static_cast<unsigned>(imu.lastHeaderByte(0)),
                static_cast<unsigned>(imu.lastHeaderByte(1)),
                static_cast<unsigned>(imu.lastHeaderByte(2)),
                static_cast<unsigned>(imu.lastHeaderByte(3)));
    std::printf("  pins   : hintn=%u rst=%u\r\n",
                static_cast<unsigned>(hintn_asserted),
                static_cast<unsigned>(rst_asserted));
    std::printf("  sensor : events=%u\r\n",
                static_cast<unsigned>(imu.sensorEventCount()));
    std::printf("  action : retrying in 1 s\r\n");
}

static bool service_available_reports(BNO085& imu) {
    bool any_new = false;

    for (uint32_t i = 0; i < cfg::bno::maxPacketsPerService; ++i) {
        if (!imu.dataReady()) {
            break;
        }

        any_new = imu.service() || any_new;
    }

    return any_new;
}

static void driverTestImuTask(void* /*pvParameters*/) {
    std::printf("[BNO085] Trace: task entry\r\n");
    app::test::initDriverTestChipSelectPins();
    std::printf("[BNO085] Trace: GPIO init complete\r\n");

    SpiTransferDev spi({
        .hspi = app::test::kSensorSpi,
        .cs_port = app::test::kImuCsPort,
        .cs_pin = app::test::kImuCsPin,
        .spi_timeout_ms = app::test::kSpiTimeoutMs,
    });
    std::printf("[BNO085] Trace: SPI transport constructed\r\n");
    Bno085Sh2Hal hal({
        .spi = &spi,
        .hintn_port = app::test::kImuHintnPort,
        .hintn_pin = app::test::kImuHintnPin,
        .rst_port = app::test::kImuRstPort,
        .rst_pin = app::test::kImuRstPin,
    });
    std::printf("[BNO085] Trace: CEVA HAL adapter constructed\r\n");
    BNO085 imu(hal);
    std::printf("[BNO085] Trace: BNO085 wrapper constructed\r\n");

    BNO085_ReportConfig cfg{};
    cfg.interval_us = 10000;
    cfg.rotation_vector = true;
    cfg.accel = true;
    cfg.gyro = true;
    cfg.mag = false;
    cfg.linear_accel = false;
    cfg.gravity = false;
    cfg.game_rotation_vector = false;
    std::printf("[BNO085] Trace: report config prepared\r\n");

    std::printf("\r\n=== BNO085 driver test task starting ===\r\n");
    std::printf("[BNO085] SPI1 wiring: SCK=D23/PB3 MOSI=D22/PB5 MISO=D25/PB4 CS=D33/PB0 P0=D32/PA0 P1=D34/PE0 INT=A3/PB1 RST=D72/PB2 (D27 also PB2)\r\n");
    std::printf("[BNO085] Adafruit breakout SPI straps are driven high by the Nucleo test harness; leave BT alone\r\n");
    std::printf("[BNO085] Driver path: CEVA SH-2 stack via local STM32 SPI HAL adapter\r\n");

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

        Quaternion latestAttitude{};
        Vector3 latestGyro{};
        Vector3 latestAccel{};

        bool haveAttitude = false;
        bool haveGyro = false;
        bool haveAccel = false;

        while (true) {
            const bool any_new = service_available_reports(imu);
            const TickType_t now = xTaskGetTickCount();

            if (any_new) {
                lastUpdate = now;

                Quaternion q{};
                if (imu.readQuaternion(q)) {
                    latestAttitude = q;
                    haveAttitude = true;
                }

                Vector3 g{};
                if (imu.readGyro(g)) {
                    latestGyro = g;
                    haveGyro = true;
                }

                Vector3 a{};
                if (imu.readAccel(a)) {
                    latestAccel = a;
                    haveAccel = true;
                }
            }

            if ((now - lastPrint) >= kPrintPeriod) {
                lastPrint = now;

                if (haveAttitude && haveGyro && haveAccel) {
                    print_quaternion_and_gyro(latestAttitude, latestGyro, latestAccel);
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
    std::printf("[BNO085] Trace: creating IMU test task\r\n");
    xTaskCreate(
        driverTestImuTask,
        "drv_test_imu",
        kStackWords,
        nullptr,
        kPriority,
        nullptr
    );
}
