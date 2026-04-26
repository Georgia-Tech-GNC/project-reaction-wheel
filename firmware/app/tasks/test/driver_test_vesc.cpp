#include "test_tasks.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include "drivers/Vesc.hpp"
#include "drivers/vesc_spec.hpp"
#include "platform/stm32h7/stm32h7_vesc_uart_transport.hpp"
#include "nucleo_h723_test_config.hpp"

#include <array>
#include <cstdio>

namespace
{

    using drivers::Config;
    using drivers::FirmwareInfo;
    using drivers::Values;
    using drivers::Vesc;
    using drivers::vesc::Vesc4_12Spec;
    using platform::stm32h7::VescUartTransport;
    using platform::stm32h7::VescUartTransportStats;

    constexpr uint32_t kStackWords = 3072;
    constexpr UBaseType_t kPriority = 2;
    constexpr TickType_t kServicePeriod = pdMS_TO_TICKS(1);
    constexpr TickType_t kDiagPeriod = pdMS_TO_TICKS(1000);
    constexpr TickType_t kRetryDelay = pdMS_TO_TICKS(1000);

    enum class CommandPhase : uint8_t
    {
        Zero = 0,
        Positive,
        Negative,
    };

    static uint32_t now_ms_from_ticks(TickType_t now_ticks)
    {
        return static_cast<uint32_t>((1000ULL * now_ticks) / configTICK_RATE_HZ);
    }

    static void print_transport_stats(const VescUartTransportStats &stats)
    {
        std::printf("[VESC] UART stats tx=%lu rxB=%lu ok=%lu crc=%lu frame=%lu big=%lu\r\n",
                    static_cast<unsigned long>(stats.tx_frames),
                    static_cast<unsigned long>(stats.rx_bytes),
                    static_cast<unsigned long>(stats.rx_frames_ok),
                    static_cast<unsigned long>(stats.rx_crc_errors),
                    static_cast<unsigned long>(stats.rx_frame_errors),
                    static_cast<unsigned long>(stats.rx_payload_too_large));
    }

    static void print_fw(const FirmwareInfo &fw)
    {
        std::printf("[VESC] FW=%u.%u HW=%s UUID=%02X%02X%02X%02X...\r\n",
                    static_cast<unsigned>(fw.major),
                    static_cast<unsigned>(fw.minor),
                    fw.hardware_name.data(),
                    static_cast<unsigned>(fw.uuid[0]),
                    static_cast<unsigned>(fw.uuid[1]),
                    static_cast<unsigned>(fw.uuid[2]),
                    static_cast<unsigned>(fw.uuid[3]));
    }

    static void print_values(const Values &vals)
    {
        std::printf("[VESC] Vin=%.2f V I=%.2f A RPM=%.1f Duty=%.3f FET=%.1f C Motor=%.1f C Fault=%u\r\n",
                    vals.input_voltage_V,
                    vals.motor_current_A,
                    vals.rpm,
                    vals.duty_cycle,
                    vals.mosfet_temp_C,
                    vals.motor_temp_C,
                    static_cast<unsigned>(vals.fault_code));
    }

    static void print_rx_debug_prefix(VescUartTransport &transport)
    {
        std::array<uint8_t, 16> prefix{};
        const std::size_t pending = transport.debug_pending_rx_bytes();
        const std::size_t prefix_len = transport.debug_copy_rx_prefix(prefix.data(), prefix.size());

        std::printf("[VESC] RX pending=%lu prefix=",
                    static_cast<unsigned long>(pending));
        if (prefix_len == 0)
        {
            std::printf("<empty>");
        }
        else
        {
            for (std::size_t i = 0; i < prefix_len; ++i)
            {
                std::printf("%02X", static_cast<unsigned>(prefix[i]));
                if ((i + 1) != prefix_len)
                {
                    std::printf(" ");
                }
            }
            if (pending > prefix_len)
            {
                std::printf(" ...");
            }
        }
        std::printf("\r\n");
    }

    static void print_banner(const char *mode_name)
    {
        std::printf("\r\n=== %s starting ===\r\n", mode_name);
        std::printf("[VESC] Bench UART: %s TX=PB6 (D1) RX=PB7 (D0) @ %lu baud\r\n",
                    app::test::kVescUartName,
                    static_cast<unsigned long>(app::test::kVescUartBaud));
        std::printf("[VESC] Wiring: ESC TX->PB7 (D0), ESC RX->PB6 (D1), ESC GND->GND\r\n");
    }

    static VescUartTransport make_transport()
    {
        return VescUartTransport({
            .huart = platform::stm32h7::nucleo_vesc_test_uart(),
            .tx_timeout_ms = 20,
        });
    }

    static Config make_driver_config()
    {
        Config cfg{};
        cfg.max_current_A = 2.0f;
        cfg.max_slew_A_per_s = 5.0f;
        cfg.command_timeout_ms = 250;
        cfg.send_zero_when_disarmed = true;
        return cfg;
    }

    static void run_vesc_test(bool command_current)
    {
        print_banner(command_current ? "VESC current-command test task" : "VESC telemetry test task");

        if (!platform::stm32h7::init_nucleo_vesc_test_uart_usart1(app::test::kVescUartBaud))
        {
            std::printf("[VESC] USART1 init failed\r\n");
            while (true)
            {
                vTaskDelay(kRetryDelay);
            }
        }

        auto transport = make_transport();
        auto cfg = make_driver_config();
        Vesc<VescUartTransport, Vesc4_12Spec> vesc(transport, cfg);

        if (command_current)
        {
            vesc.arm();
            std::printf("[VESC] Driver armed for current-command mode\r\n");
        }

        std::printf("[VESC] Test task initialized, starting main loop...\\r\\n");
        TickType_t last_wake = xTaskGetTickCount();
        TickType_t last_diag = last_wake;
        uint32_t last_fw_request_ms = 0;
        uint32_t last_values_request_ms = 0;
        uint32_t last_cmd_send_ms = 0;
        uint32_t last_phase_ms = 0;
        uint32_t last_rx_debug_bytes = 0;
        bool fw_seen = false;
        bool values_seen = false;
        CommandPhase phase = CommandPhase::Zero;

        while (true)
        {
            const TickType_t now_ticks = xTaskGetTickCount();
            const uint32_t now_ms = now_ms_from_ticks(now_ticks);

            const bool rx_updated = vesc.service_rx();

            if ((now_ms - last_fw_request_ms) >= app::test::kVescFwPollMs)
            {
                last_fw_request_ms = now_ms;
                std::printf("[VESC] Sending firmware request at %lu ms\r\n", 
                           static_cast<unsigned long>(now_ms));
                if (!vesc.request_firmware())
                {
                    std::printf("[VESC] WARN: firmware request send failed\r\n");
                }
            }

            if ((now_ms - last_values_request_ms) >= app::test::kVescTelemetryPollMs)
            {
                last_values_request_ms = now_ms;
                std::printf("[VESC] Sending values request at %lu ms\r\n", 
                           static_cast<unsigned long>(now_ms));
                if (!vesc.request_values())
                {
                    std::printf("[VESC] WARN: values request send failed\r\n");
                }
            }

            FirmwareInfo fw{};
            if (vesc.read_firmware(fw))
            {
                if (!fw_seen)
                {
                    std::printf("[VESC] Stage OK: firmware response received\r\n");
                }
                fw_seen = true;
                print_fw(fw);
            }

            Values vals{};
            if (vesc.read_values(vals))
            {
                if (!values_seen)
                {
                    std::printf("[VESC] Stage OK: telemetry response received\r\n");
                }
                values_seen = true;
                print_values(vals);
            }

            if (command_current && values_seen)
            {
                if ((now_ms - last_phase_ms) >= app::test::kVescCommandStepMs)
                {
                    last_phase_ms = now_ms;
                    if (phase == CommandPhase::Zero)
                    {
                        phase = CommandPhase::Positive;
                        std::printf("[VESC] Command phase: +%.2f A\r\n", app::test::kVescTestCurrentA);
                    }
                    else if (phase == CommandPhase::Positive)
                    {
                        phase = CommandPhase::Negative;
                        std::printf("[VESC] Command phase: -%.2f A\r\n", app::test::kVescTestCurrentA);
                    }
                    else
                    {
                        phase = CommandPhase::Zero;
                        std::printf("[VESC] Command phase: 0.00 A\r\n");
                    }
                }

                float cmd_current = 0.0f;
                if (phase == CommandPhase::Positive)
                {
                    cmd_current = app::test::kVescTestCurrentA;
                }
                else if (phase == CommandPhase::Negative)
                {
                    cmd_current = -app::test::kVescTestCurrentA;
                }

                if ((now_ms - last_cmd_send_ms) >= app::test::kVescCommandSendPeriodMs)
                {
                    last_cmd_send_ms = now_ms;
                    vesc.set_current_command(cmd_current, now_ms);
                    (void)vesc.send_current(now_ms);
                }
            }

            if ((now_ticks - last_diag) >= kDiagPeriod)
            {
                last_diag = now_ticks;
                if (!fw_seen)
                {
                    std::printf("[VESC] Stage: waiting for firmware response\r\n");
                }
                else if (!values_seen)
                {
                    std::printf("[VESC] Stage: waiting for telemetry response\r\n");
                }
                const VescUartTransportStats stats = transport.stats();
                print_transport_stats(stats);

                if (!fw_seen && stats.rx_bytes > 0)
                {
                    if (stats.rx_frames_ok == 0 || stats.rx_bytes != last_rx_debug_bytes)
                    {
                        print_rx_debug_prefix(transport);
                        last_rx_debug_bytes = stats.rx_bytes;
                    }
                }
            }

            vTaskDelayUntil(&last_wake, kServicePeriod);
        }
    }

    static void driverTestVescTelemetryTask(void * /*pvParameters*/)
    {
        run_vesc_test(false);
    }

    static void driverTestVescCurrentTask(void * /*pvParameters*/)
    {
        run_vesc_test(true);
    }

} // namespace

void createDriverTestVescTelemetryTask()
{
    xTaskCreate(
        driverTestVescTelemetryTask,
        "drv_test_vesc_tlm",
        kStackWords,
        nullptr,
        kPriority,
        nullptr);
}

void createDriverTestVescCurrentTask()
{
    xTaskCreate(
        driverTestVescCurrentTask,
        "drv_test_vesc_cur",
        kStackWords,
        nullptr,
        kPriority,
        nullptr);
}
