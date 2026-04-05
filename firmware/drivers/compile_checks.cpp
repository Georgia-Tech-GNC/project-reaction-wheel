// drivers/compile_checks.cpp
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "drivers/spi_concepts.hpp"
#include "drivers/BNO085.hpp"
#include "drivers/BMP390.hpp"
#include "drivers/Vesc.hpp"

namespace {

// Satisfies drivers::spi::TransferDev
struct DummySpiDev {
    bool transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) {
        (void)tx; (void)rx; (void)len;
        return true;
    }
    bool transfer_no_cs(const uint8_t* tx, uint8_t* rx, std::size_t len) {
        (void)tx; (void)rx; (void)len;
        return true;
    }
    template <typename Fn>
    bool with_chip_selected(Fn&& fn) {
        return fn(*this);
    }
    void delay_ms(uint32_t ms) { (void)ms; }
};

struct DummyHostControl {
    void delay_ms(uint32_t ms) { (void)ms; }
    bool hintn_is_asserted() const { return true; }
    void set_wake(bool high) { (void)high; }
};

static void bno085_compile_smoke_test() {
    DummySpiDev dev{};
    DummyHostControl host{};

    drivers::BNO085_ReportConfig cfg{};
    drivers::BNO085<DummySpiDev, DummyHostControl> imu(dev, host);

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

struct DummyVescTransport {
    std::span<const uint8_t> next_payload{};

    bool send_payload(std::span<const uint8_t> payload) {
        (void)payload;
        return true;
    }

    bool recv_payload(uint8_t* out, std::size_t out_cap, std::size_t& out_len) {
        if (next_payload.empty() || next_payload.size() > out_cap) {
            out_len = 0;
            return false;
        }

        std::memcpy(out, next_payload.data(), next_payload.size());
        out_len = next_payload.size();
        next_payload = {};
        return true;
    }
};

static void append_i16(uint8_t* out, std::size_t& ind, int16_t value) {
    out[ind++] = static_cast<uint8_t>((value >> 8) & 0xFF);
    out[ind++] = static_cast<uint8_t>(value & 0xFF);
}

static void append_i32(uint8_t* out, std::size_t& ind, int32_t value) {
    out[ind++] = static_cast<uint8_t>((value >> 24) & 0xFF);
    out[ind++] = static_cast<uint8_t>((value >> 16) & 0xFF);
    out[ind++] = static_cast<uint8_t>((value >> 8) & 0xFF);
    out[ind++] = static_cast<uint8_t>(value & 0xFF);
}

static void vesc_compile_smoke_test() {
    DummyVescTransport transport{};
    drivers::Config cfg{};
    cfg.max_current_A = 10.0f;
    cfg.max_slew_A_per_s = 50.0f;
    cfg.command_timeout_ms = 100;
    cfg.send_zero_when_disarmed = true;

    drivers::Vesc<DummyVescTransport, drivers::vesc::Vesc4_12Spec> vesc(transport, cfg);
    (void)vesc.service_rx();
    (void)vesc.request_firmware();
    (void)vesc.request_values();
    vesc.set_current_command(2.0f, 10);
    (void)vesc.send_current(20);
    vesc.arm();
    (void)vesc.is_armed();
    vesc.disarm();

    drivers::FirmwareInfo fw{};
    drivers::Values vals{};

    uint8_t fw_payload[] = {0, 3, 40, '4', '.', '1', '2', 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    transport.next_payload = std::span<const uint8_t>(fw_payload, sizeof(fw_payload));
    (void)vesc.service_rx();
    (void)vesc.read_firmware(fw);

    uint8_t values_payload[1 + 2 + 2 + 4 + 4 + 4 + 4 + 2 + 4 + 2 + 4 + 4 + 4 + 4 + 4 + 4 + 1 + 4] = {};
    std::size_t ind = 0;
    values_payload[ind++] = drivers::vesc::Vesc4_12Spec::kGetValuesPacketId;
    append_i16(values_payload, ind, 253);      // 25.3 C
    append_i16(values_payload, ind, 301);      // 30.1 C
    append_i32(values_payload, ind, 1234);     // 12.34 A
    append_i32(values_payload, ind, 567);      // 5.67 A
    append_i32(values_payload, ind, -50);      // -0.50 A
    append_i32(values_payload, ind, 1200);     // 12.00 A
    append_i16(values_payload, ind, 500);      // 0.5 duty
    append_i32(values_payload, ind, 4200);     // rpm
    append_i16(values_payload, ind, 245);      // 24.5 V
    append_i32(values_payload, ind, 10000);    // 1 Ah
    append_i32(values_payload, ind, 20000);    // 2 Ah charged
    append_i32(values_payload, ind, 30000);    // 3 Wh
    append_i32(values_payload, ind, 40000);    // 4 Wh charged
    append_i32(values_payload, ind, 123456);
    append_i32(values_payload, ind, 123999);
    values_payload[ind++] = 2;
    append_i32(values_payload, ind, 1234567);  // 1.234567 pid pos
    transport.next_payload = std::span<const uint8_t>(values_payload, ind);
    (void)vesc.service_rx();
    (void)vesc.read_values(vals);
}

} // namespace
