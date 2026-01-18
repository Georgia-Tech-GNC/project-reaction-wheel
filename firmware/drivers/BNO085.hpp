#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <concepts>

#include "drivers/spi_concepts.hpp" // drivers::spi::TransferDev

namespace drivers {

// --------------------
// Small value types
// --------------------

struct BNO085_Quat { float w{0}, x{0}, y{0}, z{0}; };
struct BNO085_EulerDeg { float roll{0}, pitch{0}, yaw{0}; };
struct BNO085_Vec3 { float x{0}, y{0}, z{0}; };

// --------------------
// IRQ integration
// --------------------

// Injected IRQ source contract for ISR-latched designs.
// - data_ready(): task-side check ("should I service right now?")
// - latch_from_isr(): ISR-side latch ("an interrupt happened")
// - clear_latch(): task-side clear after service
template <class T>
concept BNO085_IrqSource = requires(T t) {
    { t.data_ready() } -> std::same_as<bool>;
    { t.latch_from_isr() } -> std::same_as<void>;
    { t.clear_latch() } -> std::same_as<void>;
};

// Default / test IRQ source: never ready, latch does nothing.
struct BNO085_NoIrq {
    constexpr bool data_ready() const { return false; }
    constexpr void latch_from_isr() {}
    constexpr void clear_latch() {}
};

// --------------------
// Configuration
// --------------------

struct BNO085_ReportConfig {
    uint32_t interval_us{2000};

    bool rotation_vector{true};
    bool accel{true};
    bool gyro{true};
    bool mag{false};
    bool linear_accel{false};
    bool gravity{false};

    bool game_rotation_vector{false};
};

// --------------------
// Driver
// --------------------

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq = BNO085_NoIrq>
class BNO085 {
public:
    explicit BNO085(Dev& dev, Irq irq = {}) : spi_(dev), irq_(irq) {}

    bool initialize(const BNO085_ReportConfig& cfg);

    // Task-side entry:
    // - If IRQ indicates data ready, drain packets.
    bool service();

    // ISR-side helper: EXTI callback can call this.
    inline void notify_from_isr() { irq_.latch_from_isr(); }

    inline bool data_ready() { return irq_.data_ready(); } // non-const: Irq may clear-on-read

    bool readQuaternion(BNO085_Quat& out);
    bool readEulerDeg(BNO085_EulerDeg& out);

    bool readAccel(BNO085_Vec3& out);
    bool readGyro(BNO085_Vec3& out);
    bool readMag(BNO085_Vec3& out);

    bool readLinearAccel(BNO085_Vec3& out);
    bool readGravity(BNO085_Vec3& out);

private:
    struct ShtpHeader {
        uint16_t length{0};
        uint8_t  channel{0};
        uint8_t  seq{0};
    };

    bool reset_transport_();
    bool verify_product_id_();
    bool enable_reports_(const BNO085_ReportConfig& cfg);
    bool fetch_rotation_qpoint_();

    bool drain_all_available_();
    bool read_one_packet_();
    bool read_header_(ShtpHeader& hdr);
    bool read_payload_(uint8_t* dst, std::size_t n);
    bool write_packet_(uint8_t channel, const uint8_t* payload, std::size_t n);

    bool parse_packet_(const uint8_t* pkt, std::size_t n, uint8_t channel);

    bool parse_sensor_report_(const uint8_t* pkt, std::size_t n);
    bool parse_command_response_(const uint8_t* pkt, std::size_t n);
    bool parse_frs_response_(const uint8_t* pkt, std::size_t n);

    static BNO085_EulerDeg quat_to_euler_deg_(const BNO085_Quat& q);

    // --------------------
    // SHTP channels (BNO08X)
    // --------------------
    static inline constexpr uint8_t kShtpChannel_Command         = 0;
    static inline constexpr uint8_t kShtpChannel_Executable      = 1;
    static inline constexpr uint8_t kShtpChannel_Sh2Control      = 2;
    static inline constexpr uint8_t kShtpChannel_InputReports    = 3;
    static inline constexpr uint8_t kShtpChannel_WakeReports     = 4;
    static inline constexpr uint8_t kShtpChannel_InputGyroRv     = 5;

    // --------------------
    // SH-2 control report IDs
    // --------------------
    static inline constexpr uint8_t kSh2_GetFeatureRequest       = 0xFE;
    static inline constexpr uint8_t kSh2_SetFeatureCommand       = 0xFD;
    static inline constexpr uint8_t kSh2_GetFeatureResponse      = 0xFC;

    static inline constexpr uint8_t kSh2_ProductIdRequest        = 0xF9;
    static inline constexpr uint8_t kSh2_ProductIdResponse       = 0xF8;

    // --------------------
    // Input report IDs
    // --------------------
    static inline constexpr uint8_t kRpt_TimebaseReference       = 0xFB;

    static inline constexpr uint8_t kRpt_Acceleration            = 0x01;
    static inline constexpr uint8_t kRpt_Gyroscope               = 0x02;
    static inline constexpr uint8_t kRpt_MagneticField           = 0x03;
    static inline constexpr uint8_t kRpt_LinearAccel             = 0x04;
    static inline constexpr uint8_t kRpt_RotationVector          = 0x05;
    static inline constexpr uint8_t kRpt_Gravity                 = 0x06;
    static inline constexpr uint8_t kRpt_GameRotationVector      = 0x08;

    // --------------------
    // FRS report IDs
    // --------------------
    static inline constexpr uint8_t kSh2_FrsReadRequest   = 0xF4;
    static inline constexpr uint8_t kSh2_FrsReadResponse  = 0xF3;

    // FRS record IDs
    static inline constexpr uint16_t kFrsMeta_RawAccel          = 0xE301;
    static inline constexpr uint16_t kFrsMeta_Accel             = 0xE302;
    static inline constexpr uint16_t kFrsMeta_LinearAccel       = 0xE303;
    static inline constexpr uint16_t kFrsMeta_Gravity           = 0xE304;
    static inline constexpr uint16_t kFrsMeta_RawGyro           = 0xE305;
    static inline constexpr uint16_t kFrsMeta_GyroCalibrated    = 0xE306;
    static inline constexpr uint16_t kFrsMeta_GyroUncalibrated  = 0xE307;
    static inline constexpr uint16_t kFrsMeta_RawMag            = 0xE308;
    static inline constexpr uint16_t kFrsMeta_MagCalibrated     = 0xE309;
    static inline constexpr uint16_t kFrsMeta_MagUncalibrated   = 0xE30A;

    static inline constexpr uint16_t kFrsMeta_RotationVector    = 0xE30B;
    static inline constexpr uint16_t kFrsMeta_GameRotationVec   = 0xE30C;
    static inline constexpr uint16_t kFrsMeta_GeoRotationVec    = 0xE30D;

    static inline constexpr uint16_t kFrsMeta_ARVR_RotationVec  = 0xE322;
    static inline constexpr uint16_t kFrsMeta_ARVR_GameRotVec   = 0xE323;
    static inline constexpr uint16_t kFrsMeta_GyroIntegratedRV  = 0xE324;

    static inline constexpr std::size_t kShtpHeaderSize = 4;
    static inline constexpr std::size_t kMaxPacket      = 256;

    static inline constexpr float kPi = 3.14159265358979323846f;

    // --------------------
    // State
    // --------------------
    Dev& spi_;
    Irq  irq_;

    uint8_t seq_cmd_{0};
    uint8_t seq_reports_{0};

    int8_t rot_qpoint_{0};

    alignas(4) uint8_t rx_buf_[4 + kMaxPacket]{};

    uint8_t*       payload_buf_()       { return rx_buf_ + kShtpHeaderSize; }
    const uint8_t* payload_buf_() const { return rx_buf_ + kShtpHeaderSize; }

    struct {
        bool quat_updated{false};
        BNO085_Quat quat{};

        bool accel_updated{false};
        BNO085_Vec3 accel{};

        bool gyro_updated{false};
        BNO085_Vec3 gyro{};

        bool mag_updated{false};
        BNO085_Vec3 mag{};

        bool lin_accel_updated{false};
        BNO085_Vec3 lin_accel{};

        bool gravity_updated{false};
        BNO085_Vec3 gravity{};
    } cache_{};
};

} // namespace drivers

#include "BNO085.tpp"