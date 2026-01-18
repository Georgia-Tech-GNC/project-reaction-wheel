#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>

#include "drivers/spi_concepts.hpp" // drivers::spi::TransferDev

// BNO085 driver (SPI + SHTP)
// - No architecture-specific HAL/GPIO inside.
// - Interrupt handling is done via an injected IRQ source or a user-set flag.
// - Designed so an IMU task can drain packets immediately when data-ready asserts.

namespace drivers {

// --------------------
// Small value types
// --------------------

struct BNO085_Quat {
    float w{0}, x{0}, y{0}, z{0};
};

struct BNO085_EulerDeg {
    float roll{0}, pitch{0}, yaw{0};
};

struct BNO085_Vec3 {
    float x{0}, y{0}, z{0};
};

// --------------------
// IRQ integration
// --------------------

// Injected IRQ source contract:
// - data_ready() must reflect the IMU's H_INTN assertion (typically active-low, level).
template <class T>
concept BNO085_IrqSource = requires(const T t) {
    { t.data_ready() } -> std::same_as<bool>;
};

// Optional IRQ source for polling-only/test usage.
struct BNO085_NoIrq {
    constexpr bool data_ready() const { return false; }
};

// --------------------
// Configuration
// --------------------

struct BNO085_ReportConfig {
    // Interval in microseconds (SHTP "report interval"). Example: 2000us = 500Hz.
    uint32_t interval_us{2000};

    // Set true to request these reports.
    bool rotation_vector{true};
    bool accel{true};
    bool gyro{true};
    bool mag{false};
    bool linear_accel{false};
    bool gravity{false};

    // If you want Game Rotation Vector instead of Rotation Vector, set this true.
    // NOTE: You must also set rotation_vector=true (the driver will pick the ID).
    bool game_rotation_vector{false};
};

// --------------------
// Driver
// --------------------

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq = BNO085_NoIrq>
class BNO085 {
public:
    explicit BNO085(Dev& dev, Irq irq = {}) : spi_(dev), irq_(irq) {}

    // Initialize transport + verify chip + enable reports.
    // - This should be called once from your init sequence, not from ISR context.
    bool initialize(const BNO085_ReportConfig& cfg);

    // Fast path used by an IMU service task:
    // - If IRQ indicates data ready (or a latched notify flag is set), drain all available SHTP packets.
    // - Returns true if at least one *sensor* report updated cached values.
    bool service();

    // Optional: for ISR integration without GPIO reads in the task.
    // In your EXTI ISR, just call imu.notify_from_isr().
    // Then your task can call service() which will immediately drain.
    inline void notify_from_isr() { irq_latched_ = true; }

    // Optional: polling helper (useful in bring-up).
    inline bool data_ready() const { return irq_.data_ready(); }

    // ---- Data getters (copy cached values + clear "updated" flag) ----
    bool readQuaternion(BNO085_Quat& out);
    bool readEulerDeg(BNO085_EulerDeg& out);

    bool readAccel(BNO085_Vec3& out);
    bool readGyro(BNO085_Vec3& out);
    bool readMag(BNO085_Vec3& out);

    bool readLinearAccel(BNO085_Vec3& out);
    bool readGravity(BNO085_Vec3& out);

private:
    // --------------------
    // Transport / protocol
    // --------------------
    // SPI/SHTP framing specifics live in the .tpp.
    // Key design rule: ONE transfer() call == ONE CS-asserted SPI transaction.
    // We will implement:
    // - read_header()
    // - read_payload()
    // - write_packet()
    // - drain_all_available()
    //
    // These will be written so service() is low-latency and drains until empty.

    struct ShtpHeader {
        uint16_t length{0}; // includes header bytes per SHTP; we will normalize in .tpp
        uint8_t  channel{0};
        uint8_t  seq{0};
    };

    bool reset_transport_();
    bool verify_product_id_();
    bool enable_reports_(const BNO085_ReportConfig& cfg);
    bool fetch_rotation_qpoint_();

    bool drain_all_available_();        // drains everything available right now
    bool read_one_packet_();            // reads a single SHTP packet into rx_buf_ and parses it
    bool read_header_(ShtpHeader& hdr); // reads 4-byte header (via SPI dummy clocks)
    bool read_payload_(uint8_t* dst, std::size_t n);
    bool write_packet_(uint8_t channel, const uint8_t* payload, std::size_t n);

    // --------------------
    // Parsing
    // --------------------
    bool parse_packet_(const uint8_t* pkt, std::size_t n, uint8_t channel);

    bool parse_sensor_report_(const uint8_t* pkt, std::size_t n);
    bool parse_command_response_(const uint8_t* pkt, std::size_t n);
    bool parse_frs_response_(const uint8_t* pkt, std::size_t n);

    static BNO085_EulerDeg quat_to_euler_deg_(const BNO085_Quat& q);

    // --------------------
    // SHTP channels (BNO08X)
    // --------------------
    static inline constexpr uint8_t kShtpChannel_Command         = 0; // SHTP command channel
    static inline constexpr uint8_t kShtpChannel_Executable      = 1; // reset/on/sleep, etc.
    static inline constexpr uint8_t kShtpChannel_Sh2Control      = 2; // sensor hub control (SH-2 control)
    static inline constexpr uint8_t kShtpChannel_InputReports    = 3; // input sensor reports (non-wake, not gyroRV)
    static inline constexpr uint8_t kShtpChannel_WakeReports     = 4; // wake input sensor reports
    static inline constexpr uint8_t kShtpChannel_InputGyroRv     = 5; // gyro rotation vector channel (special)

    // --------------------
    // SH-2 control report IDs (carried on channel 2)
    // --------------------
    static inline constexpr uint8_t kSh2_GetFeatureRequest       = 0xFE;
    static inline constexpr uint8_t kSh2_SetFeatureCommand       = 0xFD;
    static inline constexpr uint8_t kSh2_GetFeatureResponse      = 0xFC;

    static inline constexpr uint8_t kSh2_ProductIdRequest        = 0xF9;
    static inline constexpr uint8_t kSh2_ProductIdResponse       = 0xF8;

    // --------------------
    // Common report IDs seen on input report channels
    // --------------------
    static inline constexpr uint8_t kRpt_TimebaseReference       = 0xFB;

    // Sensor report IDs (these remain as you had them; accel=0x01 is confirmed in datasheet example)
    static inline constexpr uint8_t kRpt_Acceleration            = 0x01;
    static inline constexpr uint8_t kRpt_Gyroscope               = 0x02;
    static inline constexpr uint8_t kRpt_MagneticField           = 0x03;
    static inline constexpr uint8_t kRpt_LinearAccel             = 0x04;
    static inline constexpr uint8_t kRpt_RotationVector          = 0x05;
    static inline constexpr uint8_t kRpt_Gravity                 = 0x06;
    static inline constexpr uint8_t kRpt_GameRotationVector      = 0x08;

    // NOTE: The inputGyroRv SHTP channel (channel 5) may omit a Report ID byte in its payload
    // (it carries only that report type), so parsing must not assume pkt[0] is a Report ID there.

    // --------------------
    // FRS (Flash Record System) control report IDs (used on SH-2 control channel)
    // --------------------
    static inline constexpr uint8_t kSh2_FrsReadRequest   = 0xF4;
    static inline constexpr uint8_t kSh2_FrsReadResponse  = 0xF3;

    // --------------------
    // Sensor metadata FRS record IDs (Figure 27 in SH-2 ref)
    // Use these with FRS Read Request to retrieve Q points, ranges, etc.
    // --------------------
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

    // buffer constants
    static inline constexpr std::size_t kShtpHeaderSize = 4;
    static inline constexpr std::size_t kMaxPacket      = 256;

    // PI
    static inline constexpr float kPi = 3.14159265358979323846f;

    // --------------------
    // State
    // --------------------
    Dev& spi_;
    Irq  irq_;

    // Latch set by notify_from_isr(). Cleared by service().
    volatile bool irq_latched_{false};

    // Sequence numbers per channel (SHTP requirement).
    uint8_t seq_cmd_{0};
    uint8_t seq_reports_{0};

    // Q-point/scaling for rotation vector.
    int8_t rot_qpoint_{0};

    // RX scratch buffer used by read_one_packet_().
    alignas(4) uint8_t rx_buf_[4 + kMaxPacket]{};

    uint8_t*       payload_buf_()       { return rx_buf_ + kShtpHeaderSize; }
    const uint8_t* payload_buf_() const { return rx_buf_ + kShtpHeaderSize; }

    // Cached outputs + update flags.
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