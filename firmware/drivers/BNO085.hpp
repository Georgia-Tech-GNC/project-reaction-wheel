#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <concepts>

#include "drivers/spi_concepts.hpp" // drivers::spi::TransferDev

namespace drivers {
namespace bno085 {

template <class T>
concept HostControl = requires(T host, uint32_t ms, bool high) {
    { host.delay_ms(ms) } -> std::same_as<void>;
    { host.hintn_is_asserted() } -> std::same_as<bool>;
    { host.set_wake(high) } -> std::same_as<void>;
};

} // namespace bno085

// --------------------
// Small value types
// --------------------

struct BNO085_Quat { float w{0}, x{0}, y{0}, z{0}; };
struct BNO085_EulerDeg { float roll{0}, pitch{0}, yaw{0}; };
struct BNO085_Vec3 { float x{0}, y{0}, z{0}; };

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

enum class BNO085_InitStatus : uint8_t {
    NotStarted = 0,
    InProgress,
    Ok,
    StartupDrainLimitReached,
    ProductIdRequestFailed,
    ProductIdTimeout,
    HintnTimeout,
    StartupSyncFailed,
    ReportEnableFailed,
    FrsReadRequestFailed,
    FrsReadTimeout,
    FrsReadError,
};

// --------------------
// Driver
// --------------------

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
class BNO085 {
public:
    BNO085(Dev& dev, Host& host) : spi_(dev), host_(host) {}

    bool initialize(const BNO085_ReportConfig& cfg);
    BNO085_InitStatus lastInitStatus() const { return last_init_status_; }
    const char* lastInitStage() const { return last_init_stage_; }
    static const char* initStatusToString(BNO085_InitStatus status);
    uint8_t lastObservedChannel() const { return last_observed_channel_; }
    uint8_t lastObservedReportId() const { return last_observed_report_id_; }
    uint16_t lastObservedLength() const { return last_observed_length_; }
    uint8_t productIdPollPacketCount() const { return product_id_poll_packets_; }
    bool productIdPollSawPackets() const { return product_id_poll_saw_packets_; }

    // Task-side entry: drain all available packets.
    // Returns true if any new cached sensor value was produced.
    bool service();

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
    bool wait_for_hintn_(uint32_t timeout_ms);
    bool sync_startup_();
    bool service_ready_packets_(std::size_t max_packets);
    bool verify_product_id_();
    bool enable_reports_(const BNO085_ReportConfig& cfg);
    bool fetch_rotation_qpoint_();

    bool drain_all_available_(std::size_t max_packets, bool* hit_limit = nullptr);
    bool read_one_packet_();
    bool read_packet_bytes_(uint8_t* dst, std::size_t capacity, std::size_t& total_len_out);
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
    Host& host_;

    uint8_t seq_cmd_{0};
    uint8_t seq_reports_{0};

    int8_t rot_qpoint_{0};
    bool product_id_seen_{false};
    BNO085_InitStatus last_init_status_{BNO085_InitStatus::NotStarted};
    const char* last_init_stage_{"idle"};
    uint8_t last_observed_channel_{0};
    uint8_t last_observed_report_id_{0};
    uint16_t last_observed_length_{0};
    uint8_t product_id_poll_packets_{0};
    bool product_id_poll_saw_packets_{false};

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
