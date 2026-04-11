#pragma once

#include <cstddef>
#include <cstdint>

namespace platform::stm32h7 {
class Bno085Sh2Hal;
}

struct sh2_AsyncEvent;
struct sh2_SensorEvent;

namespace drivers {

struct BNO085_Quat { float w{0}, x{0}, y{0}, z{0}; };
struct BNO085_EulerDeg { float roll{0}, pitch{0}, yaw{0}; };
struct BNO085_Vec3 { float x{0}, y{0}, z{0}; };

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
    OpenFailed,
    SensorCallbackFailed,
    ProductIdFailed,
    ReportEnableFailed,
};

class BNO085 {
public:
    explicit BNO085(platform::stm32h7::Bno085Sh2Hal& hal);
    ~BNO085();

    bool initialize(const BNO085_ReportConfig& cfg);
    bool service();

    bool readQuaternion(BNO085_Quat& out);
    bool readEulerDeg(BNO085_EulerDeg& out);
    bool readAccel(BNO085_Vec3& out);
    bool readGyro(BNO085_Vec3& out);
    bool readMag(BNO085_Vec3& out);
    bool readLinearAccel(BNO085_Vec3& out);
    bool readGravity(BNO085_Vec3& out);

    BNO085_InitStatus lastInitStatus() const { return last_init_status_; }
    const char* lastInitStage() const { return last_init_stage_; }
    int lastSh2Error() const { return last_sh2_error_; }
    uint32_t lastAsyncEventId() const { return last_async_event_id_; }
    uint8_t lastShtpEvent() const { return last_shtp_event_; }
    uint32_t sensorEventCount() const { return sensor_event_count_; }
    bool sawResetEvent() const { return saw_reset_event_; }

    const char* lastHalReadStatus() const;
    uint8_t lastHeaderByte(std::size_t index) const;
    uint16_t lastHalTransferLength() const;

    static const char* initStatusToString(BNO085_InitStatus status);
    static const char* sh2ErrorToString(int status);
    static const char* asyncEventToString(uint32_t event_id);
    static const char* shtpEventToString(uint8_t event_id);

private:
    bool enable_report_(uint8_t sensor_id, uint32_t interval_us);
    static BNO085_EulerDeg quat_to_euler_deg_(const BNO085_Quat& q);

    static void async_event_thunk_(void* cookie, sh2_AsyncEvent* event);
    static void sensor_event_thunk_(void* cookie, sh2_SensorEvent* event);
    void handle_async_event_(const sh2_AsyncEvent& event);
    void handle_sensor_event_(const sh2_SensorEvent& event);

    platform::stm32h7::Bno085Sh2Hal& hal_;

    BNO085_InitStatus last_init_status_{BNO085_InitStatus::NotStarted};
    const char* last_init_stage_{"idle"};
    int last_sh2_error_{0};
    uint32_t last_async_event_id_{0xFFFFFFFFu};
    uint8_t last_shtp_event_{0xFFu};
    uint32_t sensor_event_count_{0};
    bool saw_reset_event_{false};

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
