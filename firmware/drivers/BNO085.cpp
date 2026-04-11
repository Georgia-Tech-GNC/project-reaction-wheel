#include "drivers/BNO085.hpp"

#include "platform/stm32h7/bno085_sh2_hal.hpp"

extern "C" {
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"
}

#include <cmath>
#include <cstdio>

namespace drivers {

namespace {

constexpr float kPi = 3.14159265358979323846f;

} // namespace

const char* BNO085::initStatusToString(BNO085_InitStatus status) {
    switch (status) {
        case BNO085_InitStatus::NotStarted: return "not_started";
        case BNO085_InitStatus::InProgress: return "in_progress";
        case BNO085_InitStatus::Ok: return "ok";
        case BNO085_InitStatus::OpenFailed: return "open_failed";
        case BNO085_InitStatus::SensorCallbackFailed: return "sensor_callback_failed";
        case BNO085_InitStatus::ProductIdFailed: return "product_id_failed";
        case BNO085_InitStatus::ReportEnableFailed: return "report_enable_failed";
        default: return "unknown";
    }
}

const char* BNO085::sh2ErrorToString(int status) {
    switch (status) {
        case SH2_OK: return "ok";
        case SH2_ERR: return "general_error";
        case SH2_ERR_BAD_PARAM: return "bad_param";
        case SH2_ERR_OP_IN_PROGRESS: return "op_in_progress";
        case SH2_ERR_IO: return "io_error";
        case SH2_ERR_HUB: return "hub_error";
        case SH2_ERR_TIMEOUT: return "timeout";
        default: return "unknown";
    }
}

const char* BNO085::asyncEventToString(uint32_t event_id) {
    switch (event_id) {
        case 0xFFFFFFFFu: return "none";
        case SH2_RESET: return "reset";
        case SH2_SHTP_EVENT: return "shtp_event";
        case SH2_GET_FEATURE_RESP: return "get_feature_resp";
        default: return "unknown";
    }
}

const char* BNO085::shtpEventToString(uint8_t event_id) {
    switch (event_id) {
        case 0xFFu: return "none";
        case SH2_SHTP_TX_DISCARD: return "tx_discard";
        case SH2_SHTP_SHORT_FRAGMENT: return "short_fragment";
        case SH2_SHTP_TOO_LARGE_PAYLOADS: return "too_large_payload";
        case SH2_SHTP_BAD_RX_CHAN: return "bad_rx_chan";
        case SH2_SHTP_BAD_TX_CHAN: return "bad_tx_chan";
        case SH2_SHTP_BAD_FRAGMENT: return "bad_fragment";
        case SH2_SHTP_BAD_SN: return "bad_sequence";
        case SH2_SHTP_INTERRUPTED_PAYLOAD: return "interrupted_payload";
        default: return "unknown";
    }
}

BNO085::BNO085(platform::stm32h7::Bno085Sh2Hal& hal)
    : hal_(hal) {}

BNO085::~BNO085() {
    sh2_close();
}

bool BNO085::initialize(const BNO085_ReportConfig& cfg) {
    sh2_close();

    cache_ = {};
    last_init_status_ = BNO085_InitStatus::InProgress;
    last_init_stage_ = "hardware_reset";
    last_sh2_error_ = SH2_OK;
    last_async_event_id_ = 0xFFFFFFFFu;
    last_shtp_event_ = 0xFFu;
    sensor_event_count_ = 0;
    saw_reset_event_ = false;
    hal_.clearDiagnostics();
    std::printf("[BNO085] Trace:init stage=hardware_reset\r\n");
    hal_.hardwareReset();
    std::printf("[BNO085] Trace:init stage=startup_probe\r\n");
    hal_.debugStartupProbe(4U, 10U);

    last_init_stage_ = "open";
    std::printf("[BNO085] Trace:init stage=open enter\r\n");
    last_sh2_error_ = sh2_open(hal_.hal(), &BNO085::async_event_thunk_, this);
    std::printf("[BNO085] Trace:init stage=open rc=%d (%s)\r\n",
                last_sh2_error_,
                sh2ErrorToString(last_sh2_error_));
    if ((last_sh2_error_ != SH2_OK) || !saw_reset_event_) {
        if ((last_sh2_error_ == SH2_OK) && !saw_reset_event_) {
            last_sh2_error_ = SH2_ERR_TIMEOUT;
            std::printf("[BNO085] Trace:init stage=open missing reset event\r\n");
        }
        last_init_status_ = BNO085_InitStatus::OpenFailed;
        return false;
    }

    last_init_stage_ = "register_callback";
    std::printf("[BNO085] Trace:init stage=register_callback enter\r\n");
    last_sh2_error_ = sh2_setSensorCallback(&BNO085::sensor_event_thunk_, this);
    std::printf("[BNO085] Trace:init stage=register_callback rc=%d (%s)\r\n",
                last_sh2_error_,
                sh2ErrorToString(last_sh2_error_));
    if (last_sh2_error_ != SH2_OK) {
        last_init_status_ = BNO085_InitStatus::SensorCallbackFailed;
        sh2_close();
        return false;
    }

    last_init_stage_ = "product_id";
    std::printf("[BNO085] Trace:init stage=product_id enter\r\n");
    sh2_ProductIds_t prod_ids{};
    last_sh2_error_ = sh2_getProdIds(&prod_ids);
    std::printf("[BNO085] Trace:init stage=product_id rc=%d (%s) entries=%u\r\n",
                last_sh2_error_,
                sh2ErrorToString(last_sh2_error_),
                static_cast<unsigned>(prod_ids.numEntries));
    if ((last_sh2_error_ != SH2_OK) || (prod_ids.numEntries == 0U)) {
        last_init_status_ = BNO085_InitStatus::ProductIdFailed;
        sh2_close();
        return false;
    }

    last_init_stage_ = "enable_reports";
    std::printf("[BNO085] Trace:init stage=enable_reports enter\r\n");
    bool ok = true;
    const uint32_t interval_us = cfg.interval_us;

    if (cfg.rotation_vector || cfg.game_rotation_vector) {
        const uint8_t sensor_id = cfg.game_rotation_vector ? SH2_GAME_ROTATION_VECTOR
                                                           : SH2_ROTATION_VECTOR;
        ok = ok && enable_report_(sensor_id, interval_us);
    }
    if (cfg.accel) ok = ok && enable_report_(SH2_ACCELEROMETER, interval_us);
    if (cfg.gyro) ok = ok && enable_report_(SH2_GYROSCOPE_CALIBRATED, interval_us);
    if (cfg.mag) ok = ok && enable_report_(SH2_MAGNETIC_FIELD_CALIBRATED, interval_us);
    if (cfg.linear_accel) ok = ok && enable_report_(SH2_LINEAR_ACCELERATION, interval_us);
    if (cfg.gravity) ok = ok && enable_report_(SH2_GRAVITY, interval_us);

    if (!ok) {
        std::printf("[BNO085] Trace:init stage=enable_reports failed rc=%d (%s)\r\n",
                    last_sh2_error_,
                    sh2ErrorToString(last_sh2_error_));
        last_init_status_ = BNO085_InitStatus::ReportEnableFailed;
        sh2_close();
        return false;
    }

    last_init_stage_ = "ready";
    last_init_status_ = BNO085_InitStatus::Ok;
    std::printf("[BNO085] Trace:init stage=ready\r\n");
    return true;
}

bool BNO085::service() {
    const uint32_t before = sensor_event_count_;
    sh2_service();
    return sensor_event_count_ != before;
}

bool BNO085::readQuaternion(BNO085_Quat& out) {
    out = cache_.quat;
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

bool BNO085::readEulerDeg(BNO085_EulerDeg& out) {
    out = quat_to_euler_deg_(cache_.quat);
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

bool BNO085::readAccel(BNO085_Vec3& out) {
    out = cache_.accel;
    const bool updated = cache_.accel_updated;
    cache_.accel_updated = false;
    return updated;
}

bool BNO085::readGyro(BNO085_Vec3& out) {
    out = cache_.gyro;
    const bool updated = cache_.gyro_updated;
    cache_.gyro_updated = false;
    return updated;
}

bool BNO085::readMag(BNO085_Vec3& out) {
    out = cache_.mag;
    const bool updated = cache_.mag_updated;
    cache_.mag_updated = false;
    return updated;
}

bool BNO085::readLinearAccel(BNO085_Vec3& out) {
    out = cache_.lin_accel;
    const bool updated = cache_.lin_accel_updated;
    cache_.lin_accel_updated = false;
    return updated;
}

bool BNO085::readGravity(BNO085_Vec3& out) {
    out = cache_.gravity;
    const bool updated = cache_.gravity_updated;
    cache_.gravity_updated = false;
    return updated;
}

const char* BNO085::lastHalReadStatus() const {
    return platform::stm32h7::Bno085Sh2Hal::readStatusToString(hal_.lastReadStatus());
}

uint8_t BNO085::lastHeaderByte(std::size_t index) const {
    return hal_.lastHeaderByte(index);
}

uint16_t BNO085::lastHalTransferLength() const {
    return hal_.lastTransferLength();
}

bool BNO085::enable_report_(uint8_t sensor_id, uint32_t interval_us) {
    sh2_SensorConfig_t config{};
    config.changeSensitivityEnabled = false;
    config.changeSensitivityRelative = false;
    config.wakeupEnabled = false;
    config.alwaysOnEnabled = false;
    config.sniffEnabled = false;
    config.changeSensitivity = 0;
    config.reportInterval_us = interval_us;
    config.batchInterval_us = 0;
    config.sensorSpecific = 0;

    last_sh2_error_ = sh2_setSensorConfig(sensor_id, &config);
    return last_sh2_error_ == SH2_OK;
}

BNO085_EulerDeg BNO085::quat_to_euler_deg_(const BNO085_Quat& q) {
    BNO085_EulerDeg e{};

    const float w = q.w;
    const float x = q.x;
    const float y = q.y;
    const float z = q.z;

    const float sinr_cosp = 2.0f * (w * x + y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    e.roll = std::atan2(sinr_cosp, cosr_cosp) * (180.0f / kPi);

    const float sinp = 2.0f * (w * y - z * x);
    if (std::fabs(sinp) >= 1.0f) {
        e.pitch = std::copysign(90.0f, sinp);
    } else {
        e.pitch = std::asin(sinp) * (180.0f / kPi);
    }

    const float siny_cosp = 2.0f * (w * z + x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    e.yaw = std::atan2(siny_cosp, cosy_cosp) * (180.0f / kPi);

    return e;
}

void BNO085::async_event_thunk_(void* cookie, sh2_AsyncEvent* event) {
    if ((cookie == nullptr) || (event == nullptr)) {
        return;
    }
    static_cast<BNO085*>(cookie)->handle_async_event_(*event);
}

void BNO085::sensor_event_thunk_(void* cookie, sh2_SensorEvent* event) {
    if ((cookie == nullptr) || (event == nullptr)) {
        return;
    }
    static_cast<BNO085*>(cookie)->handle_sensor_event_(*event);
}

void BNO085::handle_async_event_(const sh2_AsyncEvent& event) {
    last_async_event_id_ = event.eventId;
    if (event.eventId == SH2_RESET) {
        saw_reset_event_ = true;
    }
    if (event.eventId == SH2_SHTP_EVENT) {
        last_shtp_event_ = event.shtpEvent;
    }
}

void BNO085::handle_sensor_event_(const sh2_SensorEvent& event) {
    sh2_SensorValue_t value{};
    if (sh2_decodeSensorEvent(&value, &event) != SH2_OK) {
        return;
    }

    ++sensor_event_count_;

    switch (value.sensorId) {
        case SH2_ROTATION_VECTOR:
        case SH2_GAME_ROTATION_VECTOR:
            cache_.quat.x = value.un.rotationVector.i;
            cache_.quat.y = value.un.rotationVector.j;
            cache_.quat.z = value.un.rotationVector.k;
            cache_.quat.w = value.un.rotationVector.real;
            cache_.quat_updated = true;
            break;

        case SH2_ACCELEROMETER:
            cache_.accel.x = value.un.accelerometer.x;
            cache_.accel.y = value.un.accelerometer.y;
            cache_.accel.z = value.un.accelerometer.z;
            cache_.accel_updated = true;
            break;

        case SH2_GYROSCOPE_CALIBRATED:
            cache_.gyro.x = value.un.gyroscope.x;
            cache_.gyro.y = value.un.gyroscope.y;
            cache_.gyro.z = value.un.gyroscope.z;
            cache_.gyro_updated = true;
            break;

        case SH2_MAGNETIC_FIELD_CALIBRATED:
            cache_.mag.x = value.un.magneticField.x;
            cache_.mag.y = value.un.magneticField.y;
            cache_.mag.z = value.un.magneticField.z;
            cache_.mag_updated = true;
            break;

        case SH2_LINEAR_ACCELERATION:
            cache_.lin_accel.x = value.un.linearAcceleration.x;
            cache_.lin_accel.y = value.un.linearAcceleration.y;
            cache_.lin_accel.z = value.un.linearAcceleration.z;
            cache_.lin_accel_updated = true;
            break;

        case SH2_GRAVITY:
            cache_.gravity.x = value.un.gravity.x;
            cache_.gravity.y = value.un.gravity.y;
            cache_.gravity.z = value.un.gravity.z;
            cache_.gravity_updated = true;
            break;

        default:
            break;
    }
}

} // namespace drivers
