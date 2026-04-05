#pragma once

#include <cstdint>
#include <cstddef>
#include <cmath>

namespace drivers {

namespace detail {

static inline uint16_t u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

static inline int16_t i16_le(const uint8_t* p) {
    return static_cast<int16_t>(u16_le(p));
}

static inline uint32_t u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

static inline float q_to_float(int16_t raw, int q) {
    return static_cast<float>(raw) * std::ldexp(1.0f, -q);
}

} // namespace detail

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
const char* BNO085<Dev, Host>::initStatusToString(BNO085_InitStatus status) {
    switch (status) {
        case BNO085_InitStatus::NotStarted: return "not_started";
        case BNO085_InitStatus::InProgress: return "in_progress";
        case BNO085_InitStatus::Ok: return "ok";
        case BNO085_InitStatus::StartupDrainLimitReached: return "startup_drain_limit_reached";
        case BNO085_InitStatus::ProductIdRequestFailed: return "product_id_request_failed";
        case BNO085_InitStatus::ProductIdTimeout: return "product_id_timeout";
        case BNO085_InitStatus::HintnTimeout: return "hintn_timeout";
        case BNO085_InitStatus::StartupSyncFailed: return "startup_sync_failed";
        case BNO085_InitStatus::ReportEnableFailed: return "report_enable_failed";
        case BNO085_InitStatus::FrsReadRequestFailed: return "frs_read_request_failed";
        case BNO085_InitStatus::FrsReadTimeout: return "frs_read_timeout";
        case BNO085_InitStatus::FrsReadError: return "frs_read_error";
        default: return "unknown";
    }
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::initialize(const BNO085_ReportConfig& cfg) {
    constexpr std::size_t kStartupDrainLimit = 8;

    rot_qpoint_ = 14;

    seq_cmd_     = 0;
    seq_reports_ = 0;

    cache_ = {};
    product_id_seen_ = false;
    last_init_status_ = BNO085_InitStatus::InProgress;
    last_init_stage_ = "startup_delay";
    last_observed_channel_ = 0;
    last_observed_report_id_ = 0;
    last_observed_length_ = 0;
    product_id_poll_packets_ = 0;
    product_id_poll_saw_packets_ = false;
    host_.set_wake(true);
    host_.delay_ms(10);

    last_init_stage_ = "startup_wait_hintn";
    if (!wait_for_hintn_(100)) {
        last_init_status_ = BNO085_InitStatus::HintnTimeout;
        return false;
    }

    last_init_stage_ = "startup_sync";
    if (!sync_startup_()) {
        last_init_status_ = BNO085_InitStatus::StartupSyncFailed;
        return false;
    }

    last_init_stage_ = "startup_drain";
    bool startup_drain_hit_limit = false;
    (void)drain_all_available_(kStartupDrainLimit, &startup_drain_hit_limit);
    if (startup_drain_hit_limit) {
        last_init_status_ = BNO085_InitStatus::StartupDrainLimitReached;
        return false;
    }

    last_init_stage_ = "verify_product_id";
    if (!verify_product_id_()) {
        return false;
    }

    last_init_stage_ = "enable_reports";
    if (!enable_reports_(cfg)) {
        last_init_status_ = BNO085_InitStatus::ReportEnableFailed;
        return false;
    }

    last_init_stage_ = "fetch_rotation_qpoint";
    (void)fetch_rotation_qpoint_();

    last_init_stage_ = "final_drain";
    (void)drain_all_available_(8);

    last_init_stage_ = "ready";
    last_init_status_ = BNO085_InitStatus::Ok;
    return true;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::service() {
    const bool before_quat   = cache_.quat_updated;
    const bool before_accel  = cache_.accel_updated;
    const bool before_gyro   = cache_.gyro_updated;
    const bool before_mag    = cache_.mag_updated;
    const bool before_lin    = cache_.lin_accel_updated;
    const bool before_grav   = cache_.gravity_updated;

    const bool any = drain_all_available_(8);
    if (!any) return false;

    return (cache_.quat_updated  && !before_quat)  ||
           (cache_.accel_updated && !before_accel) ||
           (cache_.gyro_updated  && !before_gyro)  ||
           (cache_.mag_updated   && !before_mag)   ||
           (cache_.lin_accel_updated && !before_lin) ||
           (cache_.gravity_updated && !before_grav);
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readQuaternion(BNO085_Quat& out) {
    out = cache_.quat;
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readEulerDeg(BNO085_EulerDeg& out) {
    out = quat_to_euler_deg_(cache_.quat);
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readAccel(BNO085_Vec3& out) {
    out = cache_.accel;
    const bool updated = cache_.accel_updated;
    cache_.accel_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readGyro(BNO085_Vec3& out) {
    out = cache_.gyro;
    const bool updated = cache_.gyro_updated;
    cache_.gyro_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readMag(BNO085_Vec3& out) {
    out = cache_.mag;
    const bool updated = cache_.mag_updated;
    cache_.mag_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readLinearAccel(BNO085_Vec3& out) {
    out = cache_.lin_accel;
    const bool updated = cache_.lin_accel_updated;
    cache_.lin_accel_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::readGravity(BNO085_Vec3& out) {
    out = cache_.gravity;
    const bool updated = cache_.gravity_updated;
    cache_.gravity_updated = false;
    return updated;
}

// --------------------
// Internal helpers
// --------------------

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::wait_for_hintn_(uint32_t timeout_ms) {
    for (uint32_t waited_ms = 0; waited_ms < timeout_ms; ++waited_ms) {
        if (host_.hintn_is_asserted()) {
            return true;
        }
        host_.delay_ms(1);
    }
    return false;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::service_ready_packets_(std::size_t max_packets) {
    bool any = false;
    std::size_t packets = 0;

    while (packets < max_packets && host_.hintn_is_asserted()) {
        if (!read_one_packet_()) {
            return any;
        }
        any = true;
        ++packets;
    }

    return any;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::sync_startup_() {
    constexpr uint32_t kStartupWindowMs = 50;

    bool saw_packet = false;
    uint32_t idle_ms = 0;
    while (idle_ms < kStartupWindowMs) {
        if (!host_.hintn_is_asserted()) {
            host_.delay_ms(1);
            ++idle_ms;
            continue;
        }

        if (!service_ready_packets_(4)) {
            host_.delay_ms(1);
            ++idle_ms;
            continue;
        }

        saw_packet = true;
        idle_ms = 0;
    }

    return saw_packet;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::drain_all_available_(std::size_t max_packets, bool* hit_limit) {
    bool any = false;
    std::size_t packets = 0;
    while (packets < max_packets && read_one_packet_()) {
        any = true;
        ++packets;
    }

    bool saturated = false;
    if (packets == max_packets) {
        saturated = read_one_packet_();
        any = any || saturated;
    }

    if (hit_limit != nullptr) {
        *hit_limit = saturated;
    }

    return any;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::read_one_packet_() {
    std::size_t total_len = 0;
    if (!read_packet_bytes_(rx_buf_, sizeof(rx_buf_), total_len)) {
        return false;
    }

    ShtpHeader hdr{};
    const uint16_t raw_len = static_cast<uint16_t>(rx_buf_[0]) |
                             (static_cast<uint16_t>(rx_buf_[1]) << 8);
    hdr.length = static_cast<uint16_t>(raw_len & 0x7FFF);
    hdr.channel = rx_buf_[2];
    hdr.seq = rx_buf_[3];
    last_observed_length_ = hdr.length;
    last_observed_channel_ = hdr.channel;

    if (hdr.length < 4) {
        last_observed_report_id_ = 0;
        return false;
    }

    const std::size_t payload_len = total_len - 4;

    if (payload_len == 0) {
        last_observed_report_id_ = 0;
        return false;
    }

    last_observed_report_id_ = payload_buf_()[0];
    (void)parse_packet_(payload_buf_(), payload_len, hdr.channel);
    return true;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::read_packet_bytes_(uint8_t* dst,
                                           std::size_t capacity,
                                           std::size_t& total_len_out) {
    total_len_out = 0;

    // Keep CS asserted while we read the variable-length packet after decoding its header.
    return spi_.with_chip_selected([&](auto& spi_dev) -> bool {
        if (!spi_dev.transfer_no_cs(nullptr, dst, kShtpHeaderSize)) {
            return false;
        }

        const uint16_t raw_len = static_cast<uint16_t>(dst[0]) |
                                 (static_cast<uint16_t>(dst[1]) << 8);
        const uint16_t total_len = static_cast<uint16_t>(raw_len & 0x7FFF);

        if (total_len == 0 || total_len < kShtpHeaderSize || total_len > capacity) {
            return false;
        }

        const std::size_t payload_len = static_cast<std::size_t>(total_len) - kShtpHeaderSize;
        if (payload_len > 0 &&
            !spi_dev.transfer_no_cs(nullptr, dst + kShtpHeaderSize, payload_len)) {
            return false;
        }

        total_len_out = total_len;
        return true;
    });
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::read_header_(ShtpHeader& hdr) {
    uint8_t rx[4]{};
    const uint8_t* tx = nullptr;
    if (!spi_.transfer(tx, rx, 4)) {
        return false;
    }

    const uint16_t raw_len = static_cast<uint16_t>(rx[0]) | (static_cast<uint16_t>(rx[1]) << 8);
    const uint16_t len     = static_cast<uint16_t>(raw_len & 0x7FFF);

    hdr.length  = len;
    hdr.channel = rx[2];
    hdr.seq     = rx[3];

    return (hdr.length != 0);
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::read_payload_(uint8_t* dst, std::size_t n) {
    const uint8_t* tx = nullptr;
    return spi_.transfer(tx, dst, n);
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::write_packet_(uint8_t channel, const uint8_t* payload, std::size_t n) {
    if (n > kMaxPacket) {
        return false;
    }

    uint8_t seq = 0;
    if (channel == kShtpChannel_Sh2Control) {
        seq = seq_cmd_++;
    } else if (channel == kShtpChannel_InputReports || channel == kShtpChannel_WakeReports) {
        seq = seq_reports_++;
    } else {
        seq = 0;
    }

    const uint16_t total_len = static_cast<uint16_t>(n + 4);

    uint8_t txbuf[4 + kMaxPacket]{};
    txbuf[0] = static_cast<uint8_t>(total_len & 0xFF);
    txbuf[1] = static_cast<uint8_t>((total_len >> 8) & 0x7F);
    txbuf[2] = channel;
    txbuf[3] = seq;

    for (std::size_t i = 0; i < n; ++i) {
        txbuf[4 + i] = payload[i];
    }

    return spi_.transfer(txbuf, nullptr, 4 + n);
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::verify_product_id_() {
    product_id_seen_ = false;
    product_id_poll_packets_ = 0;
    product_id_poll_saw_packets_ = false;
    last_observed_channel_ = 0;
    last_observed_report_id_ = 0;
    last_observed_length_ = 0;

    const uint8_t req[2] = { kSh2_ProductIdRequest, 0x00 };
    if (!write_packet_(kShtpChannel_Sh2Control, req, sizeof(req))) {
        last_init_status_ = BNO085_InitStatus::ProductIdRequestFailed;
        return false;
    }

    for (int tries = 0; tries < 20; ++tries) {
        if (!wait_for_hintn_(10)) {
            continue;
        }

        const bool got_packet = service_ready_packets_(4);
        if (got_packet) {
            product_id_poll_saw_packets_ = true;
            if (product_id_poll_packets_ < 0xFFu) {
                ++product_id_poll_packets_;
            }
        }

        if (product_id_seen_) {
            return true;
        }
    }

    last_init_status_ = BNO085_InitStatus::ProductIdTimeout;
    return false;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::enable_reports_(const BNO085_ReportConfig& cfg) {
    const uint32_t interval = cfg.interval_us;

    auto send_set_feature = [&](uint8_t feature_report_id) -> bool {
        // SH-2 Set Feature Command (0xFD) is 17 bytes total:
        // [0]=0xFD, [1]=Feature Report ID, [2]=flags,
        // [3..4]=change sensitivity (u16),
        // [5..8]=report interval (u32),
        // [9..12]=batch interval (u32),
        // [13..16]=sensor-specific config word (u32)
        uint8_t p[17]{};
        p[0] = kSh2_SetFeatureCommand;
        p[1] = feature_report_id;
        p[2] = 0x00; // feature flags

        // change sensitivity = 0
        p[3] = 0x00;
        p[4] = 0x00;

        // report interval (little endian)
        p[5] = static_cast<uint8_t>((interval >> 0) & 0xFF);
        p[6] = static_cast<uint8_t>((interval >> 8) & 0xFF);
        p[7] = static_cast<uint8_t>((interval >> 16) & 0xFF);
        p[8] = static_cast<uint8_t>((interval >> 24) & 0xFF);

        // batch interval = 0 (no batching)
        p[9]  = 0x00; p[10] = 0x00; p[11] = 0x00; p[12] = 0x00;

        // sensor-specific configuration = 0
        p[13] = 0x00; p[14] = 0x00; p[15] = 0x00; p[16] = 0x00;

        return write_packet_(kShtpChannel_Sh2Control, p, sizeof(p));
    };

    // Rotation vector: pick 0x05 or 0x08 based on config.
    if (cfg.rotation_vector) {
        const uint8_t rid = cfg.game_rotation_vector ? kRpt_GameRotationVector : kRpt_RotationVector;
        if (!send_set_feature(rid)) {
            return false;
        }
    }

    if (cfg.accel) {
        if (!send_set_feature(kRpt_Acceleration)) {
            return false;
        }
    }

    if (cfg.gyro) {
        if (!send_set_feature(kRpt_Gyroscope)) {
            return false;
        }
    }

    if (cfg.mag) {
        if (!send_set_feature(kRpt_MagneticField)) {
            return false;
        }
    }

    if (cfg.linear_accel) {
        if (!send_set_feature(kRpt_LinearAccel)) {
            return false;
        }
    }

    if (cfg.gravity) {
        if (!send_set_feature(kRpt_Gravity)) {
            return false;
        }
    }

    return true;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::fetch_rotation_qpoint_() {
    // Read sensor metadata record for rotation vector (FRS type 0xE30B).
    // Metadata record format (rev 3/4) contains Q point 1 in word 7 LSB (signed 16-bit).
    //
    // We read FRS responses until status indicates completion (3) or error.
    //
    // FRS Read Request (0xF4): [0]=0xF4 [1..3]=0 [4]=type LSB [5]=type MSB [6..7]=0
    uint8_t req[8]{};
    req[0] = kSh2_FrsReadRequest;
    req[4] = static_cast<uint8_t>(kFrsMeta_RotationVector & 0xFF);
    req[5] = static_cast<uint8_t>((kFrsMeta_RotationVector >> 8) & 0xFF);

    if (!write_packet_(kShtpChannel_Sh2Control, req, sizeof(req))) {
        last_init_status_ = BNO085_InitStatus::FrsReadRequestFailed;
        return false;
    }

    bool     have_word7 = false;
    uint32_t word7      = 0;

    for (int tries = 0; tries < 200; ++tries) {
        // Wait for packets to arrive
        if (!read_one_packet_()) {
            host_.delay_ms(1);
            continue;
        }

        const uint8_t* pkt = payload_buf_();

        // We only care about FRS Read Response (0xF3) which is an SH-2 control report payload.
        if (pkt[0] != kSh2_FrsReadResponse) {
            continue;
        }

        // FRS Read Response format:
        // [0]=0xF3
        // [1]= (data_len_words<<4) | status
        // [2..3]=word offset (u16)
        // [4..7]=Data0 (u32)
        // [8..11]=Data1 (u32)
        // [12..13]=FRS type (u16)
        const uint8_t  dl_status = pkt[1];
        const uint8_t  data_len  = static_cast<uint8_t>((dl_status >> 4) & 0x0F);
        const uint8_t  status    = static_cast<uint8_t>(dl_status & 0x0F);
        const uint16_t woff      = detail::u16_le(&pkt[2]);
        const uint16_t frs_type  = detail::u16_le(&pkt[12]);

        if (frs_type != kFrsMeta_RotationVector) {
            continue;
        }

        // status meanings (SH-2 ref):
        // 0 no error, 1 unrecognized type, 2 busy, 3 completed, 5 record empty, 8 device error
        if (status == 1 || status == 5 || status == 8) {
            last_init_status_ = BNO085_InitStatus::FrsReadError;
            return false;
        }

        // Consume Data0/Data1 if present.
        // Word offsets are in 32-bit words.
        uint32_t data0 = detail::u32_le(&pkt[4]);
        uint32_t data1 = detail::u32_le(&pkt[8]);

        if (data_len >= 1) {
            const uint16_t idx0 = woff;
            if (idx0 == 7) {
                word7 = data0;
                have_word7 = true;
            }
        }

        if (data_len >= 2) {
            const uint16_t idx1 = static_cast<uint16_t>(woff + 1);
            if (idx1 == 7) {
                word7 = data1;
                have_word7 = true;
            }
        }

        if (status == 3) { // read completed
            break;
        }
    }

    if (!have_word7) {
        last_init_status_ = BNO085_InitStatus::FrsReadTimeout;
        return false;
    }

    // Per metadata record format, word7: LSB = Q point 1, MSB = Q point 2 (both int16).
    const int16_t q1 = static_cast<int16_t>(word7 & 0xFFFF);
    rot_qpoint_ = static_cast<int8_t>(q1); // safe narrowing for typical qpoint values
    return true;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::parse_packet_(const uint8_t* pkt, std::size_t n, uint8_t channel) {
    (void)n;

    if (channel == kShtpChannel_InputReports || channel == kShtpChannel_WakeReports) {
        return parse_sensor_report_(pkt, n);
    }

    if (channel == kShtpChannel_Sh2Control) {
        // Includes product ID responses, FRS responses, feature responses, etc.
        // We parse only what we need; unknown control reports are ignored.
        if (n == 0) return false;
        if (pkt[0] == kSh2_FrsReadResponse) return parse_frs_response_(pkt, n);
        return parse_command_response_(pkt, n);
    }

    // Special channel: inputGyroRv (5) has different payload rules (may omit report ID).
    // Not implemented in this version.
    return false;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::parse_command_response_(const uint8_t* pkt, std::size_t n) {
    if (n == 0) return false;

    // We currently only "care" that Product ID Response exists for init,
    // but we don't store it as state.
    if (pkt[0] == kSh2_ProductIdResponse) {
        // Minimal validation: expected length is 16 bytes per SH-2 ref,
        // but allow shorter/longer and just accept presence.
        product_id_seen_ = true;
        (void)n;
        return true;
    }

    // Get Feature Response (0xFC), etc. can be ignored for now.
    return false;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::parse_frs_response_(const uint8_t* /*pkt*/, std::size_t /*n*/) {
    // FRS parsing is handled in fetch_rotation_qpoint_() which actively reads the stream.
    return true;
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
bool BNO085<Dev, Host>::parse_sensor_report_(const uint8_t* pkt, std::size_t n) {
    if (n < 4) {
        return false;
    }

    const uint8_t report_id = pkt[0];

    // Timebase Reference (0xFB) can appear on input report channels; ignore.
    if (report_id == kRpt_TimebaseReference) {
        return false;
    }

    // Common input report prefix:
    // byte0 report id, byte1 seq, byte2 status, byte3 delay, then data fields.
    // Most vector reports need at least 10 bytes total.
    switch (report_id) {
        case kRpt_RotationVector:
        case kRpt_GameRotationVector: {
            // Rotation Vector Input Report (0x05):
            // bytes 4..11 are i,j,k,real int16; accuracy int16 at 12..13
            if (n < 14) return false;
            const int16_t qi = detail::i16_le(&pkt[4]);
            const int16_t qj = detail::i16_le(&pkt[6]);
            const int16_t qk = detail::i16_le(&pkt[8]);
            const int16_t qr = detail::i16_le(&pkt[10]);

            const int q = (rot_qpoint_ == 0) ? 14 : rot_qpoint_;

            cache_.quat.x = detail::q_to_float(qi, q);
            cache_.quat.y = detail::q_to_float(qj, q);
            cache_.quat.z = detail::q_to_float(qk, q);
            cache_.quat.w = detail::q_to_float(qr, q);
            cache_.quat_updated = true;
            return true;
        }

        case kRpt_Acceleration: {
            // Accel Q=8, units m/s^2
            if (n < 10) return false;
            const int16_t x = detail::i16_le(&pkt[4]);
            const int16_t y = detail::i16_le(&pkt[6]);
            const int16_t z = detail::i16_le(&pkt[8]);
            cache_.accel.x = detail::q_to_float(x, 8);
            cache_.accel.y = detail::q_to_float(y, 8);
            cache_.accel.z = detail::q_to_float(z, 8);
            cache_.accel_updated = true;
            return true;
        }

        case kRpt_Gyroscope: {
            // Gyro calibrated Q=9, units rad/s
            if (n < 10) return false;
            const int16_t x = detail::i16_le(&pkt[4]);
            const int16_t y = detail::i16_le(&pkt[6]);
            const int16_t z = detail::i16_le(&pkt[8]);
            cache_.gyro.x = detail::q_to_float(x, 9);
            cache_.gyro.y = detail::q_to_float(y, 9);
            cache_.gyro.z = detail::q_to_float(z, 9);
            cache_.gyro_updated = true;
            return true;
        }

        case kRpt_MagneticField: {
            // Magnetic field calibrated Q=4, units uTesla
            if (n < 10) return false;
            const int16_t x = detail::i16_le(&pkt[4]);
            const int16_t y = detail::i16_le(&pkt[6]);
            const int16_t z = detail::i16_le(&pkt[8]);
            cache_.mag.x = detail::q_to_float(x, 4);
            cache_.mag.y = detail::q_to_float(y, 4);
            cache_.mag.z = detail::q_to_float(z, 4);
            cache_.mag_updated = true;
            return true;
        }

        case kRpt_LinearAccel: {
            // Linear accel Q=8, units m/s^2
            if (n < 10) return false;
            const int16_t x = detail::i16_le(&pkt[4]);
            const int16_t y = detail::i16_le(&pkt[6]);
            const int16_t z = detail::i16_le(&pkt[8]);
            cache_.lin_accel.x = detail::q_to_float(x, 8);
            cache_.lin_accel.y = detail::q_to_float(y, 8);
            cache_.lin_accel.z = detail::q_to_float(z, 8);
            cache_.lin_accel_updated = true;
            return true;
        }

        case kRpt_Gravity: {
            // Gravity Q=8, units m/s^2
            if (n < 10) return false;
            const int16_t x = detail::i16_le(&pkt[4]);
            const int16_t y = detail::i16_le(&pkt[6]);
            const int16_t z = detail::i16_le(&pkt[8]);
            cache_.gravity.x = detail::q_to_float(x, 8);
            cache_.gravity.y = detail::q_to_float(y, 8);
            cache_.gravity.z = detail::q_to_float(z, 8);
            cache_.gravity_updated = true;
            return true;
        }

        default:
            return false;
    }
}

template <drivers::spi::TransferDev Dev, drivers::bno085::HostControl Host>
BNO085_EulerDeg BNO085<Dev, Host>::quat_to_euler_deg_(const BNO085_Quat& q) {
    // Standard aerospace yaw-pitch-roll (Z-Y-X) derived from unit quaternion.
    // Assumes q is normalized (SH-2 rotation vector is unit quaternion).
    BNO085_EulerDeg e{};

    const float w = q.w;
    const float x = q.x;
    const float y = q.y;
    const float z = q.z;

    const float sinr_cosp = 2.0f * (w * x + y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    e.roll = std::atan2(sinr_cosp, cosr_cosp) * (180.0f / static_cast<float>(kPi));

    const float sinp = 2.0f * (w * y - z * x);
    if (std::fabs(sinp) >= 1.0f) {
        e.pitch = std::copysign(static_cast<float>(kPi) / 2.0f, sinp) * (180.0f / static_cast<float>(kPi));
    } else {
        e.pitch = std::asin(sinp) * (180.0f / static_cast<float>(kPi));
    }

    const float siny_cosp = 2.0f * (w * z + x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    e.yaw = std::atan2(siny_cosp, cosy_cosp) * (180.0f / static_cast<float>(kPi));

    return e;
}

} // namespace drivers
