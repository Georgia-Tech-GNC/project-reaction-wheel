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
    // raw * 2^{-q}
    return static_cast<float>(raw) * std::ldexp(1.0f, -q);
}

} // namespace detail

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::initialize(const BNO085_ReportConfig& cfg) {
    // Sensible defaults per SH-2 input report descriptions:
    // - Rotation Vector Q point is 14 (SH-2 ref, Rotation Vector 0x05 input report).
    rot_qpoint_ = 14;

    irq_latched_ = false;
    seq_cmd_     = 0;
    seq_reports_ = 0;

    cache_ = {};

    // Give the hub a moment after boot / reset line sequencing external to this driver.
    spi_.delay_ms(10);

    // Drain any pending packets so init starts from a clean state.
    drain_all_available_();

    if (!verify_product_id_()) {
        return false;
    }

    if (!enable_reports_(cfg)) {
        return false;
    }

    // fetch Q point from sensor metadata (FRS record).
    // If it fails, we keep the SH-2 documented default (14).
    (void)fetch_rotation_qpoint_();

    // Drain any configuration acks / initial reports.
    drain_all_available_();

    return true;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::service() {
    const bool should_service = irq_latched_ || irq_.data_ready();
    if (!should_service) {
        return false;
    }

    irq_latched_ = false;

    // Drain as much as possible right now.
    const bool before_quat   = cache_.quat_updated;
    const bool before_accel  = cache_.accel_updated;
    const bool before_gyro   = cache_.gyro_updated;
    const bool before_mag    = cache_.mag_updated;
    const bool before_lin    = cache_.lin_accel_updated;
    const bool before_grav   = cache_.gravity_updated;

    (void)drain_all_available_();

    return (cache_.quat_updated  && !before_quat)  ||
           (cache_.accel_updated && !before_accel) ||
           (cache_.gyro_updated  && !before_gyro)  ||
           (cache_.mag_updated   && !before_mag)   ||
           (cache_.lin_accel_updated && !before_lin) ||
           (cache_.gravity_updated && !before_grav);
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readQuaternion(BNO085_Quat& out) {
    out = cache_.quat;
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readEulerDeg(BNO085_EulerDeg& out) {
    out = quat_to_euler_deg_(cache_.quat);
    const bool updated = cache_.quat_updated;
    cache_.quat_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readAccel(BNO085_Vec3& out) {
    out = cache_.accel;
    const bool updated = cache_.accel_updated;
    cache_.accel_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readGyro(BNO085_Vec3& out) {
    out = cache_.gyro;
    const bool updated = cache_.gyro_updated;
    cache_.gyro_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readMag(BNO085_Vec3& out) {
    out = cache_.mag;
    const bool updated = cache_.mag_updated;
    cache_.mag_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readLinearAccel(BNO085_Vec3& out) {
    out = cache_.lin_accel;
    const bool updated = cache_.lin_accel_updated;
    cache_.lin_accel_updated = false;
    return updated;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::readGravity(BNO085_Vec3& out) {
    out = cache_.gravity;
    const bool updated = cache_.gravity_updated;
    cache_.gravity_updated = false;
    return updated;
}

// --------------------
// Internal helpers
// --------------------

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::drain_all_available_() {
    bool any = false;
    while (read_one_packet_()) {
        any = true;
    }
    return any;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::read_one_packet_() {
    // First read: 4-byte peek to learn the packet length/channel.
    ShtpHeader hdr{};
    if (!read_header_(hdr)) {
        return false; // no packet available
    }

    // SHTP length includes the 4-byte header.
    if (hdr.length < 4) {
        return false; // malformed/empty
    }

    const std::size_t total_len   = static_cast<std::size_t>(hdr.length);
    const std::size_t payload_len = total_len - 4;

    if (payload_len == 0) {
        return false;
    }

    // If payload won't fit, we still need to drain the repeated read (total_len bytes)
    // so the device can advance. Do it in chunks using the member buffer (no stack).
    if (payload_len > kMaxPacket) {
        std::size_t remaining = total_len;
        while (remaining > 0) {
            const std::size_t chunk = (remaining > sizeof(rx_buf_)) ? sizeof(rx_buf_) : remaining;
            if (!read_payload_(rx_buf_, chunk)) {
                return false;
            }
            remaining -= chunk;
        }
        return true; // drained (dropped)
    }

    // Second read (Option B): repeat the read for total_len bytes (header+payload).
    // Store directly into the member buffer.
    if (!read_payload_(rx_buf_, total_len)) {
        return false;
    }

    // Validate the repeated header matches the peek header (helps catch desync).
    const uint16_t raw_len2 = static_cast<uint16_t>(rx_buf_[0]) |
                              (static_cast<uint16_t>(rx_buf_[1]) << 8);
    const uint16_t len2 = static_cast<uint16_t>(raw_len2 & 0x7FFF);
    const uint8_t  ch2  = rx_buf_[2];
    // rx_buf_[3] is seq; not required to match peek for correctness here.

    if (len2 != hdr.length || ch2 != hdr.channel) {
        // Desync or unexpected behavior; drop this read.
        return true;
    }

    // Parse payload (starts at +4). Note: we pass the payload length.
    (void)parse_packet_(payload_buf_(), payload_len, hdr.channel);
    return true;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::read_header_(ShtpHeader& hdr) {
    uint8_t rx[4]{};
    const uint8_t* tx = nullptr; // send 0x00 clocks
    if (!spi_.transfer(tx, rx, 4)) {
        return false;
    }

    // SHTP length is little-endian; bit15 is continuation flag -> mask to 15 bits.
    const uint16_t raw_len = static_cast<uint16_t>(rx[0]) | (static_cast<uint16_t>(rx[1]) << 8);
    const uint16_t len     = static_cast<uint16_t>(raw_len & 0x7FFF);

    hdr.length  = len;
    hdr.channel = rx[2];
    hdr.seq     = rx[3];

    // If length is 0, no packet available.
    return (hdr.length != 0);
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::read_payload_(uint8_t* dst, std::size_t n) {
    const uint8_t* tx = nullptr; // dummy clocks
    return spi_.transfer(tx, dst, n);
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::write_packet_(uint8_t channel, const uint8_t* payload, std::size_t n) {
    if (n > kMaxPacket) {
        return false;
    }

    uint8_t seq = 0;
    if (channel == kShtpChannel_Sh2Control) {
        seq = seq_cmd_++;
    } else if (channel == kShtpChannel_InputReports || channel == kShtpChannel_WakeReports) {
        seq = seq_reports_++;
    } else {
        // Still send, but track independently if you add more channels later.
        seq = 0;
    }

    const uint16_t total_len = static_cast<uint16_t>(n + 4);

    uint8_t txbuf[4 + kMaxPacket]{};
    txbuf[0] = static_cast<uint8_t>(total_len & 0xFF);
    txbuf[1] = static_cast<uint8_t>((total_len >> 8) & 0x7F); // continuation bit cleared
    txbuf[2] = channel;
    txbuf[3] = seq;

    for (std::size_t i = 0; i < n; ++i) {
        txbuf[4 + i] = payload[i];
    }

    return spi_.transfer(txbuf, nullptr, 4 + n);
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::verify_product_id_() {
    // Product ID Request (0xF9): bytes {0xF9, 0x00} in SH-2 ref; remaining bytes not required.
    const uint8_t req[2] = { kSh2_ProductIdRequest, 0x00 };
    if (!write_packet_(kShtpChannel_Sh2Control, req, sizeof(req))) {
        return false;
    }

    // Read until we see Product ID Response (0xF8) on control channel.
    // (During boot there may be other traffic.)
    for (int tries = 0; tries < 50; ++tries) {
        if (!read_one_packet_()) {
            // No packet available right now.
            spi_.delay_ms(2);
            continue;
        }
        // parse_packet_ updates nothing for product id; instead we detect directly here by peeking rx_buf_.
        // This is slightly hacky, but avoids duplicating rx buffering logic.
        // We only get here if last packet length <= kMaxPacket.
        // If it was on control channel with ID 0xF8, parse_packet_ would have returned true from parse_command_response_.
        // Easiest: just attempt to read again until we see it handled.
        // So, we implement product-id detection inside parse_command_response_ and latch a result.
        //
        // To keep header-only state clean, we simply accept that verify_product_id_ might require
        // a dedicated read loop in a future revision. For now, we do a direct check:
        //
        // If the last packet happened to be a Product ID Response, rx_buf_[0] == 0xF8.
        if (rx_buf_[0] == kSh2_ProductIdResponse) {
            return true;
        }
    }

    return false;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::enable_reports_(const BNO085_ReportConfig& cfg) {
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

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::fetch_rotation_qpoint_() {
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
        return false;
    }

    bool     have_word7 = false;
    uint32_t word7      = 0;

    for (int tries = 0; tries < 200; ++tries) {
        // Wait for packets to arrive
        if (!read_one_packet_()) {
            spi_.delay_ms(1);
            continue;
        }

        // We only care about FRS Read Response (0xF3) which is an SH-2 control report payload.
        if (rx_buf_[0] != kSh2_FrsReadResponse) {
            continue;
        }

        // FRS Read Response format:
        // [0]=0xF3
        // [1]= (data_len_words<<4) | status
        // [2..3]=word offset (u16)
        // [4..7]=Data0 (u32)
        // [8..11]=Data1 (u32)
        // [12..13]=FRS type (u16)
        const uint8_t  dl_status = rx_buf_[1];
        const uint8_t  data_len  = static_cast<uint8_t>((dl_status >> 4) & 0x0F);
        const uint8_t  status    = static_cast<uint8_t>(dl_status & 0x0F);
        const uint16_t woff      = detail::u16_le(&rx_buf_[2]);
        const uint16_t frs_type  = detail::u16_le(&rx_buf_[12]);

        if (frs_type != kFrsMeta_RotationVector) {
            continue;
        }

        // status meanings (SH-2 ref):
        // 0 no error, 1 unrecognized type, 2 busy, 3 completed, 5 record empty, 8 device error
        if (status == 1 || status == 5 || status == 8) {
            return false;
        }

        // Consume Data0/Data1 if present.
        // Word offsets are in 32-bit words.
        uint32_t data0 = detail::u32_le(&rx_buf_[4]);
        uint32_t data1 = detail::u32_le(&rx_buf_[8]);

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
        return false;
    }

    // Per metadata record format, word7: LSB = Q point 1, MSB = Q point 2 (both int16).
    const int16_t q1 = static_cast<int16_t>(word7 & 0xFFFF);
    rot_qpoint_ = static_cast<int8_t>(q1); // safe narrowing for typical qpoint values
    return true;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::parse_packet_(const uint8_t* pkt, std::size_t n, uint8_t channel) {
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

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::parse_command_response_(const uint8_t* pkt, std::size_t n) {
    if (n == 0) return false;

    // We currently only "care" that Product ID Response exists for init,
    // but we don't store it as state.
    if (pkt[0] == kSh2_ProductIdResponse) {
        // Minimal validation: expected length is 16 bytes per SH-2 ref,
        // but allow shorter/longer and just accept presence.
        (void)n;
        return true;
    }

    // Get Feature Response (0xFC), etc. can be ignored for now.
    return false;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::parse_frs_response_(const uint8_t* /*pkt*/, std::size_t /*n*/) {
    // FRS parsing is handled in fetch_rotation_qpoint_() which actively reads the stream.
    return true;
}

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
bool BNO085<Dev, Irq>::parse_sensor_report_(const uint8_t* pkt, std::size_t n) {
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

template <drivers::spi::TransferDev Dev, BNO085_IrqSource Irq>
BNO085_EulerDeg BNO085<Dev, Irq>::quat_to_euler_deg_(const BNO085_Quat& q) {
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