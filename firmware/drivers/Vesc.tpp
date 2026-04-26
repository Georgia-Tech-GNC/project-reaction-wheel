#pragma once

#include <algorithm>
#include <span>
#include <cstdio>

namespace drivers {

template <vesc::Transport Transport, vesc::Spec Spec>
Vesc<Transport, Spec>::Vesc(Transport& transport, Config cfg)
    : transport_(transport), cfg_(cfg) {}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::service_rx() {
    bool updated = false;
    static uint32_t call_count = 0;
    ++call_count;
    
    if ((call_count % 100) == 0) {
        std::printf("[VESC] service_rx: entering (call_count=%lu)\\r\\n", 
                   static_cast<unsigned long>(call_count));
    }

    while (true) {
        std::size_t out_len = 0;
        // std::printf("[VESC] Before break");
        if (!transport_.recv_payload(rx_buf_.data(), rx_buf_.size(), out_len)) {
            break;
        }
        // std::printf("[VESC] After break");

        if (out_len == 0 || out_len > rx_buf_.size()) {
            continue;
        }
        // std::printf("[VESC] After continue");

        const std::span<const uint8_t> payload(rx_buf_.data(), out_len);
        std::printf("[VESC] service_rx: Received payload, cmd_id=0x%02X, len=%lu\\r\\n",
                   static_cast<unsigned>(payload[0]),
                   static_cast<unsigned long>(out_len));

        if (payload[0] == Spec::kFwVersionPacketId) {
            FirmwareInfo parsed{};
            
            if (Spec::parse_fw_version(payload, parsed)) {
                fw_ = parsed;
                fw_updated_ = true;
                updated = true;
            }
        } else if (payload[0] == Spec::kGetValuesPacketId) {
            Values parsed{};
            if (Spec::parse_get_values(payload, parsed)) {
                vals_ = parsed;
                vals_updated_ = true;
                updated = true;
            }
        }
    }

    return updated;
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::request_firmware() {
    const std::size_t len = Spec::build_fw_version(tx_buf_.data(), tx_buf_.size());
    if (len == 0 || len > tx_buf_.size()) {
        return false;
    }

    return transport_.send_payload(std::span<const uint8_t>(tx_buf_.data(), len));
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::request_values() {
    const std::size_t len = Spec::build_get_values(tx_buf_.data(), tx_buf_.size());
    if (len == 0 || len > tx_buf_.size()) {
        return false;
    }

    return transport_.send_payload(std::span<const uint8_t>(tx_buf_.data(), len));
}

template <vesc::Transport Transport, vesc::Spec Spec>
void Vesc<Transport, Spec>::set_current_command(float amps, uint32_t now_ms) {
    cmd_current_A_ = amps;
    last_cmd_ms_ = now_ms;
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::send_current(uint32_t now_ms) {
    float desired = cmd_current_A_;

    if (!armed_ && cfg_.send_zero_when_disarmed) {
        desired = 0.0f;
    }

    if ((now_ms - last_cmd_ms_) > cfg_.command_timeout_ms) {
        desired = 0.0f;
    }

    desired = std::clamp(desired, -cfg_.max_current_A, cfg_.max_current_A);

    const float dt_s = static_cast<float>(now_ms - last_cmd_ms_) / 1000.0f;
    const float max_delta = cfg_.max_slew_A_per_s * dt_s;
    if (cfg_.max_slew_A_per_s > 0.0f) {
        desired = std::clamp(desired, last_sent_A_ - max_delta, last_sent_A_ + max_delta);
    }

    const std::size_t len = Spec::build_set_current(desired, tx_buf_.data(), tx_buf_.size());
    if (len == 0 || len > tx_buf_.size()) {
        return false;
    }

    const bool ok = transport_.send_payload(std::span<const uint8_t>(tx_buf_.data(), len));
    if (ok) {
        last_sent_A_ = desired;
    }
    return ok;
}

template <vesc::Transport Transport, vesc::Spec Spec>
void Vesc<Transport, Spec>::arm() {
    armed_ = true;
}

template <vesc::Transport Transport, vesc::Spec Spec>
void Vesc<Transport, Spec>::disarm() {
    armed_ = false;
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::is_armed() const {
    return armed_;
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::read_firmware(FirmwareInfo& out) {
    out = fw_;
    const bool updated = fw_updated_;
    fw_updated_ = false;
    return updated;
}

template <vesc::Transport Transport, vesc::Spec Spec>
bool Vesc<Transport, Spec>::read_values(Values& out) {
    out = vals_;
    const bool updated = vals_updated_;
    vals_updated_ = false;
    return updated;
}

} // namespace drivers
