#include "platform/stm32h7/bno085_sh2_hal.hpp"

#include <cstdio>

namespace platform::stm32h7 {

Bno085Sh2Hal::Bno085Sh2Hal(const Config& cfg) {
    impl_.api.open = &Bno085Sh2Hal::open_;
    impl_.api.close = &Bno085Sh2Hal::close_;
    impl_.api.read = &Bno085Sh2Hal::read_;
    impl_.api.write = &Bno085Sh2Hal::write_;
    impl_.api.getTimeUs = &Bno085Sh2Hal::get_time_us_;
    impl_.spi = cfg.spi;
    impl_.hintn_port = cfg.hintn_port;
    impl_.hintn_pin = cfg.hintn_pin;
    impl_.rst_port = cfg.rst_port;
    impl_.rst_pin = cfg.rst_pin;
    impl_.io_timeout_ms = cfg.io_timeout_ms;
    impl_.reset_hold_ms = cfg.reset_hold_ms;
    impl_.reset_release_ms = cfg.reset_release_ms;
    clearDiagnostics();
}

sh2_Hal_t* Bno085Sh2Hal::hal() {
    return &impl_.api;
}

void Bno085Sh2Hal::hardwareReset() {
    set_reset_(impl_, false);
    impl_.spi->delay_ms(impl_.reset_release_ms);
    set_reset_(impl_, true);
    impl_.spi->delay_ms(impl_.reset_hold_ms);
    set_reset_(impl_, false);
    impl_.spi->delay_ms(impl_.reset_release_ms);
}

void Bno085Sh2Hal::debugStartupProbe(uint32_t attempts, uint32_t spacing_ms) {
    if ((impl_.spi == nullptr) || (attempts == 0U)) {
        return;
    }

    uint8_t header[4]{0, 0, 0, 0};
    for (uint32_t i = 0; i < attempts; ++i) {
        const bool ready = wait_for_hintn_(impl_, impl_.io_timeout_ms);
        if (!ready) {
            std::printf("[BNO085] Probe: read#%lu wait timeout\r\n",
                        static_cast<unsigned long>(i + 1U));
        } else {
            const bool ok = impl_.spi->transfer(nullptr, header, sizeof(header));
            std::printf("[BNO085] Probe: read#%lu spi=%u hdr=%02X %02X %02X %02X\r\n",
                        static_cast<unsigned long>(i + 1U),
                        static_cast<unsigned>(ok),
                        static_cast<unsigned>(header[0]),
                        static_cast<unsigned>(header[1]),
                        static_cast<unsigned>(header[2]),
                        static_cast<unsigned>(header[3]));
        }

        if ((i + 1U) < attempts) {
            impl_.spi->delay_ms(spacing_ms);
        }
    }
}

void Bno085Sh2Hal::clearDiagnostics() {
    impl_.last_read_status = Bno085Sh2HalReadStatus::None;
    impl_.last_header[0] = 0;
    impl_.last_header[1] = 0;
    impl_.last_header[2] = 0;
    impl_.last_header[3] = 0;
    impl_.last_transfer_len = 0;
}

Bno085Sh2HalReadStatus Bno085Sh2Hal::lastReadStatus() const {
    return impl_.last_read_status;
}

uint8_t Bno085Sh2Hal::lastHeaderByte(std::size_t index) const {
    return (index < 4U) ? impl_.last_header[index] : 0U;
}

uint16_t Bno085Sh2Hal::lastTransferLength() const {
    return impl_.last_transfer_len;
}

const char* Bno085Sh2Hal::readStatusToString(Bno085Sh2HalReadStatus status) {
    switch (status) {
        case Bno085Sh2HalReadStatus::None: return "none";
        case Bno085Sh2HalReadStatus::HintnNotAsserted: return "hintn_not_asserted";
        case Bno085Sh2HalReadStatus::HeaderSpiFailed: return "header_spi_failed";
        case Bno085Sh2HalReadStatus::HeaderLengthZero: return "header_length_zero";
        case Bno085Sh2HalReadStatus::HeaderLengthTooSmall: return "header_length_too_small";
        case Bno085Sh2HalReadStatus::HeaderLengthTooLarge: return "header_length_too_large";
        case Bno085Sh2HalReadStatus::BodyHintnNotAsserted: return "body_hintn_not_asserted";
        case Bno085Sh2HalReadStatus::BodySpiFailed: return "body_spi_failed";
        default: return "unknown";
    }
}

bool Bno085Sh2Hal::dataReady() const {
    return hintn_is_asserted_(impl_);
}

Bno085Sh2Hal::HalImpl* Bno085Sh2Hal::from_hal_(sh2_Hal_t* self) {
    return reinterpret_cast<HalImpl*>(self);
}

int Bno085Sh2Hal::open_(sh2_Hal_t* self) {
    HalImpl* impl = from_hal_(self);
    if ((impl == nullptr) || (impl->spi == nullptr)) {
        return -1;
    }

    impl->last_read_status = Bno085Sh2HalReadStatus::None;
    impl->last_transfer_len = 0;
    std::printf("[BNO085] Trace:hal open enter\r\n");

    const bool initial_hintn = hintn_is_asserted_(*impl);
    std::printf("[BNO085] Trace:hal open hintn_initial=%u\r\n",
                static_cast<unsigned>(initial_hintn));

    if (initial_hintn) {
        const uint32_t settle_ms = (impl->reset_release_ms > 5U) ? impl->reset_release_ms : 5U;
        impl->spi->delay_ms(settle_ms);
    }

    bool saw_release = !hintn_is_asserted_(*impl);
    if (!saw_release) {
        for (uint32_t waited = 0; waited < impl->io_timeout_ms; ++waited) {
            if (!hintn_is_asserted_(*impl)) {
                saw_release = true;
                break;
            }
            impl->spi->delay_ms(1);
        }
    }

    bool ready = false;
    if (saw_release) {
        ready = wait_for_hintn_(*impl, impl->io_timeout_ms);
    }

    std::printf("[BNO085] Trace:hal open release=%u ready=%u\r\n",
                static_cast<unsigned>(saw_release),
                static_cast<unsigned>(ready));
    return ready ? 0 : -1;
}

void Bno085Sh2Hal::close_(sh2_Hal_t* self) {
    (void)self;
}

int Bno085Sh2Hal::read_(sh2_Hal_t* self, uint8_t* buffer, unsigned len, uint32_t* t_us) {
    HalImpl* impl = from_hal_(self);
    if ((impl == nullptr) || (impl->spi == nullptr) || (buffer == nullptr) || (len < 4U)) {
        return 0;
    }

    static uint32_t read_calls = 0;
    ++read_calls;

    impl->last_read_status = Bno085Sh2HalReadStatus::None;
    impl->last_transfer_len = 0;

    if (!hintn_is_asserted_(*impl)) {
        impl->last_read_status = Bno085Sh2HalReadStatus::HintnNotAsserted;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu hintn not asserted\r\n",
                        static_cast<unsigned long>(read_calls));
        }
        return 0;
    }

    if (t_us != nullptr) {
        *t_us = get_time_us_(self);
    }

    if (!impl->spi->transfer(nullptr, buffer, 4U)) {
        impl->last_read_status = Bno085Sh2HalReadStatus::HeaderSpiFailed;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu header spi failed\r\n",
                        static_cast<unsigned long>(read_calls));
        }
        return 0;
    }

    impl->last_header[0] = buffer[0];
    impl->last_header[1] = buffer[1];
    impl->last_header[2] = buffer[2];
    impl->last_header[3] = buffer[3];

    const uint16_t packet_len = static_cast<uint16_t>(
        (static_cast<uint16_t>(buffer[0]) |
         (static_cast<uint16_t>(buffer[1]) << 8)) & 0x7FFFu);
    impl->last_transfer_len = packet_len;

    if (packet_len == 0U) {
        impl->last_read_status = Bno085Sh2HalReadStatus::HeaderLengthZero;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu hdr=%02X %02X %02X %02X len=0\r\n",
                        static_cast<unsigned long>(read_calls),
                        static_cast<unsigned>(impl->last_header[0]),
                        static_cast<unsigned>(impl->last_header[1]),
                        static_cast<unsigned>(impl->last_header[2]),
                        static_cast<unsigned>(impl->last_header[3]));
        }
        return 0;
    }

    if (packet_len < 4U) {
        impl->last_read_status = Bno085Sh2HalReadStatus::HeaderLengthTooSmall;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu len too small=%u\r\n",
                        static_cast<unsigned long>(read_calls),
                        static_cast<unsigned>(packet_len));
        }
        return 0;
    }

    if (packet_len > len) {
        impl->last_read_status = Bno085Sh2HalReadStatus::HeaderLengthTooLarge;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu hdr=%02X %02X %02X %02X len=%u cap=%u\r\n",
                        static_cast<unsigned long>(read_calls),
                        static_cast<unsigned>(impl->last_header[0]),
                        static_cast<unsigned>(impl->last_header[1]),
                        static_cast<unsigned>(impl->last_header[2]),
                        static_cast<unsigned>(impl->last_header[3]),
                        static_cast<unsigned>(packet_len),
                        static_cast<unsigned>(len));
        }
        return 0;
    }

    if (!hintn_is_asserted_(*impl)) {
        impl->last_read_status = Bno085Sh2HalReadStatus::BodyHintnNotAsserted;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu body hintn not asserted len=%u\r\n",
                        static_cast<unsigned long>(read_calls),
                        static_cast<unsigned>(packet_len));
        }
        return 0;
    }

    if (!impl->spi->transfer(nullptr, buffer, packet_len)) {
        impl->last_read_status = Bno085Sh2HalReadStatus::BodySpiFailed;
        if (read_calls <= 8U) {
            std::printf("[BNO085] Trace:hal read#%lu body spi failed len=%u\r\n",
                        static_cast<unsigned long>(read_calls),
                        static_cast<unsigned>(packet_len));
        }
        return 0;
    }

    if (read_calls <= 8U) {
        std::printf("[BNO085] Trace:hal read#%lu ok len=%u hdr=%02X %02X %02X %02X\r\n",
                    static_cast<unsigned long>(read_calls),
                    static_cast<unsigned>(packet_len),
                    static_cast<unsigned>(buffer[0]),
                    static_cast<unsigned>(buffer[1]),
                    static_cast<unsigned>(buffer[2]),
                    static_cast<unsigned>(buffer[3]));
    }

    return static_cast<int>(packet_len);
}

int Bno085Sh2Hal::write_(sh2_Hal_t* self, uint8_t* buffer, unsigned len) {
    HalImpl* impl = from_hal_(self);
    if ((impl == nullptr) || (impl->spi == nullptr) || (buffer == nullptr) || (len == 0U)) {
        return 0;
    }

    static uint32_t write_calls = 0;
    ++write_calls;
    if (write_calls <= 8U) {
        std::printf("[BNO085] Trace:hal write#%lu len=%u first=%02X\r\n",
                    static_cast<unsigned long>(write_calls),
                    static_cast<unsigned>(len),
                    static_cast<unsigned>(buffer[0]));
    }

    return impl->spi->transfer(buffer, nullptr, len) ? static_cast<int>(len) : 0;
}

uint32_t Bno085Sh2Hal::get_time_us_(sh2_Hal_t* /*self*/) {
    return HAL_GetTick() * 1000U;
}

bool Bno085Sh2Hal::hintn_is_asserted_(const HalImpl& impl) {
    return HAL_GPIO_ReadPin(impl.hintn_port, impl.hintn_pin) == GPIO_PIN_RESET;
}

void Bno085Sh2Hal::set_reset_(const HalImpl& impl, bool asserted) {
    HAL_GPIO_WritePin(impl.rst_port,
                      impl.rst_pin,
                      asserted ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool Bno085Sh2Hal::wait_for_hintn_(HalImpl& impl, uint32_t timeout_ms) {
    for (uint32_t waited = 0; waited < timeout_ms; ++waited) {
        if (hintn_is_asserted_(impl)) {
            return true;
        }
        impl.spi->delay_ms(1);
    }
    return false;
}

} // namespace platform::stm32h7
