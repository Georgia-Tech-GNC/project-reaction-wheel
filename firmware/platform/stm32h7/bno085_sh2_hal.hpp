#pragma once

#include <cstddef>
#include <cstdint>

#include "platform/stm32h7/stm32h7_spi_transfer_dev.hpp"

extern "C" {
#include "sh2_hal.h"
}

namespace platform::stm32h7 {

enum class Bno085Sh2HalReadStatus : uint8_t {
    None = 0,
    HintnNotAsserted,
    HeaderSpiFailed,
    HeaderLengthZero,
    HeaderLengthTooSmall,
    HeaderLengthTooLarge,
    BodyHintnNotAsserted,
    BodySpiFailed,
};

class Bno085Sh2Hal {
public:
    struct Config {
        SpiTransferDev* spi;
        GPIO_TypeDef* hintn_port;
        uint16_t hintn_pin;
        GPIO_TypeDef* rst_port;
        uint16_t rst_pin;
        uint32_t io_timeout_ms{500};
        uint32_t reset_hold_ms{20};
        uint32_t reset_release_ms{50};
    };

    explicit Bno085Sh2Hal(const Config& cfg);

    sh2_Hal_t* hal();
    void clearDiagnostics();
    void hardwareReset();
    void debugStartupProbe(uint32_t attempts, uint32_t spacing_ms);
    bool dataReady() const;

    Bno085Sh2HalReadStatus lastReadStatus() const;
    uint8_t lastHeaderByte(std::size_t index) const;
    uint16_t lastTransferLength() const;

    static const char* readStatusToString(Bno085Sh2HalReadStatus status);

private:
    struct HalImpl {
        sh2_Hal_t api;
        SpiTransferDev* spi;
        GPIO_TypeDef* hintn_port;
        uint16_t hintn_pin;
        GPIO_TypeDef* rst_port;
        uint16_t rst_pin;
        uint32_t io_timeout_ms;
        uint32_t reset_hold_ms;
        uint32_t reset_release_ms;
        Bno085Sh2HalReadStatus last_read_status;
        uint8_t last_header[4];
        uint16_t last_transfer_len;
    };

    static HalImpl* from_hal_(sh2_Hal_t* self);

    static int open_(sh2_Hal_t* self);
    static void close_(sh2_Hal_t* self);
    static int read_(sh2_Hal_t* self, uint8_t* buffer, unsigned len, uint32_t* t_us);
    static int write_(sh2_Hal_t* self, uint8_t* buffer, unsigned len);
    static uint32_t get_time_us_(sh2_Hal_t* self);

    static bool hintn_is_asserted_(const HalImpl& impl);
    static void set_reset_(const HalImpl& impl, bool asserted);
    static bool wait_for_hintn_(HalImpl& impl, uint32_t timeout_ms);

    HalImpl impl_{};
};

} // namespace platform::stm32h7
