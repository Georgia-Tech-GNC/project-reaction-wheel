#pragma once

#include <cstdint>

enum class SdStatus : uint8_t {
    Ok = 0,

    // Call / state errors
    NotInitialized,
    BadParam,
    NotPresent,        // card not inserted (or detect says absent)

    // Media / protocol / transfer errors
    Timeout,
    CrcError,
    IllegalCommand,    // card rejected command / protocol mismatch
    IoError,           // generic read/write failure (e.g., data timeout, write failed)
    WriteProtected,
    Unsupported,       // feature/mode not supported by card or transport
    Busy,              // card/peripheral stuck busy (optional)
};