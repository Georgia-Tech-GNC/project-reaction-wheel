#pragma once

#include <cstdint>

enum class PreflightCommand : uint8_t {
    Unknown = 0,
    TareBaro,
    TareImu,
    Status,
    Arm,
};

/**
 * @brief Parses a single preflight console command line.
 *
 * @param line Null-terminated input line.
 * @return Parsed preflight command.
 */
PreflightCommand parsePreflightCommand(const char* line);
