#pragma once

#include <cstddef>
#include <cstdint>

enum class PreflightConsoleCommand : uint8_t {
    Unknown = 0,
    TareBaro,
    CalibrateImu,
    Status,
    Arm,
    Disarm,
    ReadFaults,
    ClearFaults,
    LineOverflow,
};

/**
 * @brief Incremental parser for newline-delimited preflight console commands.
 *
 * The parser owns line buffering and command normalization. It has no
 * dependency on platform UART/HAL code.
 */
class PreflightConsoleParser {
public:
    bool ingestByte(uint8_t byte, PreflightConsoleCommand& outCommand);
    void reset();

private:
    static constexpr std::size_t kBufferSize = 64;

    char commandBuffer_[kBufferSize]{};
    std::size_t commandLength_{0};
};

const char* preflightConsoleCommandName(PreflightConsoleCommand command);
