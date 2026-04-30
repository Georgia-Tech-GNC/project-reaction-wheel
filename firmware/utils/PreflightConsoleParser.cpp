#include "PreflightConsoleParser.hpp"

#include <cctype>
#include <cstring>

namespace {

bool equalsCommand(const char* lhs, const char* rhs) {
    return std::strcmp(lhs, rhs) == 0;
}

void trimAndLowercase(const char* input, char* output, std::size_t outputSize) {
    if ((input == nullptr) || (output == nullptr) || (outputSize == 0u)) {
        return;
    }

    while ((*input != '\0') && std::isspace(static_cast<unsigned char>(*input))) {
        ++input;
    }

    std::size_t end = std::strlen(input);

    while ((end > 0u) &&
           std::isspace(static_cast<unsigned char>(input[end - 1u]))) {
        --end;
    }

    std::size_t length = end;
    if (length >= (outputSize - 1u)) {
        length = outputSize - 1u;
    }

    for (std::size_t i = 0; i < length; ++i) {
        output[i] = static_cast<char>(
            std::tolower(static_cast<unsigned char>(input[i])));
    }

    output[length] = '\0';
}

PreflightConsoleCommand parseLine(const char* line) {
    char normalized[32]{};
    trimAndLowercase(line, normalized, sizeof(normalized));

    if (equalsCommand(normalized, "tare_baro")) {
        return PreflightConsoleCommand::TareBaro;
    }

    if (equalsCommand(normalized, "calibrate_imu")) {
        return PreflightConsoleCommand::CalibrateImu;
    }

    if (equalsCommand(normalized, "status")) {
        return PreflightConsoleCommand::Status;
    }

    if (equalsCommand(normalized, "arm")) {
        return PreflightConsoleCommand::Arm;
    }

    if (equalsCommand(normalized, "disarm")) {
        return PreflightConsoleCommand::Disarm;
    }

    if (equalsCommand(normalized, "read_faults")) {
        return PreflightConsoleCommand::ReadFaults;
    }

    if (equalsCommand(normalized, "clear_faults")) {
        return PreflightConsoleCommand::ClearFaults;
    }

    return PreflightConsoleCommand::Unknown;
}

} // namespace

bool PreflightConsoleParser::ingestByte(uint8_t byte,
                                        PreflightConsoleCommand& outCommand) {
    outCommand = PreflightConsoleCommand::Unknown;

    if ((byte == '\r') || (byte == '\n')) {
        if (commandLength_ == 0u) {
            return false;
        }

        commandBuffer_[commandLength_] = '\0';
        outCommand = parseLine(commandBuffer_);
        reset();
        return true;
    }

    if (commandLength_ < (kBufferSize - 1u)) {
        commandBuffer_[commandLength_] = static_cast<char>(byte);
        ++commandLength_;
        commandBuffer_[commandLength_] = '\0';
        return false;
    }

    reset();
    outCommand = PreflightConsoleCommand::LineOverflow;
    return true;
}

void PreflightConsoleParser::reset() {
    commandLength_ = 0u;
    commandBuffer_[0] = '\0';
}

const char* preflightConsoleCommandName(PreflightConsoleCommand command) {
    switch (command) {
        case PreflightConsoleCommand::TareBaro:
            return "tare_baro";
        case PreflightConsoleCommand::CalibrateImu:
            return "calibrate_imu";
        case PreflightConsoleCommand::Status:
            return "status";
        case PreflightConsoleCommand::Arm:
            return "arm";
        case PreflightConsoleCommand::Disarm:
            return "disarm";
        case PreflightConsoleCommand::ReadFaults:
            return "read_faults";
        case PreflightConsoleCommand::ClearFaults:
            return "clear_faults";
        case PreflightConsoleCommand::LineOverflow:
            return "line_overflow";
        case PreflightConsoleCommand::Unknown:
        default:
            return "unknown";
    }
}
