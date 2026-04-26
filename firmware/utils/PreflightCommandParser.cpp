#include "PreflightCommandParser.hpp"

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

} // namespace

PreflightCommand parsePreflightCommand(const char* line) {
    char normalized[32]{};
    trimAndLowercase(line, normalized, sizeof(normalized));

    if (equalsCommand(normalized, "tare_baro")) {
        return PreflightCommand::TareBaro;
    }

    if (equalsCommand(normalized, "tare_imu")) {
        return PreflightCommand::TareImu;
    }

    if (equalsCommand(normalized, "status")) {
        return PreflightCommand::Status;
    }

    if (equalsCommand(normalized, "arm")) {
        return PreflightCommand::Arm;
    }

    return PreflightCommand::Unknown;
}
