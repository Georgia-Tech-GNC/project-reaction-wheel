#include "Quaternion.hpp"

#include "constants.hpp"

#include <cmath>

namespace {

float clampUnit(float value) {
    if (value > 1.0f) {
        return 1.0f;
    }

    if (value < -1.0f) {
        return -1.0f;
    }

    return value;
}

} // namespace

float tiltFromBodyXToWorldVerticalDeg(const Quaternion& attitude) {
    const float w = attitude.attitudeQw;
    const float x = attitude.attitudeQx;
    const float y = attitude.attitudeQy;
    const float z = attitude.attitudeQz;
    const float normSquared = (w * w) + (x * x) + (y * y) + (z * z);

    if (normSquared <= 0.0f) {
        return 180.0f;
    }

    const float invNormSquared = 1.0f / normSquared;
    const float verticalComponentOfBodyX =
        2.0f * ((x * z) - (w * y)) * invNormSquared;
    const float tiltRad = std::acos(clampUnit(verticalComponentOfBodyX));

    return tiltRad * (180.0f / constants::kPi);
}
