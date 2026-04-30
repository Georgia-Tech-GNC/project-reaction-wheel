#pragma once

struct Quaternion {
    float attitudeQw{1.0f};
    float attitudeQx{0.0f};
    float attitudeQy{0.0f};
    float attitudeQz{0.0f};
};

float tiltFromBodyXToWorldVerticalDeg(const Quaternion& attitude);
