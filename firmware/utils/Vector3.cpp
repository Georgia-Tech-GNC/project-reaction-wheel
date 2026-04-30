#include "Vector3.hpp"

#include <cmath>

float magnitude(const Vector3& vector) {
    return std::sqrt(
        (vector.x * vector.x) +
        (vector.y * vector.y) +
        (vector.z * vector.z)
    );
}
