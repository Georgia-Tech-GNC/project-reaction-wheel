#pragma once

#include <cstdint>

namespace cfg {

namespace task {
inline constexpr uint32_t controlHz = 100;
inline constexpr uint32_t imuHz = 100;
inline constexpr uint32_t baroHz = 50;
inline constexpr uint32_t supervisorHz = 10;

inline constexpr uint32_t controlStackWords = 1024;
inline constexpr uint32_t imuStackWords = 3072;
inline constexpr uint32_t baroStackWords = 2048;
inline constexpr uint32_t supervisorStackWords = 1024;

inline constexpr uint32_t controlPriority = 2;
inline constexpr uint32_t imuPriority = 3;
inline constexpr uint32_t baroPriority = 2;
inline constexpr uint32_t supervisorPriority = 1;

inline constexpr uint32_t sensorInitRetryMs = 1000;
inline constexpr uint32_t supervisorFreshMs = 100;
} // namespace task

namespace console {
inline constexpr uint32_t rxTimeoutMs = 0;
inline constexpr uint32_t txTimeoutMs = 100;
} // namespace console

namespace bno {
inline constexpr uint32_t reportIntervalUs = 10000;
inline constexpr uint32_t maxPacketsPerService = 8;
} // namespace bno

namespace baro {
inline constexpr float altitudeScaleHeightM = 44330.0f;
inline constexpr float altitudePressureExponent = 0.190294957f;
} // namespace baro

namespace imu {
inline constexpr float gyroWindowSpreadLimitRadS = 0.05f;
inline constexpr float accelWindowSpreadLimitMps2 = 0.30f;
inline constexpr float accelMagnitudeMinMps2 = 8.8f;
inline constexpr float accelMagnitudeMaxMps2 = 10.8f;
inline constexpr float gyroConvergenceDeltaRadS = 0.01f;
inline constexpr float accelConvergenceDeltaMps2 = 0.10f;
} // namespace imu

namespace fsm {
inline constexpr float launchAccelG = 2.0f;
inline constexpr uint32_t launchCount = 5;
inline constexpr float unsafeTiltDeg = 45.0f;
inline constexpr uint32_t unsafeTiltCount = 12;
inline constexpr float apogeeDropM = 8.0f;
inline constexpr float apogeeEnableM = 100.0f;
inline constexpr uint32_t apogeeCount = 6;
inline constexpr float landedWindowM = 2.0f;
inline constexpr uint32_t landedCount = 150;
} // namespace fsm

} // namespace cfg
