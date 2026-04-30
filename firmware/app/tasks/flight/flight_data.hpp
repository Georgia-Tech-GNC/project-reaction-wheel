#pragma once

#include <cstdint>

#include "utils/FlightState.hpp"
#include "utils/Quaternion.hpp"
#include "utils/RocketState.hpp"
#include "utils/Vector3.hpp"

/**
 * @brief Initialize the shared flight-data store and its mutex.
 * @return True on success, false on failure.
 */
bool flightDataInit();

/**
 * @brief Copy the current shared RocketState into @p out.
 * @param[out] out Snapshot destination.
 * @return True on success, false on failure.
 */
bool flightDataReadSnapshot(RocketState& out);

/**
 * @brief Publish the current flight state.
 * @param state New flight state.
 * @return True on success, false on failure.
 */
bool flightDataSetFlightState(FlightState state);

/**
 * @brief Read the current published flight state.
 * @param[out] state Current flight state.
 * @return True on success, false on failure.
 */
bool flightDataGetFlightState(FlightState& state);

/**
 * @brief Publish the latest IMU-derived shared state.
 * @param rollRateRadS Latest roll rate.
 * @param attitude Latest attitude quaternion.
 * @param accelMps2 Latest acceleration.
 * @param updateUs Timestamp of the IMU update.
 * @return True on success, false on failure.
 */
bool flightDataUpdateImu(float rollRateRadS,
                         const Quaternion& attitude,
                         const Vector3& accelMps2,
                         uint32_t updateUs);

/**
 * @brief Publish the latest barometer-derived shared state.
 * @param pressurePa Latest pressure.
 * @param temperatureC Latest temperature.
 * @param altitudeM Latest altitude estimate.
 * @param updateUs Timestamp of the barometer update.
 * @return True on success, false on failure.
 */
bool flightDataUpdateBaro(float pressurePa,
                          float temperatureC,
                          float altitudeM,
                          uint32_t updateUs);

/**
 * @brief Publish the latest control and actuator shared state.
 * @param tauCmdNm Commanded body torque.
 * @param tauMaxPrevNm Previous-cycle torque limit used by control.
 * @param motorCurrentCmdA Commanded motor current.
 * @param busVoltageV Latest ESC bus voltage.
 * @param wheelSpeedRadS Latest wheel speed.
 * @param controlDtUs Measured control update interval.
 * @return True on success, false on failure.
 */
bool flightDataUpdateControl(float tauCmdNm,
                             float tauMaxPrevNm,
                             float motorCurrentCmdA,
                             float busVoltageV,
                             float wheelSpeedRadS,
                             uint32_t controlDtUs);
