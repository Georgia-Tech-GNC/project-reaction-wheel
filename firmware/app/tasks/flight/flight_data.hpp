#pragma once

#include <cstdint>

#include "utils/FlightState.hpp"
#include "utils/RocketState.hpp"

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
 * @param rollDeg Latest roll angle.
 * @param pitchDeg Latest pitch angle.
 * @param yawDeg Latest yaw angle.
 * @param updateUs Timestamp of the IMU update.
 * @return True on success, false on failure.
 */
bool flightDataUpdateImu(float rollRateRadS,
                         float rollDeg,
                         float pitchDeg,
                         float yawDeg,
                         uint32_t updateUs);

/**
 * @brief Publish the latest barometer-derived shared state.
 * @param pressurePa Latest pressure.
 * @param temperatureC Latest temperature.
 * @param altitudeM Latest altitude estimate.
 * @param maxAltitudeM Latest running max altitude.
 * @param updateUs Timestamp of the barometer update.
 * @return True on success, false on failure.
 */
bool flightDataUpdateBaro(float pressurePa,
                          float temperatureC,
                          float altitudeM,
                          float maxAltitudeM,
                          uint32_t updateUs);

/**
 * @brief Publish the latest control and actuator shared state.
 * @param tauCmdNm Commanded body torque.
 * @param tauMaxPrevNm Previous-cycle torque limit used by control.
 * @param motorCurrentCmdA Commanded motor current.
 * @param busVoltageV Latest ESC bus voltage.
 * @param wheelSpeedRadS Latest wheel speed.
 * @param controlDtUs Measured control update interval.
 * @param controlStartUs Timestamp of the control cycle start.
 * @return True on success, false on failure.
 */
bool flightDataUpdateControl(float tauCmdNm,
                             float tauMaxPrevNm,
                             float motorCurrentCmdA,
                             float busVoltageV,
                             float wheelSpeedRadS,
                             uint32_t controlDtUs,
                             uint32_t controlStartUs);
