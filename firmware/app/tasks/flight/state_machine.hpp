#pragma once

#include <cstdint>

/**
 * @brief Initialize the flight state machine and publish Idle.
 * @return True on success, false on failure.
 */
bool stateMachineInit();

/**
 * @brief Update flight-state transitions driven by IMU data.
 * @param accelMagnitudeG Latest acceleration magnitude in g.
 * @param tiltDeg Latest tilt off vertical in degrees.
 * @return True on success, false on failure.
 */
bool updateFlightStateFromImu(float accelMagnitudeG, float tiltDeg);

/**
 * @brief Update flight-state transitions driven by barometer data.
 * @param altitudeM Latest pad-relative altitude in meters.
 * @return True on success, false on failure.
 */
bool updateFlightStateFromBaro(float altitudeM);

/**
 * @brief Arm the vehicle from an operator/supervisor command.
 * @return True on success, false on failure.
 */
bool armFromSupervisor();

/**
 * @brief Disarm the vehicle from an operator/supervisor command.
 * @return True on success, false on failure.
 */
bool disarmFromSupervisor();

/**
 * @brief Force the state machine into NoControl from supervisor fault handling.
 * @return True on success, false on failure.
 */
bool forceNoControlFromSupervisor();
