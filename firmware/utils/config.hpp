#pragma once

namespace ControlConfig {
  // PID constants

  constexpr float KP, KI, KD;
  // Unit: Nm
  constexpr float TAU_MAX;
  constexpr float INT_MIN, INT_MAX;

  // Motor mapping constants

  // Torque
  constexpr float KT_NM_PER_A;
  // Hard current limit
  constexpr float I_MAX_A;

  // Wheel speed derating constants

  constexpr float W_SOFT, W_MAX;
};