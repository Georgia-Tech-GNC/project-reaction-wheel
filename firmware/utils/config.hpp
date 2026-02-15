#pragma once

namespace ControlConfig {
  // PID constants

  constexpr float KP = 0, KI = 0, KD = 0;
  // Unit: Nm
  constexpr float TAU_MAX = 0;
  constexpr float INT_MIN = 0, INT_MAX = 0;

  // Motor mapping constants

  // Torque
  constexpr float KT_NM_PER_A = 0;
  // Hard current limit
  constexpr float I_MAX_A = 0;

  // Wheel speed derating constants

  constexpr float W_SOFT = 0, W_MAX = 0;
};