#pragma once

typedef struct {
  float kp;
  float ki;
  float kd;

  float min_output;
  float max_output;

  float integral;
  float last_error;
} Pid;

const Pid PID_DEFAULTS = {
  .kp = 1.0f,
  .ki = 0.0f,
  .kd = 0.0f,
  .min_output = -100.0f,
  .max_output = 100.0f,
  .integral = 0.0f,
  .last_error = 0.0f,
};