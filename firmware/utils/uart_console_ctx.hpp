#pragma once
#include "pid.hpp"
#include "rocket_state.hpp"

typedef struct {
  Pid* pid;
  RocketState* rocket_state;
} UartConsoleCtx;