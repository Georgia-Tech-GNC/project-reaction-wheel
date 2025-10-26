#pragma once
#include <FreeRTOS.h>
#include <message_buffer.h>
#include <vector>

typedef struct {
  bool control;
  bool imu;
} SupervisorHeartbeats;

void createSupervisorTask(SupervisorHeartbeats* heartbeats, SemaphoreHandle_t* heartbeatMutex);
void createControlTask(MessageBufferHandle_t supervisorMessageBuffer);
void createImuTask(MessageBufferHandle_t supervisorMessageBuffer);