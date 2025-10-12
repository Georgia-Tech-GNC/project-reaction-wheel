#pragma once
#include <FreeRTOS.h>
#include <message_buffer.h>
#include <vector>

void createSupervisorTask(*std::vector<MessageBufferHandle_t> buffersToWatch);
void createControlTask(MessageBufferHandle_t supervisorMessageBuffer);
void createImuTask(MessageBufferHandle_t supervisorMessageBuffer);