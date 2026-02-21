#include "tasks.hpp"
#include "utils/time.hpp"
#include <cstdio>
#include "../modules/storage_flash_log.hpp"
#include "../modules/storage_sd_sink.hpp"

constexpr uint32_t stackSize = 1024;
constexpr UBaseType_t priority = 2;
constexpr uint32_t loggingFrequencyHz = 50;  // Hz per spec
constexpr TickType_t loggingPeriodTicks = frequencyToTickPeriod(loggingFrequencyHz);
constexpr uint32_t postFlightWaitTimeMs = 30000; // ms
constexpr TickType_t postFlightWaitTicks = pdMS_TO_TICKS(postFlightWaitTimeMs);
constexpr uint32_t transferFrequencyHz = 10; // Hz
constexpr TickType_t transferPeriod = frequencyToTickPeriod(transferFrequencyHz);
constexpr size_t TRANSFER_CHUNK_SIZE_BYTES = 512;

StorageFlashLog storageFlashLog;
StorageSdSink storageSdSink;

StorageStatus run_transfer();

void storage_task(void* pvParameters) {
    auto* params = static_cast<StorageTaskParams*>(pvParameters);
    RocketState* rocketState = params->rocketState;
    SemaphoreHandle_t rocketStateMutex = params->rocketStateMutex;
    RocketState localCopy;

    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t landedTick = 0;

    storageFlashLog.init();

    bool landed = false;
    // Logging
    while (!landed) {
        if (!(xSemaphoreTake(rocketStateMutex, pdMS_TO_TICKS(5)) == pdTRUE)) {
            vTaskDelayUntil(&lastWakeTime, loggingPeriodTicks);
            continue;
        }
        localCopy = *rocketState;
        landed = localCopy.state == FlightState::LANDED;
        xSemaphoreGive(rocketStateMutex);
        storageFlashLog.try_append(localCopy);
        vTaskDelayUntil(&lastWakeTime, loggingPeriodTicks);
    }

    landedTick = xTaskGetTickCount();

    // Post-flight wait
    // TODO: Implement checking notification bit
    while (xTaskGetTickCount() - landedTick < postFlightWaitTicks) {
        vTaskDelayUntil(&lastWakeTime, transferPeriod);
    }

    // Transferring
    if (run_transfer() == StorageStatus::ERR) {
        return vTaskSuspend(nullptr);
    }
    
    // Done
    vTaskSuspend(nullptr); 

}

StorageStatus run_transfer() {
    char filename[32];
    snprintf(filename, sizeof(filename), "FLIGHT_%04lu_T%lu.bin", 
             storageFlashLog.get_flight_counter(), xTaskGetTickCount());
    if (storageSdSink.begin(filename) != StorageStatus::OK) {
        return StorageStatus::ERR;
    }

    const uint32_t total_bytes = storageFlashLog.bytes_written();
    uint8_t data[TRANSFER_CHUNK_SIZE_BYTES];
    uint32_t current_address = 0;
    while (current_address < total_bytes) {
        size_t bytes_to_write = total_bytes - current_address;
        if (bytes_to_write > TRANSFER_CHUNK_SIZE_BYTES) {
            bytes_to_write = TRANSFER_CHUNK_SIZE_BYTES;
        }
        if (storageFlashLog.read(current_address, data, bytes_to_write) != StorageStatus::OK) {
            storageSdSink.end();
            return StorageStatus::ERR;
        }
        if (storageSdSink.write(data, bytes_to_write) != StorageStatus::OK) {
            storageSdSink.end();
            return StorageStatus::ERR;
        }
        current_address += static_cast<uint32_t>(bytes_to_write);
    }

    if (storageSdSink.end() != StorageStatus::OK) {
        return StorageStatus::ERR;
    }
    return storageFlashLog.mark_transfer_done();
}

void createStorageTask(StorageTaskParams* params) {
    xTaskCreate(
        storage_task,
        "storage",
        stackSize,
        static_cast<void*>(params),
        priority,
        nullptr
    );
}