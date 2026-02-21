#include "storage_flash_log.hpp"
#include <cstring>

StorageStatus StorageFlashLog::init() {
    uint8_t out[sizeof(LogMetadata)];
    if (!flash_driver.fast_read_quad_io(kMetaDataAddr, out, sizeof(LogMetadata))) {
        return StorageStatus::ERR;
    }
    memcpy(&metadata, out, sizeof(LogMetadata));
    if (metadata.log_valid && !metadata.transfer_done) {
        return StorageStatus::PENDING_DATA;
    } else if (metadata.log_valid && metadata.transfer_done) {
        return StorageStatus::OK;
    }
    return StorageStatus::ERR;
}

StorageStatus StorageFlashLog::start_new_log_if_safe() {
    if (metadata.log_valid && !metadata.transfer_done) {
        return StorageStatus::PENDING_DATA;
    }
    metadata.log_valid = 1;
    metadata.transfer_done = 0;
    metadata.bytes_written = 0;
    metadata.dropped_busy = 0;
    metadata.flight_counter++;
    current_write_ptr = LOG_START_ADDRESS;
    // Erase all sectors in the flash, could choose to erase only the first sector and erase as we write, or erase all sectors according to the previous bytes_written value
    for (uint32_t addr = LOG_START_ADDRESS; addr < kFlashCapacityBytes; addr += kSectorSize) {
        if (!flash_driver.sector_erase_4k(addr)) {
            return StorageStatus::ERR;
        }
    }
    return StorageStatus::OK;
}

StorageStatus StorageFlashLog::try_append(const RocketState& rs) {
    if (flash_driver.is_busy()) {
        metadata.dropped_busy++;
        return StorageStatus::BUSY;
    }
    RocketStateFlashHeader header;
    header.seq = metadata.bytes_written / sizeof(RocketState);
    header.payload_len = sizeof(RocketState);
    uint8_t combined_data[sizeof(RocketStateFlashHeader) + sizeof(RocketState)];
    memcpy(combined_data, &header, sizeof(RocketStateFlashHeader));
    memcpy(combined_data + sizeof(RocketStateFlashHeader), &rs, sizeof(RocketState));
    if (!flash_driver.quad_page_program(current_write_ptr, combined_data, sizeof(combined_data))) {
        return StorageStatus::ERR;
    }
    metadata.bytes_written += sizeof(RocketStateFlashHeader) + sizeof(RocketState);
    current_write_ptr += sizeof(RocketStateFlashHeader) + sizeof(RocketState);
    return StorageStatus::OK;
}

StorageStatus StorageFlashLog::seal() {
    uint32_t end_marker = 0x123456789; 

    if (!flash_driver.sector_erase_4k(kMetaDataAddr)) {
        return StorageStatus::ERR;
    }

    if (!flash_driver.quad_page_program(kMetaDataAddr, reinterpret_cast<uint8_t*>(&metadata), sizeof(metadata))) {
        return StorageStatus::ERR;
    }

    return StorageStatus::OK;
}

StorageStatus StorageFlashLog::read(uint32_t offset, uint8_t* dst, size_t n) {
    if (!flash_driver.fast_read_quad_io(offset, dst, n)) {
        return StorageStatus::ERR;
    }
    return StorageStatus::OK;
}

StorageStatus StorageFlashLog::mark_transfer_done() {
    metadata.transfer_done = 1;
    return seal();
}