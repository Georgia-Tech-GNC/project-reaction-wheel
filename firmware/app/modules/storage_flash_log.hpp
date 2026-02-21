#pragma once

#include <cstddef>
#include <cstdint>
#include "RocketState.hpp"
#include "drivers/qspi_concepts.hpp"
#include "drivers/W25Q32JV.hpp"

enum class StorageStatus { OK, BUSY, ERR, PENDING_DATA };

struct DummyQspiDev {
    bool exec(const drivers::qspi::Command& cmd, const uint8_t* tx, uint8_t* rx, std::size_t len, uint32_t timeout_ms) {
        (void)cmd; (void)tx; (void)rx; (void)len; (void)timeout_ms;
        return true;
    }
};

struct LogMetadata {
    uint8_t  log_valid;
    uint8_t  transfer_done;
    uint32_t flight_counter;
    uint32_t bytes_written;
    uint32_t dropped_busy;
};

struct RocketStateFlashHeader {
    uint32_t magic;
    uint8_t  version;
    uint32_t seq;
    uint16_t payload_len;
};

class StorageFlashLog {
public:
    StorageFlashLog() : 
        metadata{}, 
        current_write_ptr{0}, 
        dev{}, 
        flash_driver(dev)
    {}

    static constexpr uint32_t kMetaDataAddr = 0u;
    static constexpr uint32_t kSectorSize   = 4096u;
    static constexpr uint32_t kPageSize     = 256u;
    static constexpr uint32_t kFlashCapacityBytes = 4194304u;
    static constexpr uint32_t LOG_START_ADDRESS = kSectorSize;

    StorageStatus init();
    StorageStatus start_new_log_if_safe();
    StorageStatus try_append(const RocketState& rs);
    StorageStatus seal();
    StorageStatus read(uint32_t offset, uint8_t* dst, size_t n);

    StorageStatus mark_transfer_done();
    bool has_pending_log() const { return metadata.log_valid && !metadata.transfer_done; }
    uint32_t bytes_written() const { return metadata.bytes_written; }
    uint32_t get_flight_counter() const { return metadata.flight_counter; }
    uint32_t get_dropped_busy() const { return metadata.dropped_busy; }
    uint32_t get_current_write_ptr() const { return current_write_ptr; }

private:
    LogMetadata metadata;
    uint32_t current_write_ptr;
    DummyQspiDev dev;
    drivers::W25Q32JV<DummyQspiDev> flash_driver;
};

