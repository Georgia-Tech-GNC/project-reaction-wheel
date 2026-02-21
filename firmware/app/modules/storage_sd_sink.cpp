#include "storage_sd_sink.hpp"

StorageStatus StorageSdSink::begin(const char* filename) {
    return StorageStatus::OK;
}

StorageStatus StorageSdSink::write(const uint8_t* data, size_t n) {
    return StorageStatus::OK;
}

StorageStatus StorageSdSink::end() {
    return StorageStatus::OK;
}