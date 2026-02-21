#pragma once

#include <cstddef>
#include "storage_flash_log.hpp"

class StorageSdSink {

public:
    StorageStatus begin(const char* filename);
    StorageStatus write(const uint8_t* data, size_t n); 
    StorageStatus end();

//Filename policy:
// FLIGHT_%04lu_T%lu.bin using: flight_counter, last-known tick/us value (from RocketState or tick count 
};