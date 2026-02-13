#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "sd_types.hpp"
#include "sd_concepts.hpp"

namespace drivers::sd {
  template<drivers::sd::SdTransport Transport>
  class SdBlockDevice {
    public:
      explicit SdBlockDevice(Transport& transport);

      SdStatus init();
      SdStatus deinit();

      bool is_present() const;

      uint32_t block_size_bytes() const;
      uint64_t block_count() const;

      SdStatus read_blocks(uint32_t lba, uint32_t nblocks, std::span<std::byte> out);
      SdStatus write_blocks(uint32_t lba, uint32_t nblocks, std::span<const std::byte> in);

    private:
      Transport* transport;
      bool initialized;

      SdStatus validate_rw_args(uint32_t lba, uint32_t nblocks, size_t buf_bytes) const;
  };
}

#include "sd_block_device.tpp"