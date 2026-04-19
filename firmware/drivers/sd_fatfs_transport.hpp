#include "sd_types.hpp"
#include <span>
#include <cstdint>
#include "../thirdparty/fatfs/ff.h"

namespace drivers::sd {
  class FatFsTransport {
      FIL fp;
    
    public:
      SdStatus init();
      SdStatus deinit();
      bool is_present();

      uint32_t block_size_bytes();
      uint64_t block_count();

      SdStatus read_blocks(uint32_t lba, uint32_t nblocks, std::span<std::byte> rd);
      SdStatus write_blocks(uint32_t lba, uint32_t nblocks, std::span<const std::byte> wr);
  };
}