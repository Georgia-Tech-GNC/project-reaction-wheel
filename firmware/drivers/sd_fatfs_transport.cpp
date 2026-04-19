#include "sd_fatfs_transport.hpp"
#include "sd_types.hpp"

using namespace drivers::sd;

const char* PATH = "log.txt";

SdStatus FatFsTransport::init() {
  // 0 = ok, anything else = error
  if (f_open(&fp, PATH, FA_WRITE))
    return SdStatus::IoError;
  return SdStatus::Ok;
}

SdStatus FatFsTransport::deinit() {
  if (f_close(&fp))
    return SdStatus::IoError;
  return SdStatus::Ok;
}

bool FatFsTransport::is_present() {
  throw "Not implemented!";
}

uint32_t FatFsTransport::block_size_bytes() {
  throw "Not implemented!";
}

uint64_t FatFsTransport::block_count() {
  FILINFO stats;
  if (f_stat(PATH, &stats))
    return -1;
  
  return stats.fsize;
}

SdStatus FatFsTransport::read_blocks(uint32_t lba, uint32_t nblocks, std::span<std::byte> rd) {
  uint32_t bytesRead;
  if (f_read(fp, rd, nblocks, &bytesRead))
    return SdStatus::IoError;

  return SdStatus::Ok;
}

SdStatus FatFsTransport::write_blocks(uint32_t lba, uint32_t nblocks, std::span<const std::byte> wr) {
  uint32_t bytesWritten;
  if (f_write(fp, wr, nblocks, &bytesWritten))
    return SdStatus::IoError;

  if (bytesWritten < nblocks)
    return SdStatus::IoError; // Drive is full

  return SdStatus::Ok;
}