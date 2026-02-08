#pragma once

#include "drivers/qspi_concepts.hpp"

namespace drivers {

template <drivers::qspi::FlashQspiDev Dev> class W25Q32JV {
private:
  Dev &dev;
  bool quad_enable();
  bool write_enable();

public:
  explicit W25Q32JV(Dev& dev);
  bool read_jedec_id(uint8_t& mf, uint8_t& id_hi, uint8_t& id_lo);
  bool is_busy(uint8_t* sr1_out = nullptr);
  bool sector_erase_4k(uint32_t address);
  bool quad_page_program(uint32_t address, const uint8_t* data, size_t len);
  bool fast_read_quad_io(uint32_t address, uint8_t* out, size_t len);
  bool software_reset();
  bool initialize();
};
}  // namespace drivers

#include "W25Q32JV.tpp"
