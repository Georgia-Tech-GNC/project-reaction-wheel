#include <cstddef>
#include <cstdint>

namespace drivers {
    struct W25Q32JV_CONSTANTS {
        static inline constexpr uint8_t kAddrBits = 24;
        static inline constexpr uint16_t kPageSize = 256;
        static inline constexpr uint16_t kSectorSize = 4096;
        static inline constexpr uint32_t kCapacityBytes = 4194304;
        static inline constexpr uint16_t kJedecMfr = 0xEF;
        static inline constexpr uint16_t kJedecType = 0x40;
        static inline constexpr uint16_t kJedecCap = 0x16;
    };

    namespace W25Q32JV_INSTRUCTIONS {
        static inline constexpr uint8_t JEDEC_ID = 0x9F; 
        static inline constexpr uint8_t READ_STATUS_1 = 0x05; 
        static inline constexpr uint8_t READ_STATUS_2 = 0x35;
        static inline constexpr uint8_t WRITE_STATUS_2 = 0x31;
        static inline constexpr uint8_t WRITE_ENABLE = 0x06; 
        static inline constexpr uint8_t SECTOR_ERASE_4KB = 0x20; 
        static inline constexpr uint8_t QUAD_PAGE_PROGRAM = 0x32; 
        static inline constexpr uint8_t FAST_READ_QUAD_IO = 0xEB; 
        static inline constexpr uint8_t ENABLE_RESET = 0x66;
        static inline constexpr uint8_t RESET_DEVICE = 0x99; 
    }

    template <drivers::qspi::FlashQspiDev Dev>
    W25Q32JV<Dev>::W25Q32JV(Dev& dev_) : dev(dev_) {}

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::read_jedec_id(uint8_t& mf, uint8_t& id_hi, uint8_t& id_lo) {
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::JEDEC_ID;
        cmd.dir = drivers::qspi::Dir::rx;
        cmd.data_len = 3;
        uint8_t id_out[3];
        if (!dev.exec(cmd, nullptr, id_out, 3, 10)) {
            return false;
        }
        mf = id_out[0];
        id_hi = id_out[1];
        id_lo = id_out[2];
        return true;
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::write_enable() {
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::WRITE_ENABLE;
        return dev.exec(cmd, nullptr, nullptr, 0, 10);
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::is_busy(uint8_t* sr1_out) {
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::READ_STATUS_1;
        cmd.dir = drivers::qspi::Dir::rx;
        cmd.data_len = 1;
        uint8_t sr1_bits;
        if (!dev.exec(cmd, nullptr, &sr1_bits, 1, 10)) {
            return false;
        }
        if (sr1_out != nullptr) {
            *sr1_out = sr1_bits;
        }
        return (sr1_bits & 0x01) != 0;
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::software_reset() {
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::ENABLE_RESET;
        if (!dev.exec(cmd, nullptr, nullptr, 0, 10)) {
            return false;
        }
        cmd.instruction = W25Q32JV_INSTRUCTIONS::RESET_DEVICE;
        return dev.exec(cmd, nullptr, nullptr, 0, 10);
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::initialize() {
        if (is_busy()) {
            return false;
        }
        if (!software_reset()) {
            return false;
        }
        if (!quad_enable()) {
            return false;
        }
        uint8_t mf, id_hi, id_lo;
        if (!read_jedec_id(mf, id_hi, id_lo)) {
            return false;
        }
        return mf == W25Q32JV_CONSTANTS::kJedecMfr && id_hi == W25Q32JV_CONSTANTS::kJedecType && id_lo == W25Q32JV_CONSTANTS::kJedecCap;
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::sector_erase_4k(uint32_t address) {
        if (address % 4096 != 0 || is_busy()) {
            return false;
        }
        if (!write_enable()) {
            return false;
        }
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::SECTOR_ERASE_4KB;
        cmd.has_address = true;
        cmd.address = address;
        return dev.exec(cmd, nullptr, nullptr, 0, 10);
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::quad_page_program(uint32_t address, const uint8_t* data, size_t len) {
        if (len == 0 || len > 256) {
            return false;
        }
        if ((address & 0xFF) + len > 256 || address >= W25Q32JV_CONSTANTS::kCapacityBytes || address + len > W25Q32JV_CONSTANTS::kCapacityBytes) {
            return false;
        }
        if (is_busy()) {
            return false;
        }
        if (!write_enable()) {
            return false;
        }
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::QUAD_PAGE_PROGRAM;
        cmd.has_address = true;
        cmd.address = address;
        cmd.dir = drivers::qspi::Dir::tx;
        cmd.data_len = static_cast<uint32_t>(len);
        return dev.exec(cmd, data, nullptr, len, 10);
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::quad_enable() {
        drivers::qspi::Command read{};
        read.instruction = W25Q32JV_INSTRUCTIONS::READ_STATUS_2;
        read.dir = drivers::qspi::Dir::rx;
        read.data_len = 1;
        uint8_t sr2_bits;
        if (!dev.exec(read, nullptr, &sr2_bits, 1, 10)) {
            return false;
        }
        
        sr2_bits  = sr2_bits | 0b00000010;
        drivers::qspi::Command write{};
        write.instruction = W25Q32JV_INSTRUCTIONS::WRITE_STATUS_2;
        write.dir = drivers::qspi::Dir::tx;
        write.data_len = 1;
        if (!write_enable()) {
            return false;
        }
        return dev.exec(write, &sr2_bits, nullptr, 1, 10);
    }

    template <drivers::qspi::FlashQspiDev Dev>
    bool W25Q32JV<Dev>::fast_read_quad_io(uint32_t address, uint8_t* out, size_t len) {
        if (out == nullptr || len == 0) {
            return false;
        }
        if (address >= W25Q32JV_CONSTANTS::kCapacityBytes || address + len > W25Q32JV_CONSTANTS::kCapacityBytes) {
            return false;
        }
        if (is_busy()) {
            return false;
        }
        address = address << 8;
        address = address | 0xFF;
        drivers::qspi::Command cmd{};
        cmd.instruction = W25Q32JV_INSTRUCTIONS::FAST_READ_QUAD_IO;
        cmd.has_address = true;
        cmd.address = address;
        cmd.address_bits = 32;
        cmd.addr_lines = drivers::qspi::Lines::x4;
        
        cmd.dummy_cycles = 4;

        cmd.dir = drivers::qspi::Dir::rx;
        cmd.data_lines = drivers::qspi::Lines::x4;
        cmd.data_len = static_cast<uint32_t>(len);

        return dev.exec(cmd, nullptr, out, len, 5);
    }
}