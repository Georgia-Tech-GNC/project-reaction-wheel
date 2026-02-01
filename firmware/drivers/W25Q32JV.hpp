#ifndef W25Q32JV_HPP
#define W25Q32JV_HPP
#endif

#include <iostream>
class W25Q32JV {

    enum REG_ADDR {
        JEDEC_ID = 0x9F, 
        READ_STATUS_1 = 0x05, 
        WRITE_ENABLE = 0x06, 
        SECTOR_ERASE_4KB = 0x20, 
        QUAD_PAGE_PROGRAM = 0x32, 
        FAST_READ_QUAD_IO = 0xEB, 
        ENABLE_RESET = 0x66,
        RESET_DEVICE = 0x99 
    };

    private :
        const int kAddrBits = 24;
        const int kPageSize = 256;
        const int kSectorSize = 4096;
        const int kCapacityBits = 4 * 1024 * 1024;
        const uint16_t kJedecMfr = 0xEF;
        const uint16_t kJedecType = 0x40;
        const uint16_t kJedecCap = 0x16;


    public:
        explicit W25Q32JV(QspiDev& dev); 
        bool read_jedec_id(uint8_t& mf, uint8_t& id_hi, uint8_t& id_lo); 
        bool is_busy(uint8_t* sr1_out = nullptr);
        bool write_enable(); 
        bool sector_erase_4k(uint32_t address); 
        bool quad_page_program(uint32_t address, const uint8_t* data, size_t len); 
        bool fast_read_quad_io(uint32_t address, uint8_t* out, size_t len); 
        bool software_reset(); 
        bool initialize(); 
        
};

