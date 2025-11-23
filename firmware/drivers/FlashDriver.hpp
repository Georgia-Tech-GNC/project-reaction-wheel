#ifndef FLASH_DRIVER_HPP
#define FLASH_DRIVER_HPP

#include "stm32h7xx_hal.h"
#include <cstdint>

/**
 * @brief Driver for the Winbond W25Q64JV 64-Mbit (8-MB) Quad SPI NOR Flash.
 *
 * Provides non-blocking read, write, and erase operations using the STM32
 * QuadSPI peripheral. The caller must check isBusy() before issuing new commands.
 */
class FlashDriver {
public:
    /**
     * @brief Construct a new FlashDriver.
     * @param hqspi Pointer to configured QSPI handle.
     * @param csPort GPIO port for chip select (active low).
     * @param csPin  GPIO pin for chip select.
     */
    FlashDriver(QSPI_HandleTypeDef* hqspi, GPIO_TypeDef* csPort, uint16_t csPin);

    /**
     * @brief Initialize the flash and verify its JEDEC ID.
     * Must be called once before other operations.
     * @return true if initialization succeeds.
     */
    bool initialize();

    /**
     * @brief Read bytes starting at the specified 24-bit address.
     * Uses the Fast Read Quad I/O command (4-line data phase).
     * @param address  Start address (0x000000–0x7FFFFF).
     * @param buffer   Destination buffer in RAM.
     * @param length   Number of bytes to read.
     * @return true if the read operation completes successfully.
     */
    bool readData(uint32_t address, uint8_t* buffer, uint32_t length);

    /**
     * @brief Program bytes into flash memory.
     * The target region must be erased before writing.
     * @param address  Start address to write.
     * @param buffer   Source data buffer.
     * @param length   Number of bytes to write (split internally by page if needed).
     * @return true if the command is accepted.
     */
    bool writeData(uint32_t address, const uint8_t* buffer, uint32_t length);

    /**
     * @brief Erase a 4-KB sector containing the specified address.
     * Sets all bits in that sector to 1 (0xFF).
     * @param address Any address within the sector to erase.
     * @return true if the command is accepted.
     */
    bool eraseSector(uint32_t address);

    /**
     * @brief Read the manufacturer, memory type, and capacity IDs.
     * @param manufacturer  Output byte for manufacturer ID.
     * @param memoryType    Output byte for memory type.
     * @param capacity      Output byte for capacity code.
     * @return true if the ID is read successfully.
     */
    bool readJedecID(uint8_t& manufacturer, uint8_t& memoryType, uint8_t& capacity);

    /**
     * @brief Check if the device is busy with a write or erase operation.
     * Reads the status register’s WIP bit.
     * @return true if busy, false if ready.
     */
    bool isBusy();

   

private:

    QSPI_HandleTypeDef* hqspi; ///< QSPI handle from HAL
    GPIO_TypeDef* csPort;      ///< GPIO port for chip select
    uint16_t csPin;            ///< GPIO pin for chip select

    // JEDEC command opcodes (subset used in Quad mode)
    static constexpr uint8_t CMD_READ_JEDEC_ID = 0x9F;
    static constexpr uint8_t CMD_WRITE_ENABLE  = 0x06;
    static constexpr uint8_t CMD_PAGE_PROGRAM  = 0x32;  // Quad Input Page Program
    static constexpr uint8_t CMD_SECTOR_ERASE  = 0x20;  // 4-KB erase
    static constexpr uint8_t CMD_READ_STATUS1  = 0x05;
    static constexpr uint8_t CMD_FAST_READ_QIO = 0xEB;  // Fast Read Quad I/O
    static constexpr uint8_t STATUS_WIP_BIT    = 0x01;

     enum class REG_ADDRESS : uint8_t{
        MANUFACTURER_ID = 0x90,
        MEMORY_TYPE_ID = 0x40,
        CAPACITY_ID = 0x17
    };

    // Internal helpers
    void writeEnable();
    uint8_t readStatusRegister();
    void sendCommand(uint8_t cmd, uint32_t address = 0, uint32_t dummyCycles = 0,
                     uint32_t dataMode = QSPI_DATA_NONE);
};

#endif // FLASH_DRIVER_HPP