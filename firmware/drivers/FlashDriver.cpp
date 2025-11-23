#include "FlashDriver.hpp"
#include <iostream>
using namespace std;

FlashDriver::FlashDriver(QSPI_HandleTypeDef* hqspi, GPIO_TypeDef* csPort, uint16_t csPin) :sqiRef(hsqi), csPort(csPort), csPin(csPin) {};

bool FlashDriver::initialize() {
    uint8_t rxBuffer[3] = {0};
    sendCommand(CMD_READ_JEDEC_ID);

    if(HAL_QSPI_Receive(&hqspi, rxBuffer, HAL_MAX_DELAY) != HAL_OK) {
        return false;
    }
    uint8_t manufacturer = rxBuffer[0];
    uint8_t memoryType = rxBuffer[1];
    uint8_t capacity = rxBuffer[2];
    bool result = readJedecID(manufacturer, memoryType, capacity);
    return result;
}

bool FlashDriver::readData(uint32_t address, uint8_t* buffer, uint32_t length) {
    //Probably should use sendCommand(CMD_FAST_READ_QIO, address, 6, QSPI_DATA_4_LINES), but we are missing parameters I believe
    QSPI_CommandTypeDef s_command;

    s_command.Instruction = CMD_FAST_READ_QIO;
    s_command.InstructionMode = QSPI_INSTRUCTION_1_LINE;   

    s_command.Address = address;
    s_command.AddressMode = QSPI_ADDRESS_4_LINES;
    s_command.AddressSize = QSPI_ADDRESS_24_BITS;

    s_command.DummyCycles = 6;
    s_command.NbData = length;
    s_command.DataMode = QSPI_DATA_4_LINES;

    if(HAL_QSPI_Command(&hqspi, buffer, HAL_MAX_DELAY) != HAL_OK) {
        return false;
    }

    if(HAL_QSPI_Receive(&hqspi, buffer, HAL_MAX_DELAY) != HAL_OK) {
        return false;
    }
    return true;
}

void FlashDriver::writeEnable() {
    sendCommand(CMD_WRITE_ENABLE);
}

bool FlashDriver::isBusy() {
    sendCommand(CMD_READ_STATUS1);
    uint8_t status = readStatusRegister();
    uint8_t mask = 0b00000001;
    int result = status & mask;
    return result == 1;
}

bool FlashDriver::eraseSector(uint32_t address) {
    writeEnable();
    QSPI_CommandTypeDef s_command;
    s_command.Instruction = CMD_SECTOR_ERASE
    s_command.InstructionMode = QSPI_INSTRUCTION_1_LINE; 

    s_command.Address = address;
    s_command.AddressSize = QSPI_ADDRESS_24_BITS;

    s_command.DataMode = QSPI_DATA_NONE;
    s_command.DummyCycles = 0;

    if(HAL_QSPI_Command(&hqspi, s_command, HAL_MAX_DELAY) != HAL_OK) {
        return false;
    }

    return true;
}

bool FlashDriver::writeData(uint32_t address, const uint8_t* buffer, uint32_t length) {
    uint32_t currentAddr = address;
    const uint8_t* currentPtr = buffer;
    uint32_t bytesRemaining = length;
    while (bytesRemaining > 0) {
        uint32_t bytesInPage = 256 - (currentAddr % 256);
        uint32_t writeSize = (bytesRemaining < bytesInPage) ? bytesRemaining : bytesInPage;

        if (currentAddr != address) {
            while (isBusy()) {
                HAL_WAIT(1);
            }
        }

        writeEnable();

        sendCommand(CMD_PAGE_PROGRAM, currentAddr, 0, QSPI_DATA_4_LINES);
        if(HAL_QSPI_TRANSMIT(&hqspi, currentPtr, HAL_MAX_DELAY) != HAL_OK){
            return false;
        }
        currentAddr += writeSize;
        currentPtr += writeSize;
        bytesRemaining -= writeSize;
    }

    return true;
}

bool FlashDriver::readJedecID(uint8_t& manufacturer, uint8_t& memoryType, uint8_t& capacity) {
    if(manufacturer != static_cast<uint8_t>(REG_ADDRESS::MANUFACTURER_ID)) {
        cout << "Manufactured ID mismatch" << endl;
        return false;
    } 
    
    if(memoryType != static_cast<uint8_t>(REG_ADDRESS::MEMORY_TYPE_ID)) {
        cout << "Memory Type ID mistmatch" << endl;
        return false;
    }

    if(capacity != static_cast<uint8_t>(REG_ADDRESS::CAPACITY_ID)) {
        cout << "Capacity Type ID mistmatch" << endl;
        return false;
    }
    return true;
}
