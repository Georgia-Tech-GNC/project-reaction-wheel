#include "ImuDriver.hpp"

ImuDriver::ImuDriver(SPI_HandleTypeDef* hspi,
                     GPIO_TypeDef* csPort, uint16_t csPin,
                     GPIO_TypeDef* intPort, uint16_t intPin) {
  this->hspi = hspi;
  this->csPort = csPort;
  this->csPin = csPin;
  this->intPort = intPort;
  this->intPin = intPin;
}

bool ImuDriver::initialize() {
  GPIO_PinState intPinState;
  do {
    intPinState = HAL_GPIO_ReadPin(intPort, intPin);
  } while (intPinState == GPIO_PIN_RESET);

  // Clear any pending packets
  uint8_t dummyBuffer[256];
  uint16_t length;
  uint8_t channel;
  while (readSHTPHeader(length, channel)) {
    readSHTPPacket(dummyBuffer, length);
  }

  sendCommand(READ_PRODUCT_ID);
  uint8_t response[16];
  if (!readSHTPHeader(length, channel)) {
    return false;
  }
  if (!readSHTPPacket(response, length)) {
    return false;
  }

  if (response[0] != PRODUCT_ID_BNO085) {
    return false;
  }

  return true;
}