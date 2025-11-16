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

  // Verify product ID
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

  // Enable reports
  uint8_t* features = {
    REPORT_ID_ACCELERATION,
    REPORT_ID_GYROSCOPE,
    REPORT_ID_MAGNETIC_FIELD,
    REPORT_ID_LINEAR_ACCEL,
    REPORT_ID_ROTATION_VECTOR,
    REPORT_ID_GRAVITY,
    REPORT_ID_GAME_ROTATION_VEC,
    REPORT_ID_RAW_ACCEL,
    REPORT_ID_RAW_GYRO,
    REPORT_ID_RAW_MAG
  };

  for (uint8_t i = 0; i < sizeof(features); i++) {
    sendSetFeatureCommand(features[i], REPORT_INTERVAL_US);
    validateSensorEnabled(features[i]);
  }

  // Wait for H_INTN to go low, indicating data is ready
  do {
    intPinState = HAL_GPIO_ReadPin(intPort, intPin);
  } while (intPinState == GPIO_PIN_SET);

  return true;
}

void readTriplet(uint16_t& x, uint16_t& y, uint16_t& z,
                 uint8_t* buffer, uint8_t startIndex) {
  x = (buffer[startIndex + 1] << 8) | buffer[startIndex + 0];
  y = (buffer[startIndex + 3] << 8) | buffer[startIndex + 2];
  z = (buffer[startIndex + 5] << 8) | buffer[startIndex + 4];
}

bool ImuDriver::update() {
  uint16_t length;
  uint8_t channel;

  bool processedData = false;

  while (readSHTPHeader(length, channel))
  {
    uint8_t buffer[10];
    if (!readSHTPPacket(buffer, length)) {
      return processedData;
    }

    // Parse the packet based on report ID
    uint8_t reportId = buffer[0];
    switch (reportId) {
      case REPORT_ID_ROTATION_VECTOR:
        readTriplet(rotX, rotY, rotZ, buffer, 4);
        processedData = true;
        break;
      case REPORT_ID_ACCELERATION:
        readTriplet(accelX, accelY, accelZ, buffer, 4);
        processedData = true;
        break;
      case REPORT_ID_GYROSCOPE:
        readTriplet(gyroX, gyroY, gyroZ, buffer, 4);
        processedData = true;
        break;
      case REPORT_ID_MAGNETIC_FIELD:
        readTriplet(magX, magY, magZ, buffer, 4);
        processedData = true;
        break;
      case REPORT_ID_LINEAR_ACCEL:
        readTriplet(linAccelX, linAccelY, linAccelZ, buffer, 4);
        processedData = true;
        break;
      case REPORT_ID_GRAVITY:
        readTriplet(gravityX, gravityY, gravityZ, buffer, 4);
        processedData = true;
        break;
      default:
        // Unknown report ID
        break;
    }

    processedData = true;
  }
  
  return processedData;
}

bool ImuDriver::readSHTPHeader(uint16_t& length, uint8_t& channel) {
  // Pull CS low
  chipSelect(true);

  uint8_t header[4];
  spiRead(header, 4);

  length = (header[1] << 8) | header[0];
  channel = header[2];

  return length > 0;
}

bool ImuDriver::readSHTPPacket(uint8_t* buffer, uint16_t maxLen) {
  spiRead(buffer, maxLen);
  chipSelect(false);
  return true;
}

void ImuDriver::sendSetFeatureCommand(uint8_t reportId, uint32_t interval_us) {
  // See page 43 of the docs
  uint8_t command[21];

  for (uint8_t i = 0; i < sizeof(command); i++) {
    command[i] = 0x00;
  }

  command[0] = 0x15;
  
  command[2] = 0x02;

  command[4] = reportId;
  command[5] = 0x01; // This is set in the docs, not sure why

  command[7] = (interval_us >> 0) & 0xFF;
  command[8] = (interval_us >> 8) & 0xFF;
  command[9] = (interval_us >> 16) & 0xFF;
  command[10] = (interval_us >> 24) & 0xFF;

  // Send the command
  chipSelect(true);
  spiWrite(command, sizeof(command));
  chipSelect(false);
}

void ImuDriver::sendCommand(uint8_t id) {
  uint8_t command[2];

  command[0] = id;
  command[1] = 0x00; // Reserved

  // Send the command
  chipSelect(true);
  spiWrite(command, sizeof(command));
  chipSelect(false);

}

bool ImuDriver::validateSensorEnabled(uint8_t reportId) {
  uint8_t response[16];
  uint16_t length;
  uint8_t channel;

  // Read packets until we find the desired report
  if (!readSHTPHeader(length, channel)) {
    return false;
    
  }

  if (!readSHTPPacket(response, length)) {
    return false;
  } 

  return response[0] == HEADER_REPORT_ID && response[1] == reportId;
}