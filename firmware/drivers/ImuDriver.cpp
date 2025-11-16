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
        parseQuaternion(buffer, rotW, rotX, rotY, rotZ);
        processedData = true;
        break;
      case REPORT_ID_ACCELERATION:
        parseAccel(buffer, accelX, accelY, accelZ);
        processedData = true;
        break;
      case REPORT_ID_GYROSCOPE:
        parseGyro(buffer, gyroX, gyroY, gyroZ);
        processedData = true;
        break;
      case REPORT_ID_MAGNETIC_FIELD:
        parseMag(buffer, magX, magY, magZ);
        processedData = true;
        break;
      case REPORT_ID_LINEAR_ACCEL:
        parseLinearAccel(buffer, linAccelX, linAccelY, linAccelZ);
        processedData = true;
        break;
      case REPORT_ID_GRAVITY:
        parseGravity(buffer, gravityX, gravityY, gravityZ);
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

void ImuDriver::parseQuaternion(const uint8_t* packet, float& w, float& x, float& y, float& z) {
  float rawW = (float)((packet[5] << 8) | packet[4]);
  float rawX = (float)((packet[7] << 8) | packet[6]);
  float rawY = (float)((packet[9] << 8) | packet[8]);
  float rawZ = (float)((packet[11] << 8) | packet[10]);

  w = rawW / QUATERNION_SCALE;
  x = rawX / QUATERNION_SCALE;
  y = rawY / QUATERNION_SCALE;
  z = rawZ / QUATERNION_SCALE;
}

void ImuDriver::parseEuler(const uint8_t* packet, float& roll, float& pitch, float& yaw) {
  float rawRoll = (float)((packet[5] << 8) | packet[4]);
  float rawPitch = (float)((packet[7] << 8) | packet[6]);
  float rawYaw = (float)((packet[9] << 8) | packet[8]);

  roll = rawRoll / EULER_SCALE;
  pitch = rawPitch / EULER_SCALE;
  yaw = rawYaw / EULER_SCALE;
}

void ImuDriver::parseAccel(const uint8_t* packet, float& ax, float& ay, float& az) {
  float rawAx = (float)((packet[5] << 8) | packet[4]);
  float rawAy = (float)((packet[7] << 8) | packet[6]);
  float rawAz = (float)((packet[9] << 8) | packet[8]);

  ax = rawAx / ACCEL_SCALE;
  ay = rawAy / ACCEL_SCALE;
  az = rawAz / ACCEL_SCALE;
}

void ImuDriver::parseGyro(const uint8_t* packet, float& gx, float& gy, float& gz) {
  float rawGx = (float)((packet[5] << 8) | packet[4]);
  float rawGy = (float)((packet[7] << 8) | packet[6]);
  float rawGz = (float)((packet[9] << 8) | packet[8]);

  gx = rawGx / GYRO_SCALE;
  gy = rawGy / GYRO_SCALE;
  gz = rawGz / GYRO_SCALE;
}

void ImuDriver::parseMag(const uint8_t* packet, float& mx, float& my, float& mz) {
  float rawMx = (float)((packet[5] << 8) | packet[4]);
  float rawMy = (float)((packet[7] << 8) | packet[6]);
  float rawMz = (float)((packet[9] << 8) | packet[8]);

  mx = rawMx / MAG_SCALE;
  my = rawMy / MAG_SCALE;
  mz = rawMz / MAG_SCALE;
}

void ImuDriver::parseLinearAccel(const uint8_t* packet, float& lx, float& ly, float& lz) {
  float rawLx = (float)((packet[5] << 8) | packet[4]);
  float rawLy = (float)((packet[7] << 8) | packet[6]);
  float rawLz = (float)((packet[9] << 8) | packet[8]);

  lx = rawLx / LINEAR_ACCEL_SCALE;
  ly = rawLy / LINEAR_ACCEL_SCALE;
  lz = rawLz / LINEAR_ACCEL_SCALE;
}

void ImuDriver::parseGravity(const uint8_t* packet, float& gx, float& gy, float& gz) {
  float rawGx = (float)((packet[5] << 8) | packet[4]);
  float rawGy = (float)((packet[7] << 8) | packet[6]);
  float rawGz = (float)((packet[9] << 8) | packet[8]);

  gx = rawGx / GRAVITY_SCALE;
  gy = rawGy / GRAVITY_SCALE;
  gz = rawGz / GRAVITY_SCALE;
}