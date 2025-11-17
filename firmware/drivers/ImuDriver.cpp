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

  fetchQPoint();

  // Wait for H_INTN to go low, indicating data is ready
  do {
    intPinState = HAL_GPIO_ReadPin(intPort, intPin);
  } while (intPinState == GPIO_PIN_SET);

  return true;
}

bool ImuDriver::readQuaternion(float& w, float& x, float& y, float& z) {
  w = rotW;
  x = rotX;
  y = rotY;
  z = rotZ;

  bool updated = rotUpdated;
  rotUpdated = false;
  return updated;
}

bool ImuDriver::readEuler(float& roll, float& pitch, float& yaw) {
  quaternionToEuler(rotW, rotX, rotY, rotZ, roll, pitch, yaw);

  bool updated = rotUpdated;
  rotUpdated = false;
  return updated;
}

bool ImuDriver::readAccel(float& ax, float& ay, float& az) {
  ax = accelX;
  ay = accelY;
  az = accelZ;

  bool updated = accelUpdated;
  accelUpdated = false;
  return updated;
}

bool ImuDriver::readGyro(float& gx, float& gy, float& gz) {
  gx = gyroX;
  gy = gyroY;
  gz = gyroZ;

  bool updated = gyroUpdated;
  gyroUpdated = false;
  return updated;
}

bool ImuDriver::readMag(float& mx, float& my, float& mz) {
  mx = magX;
  my = magY;
  mz = magZ;

  bool updated = magUpdated;
  magUpdated = false;
  return updated;
}

bool ImuDriver::readLinearAccel(float& lx, float& ly, float& lz) {
  lx = linAccelX;
  ly = linAccelY;
  lz = linAccelZ;

  bool updated = linAccelUpdated;
  linAccelUpdated = false;
  return updated;
}

bool ImuDriver::readGravity(float& gx, float& gy, float& gz) {
  gx = gravityX;
  gy = gravityY;
  gz = gravityZ;

  bool updated = gravityUpdated;
  gravityUpdated = false;
  return updated;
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
        rotUpdated = true;
        break;
      case REPORT_ID_ACCELERATION:
        parseAccel(buffer, accelX, accelY, accelZ);
        processedData = true;
        accelUpdated = true;
        break;
      case REPORT_ID_GYROSCOPE:
        parseGyro(buffer, gyroX, gyroY, gyroZ);
        processedData = true;
        gyroUpdated = true;
        break;
      case REPORT_ID_MAGNETIC_FIELD:
        parseMag(buffer, magX, magY, magZ);
        processedData = true;
        magUpdated = true;
        break;
      case REPORT_ID_LINEAR_ACCEL:
        parseLinearAccel(buffer, linAccelX, linAccelY, linAccelZ);
        processedData = true;
        linAccelUpdated = true;
        break;
      case REPORT_ID_GRAVITY:
        parseGravity(buffer, gravityX, gravityY, gravityZ);
        processedData = true;
        gravityUpdated = true;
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

bool ImuDriver::fetchQPoint() {
  uint32_t qPoint;
  if (!frsReadRequest(0xE30B, qPoint)) {
    return false;
  }
  this->qPoint = qPoint;
  return true;
}

bool ImuDriver::frsReadRequest(uint16_t type, uint32_t& output) {
  uint8_t header[4];
  header[0] = 0x00; // Length (MSB)
  header[1] = 0x08; // Length (LSB)
  header[2] = 0x02; // Channel
  header[3] = packetsSent++; // Sequence number

  chipSelect(true);
  spiWrite(header, sizeof(header));
  chipSelect(false);

  uint8_t request[8];
  for (uint8_t i = 0; i < sizeof(request); i++) {
    request[i] = 0x00;
  }

  request[0] = 0xF4; // FRS Read Request

  request[4] = (type >> 0) & 0xFF; // Type LSB
  request[5] = (type >> 8) & 0xFF; // Type MSB

  chipSelect(true);
  spiWrite(request, sizeof(request));
  chipSelect(false);

  uint16_t length;
  uint8_t channel;
  if (!readSHTPHeader(length, channel)) {
    return false;
  }

  uint8_t response[16];
  if (!readSHTPPacket(response, length)) {
    return false;
  }

  output = (response[5] << 24) | (response[6] << 16) | (response[7] << 8) | response[8];

  return true;
}

void ImuDriver::parseQuaternion(const uint8_t* packet, float& w, float& x, float& y, float& z) {
  uint8_t rawW = (packet[5] << 8) | packet[4];
  uint8_t rawX = (packet[7] << 8) | packet[6];
  uint8_t rawY = (packet[9] << 8) | packet[8];
  uint8_t rawZ = (packet[11] << 8) | packet[10];

  w = rawW << qPoint;
  x = rawX << qPoint;
  y = rawY << qPoint;
  z = rawZ << qPoint;
}

void ImuDriver::parseEuler(const uint8_t* packet, float& roll, float& pitch, float& yaw) {
  float rawRoll = (float)((packet[5] << 8) | packet[4]);
  float rawPitch = (float)((packet[7] << 8) | packet[6]);
  float rawYaw = (float)((packet[9] << 8) | packet[8]);

  roll = rawRoll;
  pitch = rawPitch;
  yaw = rawYaw;
}

void ImuDriver::parseAccel(const uint8_t* packet, float& ax, float& ay, float& az) {
  float rawAx = (float)((packet[5] << 8) | packet[4]);
  float rawAy = (float)((packet[7] << 8) | packet[6]);
  float rawAz = (float)((packet[9] << 8) | packet[8]);

  ax = rawAx;
  ay = rawAy;
  az = rawAz;
}

void ImuDriver::parseGyro(const uint8_t* packet, float& gx, float& gy, float& gz) {
  float rawGx = (float)((packet[5] << 8) | packet[4]);
  float rawGy = (float)((packet[7] << 8) | packet[6]);
  float rawGz = (float)((packet[9] << 8) | packet[8]);

  gx = rawGx;
  gy = rawGy;
  gz = rawGz;
}

void ImuDriver::parseMag(const uint8_t* packet, float& mx, float& my, float& mz) {
  float rawMx = (float)((packet[5] << 8) | packet[4]);
  float rawMy = (float)((packet[7] << 8) | packet[6]);
  float rawMz = (float)((packet[9] << 8) | packet[8]);

  mx = rawMx;
  my = rawMy;
  mz = rawMz;
}

void ImuDriver::parseLinearAccel(const uint8_t* packet, float& lx, float& ly, float& lz) {
  float rawLx = (float)((packet[5] << 8) | packet[4]);
  float rawLy = (float)((packet[7] << 8) | packet[6]);
  float rawLz = (float)((packet[9] << 8) | packet[8]);

  lx = rawLx;
  ly = rawLy;
  lz = rawLz;
}

void ImuDriver::parseGravity(const uint8_t* packet, float& gx, float& gy, float& gz) {
  float rawGx = (float)((packet[5] << 8) | packet[4]);
  float rawGy = (float)((packet[7] << 8) | packet[6]);
  float rawGz = (float)((packet[9] << 8) | packet[8]);

  gx = rawGx;
  gy = rawGy;
  gz = rawGz;
}

/**
 * TODO
 */
void quaternionToEuler(float w, float x, float y, float z, float& roll, float& pitch, float& yaw) {
  // Copilot generated the below, I haven't gotten to it yet.

  // Roll (x-axis rotation)
  float sinr_cosp = 2.0f * (w * x + y * z);
  float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  roll = atan2f(sinr_cosp, cosr_cosp) * (180.0f / M_PI);

  // Pitch (y-axis rotation)
  float sinp = 2.0f * (w * y - z * x);
  if (fabsf(sinp) >= 1)
    pitch = copysignf(M_PI / 2.0f, sinp) * (180.0f / M_PI); // use 90 degrees if out of range
  else
    pitch = asinf(sinp) * (180.0f / M_PI);

  // Yaw (z-axis rotation)
  float siny_cosp = 2.0f * (w * z + x * y);
  float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  yaw = atan2f(siny_cosp, cosy_cosp) * (180.0f / M_PI);
}

void ImuDriver::chipSelect(bool state) {
  if (state) {
    HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_SET);
  } else {
    HAL_GPIO_WritePin(csPort, csPin, GPIO_PIN_RESET);
  }
}

/**
 * SPI guide here: https://deepbluembedded.com/stm32-spi-tutorial/
 */
void ImuDriver::spiWrite(uint8_t* data, uint16_t length) {
  HAL_SPI_Transmit(hspi, data, length, HAL_MAX_DELAY);
}

/**
 * SPI guide here: https://deepbluembedded.com/stm32-spi-tutorial/
 */
void ImuDriver::spiRead(uint8_t* data, uint16_t length) {
  HAL_SPI_Receive(hspi, data, length, HAL_MAX_DELAY);
}