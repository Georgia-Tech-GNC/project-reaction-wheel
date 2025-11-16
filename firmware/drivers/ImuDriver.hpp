#ifndef IMU_DRIVER_HPP
#define IMU_DRIVER_HPP

#include "stm32h7xx_hal.h"
#include <cstdint>

/**
 * @brief Driver for the BNO085 IMU using SPI and SHTP protocol.
 *
 * Supports reading both sensor-fused orientation (quaternion/Euler)
 * and raw sensor data (accelerometer, gyroscope, magnetometer).
 * Communicates over SPI with the sensor’s SHTP transport layer.
 */
class ImuDriver {
public:
    /**
     * @brief Construct a new ImuDriver object.
     */
    ImuDriver(SPI_HandleTypeDef* hspi,
              GPIO_TypeDef* csPort, uint16_t csPin,
              GPIO_TypeDef* intPort, uint16_t intPin);

    /**
     * @brief Initialize the IMU and enable desired reports.
     *
     * Configures SHTP communication, verifies device identity,
     * and enables sensor fusion and raw data outputs.
     */
    bool initialize();

    /**
     * @brief Read the latest fused quaternion orientation (Rotation Vector).
     */
    bool readQuaternion(float& w, float& x, float& y, float& z);

    /**
     * @brief Read the latest Euler orientation in degrees.
     */
    bool readEuler(float& roll, float& pitch, float& yaw);

    /**
     * @brief Read the latest raw accelerometer data (m/s²).
     */
    bool readAccel(float& ax, float& ay, float& az);

    /**
     * @brief Read the latest raw gyroscope data (rad/s).
     */
    bool readGyro(float& gx, float& gy, float& gz);

    /**
     * @brief Read the latest raw magnetometer data (µT).
     */
    bool readMag(float& mx, float& my, float& mz);

    /**
     * @brief Read the latest linear acceleration (gravity removed).
     */
    bool readLinearAccel(float& lx, float& ly, float& lz);

    /**
     * @brief Read the latest gravity vector (as estimated by fusion).
     */
    bool readGravity(float& gx, float& gy, float& gz);

    /**
     * @brief Processes any pending SHTP packets from the IMU.
     *
     * Called whenever the IMU asserts its interrupt (H_INTN).
     * This function reads and parses all available SHTP packets,
     * updates the driver’s cached sensor data (quaternion, accel, gyro, etc.),
     * and clears the interrupt condition.
     *
     * Designed to be called from a dedicated IMU service task or,
     * during testing, directly from main() in a polling loop.
     *
     * @return true if at least one new sensor report was processed, false if no data was available.
     */
    bool update();

    /**
     * @brief Check if new data is available via interrupt pin.
     * 
     * This would only be used in a non-interrupt design
     * (for us, that would be during testing)
     */
    bool dataReady();


private:
    //-----------------------------------------------------------------------
    // Hardware references
    //-----------------------------------------------------------------------
    SPI_HandleTypeDef* hspi;
    GPIO_TypeDef* csPort;
    uint16_t csPin;
    GPIO_TypeDef* intPort;
    uint16_t intPin;

    //-----------------------------------------------------------------------
    // Stored data
    //-----------------------------------------------------------------------
    float rotW, rotX, rotY, rotZ;
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    float magX, magY, magZ;
    float linAccelX, linAccelY, linAccelZ;
    float gravityX, gravityY, gravityZ;
    //-----------------------------------------------------------------------
    // Constants and report IDs
    //-----------------------------------------------------------------------
    static constexpr uint8_t CHANNEL_INPUT_REPORTS = 3;

    static constexpr uint8_t READ_PRODUCT_ID = 0xF9;
    static constexpr uint8_t PRODUCT_ID_BNO085 = 0xF8;

    static constexpr uint8_t REPORT_INTERVAL_US = 2000;

    static constexpr uint8_t HEADER_REPORT_ID = 0xFD;

    // SHTP Report IDs (see datasheet, "Input Reports")
    static constexpr uint8_t REPORT_ID_ACCELERATION      = 0x01;
    static constexpr uint8_t REPORT_ID_GYROSCOPE         = 0x02;
    static constexpr uint8_t REPORT_ID_MAGNETIC_FIELD    = 0x03;
    static constexpr uint8_t REPORT_ID_LINEAR_ACCEL      = 0x04;
    static constexpr uint8_t REPORT_ID_ROTATION_VECTOR   = 0x05;
    static constexpr uint8_t REPORT_ID_GRAVITY           = 0x06;
    static constexpr uint8_t REPORT_ID_GAME_ROTATION_VEC = 0x08;
    static constexpr uint8_t REPORT_ID_RAW_ACCEL         = 0x14;
    static constexpr uint8_t REPORT_ID_RAW_GYRO          = 0x15;
    static constexpr uint8_t REPORT_ID_RAW_MAG           = 0x16;

    static constexpr float QUATERNION_SCALE = 1.0f / (1 << 14);
    static constexpr float EULER_SCALE = 1.0f / (1 << 14);
    static constexpr float ACCEL_SCALE = 1.0f / (1 << 14);
    static constexpr float GYRO_SCALE = 1.0f / (1 << 14);
    static constexpr float MAG_SCALE = 1.0f / (1 << 14);
    static constexpr float LINEAR_ACCEL_SCALE = 1.0f / (1 << 14);
    static constexpr float GRAVITY_SCALE = 1.0f / (1 << 14);

    //-----------------------------------------------------------------------
    // SPI helpers
    //-----------------------------------------------------------------------
    void chipSelect(bool state);
    void spiWrite(uint8_t* data, uint16_t length);
    void spiRead(uint8_t* buffer, uint16_t length);
    bool spiTransfer(uint8_t* tx, uint8_t* rx, uint16_t length);

    //-----------------------------------------------------------------------
    // SHTP helpers
    //-----------------------------------------------------------------------
    bool readSHTPHeader(uint16_t& length, uint8_t& channel);
    bool readSHTPPacket(uint8_t* buffer, uint16_t maxLen);
    void sendSetFeatureCommand(uint8_t reportId, uint32_t interval_us);
    void sendCommand(uint8_t id);
    bool validateSensorEnabled(uint8_t reportId);

    //-----------------------------------------------------------------------
    // Parsing functions
    //-----------------------------------------------------------------------
    void parseQuaternion(const uint8_t* packet, float& w, float& x, float& y, float& z);
    void parseEuler(const uint8_t* packet, float& roll, float& pitch, float& yaw);
    void parseAccel(const uint8_t* packet, float& ax, float& ay, float& az);
    void parseGyro(const uint8_t* packet, float& gx, float& gy, float& gz);
    void parseMag(const uint8_t* packet, float& mx, float& my, float& mz);
    void parseLinearAccel(const uint8_t* packet, float& lx, float& ly, float& lz);
    void parseGravity(const uint8_t* packet, float& gx, float& gy, float& gz);
};

#endif // IMU_DRIVER_HPP