#include "platform/stm32h7/config.hpp"

namespace {

GPIO_TypeDef* kBaroCsPort = GPIOA;
constexpr uint16_t kBaroCsPin = GPIO_PIN_4;

GPIO_TypeDef* kImuCsPort = GPIOB;
constexpr uint16_t kImuCsPin = GPIO_PIN_0;

GPIO_TypeDef* kImuPs0Port = GPIOA;
constexpr uint16_t kImuPs0Pin = GPIO_PIN_0;

GPIO_TypeDef* kImuPs1Port = GPIOE;
constexpr uint16_t kImuPs1Pin = GPIO_PIN_0;

GPIO_TypeDef* kImuHintnPort = GPIOB;
constexpr uint16_t kImuHintnPin = GPIO_PIN_1;

GPIO_TypeDef* kImuRstPort = GPIOB;
constexpr uint16_t kImuRstPin = GPIO_PIN_2;

} // namespace

namespace platform::stm32h7 {

SPI_HandleTypeDef* flightImuSpi() {
    return &hspi1;
}

SPI_HandleTypeDef* flightBaroSpi() {
    return &hspi1;
}

GPIO_TypeDef* flightImuCsPort() {
    return kImuCsPort;
}

uint16_t flightImuCsPin() {
    return kImuCsPin;
}

GPIO_TypeDef* flightImuPs0Port() {
    return kImuPs0Port;
}

uint16_t flightImuPs0Pin() {
    return kImuPs0Pin;
}

GPIO_TypeDef* flightImuPs1Port() {
    return kImuPs1Port;
}

uint16_t flightImuPs1Pin() {
    return kImuPs1Pin;
}

GPIO_TypeDef* flightImuHintnPort() {
    return kImuHintnPort;
}

uint16_t flightImuHintnPin() {
    return kImuHintnPin;
}

GPIO_TypeDef* flightImuRstPort() {
    return kImuRstPort;
}

uint16_t flightImuRstPin() {
    return kImuRstPin;
}

GPIO_TypeDef* flightBaroCsPort() {
    return kBaroCsPort;
}

uint16_t flightBaroCsPin() {
    return kBaroCsPin;
}

void initFlightSensorPins() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef init{};
    init.Pull = GPIO_NOPULL;
    init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    init.Mode = GPIO_MODE_OUTPUT_PP;
    init.Pin = flightBaroCsPin();
    HAL_GPIO_Init(flightBaroCsPort(), &init);
    HAL_GPIO_WritePin(flightBaroCsPort(), flightBaroCsPin(), GPIO_PIN_SET);

    init.Pin = flightImuCsPin();
    HAL_GPIO_Init(flightImuCsPort(), &init);
    HAL_GPIO_WritePin(flightImuCsPort(), flightImuCsPin(), GPIO_PIN_SET);

    init.Pin = flightImuPs0Pin();
    HAL_GPIO_Init(flightImuPs0Port(), &init);
    HAL_GPIO_WritePin(flightImuPs0Port(), flightImuPs0Pin(), GPIO_PIN_SET);

    init.Pin = flightImuPs1Pin();
    HAL_GPIO_Init(flightImuPs1Port(), &init);
    HAL_GPIO_WritePin(flightImuPs1Port(), flightImuPs1Pin(), GPIO_PIN_SET);

    init.Pin = flightImuRstPin();
    HAL_GPIO_Init(flightImuRstPort(), &init);
    HAL_GPIO_WritePin(flightImuRstPort(), flightImuRstPin(), GPIO_PIN_SET);

    init.Mode = GPIO_MODE_INPUT;
    init.Pull = GPIO_PULLUP;
    init.Pin = flightImuHintnPin();
    HAL_GPIO_Init(flightImuHintnPort(), &init);
}

UART_HandleTypeDef* consoleUart() {
    return &hcom_uart[COM1];
}

} // namespace platform::stm32h7
