#pragma once

#include "main.h"
#include "stm32h7xx_nucleo.h"

extern SPI_HandleTypeDef hspi1;

namespace platform::stm32h7 {

SPI_HandleTypeDef* flightImuSpi();
SPI_HandleTypeDef* flightBaroSpi();

GPIO_TypeDef* flightImuCsPort();
uint16_t flightImuCsPin();

GPIO_TypeDef* flightImuPs0Port();
uint16_t flightImuPs0Pin();

GPIO_TypeDef* flightImuPs1Port();
uint16_t flightImuPs1Pin();

GPIO_TypeDef* flightImuHintnPort();
uint16_t flightImuHintnPin();

GPIO_TypeDef* flightImuRstPort();
uint16_t flightImuRstPin();

GPIO_TypeDef* flightBaroCsPort();
uint16_t flightBaroCsPin();

void initFlightSensorPins();

UART_HandleTypeDef* consoleUart();

} // namespace platform::stm32h7
