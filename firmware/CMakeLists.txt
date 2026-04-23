cmake_minimum_required(VERSION 3.15)

# Default to the local ARM GCC toolchain for direct firmware builds.
# Respect an explicitly provided toolchain file or preselected compiler.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE AND NOT DEFINED CMAKE_C_COMPILER)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/gcc-arm-none-eabi.cmake" CACHE FILEPATH "Toolchain file")
endif()

# Project
project(reaction_wheel_fw C CXX ASM)

# Require C++20 (for concepts/requires)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Target MCU
set(MCU cortex-m7)

# Compiler flags
set(CPU_FLAGS "-mcpu=${MCU} -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard")
set(C_DEFS "-DUSE_HAL_DRIVER -DSTM32H723xx")

set(CMAKE_C_FLAGS "${CPU_FLAGS} ${C_DEFS} -Wall -Wextra -O0 -g3")
set(CMAKE_CXX_FLAGS "${CPU_FLAGS} ${C_DEFS} -Wall -Wextra -O0 -g3")
set(CMAKE_ASM_FLAGS "${CPU_FLAGS} ${C_DEFS}")

# Linker script
set(LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/autogen_STM32/STM32H723ZGTX_FLASH.ld)

set(CMAKE_EXE_LINKER_FLAGS
    "${CPU_FLAGS} -T${LINKER_SCRIPT} -Wl,--gc-sections -static"
)

# --------------------------------------------------
# Application mode
# --------------------------------------------------
set(APP_MODE "normal" CACHE STRING "Application mode")
set_property(CACHE APP_MODE PROPERTY STRINGS
    normal
    driver_test_bmp390
    driver_test_bno085
    baremetal_uart_test
    driver_test_vesc_telemetry
    driver_test_vesc_current
)

# Gather sources
file(GLOB SOURCES
    autogen_STM32/Core/Src/*.c
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Src/*.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/*.c

    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_1.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c

    autogen_STM32/Core/Startup/startup_stm32h723zgtx.s
    autogen_STM32/Drivers/BSP/STM32H7xx_Nucleo/*.c

    app/*.c
    app/*.cpp
    app/baremetal_test/*.cpp

    app/tasks/flight/*.cpp
    app/tasks/test/*.cpp

    os/*.c
    os/*.cpp

    drivers/*.c
    drivers/*.cpp

    utils/*.c
    utils/*.cpp

    platform/*.c
    platform/*.cpp
    platform/stm32h7/*.c
    platform/stm32h7/*.cpp
)

# Build target
add_executable(${PROJECT_NAME}.elf ${SOURCES})

# APP_MODE -> compile definition
if(APP_MODE STREQUAL "normal")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_NORMAL)
elseif(APP_MODE STREQUAL "driver_test_bmp390")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_DRIVER_TEST_BMP390)
elseif(APP_MODE STREQUAL "driver_test_bno085")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_DRIVER_TEST_BNO085)
elseif(APP_MODE STREQUAL "baremetal_uart_test")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_BAREMETAL_UART_TEST)
elseif(APP_MODE STREQUAL "driver_test_vesc_telemetry")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_DRIVER_TEST_VESC_TELEMETRY)
elseif(APP_MODE STREQUAL "driver_test_vesc_current")
    target_compile_definitions(${PROJECT_NAME}.elf PRIVATE APP_MODE=APP_MODE_DRIVER_TEST_VESC_CURRENT)
else()
    message(FATAL_ERROR "Unknown APP_MODE: ${APP_MODE}")
endif()

target_include_directories(${PROJECT_NAME}.elf PRIVATE
    ${CMAKE_SOURCE_DIR}
    third_party/ceva-sh2

    autogen_STM32/Core/Inc
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Inc
    autogen_STM32/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    autogen_STM32/Drivers/CMSIS/Include
    autogen_STM32/Drivers/BSP/STM32H7xx_Nucleo/

    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/include
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2

    app
    app/baremetal_test
    app/tasks/flight
    app/tasks/test
    os
    drivers
    utils
    platform
    platform/stm32h7
)

target_sources(${PROJECT_NAME}.elf PRIVATE
    drivers/compile_checks.cpp
    third_party/ceva-sh2/sh2.c
    third_party/ceva-sh2/sh2_SensorValue.c
    third_party/ceva-sh2/sh2_util.c
    third_party/ceva-sh2/shtp.c
)
