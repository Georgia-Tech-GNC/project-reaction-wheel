cmake_minimum_required(VERSION 3.15)

# Project
project(reaction_wheel_fw C CXX ASM)

enable_language(C ASM)

# Target MCU
set(MCU cortex-m7)

# Compiler flags
set(CPU_FLAGS "-mcpu=${MCU} -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard")
set(C_DEFS "-DUSE_HAL_DRIVER -DSTM32H723xx")

set(CMAKE_C_FLAGS   "${CMAKE_C_FLAGS} ${CPU_FLAGS} ${C_DEFS} -Wall -Wextra -O0 -g3")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${CPU_FLAGS} ${C_DEFS} -Wall -Wextra -O0 -g3")
set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS} ${CPU_FLAGS} ${C_DEFS}")

# Linker script
set(LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/autogen_STM32/STM32H723ZGTX_FLASH.ld)

set(CMAKE_EXE_LINKER_FLAGS
    "${CPU_FLAGS} -T${LINKER_SCRIPT} -Wl,--gc-sections -static"
)

# Core + HAL + startup
file(GLOB SOURCES
    autogen_STM32/Core/Src/*.c
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Src/*.c

    app/*.c
    app/*.cpp
    os/*.c
    os/*.cpp
    drivers/*.c
    drivers/*.cpp
    utils/*.c
    utils/*.cpp
)

# Startup file (explicit)
set(STARTUP_FILE ${CMAKE_SOURCE_DIR}/autogen_STM32/Core/Startup/startup_stm32h723zgtx.s)

# FreeRTOS kernel sources
file(GLOB FREERTOS_KERNEL
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/*.c
)

# FreeRTOS portable layer (Cortex-M7 only)
file(GLOB FREERTOS_PORT
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1/*.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_1.c
)

# FreeRTOS CMSIS-RTOS2 wrapper sources
file(GLOB FREERTOS_CMSIS
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/*.c
)

# Merge into one list
list(APPEND SOURCES ${FREERTOS_KERNEL} ${FREERTOS_PORT} ${FREERTOS_CMSIS})

# Include directories
include_directories(
    autogen_STM32/Core/Inc
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Inc
    autogen_STM32/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    autogen_STM32/Drivers/CMSIS/Include
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/include
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1

    app
    os
    drivers
    utils
)

# Build target (explicitly add startup)
add_executable(${PROJECT_NAME}.elf ${SOURCES} ${STARTUP_FILE})