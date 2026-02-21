cmake_minimum_required(VERSION 3.15)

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

# Gather sources
file(GLOB SOURCES
    autogen_STM32/Core/Src/*.c
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Src/*.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/*.c

    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_1.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1/port.c
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c

    autogen_STM32/Core/Startup/startup_stm32h723zgtx.s
    autogen_STM32/Drivers/BSP/STM32H7xx_Nucleo/*.c

    app/*.c
    app/*.cpp
    app/modules/*.cpp
    app/tasks/*.cpp
    os/*.c
    os/*.cpp
    drivers/*.c
    drivers/*.cpp
    utils/*.c
    utils/*.cpp
)

# Build target
add_executable(${PROJECT_NAME}.elf ${SOURCES})

target_include_directories(${PROJECT_NAME}.elf PRIVATE

    ${CMAKE_SOURCE_DIR} 
    autogen_STM32/Core/Inc
    autogen_STM32/Drivers/STM32H7xx_HAL_Driver/Inc
    autogen_STM32/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    autogen_STM32/Drivers/CMSIS/Include
    autogen_STM32/Drivers/BSP/STM32H7xx_Nucleo/

    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/include
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1
    autogen_STM32/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2

    app
    app/modules
    os
    drivers
    utils
)

target_sources(reaction_wheel_fw.elf PRIVATE
    drivers/compile_checks.cpp
)