# Cross-compilation settings for Arm GNU Toolchain
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Path to official ARM GNU toolchain install
set(TOOLCHAIN_DIR "/usr/local/arm-gcc")

set(CMAKE_C_COMPILER   ${TOOLCHAIN_DIR}/bin/arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_DIR}/bin/arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_DIR}/bin/arm-none-eabi-gcc)

# Sysroot contains newlib headers and libs (stdint.h, etc.)
set(CMAKE_SYSROOT "${TOOLCHAIN_DIR}/arm-none-eabi")

# Ensure compiler always uses the sysroot
set(CMAKE_C_FLAGS_INIT   "--sysroot=${CMAKE_SYSROOT}")
set(CMAKE_CXX_FLAGS_INIT "--sysroot=${CMAKE_SYSROOT}")

# Prevent CMake from trying to run executables on host
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)