# Project: Reaction Wheel

This repository contains the firmware for the 2025–2026 GNC Onboarding Project, a.k.a. Project: Reaction Wheel.  
The firmware targets the STM32H723 microcontroller with FreeRTOS + CMSIS-RTOS2 integration and is built using CMake with the Arm GNU Toolchain.

---

## Prerequisites

You must install the official Arm GNU Toolchain (`arm-none-eabi`), not the versions shipped with `brew` or `apt`.

Download the latest release for your OS from:  
[Arm GNU Toolchain Downloads](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)

Choose the **arm-none-eabi** variant (not the aarch64-linux one).

---

### macOS (Apple Silicon / Intel)

1. Download the file named like:  
   `
   arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi.tar.xz
   `  
   (Intel Macs should pick the `darwin-x86_64` version.)
2. Extract and install:  
   `
   sudo mkdir -p /usr/local/arm-gcc
   sudo tar -xvf arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi.tar.xz \
       -C /usr/local/arm-gcc --strip-components=1
   `
3. Verify:  
   `
   /usr/local/arm-gcc/bin/arm-none-eabi-gcc --version
   `  
   Expected output starts with:  
   `
   arm-none-eabi-gcc (Arm GNU Toolchain 14.3.Rel1) 14.3.1
   `

---

### Linux (Ubuntu / Debian)

1. Download the file named like:  
   `
   arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi.tar.xz
   `
2. Extract and install:  
   `
   sudo mkdir -p /usr/local/arm-gcc
   sudo tar -xvf arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi.tar.xz \
       -C /usr/local/arm-gcc --strip-components=1
   `
3. Verify:  
   `
   /usr/local/arm-gcc/bin/arm-none-eabi-gcc --version
   `  
   Expected output starts with:  
   `
   arm-none-eabi-gcc (Arm GNU Toolchain 14.3.Rel1) 14.3.1
   `

---

### Windows (via WSL only)

1. Open WSL (Ubuntu recommended).
2. Download the file named like:  
   `
   arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi.tar.xz
   `
3. Extract and install:  
   `
   sudo mkdir -p /usr/local/arm-gcc
   sudo tar -xvf arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi.tar.xz \
       -C /usr/local/arm-gcc --strip-components=1
   `
4. Verify:  
   `
   /usr/local/arm-gcc/bin/arm-none-eabi-gcc --version
   `  
   Expected output starts with:  
   `
   arm-none-eabi-gcc (Arm GNU Toolchain 14.3.Rel1) 14.3.1
   `

---

## Building the Firmware

From within the `firmware/` directory:

`
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake
cmake --build build
`

This builds the default **normal flight application mode**.

This will produce the ELF binary:

`
build/reaction_wheel_fw.elf
`

---

## Building a Specific Application Mode

The build supports a compile-time application mode selected with `APP_MODE`.

If `APP_MODE` is not provided, it defaults to:

`
normal
`

Currently supported modes are:

- `
  normal
  ` — normal flight application
- `
  driver_test_bmp390
  ` — BMP390 hardware driver bring-up mode
- `
  driver_test_bno085
  ` — BNO085 hardware driver bring-up mode
- `
  driver_test_vesc_telemetry
  ` — VESC UART firmware + telemetry bring-up mode
- `
  driver_test_vesc_current
  ` — VESC UART current-command bring-up mode

### Example: BMP390 hardware driver test

`
cmake -S . -B build \
  -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake \
  -DAPP_MODE=driver_test_bmp390
cmake --build build
`

### Example: BNO085 hardware driver test

`
cmake -S . -B build \
  -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake \
  -DAPP_MODE=driver_test_bno085
cmake --build build
`

For the Adafruit BNO085 breakout in SPI mode, wire the NUCLEO-H723ZG as follows:

- `3.3V` -> `VIN`
- `GND` -> `GND`
- `D23 / PB3` -> `SCL / SCK`
- `D22 / PB5` -> `DI / MOSI`
- `D25 / PB4` -> `SDA / MISO`
- `D33 / PB0` -> `CS`
- `D32 / PA0` -> `P0 / PS0`
- `D34 / PE0` -> `P1 / PS1`
- `A3 / PB1` -> `INT`
- `D72 / PB2` -> `RST`

Notes:

- `D27` is also `PB2`, so it is an acceptable alternate breakout point for `RST`; this test setup uses `D72`.
- `D25` is across from the `D8` label on the Nucleo pin map.
- `D33` is immediately right of the top-left `CN10` pin group.
- `D32`, `D33`, and `D34` sit together in the same `CN10` area on the attached ST Nucleo pin map, which is why this test harness uses `D32/PA0` and `D34/PE0` to drive the breakout's `P0/P1` SPI mode straps high.
- `D72` is immediately left of `A5`.
- In this test harness, `P0` and `P1` are actively driven high by the Nucleo on `D32/PA0` and `D34/PE0` to select SPI mode.
- Leave `BT` unconnected unless you intentionally want bootloader mode.
- The BNO085 driver test path now uses the vendored CEVA SH-2 stack in `firmware/third_party/ceva-sh2` plus a local STM32 SPI HAL adapter.

### Example: VESC telemetry hardware driver test

`
cmake -S . -B build \
  -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake \
  -DAPP_MODE=driver_test_vesc_telemetry
cmake --build build
`

### Example: VESC current-command hardware driver test

`
cmake -S . -B build \
  -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake \
  -DAPP_MODE=driver_test_vesc_current
cmake --build build
`

---

## Cleaning and Rebuilding

If you need to rebuild from scratch:

`
rm -rf build
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake
cmake --build build
`

To rebuild a non-default application mode from scratch, include `-DAPP_MODE=...` again during the configure step.

---

## Notes

- Some warnings will appear during build, such as "unused parameter 'argument'" in FreeRTOS task functions. These are expected and do not need to be fixed.
- Always confirm you are using the manually installed Arm GNU Toolchain (14.x or newer) by checking:  
  `
  /usr/local/arm-gcc/bin/arm-none-eabi-gcc --version
  `
- Hardware driver test modes are intended for on-target bring-up using the real STM32H7 HAL, FreeRTOS, and UART-over-STLink output.
