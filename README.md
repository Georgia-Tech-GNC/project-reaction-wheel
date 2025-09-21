# project-reaction-wheel
This is the repository for the 2025-2026 GNC Onboarding Project, a.k.a "Project: Reaction Wheel".

### Ensure you have installed:

#### Mac: 
brew install arm-none-eabi-gcc

#### Linux:
sudo apt install gcc-arm-none-eabi

sudo apt install libnewlib-arm-none-eabi

#### Windows: 
Instal from https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads

Add bin/ directory to system PATH


### build command (from within "firmware" directory):
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake

cmake --build build

This should create build/reaction_wheel_fw.elf

### To clean and rebuild (again, from within "firmware" directory):

rm -rf build

cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=gcc-arm-none-eabi.cmake

cmake --build build
