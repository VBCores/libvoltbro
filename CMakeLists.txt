cmake_minimum_required(VERSION 3.15)
project(libvoltbro)

set (CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

include_directories(${CMAKE_CURRENT_SOURCE_DIR} voltbro)
file(GLOB_RECURSE SOURCES "voltbro/*.cpp")

add_library(libvoltbro ${SOURCES})

if(DEFINED STM32_PROJECT)
    set_target_properties(libvoltbro PROPERTIES CXX_STANDARD 20 POSITION_INDEPENDENT_CODE OFF)
    # Also build the DC driver, which VBDrive itself leaves disabled.
    target_compile_definitions(libvoltbro PRIVATE
        USE_HAL_DRIVER STM32G STM32G4 STM32G431xx ARM_MATH_CM4 HAL_DAC_MODULE_ENABLED)
    target_include_directories(libvoltbro SYSTEM PRIVATE
        ${STM32_PROJECT}/Core/Inc
        ${STM32_PROJECT}/Drivers/STM32G4xx_HAL_Driver/Inc
        ${STM32_PROJECT}/Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
        ${STM32_PROJECT}/Drivers/CMSIS/Device/ST/STM32G4xx/Include
        ${STM32_PROJECT}/Drivers/CMSIS/Include
        ${STM32_PROJECT}/Drivers/CMSIS/DSP/Include
        ${STM32_PROJECT}/Drivers/Third-Party
    )
endif()
