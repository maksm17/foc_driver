cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME firmware)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${CMAKE_SOURCE_DIR}/App/Src/app_main.c
    ${CMAKE_SOURCE_DIR}/App/Src/board.c
    ${CMAKE_SOURCE_DIR}/App/Src/retarget.c
    ${CMAKE_SOURCE_DIR}/App/Src/uart.c
    ${CMAKE_SOURCE_DIR}/App/Src/cli.c
    ${CMAKE_SOURCE_DIR}/App/Src/adc_sense.c
    ${CMAKE_SOURCE_DIR}/App/Src/adc.c
    ${CMAKE_SOURCE_DIR}/App/Src/pwm.c
    ${CMAKE_SOURCE_DIR}/App/Src/drv8323.c
    ${CMAKE_SOURCE_DIR}/App/Src/protection.c
    ${CMAKE_SOURCE_DIR}/App/Src/watchdog.c
    ${CMAKE_SOURCE_DIR}/App/Src/timing.c
    ${CMAKE_SOURCE_DIR}/App/Src/foc.c
    ${CMAKE_SOURCE_DIR}/App/Src/angle.c
    ${CMAKE_SOURCE_DIR}/App/Src/cordic.c
    ${CMAKE_SOURCE_DIR}/App/Src/spi_bus.c
    ${CMAKE_SOURCE_DIR}/App/Src/mt6701_frame.c
    ${CMAKE_SOURCE_DIR}/App/Src/encoder_mt6701.c
    ${CMAKE_SOURCE_DIR}/App/Src/control.c
    ${CMAKE_SOURCE_DIR}/App/Src/motor.c
    ${CMAKE_SOURCE_DIR}/App/Src/calib.c
    ${CMAKE_SOURCE_DIR}/App/Src/params.c
    ${CMAKE_SOURCE_DIR}/App/Src/can.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${CMAKE_SOURCE_DIR}/App/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
