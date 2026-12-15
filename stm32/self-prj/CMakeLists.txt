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
set(CMAKE_PROJECT_NAME self-prj)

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
    Core/Src/motor.c
    Core/Src/encoder.c
    Core/Src/pid.c
    Core/Src/imu.c
    Core/Src/can_protocol.c
    Core/Src/rtt_console.c
    Core/Src/oled.c
    Core/Src/servo.c
    Core/Src/gimbal.c
    Core/Src/ackermann.c
    Core/Src/calib.c
    Third_Party/RTT/SEGGER_RTT.c
    Third_Party/RTT/SEGGER_RTT_printf.c
    Third_Party/U8g2/u8g2_setup.c
    Third_Party/U8g2/u8g2_d_setup.c
    Third_Party/U8g2/u8g2_d_memory.c
    Third_Party/U8g2/u8g2_buffer.c
    Third_Party/U8g2/u8g2_cleardisplay.c
    Third_Party/U8g2/u8g2_font.c
    Third_Party/U8g2/u8g2_fonts.c
    Third_Party/U8g2/u8g2_hvline.c
    Third_Party/U8g2/u8g2_intersection.c
    Third_Party/U8g2/u8g2_kerning.c
    Third_Party/U8g2/u8g2_line.c
    Third_Party/U8g2/u8g2_ll_hvline.c
    Third_Party/U8g2/u8g2_box.c
    Third_Party/U8g2/u8g2_circle.c
    Third_Party/U8g2/u8g2_polygon.c
    Third_Party/U8g2/u8x8_setup.c
    Third_Party/U8g2/u8x8_8x8.c
    Third_Party/U8g2/u8x8_display.c
    Third_Party/U8g2/u8x8_cad.c
    Third_Party/U8g2/u8x8_byte.c
    Third_Party/U8g2/u8x8_gpio.c
    Third_Party/U8g2/u8x8_d_ssd1306_128x64_noname.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Inc
    Third_Party/RTT
    Third_Party/U8g2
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
