cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME tire_temp_vs-code)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C, and CXX languages
enable_language(C ASM CXX)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

set(PUTM_CAN_BACKEND "STM32" CACHE STRING "Select backend" FORCE)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(${PROJECT_SOURCE_DIR}/Core/Inc/PUTM_EV_CAN_LIBRARY)
# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${PROJECT_SOURCE_DIR}/Core/Src/diag.c
    ${PROJECT_SOURCE_DIR}/Core/Src/mcu_monitor.c
    ${PROJECT_SOURCE_DIR}/Core/Src/mlx90621.c
    ${PROJECT_SOURCE_DIR}/Core/Src/tts_can.cpp
    ${PROJECT_SOURCE_DIR}/Core/Src/tts_led.c
    ${PROJECT_SOURCE_DIR}/Core/Src/tts_wdg.c
    ${PROJECT_SOURCE_DIR}/Core/Src/tts_zones.c
 
)

# Dodanie biblioteki CAN ( upewnij sie , ze sciezka jest poprawna )
# Library is already added above via Core/Inc/PUTM_EV_CAN_LIBRARY

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    "${PROJECT_SOURCE_DIR}/Core/Inc"
    "${PROJECT_SOURCE_DIR}/Core/Inc" # Parent directory of PUTM_EV_CAN_LIBRARY
    "${PROJECT_SOURCE_DIR}/Core/Inc/PUTM_EV_CAN_LIBRARY/include"
    "${PROJECT_SOURCE_DIR}/Core/Inc/PUTM_EV_CAN_LIBRARY/database"
)


# Add project symbols (macros)
# Wheel this board is built for: selects the CAN ID and message (Core/Src/tts_can.cpp).
set(TTS_WHEEL "RR" CACHE STRING "Wheel position: FL, FR, RL or RR")
set_property(CACHE TTS_WHEEL PROPERTY STRINGS FL FR RL RR)
if(NOT TTS_WHEEL MATCHES "^(FL|FR|RL|RR)$")
    message(FATAL_ERROR "TTS_WHEEL must be FL, FR, RL or RR (got '${TTS_WHEEL}')")
endif()
message("Wheel: " ${TTS_WHEEL})

target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    TTS_WHEEL_${TTS_WHEEL}=1
)
# Remove wrong libob.a library dependency when using cpp files
#list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    putm_ev_can
    # Add user defined libraries
)


