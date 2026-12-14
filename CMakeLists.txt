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
set(CMAKE_PROJECT_NAME SentryGimbal)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable colored diagnostics
set(CMAKE_COLOR_DIAGNOSTICS ON)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Relink whenever the SRAM/CCM placement changes, even without source edits.
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_SOURCE_DIR}/CubeMX_BSP/STM32F407XX_FLASH.ld")

# Include auto-generation config script
include(${CMAKE_SOURCE_DIR}/cmake/generate-config.cmake)

# Add STM32CubeMX generated sources
add_subdirectory(CubeMX_BSP/cmake/stm32cubemx)

option(GSRL_ENABLE_MICROROS "Enable micro-ROS for the NUC" ON)
if(NOT GSRL_ENABLE_MICROROS)
    message(FATAL_ERROR "NUC communication requires GSRL_ENABLE_MICROROS=ON")
endif()

# Add GSRL sources
add_subdirectory(GSRL)

if(GSRL_ENABLE_MICROROS)
    # 由应用提供 CCM RAM 中的任务堆，为 DMA 缓冲区留出普通 SRAM。
    target_sources(FreeRTOS PRIVATE GSRL/Middleware/Config/freertos_heap.c)
    target_compile_definitions(FreeRTOS PRIVATE configAPPLICATION_ALLOCATED_HEAP=1)
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GSRL_GIMBAL_APP=1)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Task/src/tsk_gimbal.cpp
    Task/src/tsk_imu.cpp
    Task/src/tsk_isr.cpp
    Task/src/dvc_vofa.cpp
    Task/src/dvc_buzzer.cpp
    Task/src/tsk_gimbal_ros.cpp
    Task/src/tsk_microros.cpp
    Chariot/src/crt_gimbal.cpp
    Chariot/src/gimbal_command.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Task/inc
    Chariot/inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Add compile options
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined compile options
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined link options
    -u _printf_float
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    gsrl
)
