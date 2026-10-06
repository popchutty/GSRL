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
set(CMAKE_PROJECT_NAME GMStdRobotLib)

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

# Add GSRL sources
add_subdirectory(GSRL)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
set(GSRL_CAN_TEST_ROLE "OFF" CACHE STRING "CAN board test role: OFF, TX, RX")
set_property(CACHE GSRL_CAN_TEST_ROLE PROPERTY STRINGS OFF TX RX)
set(GSRL_LUDLC_TEST_ROLE "OFF" CACHE STRING "LuDLC CAN test role: OFF, TX, RX")
set_property(CACHE GSRL_LUDLC_TEST_ROLE PROPERTY STRINGS OFF TX RX)

if(NOT GSRL_CAN_TEST_ROLE STREQUAL "OFF" AND
   NOT GSRL_LUDLC_TEST_ROLE STREQUAL "OFF")
    message(FATAL_ERROR "Select only one CAN test role")
elseif(GSRL_CAN_TEST_ROLE STREQUAL "OFF" AND
       GSRL_LUDLC_TEST_ROLE STREQUAL "OFF")
    if(NOT GSRL_ENABLE_MICROROS)
        message(FATAL_ERROR "Gimbal firmware requires GSRL_ENABLE_MICROROS=ON")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GSRL_GIMBAL_APP=1)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Task/src/tsk_gimbal.cpp
        Task/src/tsk_imu.cpp
        Task/src/tsk_isr.cpp
        Task/src/dvc_vofa.cpp
        Task/src/tsk_gimbal_ros.cpp
        Chariot/src/crt_gimbal.cpp
        Chariot/src/gimbal_command.cpp
    )
elseif(GSRL_CAN_TEST_ROLE STREQUAL "TX" OR GSRL_CAN_TEST_ROLE STREQUAL "RX")
    if(GSRL_ENABLE_MICROROS)
        message(FATAL_ERROR "CAN board test requires GSRL_ENABLE_MICROROS=OFF")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Task/src/tsk_can_test.cpp)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        GSRL_CAN_TEST_TX=$<STREQUAL:${GSRL_CAN_TEST_ROLE},TX>)
elseif(GSRL_LUDLC_TEST_ROLE STREQUAL "TX" OR
       GSRL_LUDLC_TEST_ROLE STREQUAL "RX")
    if(GSRL_ENABLE_MICROROS)
        message(FATAL_ERROR "LuDLC board test requires GSRL_ENABLE_MICROROS=OFF")
    endif()
    if(NOT GSRL_ENABLE_LUDLC)
        message(FATAL_ERROR "LuDLC board test requires GSRL_ENABLE_LUDLC=ON")
    endif()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Task/src/tsk_ludlc_can_test.cpp)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        GSRL_LUDLC_TEST_TX=$<STREQUAL:${GSRL_LUDLC_TEST_ROLE},TX>)
else()
    message(FATAL_ERROR "CAN test roles must be OFF, TX or RX")
endif()

if(GSRL_ENABLE_MICROROS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Task/src/tsk_microros.cpp
    )
endif()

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
