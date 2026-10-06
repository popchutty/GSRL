cmake_minimum_required(VERSION 3.22)

project(gsrl LANGUAGES C CXX)

add_library(${PROJECT_NAME} OBJECT)

set(CMSISCORE "${CMAKE_SOURCE_DIR}/CubeMX_BSP/Drivers/CMSIS/Core")
add_subdirectory(Dependence/CMSIS-DSP)
add_subdirectory(Dependence/eigen)

file(GLOB_RECURSE GSRL_ALGORITHM_SOURCES CONFIGURE_DEPENDS
    "Algorithm/src/*.c"
    "Algorithm/src/*.cpp"
)

file(GLOB_RECURSE GSRL_DEVICE_SOURCES CONFIGURE_DEPENDS
    "Device/src/*.c"
    "Device/src/*.cpp"
)

file(GLOB_RECURSE GSRL_DRIVER_SOURCES CONFIGURE_DEPENDS
    "Driver/src/*.c"
    "Driver/src/*.cpp"
)

option(GSRL_ENABLE_MICROROS "Build the optional micro-ROS middleware component" OFF)
option(GSRL_ENABLE_LUDLC "Build the optional LuDLC FreeRTOS/CAN middleware" OFF)

if(GSRL_ENABLE_LUDLC)
    add_library(gsrl_ludlc STATIC
        Dependence/ludlc/src/lib/ludlc.c
        Middleware/LuDLC/port/freertos/ludlc_freertos_platform.c
    )
    target_include_directories(gsrl_ludlc
        PUBLIC
            Dependence/ludlc/src/include
            Middleware/LuDLC/port/freertos
        PRIVATE
            Dependence/ludlc/src/lib/include
    )
    target_compile_definitions(gsrl_ludlc PUBLIC
        CONFIG_LUDLC_MAX_PAYLOAD_SIZE=32
        CONFIG_LUDLC_WINDOW=4
        CONFIG_LUDLC_CSUM_BITS=16
        CONFIG_LUDLC_CONN_CSUM_CONFIG=1
        CONFIG_LUDLC_MT=1
    )
    set_source_files_properties(Dependence/ludlc/src/lib/ludlc.c PROPERTIES
        COMPILE_OPTIONS "-Wno-sign-compare;-Wno-unused-parameter"
    )
    target_compile_features(gsrl_ludlc PUBLIC c_std_11)
    target_link_libraries(gsrl_ludlc PUBLIC stm32cubemx)
endif()

file(GLOB_RECURSE GSRL_TRANSPORT_SOURCES CONFIGURE_DEPENDS
    "Middleware/Transport/src/*.cpp"
)

set(GSRL_LUDLC_SOURCES)
if(GSRL_ENABLE_LUDLC)
    file(GLOB_RECURSE GSRL_LUDLC_SOURCES CONFIGURE_DEPENDS
        "Middleware/LuDLC/src/*.c"
        "Middleware/LuDLC/src/*.cpp"
    )
endif()

set(GSRL_MICROROS_SOURCES)
if(GSRL_ENABLE_MICROROS)
    if(NOT TARGET microros)
        set(GSRL_MICROROS_DEPENDENCY_DIR
            "${CMAKE_CURRENT_SOURCE_DIR}/Dependence/micro_ros_stm32cubemx_utils/microros_static_library_ide/libmicroros")
        set(MICROROS_INCLUDE_DIR "${MICROROS_INCLUDE_DIR}" CACHE PATH
            "Directory containing the generated micro-ROS headers")
        set(MICROROS_LIBRARY "${MICROROS_LIBRARY}" CACHE FILEPATH
            "Path to the generated libmicroros.a")
        if(MICROROS_INCLUDE_DIR STREQUAL "")
            set(MICROROS_INCLUDE_DIR "${GSRL_MICROROS_DEPENDENCY_DIR}/include"
                CACHE PATH "Directory containing the generated micro-ROS headers" FORCE)
        endif()
        if(MICROROS_LIBRARY STREQUAL "")
            set(MICROROS_LIBRARY "${GSRL_MICROROS_DEPENDENCY_DIR}/libmicroros.a"
                CACHE FILEPATH "Path to the generated libmicroros.a" FORCE)
        endif()

        if(NOT IS_DIRECTORY "${MICROROS_INCLUDE_DIR}" OR
           NOT EXISTS "${MICROROS_LIBRARY}")
            message(FATAL_ERROR
                "GSRL_ENABLE_MICROROS requires either an existing 'microros' "
                "CMake target or both MICROROS_INCLUDE_DIR and MICROROS_LIBRARY")
        endif()
        if(NOT EXISTS "${MICROROS_INCLUDE_DIR}/gary_msgs/msg/auto_aim.h")
            message(FATAL_ERROR
                "micro-ROS headers do not include gary_msgs; regenerate "
                "libmicroros.a after adding the InfantryContact interfaces")
        endif()

        add_library(microros STATIC IMPORTED GLOBAL)
        set_target_properties(microros PROPERTIES
            IMPORTED_LOCATION "${MICROROS_LIBRARY}"
            INTERFACE_INCLUDE_DIRECTORIES "${MICROROS_INCLUDE_DIR}"
        )
    endif()

    file(GLOB_RECURSE GSRL_MICROROS_SOURCES CONFIGURE_DEPENDS
        "Middleware/MicroROS/src/*.c"
        "Middleware/MicroROS/src/*.cpp"
    )
endif()

target_sources(${PROJECT_NAME} PRIVATE
    ${GSRL_ALGORITHM_SOURCES}
    ${GSRL_DEVICE_SOURCES}
    ${GSRL_DRIVER_SOURCES}
    ${GSRL_TRANSPORT_SOURCES}
    ${GSRL_LUDLC_SOURCES}
    ${GSRL_MICROROS_SOURCES}
)

target_include_directories(${PROJECT_NAME} PUBLIC
    Include
    Algorithm/inc
    Device/inc
    Driver/inc
    Middleware/Transport/inc
    $<$<BOOL:${GSRL_ENABLE_LUDLC}>:${CMAKE_CURRENT_SOURCE_DIR}/Middleware/LuDLC/inc>
    $<$<BOOL:${GSRL_ENABLE_MICROROS}>:${CMAKE_CURRENT_SOURCE_DIR}/Middleware/MicroROS/inc>
)

if(GSRL_ENABLE_LUDLC)
    target_include_directories(${PROJECT_NAME} PRIVATE
        Dependence/ludlc/src/lib/include
    )
endif()

target_compile_definitions(${PROJECT_NAME} PUBLIC
    EIGEN_NO_MALLOC
    GSRL_ENABLE_LUDLC=$<BOOL:${GSRL_ENABLE_LUDLC}>
    GSRL_ENABLE_MICROROS=$<BOOL:${GSRL_ENABLE_MICROROS}>
)

target_compile_features(${PROJECT_NAME} PUBLIC
    c_std_11
    cxx_std_17
)

target_link_libraries(${PROJECT_NAME} PUBLIC
    stm32cubemx
    CMSISDSP
    eigen
    $<$<BOOL:${GSRL_ENABLE_LUDLC}>:gsrl_ludlc>
    $<$<BOOL:${GSRL_ENABLE_MICROROS}>:microros>
)
