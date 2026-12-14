cmake_minimum_required(VERSION 3.22)

project(gsrl LANGUAGES C CXX)

add_library(${PROJECT_NAME} OBJECT)

set(CMSISCORE "${CMAKE_SOURCE_DIR}/CubeMX_BSP/Drivers/CMSIS/Core")
add_subdirectory(Dependence/CMSIS-DSP)
add_subdirectory(Dependence/eigen)

option(GSRL_ENABLE_MICROROS "Build the micro-ROS middleware component" OFF)

file(GLOB_RECURSE GSRL_ALGORITHM_SOURCES
    "Algorithm/src/*.c"
    "Algorithm/src/*.cpp"
)

file(GLOB_RECURSE GSRL_DEVICE_SOURCES
    "Device/src/*.c"
    "Device/src/*.cpp"
)

file(GLOB_RECURSE GSRL_DRIVER_SOURCES
    "Driver/src/*.c"
    "Driver/src/*.cpp"
)

file(GLOB_RECURSE GSRL_TRANSPORT_SOURCES
    "Middleware/Transport/src/*.c"
    "Middleware/Transport/src/*.cpp"
)

set(GSRL_MICROROS_SOURCES)
if(GSRL_ENABLE_MICROROS)
    if(NOT TARGET microros)
        set(MICROROS_INCLUDE_DIR "" CACHE PATH "Override the bundled micro-ROS headers")
        set(MICROROS_LIBRARY "" CACHE FILEPATH "Override the bundled micro-ROS archive")
        if(NOT MICROROS_INCLUDE_DIR OR NOT MICROROS_LIBRARY)
            set(bundle "${CMAKE_CURRENT_SOURCE_DIR}/Dependence/microros-stm32f407.tar.gz")
            set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${bundle}")
            file(SHA256 "${bundle}" bundle_hash)
            string(SUBSTRING "${bundle_hash}" 0 12 bundle_id)
            set(bundle_dir "${CMAKE_CURRENT_BINARY_DIR}/uros-${bundle_id}")
            if(NOT EXISTS "${bundle_dir}/.complete")
                file(ARCHIVE_EXTRACT INPUT "${bundle}" DESTINATION "${bundle_dir}")
                file(TOUCH "${bundle_dir}/.complete")
            endif()
            if(NOT MICROROS_INCLUDE_DIR)
                set(MICROROS_INCLUDE_DIR "${bundle_dir}/include")
            endif()
            if(NOT MICROROS_LIBRARY)
                set(MICROROS_LIBRARY "${bundle_dir}/libmicroros.a")
            endif()
        endif()

        if(NOT EXISTS "${MICROROS_LIBRARY}" OR NOT EXISTS "${MICROROS_INCLUDE_DIR}/rcl/rcl.h")
            message(FATAL_ERROR "Invalid micro-ROS library or headers: ${MICROROS_LIBRARY}, ${MICROROS_INCLUDE_DIR}")
        endif()

        add_library(microros STATIC IMPORTED GLOBAL)
        set_target_properties(microros PROPERTIES
            IMPORTED_LOCATION "${MICROROS_LIBRARY}"
            INTERFACE_INCLUDE_DIRECTORIES "${MICROROS_INCLUDE_DIR}"
        )
    endif()

    file(GLOB_RECURSE GSRL_MICROROS_SOURCES
        "Middleware/MicroROS/src/*.c"
        "Middleware/MicroROS/src/*.cpp"
    )
    # 通过 XRCE 回调采集四个时间戳，并统一换算时间。
    target_link_options(${PROJECT_NAME} INTERFACE
        "LINKER:--wrap=uxr_sync_session"
        "LINKER:--wrap=uxr_epoch_nanos"
        "LINKER:--wrap=uxr_epoch_millis"
    )
    # 调试构建也优化时钟读取和拟合，拟合计算分散到各个发布周期。
    set_source_files_properties(Middleware/MicroROS/src/mid_microros_time_sync.cpp
        Middleware/MicroROS/src/mid_microros_time.c
        PROPERTIES COMPILE_OPTIONS "-O2")
endif()

target_sources(${PROJECT_NAME} PRIVATE
    ${GSRL_ALGORITHM_SOURCES}
    ${GSRL_DEVICE_SOURCES}
    ${GSRL_DRIVER_SOURCES}
    ${GSRL_TRANSPORT_SOURCES}
    ${GSRL_MICROROS_SOURCES}
)

target_include_directories(${PROJECT_NAME} PUBLIC
    Include
    Algorithm/inc
    Device/inc
    Driver/inc
    Middleware/Transport/inc
    $<$<BOOL:${GSRL_ENABLE_MICROROS}>:${CMAKE_CURRENT_SOURCE_DIR}/Middleware/MicroROS/inc>
)

target_compile_definitions(${PROJECT_NAME} PUBLIC
    EIGEN_NO_MALLOC
    INTERFACE GSRL_ENABLE_MICROROS=$<BOOL:${GSRL_ENABLE_MICROROS}>
)

target_compile_features(${PROJECT_NAME} PUBLIC
    c_std_11
    cxx_std_17
)

target_link_libraries(${PROJECT_NAME} PUBLIC 
    stm32cubemx
    CMSISDSP
    eigen
    $<$<BOOL:${GSRL_ENABLE_MICROROS}>:microros>
)
