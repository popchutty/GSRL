# Flags consumed by the official micro-ROS STM32CubeMX static-library builder.
# They must match CubeMX_BSP/cmake/gcc-arm-none-eabi.cmake.
CFLAGS = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os \
         -DSTM32F407xx -DUSE_HAL_DRIVER
