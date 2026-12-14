/**
 ******************************************************************************
 * @file           : mid_microros_allocator.h
 * @brief          : 声明供 micro-ROS 注册的分配、释放、重分配和清零分配回调。
 ******************************************************************************
 */

#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void *microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void *microros_reallocate(void *pointer, size_t size, void *state);
void *microros_zero_allocate(
    size_t number_of_elements,
    size_t size_of_element,
    void *state);

#ifdef __cplusplus
}
#endif
