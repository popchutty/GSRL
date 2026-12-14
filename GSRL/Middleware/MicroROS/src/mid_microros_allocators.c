/**
 ******************************************************************************
 * @file           : mid_microros_allocators.c
 * @brief          : 使用 FreeRTOS 堆实现 micro-ROS 分配回调，记录块大小以支持重分配。
 ******************************************************************************
 */

#include "mid_microros_allocator.h"

#include "FreeRTOS.h"
#include "para_microros.h"

#include <stdint.h>
#include <string.h>

void *microros_allocate(size_t size, void *state)
{
    (void)state;
    if ((size == 0U) ||
        (size > (SIZE_MAX - GSRL_MICROROS_ALLOC_HEADER_SIZE))) {
        return NULL;
    }

    uint8_t *block =
        (uint8_t *)pvPortMalloc(size + GSRL_MICROROS_ALLOC_HEADER_SIZE);
    if (block == NULL) {
        return NULL;
    }
    *((size_t *)block) = size;
    return block + GSRL_MICROROS_ALLOC_HEADER_SIZE;
}

void microros_deallocate(void *pointer, void *state)
{
    (void)state;
    if (pointer != NULL) {
        vPortFree((uint8_t *)pointer - GSRL_MICROROS_ALLOC_HEADER_SIZE);
    }
}

void *microros_reallocate(void *pointer, size_t size, void *state)
{
    if (pointer == NULL) {
        return microros_allocate(size, state);
    }
    if (size == 0U) {
        microros_deallocate(pointer, state);
        return NULL;
    }

    uint8_t *old_block =
        (uint8_t *)pointer - GSRL_MICROROS_ALLOC_HEADER_SIZE;
    const size_t old_size = *((size_t *)old_block);
    void *new_pointer     = microros_allocate(size, state);
    if (new_pointer == NULL) {
        return NULL;
    }
    memcpy(new_pointer, pointer, old_size < size ? old_size : size);
    microros_deallocate(pointer, state);
    return new_pointer;
}

void *microros_zero_allocate(
    size_t number_of_elements,
    size_t size_of_element,
    void *state)
{
    if ((size_of_element != 0U) &&
        (number_of_elements > (SIZE_MAX / size_of_element))) {
        return NULL;
    }

    const size_t total_size = number_of_elements * size_of_element;
    void *pointer           = microros_allocate(total_size, state);
    if (pointer != NULL) {
        memset(pointer, 0, total_size);
    }
    return pointer;
}
