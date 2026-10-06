#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void *gsrl_microros_allocate(size_t size, void *state);
void gsrl_microros_deallocate(void *pointer, void *state);
void *gsrl_microros_reallocate(void *pointer, size_t size, void *state);
void *gsrl_microros_zero_allocate(
    size_t number_of_elements,
    size_t size_of_element,
    void *state);

#ifdef __cplusplus
}
#endif
