/**
 ******************************************************************************
 * @file           : freertos_heap.c
 * @brief          : 按目标芯片选择应用提供的 FreeRTOS 堆所在的链接段。
 ******************************************************************************
 */

#include "FreeRTOS.h"

#if configAPPLICATION_ALLOCATED_HEAP
/* F407 的链接脚本把 .ccmram 映射到 CPU 专用 RAM；其他芯片默认使用 .bss。 */
#if defined(STM32F407xx)
#define FREERTOS_HEAP_SECTION __attribute__((section(".ccmram")))
#else
#define FREERTOS_HEAP_SECTION
#endif

_Alignas(portBYTE_ALIGNMENT) uint8_t ucHeap[configTOTAL_HEAP_SIZE] FREERTOS_HEAP_SECTION;
#endif
