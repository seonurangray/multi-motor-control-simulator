#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
void firmware_assert_failed(void);
#ifdef __cplusplus
}
#endif

#define configUSE_PREEMPTION                    1
#define configCPU_CLOCK_HZ                      160000000UL
#define configTICK_RATE_HZ                      1000U
#define configMAX_PRIORITIES                    4U
#define configMINIMAL_STACK_SIZE                160U
#define configMAX_TASK_NAME_LEN                 12U
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_TIMERS                        0
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MUTEXES                       0
#define configUSE_COUNTING_SEMAPHORES           0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configPRIO_BITS                         4U
#define configKERNEL_INTERRUPT_PRIORITY         (15U << (8U - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (5U << (8U - configPRIO_BITS))
#define configASSERT(condition) do { if (!(condition)) firmware_assert_failed(); } while (0)
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_vTaskDelay                      1
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
