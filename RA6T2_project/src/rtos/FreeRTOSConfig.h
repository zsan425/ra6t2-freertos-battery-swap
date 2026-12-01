/*
 * FreeRTOS Kernel V11.1.0 Configuration for Renesas RA6T2 (ARM Cortex-M33, 120MHz, 64KB SRAM)
 * Project: Auto Battery Swap System
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

extern uint32_t SystemCoreClock;

/*-----------------------------------------------------------
 * Application specific definitions.
 *----------------------------------------------------------*/
#define configUSE_PREEMPTION                            1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION         0
#define configUSE_TICKLESS_IDLE                         0
#define configCPU_CLOCK_HZ                              ( SystemCoreClock )
#define configTICK_RATE_HZ                              ( ( TickType_t ) 1000 )
#define configMAX_PRIORITIES                            ( 8 )
#define configMINIMAL_STACK_SIZE                        ( ( uint16_t ) 128 )
#define configMAX_TASK_NAME_LEN                         ( 16 )
#define configUSE_16_BIT_TICKS                          0
#define configIDLE_SHOULD_YIELD                         1
#define configUSE_TASK_NOTIFICATIONS                    1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES           2
#define configUSE_MUTEXES                               1
#define configUSE_RECURSIVE_MUTEXES                     1
#define configUSE_COUNTING_SEMAPHORES                   1
#define configQUEUE_REGISTRY_SIZE                       8
#define configUSE_QUEUE_SETS                            0
#define configUSE_TIME_SLICING                          1
#define configUSE_NEWLIB_REENTRANT                      0
#define configENABLE_BACKWARD_COMPATIBILITY             0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS         0
#define configSTACK_DEPTH_TYPE                          uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE                size_t

/* Memory allocation related definitions. */
#define configSUPPORT_STATIC_ALLOCATION                 0
#define configSUPPORT_DYNAMIC_ALLOCATION                1
#define configTOTAL_HEAP_SIZE                           ( ( size_t ) ( 28 * 1024 ) )
#define configAPPLICATION_ALLOCATED_HEAP                0

/* Hook function related definitions. */
#define configUSE_IDLE_HOOK                             0
#define configUSE_TICK_HOOK                             1
#define configCHECK_FOR_STACK_OVERFLOW                  2
#define configUSE_MALLOC_FAILED_HOOK                    1
#define configUSE_DAEMON_TASK_STARTUP_HOOK              0

/* Run time and task stats gathering related definitions (backed by Cortex-M33 DWT->CYCCNT). */
uint32_t RTOS_GetRunTimeCounter( void );
#define configGENERATE_RUN_TIME_STATS                   1
#define configUSE_TRACE_FACILITY                        1
#define configUSE_STATS_FORMATTING_FUNCTIONS            0
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()        do {} while ( 0 )
#define portGET_RUN_TIME_COUNTER_VALUE()                RTOS_GetRunTimeCounter()

/* Co-routine related definitions. */
#define configUSE_CO_ROUTINES                           0
#define configMAX_CO_ROUTINE_PRIORITIES                 ( 2 )

/* Software timer related definitions. */
#define configUSE_TIMERS                                1
#define configTIMER_TASK_PRIORITY                       ( 3 )
#define configTIMER_QUEUE_LENGTH                        8
#define configTIMER_TASK_STACK_DEPTH                    ( 256 )

/* Cortex-M33 (RA6T2 Flat Project - Secure Side only, FPU enabled, MPU disabled). */
#define configENABLE_FPU                                1
#define configENABLE_MPU                                0
#define configENABLE_TRUSTZONE                          0
#define configRUN_FREERTOS_SECURE_ONLY                  1
#define configMAX_SYSCALL_INTERRUPT_PRIORITY            ( 5U << 4U )
#define configKERNEL_INTERRUPT_PRIORITY                 ( 15U << 4U )

/* Assert handler (safe motor stop before halting). */
void RTOS_AssertFailed( const char * file, int line );
#define configASSERT( x )                               if( ( x ) == 0 ) { RTOS_AssertFailed( __FILE__, __LINE__ ); }

/* Optional functions - INCLUDE_xxx */
#define INCLUDE_vTaskPrioritySet                        1
#define INCLUDE_uxTaskPriorityGet                       1
#define INCLUDE_vTaskDelete                             1
#define INCLUDE_vTaskSuspend                            1
#define INCLUDE_xResumeFromISR                          1
#define INCLUDE_vTaskDelayUntil                         1
#define INCLUDE_vTaskDelay                              1
#define INCLUDE_xTaskGetSchedulerState                  1
#define INCLUDE_xTaskGetCurrentTaskHandle               1
#define INCLUDE_uxTaskGetStackHighWaterMark             1
#define INCLUDE_xTaskGetIdleTaskHandle                  1
#define INCLUDE_eTaskGetState                           1
#define INCLUDE_xEventGroupSetBitFromISR                1
#define INCLUDE_xTimerPendFunctionCall                  1
#define INCLUDE_xTaskAbortDelay                         0
#define INCLUDE_xTaskGetHandle                          0
#define INCLUDE_xTaskResumeFromISR                      1

#endif /* FREERTOS_CONFIG_H */
