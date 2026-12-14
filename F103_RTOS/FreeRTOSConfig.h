/* F103RB 연습용 FreeRTOS 설정 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H
#include <stdint.h>

#define configUSE_PREEMPTION                    1
#define configCPU_CLOCK_HZ                      64000000UL
#define configTICK_RATE_HZ                      1000
#define configMAX_PRIORITIES                    5
#define configMINIMAL_STACK_SIZE                128         /* 워드 단위 = 512바이트 */
#define configTOTAL_HEAP_SIZE                   (10 * 1024)
#define configMAX_TASK_NAME_LEN                 10
#define configUSE_16_BIT_TICKS                  0
#define configUSE_MUTEXES                       1
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_TIMERS                        0
#define configCHECK_FOR_STACK_OVERFLOW          2           /* 스택 넘침 검사 -> vApplicationStackOverflowHook */
#define configUSE_MALLOC_FAILED_HOOK            1
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configSUPPORT_STATIC_ALLOCATION         0

/* 작업 목록 · CPU 사용률 보기 ('s' 명령) */
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    1
#define configGENERATE_RUN_TIME_STATS           1
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() do { (*(volatile uint32_t *)0xE000EDFC) |= (1u << 24); \
        (*(volatile uint32_t *)0xE0001004) = 0; (*(volatile uint32_t *)0xE0001000) |= 1u; } while (0)
#define portGET_RUN_TIME_COUNTER_VALUE()        ((*(volatile uint32_t *)0xE0001004) >> 6)   /* 1us 단위 */

#define INCLUDE_vTaskDelay                      1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_vTaskSuspend                    1

/* 인터럽트 우선순위 (F103 은 4비트, 숫자가 작을수록 높음)
 * 0~4 : RTOS 가 절대 막지 않음. 대신 RTOS 함수 못 부름  -> ADC(제어) · 차단
 * 5~15: RTOS 함수(...FromISR) 부를 수 있음, 임계 구역에서 잠깐 막힘 -> UART */
#define configPRIO_BITS                         4
#define configKERNEL_INTERRUPT_PRIORITY         (15 << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (5 << (8 - configPRIO_BITS))

void rtos_assert_failed(const char *file, int line);
#define configASSERT(x) if (!(x)) rtos_assert_failed(__FILE__, __LINE__)

#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler
#endif
