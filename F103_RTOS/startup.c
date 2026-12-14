/* 최소 시작 코드: 벡터 표 + .data 복사 + .bss 지우기 */
#include <stdint.h>
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern int main(void);
extern void __libc_init_array(void);
void Reset_Handler(void);
void Default_Handler(void) { for (;;) {} }
#define WEAK __attribute__((weak, alias("Default_Handler")))
void HardFault_Handler(void) WEAK;
void SVC_Handler(void) WEAK;       /* FreeRTOS: 첫 작업 시작 */
void PendSV_Handler(void) WEAK;    /* FreeRTOS: 작업 바꾸기 */
void SysTick_Handler(void) WEAK;   /* FreeRTOS: 1ms 틱 */
void ADC1_2_IRQHandler(void) WEAK;
void TIM1_BRK_IRQHandler(void) WEAK;
void USART2_IRQHandler(void) WEAK;

__attribute__((section(".isr_vector"), used))
void (*const vectors[16 + 60])(void) = {
    (void (*)(void))&_estack, Reset_Handler,
    Default_Handler, HardFault_Handler, Default_Handler, Default_Handler, Default_Handler,
    0, 0, 0, 0,
    SVC_Handler, Default_Handler, 0, PendSV_Handler, SysTick_Handler,
    [16 + 18] = ADC1_2_IRQHandler,
    [16 + 24] = TIM1_BRK_IRQHandler,
    [16 + 38] = USART2_IRQHandler,
};

void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss;) *d++ = 0;
    __libc_init_array();
    main();
    for (;;) {}
}
