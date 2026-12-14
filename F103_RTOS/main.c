/* NUCLEO-F103RB 연습 5: FreeRTOS 로 일 나누기 (H755 펌웨어 구조 미리 연습)
 *
 *  [인터럽트 - RTOS 보다 위, RTOS 함수 안 부름]
 *    ADC1_2 (우선순위 2): PWM 꼭대기마다 20kHz. A1 읽고 '제어 계산' 흉내. 걸린 시간 잼
 *    TIM1_BRK (우선순위 1): 하드웨어 차단 기록
 *  [인터럽트 - RTOS 함수 부름]
 *    USART2 (우선순위 6): 받은 글자를 큐로 cmd 작업에 넘김
 *  [작업]
 *    mon (4, 1ms 주기): 제어 인터럽트가 멈추지 않았는지 감시 -> 3ms 멈추면 소프트웨어 차단
 *    cmd (3): COM9 명령 처리
 *    tel (1, 1초 주기): 상태 출력
 *    led (1): arm 이면 켜짐, 아니면 1Hz 깜빡임, 차단 뒤엔 빠르게
 *
 *  COM9 명령: a=arm/disarm  t=핀 차단(PA0 LOW)  r=풀기  +/-=듀티
 *             x=ADC 트리거 끊기/잇기 (제어 멈춤 흉내 -> mon 이 차단하는지)  s=작업 목록 · CPU 사용률
 *  선: A0(PA0) <-> PB12 (연습 4 그대로) */
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <sys/stat.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_CR      REG(0x40021000)
#define RCC_CFGR    REG(0x40021004)
#define RCC_AHBENR  REG(0x40021014)
#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)
#define FLASH_ACR   REG(0x40022000)
#define GPIOA_CRL   REG(0x40010800)
#define GPIOA_CRH   REG(0x40010804)
#define GPIOA_IDR   REG(0x40010808)
#define GPIOA_BSRR  REG(0x40010810)
#define GPIOB_CRH   REG(0x40010C04)
#define GPIOB_IDR   REG(0x40010C08)
#define GPIOB_BSRR  REG(0x40010C10)
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
#define TIM1_CR1    REG(0x40012C00)
#define TIM1_CR2    REG(0x40012C04)
#define TIM1_DIER   REG(0x40012C0C)
#define TIM1_SR     REG(0x40012C10)
#define TIM1_EGR    REG(0x40012C14)
#define TIM1_CCMR1  REG(0x40012C18)
#define TIM1_CCER   REG(0x40012C20)
#define TIM1_CNT    REG(0x40012C24)
#define TIM1_PSC    REG(0x40012C28)
#define TIM1_ARR    REG(0x40012C2C)
#define TIM1_RCR    REG(0x40012C30)
#define TIM1_CCR1   REG(0x40012C34)
#define TIM1_BDTR   REG(0x40012C44)
#define ADC1_SR     REG(0x40012400)
#define ADC1_CR1    REG(0x40012404)
#define ADC1_CR2    REG(0x40012408)
#define ADC1_SMPR1  REG(0x4001240C)
#define ADC1_SMPR2  REG(0x40012410)
#define ADC1_SQR1   REG(0x4001242C)
#define ADC1_SQR3   REG(0x40012434)
#define ADC1_JSQR   REG(0x40012438)
#define ADC1_JDR1   REG(0x4001243C)
#define DMA1_CCR1   REG(0x40020008)
#define DMA1_CNDTR1 REG(0x4002000C)
#define DMA1_CPAR1  REG(0x40020010)
#define DMA1_CMAR1  REG(0x40020014)
#define NVIC_ISER0  REG(0xE000E100)
#define NVIC_ISER1  REG(0xE000E104)
#define NVIC_ICPR0  REG(0xE000E280)
#define NVIC_IPR(n) (*(volatile uint8_t *)(0xE000E400 + (n)))
#define DWT_CYCCNT  REG(0xE0001004)

#define SYSCLK   64000000UL
#define PWM_HZ   20000UL
#define PWM_ARR  (SYSCLK / (2 * PWM_HZ))
#define MOE      (1u << 15)

/* ================= 하드웨어 준비 (연습 2~4 와 같음) ================= */
static void clock_64mhz(void)
{
    FLASH_ACR = (1u << 4) | 2;
    RCC_CFGR = (0xEu << 18) | (4u << 8) | (2u << 14);
    RCC_CR |= (1u << 24); while (!(RCC_CR & (1u << 25))) {}
    RCC_CFGR |= 2u; while (((RCC_CFGR >> 2) & 3u) != 2u) {}
}

static void uart_putc(char c) { while (!(USART2_SR & (1u << 7))) {} USART2_DR = (uint8_t)c; }
static void uart_puts(const char *s) { while (*s) { if (*s == '\n') uart_putc('\r'); uart_putc(*s++); } }
int _write(int fd, char *buf, int len) { (void)fd; for (int i = 0; i < len; i++) { if (buf[i] == '\n') uart_putc('\r'); uart_putc(buf[i]); } return len; }
int _close(int f) { (void)f; return -1; }
int _fstat(int f, struct stat *st) { (void)f; st->st_mode = S_IFCHR; return 0; }
int _isatty(int f) { (void)f; return 1; }
int _lseek(int f, int p, int d) { (void)f; (void)p; (void)d; return 0; }
int _read(int f, char *p, int n) { (void)f; (void)p; (void)n; return 0; }

static void pwm_init(void)
{
    GPIOA_CRH = (GPIOA_CRH & ~0xFu) | 0xBu;                                    /* PA8 CH1 */
    GPIOB_CRH = (GPIOB_CRH & ~(0xFFu << 16)) | (0xBu << 20) | (0x8u << 16);    /* PB13 CH1N, PB12 BKIN 입력 */
    GPIOB_BSRR = (1u << 12);                                                    /* PB12 풀업 */
    TIM1_PSC = 0; TIM1_ARR = PWM_ARR; TIM1_RCR = 1;
    TIM1_CCMR1 = (6u << 4) | (1u << 3);
    TIM1_CCER = (1u << 0) | (1u << 2);
    TIM1_BDTR = (1u << 12) | (1u << 10) | (1u << 11) | 32;                      /* BKE, LOW 차단, OSSI · OSSR, 500ns */
    TIM1_CCR1 = PWM_ARR / 2;
    /* 꼭대기에서 ADC 트리거: 내려가는 방향으로 출발 (연습 3 에서 찾은 방법) */
    TIM1_CR1 = 0; TIM1_CR1 = 0;
    TIM1_EGR = 1;
    TIM1_CR1 = (1u << 4); TIM1_CNT = PWM_ARR / 2;
    TIM1_CR1 = (1u << 4) | (1u << 5) | (1u << 7);
    TIM1_CR2 = (2u << 4);                                                       /* TRGO = 업데이트 */
    TIM1_SR = 0;
    TIM1_CR1 |= 1u;
}

static volatile uint16_t slow[2];   /* DMA: [0]=기준전압 [1]=온도 */
static void adc_init(void)
{
    GPIOA_CRL &= ~(0xFu << 4);                      /* PA1(A1) 아날로그 */
    RCC_AHBENR |= 1u;
    ADC1_CR2 = (1u << 23) | 1u;
    for (volatile int i = 0; i < 20000; i++) {}
    ADC1_CR2 |= (1u << 3); while (ADC1_CR2 & (1u << 3)) {}
    ADC1_CR2 |= (1u << 2); while (ADC1_CR2 & (1u << 2)) {}
    ADC1_SMPR2 = (1u << 3);                         /* A1: 7.5 사이클 */
    ADC1_SMPR1 = (7u << 18) | (7u << 21);
    ADC1_SQR1 = (1u << 20); ADC1_SQR3 = 17u | (16u << 5);
    DMA1_CPAR1 = 0x4001244C; DMA1_CMAR1 = (uint32_t)slow; DMA1_CNDTR1 = 2;
    DMA1_CCR1 = (1u << 10) | (1u << 8) | (1u << 7) | (1u << 5) | 1u;
    ADC1_JSQR = (0u << 20) | (1u << 15);            /* 주입 1개: JSQ4 = A1 */
    ADC1_CR1 = (1u << 8) | (1u << 7);
    ADC1_CR2 = (1u << 23) | (1u << 15) | (0u << 12) | (1u << 20) | (7u << 17) | (1u << 8) | (1u << 1) | 1u;
    ADC1_CR2 |= (1u << 22);
}

/* ================= 인터럽트 ================= */
/* 제어 인터럽트 -> 작업 으로 넘기는 값. 32비트 하나씩은 한 번에 읽히므로 잠금 없이 */
static volatile uint32_t isr_count, isr_cycles_max, isr_cycles_last, a1_last;
static volatile int32_t ctrl_out;

void ADC1_2_IRQHandler(void)
{
    uint32_t t0 = DWT_CYCCNT;
    if (ADC1_SR & (1u << 2)) {
        ADC1_SR = ~((1u << 2) | (1u << 3));
        uint32_t a1 = ADC1_JDR1 & 0xFFF;
        /* '제어 계산' 흉내: PI. 실제 출력엔 안 씀 */
        static int32_t integ;
        int32_t err = 2048 - (int32_t)a1;
        integ += err;
        if (integ > 100000) integ = 100000;
        if (integ < -100000) integ = -100000;
        ctrl_out = (err * 3 + integ / 64);
        a1_last = a1;
        isr_count++;
    }
    uint32_t dt = DWT_CYCCNT - t0;
    isr_cycles_last = dt;
    if (dt > isr_cycles_max) isr_cycles_max = dt;
}

/* 차단 인터럽트는 핀 차단 · 소프트웨어 차단(EGR.BG) 모두에서 온다 -> 그 순간 PB12 를 보고 구분 */
static volatile uint32_t hw_trip_count;
static volatile const char *last_trip_reason = "none";
void TIM1_BRK_IRQHandler(void)
{
    TIM1_DIER &= ~(1u << 7);
    TIM1_SR = ~(1u << 7);
    NVIC_ICPR0 = (1u << 24);
    if (!(GPIOB_IDR & (1u << 12))) { hw_trip_count++; last_trip_reason = "BKIN pin"; }
}

static QueueHandle_t rx_queue;
void USART2_IRQHandler(void)
{
    if (USART2_SR & ((1u << 5) | (1u << 3))) {
        char c = (char)USART2_DR;
        BaseType_t woken = pdFALSE;
        xQueueSendFromISR(rx_queue, &c, &woken);    /* 가득 차면 버림 */
        portYIELD_FROM_ISR(woken);                  /* cmd 작업이 더 높으면 바로 넘어감 */
    }
}

/* ================= 공용 ================= */
static SemaphoreHandle_t print_mutex;
static void tprintf(const char *fmt, ...)
{
    static char buf[200];                           /* 뮤텍스 안에서만 쓰므로 하나면 됨 */
    xSemaphoreTake(print_mutex, portMAX_DELAY);
    va_list ap; va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    uart_puts(buf);
    xSemaphoreGive(print_mutex);
}

static volatile uint32_t duty = 50;
static volatile uint32_t sw_trip_count;
static int armed(void) { return (TIM1_BDTR & MOE) != 0; }
static int bkin_low(void) { return !(GPIOB_IDR & (1u << 12)); }

static void sw_trip(const char *why)
{
    if (!armed()) return;
    TIM1_EGR = (1u << 7);                           /* 소프트웨어 차단: 하드웨어 차단과 같은 길 */
    sw_trip_count++;
    last_trip_reason = why;
}

static int do_arm(void)
{
    if (bkin_low()) return 0;
    TIM1_SR = ~(1u << 7);
    TIM1_DIER |= (1u << 7);
    TIM1_BDTR |= MOE;
    for (volatile int i = 0; i < 20; i++) {}
    return armed() ? 1 : -1;
}

/* ================= 작업 ================= */
static void mon_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = isr_count, stall_ms = 0;
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
        uint32_t now = isr_count, d = now - last;
        last = now;
        if (d == 0) stall_ms++; else stall_ms = 0;
        if (stall_ms >= 3 && armed()) {             /* 3ms 동안 제어 인터럽트가 한 번도 안 옴 */
            sw_trip("control ISR stopped");
            tprintf("!! mon: control ISR stopped %lu ms -> software trip\n", stall_ms);
        }
    }
}

static void print_stats(void)
{
    static char buf[480];
    vTaskList(buf);
    tprintf("Name      State Prio Stack(free words) #\n%s", buf);
    vTaskGetRunTimeStats(buf);
    tprintf("Name      run time(us)  CPU\n%s", buf);
    tprintf("heap free now %u, min ever %u bytes\n", (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
}

static void cmd_task(void *arg)
{
    (void)arg;
    char c;
    for (;;) {
        xQueueReceive(rx_queue, &c, portMAX_DELAY); /* 글자 올 때까지 잠 (CPU 안 씀) */
        switch (c) {
        case 'a':
            if (armed()) { TIM1_BDTR &= ~MOE; tprintf(">> disarmed\n"); }
            else {
                int r = do_arm();
                tprintf(r == 1 ? ">> ARMED\n" : r == 0 ? ">> arm REFUSED: BKIN LOW\n" : ">> arm FAILED\n");
                if (r == 1) last_trip_reason = "none";
            }
            break;
        case 't': GPIOA_BSRR = (1u << 16); tprintf(">> PA0 LOW (pin trip)\n"); break;
        case 'r': GPIOA_BSRR = 1u; tprintf(">> PA0 released\n"); break;
        case '+': if (duty < 100) duty += 5; TIM1_CCR1 = PWM_ARR * duty / 100; tprintf(">> duty %lu%%\n", duty); break;
        case '-': if (duty > 0) duty -= 5; TIM1_CCR1 = PWM_ARR * duty / 100; tprintf(">> duty %lu%%\n", duty); break;
        case 'x':
            ADC1_CR2 ^= (1u << 15);                 /* 주입 그룹 외부 트리거 끊기/잇기 */
            tprintf(">> ADC trigger %s\n", (ADC1_CR2 & (1u << 15)) ? "ON" : "OFF (control ISR will stop)");
            break;
        case 's': print_stats(); break;
        default: break;
        }
    }
}

static void tel_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = isr_count;
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
        uint32_t now = isr_count, rate = now - last; last = now;
        uint32_t vref = slow[0], vdd = vref ? 1200u * 4095u / vref : 0;
        uint32_t mx = isr_cycles_max; isr_cycles_max = 0;
        tprintf("%s duty=%3lu%% | ctrl ISR %5lu/s, time last %3lu max %3lu cyc (%lu.%lu us), load %lu.%lu%% | A1 %4lumV out %6ld | VDD %lumV | trips hw %lu sw %lu (%s)\n",
                armed() ? "ARM" : "off", duty, rate,
                isr_cycles_last, mx, mx / 64, (mx % 64) * 10 / 64,
                rate * isr_cycles_last / (SYSCLK / 1000) / 10, (rate * isr_cycles_last / (SYSCLK / 10000)) % 10,
                a1_last * vdd / 4095, ctrl_out, vdd, hw_trip_count, sw_trip_count, last_trip_reason);
    }
}

static void led_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (armed()) { GPIOA_BSRR = (1u << 5); vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        uint32_t half = (strcmp((const char *)last_trip_reason, "none") != 0) ? 100 : 500;
        GPIOA_BSRR = (1u << 5);  vTaskDelay(pdMS_TO_TICKS(half));
        GPIOA_BSRR = (1u << 21); vTaskDelay(pdMS_TO_TICKS(half));
    }
}

/* ================= 문제 생겼을 때 ================= */
static void fatal(const char *msg, const char *detail)
{
    TIM1_BDTR &= ~MOE;                              /* 무엇보다 먼저 출력 끄기 */
    __asm volatile ("cpsid i");
    uart_puts("\n!!! FATAL: "); uart_puts(msg); uart_puts(" "); uart_puts(detail); uart_puts("\n");
    for (;;) {}
}
void vApplicationStackOverflowHook(TaskHandle_t t, char *name) { (void)t; fatal("stack overflow in task", name); }
void vApplicationMallocFailedHook(void) { fatal("malloc failed", ""); }
void rtos_assert_failed(const char *file, int line) { (void)line; fatal("assert", file); }
void HardFault_Handler(void) { fatal("hard fault", ""); }

/* ================= 시작 ================= */

int main(void)
{
    clock_64mhz();
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 9) | (1u << 11);
    RCC_APB1ENR |= (1u << 17);
    uint32_t crl = GPIOA_CRL;
    crl &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 20));
    crl |=  (0x6u << 0) | (0xBu << 8) | (0x4u << 12) | (0x2u << 20);   /* PA0 열린 드레인, PA2 TX, PA3 RX, PA5 LED */
    GPIOA_CRL = crl;
    GPIOA_BSRR = 1u;
    USART2_BRR = 278;
    USART2_CR1 = (1u << 13) | (1u << 3) | (1u << 2);

    uart_puts("\nF103RB FreeRTOS " tskKERNEL_VERSION_NUMBER " practice. keys: a t r + - x s\n");

    rx_queue = xQueueCreate(32, 1);
    print_mutex = xSemaphoreCreateMutex();
    xTaskCreate(mon_task, "mon", 128, NULL, 4, NULL);
    xTaskCreate(cmd_task, "cmd", 256, NULL, 3, NULL);
    xTaskCreate(tel_task, "tel", 256, NULL, 1, NULL);
    xTaskCreate(led_task, "led", 128, NULL, 1, NULL);

    /* 인터럽트 우선순위 (위 4비트만 씀) */
    NVIC_IPR(24) = 1 << 4;                          /* TIM1_BRK */
    NVIC_IPR(18) = 2 << 4;                          /* ADC: 제어 */
    NVIC_IPR(38) = 6 << 4;                          /* USART2: RTOS 함수 부름 -> 5 이상 */

    pwm_init();
    adc_init();
    NVIC_ISER0 = (1u << 18) | (1u << 24);
    USART2_CR1 |= (1u << 5);
    NVIC_ISER1 = (1u << (38 - 32));

    vTaskStartScheduler();                          /* 여기서 안 돌아옴 */
    fatal("scheduler returned", "");
}
