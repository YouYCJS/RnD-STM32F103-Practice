/* NUCLEO-F103RB 연습 2: 64MHz 클럭 + TIM1 상보 PWM(데드타임) + ADC
 * - 클럭: HSI/2 x16 PLL = 64MHz (APB1 32MHz, APB2 64MHz, ADC 10.7MHz)
 * - TIM1 CH1 = PA8 (Arduino D7), CH1N = PB13 (CN10-30), 20kHz 가운데 정렬, 데드타임 500ns
 * - 처음엔 출력 꺼짐(disarm, 두 핀 모두 LOW). 파란 버튼 B1 또는 COM9 에서 'a' 로 arm/disarm
 * - COM9 명령: '+' 듀티 +5%, '-' 듀티 -5%, 'a' arm 토글, 'd' 데드타임 500ns <-> 2us
 * - ADC: A0(PA0) 전압, 내부 기준전압으로 구한 VDD, 칩 온도
 * - 0.5초마다 상태 출력. PA8/PB13 이 HIGH 인 비율은 핀을 직접 여러 번 읽어 잰다(오실로스코프 없이 확인용) */
#include <stdint.h>
#include <stdio.h>
#include <sys/stat.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_CR      REG(0x40021000)
#define RCC_CFGR    REG(0x40021004)
#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)
#define FLASH_ACR   REG(0x40022000)
#define GPIOA_CRL   REG(0x40010800)
#define GPIOA_CRH   REG(0x40010804)
#define GPIOA_IDR   REG(0x40010808)
#define GPIOA_BSRR  REG(0x40010810)
#define GPIOB_CRH   REG(0x40010C04)
#define GPIOB_IDR   REG(0x40010C08)
#define GPIOC_CRH   REG(0x40011004)
#define GPIOC_IDR   REG(0x40011008)
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
#define TIM1_CR1    REG(0x40012C00)
#define TIM1_EGR    REG(0x40012C14)
#define TIM1_CCMR1  REG(0x40012C18)
#define TIM1_CCER   REG(0x40012C20)
#define TIM1_PSC    REG(0x40012C28)
#define TIM1_ARR    REG(0x40012C2C)
#define TIM1_CCR1   REG(0x40012C34)
#define TIM1_BDTR   REG(0x40012C44)
#define ADC1_SR     REG(0x40012400)
#define ADC1_CR2    REG(0x40012408)
#define ADC1_SMPR1  REG(0x4001240C)
#define ADC1_SMPR2  REG(0x40012410)
#define ADC1_SQR3   REG(0x40012434)
#define ADC1_DR     REG(0x4001244C)
#define SYST_CSR    REG(0xE000E010)
#define SYST_RVR    REG(0xE000E014)
#define SYST_CVR    REG(0xE000E018)

#define SYSCLK   64000000UL
#define PWM_HZ   20000UL
#define PWM_ARR  (SYSCLK / (2 * PWM_HZ))   /* 가운데 정렬이라 2로 나눔 = 1600 */

static volatile uint32_t ms_ticks;
void SysTick_Handler(void) { ms_ticks++; }

static void clock_64mhz(void)
{
    FLASH_ACR = (1u << 4) | 2;                          /* 미리 읽기 켬, 대기 2 (48MHz 넘으면 필요) */
    RCC_CFGR = (0xEu << 18)                             /* PLL x16, 입력 HSI/2 = 4MHz -> 64MHz */
             | (4u << 8)                                /* APB1 /2 = 32MHz (최대 36MHz) */
             | (2u << 14);                              /* ADC /6 = 10.7MHz (최대 14MHz) */
    RCC_CR |= (1u << 24);                               /* PLL 켜기 */
    while (!(RCC_CR & (1u << 25))) {}
    RCC_CFGR |= 2u;                                     /* 시스템 클럭 = PLL */
    while (((RCC_CFGR >> 2) & 3u) != 2u) {}
}

static void uart_putc(char c) { while (!(USART2_SR & (1u << 7))) {} USART2_DR = (uint8_t)c; }
/* 받은 글자는 인터럽트에서 링 버퍼에 쌓는다 (긴 측정·출력 중에도 안 빠지게) */
static volatile uint8_t rx_buf[64];
static volatile uint32_t rx_head, rx_tail;
void USART2_IRQHandler(void)
{
    uint32_t sr = USART2_SR;
    if (sr & ((1u << 5) | (1u << 3))) {                 /* RXNE 또는 ORE: DR 을 읽어야 풀림 */
        uint8_t c = (uint8_t)USART2_DR;
        uint32_t n = (rx_head + 1) % sizeof rx_buf;
        if (n != rx_tail) { rx_buf[rx_head] = c; rx_head = n; }
    }
}
static int uart_getc(void)
{
    if (rx_tail == rx_head) return -1;
    int c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % sizeof rx_buf;
    return c;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;
    for (int i = 0; i < len; i++) { if (buf[i] == '\n') uart_putc('\r'); uart_putc(buf[i]); }
    return len;
}
int _close(int f) { (void)f; return -1; }
int _fstat(int f, struct stat *st) { (void)f; st->st_mode = S_IFCHR; return 0; }
int _isatty(int f) { (void)f; return 1; }
int _lseek(int f, int p, int d) { (void)f; (void)p; (void)d; return 0; }
int _read(int f, char *p, int n) { (void)f; (void)p; (void)n; return 0; }

/* ---- PWM ---- */
static uint32_t duty = 50;      /* % */
static int armed = 0;
static uint32_t dt_ns = 500;

static void pwm_set_duty(uint32_t pct) { TIM1_CCR1 = PWM_ARR * pct / 100; }

static void pwm_set_deadtime(uint32_t ns)
{
    /* tDTS = 1/64MHz = 15.625ns. DTG 0~127: 그대로 x1, 128~: x2 + 64 구간 */
    uint32_t n = ns * 64 / 1000, dtg;
    if (n <= 127) dtg = n;
    else dtg = 0x80 | ((n / 2 - 64) & 0x3F);            /* 128~254 단계 (2us = 128 -> 0x80) */
    TIM1_BDTR = (TIM1_BDTR & ~0xFFu) | dtg;
}

static void pwm_arm(int on)
{
    if (on) TIM1_BDTR |= (1u << 15);                    /* MOE: 출력 내보내기 */
    else    TIM1_BDTR &= ~(1u << 15);                   /* MOE 끔 -> OSSI=1 이라 두 핀 모두 쉬는 값(LOW) */
    armed = on;
}

static void pwm_init(void)
{
    /* PA8 = TIM1_CH1, PB13 = TIM1_CH1N : 대체기능 push-pull 50MHz (0xB) */
    GPIOA_CRH = (GPIOA_CRH & ~0xFu) | 0xBu;
    GPIOB_CRH = (GPIOB_CRH & ~(0xFu << 20)) | (0xBu << 20);

    TIM1_PSC  = 0;
    TIM1_ARR  = PWM_ARR;
    TIM1_CCMR1 = (6u << 4) | (1u << 3);                 /* PWM 모드 1, CCR1 미리 읽기 */
    TIM1_CCER  = (1u << 0) | (1u << 2);                 /* CH1, CH1N 켜기 (둘 다 HIGH 가 켜짐) */
    TIM1_BDTR  = (1u << 10) | (1u << 11);               /* OSSI, OSSR: 꺼져 있을 때도 핀을 쉬는 값으로 잡아 둠 */
    pwm_set_deadtime(dt_ns);
    pwm_set_duty(duty);
    TIM1_EGR = 1;                                       /* 설정 반영 */
    TIM1_CR1 = (1u << 5) | (1u << 7) | 1u;              /* 가운데 정렬 1, ARR 미리 읽기, 시작 */
    pwm_arm(0);
}

/* 핀을 무작위 간격으로 많이 읽어 HIGH 비율(0.1% 단위)을 잰다 */
static void measure_high(uint32_t *pa8, uint32_t *pb13)
{
    const uint32_t N = 20000;
    uint32_t a = 0, b = 0, r = ms_ticks | 1;
    for (uint32_t i = 0; i < N; i++) {
        r = r * 1103515245u + 12345u;
        for (volatile uint32_t k = (r >> 16) & 31; k; k--) {}
        if (GPIOA_IDR & (1u << 8))  a++;
        if (GPIOB_IDR & (1u << 13)) b++;
    }
    *pa8 = a * 1000 / N;
    *pb13 = b * 1000 / N;
}

/* ---- ADC ---- */
static void adc_init(void)
{
    GPIOA_CRL &= ~0xFu;                                 /* PA0 아날로그 입력 */
    ADC1_SMPR1 = (7u << 18) | (7u << 21);               /* 16(온도), 17(기준전압): 239.5 사이클 */
    ADC1_SMPR2 = 7u;                                    /* 0번(A0): 239.5 사이클 */
    ADC1_CR2 = (7u << 17) | (1u << 20) | (1u << 23) | 1u; /* SWSTART 로 시작, 온도·기준전압 켜기, ADON */
    uint32_t t0 = ms_ticks; while (ms_ticks - t0 < 2) {}
    ADC1_CR2 |= (1u << 3); while (ADC1_CR2 & (1u << 3)) {}  /* 보정 초기화 */
    ADC1_CR2 |= (1u << 2); while (ADC1_CR2 & (1u << 2)) {}  /* 보정 */
}

static uint32_t adc_read(uint32_t ch)
{
    ADC1_SQR3 = ch;
    ADC1_CR2 |= (1u << 22);
    while (!(ADC1_SR & (1u << 1))) {}
    return ADC1_DR & 0xFFF;
}

static uint32_t adc_avg(uint32_t ch) { uint32_t s = 0; for (int i = 0; i < 16; i++) s += adc_read(ch); return s / 16; }

int main(void)
{
    clock_64mhz();
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 9) | (1u << 11); /* AFIO, A, B, C, ADC1, TIM1 */
    RCC_APB1ENR |= (1u << 17);                          /* USART2 */

    /* LED PA5 출력, USART2 PA2 TX / PA3 RX */
    uint32_t crl = GPIOA_CRL;
    crl &= ~((0xFu << 8) | (0xFu << 12) | (0xFu << 20));
    crl |=  (0xBu << 8) | (0x4u << 12) | (0x2u << 20);
    GPIOA_CRL = crl;
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 20)) | (0x4u << 20);   /* PC13 버튼 */

    USART2_BRR = 278;                                   /* 32MHz / 115200 = 277.8 */
    USART2_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);   /* UE, RXNEIE, TE, RE */
    REG(0xE000E104) = (1u << (38 - 32));               /* NVIC: USART2 인터럽트(38번) 켜기 */

    SYST_RVR = SYSCLK / 1000 - 1; SYST_CVR = 0; SYST_CSR = 7;

    pwm_init();
    adc_init();

    printf("\nF103RB PWM+ADC  SYSCLK=%lu Hz  PWM=%lu Hz  ARR=%lu\n", SYSCLK, PWM_HZ, PWM_ARR);
    printf("keys: a=arm/disarm  +/-=duty  d=deadtime   (B1 button = arm/disarm)\n");

    int last_btn = 1;
    uint32_t next = 0;
    for (;;) {
        int c = uart_getc();
        int btn = (GPIOC_IDR >> 13) & 1;
        if ((btn == 0 && last_btn == 1) || c == 'a') { pwm_arm(!armed); printf(">> %s\n", armed ? "ARMED" : "disarmed"); }
        last_btn = btn;
        if (c == '+' && duty < 100) { duty += 5; pwm_set_duty(duty); printf(">> duty %lu%%\n", duty); }
        if (c == '-' && duty > 0)   { duty -= 5; pwm_set_duty(duty); printf(">> duty %lu%%\n", duty); }
        if (c == 'd') { dt_ns = (dt_ns == 500) ? 2000 : 500; pwm_set_deadtime(dt_ns); printf(">> deadtime %lu ns\n", dt_ns); }

        if (armed) GPIOA_BSRR = (1u << 5); else GPIOA_BSRR = (1u << 21);   /* LED = arm 표시 */

        if ((int32_t)(ms_ticks - next) >= 0) {
            next = ms_ticks + 500;
            uint32_t ha, hb;
            measure_high(&ha, &hb);
            uint32_t vref = adc_avg(17), a0 = adc_avg(0), ts = adc_avg(16);
            uint32_t vdd = 1200u * 4095u / vref;                    /* 내부 기준전압 1.20V(대표값) */
            uint32_t a0_mv = a0 * vdd / 4095u;
            uint32_t ts_mv = ts * vdd / 4095u;
            int32_t t10 = (int32_t)(1430 - (int32_t)ts_mv) * 100 / 43 + 250;  /* 0.1도 단위, 대표값 기준 */
            uint32_t gap = (1000 > ha + hb) ? 1000 - ha - hb : 0;
            printf("%s duty=%3lu%% dt=%4luns | PA8 %3lu.%lu%% PB13 %3lu.%lu%% both-low %2lu.%lu%% | A0 %4lumV VDD %4lumV T %ld.%ldC\n",
                   armed ? "ARM" : "off", duty, dt_ns,
                   ha / 10, ha % 10, hb / 10, hb % 10, gap / 10, gap % 10,
                   a0_mv, vdd, t10 / 10, (t10 < 0 ? -t10 : t10) % 10);
        }
    }
}
