/* NUCLEO-F103RB 연습 3: PWM 주기에 맞춘 ADC (모터 전류 재는 방식) + DMA
 * - TIM1: 20kHz 가운데 정렬 상보 PWM (PA8 = CH1, PB13 = CH1N), 데드타임 500ns, arm 전 꺼짐
 * - 빠른 값: 주입(injected) 그룹 A0(PA0) · A1(PA1) 을 TIM1 TRGO 로 시작
 *     TRGO = 업데이트 이벤트, RCR = 1 이라 PWM 한 주기에 한 번. 끝나면 JEOC 인터럽트
 *     트리거 위치(카운터 꼭대기 = CH1 LOW 가운데 / 바닥 = CH1 HIGH 가운데)는 'p' 로 바꿈
 * - 느린 값: 일반(regular) 그룹 VDD 기준 · 온도를 연속 변환 + DMA 순환 -> CPU 손 안 댐
 * - 검증: D7(PA8) 과 A0 를 선으로 이으면, 꼭대기에서 재면 0V, 바닥에서 재면 3.3V 가 나와야 함
 * - COM9 명령: a=arm, +/-=듀티, p=트리거 위치 바꾸기 */
#include <stdint.h>
#include <stdio.h>
#include <sys/stat.h>

#define REG(a) (*(volatile uint32_t *)(a))
#define RCC_CR      REG(0x40021000)
#define RCC_CFGR    REG(0x40021004)
#define RCC_AHBENR  REG(0x40021014)
#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)
#define FLASH_ACR   REG(0x40022000)
#define GPIOA_CRL   REG(0x40010800)
#define GPIOA_CRH   REG(0x40010804)
#define GPIOA_BSRR  REG(0x40010810)
#define GPIOB_CRH   REG(0x40010C04)
#define GPIOC_CRH   REG(0x40011004)
#define GPIOC_IDR   REG(0x40011008)
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
#define TIM1_CR1    REG(0x40012C00)
#define TIM1_CR2    REG(0x40012C04)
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
#define ADC1_JDR2   REG(0x40012440)
#define ADC1_DR_ADDR 0x4001244C
#define DMA1_CCR1   REG(0x40020008)
#define DMA1_CNDTR1 REG(0x4002000C)
#define DMA1_CPAR1  REG(0x40020010)
#define DMA1_CMAR1  REG(0x40020014)
#define NVIC_ISER0  REG(0xE000E100)
#define NVIC_ISER1  REG(0xE000E104)
#define SYST_CSR    REG(0xE000E010)
#define SYST_RVR    REG(0xE000E014)
#define SYST_CVR    REG(0xE000E018)

#define SYSCLK   64000000UL
#define PWM_HZ   20000UL
#define PWM_ARR  (SYSCLK / (2 * PWM_HZ))   /* 1600 */

static volatile uint32_t ms_ticks;
void SysTick_Handler(void) { ms_ticks++; }

/* ---------- 클럭 · UART (연습 2와 같음) ---------- */
static void clock_64mhz(void)
{
    FLASH_ACR = (1u << 4) | 2;
    RCC_CFGR = (0xEu << 18) | (4u << 8) | (2u << 14);
    RCC_CR |= (1u << 24); while (!(RCC_CR & (1u << 25))) {}
    RCC_CFGR |= 2u; while (((RCC_CFGR >> 2) & 3u) != 2u) {}
}
static volatile uint8_t rx_buf[64];
static volatile uint32_t rx_head, rx_tail;
void USART2_IRQHandler(void)
{
    if (USART2_SR & ((1u << 5) | (1u << 3))) {
        uint8_t c = (uint8_t)USART2_DR;
        uint32_t n = (rx_head + 1) % sizeof rx_buf;
        if (n != rx_tail) { rx_buf[rx_head] = c; rx_head = n; }
    }
}
static int uart_getc(void)
{
    if (rx_tail == rx_head) return -1;
    int c = rx_buf[rx_tail]; rx_tail = (rx_tail + 1) % sizeof rx_buf; return c;
}
static void uart_putc(char c) { while (!(USART2_SR & (1u << 7))) {} USART2_DR = (uint8_t)c; }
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

/* ---------- PWM ---------- */
static uint32_t duty = 50;
static int armed = 0;
static void pwm_arm(int on) { if (on) TIM1_BDTR |= (1u << 15); else TIM1_BDTR &= ~(1u << 15); armed = on; }

static void pwm_init(void)
{
    GPIOA_CRH = (GPIOA_CRH & ~0xFu) | 0xBu;                    /* PA8 TIM1_CH1 */
    GPIOB_CRH = (GPIOB_CRH & ~(0xFu << 20)) | (0xBu << 20);    /* PB13 TIM1_CH1N */
    TIM1_PSC = 0;
    TIM1_ARR = PWM_ARR;
    TIM1_RCR = 1;                                  /* 업데이트를 반 주기 두 번 중 한 번만 = PWM 한 주기에 한 번 */
    TIM1_CCMR1 = (6u << 4) | (1u << 3);
    TIM1_CCER = (1u << 0) | (1u << 2);
    TIM1_BDTR = (1u << 10) | (1u << 11) | 32;      /* OSSI · OSSR, 데드타임 32 x 15.6ns = 500ns */
    TIM1_CCR1 = PWM_ARR * duty / 100;
    TIM1_CR2 = (2u << 4);                          /* TRGO = 업데이트 이벤트 -> ADC 주입 그룹 시작 */
    TIM1_EGR = 1;
    TIM1_CR1 = (1u << 5) | (1u << 7) | 1u;
    pwm_arm(0);
}

/* 트리거 위치 바꾸기
 * 반복 카운터(RCR=1)는 넘침/바닥 두 번 중 '두 번째' 에서 업데이트를 낸다.
 * 그래서 올라가면서 출발하면 바닥에서, 내려가면서 출발하면 꼭대기에서 트리거가 걸린다(실측으로 확인).
 * 가운데 정렬에선 방향(DIR)을 못 쓰므로, 잠깐 '한쪽 정렬 · 내려가기' 로 두고 방향을 심은 뒤 다시 가운데 정렬로 바꾼다 */
static int trig_at_peak;
static void set_trigger_side(int peak)
{
    int was = armed;
    pwm_arm(0);
    TIM1_CR1 = 0;                                  /* 멈춤, 한쪽 정렬로 */
    TIM1_CR1 = 0;                                  /* 가운데 정렬 중엔 DIR 쓰기가 무시되므로 한 번 더 써서 DIR=0 */
    TIM1_CR2 = 0;                                  /* UG 업데이트가 ADC 를 건드리지 않게 */
    TIM1_EGR = 1;                                  /* UG: 반복 카운터 다시 채움 */
    if (peak) { TIM1_CR1 = (1u << 4); TIM1_CNT = PWM_ARR / 2; }   /* 내려가는 방향을 심고 가운데서 출발 */
    else      { TIM1_CNT = PWM_ARR / 2; }                         /* 올라가는 방향 */
    TIM1_CR1 = (TIM1_CR1 & (1u << 4)) | (1u << 5) | (1u << 7);    /* 가운데 정렬로 (방향은 그대로 남음) */
    TIM1_CR2 = (2u << 4);
    TIM1_CR1 |= 1u;
    trig_at_peak = peak;
    pwm_arm(was);
}

/* ---------- ADC ---------- */
static volatile uint16_t slow[2];                  /* DMA 가 채움: [0]=기준전압(17), [1]=온도(16) */

/* 주입 그룹 결과 (인터럽트에서 모음) */
static volatile uint32_t j_count, j_sum0, j_sum1, j_min0 = 4095, j_max0, j_cnt_sum, j_down;

void ADC1_2_IRQHandler(void)
{
    if (ADC1_SR & (1u << 2)) {                     /* JEOC: 주입 그룹 변환 끝 */
        uint32_t cnt = TIM1_CNT, dir = (TIM1_CR1 >> 4) & 1;   /* 지금 카운터 위치 · 방향(1=내려가는 중) */
        ADC1_SR = ~((1u << 2) | (1u << 3));        /* JEOC · JSTRT 지우기 */
        uint32_t a0 = ADC1_JDR1 & 0xFFF, a1 = ADC1_JDR2 & 0xFFF;
        j_count++;
        j_sum0 += a0; j_sum1 += a1;
        if (a0 < j_min0) j_min0 = a0;
        if (a0 > j_max0) j_max0 = a0;
        j_cnt_sum += cnt; j_down += dir;
    }
}

static void adc_init(void)
{
    GPIOA_CRL &= ~0xFFu;                           /* PA0 · PA1 아날로그 */
    RCC_AHBENR |= 1u;                              /* DMA1 */

    ADC1_CR2 = (1u << 23) | 1u;                    /* 온도·기준전압 켜고 ADON */
    uint32_t t0 = ms_ticks; while (ms_ticks - t0 < 2) {}
    ADC1_CR2 |= (1u << 3); while (ADC1_CR2 & (1u << 3)) {}
    ADC1_CR2 |= (1u << 2); while (ADC1_CR2 & (1u << 2)) {}

    /* 샘플 시간: A0 · A1 은 짧게 7.5 사이클(빠른 값), 16 · 17 은 239.5 사이클(데이터시트 최소 17.1us) */
    ADC1_SMPR2 = (1u << 0) | (1u << 3);
    ADC1_SMPR1 = (7u << 18) | (7u << 21);

    /* 일반 그룹: 17 -> 16 두 개 연속 + DMA 순환 */
    ADC1_SQR1 = (1u << 20);                        /* 길이 2 */
    ADC1_SQR3 = 17u | (16u << 5);
    DMA1_CPAR1 = ADC1_DR_ADDR;
    DMA1_CMAR1 = (uint32_t)slow;
    DMA1_CNDTR1 = 2;
    DMA1_CCR1 = (1u << 10) | (1u << 8) | (1u << 7) | (1u << 5) | 1u;  /* 16비트, 메모리 주소 증가, 순환, 켜기 */

    /* 주입 그룹: 길이 2. F1 은 길이가 4보다 짧으면 JSQ 뒤쪽부터 씀 -> JSQ3=A0, JSQ4=A1 */
    ADC1_JSQR = (1u << 20) | (0u << 10) | (1u << 15);

    ADC1_CR1 = (1u << 8) | (1u << 7);              /* SCAN, JEOC 인터럽트 */
    ADC1_CR2 = (1u << 23) | (1u << 15) | (0u << 12)   /* 온도 켬, 주입 외부 트리거 = TIM1 TRGO */
             | (1u << 20) | (7u << 17)             /* 일반은 소프트웨어 시작 */
             | (1u << 8) | (1u << 1) | 1u;         /* DMA, 연속, ADON(이미 켜져 있어 변환 시작 안 함) */
    NVIC_ISER0 = (1u << 18);                       /* ADC1_2 인터럽트 */
    ADC1_CR2 |= (1u << 22);                        /* 일반 그룹 연속 변환 시작 -> 이후 DMA 가 알아서 */
}

int main(void)
{
    clock_64mhz();
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 9) | (1u << 11);
    RCC_APB1ENR |= (1u << 17);
    uint32_t crl = GPIOA_CRL;
    crl &= ~((0xFu << 8) | (0xFu << 12) | (0xFu << 20));
    crl |=  (0xBu << 8) | (0x4u << 12) | (0x2u << 20);
    GPIOA_CRL = crl;
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 20)) | (0x4u << 20);
    USART2_BRR = 278;
    USART2_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);
    NVIC_ISER1 = (1u << (38 - 32));
    SYST_RVR = SYSCLK / 1000 - 1; SYST_CVR = 0; SYST_CSR = 7;

    adc_init();
    pwm_init();
    set_trigger_side(1);

    printf("\nF103RB ADC sync  PWM %lu Hz, ARR %lu. keys: a=arm +/-=duty p=peak/valley\n", PWM_HZ, PWM_ARR);
    printf("tip: wire D7(PA8) -> A0 : peak => ~0V, valley => ~3.3V while ARMED\n");

    int last_btn = 1;
    uint32_t next = ms_ticks + 500, last_ms = ms_ticks;
    for (;;) {
        int c = uart_getc();
        int btn = (GPIOC_IDR >> 13) & 1;
        if ((btn == 0 && last_btn == 1) || c == 'a') { pwm_arm(!armed); printf(">> %s\n", armed ? "ARMED" : "disarmed"); }
        last_btn = btn;
        if (c == '+' && duty < 100) { duty += 5; TIM1_CCR1 = PWM_ARR * duty / 100; printf(">> duty %lu%%\n", duty); }
        if (c == '-' && duty > 0)   { duty -= 5; TIM1_CCR1 = PWM_ARR * duty / 100; printf(">> duty %lu%%\n", duty); }
        if (c == 'p') { set_trigger_side(!trig_at_peak); printf(">> trigger at %s\n", trig_at_peak ? "PEAK" : "VALLEY"); }
        if (armed) GPIOA_BSRR = (1u << 5); else GPIOA_BSRR = (1u << 21);

        if ((int32_t)(ms_ticks - next) >= 0) {
            next += 500;
            /* 인터럽트가 모은 값 가져오고 0 으로 */
            __asm volatile ("cpsid i");
            uint32_t n = j_count, s0 = j_sum0, s1 = j_sum1, mn = j_min0, mx = j_max0, cs = j_cnt_sum, dn = j_down;
            j_count = j_sum0 = j_sum1 = j_max0 = j_cnt_sum = j_down = 0; j_min0 = 4095;
            __asm volatile ("cpsie i");
            uint32_t now = ms_ticks, dt = now - last_ms; last_ms = now;

            uint32_t vref = slow[0], ts = slow[1];
            uint32_t vdd = vref ? 1200u * 4095u / vref : 0;
            int32_t t10 = (int32_t)(1430 - (int32_t)(ts * vdd / 4095u)) * 100 / 43 + 250;
            uint32_t rate = n * 1000 / dt;
            uint32_t a0 = n ? s0 / n * vdd / 4095 : 0, a1 = n ? s1 / n * vdd / 4095 : 0;
            printf("%s %s duty=%3lu%% | trig %5lu/s, ISR at CNT %4lu, down %3lu%% | A0 %4lumV (min %4lu max %4lu) A1 %4lumV | DMA: VDD %4lumV T %ld.%ldC\n",
                   armed ? "ARM" : "off", trig_at_peak ? "PEAK  " : "VALLEY", duty,
                   rate, n ? cs / n : 0, n ? dn * 100 / n : 0,
                   a0, mn * vdd / 4095, mx * vdd / 4095, a1, vdd, t10 / 10, (t10 < 0 ? -t10 : t10) % 10);
        }
    }
}
