/* NUCLEO-F103RB 연습 4: TIM1 BKIN 하드웨어 차단 (받침판 nTRIP 과 같은 역할)
 * - PWM: PA8 = CH1, PB13 = CH1N, 20kHz 가운데 정렬, 데드타임 500ns, arm 전 꺼짐
 * - BKIN = PB12 (CN10-16), LOW 가 차단. 내부 풀업
 *     차단되면 하드웨어가 MOE 를 즉시 끄고 두 출력을 쉬는 값(LOW)으로. CPU 가 멈춰 있어도 동작
 *     자동 재시작(AOE) 안 씀 -> 'a' 로 다시 arm 해야 함. BKIN 이 아직 LOW 면 arm 거절
 * - 시험용: PA0(A0) 을 출력으로 써서 BKIN 을 끌어내림. 선은 A0 <-> PB12
 * - COM9 명령: a=arm/disarm, t=PA0 LOW(차단 걸기), r=PA0 HIGH(풀기), b=소프트웨어 차단(선 없이), +/-=듀티 */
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
#define GPIOB_BSRR  REG(0x40010C10)
#define GPIOC_CRH   REG(0x40011004)
#define GPIOC_IDR   REG(0x40011008)
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
#define TIM1_CR1    REG(0x40012C00)
#define TIM1_DIER   REG(0x40012C0C)
#define TIM1_SR     REG(0x40012C10)
#define TIM1_EGR    REG(0x40012C14)
#define TIM1_CCMR1  REG(0x40012C18)
#define TIM1_CCER   REG(0x40012C20)
#define TIM1_PSC    REG(0x40012C28)
#define TIM1_ARR    REG(0x40012C2C)
#define TIM1_CCR1   REG(0x40012C34)
#define TIM1_BDTR   REG(0x40012C44)
#define NVIC_ISER0  REG(0xE000E100)
#define NVIC_ISER1  REG(0xE000E104)
#define SYST_CSR    REG(0xE000E010)
#define SYST_RVR    REG(0xE000E014)
#define SYST_CVR    REG(0xE000E018)
#define DEMCR       REG(0xE000EDFC)
#define DWT_CTRL    REG(0xE0001000)
#define DWT_CYCCNT  REG(0xE0001004)

#define SYSCLK   64000000UL
#define PWM_HZ   20000UL
#define PWM_ARR  (SYSCLK / (2 * PWM_HZ))
#define MOE      (1u << 15)

static volatile uint32_t ms_ticks;
void SysTick_Handler(void) { ms_ticks++; }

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

/* ---------- 차단 ---------- */
static volatile uint32_t trip_count, trip_ms;
void TIM1_BRK_IRQHandler(void)
{
    /* 출력은 이미 하드웨어가 껐다. 여기선 기록만 (실제 제어에선 오류 상태로 바꾸고 원인 저장) */
    /* BKIN 이 LOW 로 머무는 동안 BIF 는 지워도 바로 다시 켜진다 -> 인터럽트부터 끄고, 지운 뒤 NVIC 대기도 지움 */
    TIM1_DIER &= ~(1u << 7);
    TIM1_SR = ~(1u << 7);
    REG(0xE000E280) = (1u << 24);                  /* NVIC ICPR0: TIM1_BRK 대기 지우기 */
    trip_count++;
    trip_ms = ms_ticks;
}

static int bkin_low(void) { return !(GPIOB_IDR & (1u << 12)); }

static uint32_t duty = 50;

/* arm: 1=성공, 0=BKIN 이 LOW 라 안 함, -1=MOE 를 켰는데 하드웨어가 안 받아 줌 */
static int pwm_arm(void)
{
    if (bkin_low()) return 0;
    TIM1_SR = ~(1u << 7);
    TIM1_DIER |= (1u << 7);
    TIM1_BDTR |= MOE;
    for (volatile int i = 0; i < 20; i++) {}       /* MOE 는 타이머 클럭에 맞춰 늦게 반영됨 -> 잠깐 기다렸다 읽기 */
    return (TIM1_BDTR & MOE) ? 1 : -1;
}
static void pwm_disarm(void) { TIM1_BDTR &= ~MOE; }

static void pwm_init(void)
{
    GPIOA_CRH = (GPIOA_CRH & ~0xFu) | 0xBu;                         /* PA8 CH1 */
    GPIOB_CRH = (GPIOB_CRH & ~(0xFFu << 16)) | (0xBu << 20) | (0x8u << 16);  /* PB13 CH1N, PB12 입력 */
    GPIOB_BSRR = (1u << 12);                                         /* PB12 풀업 */
    TIM1_PSC = 0;
    TIM1_ARR = PWM_ARR;
    TIM1_CCMR1 = (6u << 4) | (1u << 3);
    TIM1_CCER = (1u << 0) | (1u << 2);
    TIM1_BDTR = (1u << 12)                         /* BKE: 차단 입력 켜기 */
              | (0u << 13)                         /* BKP=0: LOW 가 차단 */
              | (0u << 14)                         /* AOE=0: 자동 재시작 안 함 */
              | (1u << 10) | (1u << 11)            /* OSSI · OSSR: 꺼진 뒤 핀을 쉬는 값으로 잡아 둠 */
              | 32;                                /* 데드타임 500ns */
    TIM1_CCR1 = PWM_ARR * duty / 100;
    TIM1_EGR = 1;
    TIM1_CR1 = (1u << 5) | (1u << 7) | 1u;
    TIM1_SR = 0;
    NVIC_ISER0 = (1u << 24);                       /* TIM1_BRK 인터럽트 */
}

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
    *pa8 = a * 1000 / N; *pb13 = b * 1000 / N;
}

/* PA0 를 LOW 로 내리고 MOE 가 꺼질 때까지 몇 클럭 걸리는지 잰다 (CPU 가 직접 보는 값이라 수 클럭 오차) */
static void hw_trip(void)
{
    uint32_t t0, t1, n = 0;
    if (!(TIM1_BDTR & MOE)) { GPIOA_BSRR = (1u << 16); printf(">> PA0 LOW (not armed, so no timing)\n"); return; }
    __asm volatile ("cpsid i");                    /* 재는 동안 인터럽트 막음 */
    t0 = DWT_CYCCNT;
    GPIOA_BSRR = (1u << 16);                       /* PA0 LOW -> PB12(BKIN) LOW */
    while ((TIM1_BDTR & MOE) && ++n < 10000) {}
    t1 = DWT_CYCCNT;
    __asm volatile ("cpsie i");
    if (n >= 10000) printf(">> PA0 LOW but MOE still on (check wire A0 <-> PB12)\n");
    else printf(">> HW TRIP: PA0 LOW -> MOE off in %lu cycles (%lu ns, incl. poll loop)\n", t1 - t0, (t1 - t0) * 1000 / 64);
}

/* 'w': 선이 어느 핀에 꽂혔는지 찾기. 다른 핀들을 잠깐 풀업 입력으로 두고 PA0 를 LOW 로 내렸을 때 따라 내려가는 핀을 찾는다
 * SWD(PA13 · PA14), JTAG(PA15 · PB3 · PB4), UART(PA2 · PA3), PWM(PA8 · PB13), 버튼(PC13), LED(PA5) 는 건드리지 않음 */
#define GPIOA_ODR REG(0x4001080C)
#define GPIOB_CRL REG(0x40010C00)
#define GPIOB_ODR REG(0x40010C0C)
#define GPIOC_CRL REG(0x40011000)
#define GPIOC_ODR REG(0x4001100C)
static void wire_scan(void)
{
    const uint32_t skipA = (1u<<0)|(1u<<2)|(1u<<3)|(1u<<5)|(1u<<8)|(1u<<13)|(1u<<14)|(1u<<15);
    const uint32_t skipB = (1u<<3)|(1u<<4)|(1u<<13);
    const uint32_t skipC = (1u<<13)|(1u<<14)|(1u<<15);
    volatile uint32_t *crl[3] = {&GPIOA_CRL, &GPIOB_CRL, &GPIOC_CRL}, *crh[3] = {&GPIOA_CRH, &GPIOB_CRH, &GPIOC_CRH};
    volatile uint32_t *odr[3] = {&GPIOA_ODR, &GPIOB_ODR, &GPIOC_ODR}, *idr[3] = {&GPIOA_IDR, &GPIOB_IDR, &GPIOC_IDR};
    const uint32_t skip[3] = {skipA, skipB, skipC};
    uint32_t sl[3], sh[3], so[3], hi[3], lo[3];
    pwm_disarm();
    for (int p = 0; p < 3; p++) {
        sl[p] = *crl[p]; sh[p] = *crh[p]; so[p] = *odr[p];
        uint32_t l = sl[p], h = sh[p];
        for (int b = 0; b < 16; b++) {
            if (skip[p] & (1u << b)) continue;
            if (b < 8) l = (l & ~(0xFu << (b * 4))) | (0x8u << (b * 4));
            else       h = (h & ~(0xFu << ((b - 8) * 4))) | (0x8u << ((b - 8) * 4));
        }
        *odr[p] = so[p] | (0xFFFFu & ~skip[p]);
        *crl[p] = l; *crh[p] = h;
    }
    GPIOA_BSRR = 1u;  for (volatile int i = 0; i < 20000; i++) {}
    for (int p = 0; p < 3; p++) hi[p] = *idr[p];
    GPIOA_BSRR = (1u << 16); for (volatile int i = 0; i < 20000; i++) {}
    for (int p = 0; p < 3; p++) lo[p] = *idr[p];
    GPIOA_BSRR = 1u;
    for (int p = 0; p < 3; p++) { *crl[p] = sl[p]; *crh[p] = sh[p]; *odr[p] = so[p]; }
    printf(">> wire scan (PA0 released -> low). pins that followed PA0:");
    int found = 0;
    for (int p = 0; p < 3; p++)
        for (int b = 0; b < 16; b++)
            if (!(skip[p] & (1u << b)) && (hi[p] & (1u << b)) && !(lo[p] & (1u << b))) { printf(" P%c%d", 'A' + p, b); found = 1; }
    if (!found) printf(" none");
    printf("\n   PA0 level: released=%lu low=%lu  (released=0 means PA0 side touches GND or floats)\n", hi[0] & 1, lo[0] & 1);
}

int main(void)
{
    clock_64mhz();
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 11);
    RCC_APB1ENR |= (1u << 17);
    uint32_t crl = GPIOA_CRL;
    crl &= ~((0xFu << 0) | (0xFu << 8) | (0xFu << 12) | (0xFu << 20));
    crl |=  (0x6u << 0) | (0xBu << 8) | (0x4u << 12) | (0x2u << 20);   /* PA0 열린 드레인 출력(LOW 만 내림, HIGH 면 손 뗌 = nTRIP 과 같은 방식), PA2 TX, PA3 RX, PA5 LED */
    GPIOA_CRL = crl;
    GPIOA_BSRR = (1u << 0);                        /* PA0 HIGH = 차단 안 함 */
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 20)) | (0x4u << 20);
    USART2_BRR = 278;
    USART2_CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);
    NVIC_ISER1 = (1u << (38 - 32));
    SYST_RVR = SYSCLK / 1000 - 1; SYST_CVR = 0; SYST_CSR = 7;
    DEMCR |= (1u << 24); DWT_CYCCNT = 0; DWT_CTRL |= 1u;

    pwm_init();

    printf("\nF103RB BKIN test. BKIN=PB12(CN10-16) active LOW. test wire: A0(PA0) <-> PB12\n");
    printf("keys: a=arm/disarm t=trip(PA0 low) r=release(PA0 high) b=software break +/-=duty\n");

    int last_btn = 1, was_on = 0;
    uint32_t next = 0, seen_trips = 0;
    for (;;) {
        int c = uart_getc();
        int btn = (GPIOC_IDR >> 13) & 1;
        if ((btn == 0 && last_btn == 1) || c == 'a') {
            if (TIM1_BDTR & MOE) { pwm_disarm(); printf(">> disarmed\n"); }
            else {
                int r = pwm_arm();
                if (r == 1) printf(">> ARMED\n");
                else if (r == 0) printf(">> arm REFUSED: BKIN is LOW (trip active)\n");
                else printf(">> arm FAILED: MOE did not stick\n");
            }
        }
        last_btn = btn;
        if (c == 't') hw_trip();
        if (c == 'w') wire_scan();
        if (c == 'r') { GPIOA_BSRR = (1u << 0); printf(">> PA0 HIGH (trip released, need 'a' to re-arm)\n"); }
        if (c == 'b') { TIM1_EGR = (1u << 7); printf(">> software break (EGR.BG)\n"); }
        if (c == '+' && duty < 100) { duty += 5; TIM1_CCR1 = PWM_ARR * duty / 100; printf(">> duty %lu%%\n", duty); }
        if (c == '-' && duty > 0)   { duty -= 5; TIM1_CCR1 = PWM_ARR * duty / 100; printf(">> duty %lu%%\n", duty); }

        int on = (TIM1_BDTR & MOE) != 0;
        if (on) GPIOA_BSRR = (1u << 5); else GPIOA_BSRR = (1u << 21);
        if (trip_count != seen_trips) { seen_trips = trip_count; printf("!! BREAK interrupt #%lu at %lu ms (outputs forced LOW by hardware)\n", trip_count, trip_ms); }
        was_on = on;

        if ((int32_t)(ms_ticks - next) >= 0) {
            next = ms_ticks + 500;
            uint32_t ha, hb;
            measure_high(&ha, &hb);
            printf("%s duty=%3lu%% | BKIN(PB12)=%s PA0=%s | trips=%lu | PA8 %3lu.%lu%% PB13 %3lu.%lu%%\n",
                   was_on ? "ARM" : "off", duty, bkin_low() ? "LOW(TRIP)" : "high", (GPIOA_IDR & 1) ? "high" : "LOW",
                   trip_count, ha / 10, ha % 10, hb / 10, hb % 10);
        }
    }
}
