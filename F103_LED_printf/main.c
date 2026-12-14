/* NUCLEO-F103RB 연습: LD2(PA5) 깜빡이기 + USART2(PA2/PA3 -> ST-LINK 가상 COM) printf
 * HAL 없이 레지스터 직접 사용. 클럭은 기본 HSI 8MHz 그대로.
 * 파란 버튼 B1(PC13)을 누르면 깜빡임 빠르기가 바뀐다. */
#include <stdint.h>
#include <stdio.h>

#define REG(a) (*(volatile uint32_t *)(a))
/* RCC */
#define RCC_APB2ENR REG(0x40021018)
#define RCC_APB1ENR REG(0x4002101C)
/* GPIO */
#define GPIOA_CRL   REG(0x40010800)
#define GPIOA_BSRR  REG(0x40010810)
#define GPIOC_CRH   REG(0x40011004)
#define GPIOC_IDR   REG(0x40011008)
/* USART2 */
#define USART2_SR   REG(0x40004400)
#define USART2_DR   REG(0x40004404)
#define USART2_BRR  REG(0x40004408)
#define USART2_CR1  REG(0x4000440C)
/* SysTick */
#define SYST_CSR    REG(0xE000E010)
#define SYST_RVR    REG(0xE000E014)
#define SYST_CVR    REG(0xE000E018)

#define F_CPU 8000000UL

static volatile uint32_t ms_ticks;
void SysTick_Handler(void) { ms_ticks++; }

static void delay_ms(uint32_t ms) { uint32_t t0 = ms_ticks; while (ms_ticks - t0 < ms) {} }

static void uart_putc(char c) { while (!(USART2_SR & (1u << 7))) {} USART2_DR = (uint8_t)c; }

/* newlib printf 가 이 함수로 글자를 내보낸다 */
int _write(int fd, char *buf, int len)
{
    (void)fd;
    for (int i = 0; i < len; i++) {
        if (buf[i] == '\n') uart_putc('\r');
        uart_putc(buf[i]);
    }
    return len;
}

int main(void)
{
    /* 클럭 켜기: GPIOA(bit2), GPIOC(bit4), AFIO(bit0) / USART2(APB1 bit17) */
    RCC_APB2ENR |= (1u << 0) | (1u << 2) | (1u << 4);
    RCC_APB1ENR |= (1u << 17);

    /* PA5 = LED 출력(2MHz push-pull, 0b0010), PA2 = TX 대체기능 push-pull(0b1011), PA3 = RX 입력(0b0100) */
    uint32_t crl = GPIOA_CRL;
    crl &= ~((0xFu << 8) | (0xFu << 12) | (0xFu << 20));
    crl |=  (0xBu << 8) | (0x4u << 12) | (0x2u << 20);
    GPIOA_CRL = crl;

    /* PC13 = 버튼 입력(플로팅, 보드에 풀업 있음) */
    GPIOC_CRH = (GPIOC_CRH & ~(0xFu << 20)) | (0x4u << 20);

    /* USART2 115200 bps (8MHz / 115200 = 69.4) */
    USART2_BRR = 69;
    USART2_CR1 = (1u << 13) | (1u << 3) | (1u << 2); /* UE, TE, RE */

    /* SysTick 1ms */
    SYST_RVR = F_CPU / 1000 - 1;
    SYST_CVR = 0;
    SYST_CSR = 7;

    printf("\nNUCLEO-F103RB hello! (HSI %lu Hz)\n", F_CPU);

    uint32_t count = 0, period = 500;
    int last_btn = 1;
    for (;;) {
        GPIOA_BSRR = (1u << 5);          /* LED 켜기 */
        delay_ms(period);
        GPIOA_BSRR = (1u << (5 + 16));   /* LED 끄기 */
        delay_ms(period);

        int btn = (GPIOC_IDR >> 13) & 1; /* 누르면 0 */
        if (btn == 0 && last_btn == 1) {
            period = (period == 500) ? 100 : 500;
            printf("button! period=%lu ms\n", period);
        }
        last_btn = btn;

        printf("blink %lu  t=%lu ms\n", ++count, ms_ticks);
    }
}

/* newlib 이 찾는 빈 함수들 (경고 없애기용) */
#include <sys/stat.h>
int _close(int f) { (void)f; return -1; }
int _fstat(int f, struct stat *st) { (void)f; st->st_mode = S_IFCHR; return 0; }
int _isatty(int f) { (void)f; return 1; }
int _lseek(int f, int p, int d) { (void)f; (void)p; (void)d; return 0; }
int _read(int f, char *p, int n) { (void)f; (void)p; (void)n; return 0; }
