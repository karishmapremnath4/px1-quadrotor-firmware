/* The four HIL porting hooks for an STM32F407VG (F407G-DISC1).
 *
 * UNTESTED. Written from RM0090 against a board that does not exist yet.
 * Every register value below is traceable to the reference manual, but none
 * of it has been executed. Treat the first bring-up as debugging, not as
 * verification.
 *
 * Clock: HSE 8 MHz (the Discovery's ST-LINK supplies 8 MHz on OSC_IN)
 *        PLL -> 168 MHz SYSCLK, AHB 168, APB1 42, APB2 84
 * UART:  USART2 on PA2 (TX) / PA3 (RX), AF7, on APB1
 */
#include <stdint.h>

#define RCC_BASE    0x40023800u
#define RCC_CR      (*(volatile uint32_t*)(RCC_BASE + 0x00))
#define RCC_PLLCFGR (*(volatile uint32_t*)(RCC_BASE + 0x04))
#define RCC_CFGR    (*(volatile uint32_t*)(RCC_BASE + 0x08))
#define RCC_AHB1ENR (*(volatile uint32_t*)(RCC_BASE + 0x30))
#define RCC_APB1ENR (*(volatile uint32_t*)(RCC_BASE + 0x40))

#define FLASH_ACR   (*(volatile uint32_t*)0x40023C00u)
#define PWR_CR      (*(volatile uint32_t*)0x40007000u)

#define GPIOA_BASE  0x40020000u
#define GPIOA_MODER (*(volatile uint32_t*)(GPIOA_BASE + 0x00))
#define GPIOA_OSPEED (*(volatile uint32_t*)(GPIOA_BASE + 0x08))
#define GPIOA_PUPDR (*(volatile uint32_t*)(GPIOA_BASE + 0x0C))
#define GPIOA_AFRL  (*(volatile uint32_t*)(GPIOA_BASE + 0x20))

#define USART2_BASE 0x40004400u
#define USART2_SR   (*(volatile uint32_t*)(USART2_BASE + 0x00))
#define USART2_DR   (*(volatile uint32_t*)(USART2_BASE + 0x04))
#define USART2_BRR  (*(volatile uint32_t*)(USART2_BASE + 0x08))
#define USART2_CR1  (*(volatile uint32_t*)(USART2_BASE + 0x0C))

#define SR_RXNE (1u << 5)
#define SR_TXE  (1u << 7)

#define DWT_CYCCNT (*(volatile uint32_t*)0xE0001004u)

#define APB1_HZ 42000000u

static void clock_168mhz(void)
{
    /* Voltage scale 1 is required above 144 MHz (RM0090 5.1.4). */
    RCC_APB1ENR |= (1u << 28);              /* PWREN  */
    PWR_CR      |= (3u << 14);              /* VOS=11 */

    RCC_CR |= (1u << 16);                   /* HSEON */
    while (!(RCC_CR & (1u << 17))) { }      /* HSERDY */

    /* 8 MHz / M=8 = 1 MHz VCO input; x N=336 = 336 MHz; / P=2 = 168 MHz.
     * Q=7 gives 48 MHz for USB, unused here but kept legal. */
    RCC_PLLCFGR = (8u) | (336u << 6) | (0u << 16) | (1u << 22) | (7u << 24);

    /* Flash latency MUST be raised before the clock, not after (RM0090 3.5.1):
     * 168 MHz at 3.3 V needs 5 wait states. */
    FLASH_ACR = (1u << 10) | (1u << 9) | (1u << 8) | 5u;   /* DCEN ICEN PRFTEN */

    RCC_CFGR = (0u << 4) | (5u << 10) | (4u << 13);        /* AHB/1 APB1/4 APB2/2 */

    RCC_CR |= (1u << 24);                   /* PLLON  */
    while (!(RCC_CR & (1u << 25))) { }      /* PLLRDY */

    RCC_CFGR = (RCC_CFGR & ~3u) | 2u;       /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3u) != 2u) { }
}

void hil_uart_init(uint32_t baud)
{
    clock_168mhz();

    RCC_AHB1ENR |= (1u << 0);               /* GPIOAEN */
    RCC_APB1ENR |= (1u << 17);              /* USART2EN */

    /* PA2, PA3 to alternate function, AF7, high speed, pull-up on RX */
    GPIOA_MODER  = (GPIOA_MODER & ~((3u << 4) | (3u << 6))) | (2u << 4) | (2u << 6);
    GPIOA_OSPEED = (GPIOA_OSPEED | (3u << 4) | (3u << 6));
    GPIOA_PUPDR  = (GPIOA_PUPDR & ~(3u << 6)) | (1u << 6);
    GPIOA_AFRL   = (GPIOA_AFRL & ~((0xFu << 8) | (0xFu << 12)))
                 | (7u << 8) | (7u << 12);

    /* OVER8=0: USARTDIV = APB1 / (16 * baud), split 12.4 fixed point.
     * At 921600 this is 2.848 -> mantissa 2, fraction 14, which is a 0.6%
     * error. Within the ~2% a UART tolerates, but 460800 (5.697 -> 5:11,
     * 0.03% error) is the safer first bring-up if framing errors appear. */
    const uint32_t div16 = (APB1_HZ + (baud / 2u)) / baud;   /* 16 * USARTDIV */
    USART2_BRR = div16;

    USART2_CR1 = (1u << 13) | (1u << 3) | (1u << 2);   /* UE | TE | RE */
}

int hil_uart_read(uint8_t *dst, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) {
        while (!(USART2_SR & SR_RXNE)) { }
        dst[i] = (uint8_t)(USART2_DR & 0xFFu);
    }
    return (int)n;
}

void hil_uart_write(const uint8_t *src, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) {
        while (!(USART2_SR & SR_TXE)) { }
        USART2_DR = src[i];
    }
}

uint32_t hil_cycles(void) { return DWT_CYCCNT; }
