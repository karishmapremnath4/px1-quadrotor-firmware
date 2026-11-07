/* Reset path and vector table for the STM32F407VG.
 *
 * No CMSIS, no vendor HAL. The whole startup is: set the stack, copy .data,
 * zero .bss, paint the stack guard, enable the FPU, start the cycle counter,
 * call main. */
#include <stdint.h>

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern uint32_t _guard_start, _guard_end;
extern int main(void);

#define GUARD_PATTERN 0xC0FFEE00u

/* Cortex-M4 DWT, used to count cycles per control tick. */
#define DEMCR   (*(volatile uint32_t*)0xE000EDFCu)
#define DWT_CTL (*(volatile uint32_t*)0xE0001000u)
#define CPACR   (*(volatile uint32_t*)0xE000ED88u)

void Default_Handler(void) { for (;;) {} }

void Reset_Handler(void)
{
    /* The FPU must be enabled before any float instruction executes, which
     * means before main and before any static initialiser. */
    CPACR |= (0xFu << 20);
    __asm volatile ("dsb; isb");

    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; ) *dst++ = 0u;

    /* Paint the guard so stack high-water can be measured, not estimated. */
    for (dst = &_guard_start; dst < &_guard_end; ) *dst++ = GUARD_PATTERN;

    DEMCR   |= (1u << 24);        /* TRCENA  */
    DWT_CTL |= 1u;                /* CYCCNT enable */

    (void)main();
    for (;;) {}
}

void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used))
void (* const g_vectors[])(void) = {
    (void (*)(void))&_estack,
    Reset_Handler, NMI_Handler, HardFault_Handler, MemManage_Handler,
    BusFault_Handler, UsageFault_Handler, 0, 0, 0, 0,
    SVC_Handler, DebugMon_Handler, 0, PendSV_Handler, SysTick_Handler,
};

/* No heap on this target. Stubbing _sbrk to fail makes "no dynamic
 * allocation" a property of the binary rather than a claim about the source:
 * any call to malloc that slipped in would fail at link or at runtime here. */
void *_sbrk(int incr) { (void)incr; return (void *)-1; }
int _write(int f, char *b, int n) { (void)f; (void)b; return n; }
int _close(int f) { (void)f; return -1; }
int _lseek(int f, int o, int w) { (void)f; (void)o; (void)w; return 0; }
int _read(int f, char *b, int n) { (void)f; (void)b; (void)n; return 0; }
int _fstat(int f, void *st) { (void)f; (void)st; return 0; }
int _isatty(int f) { (void)f; return 0; }
void _exit(int c) { (void)c; for (;;) {} }
int _kill(int p, int s) { (void)p; (void)s; return -1; }
int _getpid(void) { return 1; }
