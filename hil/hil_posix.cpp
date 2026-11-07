/* The four porting hooks, implemented on stdin/stdout.
 *
 * This is how the HIL stack is validated without a board: the same
 * hil_target.cpp that will run on the dev board runs here as a subprocess,
 * speaking the same protocol over pipes. When a board does appear, only
 * these four functions change. */
#include <unistd.h>
#include <cstdint>
#include <ctime>

extern "C" {

void hil_uart_init(uint32_t) {}

int hil_uart_read(uint8_t *dst, uint32_t n)
{
    uint32_t got = 0;
    while (got < n) {
        const ssize_t r = ::read(STDIN_FILENO, dst + got, n - got);
        if (r <= 0) return -1;
        got += static_cast<uint32_t>(r);
    }
    return static_cast<int>(n);
}

void hil_uart_write(const uint8_t *src, uint32_t n)
{
    uint32_t sent = 0;
    while (sent < n) {
        const ssize_t w = ::write(STDOUT_FILENO, src + sent, n - sent);
        if (w <= 0) return;
        sent += static_cast<uint32_t>(w);
    }
}

/* Stands in for the DWT cycle counter. On the host this is nanoseconds, not
 * cycles - the loopback exists to validate framing, not to measure timing. */
uint32_t hil_cycles(void)
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint32_t>(ts.tv_nsec);
}

}

extern "C" int hil_main(void);
int main(void) { return hil_main(); }
