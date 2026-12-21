#include <mm/mmu.h>
#include <stdint.h>
#include "hw_arch.h"

/*
 * Raw ns16550 debug output on uart7 (0x47000, reg-shift 2, 32-bit registers).
 * U-Boot already configured clock, pinmux and the 115200 8N1 baud rate; this
 * driver only polls THRE and pushes bytes, mirroring the 8gen3 early console.
 * It must work on the early boot page tables and on the final kernel VM, so
 * it only uses MMIO_BASE + MTT_E300_UART7_OFF.
 */

#define UART7_BASE (MMIO_BASE + MTT_E300_UART7_OFF)
#define UART7_THR  0x00
#define UART7_LSR  0x14
#define UART7_THRE (1u << 5)

static inline uint32_t uart7_read(uint32_t off) {
    return get32(UART7_BASE + off);
}

static inline void uart7_write(uint32_t off, uint32_t v) {
    put32(UART7_BASE + off, v);
}

void mtt_e300_dbg_putc(char c) {
    if (!mtt_e300_serial_on)
        return;
    for (volatile uint32_t i = 0; i < 1000000; i++) {
        if (uart7_read(UART7_LSR) & UART7_THRE)
            break;
    }
    uart7_write(UART7_THR, (uint32_t)(uint8_t)c);
}

void mtt_e300_dbg_write(const char* s, uint32_t size) {
    if (!mtt_e300_serial_on)
        return;
    for (uint32_t i = 0; i < size; i++) {
        if (s[i] == '\n')
            mtt_e300_dbg_putc('\r');
        mtt_e300_dbg_putc(s[i]);
    }
}

void mtt_e300_dbg_puts(const char* s) {
    if (!mtt_e300_serial_on)
        return;
    while (*s) {
        if (*s == '\n')
            mtt_e300_dbg_putc('\r');
        mtt_e300_dbg_putc(*s++);
    }
}

void mtt_e300_dbg_hex(uint64_t v) {
    static const char h[] = "0123456789abcdef";
    mtt_e300_dbg_puts("0x");
    for (int i = 60; i >= 0; i -= 4)
        mtt_e300_dbg_putc(h[(v >> i) & 0xF]);
}

void mtt_e300_dbg_dec(uint64_t v) {
    char buf[24];
    int i = (int)sizeof(buf) - 1;
    buf[i] = 0;
    if (v == 0)
        buf[--i] = '0';
    while (v > 0 && i > 0) {
        buf[--i] = (char)('0' + (v % 10));
        v /= 10;
    }
    mtt_e300_dbg_puts(&buf[i]);
}
