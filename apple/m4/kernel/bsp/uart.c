#include <dev/uart.h>
#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <mm/mmu.h>
#include <stdint.h>
#include "hw_arch.h"
#include "fb_font.h"

/*
 * Apple M4 console:
 *   1. draws kernel output onto the firmware simple-framebuffer mapped at
 *      MMIO_BASE + APPLE_M4_FB_WIN_OFF (640x1136 x8r8g8b8 on this machine);
 *   2. mirrors the tail of the log into a UEFI variable ("EwokLog") via
 *      SetVariable + the identity-mapped RuntimeServices, giving a persistent
 *      remote-readable boot log without a serial port.
 *
 * The framebuffer is the only interactive channel on these boards (no
 * external debug header); EFI vars
 * are the crash breadcrumb that survives a watchdog reset into the next boot.
 */

#ifdef APPLE_M4_QEMU_TEST

/* QEMU virt validation console: PL011 at 0x09000000 (edk2 left it up). */
#define PL011_BASE (MMIO_BASE + APPLE_M4_UART_WIN_OFF)
#define PL011_DR   (PL011_BASE + 0x00)
#define PL011_FR   (PL011_BASE + 0x18)
#define PL011_CR   (PL011_BASE + 0x30)
#define PL011_TXFF (1u << 5)

static int _qemu_uart_ready;

void apple_m4_console_init(void) {
    if (_qemu_uart_ready)
        return;
    *(volatile uint32_t*)(uintptr_t)PL011_CR |= 0x301u; /* UARTEN|TXE|RXE */
    _qemu_uart_ready = 1;
}

static void pl011_putc(char c) {
    if (!_qemu_uart_ready)
        apple_m4_console_init();
    for (volatile uint32_t i = 0; i < 1000000; i++) {
        if ((*(volatile uint32_t*)(uintptr_t)PL011_FR & PL011_TXFF) == 0)
            break;
    }
    *(volatile uint32_t*)(uintptr_t)PL011_DR = (uint32_t)(uint8_t)c;
}

void apple_m4_dbg_putc(char c) {
    if (c == '\n')
        pl011_putc('\r');
    pl011_putc(c);
}

void apple_m4_dbg_puts(const char* s) {
    while (*s)
        apple_m4_dbg_putc(*s++);
}

void apple_m4_dbg_hex(uint64_t v) {
    static const char h[] = "0123456789abcdef";
    apple_m4_dbg_puts("0x");
    for (int i = 60; i >= 0; i -= 4)
        pl011_putc(h[(v >> i) & 0xf]);
}

void apple_m4_dbg_dec(uint64_t v) {
    char b[24];
    int i = 23;
    b[i] = 0;
    if (v == 0) b[--i] = '0';
    while (v && i > 0) {
        b[--i] = (char)('0' + (v % 10));
        v /= 10;
    }
    apple_m4_dbg_puts(&b[i]);
}

int32_t uart_dev_init(uint32_t baud) {
    (void)baud;
    apple_m4_console_init();
    return 0;
}

int32_t uart_write(const void* data, uint32_t size) {
    const char* p = (const char*)data;
    for (uint32_t i = 0; i < size; i++) {
        if (p[i] == '\n')
            pl011_putc('\r');
        pl011_putc(p[i]);
    }
    return (int32_t)size;
}

#else /* Apple M4 real hardware console: kernel output disabled */
void apple_m4_console_init(void) {
}

void apple_m4_dbg_putc(char c) {
    (void)c;
}

void apple_m4_dbg_puts(const char* s) {
    (void)s;
}

void apple_m4_dbg_hex(uint64_t v) {
    (void)v;
}

void apple_m4_dbg_dec(uint64_t v) {
    (void)v;
}

int32_t uart_dev_init(uint32_t baud) {
    (void)baud;
    return 0;
}

int32_t uart_write(const void* data, uint32_t size) {
    (void)data;
    return (int32_t)size;
}

#endif /* APPLE_M4_QEMU_TEST */
