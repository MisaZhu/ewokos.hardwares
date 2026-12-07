/* SPDX-License-Identifier: Apache-2.0 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FDT_MAGIC 0xd00dfeedU
#define FDT_HEADER_SIZE 40U
#define FDT_BEGIN_NODE 1U
#define FDT_PROP 3U
#define FDT_NOP 4U

#define SBI_EXT_DBCN 0x4442434eUL
#define SBI_DBCN_WRITE_BYTE 2UL
#define SBI_LEGACY_CONSOLE_PUTCHAR 1UL

#define SCAUSE_LOAD_ACCESS_FAULT 5UL
#define SCAUSE_STORE_ACCESS_FAULT 7UL
#define UART4_BASE 0x08401000UL
#define UART4_SIZE 0x1000UL
#define UART_THR 0U
#define UART_LSR 5U
#define UART_LSR_THRE (1U << 5)
#define UART_LSR_TEMT (1U << 6)
#define UART_POLL_LIMIT 1000000U

static uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static bool field_equals(const uint8_t *field, size_t available, const char *name)
{
    while (available && *field == (uint8_t)*name) {
        if (*name == '\0')
            return true;
        ++field;
        ++name;
        --available;
    }
    return false;
}

static bool compatible_a210(const uint8_t *values, size_t size)
{
    /* A compatible property is a sequence of NUL-terminated strings. */
    for (size_t offset = 0; offset < size; ++offset) {
        if ((offset == 0 || values[offset - 1] == '\0') &&
            field_equals(values + offset, size - offset, "zhihe,a210"))
            return true;
    }
    return false;
}

static bool root_is_a210(const uint8_t *fdt)
{
    const uint32_t total = read_be32(fdt + 4);
    if (total < FDT_HEADER_SIZE || read_be32(fdt + 20) < 17 || read_be32(fdt + 24) > 17)
        return false;

    const uint32_t nodes = read_be32(fdt + 8);
    const uint32_t strings = read_be32(fdt + 12);
    const uint32_t nodes_size = read_be32(fdt + 36);
    const uint32_t strings_size = read_be32(fdt + 32);
    if (nodes < FDT_HEADER_SIZE || nodes > total || nodes_size > total - nodes ||
        strings < FDT_HEADER_SIZE || strings > total || strings_size > total - strings)
        return false;
    /* The root has an empty name with four-byte alignment. */
    if (nodes_size < 8 || read_be32(fdt + nodes) != FDT_BEGIN_NODE || fdt[nodes + 4] != 0)
        return false;

    for (size_t offset = 8; nodes_size - offset >= 4;) {
        const uint8_t *property = fdt + nodes + offset;
        const uint32_t token = read_be32(property);
        if (token == FDT_NOP) {
            offset += 4;
            continue;
        }
        if (token != FDT_PROP || nodes_size - offset < 12)
            break;
        const uint32_t length = read_be32(property + 4);
        const uint32_t name = read_be32(property + 8);
        const size_t padded = ((size_t)length + 3) & ~(size_t)3;
        if (padded > nodes_size - offset - 12 || name >= strings_size)
            return false;
        if (field_equals(fdt + strings + name, strings_size - name, "compatible"))
            return compatible_a210(property + 12, length);
        offset += 12 + padded;
    }
    return false;
}

static long sbi_putchar(unsigned long extension, unsigned long function, unsigned char ch)
{
    register unsigned long a0 __asm__("a0") = ch;
    register unsigned long a1 __asm__("a1");
    register unsigned long a6 __asm__("a6") = function;
    register unsigned long a7 __asm__("a7") = extension;
    __asm__ volatile("ecall" : "+r"(a0), "=r"(a1) : "r"(a6), "r"(a7) : "memory");
    return (long)a0;
}

static void firmware_puts(const char *message)
{
    for (; *message; ++message)
        if (sbi_putchar(SBI_EXT_DBCN, SBI_DBCN_WRITE_BYTE, *message) != 0)
            sbi_putchar(SBI_LEGACY_CONSOLE_PUTCHAR, 0, *message);
}

static bool uart_ready(volatile uint32_t *registers, uint32_t mask)
{
    for (uint32_t tries = 0; tries < UART_POLL_LIMIT; ++tries)
        if (registers[UART_LSR] & mask)
            return true;
    return false;
}

static bool uart4_puts(const char *message)
{
    /* Firmware has already configured UART4's clocks, pins and baud rate. */
    volatile uint32_t *registers = (volatile uint32_t *)UART4_BASE;
    for (; *message; ++message) {
        if (!uart_ready(registers, UART_LSR_THRE))
            return false;
        registers[UART_THR] = (uint8_t)*message;
    }
    return uart_ready(registers, UART_LSR_TEMT);
}

void a210_probe_trap(unsigned long cause, uintptr_t fault_address)
{
    if ((cause == SCAUSE_LOAD_ACCESS_FAULT || cause == SCAUSE_STORE_ACCESS_FAULT) &&
        fault_address >= UART4_BASE && fault_address < UART4_BASE + UART4_SIZE)
        firmware_puts("EwokOS A210 probe: UART4 access fault\r\n");
    else
        firmware_puts("EwokOS A210 probe: unexpected supervisor trap\r\n");
}

void a210_boot_probe(unsigned long hart, const uint8_t *fdt)
{
    (void)hart;
    unsigned long satp;
    __asm__ volatile("csrr %0, satp" : "=r"(satp));
    firmware_puts("EwokOS A210 probe: entered from firmware\r\n");
    if (satp != 0) {
        firmware_puts("EwokOS A210 probe: expected address translation disabled\r\n");
        return;
    }
    if (fdt == NULL || ((uintptr_t)fdt & 7U) != 0 || read_be32(fdt) != FDT_MAGIC) {
        firmware_puts("EwokOS A210 probe: missing or invalid FDT\r\n");
        return;
    }
    if (!root_is_a210(fdt)) {
        firmware_puts("EwokOS A210 probe: UART4 skipped (expected zhihe,a210 in FDT)\r\n");
        return;
    }
    firmware_puts("EwokOS A210 probe: A210 FDT recognized; checking UART4\r\n");
    if (!uart4_puts("EwokOS A210 probe: firmware handoff and UART4 OK\r\n"))
        firmware_puts("EwokOS A210 probe: UART4 timed out\r\n");
}
