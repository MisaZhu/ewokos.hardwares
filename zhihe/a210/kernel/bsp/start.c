/* SPDX-License-Identifier: Apache-2.0 */

#include <stddef.h>
#include <stdint.h>
#include <kernel/kernel.h>
#include <kernel/system.h>
#include <sbi.h>
#include "bootinfo.h"

/* The common kernel clears BSS again after _boot_start returns. */
struct a210_bootinfo a210_boot __attribute__((section(".data.a210_boot"))) = {0};

_Noreturn void a210_boot_fail(const char *message)
{
    for (; *message; ++message) {
        struct sbiret result = sbi_ecall(0x4442434e, 2, (uint8_t)*message, 0, 0, 0, 0, 0);
        if (result.error != SBI_SUCCESS)
            sbi_console_putchar(*message);
    }
    for (;;)
        __asm__ volatile("wfi");
}

void _boot_start(unsigned long hart_id, uintptr_t fdt)
{
    set_vector_table((uintptr_t)&interrupt_table_start);
    /* U-Boot places the DTB in the low DDR bank and passes its physical address. */
    const size_t fdt_limit = 2U * MB;
    if (fdt < A210_RAM_BASE || fdt > (UINT64_C(1) << 32) - fdt_limit ||
        !a210_bootinfo_parse((const void *)fdt, fdt_limit, fdt,
                             (uintptr_t)_kernel_end, &a210_boot))
        a210_boot_fail("ewokos a210: invalid device tree or RAM layout\r\n");
    /* The hart that won the entry lottery keeps its firmware a0 value. */
    a210_boot.hart_id = hart_id;
}
