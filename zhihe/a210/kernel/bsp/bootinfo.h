/* SPDX-License-Identifier: Apache-2.0 */

#ifndef A210_BOOTINFO_H
#define A210_BOOTINFO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define A210_RAM_BASE UINT64_C(0x80000000)
#define A210_KERNEL_START UINT64_C(0x80200000)
#define A210_RAM_LIMIT UINT64_C(0x88000000)
/* First board-owned carveout in the vendor 4 GiB EVB layout starts at
 * 0x100000000. Keep the model rootfs below it, in a separate DDR window. */
#define A210_MODEL_RAM_START UINT64_C(0xc8000000)
#define A210_MODEL_RAM_END UINT64_C(0x100000000)
#define A210_TIMEBASE_HZ UINT32_C(24000000)

struct a210_bootinfo {
    uint64_t ram_start;
    uint64_t ram_end;
    uint64_t alloc_end;
    uint64_t initrd_start;
    uint64_t initrd_end;
    uint32_t timebase_frequency;
    unsigned long hart_id;
};

extern struct a210_bootinfo a210_boot;
_Noreturn void a210_boot_fail(const char *message);

/* kernel_end includes the linked image and any early workspace already in use.
 * accessible_bytes is the remaining accessible span at fdt, not a size from
 * its header. fdt_phys is the physical address supplied by the bootloader. */
bool a210_bootinfo_parse(const void *fdt, size_t accessible_bytes,
                       uint64_t fdt_phys, uint64_t kernel_end,
                       struct a210_bootinfo *info);

#endif
