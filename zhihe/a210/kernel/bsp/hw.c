/* SPDX-License-Identifier: Apache-2.0 */

#include <arch_context.h>
#include <dev/sd.h>
#include <dev/uart.h>
#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <kernel/system.h>
#include <kstring.h>
#include <kprintf.h>
#include <mm/kalloc.h>
#include <mm/mmu.h>
#include <a210_board.h>
#include <a210_uart.h>
#include "bootinfo.h"

extern const uint8_t a210_ramdisk_start[];
extern const uint8_t a210_ramdisk_end[];

ewokos_addr_t _core_base_offset;
static uint32_t pending_sector;
static struct a210_ramdisk bootfs;

_Static_assert(sizeof(struct a210_ramdisk) <= PLATFORM_DATA_SIZE,
               "A210 ramdisk info must fit in platform_data");

void sys_info_init_arch(void)
{
    memset(&_sys_info, 0, sizeof(_sys_info));
    strcpy(_sys_info.machine, "zhihe-a210");
    strcpy(_sys_info.arch, "risc-v rv64");
    _sys_info.phy_offset = A210_RAM_BASE;
    _sys_info.allocable_phy_mem_top = a210_boot.alloc_end;
    _sys_info.total_phy_mem_size = a210_boot.alloc_end - A210_RAM_BASE;
    _sys_info.total_usable_mem_size = _sys_info.total_phy_mem_size;
    _sys_info.vector_base = (uintptr_t)&interrupt_table_start;
    _sys_info.mmio.phy_base = A210_UART4_BASE;
    _sys_info.mmio.size = A210_UART4_SIZE;
    _sys_info.cores = 1;
    if (V2P(KMALLOC_BOOT_END) + PAGE_SIZE > _sys_info.allocable_phy_mem_top)
        a210_boot_fail("ewokos a210: insufficient safe RAM for kernel bootstrap\r\n");

    bootfs = (struct a210_ramdisk){
        .user_vlenb = riscv_probe_user_vector(),
        .hart_id = a210_boot.hart_id,
        .hart_valid = 1,
        .phys = V2P((uintptr_t)a210_ramdisk_start),
        .size = (uintptr_t)a210_ramdisk_end - (uintptr_t)a210_ramdisk_start,
    };
    if (a210_boot.initrd_start != 0) {
        bootfs.phys = a210_boot.initrd_start;
        bootfs.size = a210_boot.initrd_end - a210_boot.initrd_start;
        bootfs.external = 1;
    }
    memcpy(_sys_info.platform_data, &bootfs, sizeof(bootfs));
}

void arch_vm(page_dir_entry_t *vm)
{
    /* Kernel boot readers run in the initial VM. Userspace bootfs
     * clients install and release their own view through libbsp. */
    if (bootfs.external != 0 && (uintptr_t)vm == KERNEL_PAGE_DIR_BASE &&
        map_pages_size(vm, A210_RAMDISK_MAP, bootfs.phys, bootfs.size,
                       AP_RW_D, PTE_ATTR_WRBACK) != 0)
        a210_boot_fail("ewokos a210: could not map model boot filesystem\r\n");
}

void kalloc_arch(void)
{
    kalloc_append(P2V(_sys_info.allocable_phy_mem_base),
                 P2V(_sys_info.allocable_phy_mem_top));
}

int32_t uart_dev_init(uint32_t baud)
{
    /* Keep the baud rate and pin configuration established by U-Boot. */
    (void)baud;
    return 0;
}

int32_t uart_write(const void *data, uint32_t size)
{
    volatile uint32_t *uart = (volatile uint32_t *)_sys_info.mmio.v_base;
    const uint8_t *bytes = data;
    uint32_t written = 0;
    for (; written < size; ++written) {
        if (bytes[written] == '\n' && !a210_uart_putc(uart, '\r'))
            break;
        if (!a210_uart_putc(uart, bytes[written]))
            break;
    }
    return written;
}

static uint32_t ramdisk_sectors(void)
{
    return bootfs.size / A210_SECTOR_SIZE;
}

int32_t sd_init(void)
{
    if (bootfs.external) {
        const uint8_t *super = (const uint8_t *)(A210_RAMDISK_MAP + 1024);
        if (super[56] != 0x53 || super[57] != 0xef)
            a210_boot_fail("ewokos a210: model initrd requires an ext2 filesystem\r\n");
        printf("a210: model bootfs at 0x%x (%u MiB)\n", bootfs.phys,
               bootfs.size / (1024U * 1024U));
    }
    return 0;
}

int32_t sd_dev_read(int32_t sector)
{
    if (sector < 0 || (uint32_t)sector >= ramdisk_sectors())
        return -1;
    pending_sector = sector;
    return 0;
}

int32_t sd_dev_read_done(void *buffer)
{
    return sd_dev_read_blocks(pending_sector, buffer, 1);
}

int32_t sd_dev_read_blocks(int32_t sector, void *buffer, uint32_t count)
{
    const uint32_t limit = ramdisk_sectors();
    if (sector < 0 || (uint32_t)sector > limit || count > limit - (uint32_t)sector)
        return -1;
    const uint8_t *source = bootfs.external ?
        (const uint8_t *)A210_RAMDISK_MAP : a210_ramdisk_start;
    memcpy(buffer, source + (uint32_t)sector * A210_SECTOR_SIZE,
           count * A210_SECTOR_SIZE);
    return 0;
}

int32_t sd_dev_write(int32_t sector, const void *buffer)
{
    (void)sector;
    (void)buffer;
    return -1;
}

int32_t sd_dev_write_done(void)
{
    return -1;
}
