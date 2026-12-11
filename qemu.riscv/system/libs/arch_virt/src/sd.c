#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <sysinfo.h>

/**
 * initialize EMMC to read SDHC card
 */
/* rootfs image window: must match INITRD_RAM_VADDR/SIZE in the kernel BSP
   (hw_info_arch.c); 0xF0000000 sits clear of the MMIO window and of the
   identity sys_dma window, which with the default whole-RAM contig range
   reaches at most DMA_V_BASE + RAM span (~0xDF8xxxxx) */
#define INITRD_RAM_VADDR 0xF0000000
#define INITRD_RAM_SIZE  (512*1024*1024)

int32_t virt_sd_init(void) {
    _mmio_base = mmio_map();
    syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)INITRD_RAM_VADDR, 0xe0000000, INITRD_RAM_SIZE);
    return 0;
}


int32_t virt_sd_read_sector(int32_t sector, void* buf) {
    memcpy(buf, (void*)(INITRD_RAM_VADDR + sector * 512L), 512);
    return 0;
}

int32_t virt_sd_write_sector(int32_t sector, const void* buf) {

    return 0;
}

