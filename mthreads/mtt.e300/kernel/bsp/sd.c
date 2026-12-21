#include <dev/sd.h>
#include <mm/mmu.h>
#include <kstring.h>
#include <stdint.h>
#include <stddef.h>
#include "hw_arch.h"

/*
 * Kernel boot filesystem reader for MTT E300: U-Boot `booti` loads the
 * ext3 initramfs into RAM (initrdaddr, reported through the DT /chosen
 * linux,initrd-start/end properties).  The kernel reads kernel.conf and
 * /sbin/init from it via the ext3 sector hooks; a persistent rootfs daemon
 * is a later phase.
 */

static int32_t _pending_sector = -1;

static void* rd_ptr(int32_t sector, uint32_t count) {
    uint64_t off = (uint64_t)(uint32_t)sector * 512ULL;
    uint64_t end = off + (uint64_t)count * 512ULL;
    if (mtt_e300_initrd_size == 0 || end > mtt_e300_initrd_size)
        return NULL;
    return (void*)P2V(mtt_e300_initrd_base + off);
}

int32_t sd_init(void) {
    return mtt_e300_initrd_size != 0 ? 0 : -1;
}

int32_t sd_dev_read(int32_t sector) {
    _pending_sector = sector;
    return 0;
}

int32_t sd_dev_read_done(void* buf) {
    if (_pending_sector < 0)
        return -1;
    int32_t sector = _pending_sector;
    _pending_sector = -1;
    return sd_dev_read_blocks(sector, buf, 1U);
}

int32_t sd_dev_read_blocks(int32_t sector, void* buf, uint32_t count) {
    if (sector < 0 || buf == NULL || count == 0)
        return -1;
    void* src = rd_ptr(sector, count);
    if (src == NULL)
        return -1;
    uint32_t bytes = count * 512U;
    uint8_t* d = (uint8_t*)buf;
    const uint8_t* q = (const uint8_t*)src;
    for (uint32_t i = 0; i < bytes; i++)
        d[i] = q[i];
    return 0;
}

int32_t sd_dev_write(int32_t sector, const void* buf) {
    (void)sector;
    (void)buf;
    return -1;
}

int32_t sd_dev_write_done(void) {
    return -1;
}

void sd_dev_handle(void) {
}
