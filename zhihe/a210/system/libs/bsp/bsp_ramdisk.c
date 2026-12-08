/* SPDX-License-Identifier: Apache-2.0 */

#include <bsp/bsp_bootfs.h>
#include <bsp/bsp_sd.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <sd/sd.h>
#include <string.h>

#include "a210_board.h"

#define EXT2_SUPER_END 2048U

static uint32_t ramdisk_size;

int bsp_bootfs_map(void)
{
    sys_info_t info;
    struct a210_ramdisk ramdisk;
    if (ramdisk_size != 0)
        return 0;
    if (sys_get_sys_info(&info) != 0 || info.page_size == 0)
        return -1;

    memcpy(&ramdisk, info.platform_data, sizeof(ramdisk));
    const uint32_t max_size = ramdisk.external ? A210_BOOTFS_INITRD_MAX : A210_BOOTFS_EMBEDDED_MAX;
    if (ramdisk.phys == 0 || ramdisk.size < EXT2_SUPER_END ||
            ramdisk.size > max_size ||
            ramdisk.phys % info.page_size != 0 ||
            ramdisk.size % info.page_size != 0 ||
            (uint64_t)ramdisk.phys + ramdisk.size > (UINT64_C(1) << 32))
        return -1;

    if (syscall3(SYS_MEM_MAP_NOCACHE, A210_RAMDISK_MAP,
            ramdisk.phys, ramdisk.size) != A210_RAMDISK_MAP)
        return -1;
    ramdisk_size = ramdisk.size;
    return 0;
}

void bsp_bootfs_unmap(void)
{
    if (ramdisk_size != 0 &&
            syscall2(SYS_MEM_UNMAP, A210_RAMDISK_MAP, ramdisk_size) == 0)
        ramdisk_size = 0;
}

static int32_t ramdisk_read(int32_t start, void* buf, uint32_t count, uint32_t unit)
{
    uint32_t units = ramdisk_size / unit;
    if (ramdisk_size == 0 || start < 0 || (uint32_t)start > units ||
            count > units - (uint32_t)start || (count != 0 && buf == NULL))
        return -1;
    if (count != 0)
        memcpy(buf, (const void*)(A210_RAMDISK_MAP + (uint32_t)start * unit),
                count * unit);
    return 0;
}

int32_t bsp_bootfs_read_block(int32_t block, void* buf)
{
    return bsp_bootfs_read_blocks(block, buf, 1);
}

int32_t bsp_bootfs_read_blocks(int32_t block, void* buf, uint32_t count)
{
    return ramdisk_read(block, buf, count, sd_get_block_size());
}

int32_t bsp_bootfs_write_block(int32_t block, const void* buf)
{
    return bsp_bootfs_write_blocks(block, buf, 1);
}

int32_t bsp_bootfs_write_blocks(int32_t block, const void* buf, uint32_t count)
{
    (void)block;
    (void)buf;
    (void)count;
    return -1;
}

static int32_t ramdisk_read_sectors(int32_t sector, void* buf, uint32_t count)
{
    return ramdisk_read(sector, buf, count, A210_SECTOR_SIZE);
}

static int32_t ramdisk_read_sector(int32_t sector, void* buf)
{
    return ramdisk_read_sectors(sector, buf, 1);
}

static int32_t ramdisk_write_sector(int32_t sector, const void* buf)
{
    (void)sector;
    (void)buf;
    return -1;
}

int bsp_sd_init(void)
{
    return sd_init_ex(bsp_bootfs_map, ramdisk_read_sector, ramdisk_read_sectors,
            ramdisk_write_sector, NULL, NULL);
}
