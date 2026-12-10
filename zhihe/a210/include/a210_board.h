/* SPDX-License-Identifier: Apache-2.0 */

#ifndef A210_BOARD_H
#define A210_BOARD_H

#include <stdint.h>

#define A210_UART4_BASE 0x08401000UL
#define A210_UART4_SIZE 0x1000U
#define A210_RAMDISK_MAP UINT64_C(0x200000000)
#define A210_BOOTFS_EMBEDDED_MAX (32U * 1024U * 1024U)
#define A210_BOOTFS_INITRD_MAX (896U * 1024U * 1024U)
#define A210_SECTOR_SIZE 512U

/* Passed from the BSP to privileged filesystem clients through platform_data. */
struct a210_ramdisk {
    uint32_t phys;
    uint32_t size;
    uint32_t user_vlenb;
    uint32_t external;
};

#endif
