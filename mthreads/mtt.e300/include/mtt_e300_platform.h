/*
 * mtt_e300_platform.h - shared MTT E300 / M1000 hardware baseline for the
 * EwokOS kernel BSP and user-space drivers.
 *
 * Values were extracted from the M1000 BSP device tree
 * (arch/arm64/boot/dts/m1000/m1000-aimodule.dts / m1000-aimodule.dtb) and the
 * U-Boot environment embedded in the stock firmware image (signed-...wic).
 */
#ifndef MTT_E300_PLATFORM_H
#define MTT_E300_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* DRAM: memory@802000000 reg = <0x08 0x02000000 0x03 0xfe000000>
 * (0x802000000..0xC00000000 on the 16GB module). */
#define MTT_E300_RAM_BASE             0x802000000ULL
#define MTT_E300_RAM_SIZE_DEFAULT     0x3fe000000ULL

/* U-Boot env: kerneladdr=0x810200000 dtbaddr=0x810100000
 *             initrdaddr=0x818200000 (saved env on AIMODULE) tmpaddr=0x880000000 */
#define MTT_E300_KERNEL_PHYS          0x810200000ULL
#define MTT_E300_DTB_PHYS             0x810100000ULL
#define MTT_E300_INITRD_PHYS          0x812200000ULL

/* Boot-staged FDT copy: 256KB slot in the spare MB below U-Boot's dtbaddr,
 * covered by the kernel early identity window and the high-half alias. */
#define MTT_E300_FDT_STAGE_PHYS       0x810040000ULL

/* Low MMIO window: CRG 0x2c0000, UART7 0x47000, M1000 UART0 0x717000,
 * GICv3 0x1800000..0x1a40000, PWM 0x700000/0x701000, SD/eMMC 0x738000,
 * GEM 0x734000/0x736000. */
#define MTT_E300_MMIO_PHYS            0x0ULL
#define MTT_E300_MMIO_SIZE            (64ULL * 1024 * 1024)

/* GICv3: intc@1800000 reg = <0x0 0x1800000 0x0 0x10000
 *                            0x0 0x18c0000 0x0 0x180000> */
#define MTT_E300_GICD_PHYS            0x1800000ULL
#define MTT_E300_GICR_PHYS            0x18c0000ULL
#define MTT_E300_GICR_STRIDE          0x20000ULL

/* Debug console: serial@47000 (ns16550a, reg-shift 2, 100MHz, SPI 280).
 * This is U-Boot's default debug UART and Linux ttyS0. */
#define MTT_E300_UART7_PHYS           0x47000ULL
#define MTT_E300_UART7_IRQ            312

/* M1000 UART0 (ttyMT0): serial_mth@717000, GIC SPI 263. */
#define MTT_E300_UARTM0_PHYS          0x717000ULL
#define MTT_E300_UARTM0_IRQ           295

#define MTT_E300_CRG_PHYS             0x2c0000ULL
#define MTT_E300_PWM0_PHYS            0x700000ULL
#define MTT_E300_PWM1_PHYS            0x701000ULL

#define MTT_E300_CORES                12
#define MTT_E300_PAGE_SIZE            16384

typedef struct {
    uint64_t phy_base;
    uint32_t width;
    uint32_t height;
    uint32_t pitch;
    uint32_t bpp;
    uint32_t format;
    uint32_t _pad;
} mtt_e300_fb_info_t;

typedef struct {
    uint32_t size;
    uint32_t flags;
    uint64_t phy_base;
    uint32_t boot_source;
    uint32_t _pad;
} mtt_e300_rd_info_t;

#define MTT_E300_RD_FLAG_BOOT_ONLY    (1u << 0)
#define MTT_E300_BOOT_SOURCE_UNKNOWN  0u
#define MTT_E300_BOOT_SOURCE_NET      4u

typedef struct {
    mtt_e300_fb_info_t fb;
    mtt_e300_rd_info_t rd;
} mtt_e300_platform_data_t;

#ifdef __cplusplus
}
#endif

#endif
