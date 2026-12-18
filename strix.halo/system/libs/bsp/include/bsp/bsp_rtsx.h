#ifndef BSP_RTSX_H
#define BSP_RTSX_H

#include <stdint.h>

/* Realtek RTS525A/RTS5249-family PCIe SD card reader (rtsx_pci) backend for
 * the generic sd block layer. The Strix Halo on-board reader is RTS525A
 * (10ec:525a), which is NOT SDHCI; bsp_sdhci.c covers QEMU/standard SDHCI.
 * Polled, untested on hardware (no QEMU rtsx model). */
int bsp_rtsx_init(void);
uint64_t bsp_rtsx_get_block_count(void);
uint32_t bsp_rtsx_get_block_size(void);

#endif