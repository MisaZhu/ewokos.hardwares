#ifndef MTT_E300_BSP_EMMC_H
#define MTT_E300_BSP_EMMC_H

#include <stdint.h>

/* M1000 eMMC (mmc0 @ 0x738000): Cadence SD4HC, SDHCI regs at +0x200.
 * Single-block PIO backend used by libsd / sdfsd. */
int32_t e300_emmc_init(void);
int32_t e300_emmc_read_sector(int32_t sector, void* buf);
int32_t e300_emmc_read_sectors(int32_t sector, void* buf, uint32_t count);
int32_t e300_emmc_write_sector(int32_t sector, const void* buf);
uint64_t e300_emmc_sector_count(void);
int32_t e300_emmc_last_stage(void);
int32_t e300_emmc_bus_width(void);
int32_t e300_emmc_high_speed(void);
int32_t e300_emmc_adma(void);
uint32_t e300_emmc_last_int(void);
uint32_t e300_emmc_last_err(void);

#endif
