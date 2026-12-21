#include <bsp/bsp_sd.h>
#include <bsp/e300_emmc.h>
#include <sd/sd.h>

/* Rootfs SD backend: M1000 eMMC (mmc0, Cadence SD4HC). */
int bsp_sd_init(void) {
    return sd_init_ex(e300_emmc_init, e300_emmc_read_sector,
            e300_emmc_read_sectors, e300_emmc_write_sector,
            NULL, NULL) == 0 ? 0 : -1;
}

int bsp_sd_init_physical(void) {
    return e300_emmc_init();
}
