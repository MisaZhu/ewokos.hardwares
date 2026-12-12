#include <bsp/bsp_sd.h>
#include <sd/sd.h>
#include <arch/k3/sd.h>

int bsp_sd_init(void) {
    return sd_init(k3_sd_init, k3_sd_read_sector, k3_sd_write_sector);
}
