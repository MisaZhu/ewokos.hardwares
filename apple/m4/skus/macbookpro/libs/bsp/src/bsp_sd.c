#include <bsp/bsp_sd.h>
#include <bsp/bsp_sdhci.h>

/* Persistent rootfs is NVMe; the on-board SDXC reader (GL9755) is an
 * optional second block device for sdfsd/fat32fsd when no NVMe flag is used. */
int bsp_sd_init(void) {
    return bsp_sdhci_init();
}

int bsp_sd_init_physical(void) {
    return bsp_sdhci_init();
}
