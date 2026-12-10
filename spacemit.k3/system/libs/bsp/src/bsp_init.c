#include <bsp/bsp_init.h>
#include <machine_conf.h>

/* K3 has no firmware boot initramfs: bsp_bootfs.c is a stub, so the shared
 * init takes the direct-SD path and sdfsd serves the persistent rootfs. */
int bsp_init_has_bootfs(void) {
    return 0;
}

uint32_t bsp_init_boot_source(void) {
    return BSP_BOOT_SOURCE_SD;
}

const char* bsp_init_driver_dir(void) {
    return INIT_DRIVER_DIR;
}

int bsp_init_early_pcie_owner(void) {
    return INIT_EARLY_PCIE_OWNER;
}
