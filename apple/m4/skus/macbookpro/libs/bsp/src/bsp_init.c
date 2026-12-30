#include <bsp/bsp_init.h>
#include <sysinfo.h>
#include <apple_m4_platform.h>

/*
 * Apple M4 boot contract for the shared /sbin/init.
 *
 * The EFI loader hands over a BOOT_ONLY ext3 initramfs; init mounts it via
 * "sdfsd -b" and, while rootfs policy is self, keeps it as the root.
 */

int bsp_init_has_bootfs(void) {
    return 1;
}

uint32_t bsp_init_boot_source(void) {
    return BSP_BOOT_SOURCE_UNKNOWN;
}

const char* bsp_init_driver_dir(void) {
    return "macbookpro.m4";
}

int bsp_init_early_pcie_owner(void) {
    return 0;
}

const char* bsp_init_serial_driver(void) {
    return "ttyd";
}
