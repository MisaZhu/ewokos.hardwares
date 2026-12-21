#include <bsp/bsp_init.h>
#include <stddef.h>
#include <sysinfo.h>
#include <mtt_e300_platform.h>

/*
 * MTT E300 boot contract for the shared /sbin/init.
 *
 * U-Boot `booti` hands over a BOOT_ONLY ext3 initramfs; init mounts it via
 * "sdfsd -b" and, while rootfs policy is self, keeps it as the root.  A
 * persistent storage root (eMMC / NVMe) is the next bring-up phase.
 */

int bsp_init_has_bootfs(void) {
    return 1;
}

uint32_t bsp_init_boot_source(void) {
    sys_info_t info;
    if (sys_get_sys_info(&info) != 0)
        return BSP_BOOT_SOURCE_UNKNOWN;
    const mtt_e300_platform_data_t* pd =
            (const mtt_e300_platform_data_t*)info.platform_data;
    if (pd == NULL)
        return BSP_BOOT_SOURCE_UNKNOWN;
    switch (pd->rd.boot_source) {
    case MTT_E300_BOOT_SOURCE_NET: return BSP_BOOT_SOURCE_NET;
    default:                       return BSP_BOOT_SOURCE_UNKNOWN;
    }
}

const char* bsp_init_driver_dir(void) {
    return "e300";
}

int bsp_init_early_pcie_owner(void) {
    return 0;
}

const char* bsp_init_serial_driver(void) {
    return "uartd";
}
