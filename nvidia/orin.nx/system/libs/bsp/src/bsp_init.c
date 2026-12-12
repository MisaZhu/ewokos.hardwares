#include <bsp/bsp_init.h>
#include <sysinfo.h>
#include <qcom8gen3_platform.h>

/*
 * Orin Nano boot contract for the shared /sbin/init.
 *
 * The platform data hand-off reuses the qcom8gen3 layout verbatim (see
 * ../include/qcom8gen3_platform.h), including the BOOT_ONLY boot ramdisk
 * that bsp_bootfs.c maps for "sdfsd -b".
 *
 * Orin's C1 (M.2 Key-E) cold-own is still disabled at boot (it raises an
 * EL3 RAS), so the PCIe owner must NOT be forced ahead of the boot
 * profile / USB host scan.
 */

int bsp_init_has_bootfs(void) {
    return 1;
}

uint32_t bsp_init_boot_source(void) {
    sys_info_t info;
    if (sys_get_sys_info(&info) != 0)
        return BSP_BOOT_SOURCE_UNKNOWN;
    uint32_t src = ((const qcom8gen3_platform_data_t*)info.platform_data)->rd.boot_source;
    switch (src) {
    case QCOM8GEN3_BOOT_SOURCE_SD:   return BSP_BOOT_SOURCE_SD;
    case QCOM8GEN3_BOOT_SOURCE_USB:  return BSP_BOOT_SOURCE_USB;
    case QCOM8GEN3_BOOT_SOURCE_NVME: return BSP_BOOT_SOURCE_NVME;
    case QCOM8GEN3_BOOT_SOURCE_NET:  return BSP_BOOT_SOURCE_NET;
    default:                         return BSP_BOOT_SOURCE_UNKNOWN;
    }
}

const char* bsp_init_driver_dir(void) {
    return "orin.nano";
}

int bsp_init_early_pcie_owner(void) {
    return 0;
}

const char* bsp_init_serial_driver(void) {
    return "uartd";
}