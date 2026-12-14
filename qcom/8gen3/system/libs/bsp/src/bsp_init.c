#include <bsp/bsp_init.h>
#include <sysinfo.h>
#include <qcom8gen3_platform.h>

/*
 * QCOM8GEN3 boot contract for the shared /sbin/init.
 *
 * The firmware hands over a BOOT_ONLY boot initramfs (see bsp_bootfs.c),
 * so init mounts it through "sdfsd -b" and selects the persistent rootfs
 * afterwards; the firmware-reported boot source drives the device order.
 *
 * WCN6855 exposes WLAN on PCIe and Bluetooth on USB.  The PCIe owner
 * cold-cycles the shared module (E-key rail, PERST, root-complex reset)
 * during bring-up, and that power-cycle churns the USB bus (the BT
 * function drops and re-enumerates).  When the rootfs itself lives on
 * USB the early usbhostd is already scanning the live bus, so the churn
 * lands on the rootfs device's transfers and transient read failures
 * leak into the boot.  The PCIe owner must therefore run before the USB
 * host's first root-hub scan for every rootfs source.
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
    return "8gen3";
}

int bsp_init_early_pcie_owner(void) {
    return 1;
}

const char* bsp_init_serial_driver(void) {
    return "uartd";
}