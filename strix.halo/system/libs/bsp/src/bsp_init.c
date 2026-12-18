/* bsp_init.c: Strix Halo boot contract for the shared /sbin/init.
 *
 * Boots through a bootstrap initramfs handed over as platform_data.rd:
 * init mounts it with "sdfsd -b /", selects the persistent NVMe rootfs
 * ("sdfsd -n /") and switchroots to it.  Without an initrd (direct disk
 * boot), init keeps the legacy direct-root path.
 */
#include <bsp/bsp_init.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <x86_platform.h>

int bsp_init_has_bootfs(void) {
    sys_info_t info;
    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info);
    const x86_platform_data_t* pd = x86_platform_data_of(info);
    return (pd != NULL && pd->rd.phy_base != 0 && pd->rd.size != 0) ? 1 : 0;
}

uint32_t bsp_init_boot_source(void) {
    return BSP_BOOT_SOURCE_UNKNOWN;
}

const char* bsp_init_driver_dir(void) {
    return "strix.halo";
}

int bsp_init_early_pcie_owner(void) {
    return 0;
}

const char* bsp_init_serial_driver(void) {
    return "ttyd";
}
