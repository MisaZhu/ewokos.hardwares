#include <bsp/bsp_init.h>
#include <machine_conf.h>
#include <string.h>
#include <ewoksys/sys.h>
#include <k3_platform.h>

/* K3 boots the kernel/rootfs from SD, but the bootloader also supplies an
 * initrd image. When present, serve it as the boot rootfs (sdfsd -b) so init
 * can load early daemons from fast memory instead of the slow SD PIO path. */
int bsp_init_has_bootfs(void) {
    sys_info_t info;
    k3_platform_data_t pd;
    if (sys_get_sys_info(&info) != 0)
        return 0;
    memcpy(&pd, info.platform_data, sizeof(pd));
    return (pd.magic == K3_PLATFORM_DATA_MAGIC &&
            pd.initrd_start != 0 && pd.initrd_size != 0) ? 1 : 0;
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

const char* bsp_init_serial_driver(void) {
    return INIT_SERIAL_DRIVER;
}
