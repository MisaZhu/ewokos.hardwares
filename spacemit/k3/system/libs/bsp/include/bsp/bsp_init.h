#ifndef BSP_INIT_H
#define BSP_INIT_H

#include <stdint.h>

/* Generic boot-source classes for the shared init's rootfs ordering. */
#define BSP_BOOT_SOURCE_UNKNOWN 0u
#define BSP_BOOT_SOURCE_SD      1u
#define BSP_BOOT_SOURCE_USB     2u
#define BSP_BOOT_SOURCE_NVME    3u
#define BSP_BOOT_SOURCE_NET     4u

int bsp_init_has_bootfs(void);
uint32_t bsp_init_boot_source(void);
const char* bsp_init_driver_dir(void);
int bsp_init_early_pcie_owner(void);
const char* bsp_init_serial_driver(void);

#endif
