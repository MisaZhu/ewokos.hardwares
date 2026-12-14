/* SPDX-License-Identifier: Apache-2.0 */

#include <bsp/bsp_init.h>

int bsp_init_has_bootfs(void)
{
    return 1;
}

uint32_t bsp_init_boot_source(void)
{
    return BSP_BOOT_SOURCE_UNKNOWN;
}

const char* bsp_init_driver_dir(void)
{
    return "a210";
}

int bsp_init_early_pcie_owner(void)
{
    return 0;
}

const char* bsp_init_serial_driver(void)
{
    return "uartd";
}
