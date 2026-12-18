// SPDX-License-Identifier: Apache-2.0
#include "toqr.h"
#include <a210_board.h>
#include <ewoksys/sys.h>
#include <string.h>

static int read_boot_data(struct a210_ramdisk *boot, uint32_t *cores)
{
    sys_info_t info;
    if (sys_get_sys_info(&info) != 0 || strcmp(info.machine, "zhihe-a210") != 0)
        return 0;
    memcpy(boot, info.platform_data, sizeof(*boot));
    if (cores)
        *cores = info.cores;
    return 1;
}

int toqr_rvv_available(void)
{
    struct a210_ramdisk boot;
    return read_boot_data(&boot, NULL) && boot.user_vlenb != 0;
}

int torq_current_hart(unsigned long *hart)
{
    struct a210_ramdisk boot;
    uint32_t cores;
    /* The boot hart runs every task only on the single-hart BSP. */
    if (!hart || !read_boot_data(&boot, &cores) || cores != 1 || !boot.hart_valid)
        return 0;
    *hart = boot.hart_id;
    return 1;
}
