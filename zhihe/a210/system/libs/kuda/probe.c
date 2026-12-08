// SPDX-License-Identifier: Apache-2.0
#include "toqr.h"
#include <a210_board.h>
#include <ewoksys/sys.h>
#include <string.h>

int toqr_rvv_available(void)
{
    sys_info_t info;
    struct a210_ramdisk boot;
    if (sys_get_sys_info(&info) != 0 || strcmp(info.machine, "zhihe-a210") != 0)
        return 0;
    memcpy(&boot, info.platform_data, sizeof(boot));
    return boot.user_vlenb != 0;
}
