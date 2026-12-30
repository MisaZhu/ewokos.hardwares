#include <bsp/bsp_sd.h>

/* No SD backend on Apple M4: root fs is the loader ramdisk (bsp_bootfs). */
int bsp_sd_init(void) {
    return -1;
}

int bsp_sd_init_physical(void) {
    return -1;
}
