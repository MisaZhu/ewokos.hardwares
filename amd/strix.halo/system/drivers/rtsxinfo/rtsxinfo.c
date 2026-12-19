#include <bsp/bsp_rtsx.h>
#include <stdio.h>
#include <unistd.h>

int main(void) {
    int rc = bsp_rtsx_init();
    printf("rtsxinfo: init rc=%d blocks=%llu blk_size=%u\n", rc,
            (unsigned long long)bsp_rtsx_get_block_count(),
            (unsigned)bsp_rtsx_get_block_size());
    return 0;
}
