#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/vdevice.h>

/*
 * reboot - ask the power daemon to reset the board.
 *
 * The BCM2712 PM/watchdog register sequence lives in exactly one place,
 * /drivers/raspi5/powerd (devcmd /dev/power0 reboot); this tool is a thin
 * client of /dev/power0 so shell/ssh reboots go through the same
 * uid-gated path as every other power action.
 */
int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;
    setbuf(stdout, NULL);

    char* ret = dev_cmd("/dev/power0", "reboot");
    if(ret == NULL) {
        printf("reboot: no reply from /dev/power0 (powerd not running?)\n");
        return -1;
    }
    printf("%s", ret);

    /* Only spin when the daemon actually armed the watchdog; on
     * "permission denied" / "MMIO window unavailable" return instead. */
    int fired = (strncmp(ret, "rebooting", 9) == 0);
    free(ret);
    if(!fired)
        return -1;

    /* The reset fires ~150us after powerd's PM_RSTC write; the reply may
     * or may not outrun it. Spin until the board drops. */
    for(;;)
        ;

    return 0;
}