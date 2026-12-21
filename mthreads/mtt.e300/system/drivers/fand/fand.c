#include <bsp/bsp_fan.h>
#include <ewoksys/klog.h>
#include <ewoksys/vdevice.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char* fan_cmd(vdevice_t* dev, int from_pid, int argc, char** argv,
        void* p) {
    (void)dev; (void)from_pid; (void)p;
    char buf[160];
    if (argc > 0 && strcmp(argv[0], "speed") == 0 && argc > 1) {
        int pct = atoi(argv[1]);
        if (bsp_fan_set_percent(pct) != 0)
            return strdup("fan: set failed\n");
    }
    int pct = 0, en = 0; uint32_t period = 0, raw = 0;
    if (bsp_fan_status(&pct, &period, &raw, &en) != 0)
        return strdup("fan: unavailable\n");
    snprintf(buf, sizeof(buf),
            "fan=%d%% period=%uns raw_duty=0x%02x(%u/256) enabled=%d\n",
            pct, (unsigned)period, (unsigned)raw, (unsigned)raw, en);
    return strdup(buf);
}

int main(int argc, char** argv) {
    const char* mount = argc > 1 ? argv[1] : "/dev/fan";
    if (bsp_fan_init() != 0) {
        klog("e300 fand: pwm init failed\n");
        return -1;
    }
    int pct = 0, en = 0; uint32_t period = 0, raw = 0;
    (void)bsp_fan_status(&pct, &period, &raw, &en);
    klog("e300 fand: ready speed=%d%% period=%u raw=0x%02x enabled=%d\n",
            pct, (unsigned)period, (unsigned)raw, en);

    vdevice_t dev;
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "e300-fan");
    dev.cmd = fan_cmd;
    device_run(&dev, mount, FS_TYPE_CHAR, 0666, false);
    return 0;
}
