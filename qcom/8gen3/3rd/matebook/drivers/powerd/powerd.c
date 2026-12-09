/* SPDX-License-Identifier: GPL-2.0-only */
/* powerd - gaokun3 /dev/power0 daemon (Huawei MateBook E Go): the base
 * 8gen3 powerd's 3-byte battery protocol and reboot/shutdown commands, with
 * the battery read from the Huawei EC. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>

#include <qcom8gen3_npu.h>

#include "gaokun_power.h"

#define POWER_POLL_US 2000000U
#define POWER_REPORT_BYTES 384U

static int power_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)offset;
    (void)p;

    /* Cache only: a read never starts an EC transfer. */
    if (buf == NULL || size <= 0)
        return 0;
    return (int)gaokun_power_battery_bytes(buf, (unsigned)size);
}

static char* dup_text(const char* text) {
    char* ret = (char*)malloc(strlen(text) + 1);
    if (ret != NULL)
        strcpy(ret, text);
    return ret;
}

static char* power_help(void) {
    return dup_text(
        "usage: devcmd /dev/power0 <cmd>\n"
        "  help      show this help\n"
        "  status    show the battery sample and the EC state (no I2C)\n"
        "  reboot    request PSCI SYSTEM_RESET (root only)\n"
        "  shutdown  request PSCI SYSTEM_OFF (root only)\n");
}

/* Cached sample only; a status query never reaches the EC. */
static char* power_status(void) {
    char buf[POWER_REPORT_BYTES];

    gaokun_power_report(buf, sizeof(buf));
    return dup_text(buf);
}

static char* power_reboot(void) {
    /* Flush before the reset; a working PSCI path never returns. */
    sync();
    uint64_t ret = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_SYS_RESET, 0, 0);
    char buf[64];
    snprintf(buf, sizeof(buf), "reboot returned %llu\n",
            (unsigned long long)ret);
    return dup_text(buf);
}

static char* power_shutdown(void) {
    sync();
    uint64_t ret = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_SYS_OFF, 0, 0);
    char buf[64];
    snprintf(buf, sizeof(buf), "shutdown returned %llu\n",
            (unsigned long long)ret);
    return dup_text(buf);
}

static bool power_caller_is_system(int from_pid) {
    procinfo_t pinfo;
    if (proc_info(from_pid, &pinfo) != 0)
        return false;
    /* Root and sys only, as in the base daemon. */
    return pinfo.uid <= 1;
}

static char* power_dev_cmd(vdevice_t* dev, int from_pid, int argc,
        char** argv, void* p) {
    (void)dev;
    (void)p;

    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (strcmp(argv[0], "help") == 0)
        return power_help();
    if (strcmp(argv[0], "status") == 0)
        return power_status();
    if (strcmp(argv[0], "reboot") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("reboot: permission denied\n");
        return power_reboot();
    }
    if (strcmp(argv[0], "shutdown") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("shutdown: permission denied\n");
        return power_shutdown();
    }
    return NULL;
}

/* The only place the EC is touched; the first step samples right after the
 * mount. */
static int power_step(vdevice_t* dev, void* p) {
    (void)dev;
    (void)p;

    gaokun_power_poll();
    usleep(POWER_POLL_US);
    return 0;
}

/* --sample [seconds]: print every sample, no device node. Stop a running
 * powerd first. */
static int sample_mode(int n, char** argv) {
    uint32_t secs = 10;
    uint64_t end;

    if (n > 0) {
        int v = atoi(argv[0]);
        if (v <= 0 || v > 3600) {
            fprintf(stderr, "usage: powerd --sample [seconds (1..3600)]\n");
            return -1;
        }
        secs = (uint32_t)v;
    }
    setbuf(stdout, NULL);
    printf("powerd: sampling the EC (0x38, I2C15) every 2 s for %u s\n",
            (unsigned)secs);
    end = kernel_tic_ms(0) + (uint64_t)secs * 1000U;
    for (;;) {
        char buf[POWER_REPORT_BYTES];

        gaokun_power_poll();
        gaokun_power_report(buf, sizeof(buf));
        printf("[%llu ms] %s", (unsigned long long)kernel_tic_ms(0), buf);
        if (kernel_tic_ms(0) >= end)
            break;
        usleep(POWER_POLL_US);
    }
    return 0;
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/power0";
    vdevice_t dev;

    if (argc > 1 && strcmp(argv[1], "--sample") == 0)
        return sample_mode(argc - 2, &argv[2]);
    if (argc > 2 || (argc == 2 && argv[1][0] != '/')) {
        fprintf(stderr, "usage: powerd [/dev/power0] | --sample [seconds]\n");
        return -1;
    }
    slog("matebook-powerd: Huawei EC battery + reboot/shutdown on %s (poll 2s)\n",
            mnt_point);
    /* Mount before touching the pads: ipcserv waits for the service, and a
     * hang here would stall init.rd. */
    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.loop_step = power_step;
    dev.cmd = power_dev_cmd;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}
