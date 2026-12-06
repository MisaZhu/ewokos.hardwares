/*
 * powerd.c - minimal system power daemon for the QCOM8GEN3 boards.
 *
 * Owns /dev/power0 with the shared 3-byte battery protocol (byte0 =
 * present, byte1 = charging, byte2 = capacity percent) consumed by
 * statusbar's PowerInfo widget.  This base daemon has no battery source
 * and always reports [0,0,0], which hides the widget; board variants
 * that do have battery hardware run their own richer daemon instead
 * (e.g. /drivers/robokala/powerd on the TW220).
 *
 * The only actions are root-gated PSCI requests through the kernel
 * SYS_PLATFORM_CTL door (QCOM8GEN3_NPU_SYS_OFF / _SYS_RESET in
 * qcom8gen3_npu.h), so on every variant:
 *   devcmd /dev/power0 shutdown   -> PSCI SYSTEM_OFF
 *   devcmd /dev/power0 reboot     -> PSCI SYSTEM_RESET
 *
 * There is no loop_step: the daemon is purely IPC-driven and never
 * polls, so it adds no idle wakeups and keeps out of the secondary
 * cores' PSCI power-down path.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>

#include <qcom8gen3_npu.h>

static int power_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)offset;
    (void)p;

    /* No battery source in the base daemon: present=0 hides the widget.
     * Never write past the caller's buffer on a short read. */
    uint8_t data[3] = {0, 0, 0};
    int n = size < 3 ? size : 3;
    memcpy(buf, data, (size_t)n);
    return n;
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
        "  status    show daemon state\n"
        "  reboot    request PSCI SYSTEM_RESET (root only)\n"
        "  shutdown  request PSCI SYSTEM_OFF (root only)\n");
}

static char* power_status(void) {
    return dup_text("powerd: minimal (no battery source, battery=[0,0,0]); "
            "cmds: help status reboot shutdown\n");
}

static char* power_reboot(void) {
    /* Flush anything dirty before the reset; a functioning PSCI path
     * never returns. */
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
    /* System identity boundary is uid <= 1 (root + sys): with /etc/cap.json
     * installed the boot scripts and operator shells run as sys, and the
     * kernel still CAP_ROOT-gates SYS_PLATFORM_CTL itself. */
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
    /* The kernel also CAP_ROOT-gates SYS_PLATFORM_CTL; this check just
     * turns the silent -1 into a readable reply for non-root callers. */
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

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/power0";

    slog("qcom8gen3 powerd: minimal daemon on %s (reboot/shutdown)\n",
            mnt_point);

    vdevice_t dev;
    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.cmd = power_dev_cmd;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}