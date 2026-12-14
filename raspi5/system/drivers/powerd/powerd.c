/*
 * powerd.c - minimal system power daemon for the Raspberry Pi 5 (BCM2712).
 *
 * Structure mirrors the 8gen3 base powerd: owns /dev/power0 with the
 * shared 3-byte battery protocol (byte0 = present, byte1 = charging,
 * byte2 = capacity percent) consumed by statusbar's PowerInfo widget.
 * This daemon has no battery source and always reports [0,0,0], which
 * hides the widget; board variants with battery hardware run their own
 * richer daemon instead (e.g. /drivers/clockwork/uconsole/powerd).
 *
 * Instead of the 8gen3 PSCI door, the actions here drive the BCM2712
 * SoC PM/watchdog block at physical 0x10_7D200000 (dtb node
 * soc@107c000000/watchdog@7d200000, compatible "brcm,bcm2712-pm"),
 * the same proven sequence as /bin/reboot and the uConsole powerd:
 *   devcmd /dev/power0 reboot    -> PM_RSTS partition 0  + full reset
 *   devcmd /dev/power0 shutdown  -> PM_RSTS partition 63 + full reset
 * Partition 0 makes the VPU firmware restart; partition 63 makes it
 * halt, and with POWER_OFF_ON_HALT=1 in the EEPROM the firmware then
 * cuts power (on boards without that EEPROM setting shutdown halts).
 *
 * There is no loop_step: the daemon is purely IPC-driven and never
 * polls, so it adds no idle wakeups.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <sysinfo.h>
#include <ewoksys/klog.h>
#include <ewoksys/mmio.h>
#include <ewoksys/proc.h>
#include <ewoksys/sys.h>
#include <ewoksys/vdevice.h>

/*
 * The PM block lives inside the main 64MB MMIO window (0x10_7C000000)
 * that mmio_map() already provides, so no extra mapping is needed --
 * PI5_PM_OFF is just the block's offset inside that window.
 */
#define PI5_PM_OFF               0x1200000  /* 0x107D200000 - 0x107C000000 */
#define PM_RSTC                  0x1c
#define PM_RSTS                  0x20
#define PM_WDOG                  0x24
#define PM_PASSWORD              0x5a000000
#define PM_RSTC_WRCFG_CLR        0xffffffcf
#define PM_RSTC_WRCFG_FULL_RESET 0x20
#define PM_RSTS_PARTITION_CLR    0xfffffaaa
#define PM_RSTS_PARTITION_BOOT   0x000      /* partition 0  = normal reboot */
#define PM_RSTS_PARTITION_HALT   0x555      /* partition 63 = halt/power-off */

/* Virtual base of the PM block; 0 when the MMIO window is unavailable. */
static ewokos_addr_t _pm_base = 0;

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
        "  reboot    PM watchdog full reset, boot partition 0 (root only)\n"
        "  shutdown  PM watchdog full reset, halt partition 63 (root only)\n");
}

static char* power_status(void) {
    return dup_text("powerd: minimal (no battery source, battery=[0,0,0]); "
            "cmds: help status reboot shutdown\n");
}

/*
 * Select the firmware boot partition, arm the watchdog (~150us) and
 * trigger a full SoC reset.  The reset fires asynchronously, so build
 * the devcmd reply BEFORE writing PM_RSTC: once it lands there is no
 * guarantee any userspace code runs again.
 */
static void power_pm_reset(uint32_t partition) {
    volatile uint32_t* rstc = (volatile uint32_t*)(_pm_base + PM_RSTC);
    volatile uint32_t* rsts = (volatile uint32_t*)(_pm_base + PM_RSTS);
    volatile uint32_t* wdog = (volatile uint32_t*)(_pm_base + PM_WDOG);

    uint32_t val = *rsts;
    val &= PM_RSTS_PARTITION_CLR;
    val |= PM_PASSWORD | partition;
    *rsts = val;

    *wdog = PM_PASSWORD | 10;

    val = *rstc;
    val &= PM_RSTC_WRCFG_CLR;
    val |= PM_PASSWORD | PM_RSTC_WRCFG_FULL_RESET;
    *rstc = val;
}

/*
 * NOTE: no sync() here.  EwokOS sync() only walks the CALLER's own open
 * fds and ipc-calls FS_CMD_FLUSH on each owner; a vdevice daemon's fds
 * are IPC pipes whose owner (piped) never answers that command, so
 * sync() blocks the handler forever and the reset never fires (verified
 * on-device).  /bin/reboot, the proven raspi5 reset path, likewise does
 * no flush: dirty-data durability follows the platform's normal reboot
 * semantics.
 */
static char* power_reboot(void) {
    if (_pm_base == 0)
        return dup_text("reboot: MMIO window unavailable\n");
    char* ret = dup_text("rebooting...\n");
    power_pm_reset(PM_RSTS_PARTITION_BOOT);
    return ret;
}

static char* power_shutdown(void) {
    if (_pm_base == 0)
        return dup_text("shutdown: MMIO window unavailable\n");
    char* ret = dup_text("shutting down...\n");
    power_pm_reset(PM_RSTS_PARTITION_HALT);
    return ret;
}

static bool power_caller_is_system(int from_pid) {
    procinfo_t pinfo;
    if (proc_info(from_pid, &pinfo) != 0)
        return false;
    /* System identity boundary is uid <= 1 (root + sys), same as the
     * 8gen3 base daemon. */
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

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/power0";

    _mmio_base = mmio_map();
    sys_info_t sysinfo;
    sys_get_sys_info(&sysinfo);

    /* The PM block must sit inside the mapped MMIO window; refuse to
     * act rather than write through an unmapped offset and take a fault. */
    ewokos_addr_t pm_phy = sysinfo.mmio.phy_base + (ewokos_addr_t)PI5_PM_OFF;
    if (_mmio_base != 0 &&
            pm_phy >= sysinfo.mmio.phy_base &&
            pm_phy + 0x100 <= sysinfo.mmio.phy_base + sysinfo.mmio.size) {
        _pm_base = _mmio_base + PI5_PM_OFF;
    }
    else {
        slog("raspi5 powerd: PM block 0x%016llX outside MMIO window "
                "[0x%016llX - 0x%016llX], reboot/shutdown disabled\n",
                (unsigned long long)pm_phy,
                (unsigned long long)sysinfo.mmio.phy_base,
                (unsigned long long)(sysinfo.mmio.phy_base + sysinfo.mmio.size));
    }

    slog("raspi5 powerd: minimal daemon on %s (reboot/shutdown)\n",
            mnt_point);

    vdevice_t dev;
    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.cmd = power_dev_cmd;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}