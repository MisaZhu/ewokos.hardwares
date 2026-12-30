/*
 * Minimal /dev/power0 daemon for the Apple M4 Mac mini.
 *
 * Interface matches the shared EwokOS powerd contract:
 *   read() -> 3 zero bytes (no battery source, hides power widget)
 *   devcmd /dev/power0 reboot   -> Apple SoC watchdog WD1 full-SoC reset
 *   devcmd /dev/power0 shutdown -> SMC MBSE + SPMI PMU clean power-off
 *
 * The reboot path uses the same WD1 programming as the Linux apple_wdt
 * driver: CUR=0, BITE=0, CTRL=RESET_EN, wait for reset.
 *
 * The boot chain (m1n1/U-Boot) arms WD1 with a 60s reset window before
 * EwokOS starts (measured: CTRL=RESET_EN, BITE=24MHz*60). powerd must keep
 * it suppressed: ping once at startup and every second afterwards. If
 * EwokOS ever wedges, the SoC resets into the default boot path.
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <apple_m4_platform.h>
#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>
#include <sysinfo.h>
#include "smc.h"

/* Hooks expected by the reused displayd RTKit/SMC sources. */
void m4_logf(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0)
        klog("%s", buf);
}

#define POWER_WDT_VA  0x55000000ULL
#define WDT_CUR       0x10u
#define WDT_BITE      0x14u
#define WDT_CTRL      0x1cu

static int power_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)info;
    (void)offset; (void)p;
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
        "  sensors   read SMC temp/fan/power keys (read-only)\n"
        "  reboot    reset SoC via Apple WD1 (root/sys only)\n"
        "  shutdown  power off via Apple SMC MBSE (root/sys only)\n");
}

static char* power_status(void) {
    return dup_text("powerd: apple-m4 (no battery, wd1 ping/reboot, smc shutdown); "
            "cmds: help status sensors reboot shutdown\n");
}

static bool power_caller_is_system(int from_pid) {
    procinfo_t pinfo;
    if (proc_info(from_pid, &pinfo) != 0)
        return false;
    return pinfo.uid <= 1;
}

/* Apple PMU (nub-spmi0, USID 0xe) boot bookkeeping for clean shutdown. */
#define PMU_SPMI_PHYS   0x388714000ULL
#define PMU_SPMI_VA     0x55100000ULL
#define PMU_SPMI_SIZE   0x4000u
#define PMU_USID        0x0eu
#define PMU_BOOT_STAGE  0xf801u
#define PMU_SHUTDOWN_FLAG 0xf80fu

static volatile uint32_t* _spmi_regs;

static void power_spmi_put32(uint32_t off, uint32_t val) {
    _spmi_regs[off >> 2] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t power_spmi_get32(uint32_t off) {
    uint32_t v = _spmi_regs[off >> 2];
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

/* SPMI gen1 (nub-spmi0 gen=3):
 *   STATUS 0x00: rx_empty bit24, rx_count 23:16, tx_empty bit8, tx_count 7:0
 *   CMD    0x04: extra 31:16, active bit15, slave 14:8, opcode 7:0
 *   REPLY  0x08: parity 31:16, ack bit15, slave 14:8, opcode 7:0 */
#define SPMI_STATUS_RX_EMPTY (1u << 24)
#define SPMI_STATUS_TX_EMPTY (1u << 8)
#define SPMI_REPLY_ACK       (1u << 15)

static int power_spmi_wait_rx(void) {
    for (int i = 0; i < 500; i++) {
        if ((power_spmi_get32(0) & SPMI_STATUS_RX_EMPTY) == 0)
            return 0;
        usleep(100);
    }
    return -1;
}

static int power_spmi_drain_rx(void) {
    if (_spmi_regs == NULL)
        return -1;
    for (int i = 0; i < 500; i++) {
        if (power_spmi_get32(0) & SPMI_STATUS_RX_EMPTY)
            return 0;
        (void)power_spmi_get32(0x8);
        usleep(100);
    }
    return -1;
}

static int power_spmi_wait_tx_empty(void) {
    for (int i = 0; i < 500; i++) {
        if (power_spmi_get32(0) & SPMI_STATUS_TX_EMPTY)
            return 0;
        usleep(100);
    }
    return -1;
}

static uint32_t power_spmi_cmd(uint8_t opc, uint16_t extra) {
    return (uint32_t)opc | ((uint32_t)PMU_USID << 8) |
            ((uint32_t)extra << 16) | (1u << 15);
}

static int power_spmi_check_reply(uint8_t opc, bool need_ack) {
    if (power_spmi_wait_rx() != 0)
        return -1;
    uint32_t reply = power_spmi_get32(0x8);
    if ((reply & 0xffu) != opc ||
            ((reply >> 8) & 0x7fu) != PMU_USID)
        return -1;
    uint32_t frame = (reply >> 16) & 0xffffu;
    if (need_ack) {
        if (!(reply & SPMI_REPLY_ACK) || frame != 0u)
            return -1;
    } else if (frame != 1u) {
        return -1;
    }
    return 0;
}

static int power_spmi_write8(uint16_t addr, uint8_t val) {
    if (power_spmi_drain_rx() != 0 || power_spmi_wait_tx_empty() != 0)
        return -1;
    power_spmi_put32(0x4, power_spmi_cmd(0x30u /* EXT_WRITEL */, addr));
    power_spmi_put32(0x4, (uint32_t)val);
    return power_spmi_check_reply(0x30u, true);
}

static int power_spmi_read8(uint16_t addr, uint8_t* val) {
    if (power_spmi_drain_rx() != 0 || power_spmi_wait_tx_empty() != 0)
        return -1;
    power_spmi_put32(0x4, power_spmi_cmd(0x38u /* EXT_READL */, addr));
    if (power_spmi_check_reply(0x38u, false) != 0)
        return -1;
    if (power_spmi_wait_rx() != 0)
        return -1;
    *val = (uint8_t)(power_spmi_get32(0x8) & 0xffu);
    return 0;
}

static int power_pmu_map(void) {
    if (_spmi_regs != NULL)
        return 0;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)PMU_SPMI_VA,
            (ewokos_addr_t)PMU_SPMI_PHYS,
            (ewokos_addr_t)PMU_SPMI_SIZE);
    if (r != (ewokos_addr_t)PMU_SPMI_VA)
        return -1;
    _spmi_regs = (volatile uint32_t*)(uintptr_t)PMU_SPMI_VA;
    return 0;
}

enum { SMC_UNIT_RAW, SMC_UNIT_TEMP, SMC_UNIT_RPM, SMC_UNIT_WATT,
        SMC_UNIT_VOLT, SMC_UNIT_AMP };
static const struct {
    uint32_t key;
    const char* name;
    int unit;
} _smc_sensor_keys[] = {
    { 0x54483078u, "TH0x", SMC_UNIT_TEMP }, /* NAND Flash Temperature */
    { 0x54573050u, "TW0P", SMC_UNIT_TEMP }, /* WiFi/BT Module Temp */
    { 0x46304163u, "F0Ac", SMC_UNIT_RPM },  /* fan actual */
    { 0x46304d6eu, "F0Mn", SMC_UNIT_RPM },  /* fan minimum */
    { 0x46304d78u, "F0Mx", SMC_UNIT_RPM },  /* fan maximum */
    { 0x46305467u, "F0Tg", SMC_UNIT_RPM },  /* fan target */
    { 0x50535452u, "PSTR", SMC_UNIT_WATT }, /* total system power */
    { 0x50445452u, "PDTR", SMC_UNIT_WATT }, /* AC input power */
    { 0x56443052u, "VD0R", SMC_UNIT_VOLT }, /* AC input voltage */
    { 0x49443052u, "ID0R", SMC_UNIT_AMP },  /* AC input current */
};

static int smc_round(float v) {
    return (int)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static void power_smc_format_value(int unit, uint32_t raw, char* out,
        size_t n) {
    union { uint32_t u; float f; } conv;
    conv.u = raw;
    switch (unit) {
    case SMC_UNIT_TEMP: {
        int c = smc_round(conv.f * 100.0f);
        snprintf(out, n, "%d.%02d C", c / 100, abs(c % 100));
        break;
    }
    case SMC_UNIT_RPM:
        snprintf(out, n, "%d rpm", smc_round(conv.f));
        break;
    case SMC_UNIT_WATT:
        snprintf(out, n, "%d mW", smc_round(conv.f * 1000.0f));
        break;
    case SMC_UNIT_VOLT:
        snprintf(out, n, "%d mV", smc_round(conv.f * 1000.0f));
        break;
    case SMC_UNIT_AMP:
        snprintf(out, n, "%d mA", smc_round(conv.f * 1000.0f));
        break;
    default:
        snprintf(out, n, "0x%08x", raw);
        break;
    }
}

static smc_dev_t* _smc_handle;

static smc_dev_t* power_smc_get(void) {
    if (_smc_handle == NULL)
        _smc_handle = smc_init();
    return _smc_handle;
}

static char* power_smc_sensors(void) {
    char buf[768];
    int off = snprintf(buf, sizeof(buf), "powerd SMC sensors:\n");
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL)
        return dup_text("sensors: SMC init failed\n");
    for (unsigned i = 0; i < sizeof(_smc_sensor_keys) /
            sizeof(_smc_sensor_keys[0]); i++) {
        uint32_t v = 0;
        int r = smc_read_u32(smc, _smc_sensor_keys[i].key, &v);
        if (off > 0 && (size_t)off < sizeof(buf)) {
            char val[40];
            if (r == 0)
                power_smc_format_value(_smc_sensor_keys[i].unit, v, val,
                        sizeof(val));
            else
                snprintf(val, sizeof(val), "error rc=%d", r);
            int n = snprintf(buf + off, sizeof(buf) - (size_t)off,
                    "  %-4s %-12s raw=0x%08x\n",
                    _smc_sensor_keys[i].name, val, v);
            if (n > 0 && (size_t)n < sizeof(buf) - (size_t)off)
                off += n;
        }
    }
    return dup_text(buf);
}

static void power_pmu_prepare_shutdown(void) {
    if (power_pmu_map() != 0)
        return;
    /* Clean shutdown marker (boot_stage=0) and PMU shutdown_flag bit3. */
    if (power_spmi_write8(PMU_BOOT_STAGE, 0x00u) != 0)
        slog("powerd: SPMI boot_stage write failed\n");
    uint8_t v = 0;
    if (power_spmi_read8(PMU_SHUTDOWN_FLAG, &v) == 0)
        (void)power_spmi_write8(PMU_SHUTDOWN_FLAG, (uint8_t)(v | (1u << 3)));
    else
        slog("powerd: SPMI shutdown_flag read failed\n");
}

static volatile uint32_t* _wdt_regs;
static volatile int _reboot_pending;

/* Keep the boot chain's WD1 guard suppressed (60s window, armed before the
 * kernel starts). Ping immediately at startup, then every second. */
static void power_wdt_ping(void) {
    if (_wdt_regs == NULL)
        return;
    _wdt_regs[WDT_CUR >> 2] = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool power_is_qemu_variant(void) {
    sys_info_t si;
    if (sys_get_sys_info(&si) != 0)
        return true;
    const apple_m4_platform_data_t* pd =
        (const apple_m4_platform_data_t*)si.platform_data;
    return pd == NULL || pd->fb.phy_base == 0;
}

static void power_wdt_map(void) {
    if (power_is_qemu_variant())
        return; /* QEMU test variant: no WD1 hardware */
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)POWER_WDT_VA,
            (ewokos_addr_t)APPLE_M4_WDT_PHYS,
            (ewokos_addr_t)APPLE_M4_WDT_SIZE);
    if (r != (ewokos_addr_t)POWER_WDT_VA)
        return;
    _wdt_regs = (volatile uint32_t*)(uintptr_t)POWER_WDT_VA;
    power_wdt_ping();
}

static int power_loop_step(vdevice_t* dev, void* p) {
    (void)dev; (void)p;
    if (!_reboot_pending)
        power_wdt_ping();
    proc_block_timeout(0, 1000000); /* 1s; boot-chain WD1 window is 60s */
    return 0;
}

static char* power_reboot(void) {
    _reboot_pending = 1;
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)POWER_WDT_VA,
            (ewokos_addr_t)APPLE_M4_WDT_PHYS,
            (ewokos_addr_t)APPLE_M4_WDT_SIZE);
    if (r != (ewokos_addr_t)POWER_WDT_VA)
        return dup_text("reboot: WDT map failed\n");
    volatile uint32_t* regs = (volatile uint32_t*)(uintptr_t)POWER_WDT_VA;
    sync();
    slog("powerd: reboot requested, arming WD1 2s reset\n");
    regs[WDT_CUR >> 2] = 0u;
    regs[WDT_BITE >> 2] = 24000000u * 2u;
    __asm__ volatile("dsb sy" ::: "memory");
    regs[WDT_CTRL >> 2] = 4u; /* RESET_EN */
    __asm__ volatile("dsb sy" ::: "memory");
    for (;;) {
        __asm__ volatile("wfi");
    }
}

static char* power_shutdown(void) {
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL)
        return dup_text("shutdown: SMC/RTKit init failed\n");
    /* Match apple_smc_enter_atomic(): stop SMC notifications before poweroff. */
    (void)smc_write_flag(smc, 0x4e544150u /* NTAP */, false);
    /* Linux macsmc-reboot: MBSE = offw prepares Mac mini LED/power off,
     * then MBSE = off1 actually powers the PMU off. */
    int r = smc_write_u32(smc, 0x4d425345u /* MBSE */,
            0x6f666677u /* offw */);
    power_pmu_prepare_shutdown();
    if (r == 0)
        r = smc_write_u32(smc, 0x4d425345u /* MBSE */,
                0x6f666631u /* off1 */);
    if (r != 0)
        return dup_text("shutdown: SMC MBSE write failed\n");
    sleep(1);
    return dup_text("shutdown: SMC did not power off\n");
}

static char* power_dev_cmd(vdevice_t* dev, int from_pid, int argc,
        char** argv, void* p) {
    (void)dev; (void)p;
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (strcmp(argv[0], "help") == 0)
        return power_help();
    if (strcmp(argv[0], "status") == 0)
        return power_status();
    if (strcmp(argv[0], "sensors") == 0)
        return power_smc_sensors();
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
    vdevice_t dev;
    slog("apple-m4 powerd: minimal daemon on %s (wd1 ping/reboot)\n", mnt_point);
    power_wdt_map();
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.cmd = power_dev_cmd;
    dev.loop_step = power_loop_step;
    dev.loop_step_threaded = true;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}
