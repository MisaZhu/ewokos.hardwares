/*
 * /dev/power0 daemon for the Apple M4 MacBook Pro (Mac16,1 / J604).
 *
 * Interface matches the shared EwokOS powerd contract:
 *   read() -> {battery_present, charging/ac, percent} from SMC battery keys
 *   devcmd /dev/power0 reboot   -> Apple SoC watchdog WD1 full-SoC reset
 *   devcmd /dev/power0 shutdown -> SMC MBSE + SPMI PMU clean power-off
 *
 * The reboot path uses the same WD1 programming as the Linux apple_wdt
 * driver and loader guard: CUR=0, BITE=0, CTRL=RESET_EN, wait for reset.
 *
 * The loader arms WD1 as a boot guard before entering the kernel. powerd
 * keeps it suppressed from startup: ping immediately once mapped, then on
 * every loop step. If EwokOS ever wedges, the SoC resets into the default
 * EwokOS boot path.
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>

#include <apple_m4_platform.h>
#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/proto.h>
#include <ewoksys/kernel_tic.h>
#include <sysinfo.h>
#include "smc.h"
#include <bsp/bsp_usbpd.h>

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

struct power_battery_state {
    int present;
    int ac;
    int charging;
    int percent;
};

static struct power_battery_state _batt;
static uint64_t _batt_refresh_ms;
static pthread_mutex_t _power_smc_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t _power_ms_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t _power_sleep_lock = PTHREAD_MUTEX_INITIALIZER;

struct power_magsafe_state {
    int booted;
    int ok;
    int swapped;
    uint32_t last_pdo;
    uint32_t last_rdo;
    bsp_usbpd_port_t port;
};

static struct power_magsafe_state _ms;
static uint64_t _ms_refresh_ms;
static int _key_down;
static uint64_t _key_down_ms;
static int _key_shutdown_sent;
static int _lid_closed = -1;
static int _chls_user_limit;
static int _sw_charge_limit;
static int _sw_charge_inhibited;
static int _charge_policy_loaded;
static int _power_btn_state = -1;
static volatile int _power_shutdown_req;
static volatile int _sleep_pending = -1;
static int _sleeping;
static uint64_t _lid_refresh_ms;
static uint64_t _crit_refresh_ms;
static uint64_t _fan_refresh_ms;
static char* power_shutdown(void);

#define SMC_KEY_F0Ac 0x46304163u /* F0Ac: fan0 actual RPM (flt) */
#define SMC_KEY_F0Mn 0x46304d6eu /* F0Mn: fan0 minimum RPM (flt) */
#define SMC_KEY_F0Mx 0x46304d78u /* F0Mx: fan0 maximum RPM (flt) */
#define SMC_KEY_F0Tg 0x46305467u /* F0Tg: fan0 target RPM (flt) */
#define SMC_KEY_F0Md 0x46304d64u /* F0Md: fan0 mode (u8: 0=auto, 1=manual) */
#define SMC_KEY_F0md 0x46306d64u /* F0md: alternate lowercase mode key */
#define SMC_KEY_Ftst 0x46747374u /* Ftst: SMC thermal test/unlock flag (u8) */

enum {
    FAN_POLICY_THERMAL = 0,
    FAN_POLICY_SMC = 1,
    FAN_POLICY_MANUAL = 2,
};

struct power_fan_state {
    int probed;
    int available;
    int policy;
    u32 mode_key;
    int has_ftst;
    int ftst_held;
    int hw_manual;
    float min_rpm;
    float max_rpm;
    float target_rpm;
    float manual_rpm;
    float last_temp_c;
};
static struct power_fan_state _fan;

#define SMC_KEY_MSLD 0x4d534c44u /* MSLD: lid state, 1=closed */
#define SMC_KEY_bHLD 0x62484c44u /* bHLD: power button held state */
#define SMC_KEY_CHTE 0x43485445u /* CHTE: 4-byte inhibit-charge control */
#define SMC_KEY_CH0C 0x43483043u /* CH0C: old inhibit-charge flag */
#define SMC_KEY_CH0I 0x43483049u /* CH0I: force-discharge flag */
#define SMC_KEY_CH0J 0x4348304au /* CH0J: force-discharge command (newer SMC) */
#define SMC_KEY_CH0R 0x43483052u /* CH0R: no-power/charge state flags */
#define SMC_KEY_CHIE 0x43484945u /* CHIE: external inflow enable (bit3 off) */
#define CH0I_INFLOW_OFF 1u
#define CH0J_INFLOW_OFF 1u
#define CHIE_INFLOW_OFF (1u << 3)
#define CH0R_NOAC_CH0J (1u << 5)
#define CH0R_BMS_BUSY  (1u << 8)
#define SMC_KEY_BITV 0x42495456u /* BITV: battery min design voltage (mV) */
#define SMC_KEY_BCF0 0x42434630u /* BCF0: battery critical/empty flag */
#define SMC_KEY_CH0K 0x4348304bu /* CH0K: charger inhibit aux */
#define SMC_KEY_CH0B 0x43483042u /* CH0B: charger inhibit aux */
#define SMC_KEY_CHWA 0x43485741u /* CHWA: optimized charging enable */
#define SMC_KEY_CHLS 0x43484c53u /* CHLS: charge limit threshold */
#define CHLS_LIMIT_MASK 0x00ffu
#define CHLS_FORCE_DISCHARGE 0x0100u
#define CHLS_HOLD 0x0200u
#define CHLS_MIN_END_THRESHOLD 10
#define CHWA_FIXED_END_THRESHOLD 80
#define CHWA_END_MIDPOINT ((CHWA_FIXED_END_THRESHOLD + 100) / 2)
#define SMC_KEY_MBSE 0x4d425345u /* MBSE: wake/event record */
#define SMC_KEY_MBSW 0x4d425357u /* MBSW: 64-bit wake reason bitmap */

static smc_dev_t* power_smc_get(void);
static char* dup_text(const char* text);

static const struct {
    unsigned bit;
    const char* name;
} _j604_wake_reasons[] = {
    { 0, "pwrbtn" }, { 8, "lid" }, { 9, "sdconn" }, { 10, "codec" },
    { 11, "charger" }, { 12, "ipd" }, { 13, "wifibt" },
    { 40, "acattach" }, { 41, "acdetach" }, { 42, "USB-C_plug" },
    { 43, "USB2_plug" }, { 44, "USB2_wake" }, { 45, "aupo" }, { 48, "rtc" },
};

static char* power_wake_reason_status(int force_read) {
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("wake: SMC init failed\n");
    }
    static int logged;
    if (!force_read && logged) {
        pthread_mutex_unlock(&_power_smc_lock);
        return NULL;
    }
    u32 mbse = 0;
    u8 rec[8];
    memset(rec, 0, sizeof(rec));
    int r_e = smc_read_u32(smc, SMC_KEY_MBSE, &mbse);
    int r_w = smc_read(smc, SMC_KEY_MBSW, rec, sizeof(rec));
    if (force_read || (r_e == 0 || r_w == 8)) {
        logged = 1;
        pthread_mutex_unlock(&_power_smc_lock);
        u64 bits = 0;
        memcpy(&bits, rec, sizeof(bits));
        char names[256];
        names[0] = '\0';
        size_t off = 0;
        if (r_w == 8) {
            for (unsigned i = 0; i < sizeof(_j604_wake_reasons) /
                    sizeof(_j604_wake_reasons[0]); i++) {
                if (!(bits & (1ULL << _j604_wake_reasons[i].bit)))
                    continue;
                int n = snprintf(names + off, sizeof(names) - off, "%s%s",
                        off ? " " : "", _j604_wake_reasons[i].name);
                if (n > 0 && (size_t)n < sizeof(names) - off)
                    off += (size_t)n;
            }
        }
        char buf[384];
        snprintf(buf, sizeof(buf),
                "wake: MBSE=0x%08x (%s) MBSW=0x%016llx reasons=%s\n",
                (unsigned)mbse, r_e == 0 ? "ok" : "err",
                (unsigned long long)bits,
                r_w == 8 ? (names[0] ? names : "none") : "MBSW read failed");
        if (!force_read)
            klog("powerd: %s", buf);
        if (force_read)
            return dup_text(buf);
        return NULL;
    }
    pthread_mutex_unlock(&_power_smc_lock);
    return NULL;
}

static int power_send_cmd(const char* node, const char* cmd, const char* why) {
    char* ret = dev_cmd(node, cmd);
    if (ret == NULL) {
        klog("powerd: %s %s: no reply from %s\n", why, cmd, node);
        return 0;
    }
    free(ret);
    return 1;
}

/* Display sleep/wake fan-out shared with the other EwokOS boards: xserverd
 * blanks compositing, displayd powers the panel, g2d/wlan/usb/bt/net/tty
 * drop their idle cadence.  Every leg is best-effort. */
static void power_set_sleep(int sleep, const char* why) {
    pthread_mutex_lock(&_power_sleep_lock);
    if (sleep == _sleeping) {
        pthread_mutex_unlock(&_power_sleep_lock);
        return;
    }
    const char* cmd = sleep ? "sleep" : "wake";
    if (sleep) {
        power_send_cmd("/dev/x", cmd, why);
        power_send_cmd("/dev/disp0", cmd, why);
        power_send_cmd("/dev/kbdlight0", cmd, why);
        power_send_cmd("/dev/mtphid0", cmd, why);
        power_send_cmd("/dev/sound0", cmd, why);
        power_send_cmd("/dev/g2d", cmd, why);
        power_send_cmd("/dev/wl0", cmd, why);
        power_send_cmd("/dev/net0", cmd, why);
        power_send_cmd("/dev/bt0", cmd, why);
        power_send_cmd("/dev/usb0", cmd, why);
        power_send_cmd("/dev/tty0", cmd, why);
    } else {
        power_send_cmd("/dev/disp0", cmd, why);
        power_send_cmd("/dev/x", cmd, why);
        power_send_cmd("/dev/kbdlight0", cmd, why);
        power_send_cmd("/dev/mtphid0", cmd, why);
        power_send_cmd("/dev/sound0", cmd, why);
        power_send_cmd("/dev/g2d", cmd, why);
        power_send_cmd("/dev/wl0", cmd, why);
        power_send_cmd("/dev/net0", cmd, why);
        power_send_cmd("/dev/usb0", cmd, why);
        power_send_cmd("/dev/tty0", cmd, why);
        power_send_cmd("/dev/bt0", cmd, why);
    }
    _sleeping = sleep;
    pthread_mutex_unlock(&_power_sleep_lock);
    klog("powerd: %s (%s)\n", sleep ? "sleep" : "wake", why);
}

static void power_smc_notify(u64 event) {
    u32 ev = (u32)event;
    u16 type = (u16)(ev >> 16);
    if (type == 0x7203u) {
        int closed = ((ev >> 8) & 0xffu) ? 1 : 0;
        if (closed != _lid_closed) {
            _lid_closed = closed;
            _sleep_pending = closed ? 1 : 0;
            klog("powerd: lid event %s (0x%08x)\n",
                    closed ? "closed" : "open", (unsigned)ev);
        }
    } else if (type == 0x7201u) {
        u8 button = (u8)((ev >> 8) & 0xffu);
        u8 state = (u8)(ev & 0xffu);
        _power_btn_state = state;
        klog("powerd: button event 0x%02x state=%u (0x%08x)\n",
                (unsigned)button, (unsigned)state, (unsigned)ev);
        if (state && (button == 0x01u || button == 0x06u)) {
            /* BTN_POWER / BTN_TOUCHID short press toggles display sleep. */
            _sleep_pending = !_sleeping;
            klog("powerd: power press -> %s\n",
                    _sleep_pending ? "sleep" : "wake");
        } else if (state && button == 0x00u) {
            /* BTN_POWER_HELD_LONG: SMC forces off in ~4 s; request orderly
             * shutdown on the next loop step. */
            _power_shutdown_req = 1;
            klog("powerd: long power press, requesting orderly shutdown\n");
        }
    } else if (type == 0x7101u || type == 0x7106u || type == 0x7113u) {
        /* Charger / port / connector changes: refresh battery state on next read. */
        _batt_refresh_ms = 0;
    }
}

static smc_dev_t* power_smc_get(void);
static bool power_is_qemu_variant(void);

static void power_magsafe_refresh_locked(int force) {
    uint64_t now = kernel_tic_ms(0);
    if (!force && _ms_refresh_ms != 0 &&
            now - _ms_refresh_ms < 2000ULL)
        return;
    _ms_refresh_ms = now;
    if (power_is_qemu_variant())
        return;
    if (!_ms.booted) {
        if (bsp_usbpd_magsafe_boot() != 0)
            return;
        _ms.booted = 1;
    }
    memset(&_ms.port, 0, sizeof(_ms.port));
    if (bsp_usbpd_magsafe_probe(&_ms.port) != 0 || !_ms.port.ok) {
        _ms.ok = 0;
        return;
    }
    _ms.ok = 1;
    int plugged = (_ms.port.status & BSP_USBPD_STATUS_PLUG) != 0;
    int source = (_ms.port.status & BSP_USBPD_STATUS_PORTROLE) != 0;
    if (!plugged) {
        _ms.swapped = 0;
        _ms.last_pdo = 0;
        _ms.last_rdo = 0;
    } else {
        if (_ms.port.pdo != _ms.last_pdo || _ms.port.rdo != _ms.last_rdo) {
            _ms.last_pdo = _ms.port.pdo;
            _ms.last_rdo = _ms.port.rdo;
            klog("powerd: magsafe contract pdo=0x%08x rdo=0x%08x role=%s\n",
                    (unsigned)_ms.port.pdo, (unsigned)_ms.port.rdo,
                    source ? "source" : "sink");
        }
        if (!source)
            _ms.swapped = 0;
        else if (!_ms.swapped) {
            /* Dedicated Power In port: if firmware left it in source role,
             * swap to sink so the MagSafe charger can negotiate a contract. */
            if (bsp_usbpd_set_power_role(0x08, 0) == 0)
                _ms.swapped = 1;
        }
    }
}

static void power_magsafe_refresh(int force) {
    pthread_mutex_lock(&_power_ms_lock);
    power_magsafe_refresh_locked(force);
    pthread_mutex_unlock(&_power_ms_lock);
}

/* Mainline macsmc-power keys: B0AV battery voltage, BUIC capacity percent,
 * CHIS AC online, CHSC system charging, BSFC full.  Values are read only;
 * missing battery keys (Mac mini / QEMU) simply leave present=0. */
static void power_battery_refresh_locked(int force) {
    uint64_t now = kernel_tic_ms(0);
    if (!force && _batt_refresh_ms != 0 &&
            now - _batt_refresh_ms < 2000ULL)
        return;
    _batt_refresh_ms = now;
    memset(&_batt, 0, sizeof(_batt));
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL)
        return;
    u16 voltage = 0;
    u8 percent = 0;
    if (smc_read_u16(smc, 0x42304156u /* B0AV */, &voltage) != 0 ||
            smc_read_u8(smc, 0x42554943u /* BUIC */, &percent) != 0)
        return;
    _batt.present = 1;
    _batt.percent = percent > 100 ? 100 : (int)percent;

    u32 chis = 0;
    bool ac_online = false;
    if (smc_read_u32(smc, 0x43484953u /* CHIS */, &chis) == 0)
        ac_online = chis != 0;
    _batt.ac = ac_online ? 1 : 0;
    bool chsc = false;
    bool bsfc = false;
    bool chce = false;
    bool chcc = false;
    u16 ac_i = 0;
    int r_sc = smc_read_flag(smc, 0x43485343u /* CHSC */, &chsc);
    int r_fc = smc_read_flag(smc, 0x42534643u /* BSFC */, &bsfc);
    int r_ce = smc_read_flag(smc, 0x43484345u /* CHCE */, &chce);
    int r_cc = smc_read_flag(smc, 0x43484343u /* CHCC */, &chcc);
    int r_ai = smc_read_u16(smc, 0x41432d69u /* AC-i */, &ac_i);
    if (r_ce == 0 && !chce)
        _batt.charging = 0;
    else if (r_cc == 0 && !chcc)
        _batt.charging = 0;
    else if (r_ai == 0 && ac_i < 100)
        _batt.charging = 0;
    else if (r_fc == 0 && bsfc)
        _batt.charging = 0;
    else if (r_sc == 0)
        _batt.charging = chsc ? 1 : 0;
    else
        _batt.charging = (ac_online && r_ce == 0 && chce &&
                r_cc == 0 && chcc) ? 1 : 0;

    u32 chte = 0, ch0r = 0;
    u8 ch0c = 0, ch0i = 0, chie = 0;
    if (smc_read_u32(smc, SMC_KEY_CHTE, &chte) == 0 && chte != 0)
        _batt.charging = 0;
    if (smc_read_u8(smc, SMC_KEY_CH0C, &ch0c) == 0 && (ch0c & 1u))
        _batt.charging = 0;
    if (smc_read_u8(smc, SMC_KEY_CH0I, &ch0i) == 0 && (ch0i & 1u))
        _batt.charging = 0;
    if (smc_read_u8(smc, SMC_KEY_CHIE, &chie) == 0 &&
            (chie & CHIE_INFLOW_OFF))
        _batt.charging = 0;
    if (smc_read_u32(smc, SMC_KEY_CH0R, &ch0r) == 0 &&
            (ch0r & 0xffffu & ~CH0R_BMS_BUSY))
        _batt.charging = 0;
    if (_batt.charging) {
        u16 raw = 0;
        /* B0AC is signed mA: a negative battery current means the adapter
         * is online but the system is net-discharging. */
        if (smc_read_u16(smc, 0x42304143u /* B0AC */, &raw) == 0 &&
                (int16_t)raw < 0)
            _batt.charging = 0;
    }
}

static int power_read_bcf0(smc_dev_t* smc, u32* value, int* size) {
    uint8_t raw[4] = { 0, 0, 0, 0 };
    int n = smc_read(smc, SMC_KEY_BCF0, raw, sizeof(raw));
    if (n <= 0 || n > 4)
        return -1;
    u32 v = 0;
    memcpy(&v, raw, (size_t)n);
    if (value)
        *value = v;
    if (size)
        *size = n;
    return 0;
}

static void power_charge_policy_step_locked(smc_dev_t* smc);

static void power_critical_refresh(int force) {
    uint64_t now = kernel_tic_ms(0);
    if (!force && _crit_refresh_ms != 0 &&
            now - _crit_refresh_ms < 5000ULL)
        return;
    _crit_refresh_ms = now;
    if (power_is_qemu_variant() || _power_shutdown_req)
        return;
    pthread_mutex_lock(&_power_smc_lock);
    power_battery_refresh_locked(1);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    if (_batt.present && _sw_charge_limit > 0)
        power_charge_policy_step_locked(smc);
    if (!_batt.present || _batt.charging) {
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    u16 bitv = 0, b0av = 0;
    u32 bcf0 = 0;
    int r_min = smc_read_u16(smc, SMC_KEY_BITV, &bitv);
    int r_av = smc_read_u16(smc, 0x42304156u /* B0AV */, &b0av);
    int r_cf = power_read_bcf0(smc, &bcf0, NULL);
    pthread_mutex_unlock(&_power_smc_lock);
    if ((r_min == 0 && r_av == 0 && bitv != 0 && b0av < bitv) ||
            (r_cf == 0 && bcf0 != 0)) {
        klog("powerd: battery critical (B0AV=%u BITV=%u BCF0=0x%x), "
                "requesting orderly shutdown\n",
                (unsigned)b0av, (unsigned)bitv, (unsigned)bcf0);
        _power_shutdown_req = 1;
    }
}

static int power_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)info;
    (void)offset; (void)p;
    if (buf == NULL || size <= 0)
        return 0;
    pthread_mutex_lock(&_power_smc_lock);
    power_battery_refresh_locked(0);
    uint8_t data[3] = {
        _batt.present ? 1 : 0,
        (_batt.charging || _batt.ac) ? 1 : 0,
        _batt.present ? (uint8_t)_batt.percent : 0,
    };
    pthread_mutex_unlock(&_power_smc_lock);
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
        "  rails     read all J604 hwmon rail power/voltage/current keys\n"
        "  fan [status|auto|smc|min|max|manual <rpm>]\n"
        "  battery   read SMC battery/AC telemetry (read-only)\n"
        "  magsafe   show MagSafe 3 PD controller state\n"
        "  charge [auto|inhibit|discharge|limit N|status]\n"
        "  lid       read SMC MSLD lid state / power button\n"
        "  wakereason  read MBSE/MBSW SMC wake reason record\n"
        "  sleep|wake  manual display sleep/wake fan-out (root/sys only)\n"
        "  reboot    reset SoC via Apple WD1 (root/sys only)\n"
        "  shutdown  power off via Apple SMC MBSE (root/sys only)\n");
}

static char* power_status(void) {
    pthread_mutex_lock(&_power_smc_lock);
    power_battery_refresh_locked(1);
    int present = _batt.present;
    int percent = _batt.percent;
    int charging = _batt.charging;
    int lid = _lid_closed;
    int fan_pol = _fan.policy;
    int fan_tgt = (int)_fan.target_rpm;
    int sw_lim = _sw_charge_limit;
    pthread_mutex_unlock(&_power_smc_lock);

    pthread_mutex_lock(&_power_ms_lock);
    power_magsafe_refresh_locked(0);
    int ms_ok = _ms.ok;
    pthread_mutex_unlock(&_power_ms_lock);

    char buf[384];
    snprintf(buf, sizeof(buf),
            "powerd: apple-m4-macbookpro (battery=%d %d%% charging=%d sw_limit=%d "
            "sleeping=%d lid=%d magsafe=%d fan=%s/%drpm, wd1 guard/reboot, smc shutdown, "
            "display sleep/wake); "
            "cmds: help status sensors rails fan battery magsafe charge lid wakereason sleep wake reboot shutdown\n",
            present, percent, charging, sw_lim,
            _sleeping, lid, ms_ok,
            fan_pol == FAN_POLICY_THERMAL ? "auto" :
                (fan_pol == FAN_POLICY_MANUAL ? "manual" : "smc"),
            fan_tgt);
    return dup_text(buf);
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
    { 0x504d5652u, "PMVR", SMC_UNIT_WATT }, /* 3.8 V rail power */
    { 0x56443052u, "VD0R", SMC_UNIT_VOLT }, /* AC input voltage */
    { 0x49443052u, "ID0R", SMC_UNIT_AMP },  /* AC input current */
    /* J604 laptop keys from hwmon-laptop/rails and t8132-fan-control. */
    { 0x50485043u, "PHPC", SMC_UNIT_WATT }, /* heatpipe power */
    { 0x50424c52u, "PBLR", SMC_UNIT_WATT }, /* backlight power */
    { 0x50485053u, "PHPS", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50494452u, "PIDR", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50553552u, "PU5R", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50504252u, "PPBR", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50504d52u, "PPMR", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50505352u, "PPSR", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50573343u, "PW3C", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x50623066u, "Pb0f", SMC_UNIT_WATT }, /* J604 SMC rail */
    { 0x54423054u, "TB0T", SMC_UNIT_TEMP }, /* battery hotspot */
    { 0x54434850u, "TCHP", SMC_UNIT_TEMP }, /* charge regulator */
    { 0x53424156u, "SBAV", SMC_UNIT_VOLT }, /* battery voltage */
    { 0x54653035u, "Te05", SMC_UNIT_TEMP },
    { 0x54653039u, "Te09", SMC_UNIT_TEMP },
    { 0x54653048u, "Te0H", SMC_UNIT_TEMP },
    { 0x54653053u, "Te0S", SMC_UNIT_TEMP },
    { 0x54703031u, "Tp01", SMC_UNIT_TEMP },
    { 0x54703035u, "Tp05", SMC_UNIT_TEMP },
    { 0x54703039u, "Tp09", SMC_UNIT_TEMP },
    { 0x54703044u, "Tp0D", SMC_UNIT_TEMP },
    { 0x54703056u, "Tp0V", SMC_UNIT_TEMP },
    { 0x54703059u, "Tp0Y", SMC_UNIT_TEMP },
    { 0x54703062u, "Tp0b", SMC_UNIT_TEMP },
    { 0x54703065u, "Tp0e", SMC_UNIT_TEMP },
    { 0x54703142u, "Tp1B", SMC_UNIT_TEMP },
    { 0x54703146u, "Tp1F", SMC_UNIT_TEMP },
    { 0x54703152u, "Tp1R", SMC_UNIT_TEMP },
};

static const struct {
    uint32_t key;
    const char* name;
    int unit;
} _j604_rail_keys[] = {
    { 0x50424c52u, "PBLR", SMC_UNIT_WATT },
    { 0x50485053u, "PHPS", SMC_UNIT_WATT },
    { 0x50494452u, "PIDR", SMC_UNIT_WATT },
    { 0x504f3552u, "PO5R", SMC_UNIT_WATT },
    { 0x50503062u, "PP0b", SMC_UNIT_WATT },
    { 0x50503162u, "PP1b", SMC_UNIT_WATT },
    { 0x5050316cu, "PP1l", SMC_UNIT_WATT },
    { 0x50503262u, "PP2b", SMC_UNIT_WATT },
    { 0x50503362u, "PP3b", SMC_UNIT_WATT },
    { 0x50503462u, "PP4b", SMC_UNIT_WATT },
    { 0x5050356cu, "PP5l", SMC_UNIT_WATT },
    { 0x50503762u, "PP7b", SMC_UNIT_WATT },
    { 0x5050386cu, "PP8l", SMC_UNIT_WATT },
    { 0x50503962u, "PP9b", SMC_UNIT_WATT },
    { 0x50504252u, "PPBR", SMC_UNIT_WATT },
    { 0x50504d52u, "PPMR", SMC_UNIT_WATT },
    { 0x50505352u, "PPSR", SMC_UNIT_WATT },
    { 0x5050616cu, "PPal", SMC_UNIT_WATT },
    { 0x50506262u, "PPbb", SMC_UNIT_WATT },
    { 0x5050626cu, "PPbl", SMC_UNIT_WATT },
    { 0x50506462u, "PPdb", SMC_UNIT_WATT },
    { 0x50506562u, "PPeb", SMC_UNIT_WATT },
    { 0x50506b6cu, "PPkl", SMC_UNIT_WATT },
    { 0x5052346cu, "PR4l", SMC_UNIT_WATT },
    { 0x50523562u, "PR5b", SMC_UNIT_WATT },
    { 0x50523862u, "PR8b", SMC_UNIT_WATT },
    { 0x50526162u, "PRab", SMC_UNIT_WATT },
    { 0x50526362u, "PRcb", SMC_UNIT_WATT },
    { 0x50526562u, "PReb", SMC_UNIT_WATT },
    { 0x50526662u, "PRfb", SMC_UNIT_WATT },
    { 0x50553552u, "PU5R", SMC_UNIT_WATT },
    { 0x50553572u, "PU5r", SMC_UNIT_WATT },
    { 0x50573343u, "PW3C", SMC_UNIT_WATT },
    { 0x505a4330u, "PZC0", SMC_UNIT_WATT },
    { 0x505a4331u, "PZC1", SMC_UNIT_WATT },
    { 0x505a4355u, "PZCU", SMC_UNIT_WATT },
    { 0x505a4431u, "PZD1", SMC_UNIT_WATT },
    { 0x50623066u, "Pb0f", SMC_UNIT_WATT },
    { 0x56444d4du, "VDMM", SMC_UNIT_VOLT },
    { 0x56444d53u, "VDMS", SMC_UNIT_VOLT },
    { 0x56503052u, "VP0R", SMC_UNIT_VOLT },
    { 0x56503062u, "VP0b", SMC_UNIT_VOLT },
    { 0x56503162u, "VP1b", SMC_UNIT_VOLT },
    { 0x56503262u, "VP2b", SMC_UNIT_VOLT },
    { 0x56503362u, "VP3b", SMC_UNIT_VOLT },
    { 0x56503462u, "VP4b", SMC_UNIT_VOLT },
    { 0x56503762u, "VP7b", SMC_UNIT_VOLT },
    { 0x56503962u, "VP9b", SMC_UNIT_VOLT },
    { 0x5650396cu, "VP9l", SMC_UNIT_VOLT },
    { 0x56506262u, "VPbb", SMC_UNIT_VOLT },
    { 0x56506562u, "VPeb", SMC_UNIT_VOLT },
    { 0x5652346cu, "VR4l", SMC_UNIT_VOLT },
    { 0x56523562u, "VR5b", SMC_UNIT_VOLT },
    { 0x56523662u, "VR6b", SMC_UNIT_VOLT },
    { 0x56523862u, "VR8b", SMC_UNIT_VOLT },
    { 0x5652396cu, "VR9l", SMC_UNIT_VOLT },
    { 0x56526162u, "VRab", SMC_UNIT_VOLT },
    { 0x56526362u, "VRcb", SMC_UNIT_VOLT },
    { 0x56526562u, "VReb", SMC_UNIT_VOLT },
    { 0x56623066u, "Vb0f", SMC_UNIT_VOLT },
    { 0x56623166u, "Vb1f", SMC_UNIT_VOLT },
    { 0x49424c52u, "IBLR", SMC_UNIT_AMP },
    { 0x49494452u, "IIDR", SMC_UNIT_AMP },
    { 0x494d5643u, "IMVC", SMC_UNIT_AMP },
    { 0x494d5652u, "IMVR", SMC_UNIT_AMP },
    { 0x494f3552u, "IO5R", SMC_UNIT_AMP },
    { 0x49503062u, "IP0b", SMC_UNIT_AMP },
    { 0x49503162u, "IP1b", SMC_UNIT_AMP },
    { 0x4950316cu, "IP1l", SMC_UNIT_AMP },
    { 0x49503262u, "IP2b", SMC_UNIT_AMP },
    { 0x49503462u, "IP4b", SMC_UNIT_AMP },
    { 0x4950356cu, "IP5l", SMC_UNIT_AMP },
    { 0x49503762u, "IP7b", SMC_UNIT_AMP },
    { 0x4950386cu, "IP8l", SMC_UNIT_AMP },
    { 0x49503962u, "IP9b", SMC_UNIT_AMP },
    { 0x49504d52u, "IPMR", SMC_UNIT_AMP },
    { 0x49505352u, "IPSR", SMC_UNIT_AMP },
    { 0x4950616cu, "IPal", SMC_UNIT_AMP },
    { 0x49506262u, "IPbb", SMC_UNIT_AMP },
    { 0x4950626cu, "IPbl", SMC_UNIT_AMP },
    { 0x49506462u, "IPdb", SMC_UNIT_AMP },
    { 0x49506562u, "IPeb", SMC_UNIT_AMP },
    { 0x49506b6cu, "IPkl", SMC_UNIT_AMP },
    { 0x4952346cu, "IR4l", SMC_UNIT_AMP },
    { 0x49523562u, "IR5b", SMC_UNIT_AMP },
    { 0x49526162u, "IRab", SMC_UNIT_AMP },
    { 0x49526562u, "IReb", SMC_UNIT_AMP },
    { 0x49526662u, "IRfb", SMC_UNIT_AMP },
    { 0x49553552u, "IU5R", SMC_UNIT_AMP },
    { 0x49553572u, "IU5r", SMC_UNIT_AMP },
    { 0x49573343u, "IW3C", SMC_UNIT_AMP },
    { 0x49623066u, "Ib0f", SMC_UNIT_AMP },
    { 0x49623866u, "Ib8f", SMC_UNIT_AMP },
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
        int ac = c < 0 ? -c : c;
        snprintf(out, n, "%s%d.%02d C", c < 0 ? "-" : "",
                ac / 100, ac % 100);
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
    if (_smc_handle == NULL) {
        _smc_handle = smc_init();
        if (_smc_handle != NULL)
            smc_set_notify_cb(power_smc_notify);
    }
    return _smc_handle;
}

static int smc_read_float(smc_dev_t* smc, u32 key, float* out) {
    u32 raw = 0;
    if (smc_read_u32(smc, key, &raw) != 0)
        return -1;
    union { u32 u; float f; } c;
    c.u = raw;
    if (!(c.f >= -1e6f && c.f <= 1e6f))
        return -1;
    *out = c.f;
    return 0;
}

static int smc_write_float(smc_dev_t* smc, u32 key, float v) {
    union { u32 u; float f; } c;
    c.f = v;
    return smc_write_u32(smc, key, c.u);
}

static void power_fan_probe_locked(smc_dev_t* smc) {
    if (_fan.probed)
        return;
    _fan.probed = 1;
    float mn = 0.0f, mx = 0.0f;
    if (smc_read_float(smc, SMC_KEY_F0Mn, &mn) != 0 ||
            smc_read_float(smc, SMC_KEY_F0Mx, &mx) != 0 ||
            mx <= 0.0f || mx < mn) {
        _fan.available = 0;
        return;
    }
    if (mn < 800.0f)
        mn = 1500.0f;
    u8 v = 0;
    if (smc_read_u8(smc, SMC_KEY_F0Md, &v) == 0)
        _fan.mode_key = SMC_KEY_F0Md;
    else if (smc_read_u8(smc, SMC_KEY_F0md, &v) == 0)
        _fan.mode_key = SMC_KEY_F0md;
    if (smc_read_u8(smc, SMC_KEY_Ftst, &v) == 0)
        _fan.has_ftst = 1;
    _fan.min_rpm = mn;
    _fan.max_rpm = mx;
    _fan.available = 1;
    klog("powerd: fan0 ready min=%d max=%d mode_key=0x%08x ftst=%d\n",
            (int)mn, (int)mx, (unsigned)_fan.mode_key, _fan.has_ftst);
}

static int power_fan_set_hw_locked(smc_dev_t* smc, int manual, float rpm) {
    power_fan_probe_locked(smc);
    if (!_fan.available)
        return -1;
    if (!manual) {
        int r = 0;
        if (_fan.mode_key != 0)
            r = smc_write_u8(smc, _fan.mode_key, 0);
        if (_fan.ftst_held && _fan.has_ftst) {
            (void)smc_write_u8(smc, SMC_KEY_Ftst, 0);
            _fan.ftst_held = 0;
        }
        _fan.hw_manual = 0;
        _fan.target_rpm = 0.0f;
        return r;
    }
    if (rpm < _fan.min_rpm)
        rpm = _fan.min_rpm;
    if (rpm > _fan.max_rpm)
        rpm = _fan.max_rpm;
    if (!_fan.hw_manual && _fan.mode_key != 0) {
        int mr = smc_write_u8(smc, _fan.mode_key, 1);
        if (mr != 0 && _fan.has_ftst) {
            if (smc_write_u8(smc, SMC_KEY_Ftst, 1) == 0) {
                _fan.ftst_held = 1;
                usleep(100000);
                mr = smc_write_u8(smc, _fan.mode_key, 1);
            }
        }
        if (mr != 0)
            return -1;
        _fan.hw_manual = 1;
    }
    if (smc_write_float(smc, SMC_KEY_F0Tg, rpm) != 0) {
        if (!_fan.ftst_held && _fan.has_ftst &&
                smc_write_u8(smc, SMC_KEY_Ftst, 1) == 0) {
            _fan.ftst_held = 1;
            usleep(100000);
            if (_fan.mode_key != 0)
                (void)smc_write_u8(smc, _fan.mode_key, 1);
            if (smc_write_float(smc, SMC_KEY_F0Tg, rpm) == 0) {
                _fan.hw_manual = 1;
                _fan.target_rpm = rpm;
                return 0;
            }
        }
        return -1;
    }
    _fan.hw_manual = 1;
    _fan.target_rpm = rpm;
    return 0;
}

static float power_soc_peak_temp_locked(smc_dev_t* smc) {
    /* J604 t8132-fan-control CPU/SoC protection temperature keys. */
    static const u32 keys[] = {
        0x54653035u, 0x54653039u, 0x54653048u, 0x54653053u, /* Te05/09/0H/0S */
        0x54703031u, 0x54703035u, 0x54703039u, 0x54703044u, /* Tp01/05/09/0D */
        0x54703056u, 0x54703059u, 0x54703062u, 0x54703065u, /* Tp0V/0Y/0b/0e */
        0x54703142u, 0x54703146u, 0x54703152u,              /* Tp1B/1F/1R */
    };
    float peak = -1.0f;
    for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        float t = 0.0f;
        if (smc_read_float(smc, keys[i], &t) == 0 && t > 0.0f && t < 125.0f) {
            if (t > peak)
                peak = t;
        }
    }
    return peak;
}

static void power_fan_refresh(int force) {
    uint64_t now = kernel_tic_ms(0);
    if (!force && _fan_refresh_ms != 0 && now - _fan_refresh_ms < 3000ULL)
        return;
    _fan_refresh_ms = now;
    if (power_is_qemu_variant())
        return;
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    power_fan_probe_locked(smc);
    if (!_fan.available || _fan.policy != FAN_POLICY_THERMAL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    float peak = power_soc_peak_temp_locked(smc);
    if (peak < 0.0f) {
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    _fan.last_temp_c = peak;
    /* Hysteresis: turn fan on at 55 C, return to silent SMC auto below 50 C. */
    if ((!_fan.hw_manual && peak < 55.0f) || (_fan.hw_manual && peak < 50.0f)) {
        if (_fan.hw_manual) {
            (void)power_fan_set_hw_locked(smc, 0, 0.0f);
            klog("powerd: fan -> smc auto (peak=%d C)\n", (int)peak);
        }
        pthread_mutex_unlock(&_power_smc_lock);
        return;
    }
    float want;
    if (peak <= 65.0f)
        want = _fan.min_rpm;
    else if (peak >= 85.0f)
        want = _fan.max_rpm;
    else
        want = _fan.min_rpm +
                (_fan.max_rpm - _fan.min_rpm) * (peak - 65.0f) / 20.0f;
    float diff = want - _fan.target_rpm;
    if (diff < 0.0f)
        diff = -diff;
    if (!_fan.hw_manual || diff >= 150.0f ||
            (want >= _fan.max_rpm && _fan.target_rpm < _fan.max_rpm)) {
        if (power_fan_set_hw_locked(smc, 1, want) == 0)
            klog("powerd: fan target=%d rpm (peak=%d C)\n",
                    (int)want, (int)peak);
    }
    pthread_mutex_unlock(&_power_smc_lock);
}

static char* power_fan_ctl(const char* mode, const char* arg) {
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("fan: SMC init failed\n");
    }
    power_fan_probe_locked(smc);
    if (!_fan.available) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("fan: no SMC fan keys\n");
    }
    if (mode != NULL && strcmp(mode, "status") != 0) {
        if (strcmp(mode, "auto") == 0) {
            _fan.policy = FAN_POLICY_THERMAL;
            pthread_mutex_unlock(&_power_smc_lock);
            power_fan_refresh(1);
            return dup_text("fan: auto thermal curve\n");
        }
        if (strcmp(mode, "smc") == 0) {
            _fan.policy = FAN_POLICY_SMC;
            int r = power_fan_set_hw_locked(smc, 0, 0.0f);
            pthread_mutex_unlock(&_power_smc_lock);
            return dup_text(r == 0 ? "fan: smc firmware control\n"
                    : "fan: failed to restore smc mode\n");
        }
        if (strcmp(mode, "min") == 0 || strcmp(mode, "max") == 0 ||
                (strcmp(mode, "manual") == 0 && arg != NULL)) {
            float want = strcmp(mode, "min") == 0 ? _fan.min_rpm :
                    (strcmp(mode, "max") == 0 ? _fan.max_rpm : (float)atoi(arg));
            if (want < _fan.min_rpm)
                want = _fan.min_rpm;
            if (want > _fan.max_rpm)
                want = _fan.max_rpm;
            _fan.policy = FAN_POLICY_MANUAL;
            _fan.manual_rpm = want;
            int r = power_fan_set_hw_locked(smc, 1, want);
            pthread_mutex_unlock(&_power_smc_lock);
            char buf[80];
            snprintf(buf, sizeof(buf),
                    r == 0 ? "fan: manual %d rpm\n" : "fan: manual %d rpm failed\n",
                    (int)want);
            return dup_text(buf);
        }
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("usage: devcmd /dev/power0 fan [status|auto|smc|min|max|manual <rpm>]\n");
    }
    float act = 0.0f, tgt = 0.0f;
    (void)smc_read_float(smc, SMC_KEY_F0Ac, &act);
    (void)smc_read_float(smc, SMC_KEY_F0Tg, &tgt);
    float peak = power_soc_peak_temp_locked(smc);
    if (peak >= 0.0f)
        _fan.last_temp_c = peak;
    int pol = _fan.policy;
    int hw_man = _fan.hw_manual;
    int ftst_h = _fan.ftst_held;
    float mn = _fan.min_rpm, mx = _fan.max_rpm, lt = _fan.last_temp_c;
    pthread_mutex_unlock(&_power_smc_lock);
    char buf[224];
    snprintf(buf, sizeof(buf),
            "fan: policy=%s hw_manual=%d ftst=%d actual=%d target=%d "
            "min=%d max=%d peak_temp=%d C\n",
            pol == FAN_POLICY_THERMAL ? "auto" :
                (pol == FAN_POLICY_MANUAL ? "manual" : "smc"),
            hw_man, ftst_h, (int)act, (int)tgt, (int)mn, (int)mx, (int)lt);
    return dup_text(buf);
}

static char* power_smc_sensors(void) {
    char buf[2048];
    int off = snprintf(buf, sizeof(buf), "powerd SMC sensors:\n");
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("sensors: SMC init failed\n");
    }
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
    pthread_mutex_unlock(&_power_smc_lock);
    return dup_text(buf);
}

static char* power_smc_rails(void) {
    static char buf[12288];
    int off = snprintf(buf, sizeof(buf), "powerd J604 hwmon rails:\n");
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("rails: SMC init failed\n");
    }
    for (unsigned i = 0; i < sizeof(_j604_rail_keys) /
            sizeof(_j604_rail_keys[0]); i++) {
        uint32_t v = 0;
        int r = smc_read_u32(smc, _j604_rail_keys[i].key, &v);
        if (r != 0)
            continue;
        char val[40];
        power_smc_format_value(_j604_rail_keys[i].unit, v, val, sizeof(val));
        if (off > 0 && (size_t)off < sizeof(buf)) {
            int n = snprintf(buf + off, sizeof(buf) - (size_t)off,
                    "  %-4s %-12s raw=0x%08x\n",
                    _j604_rail_keys[i].name, val, v);
            if (n > 0 && (size_t)n < sizeof(buf) - (size_t)off)
                off += n;
        }
    }
    pthread_mutex_unlock(&_power_smc_lock);
    return dup_text(buf);
}

static char* power_battery_status(void) {
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("battery: SMC init failed\n");
    }
    u16 b0av = 0, b0fc = 0, b0rm = 0, b0ct = 0, b0at = 0, b0te = 0, b0tf = 0;
    u16 b0ac = 0, ac_n = 0, ac_i = 0, bitv = 0, chls = 0;
    u8 buic = 0;
    u32 chis = 0, b0ap = 0, acpw = 0, bcf0 = 0;
    int bcf0_size = 1; /* J604 27.x firmware uses the 1-byte BCF0 */
    bool bsfc = false, chsc = false, chce = false, chcc = false;
    bool chwa = false;
    int r_av = smc_read_u16(smc, 0x42304156u /* B0AV */, &b0av);
    int r_ac = smc_read_u16(smc, 0x42304143u /* B0AC */, &b0ac);
    int r_ap = smc_read_u32(smc, 0x42304150u /* B0AP */, &b0ap);
    int r_ui = smc_read_u8(smc, 0x42554943u /* BUIC */, &buic);
    int r_fc = smc_read_u16(smc, 0x42304643u /* B0FC */, &b0fc);
    int r_rm = smc_read_u16(smc, 0x4230524du /* B0RM */, &b0rm);
    int r_ct = smc_read_u16(smc, 0x42304354u /* B0CT */, &b0ct);
    int r_at = smc_read_u16(smc, 0x42304154u /* B0AT */, &b0at);
    int r_te = smc_read_u16(smc, 0x42305445u /* B0TE */, &b0te);
    int r_tf = smc_read_u16(smc, 0x42305446u /* B0TF */, &b0tf);
    int r_is = smc_read_u32(smc, 0x43484953u /* CHIS */, &chis);
    int r_an = smc_read_u16(smc, 0x41432d6eu /* AC-n */, &ac_n);
    int r_ai = smc_read_u16(smc, 0x41432d69u /* AC-i */, &ac_i);
    int r_apw = smc_read_u32(smc, 0x41435057u /* ACPW */, &acpw);
    int r_min = smc_read_u16(smc, SMC_KEY_BITV, &bitv);
    int r_cf = power_read_bcf0(smc, &bcf0, &bcf0_size);
    (void)smc_read_flag(smc, SMC_KEY_CHWA, &chwa);
    (void)smc_read_u16(smc, SMC_KEY_CHLS, &chls);
    (void)smc_read_flag(smc, 0x42534643u /* BSFC */, &bsfc);
    (void)smc_read_flag(smc, 0x43485343u /* CHSC */, &chsc);
    (void)smc_read_flag(smc, 0x43484345u /* CHCE */, &chce);
    (void)smc_read_flag(smc, 0x43484343u /* CHCC */, &chcc);
    pthread_mutex_unlock(&_power_smc_lock);
    char pct[16], volt[24], cur[24], pwr[24], full[24], rem[24];
    char cyc[24], temp[24], te[24], tf[24];
    char acv[24], aci[24], acp[24], minv[24], crit[16], clim[24];
    if (r_ui == 0) snprintf(pct, sizeof(pct), "%u%%", (unsigned)buic);
    else snprintf(pct, sizeof(pct), "n/a");
    if (r_av == 0) snprintf(volt, sizeof(volt), "%u mV", (unsigned)b0av);
    else snprintf(volt, sizeof(volt), "n/a");
    if (r_ac == 0) snprintf(cur, sizeof(cur), "%d mA", (int)(int16_t)b0ac);
    else snprintf(cur, sizeof(cur), "n/a");
    if (r_ap == 0) snprintf(pwr, sizeof(pwr), "%d mW", (int32_t)b0ap);
    else snprintf(pwr, sizeof(pwr), "n/a");
    if (r_fc == 0) snprintf(full, sizeof(full), "%u mAh", (unsigned)b0fc);
    else snprintf(full, sizeof(full), "n/a");
    if (r_rm == 0) {
        /* B0RM is native little-endian on 1-byte BCF0 (27.x) firmware;
         * older 4-byte BCF0 firmware exposes the gas-gauge big-endian word. */
        unsigned mah = (bcf0_size == 1) ? (unsigned)b0rm :
                (unsigned)__builtin_bswap16(b0rm);
        snprintf(rem, sizeof(rem), "%u mAh", mah);
    } else snprintf(rem, sizeof(rem), "n/a");
    if (r_ct == 0) snprintf(cyc, sizeof(cyc), "%u", (unsigned)b0ct);
    else snprintf(cyc, sizeof(cyc), "n/a");
    if (r_at == 0) {
        int t10 = (int)b0at - 2732;
        int at = t10 < 0 ? -t10 : t10;
        snprintf(temp, sizeof(temp), "%s%d.%d C", t10 < 0 ? "-" : "",
                at / 10, at % 10);
    } else snprintf(temp, sizeof(temp), "n/a");
    if (r_te == 0 && b0te != 0xffffu)
        snprintf(te, sizeof(te), "%u min", (unsigned)b0te);
    else snprintf(te, sizeof(te), "n/a");
    if (r_tf == 0 && b0tf != 0xffffu)
        snprintf(tf, sizeof(tf), "%u min", (unsigned)b0tf);
    else snprintf(tf, sizeof(tf), "n/a");
    if (r_an == 0) snprintf(acv, sizeof(acv), "%u mV", (unsigned)ac_n);
    else snprintf(acv, sizeof(acv), "n/a");
    if (r_ai == 0) snprintf(aci, sizeof(aci), "%u mA", (unsigned)ac_i);
    else snprintf(aci, sizeof(aci), "n/a");
    if (r_apw == 0) snprintf(acp, sizeof(acp), "%u mW", (unsigned)acpw);
    else snprintf(acp, sizeof(acp), "n/a");
    if (r_min == 0 && bitv != 0)
        snprintf(minv, sizeof(minv), "%u mV", (unsigned)bitv);
    else snprintf(minv, sizeof(minv), "n/a");
    if (r_cf == 0) snprintf(crit, sizeof(crit), "0x%x", (unsigned)bcf0);
    else snprintf(crit, sizeof(crit), "n/a");
    if (chls != 0)
        snprintf(clim, sizeof(clim), "CHLS=0x%x", (unsigned)chls);
    else snprintf(clim, sizeof(clim), "%s", chwa ? "CHWA" : "none");
    char buf[640];
    snprintf(buf, sizeof(buf),
            "battery: present=%d percent=%s full=%d charging=%d ac=%d\n"
            "  voltage=%s current=%s power=%s\n"
            "  full=%s remaining=%s cycles=%s temp=%s\n"
            "  time_empty=%s time_full=%s flags bsfc=%d chsc=%d chce=%d chcc=%d\n"
            "  ac_volt=%s ac_cur_limit=%s ac_power_limit=%s\n"
            "  min_volt=%s critical=%s charge_limit=%s\n",
            (r_av == 0 || r_ui == 0) ? 1 : 0, pct,
            bsfc ? 1 : 0, chsc ? 1 : 0,
            (r_is == 0 && chis) ? 1 : 0,
            volt, cur, pwr, full, rem, cyc, temp, te, tf,
            bsfc ? 1 : 0, chsc ? 1 : 0, chce ? 1 : 0, chcc ? 1 : 0,
            acv, aci, acp, minv, crit, clim);
    return dup_text(buf);
}

static char* power_magsafe_status(void) {
    pthread_mutex_lock(&_power_ms_lock);
    power_magsafe_refresh_locked(1);
    if (!_ms.ok) {
        int booted = _ms.booted;
        pthread_mutex_unlock(&_power_ms_lock);
        char buf[128];
        snprintf(buf, sizeof(buf),
                "magsafe: unavailable (booted=%d), hpm5 a0 usid=0x08\n",
                booted);
        return dup_text(buf);
    }
    bsp_usbpd_port_t snap = _ms.port;
    pthread_mutex_unlock(&_power_ms_lock);
    const bsp_usbpd_port_t* p = &snap;
    char contract[80];
    if (((p->pdo >> 30) & 3u) == 0u) {
        unsigned mv = (unsigned)((p->pdo >> 10) & 0x3ffu) * 50u;
        unsigned ma = (unsigned)(p->pdo & 0x3ffu) * 10u;
        snprintf(contract, sizeof(contract), "fixed %u mV %u mA", mv, ma);
    } else {
        snprintf(contract, sizeof(contract), "type=%u",
                (unsigned)((p->pdo >> 30) & 3u));
    }
    char buf[320];
    snprintf(buf, sizeof(buf),
            "magsafe: %s mode=%.4s vid=%04x plugged=%d source=%d "
            "pd_status=0x%02x power_status=0x%04x sys_pwr=%u\n"
            "  pdo=0x%08x rdo=0x%08x (%s) fw=0x%08x partner=0x%08x:%08x\n",
            p->label ? p->label : "MagSafe 3", p->mode, p->vid,
            (p->status & BSP_USBPD_STATUS_PLUG) ? 1 : 0,
            (p->status & BSP_USBPD_STATUS_PORTROLE) ? 1 : 0,
            p->pd_status, p->power_status, p->system_power_state,
            p->pdo, p->rdo, contract, p->fw_version,
            p->partner_product, p->partner_vdo[0]);
    return dup_text(buf);
}

static void power_charge_policy_save(const char* policy) {
    int fd = open("/tmp/powerd.charge", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[32];
    int n = snprintf(b, sizeof(b), "%s\n", policy);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static void power_charge_policy_step_locked(smc_dev_t* smc) {
    if (_sw_charge_limit <= 0 || !_batt.present)
        return;
    u32 probe32 = 0;
    u8 probe8 = 0;
    bool has_te = smc_read_u32(smc, SMC_KEY_CHTE, &probe32) == 0;
    bool has_0c = smc_read_u8(smc, SMC_KEY_CH0C, &probe8) == 0;
    if (!has_te && !has_0c)
        return;
    int low = _sw_charge_limit - 5;
    if (low < 5)
        low = 5;
    if (!_sw_charge_inhibited && _batt.percent >= _sw_charge_limit) {
        int r = has_te ? smc_write_u32(smc, SMC_KEY_CHTE, 1)
                       : smc_write_flag(smc, SMC_KEY_CH0C, true);
        if (r == 0) {
            _sw_charge_inhibited = 1;
            klog("powerd: sw charge limit %d%% reached (%d%%), inhibiting\n",
                    _sw_charge_limit, _batt.percent);
        }
    } else if (_sw_charge_inhibited && _batt.percent <= low) {
        int r = has_te ? smc_write_u32(smc, SMC_KEY_CHTE, 0)
                       : smc_write_flag(smc, SMC_KEY_CH0C, false);
        if (r == 0) {
            _sw_charge_inhibited = 0;
            klog("powerd: sw charge limit resumed (%d%% <= %d%%)\n",
                    _batt.percent, low);
        }
    }
}

static char* power_charge_limit_locked(smc_dev_t* smc, const char* arg) {
    if (arg == NULL)
        return dup_text("usage: charge limit <0|10..100>\n");

    int pct = atoi(arg);
    if (pct < 0)
        pct = 0;
    if (pct > 100)
        pct = 100;
    if (pct > 0 && pct < CHLS_MIN_END_THRESHOLD)
        pct = CHLS_MIN_END_THRESHOLD;

    char savebuf[24];
    snprintf(savebuf, sizeof(savebuf),
            (pct == 0 || pct >= 100) ? "auto" : "limit %d", pct);

    u16 chls = 0;
    if (smc_read_u16(smc, SMC_KEY_CHLS, &chls) == 0) {
        _sw_charge_limit = 0;
        _sw_charge_inhibited = 0;
        u32 probe32 = 0;
        u8 probe8 = 0;
        bool has_te = smc_read_u32(smc, SMC_KEY_CHTE, &probe32) == 0;
        bool has_0c = smc_read_u8(smc, SMC_KEY_CH0C, &probe8) == 0;
        if (!has_te && !has_0c && (chls & CHLS_HOLD)) {
            _chls_user_limit = (pct > 0 && pct < 100) ? pct : 0;
            power_charge_policy_save(savebuf);
            char buf[96];
            snprintf(buf, sizeof(buf),
                    "charge: limit %d deferred until CHLS hold ends\n", pct);
            return dup_text(buf);
        }
        u16 value = 0;
        if (pct > 0 && pct < 100)
            value = (u16)((chls & CHLS_FORCE_DISCHARGE) | (u16)pct);
        int r = smc_write_u16(smc, SMC_KEY_CHLS, value);
        if (r != 0)
            return dup_text("charge: failed to write CHLS\n");
        power_charge_policy_save(savebuf);
        char buf[80];
        if (pct >= 100 || pct == 0)
            snprintf(buf, sizeof(buf), "charge: limit off (CHLS=0x%x)\n",
                    (unsigned)value);
        else
            snprintf(buf, sizeof(buf), "charge: limit %d (CHLS=0x%x)\n",
                    pct, (unsigned)value);
        return dup_text(buf);
    }

    bool chwa = false;
    if (smc_read_flag(smc, SMC_KEY_CHWA, &chwa) == 0) {
        _sw_charge_limit = 0;
        _sw_charge_inhibited = 0;
        int limited = (pct > 0 && pct <= CHWA_END_MIDPOINT);
        int r = smc_write_flag(smc, SMC_KEY_CHWA, limited != 0);
        if (r != 0)
            return dup_text("charge: failed to write CHWA\n");
        power_charge_policy_save(savebuf);
        return dup_text(limited ?
                "charge: fixed 80% limit enabled (CHWA=1)\n" :
                "charge: limit off (CHWA=0)\n");
    }

    /* Software hysteresis fallback when SMC lacks CHLS/CHWA but has CHTE/CH0C. */
    u32 probe32 = 0;
    u8 probe8 = 0;
    bool has_te = smc_read_u32(smc, SMC_KEY_CHTE, &probe32) == 0;
    bool has_0c = smc_read_u8(smc, SMC_KEY_CH0C, &probe8) == 0;
    if (has_te || has_0c) {
        if (pct == 0 || pct >= 100) {
            _sw_charge_limit = 0;
            _sw_charge_inhibited = 0;
            if (has_te) (void)smc_write_u32(smc, SMC_KEY_CHTE, 0);
            else (void)smc_write_flag(smc, SMC_KEY_CH0C, false);
            power_charge_policy_save("auto");
            return dup_text("charge: sw limit off\n");
        }
        _sw_charge_limit = pct;
        _sw_charge_inhibited = 0;
        power_charge_policy_save(savebuf);
        power_battery_refresh_locked(1);
        power_charge_policy_step_locked(smc);
        char buf[80];
        snprintf(buf, sizeof(buf), "charge: sw limit %d%% enabled\n", pct);
        return dup_text(buf);
    }
    return dup_text("charge: no CHLS/CHWA/inhibit limit keys\n");
}

static int power_inflow_on(smc_dev_t* smc) {
    int err = 0;
    u8 v = 0;
    if (smc_read_u8(smc, SMC_KEY_CHIE, &v) == 0) {
        int r = smc_write_u8(smc, SMC_KEY_CHIE, 0);
        if (r < 0)
            err = r;
    }
    if (smc_read_u8(smc, SMC_KEY_CH0I, &v) == 0) {
        int r = smc_write_flag(smc, SMC_KEY_CH0I, false);
        if (r < 0 && err == 0)
            err = r;
    } else if (smc_read_u8(smc, SMC_KEY_CH0J, &v) == 0) {
        int r = smc_write_u8(smc, SMC_KEY_CH0J, 0);
        if (r < 0 && err == 0)
            err = r;
    }
    return err;
}

static char* power_charge_ctl_locked(smc_dev_t* smc, const char* mode,
        const char* arg) {
    u32 chte = 0, ch0r = 0;
    u8 ch0c = 0, ch0i = 0, ch0j = 0, chie = 0;
    u16 chls = 0;
    bool has_te = smc_read_u32(smc, SMC_KEY_CHTE, &chte) == 0;
    bool has_0c = smc_read_u8(smc, SMC_KEY_CH0C, &ch0c) == 0;
    bool has_0i = smc_read_u8(smc, SMC_KEY_CH0I, &ch0i) == 0;
    bool has_0j = !has_0i && smc_read_u8(smc, SMC_KEY_CH0J, &ch0j) == 0;
    bool has_chie = smc_read_u8(smc, SMC_KEY_CHIE, &chie) == 0;
    bool has_ch0r = smc_read_u32(smc, SMC_KEY_CH0R, &ch0r) == 0;
    bool has_chls = smc_read_u16(smc, SMC_KEY_CHLS, &chls) == 0;
    bool holds = !has_te && !has_0c && has_chls && (chls & CHLS_HOLD);
    int discharge_on = (has_0i && (ch0i & CH0I_INFLOW_OFF)) ||
            (has_chie && (chie & CHIE_INFLOW_OFF)) ||
            (!has_0i && has_0j && has_ch0r && (ch0r & CH0R_NOAC_CH0J));
    if (mode != NULL && strcmp(mode, "limit") == 0)
        return power_charge_limit_locked(smc, arg);
    if (mode == NULL || strcmp(mode, "status") == 0) {
        char buf[320];
        snprintf(buf, sizeof(buf),
                "charge: chte=%s(0x%x) ch0c=%s(0x%02x) ch0i=%s(0x%02x) "
                "ch0j=%s(0x%02x) chie=%s(0x%02x) chls=%s(0x%04x) "
                "inhibit=%d discharge=%d\n",
                has_te ? "yes" : "no", (unsigned)chte,
                has_0c ? "yes" : "no", (unsigned)ch0c,
                has_0i ? "yes" : "no", (unsigned)ch0i,
                has_0j ? "yes" : "no", (unsigned)ch0j,
                has_chie ? "yes" : "no", (unsigned)chie,
                has_chls ? "yes" : "no", (unsigned)chls,
                (has_te && chte != 0) || (has_0c && (ch0c & 1u)) ||
                    (holds && !(chls & CHLS_FORCE_DISCHARGE)),
                discharge_on);
        return dup_text(buf);
    }
    if (strcmp(mode, "auto") == 0) {
        int r = 0;
        _sw_charge_limit = 0;
        _sw_charge_inhibited = 0;
        if (has_chie)
            r |= smc_write_u8(smc, SMC_KEY_CHIE, 0);
        if (has_0i)
            r |= smc_write_flag(smc, SMC_KEY_CH0I, false);
        else if (has_0j)
            r |= smc_write_u8(smc, SMC_KEY_CH0J, 0);
        if (has_te)
            r |= smc_write_u32(smc, SMC_KEY_CHTE, 0);
        else if (has_0c)
            r |= smc_write_flag(smc, SMC_KEY_CH0C, false);
        (void)smc_write_flag(smc, SMC_KEY_CH0K, false);
        (void)smc_write_flag(smc, SMC_KEY_CH0B, false);
        if (r == 0 && has_chls) {
            u16 value = chls;
            if (holds) {
                value = (u16)((value & ~(CHLS_HOLD | CHLS_LIMIT_MASK)) |
                        (_chls_user_limit & CHLS_LIMIT_MASK));
            }
            value &= (u16)~CHLS_FORCE_DISCHARGE;
            r |= smc_write_u16(smc, SMC_KEY_CHLS, value);
        }
        if (r != 0)
            return dup_text("charge: failed to set auto\n");
        power_charge_policy_save("auto");
        return dup_text("charge: auto\n");
    }
    if (strcmp(mode, "inhibit") == 0) {
        int r;
        _sw_charge_limit = 0;
        _sw_charge_inhibited = 0;
        if (has_te || has_0c || has_chls)
            (void)power_inflow_on(smc);
        if (has_te)
            r = smc_write_u32(smc, SMC_KEY_CHTE, 1);
        else if (has_0c)
            r = smc_write_flag(smc, SMC_KEY_CH0C, true);
        else if (has_chls) {
            if (!(chls & CHLS_HOLD))
                _chls_user_limit = chls & CHLS_LIMIT_MASK;
            r = smc_write_u16(smc, SMC_KEY_CHLS,
                    CHLS_HOLD | CHLS_MIN_END_THRESHOLD);
        } else
            return dup_text("charge: inhibit not supported by SMC keys\n");
        if (r == 0)
            power_charge_policy_save("inhibit");
        return dup_text(r == 0 ? "charge: inhibit enabled\n"
                : "charge: failed to inhibit charge\n");
    }
    if (strcmp(mode, "discharge") == 0) {
        int r = 0;
        _sw_charge_limit = 0;
        _sw_charge_inhibited = 0;
        if (has_chie) {
            if (has_0i)
                r |= smc_write_u8(smc, SMC_KEY_CH0I, 0);
            else if (has_0j)
                r |= smc_write_u8(smc, SMC_KEY_CH0J, 0);
            if (r == 0)
                r = smc_write_u8(smc, SMC_KEY_CHIE, CHIE_INFLOW_OFF);
        } else if (has_0i) {
            r = smc_write_flag(smc, SMC_KEY_CH0I, true);
        } else if (has_0j) {
            r = smc_write_u8(smc, SMC_KEY_CH0J, CH0J_INFLOW_OFF);
        } else {
            return dup_text("charge: force-discharge not supported\n");
        }
        if (r == 0)
            power_charge_policy_save("discharge");
        return dup_text(r == 0 ? "charge: force-discharge enabled\n"
                : "charge: failed to enable force-discharge\n");
    }
    return dup_text("usage: devcmd /dev/power0 charge [status|auto|inhibit|discharge|limit N]\n");
}

static char* power_charge_ctl(const char* mode, const char* arg) {
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("charge: SMC init failed\n");
    }
    char* ret = power_charge_ctl_locked(smc, mode, arg);
    pthread_mutex_unlock(&_power_smc_lock);
    return ret;
}

static void power_lid_refresh_locked(int force) {
    uint64_t now = kernel_tic_ms(0);
    if (!force && _lid_refresh_ms != 0 &&
            now - _lid_refresh_ms < 250ULL)
        return;
    _lid_refresh_ms = now;
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL)
        return;
    u8 msld = 0;
    if (smc_read_u8(smc, SMC_KEY_MSLD, &msld) != 0)
        return;
    int closed = msld ? 1 : 0;
    if (closed != _lid_closed) {
        klog("powerd: lid %s (MSLD=%u)\n",
                closed ? "closed" : "open", (unsigned)msld);
        _lid_closed = closed;
        _sleep_pending = closed ? 1 : 0;
    }
    u32 bheld = 0;
    if (smc_read_u32(smc, SMC_KEY_bHLD, &bheld) != 0)
        return;
    int down = (bheld & 1u) != 0;
    if (down && !_key_down) {
        _key_down = 1;
        _key_down_ms = now;
        _key_shutdown_sent = 0;
    } else if (!down && _key_down) {
        _key_down = 0;
        _key_shutdown_sent = 0;
    } else if (down && _key_down && !_key_shutdown_sent &&
            now - _key_down_ms >= 3000ULL) {
        _key_shutdown_sent = 1;
        _power_shutdown_req = 1;
    }
}

static void power_lid_refresh(int force) {
    pthread_mutex_lock(&_power_smc_lock);
    power_lid_refresh_locked(force);
    pthread_mutex_unlock(&_power_smc_lock);
}

static char* power_lid_status(void) {
    pthread_mutex_lock(&_power_smc_lock);
    power_lid_refresh_locked(1);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("lid: SMC init failed\n");
    }
    u8 msld = 0;
    u32 bheld = 0;
    int r_lid = smc_read_u8(smc, SMC_KEY_MSLD, &msld);
    int r_btn = smc_read_u32(smc, SMC_KEY_bHLD, &bheld);
    pthread_mutex_unlock(&_power_smc_lock);
    char buf[160];
    snprintf(buf, sizeof(buf),
            "lid: state=%s msld=%d button=%d bHLD=0x%08x\n",
            r_lid == 0 ? (msld ? "closed" : "open") : "unknown",
            r_lid == 0 ? (int)msld : -1,
            r_btn == 0 ? (int)(bheld & 1u) : -1,
            (unsigned)bheld);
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

/* Keep the loader's WD1 guard alive: if EwokOS ever wedges or a driver hangs,
 * powerd stops pinging and the SoC resets into the default EwokOS boot path. */
static void power_wdt_guard_ping(void) {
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

static void power_wdt_guard_start(void) {
    if (power_is_qemu_variant())
        return; /* QEMU test variant: no WD1 guard armed */
    ewokos_addr_t r = syscall3(SYS_MEM_MAP, (ewokos_addr_t)POWER_WDT_VA,
            (ewokos_addr_t)APPLE_M4_WDT_PHYS,
            (ewokos_addr_t)APPLE_M4_WDT_SIZE);
    if (r != (ewokos_addr_t)POWER_WDT_VA)
        return;
    _wdt_regs = (volatile uint32_t*)(uintptr_t)POWER_WDT_VA;
    power_wdt_guard_ping();
    slog("apple-m4 powerd: WD1 guard mapped, pinging\n");
}

static volatile int _reboot_pending;

static void power_charge_policy_restore(void) {
    if (_charge_policy_loaded || power_is_qemu_variant())
        return;
    _charge_policy_loaded = 1;
    int fd = open("/tmp/powerd.charge", O_RDONLY);
    if (fd < 0)
        return;
    char b[32];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return;
    char cmd[16] = { 0 }, arg[16] = { 0 };
    int got = sscanf(b, "%15s %15s", cmd, arg);
    if (got >= 1) {
        char* r = power_charge_ctl(cmd, got >= 2 ? arg : NULL);
        if (r != NULL) {
            klog("powerd: restored %s", r);
            free(r);
        }
    }
}

static int power_loop_step(vdevice_t* dev, void* p) {
    (void)dev; (void)p;
    if (_reboot_pending) {
        proc_block_timeout(0, 250000);
        return 0;
    }
    /* Keep the loader's WD1 guard suppressed from startup; if EwokOS wedges
     * or a driver hangs, pings stop and the SoC resets into EwokOS. */
    power_wdt_guard_ping();
    (void)power_wake_reason_status(0);
    power_charge_policy_restore();
    power_critical_refresh(0);
    power_fan_refresh(0);
    if (_power_shutdown_req) {
        _power_shutdown_req = 0;
        _reboot_pending = 1;
        sync();
        char* r = power_shutdown();
        if (r != NULL) {
            klog("powerd: %s", r);
            free(r);
        }
        return 0;
    }
    power_magsafe_refresh(0);
    power_lid_refresh(0);
    if (_sleep_pending >= 0) {
        int sleep = _sleep_pending;
        _sleep_pending = -1;
        power_set_sleep(sleep, sleep ? "lid/button" : "lid/button");
    }
    proc_block_timeout(0, 250000); /* 250ms lid/power-key poll */
    return 0;
}

static char* power_reboot(void) {
    _reboot_pending = 1;
    pthread_mutex_lock(&_power_smc_lock);
    if (_smc_handle != NULL && _fan.hw_manual)
        (void)power_fan_set_hw_locked(_smc_handle, 0, 0.0f);
    pthread_mutex_unlock(&_power_smc_lock);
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
    sync();
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("shutdown: SMC/RTKit init failed\n");
    }
    if (_fan.hw_manual)
        (void)power_fan_set_hw_locked(smc, 0, 0.0f);
    /* Match apple_smc_enter_atomic(): stop SMC notifications before poweroff. */
    (void)smc_write_flag(smc, 0x4e544150u /* NTAP */, false);
    /* Linux macsmc-reboot: MBSE = offw prepares Mac mini LED/power off,
     * then MBSE = off1 actually powers the PMU off. */
    int r = smc_write_u32(smc, 0x4d425345u /* MBSE */,
            0x6f666677u /* offw */);
    power_pmu_prepare_shutdown();
    if (r == 0) {
        for (int i = 0; i < 3; i++) {
            r = smc_write_u32(smc, 0x4d425345u /* MBSE */,
                    0x6f666631u /* off1 */);
            if (r == 0)
                break;
            usleep(100000);
        }
    }
    pthread_mutex_unlock(&_power_smc_lock);
    if (r != 0)
        return dup_text("shutdown: SMC MBSE write failed\n");
    sleep(1);
    return dup_text("shutdown: SMC did not power off\n");
}


static int smc_hex_byte(const char* p, u8* out) {
    int hi = -1, lo = -1;
    for (int i = 0; i < 2; i++) {
        char c = p[i];
        int v;
        if (c >= '0' && c <= '9') v = c - '0';
        else if (c >= 'a' && c <= 'f') v = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') v = c - 'A' + 10;
        else return -1;
        if (i == 0) hi = v; else lo = v;
    }
    *out = (u8)((hi << 4) | lo);
    return 0;
}

static char* power_smc_raw_cmd(int argc, char** argv) {
    if (argc < 4 || argv == NULL)
        return dup_text("usage: smc read KEY SIZE | smc write KEY HEX\n");
    unsigned long key = strtoul(argv[2] != NULL ? argv[2] : "", NULL, 16);
    if (key == 0 || key > 0xffffffffUL)
        return dup_text("err invalid key\n");
    pthread_mutex_lock(&_power_smc_lock);
    smc_dev_t* smc = power_smc_get();
    if (smc == NULL) {
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text("err SMC init failed\n");
    }
    if (strcmp(argv[1], "read") == 0) {
        int size = atoi(argv[3] != NULL ? argv[3] : "0");
        if (size <= 0 || size > 255) {
            pthread_mutex_unlock(&_power_smc_lock);
            return dup_text("err invalid size\n");
        }
        u8 buf[256];
        memset(buf, 0, sizeof(buf));
        int n = smc_read(smc, (u32)key, buf, (u32)size);
        pthread_mutex_unlock(&_power_smc_lock);
        if (n <= 0)
            return dup_text("err read failed\n");
        char* out = (char*)malloc((size_t)n * 2 + 8);
        if (out == NULL)
            return dup_text("err out of memory\n");
        int off = snprintf(out, 8, "ok ");
        for (int i = 0; i < n; i++)
            off += snprintf(out + off, 3, "%02x", buf[i]);
        out[off] = 0;
        return out;
    }
    if (strcmp(argv[1], "write") == 0) {
        const char* hex = argv[3] != NULL ? argv[3] : "";
        size_t hlen = strlen(hex);
        if (hlen == 0 || (hlen & 1u) != 0 || hlen / 2 > 255) {
            pthread_mutex_unlock(&_power_smc_lock);
            return dup_text("err invalid data\n");
        }
        size_t len = hlen / 2;
        u8 buf[256];
        for (size_t i = 0; i < len; i++) {
            if (smc_hex_byte(hex + i * 2, &buf[i]) != 0) {
                pthread_mutex_unlock(&_power_smc_lock);
                return dup_text("err invalid hex\n");
            }
        }
        int r = smc_write(smc, (u32)key, buf, (u32)len);
        pthread_mutex_unlock(&_power_smc_lock);
        return dup_text(r == 0 ? "ok\n" : "err write failed\n");
    }
    pthread_mutex_unlock(&_power_smc_lock);
    return dup_text("usage: smc read KEY SIZE | smc write KEY HEX\n");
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
    if (strcmp(argv[0], "rails") == 0)
        return power_smc_rails();
    if (strcmp(argv[0], "fan") == 0)
        return power_fan_ctl(argc > 1 ? argv[1] : NULL,
                argc > 2 ? argv[2] : NULL);
    if (strcmp(argv[0], "battery") == 0)
        return power_battery_status();
    if (strcmp(argv[0], "magsafe") == 0)
        return power_magsafe_status();
    if (strcmp(argv[0], "smc") == 0)
        return power_smc_raw_cmd(argc, argv);
    if (strcmp(argv[0], "charge") == 0)
        return power_charge_ctl(argc > 1 ? argv[1] : NULL,
                argc > 2 ? argv[2] : NULL);
    if (strcmp(argv[0], "lid") == 0)
        return power_lid_status();
    if (strcmp(argv[0], "wakereason") == 0) {
        char* r = power_wake_reason_status(1);
        return r ? r : dup_text("wakereason: record unavailable\n");
    }
    if (strcmp(argv[0], "sleep") == 0 || strcmp(argv[0], "wake") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("sleep/wake: permission denied\n");
        int want = strcmp(argv[0], "sleep") == 0;
        power_set_sleep(want, "devcmd");
        return dup_text(want ? "sleeping\n" : "awake\n");
    }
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
    slog("apple-m4 powerd: minimal daemon on %s (wd1 reboot)\n", mnt_point);
    power_wdt_guard_start();
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.cmd = power_dev_cmd;
    dev.loop_step = power_loop_step;
    dev.loop_step_threaded = true;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}
