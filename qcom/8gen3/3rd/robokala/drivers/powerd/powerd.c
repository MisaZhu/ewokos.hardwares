/*
 * powerd.c - the single power daemon for the Robo & Kala TW220
 * (Qualcomm SC8280XP).  Owns everything power-related on this board:
 *
 *  - battery status on /dev/power0, the same 3-byte protocol as the
 *    uConsole powerd, consumed by statusbar's PowerInfo widget:
 *      byte0 = battery present, byte1 = charging, byte2 = capacity percent.
 *    The hardware side lives in power_pmu.c: read-only SMB5 charger
 *    status and fuel-gauge registers over SPMI, with the real capacity
 *    preferred from the ADSP firmware battery manager (PMIC GLINK
 *    battmgr, see battmgr_wire.h).  If the board has no charger PMIC
 *    (EC-managed battery) the device still starts and simply reports
 *    [0,0,0], which hides the battery widget;
 *  - the PMIC PON power key (power_key.c, read-only KPDPWR status, the
 *    same signal Linux's pm8941-pwrkey reports): a short press toggles
 *    display sleep/wake through xserverd's "sleep"/"wake" dev commands,
 *    and holding the key for 3 seconds requests PSCI SYSTEM_OFF;
 *  - the keyboard/lid hall sensor (power_lid.c, TLMM GPIO 107,
 *    active-low - the pad the mainline TW220 DTS wires to SW_LID):
 *    folding the keyboard onto the panel sleeps the display, opening
 *    it wakes it again.
 *
 * The key and the lid are polled on a 50 ms tick, the battery once a
 * second on the same tick.  Sleep fans out best-effort to the whole board:
 * xserverd pauses compositing/input, the AMOLED panel enters DSI sleep-in,
 * the GPU drops into GMU IFPC, Wi-Fi enables STA power-save (link kept),
 * the touch IC is powered off, the NVMe disk is commanded into its sleep
 * state, both CPU clusters drop to their lowest EPSS frequency/voltage
 * row (power_cpufreq.c), and (unless disarmed, see _cpu_sleep_armed)
 * the secondary CPU cores power down via PSCI CPU_SUSPEND.  The disk is
 * re-commanded into that state on every 10 s sleep tick, because any I/O
 * wakes it and it would otherwise sit in PS0 for the rest of the sleep
 * (see disk_resleep_step).  There is no
 * suspend-to-RAM door on this WoA firmware, so
 * core 0 keeps running the tick and the polled wake sources while the
 * screen is dark - at the floor frequency.  Both wake sources are polled
 * independently of xserverd,
 * so they always wake; they share one sleep state, so a power-key press can
 * wake a lid-closed device and only a real lid transition changes the state
 * afterwards.
 *
 * dev commands: help / status / reboot / shutdown (the last two
 * root-gated PSCI requests), plus cpusleep / sleep / wake for the
 * sleep path.  Bring-up modes: --dump/--probe/--sample/
 * --mapall/--seed/--read (battery, read-only) and --key/--lid (live
 * input monitors).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/proc.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>

#include <qcom8gen3_npu.h>

#include "power_cpufreq.h"
#include "power_key.h"
#include "power_lid.h"
#include "power_pmu.h"
#include "power_screen.h"

/* 50 ms gives the 3 s long-press measurement ~1.7% resolution and a
 * short press is recognized within one tick of the release. */
#define KEY_POLL_US        50000U
/* Asleep, the key/hall poll drops to 200ms so this core can stay PSCI-parked
 * between polls (the kernel re-park sweep is 20ms; a 50ms poll keeps it
 * powered in WFI). The power key and lid are the wake sources, so they are
 * still polled -- a press is just recognized up to 200ms later. */
#define KEY_POLL_SLEEP_US  200000U
#define KEY_LONG_PRESS_MS  3000U
/* Releases shorter than this are glitches, not presses (the PON hardware
 * debounce is ~15 ms; this is the software guard on top of it). */
#define KEY_MIN_PRESS_MS   100U
/* The hall level must hold this long before a lid transition is acted
 * on: attaching/folding the keyboard bounces the magnet past the sensor
 * for a few ticks, and each bounce must not toggle the display. */
#define LID_DEBOUNCE_MS    200U
/* Battery sampling period in loop ticks (20 * 50 ms = 1 s). */
#define BATTERY_TICKS      20U
/* Asleep nobody reads the gauge, so stretch the battery period to 10 s
 * (200 * 50 ms) to cut the ADSP battmgr door wakes on core 0.  A fresh
 * sample is forced on wake (see power_set_sleep) so the capacity shown
 * after opening the lid is never stale. */
#define BATTERY_SLEEP_TICKS 200U

static power_sample_t _sample;
static unsigned _tick;

/* Power-key state machine.  _key_ignore discards a press that was already
 * down when powerd started (the boot press) and re-arms on release;
 * it also latches after a long press whose SYSTEM_OFF unexpectedly
 * returned, so a failed off cannot re-fire every tick. */
static bool _key_armed;
static bool _key_down;
static bool _key_ignore;
static uint64_t _key_down_ms;
static bool _sleeping;
static bool _cpu_sleep;   /* kernel secondary-core PSCI CPU_SUSPEND gate */
/* Secondary-core power-down during board sleep is armed by default.  A
 * powered-down core wakes on the same interrupts as a core in WFI, so it
 * changes the idle depth of cores 1..7 and nothing else; core 0 never
 * suspends and keeps the tick and the polled key/lid.  While armed every
 * sleep turns the kernel gate on LAST and every wake turns it off FIRST.
 * `cpusleep off` disarms (plain WFI idle) until `cpusleep on` or the next
 * boot. */
static bool _cpu_sleep_armed = true;

/* Screen preferences (devcmd "screen"): persisted in /etc/powerd.screen and
 * read for the auto screen-off timeout and the panel brightness.  Brightness
 * is only deferred when set while the panel is asleep, so a statusbar or
 * prior wake brightness is never stomped on every wake. */
static power_screen_conf_t _screen_conf;
static bool _brightness_pending;
/* Wall-clock tic (ms) the screen last became awake.  Auto-off uses
 * min(xserver input idle, now - _awake_since_ms): waking with the power key
 * or lid does not go through the X server, so xserverd's last-input stamp
 * can be much older than the awake episode. */
static uint64_t _awake_since_ms;

/* Sleep-leg attribution mask.  A set bit means that leg is SKIPPED
 * entirely: it is neither put to sleep nor woken, so it stays in whatever
 * state it was already in for the whole cycle.  This exists only to
 * attribute standby drain one leg at a time - with every bit clear (the
 * default) the fan-out behaves exactly as before.  See the `legs` verb. */
#define LEG_X        (1u << 0)   /* /dev/x     compositor + input pause */
#define LEG_DISP     (1u << 1)   /* /dev/disp0 panel DSI sleep-in      */
#define LEG_GPU      (1u << 2)   /* /dev/g2d   GMU IFPC hint           */
#define LEG_WLAN     (1u << 3)   /* /dev/wl0   STA power-save          */
#define LEG_NET      (1u << 4)   /* /dev/net0  poll throttle           */
#define LEG_BT       (1u << 5)   /* /dev/bt0   scan stop + throttle    */
#define LEG_USB      (1u << 6)   /* /dev/usb0  poll throttle           */
#define LEG_TTY      (1u << 7)   /* /dev/tty0  poll throttle           */
#define LEG_TOUCH    (1u << 8)   /* /dev/touch0 goodix IC rails off    */
#define LEG_DISK     (1u << 9)   /* "/"        NVMe PS4 + re-sleep leg  */
#define LEG_CPUFREQ  (1u << 10)  /* EPSS frequency floor               */
#define LEG_CPUSLEEP (1u << 11)  /* secondary-core PSCI CPU_SUSPEND    */
#define LEG_ALL      0x0fffu
static unsigned _leg_skip;

/* Disk re-sleep bookkeeping (see disk_resleep_step): both gate their log
 * line to the rising edge, so a disk that stays awake or a daemon that
 * stops replying cannot flood /dev/log. */
static bool _disk_awake_logged;
static bool _disk_err;

/* Opt-in sleep-drain logger (devcmd: battlog on|off, off by default).  Its
 * failure line is edge-gated like the disk ones above, so a missing ADSP door
 * cannot flood /dev/log. */
static bool _batt_log;
static bool _batt_log_err;

/* Lid (hall sensor) state machine.  _lid_closed is the last debounced
 * state; a level that differs from it must persist for LID_DEBOUNCE_MS
 * (_lid_pending/_lid_pending_ms) before it commits.  The first valid
 * read arms the machine and applies the boot state, so a device started
 * with the keyboard closed comes up asleep. */
static bool _lid_armed;
static bool _lid_closed;
static bool _lid_pending;
static uint64_t _lid_pending_ms;

/* Drive the whole-board sleep state.  "sleep" stops compositing (black
 * frame) and then parks each subsystem independently: the AMOLED panel
 * (DSI sleep-in), the GPU (GMU IFPC), Wi-Fi (STA power-save, link kept),
 * the touch IC (rails off) and finally the secondary CPU cores (PSCI
 * CPU_SUSPEND).  "wake" lights the display first (panel + compositor),
 * then restores the GPU, touch and Wi-Fi.  Every leg is
 * best-effort: a missing or unresponsive node is logged and never blocks
 * the others, so one failing subsystem cannot wedge the sleep/wake path.
 * powerd keeps its own state so the toggle still works when the X server
 * is not up (headless boot).  Shared by the power key and the lid so the
 * two sources never fight over _sleeping. */
static int power_send_cmd(const char* node, const char* cmd, const char* why) {
    char* ret = dev_cmd(node, cmd);
    if (ret == NULL) {
        slog("qcom8gen3 powerd: %s %s: no reply from %s\n", why, cmd, node);
        return 0;
    }
    free(ret);
    return 1;
}

/* A non-zero rc on enable means the kernel refused (it cannot resume a
 * core, or has no CPU_SUSPEND support): the gate is then still off. */
static void power_cpu_sleep(bool sleep, const char* why) {
    uint64_t ret = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_CPU_SLEEP,
            sleep ? 1 : 0, 0);
    _cpu_sleep = sleep && ret == 0;
    if (ret != 0)
        slog("qcom8gen3 powerd: %s cpu_sleep=%d rc=%d\n", why, sleep ? 1 : 0,
                (int)ret);
}

/* Re-issue the disable gate without touching _cpu_sleep: the kernel side
 * sends an IPI to every secondary core, which is the wake event for one
 * that is powered down and a no-op for the rest. */
static void power_cpu_kick(void) {
    (void)syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_CPU_SLEEP, 0, 0);
}

/* Secondary cores currently inside the suspend call.  An error (kernel
 * without the mask, non-SMP) reads as none. */
static unsigned power_cpu_parked_mask(void) {
    uint64_t mask = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_CPU_SLEEP_STATS,
            QCOM8GEN3_CPU_SLEEP_STATS_PARKED, 0);
    return mask <= 0xffu ? (unsigned)mask : 0;
}

/* Wake-only leg: a NULL reply means the 10 s kernel IPC timeout expired.
 * Re-issue the gate-off kick (harmless when no core is powered down) and
 * retry the leg ONCE; a second failure is logged and the remaining legs
 * still run (best-effort, one slow node cannot wedge wake). */
static void power_send_cmd_wake(const char* node, const char* why) {
    if (power_send_cmd(node, "wake", why))
        return;
    power_cpu_kick();
    power_send_cmd(node, "wake", why);
}

/* Masked variants of the two fan-out primitives.  A skipped leg is left
 * completely alone in BOTH directions, so the sleep and wake halves of a
 * cycle can never disagree about which state that subsystem is in. */
static void power_leg_cmd(unsigned bit, const char* node, const char* cmd,
        const char* why) {
    if (_leg_skip & bit) {
        slog("qcom8gen3 powerd: %s %s: skipped (legs mask)\n", why, node);
        return;
    }
    power_send_cmd(node, cmd, why);
}

static void power_leg_cmd_wake(unsigned bit, const char* node,
        const char* why) {
    if (_leg_skip & bit)
        return;
    power_send_cmd_wake(node, why);
}

/* Apply the persisted brightness to the panel.  fbdisplayd validates the
 * reply, so a sleeping panel or a failed DCS write is reported as failure
 * and the caller can retry on the next wake. */
static bool power_screen_push_brightness(const char* why) {
    char cmd[32];
    char* ret;
    bool ok;

    if (_screen_conf.brightness < 0)
        return true;
    snprintf(cmd, sizeof(cmd), "brightness %d", _screen_conf.brightness);
    ret = dev_cmd("/dev/disp0", cmd);
    if (ret == NULL) {
        slog("qcom8gen3 powerd: %s %s: no reply from /dev/disp0\n", why, cmd);
        return false;
    }
    ok = strstr(ret, "brightness=") != NULL;
    if (!ok)
        slog("qcom8gen3 powerd: %s %s rejected by /dev/disp0\n", why, cmd);
    free(ret);
    return ok;
}

static void power_set_sleep(bool sleep, const char* why) {
    const char* cmd = sleep ? "sleep" : "wake";
    bool parked = false;

    if (sleep == _sleeping)
        return;
    if (sleep) {
        power_leg_cmd(LEG_X, "/dev/x", cmd, why);
        power_leg_cmd(LEG_DISP, "/dev/disp0", cmd, why);
        power_leg_cmd(LEG_GPU, "/dev/g2d", cmd, why);
        power_leg_cmd(LEG_WLAN, "/dev/wl0", cmd, why);
        /* Host-side poll throttles: wlan's sleep only parks the radio, so
         * netd/btd/usbhostd must also drop their idle cadence (500ms) or
         * their 1-8ms polls keep bouncing their cores out of PSCI park.
         * Best-effort: an old initramfs usbhostd without the command just
         * logs no-reply. */
        power_leg_cmd(LEG_NET, "/dev/net0", cmd, why);
        power_leg_cmd(LEG_BT, "/dev/bt0", cmd, why);
        power_leg_cmd(LEG_USB, "/dev/usb0", cmd, why);
        /* The serial console daemon polls the RX FIFO at a 20ms ceiling,
         * which bounces its core out of PSCI park every sweep window; its
         * sleep leg drops to 500ms. Best-effort: boards without uartd just
         * log no-reply. */
        power_leg_cmd(LEG_TTY, "/dev/tty0", cmd, why);
        power_leg_cmd(LEG_TOUCH, "/dev/touch0", cmd, why);
        /* The NVMe disk has no power management of its own: this command
         * is the only thing that takes it out of PS0.  Sent after every
         * other leg so their sleep handlers cannot wake it again. */
        power_leg_cmd(LEG_DISK, "/", cmd, why);
        /* Floor the CPU frequency once the fan-out has run at full speed
         * and while every core is still online: core 0 never powers down,
         * so this is what it idles at for the whole sleep. */
        if (!(_leg_skip & LEG_CPUFREQ))
            power_cpufreq_sleep();
        /* Open the CPU gate LAST, once the fan-out above has gone quiet,
         * so the cores are not bounced in and out of power-down by it.
         * Disarmed (`cpusleep off`) leaves them in plain WFI idle. */
        if (_cpu_sleep_armed && !(_leg_skip & LEG_CPUSLEEP))
            power_cpu_sleep(true, why);
    } else {
        /* Wake the display FIRST: the panel and the compositor are the only
         * legs the user sees, so they must never queue behind a slow
         * subsystem (every dev_cmd is a blocking IPC with a 10 s kernel
         * timeout).  cpu_sleep(false) closes the gate and brings every
         * powered-down secondary back BEFORE any wake IPC goes out, so no
         * leg pays a core's resume latency; each leg additionally retries
         * once after a re-kick if it times out.  The GPU wake restores the
         * DCVS vote and proves the datapath with a selftest inside g2dd. */
        parked = _cpu_sleep;
        if (_cpu_sleep)
            power_cpu_sleep(false, why);
        /* Back to the pre-sleep frequency before any leg runs, so the
         * wake fan-out is not served at the sleep floor. */
        if (!(_leg_skip & LEG_CPUFREQ))
            power_cpufreq_wake();
        power_leg_cmd_wake(LEG_DISP, "/dev/disp0", why);
        if (_brightness_pending) {
            if (power_screen_push_brightness(why))
                _brightness_pending = false;
        }
        power_leg_cmd_wake(LEG_X, "/dev/x", why);
        power_leg_cmd_wake(LEG_DISK, "/", why);
        power_leg_cmd_wake(LEG_GPU, "/dev/g2d", why);
        power_leg_cmd_wake(LEG_TOUCH, "/dev/touch0", why);
        power_leg_cmd_wake(LEG_WLAN, "/dev/wl0", why);
        power_leg_cmd_wake(LEG_USB, "/dev/usb0", why);
        power_leg_cmd_wake(LEG_TTY, "/dev/tty0", why);
        power_leg_cmd_wake(LEG_BT, "/dev/bt0", why);
        power_leg_cmd_wake(LEG_NET, "/dev/net0", why);
    }
    _sleeping = sleep;
    /* Force a fresh battery sample on the first tick after EITHER
     * transition.  On wake the sleep period stretches the gauge to 10 s, so
     * without this the capacity shown right after opening the lid could be
     * up to 10 s stale.  On sleep it is a correctness requirement, not just
     * freshness: the asleep cadence advances _tick by 4 (200 ms / 50 ms) and
     * wraps at 200, so _tick's residue mod 4 is invariant for the whole
     * sleep.  Entering sleep on any of the 15 awake values that are not a
     * multiple of 4 would never reach 0 again, and neither the gauge nor
     * disk_resleep_step() would run until the next wake.  _sleeping only
     * ever changes here, so normalizing the counter at the transition makes
     * the 10 s period unconditional. */
    _tick = 0;
    if (!sleep)
        _awake_since_ms = kernel_tic_ms(0);
    /* The gate has been off since the first step of the wake, so a core
     * that is still inside the suspend call now did not come back on its
     * kick.  Kick again. */
    if (!sleep && parked) {
        unsigned stuck = power_cpu_parked_mask();
        if (stuck != 0) {
            slog("qcom8gen3 powerd: %s: cores 0x%02x still powered down, "
                    "re-kick\n", why, stuck);
            power_cpu_kick();
        }
    }
    slog("qcom8gen3 powerd: %s -> %s\n", why, cmd);
}

/* Auto screen-off: once per second while awake, ask xserverd how long ago
 * the last real input event landed.  The value is clamped by the current
 * awake episode so a wake that bypassed xserverd (power key/lid) still gets
 * a full timeout instead of re-sleeping immediately. */
static void power_screen_idle_step(void) {
    char* rep;
    unsigned long long idle_ms = 0;
    uint64_t now, awake, eff, limit;

    if (_sleeping || _screen_conf.autosleep_sec == 0U)
        return;
    rep = dev_cmd("/dev/x", "idle");
    if (rep == NULL)
        return;
    if (sscanf(rep, "idle_ms=%llu", &idle_ms) != 1) {
        free(rep);
        return;
    }
    free(rep);
    now = kernel_tic_ms(0);
    awake = now >= _awake_since_ms ? now - _awake_since_ms : 0;
    eff = (uint64_t)idle_ms < awake ? (uint64_t)idle_ms : awake;
    limit = (uint64_t)_screen_conf.autosleep_sec * 1000ULL;
    if (eff >= limit) {
        slog("qcom8gen3 powerd: auto sleep: idle %u s >= %u s\n",
                (unsigned)(eff / 1000ULL),
                (unsigned)_screen_conf.autosleep_sec);
        power_set_sleep(true, "auto idle timeout");
    }
}

/* Short press: toggle display sleep. */
static void power_key_sleep_toggle(void) {
    power_set_sleep(!_sleeping, "power key short press");
}

static void power_key_step(void) {
    int ks = power_key_state();
    uint64_t now;
    bool down;

    if (ks < 0)
        return;
    now = kernel_tic_ms(0);
    down = (ks != 0);
    if (!_key_armed) {
        _key_armed = true;
        _key_down = down;
        _key_ignore = down;
        _key_down_ms = now;
    }
    else if (down && !_key_down) {
        _key_down = true;
        _key_down_ms = now;
    }
    else if (!down && _key_down) {
        uint64_t held = now - _key_down_ms;

        _key_down = false;
        if (!_key_ignore && held >= KEY_MIN_PRESS_MS &&
                held < KEY_LONG_PRESS_MS)
            power_key_sleep_toggle();
        _key_ignore = false;
    }
    else if (down && _key_down && !_key_ignore &&
            now - _key_down_ms >= KEY_LONG_PRESS_MS) {
        slog("qcom8gen3 powerd: power key held %u ms -> shutdown\n",
                (unsigned)(now - _key_down_ms));
        _key_ignore = true;
        /* The long-press path cuts power with no further warning: flush
         * the persistent state (and anything else dirty) before PSCI
         * off.  A functioning PSCI path never returns. */
        sync();
        (void)syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_SYS_OFF, 0, 0);
    }
}

/* Poll the hall sensor and sleep on close / wake on open.  A read
 * failure keeps the previous state (never treated as a transition). */
static void lid_step(void) {
    int ls = power_lid_state();
    uint64_t now;
    bool closed;

    if (ls < 0)
        return;
    closed = (ls != 0);
    now = kernel_tic_ms(0);
    if (!_lid_armed) {
        _lid_armed = true;
        _lid_closed = closed;
        _lid_pending = closed;
        slog("qcom8gen3 powerd: lid %s at start\n",
                closed ? "closed" : "open");
        if (closed)
            power_set_sleep(true, "lid closed");
        return;
    }
    if (closed == _lid_closed) {
        _lid_pending = closed; /* bounce back: cancel the candidate */
        return;
    }
    if (closed != _lid_pending) {
        _lid_pending = closed;
        _lid_pending_ms = now;
        return;
    }
    if (now - _lid_pending_ms >= LID_DEBOUNCE_MS) {
        _lid_closed = closed;
        power_set_sleep(closed, closed ? "lid closed" : "lid opened");
    }
}

/* Keep the NVMe disk in its sleep state for the whole board sleep.  The
 * disk never changes power state by itself and nvme_wake() runs on every
 * I/O entry point, so a single access (an ssh login, a file write) leaves
 * it in PS0 - its sleep state is PS4 at 3 mW - until the next explicit
 * sleep command, i.e. for the rest of a long sleep.  Re-command it on the
 * 10 s sleep tick, which costs nothing while the disk is quiet: the report
 * is a pure in-memory format (no I/O, so the query itself cannot wake the
 * disk) and nvme_sleep() returns early when the disk is already asleep, so
 * no admin command is issued.  An ssh probe still wakes the disk again,
 * which is why the log line below is the only proof of a re-sleep. */
static void disk_resleep_step(void) {
    char* rep = dev_cmd("/", "apst");
    bool awake;

    if (rep == NULL) {
        if (!_disk_err) {
            slog("qcom8gen3 powerd: disk re-sleep: no reply from /\n");
            _disk_err = true;
        }
        return;
    }
    awake = strstr(rep, "disk awake") != NULL;
    free(rep);
    if (!awake) {
        _disk_err = false;
        _disk_awake_logged = false;
        return;
    }
    rep = dev_cmd("/", "sleep");
    if (rep == NULL || strstr(rep, "sleep: ok") == NULL) {
        if (!_disk_err) {
            slog("qcom8gen3 powerd: disk re-sleep failed\n");
            _disk_err = true;
        }
        free(rep);
        return;
    }
    free(rep);
    _disk_err = false;
    if (!_disk_awake_logged) {
        slog("qcom8gen3 powerd: disk was awake while asleep, re-commanded "
                "sleep\n");
        _disk_awake_logged = true;
    }
}

/* Log one battery telemetry sample per sleep window.  Deliberately reads the
 * kernel CACHE (force == false): power_pmu_sample() above already refreshed it
 * through the capacity door on this same tick, so this adds no ADSP round trip
 * and cannot perturb the very drain it is measuring.  What it does add is one
 * /dev/log line per 10 s window, which is why it is opt-in and off by
 * default. */
static void batt_log_step(void) {
    power_batt_telemetry_t t;

    if (power_pmu_batt_telemetry(&t, false) != 0) {
        if (!_batt_log_err) {
            slog("qcom8gen3 powerd: battlog: telemetry unavailable\n");
            _batt_log_err = true;
        }
        return;
    }
    _batt_log_err = false;
    slog("qcom8gen3 powerd: battlog rate=%dmW voltage=%umV temp=%u(0.01C) "
            "capacity=%u last_full=%u unit=%s state=0x%x source=%u\n",
            (int)t.rate_mw, (unsigned)t.voltage_mv,
            (unsigned)t.temperature, (unsigned)t.capacity,
            (unsigned)t.last_full,
            t.power_unit == 1U ? "mAh" : "mWh",
            (unsigned)t.batt_state, (unsigned)t.chg_source);
}

static int power_step(vdevice_t* dev, void* p) {
    (void)dev;
    (void)p;

    power_key_step();
    lid_step();
    /* Battery once a second awake, once every 10 s asleep; tick 0 samples
     * immediately at start and on wake.  power_pmu_sample() is safe even
     * when the SPMI init failed (it still tries the ADSP battmgr door and
     * zero-fills the rest).  _tick counts 50ms units so the battery period
     * holds at either poll cadence. */
    if (_tick == 0) {
        (void)power_pmu_sample(&_sample);
        /* Same 10 s window as the gauge, so this adds no core-0 wake of its
         * own and re-commands the disk at most once per window. */
        if (_sleeping) {
            if (!(_leg_skip & LEG_DISK))
                disk_resleep_step();
            if (_batt_log)
                batt_log_step();
        }
        else {
            power_screen_idle_step();
        }
    }
    /* Recompute the cadence AFTER the steps above: an auto-sleep triggered
     * from the idle check (or a key/lid transition) changes _sleeping and
     * resets _tick here, so the next increment must use the new period. */
    uint32_t poll_us = _sleeping ? KEY_POLL_SLEEP_US : KEY_POLL_US;
    uint32_t battery_ticks = _sleeping ? BATTERY_SLEEP_TICKS : BATTERY_TICKS;
    _tick = (_tick + poll_us / KEY_POLL_US) % battery_ticks;
    usleep(poll_us);
    return 0;
}

static int power_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)node;
    (void)offset;
    (void)p;

    /* The callers of this protocol read 3 bytes, but never write past the
     * caller's buffer when a shorter read was requested. */
    uint8_t data[3];
    int n = size < 3 ? size : 3;
    data[0] = _sample.battery ? 1 : 0;
    data[1] = _sample.charging ? 1 : 0;
    data[2] = _sample.capacity;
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
        "usage: dev.cmd /dev/power0 <cmd>\n"
        "  help      show this help\n"
        "  status    re-sample and show battery + key / lid / sleep state\n"
        "  reboot    request PSCI SYSTEM_RESET (root only)\n"
        "  shutdown  request PSCI SYSTEM_OFF (root only)\n"
        "  cpusleep on|off  arm/disarm secondary-core power-down during\n"
        "                   board sleep (root only, default on)\n"
        "  sleep|wake       manual full sleep/wake cycle (root only)\n"
        "  screen           show autosleep/brightness/sleep state\n"
        "  screen autosleep <sec>   idle timeout before auto screen-off\n"
        "                   (0 = never, default 300 s)\n"
        "  screen brightness <0-255> set and persist panel brightness\n"
        "  gpusleep|gpuwake GPU-only power hint to g2dd (root only)\n"
        "  telemetry raw ADSP battmgr BAT_STATUS/BAT_INFO fields, fresh read\n"
        "  battlog on|off    log one telemetry sample per 10 s sleep window\n"
        "                   (root only, default off)\n"
        "  legs [name...]    skip the named sleep legs entirely, so a\n"
        "                   standby-drain window can isolate them (root\n"
        "                   only; x disp gpu wlan net bt usb tty touch\n"
        "                   disk cpufreq cpusleep; off clears, no arg\n"
        "                   reports the current mask)\n"
        "sleep/wake fans out to /dev/x, /dev/disp0, /dev/g2d, /dev/wl0,\n"
        "  /dev/net0, /dev/bt0, /dev/usb0, /dev/tty0, /dev/touch0, the CPU\n"
        "  frequency floor and the kernel CPU-sleep gate (best-effort)\n"
        "power key: short press toggles display sleep/wake,\n"
        "           hold 3s requests PSCI SYSTEM_OFF\n"
        "keyboard lid: closed (hall sensor) sleeps the display,\n"
        "              opened wakes it\n");
}

/* Print the raw ADSP battmgr telemetry with every unit spelled out, so no
 * rescale has to be trusted.  rate is POWER (mW), not current, and is signed;
 * the one derived figure is labelled as derived.  Which sign means
 * discharging must be established on device, not assumed here. */
static char* power_telemetry(void) {
    power_batt_telemetry_t t;
    char buf[320];
    int off;

    if (power_pmu_batt_telemetry(&t, true) != 0)
        return dup_text("telemetry: unavailable (no ADSP battmgr door)\n");

    off = snprintf(buf, sizeof(buf),
            "rate=%dmW voltage=%umV temp=%u(0.01C) capacity=%u "
            "last_full=%u unit=%s state=0x%x source=%u",
            (int)t.rate_mw, (unsigned)t.voltage_mv,
            (unsigned)t.temperature, (unsigned)t.capacity,
            (unsigned)t.last_full,
            t.power_unit == 1U ? "mAh" : "mWh",
            (unsigned)t.batt_state, (unsigned)t.chg_source);
    if (off > 0 && (size_t)off < sizeof(buf)) {
        if (t.voltage_mv > 0U)
            snprintf(buf + off, sizeof(buf) - (size_t)off,
                    " derived_current=%dmA\n",
                    (int)((long long)t.rate_mw * 1000 /
                            (long long)t.voltage_mv));
        else
            snprintf(buf + off, sizeof(buf) - (size_t)off, "\n");
    }
    return dup_text(buf);
}

static char* power_status(void) {
    char buf[384];
    int off;
    const char* src;
    int k = power_key_state();
    int lid = power_lid_state();

    /* A status query re-samples so the reply reflects the live PMIC. */
    (void)power_pmu_sample(&_sample);
    switch (_sample.cap_src) {
    case CAP_SRC_BATTMGR:
        src = "battmgr (ADSP)";
        break;
    case CAP_SRC_CHARGER:
        src = "charger full";
        break;
    case CAP_SRC_FG:
        src = "fuel gauge";
        break;
    case CAP_SRC_REMEMBERED:
        src = "last known";
        break;
    default:
        src = "none";
        break;
    }
    if (_sample.vbat_valid) {
        off = snprintf(buf, sizeof(buf),
                "battery=%s charging=%s capacity=%u%% (%s) "
                "voltage=%d.%03dV chg_state=%u batif=%02x "
                "sid(chg=%d vbat=%d)\n",
                _sample.battery ? "yes" : "no",
                _sample.charging ? "yes" : "no",
                (unsigned)_sample.capacity, src,
                _sample.voltage_mv / 1000, _sample.voltage_mv % 1000,
                (unsigned)_sample.chgr_state, (unsigned)_sample.batif_sts,
                _sample.charger_sid, _sample.vbat_sid);
    } else if (_sample.capacity > 0) {
        /* Charger-derived or remembered capacity with no voltage
         * reading: the TW220's fuel gauge boots dormant. */
        off = snprintf(buf, sizeof(buf),
                "battery=%s charging=%s capacity=%u%% (%s) "
                "chg_state=%u batif=%02x sid(chg=%d vbat=%d)\n",
                _sample.battery ? "yes" : "no",
                _sample.charging ? "yes" : "no",
                (unsigned)_sample.capacity, src,
                (unsigned)_sample.chgr_state, (unsigned)_sample.batif_sts,
                _sample.charger_sid, _sample.vbat_sid);
    } else {
        off = snprintf(buf, sizeof(buf),
                "battery=%s charging=%s capacity=unknown "
                "chg_state=%u batif=%02x sid(chg=%d vbat=%d)\n",
                _sample.battery ? "yes" : "no",
                _sample.charging ? "yes" : "no",
                (unsigned)_sample.chgr_state, (unsigned)_sample.batif_sts,
                _sample.charger_sid, _sample.vbat_sid);
    }
    if (off > 0 && (size_t)off < sizeof(buf)) {
        /* Kernel-side proof of PSCI CPU_SUSPEND: bit N set = core N has
         * completed at least one real power-down/resume cycle.  >0xff means
         * the op is unsupported (non-SMP kernel) or the caller lacks root. */
        uint64_t resumed = syscall3(SYS_PLATFORM_CTL,
                QCOM8GEN3_NPU_CPU_SLEEP_STATS, QCOM8GEN3_CPU_SLEEP_STATS_RESUMED, 0);
        char resumed_txt[16];
        char freq_txt[24];
        power_cpufreq_status(freq_txt, sizeof(freq_txt));
        if (resumed <= 0xffu)
            snprintf(resumed_txt, sizeof(resumed_txt), "0x%02x",
                    (unsigned)resumed);
        else
            snprintf(resumed_txt, sizeof(resumed_txt), "n/a");
        snprintf(buf + off, sizeof(buf) - (size_t)off,
                "key=%s lid=%s sleeping=%s cpu_sleep=%s armed=%s "
                "cpu_resumed=%s cpufreq=%s autosleep=%u brightness=%d\n",
                k < 0 ? "none" : (k ? "down" : "up"),
                lid < 0 ? "none" : (lid ? "closed" : "open"),
                _sleeping ? "yes" : "no",
                _cpu_sleep ? "yes" : "no",
                _cpu_sleep_armed ? "yes" : "no",
                resumed_txt, freq_txt,
                (unsigned)_screen_conf.autosleep_sec,
                _screen_conf.brightness);
    }
    return dup_text(buf);
}

static char* power_reboot(void) {
    uint64_t ret = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_SYS_RESET, 0, 0);
    /* A functioning PSCI path never returns. */
    char buf[64];
    snprintf(buf, sizeof(buf), "reboot returned %llu\n",
            (unsigned long long)ret);
    return dup_text(buf);
}

static char* power_shutdown(void) {
    /* Cut power with no further warning: flush the persistent state file
     * (and anything else dirty) before PSCI off. */
    sync();
    uint64_t ret = syscall3(SYS_PLATFORM_CTL, QCOM8GEN3_NPU_SYS_OFF, 0, 0);
    /* A functioning PSCI path never returns. */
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
     * kernel still CAP_ROOT-gates the privileged doors itself. */
    return pinfo.uid <= 1;
}

/* Sleep-leg names accepted by the `legs` verb, in bit order. */
static const struct {
    const char* name;
    unsigned bit;
} _leg_names[] = {
    { "x",        LEG_X },
    { "disp",     LEG_DISP },
    { "gpu",      LEG_GPU },
    { "wlan",     LEG_WLAN },
    { "net",      LEG_NET },
    { "bt",       LEG_BT },
    { "usb",      LEG_USB },
    { "tty",      LEG_TTY },
    { "touch",    LEG_TOUCH },
    { "disk",     LEG_DISK },
    { "cpufreq",  LEG_CPUFREQ },
    { "cpusleep", LEG_CPUSLEEP },
};
#define LEG_NAME_COUNT (sizeof(_leg_names) / sizeof(_leg_names[0]))

/* Parse "disp", "disp,gpu" and "disp gpu" alike; "off"/"none" clears.  An
 * unknown name is logged and ignored rather than widening the mask, so a
 * typo can never quietly disable a leg during a measurement. */
static unsigned power_legs_parse(int n, const char* const* args) {
    unsigned mask = 0;
    bool clear = false;
    int i;

    for (i = 0; i < n; i++) {
        const char* p = args[i];
        while (*p != '\0') {
            char name[16];
            unsigned len = 0;
            unsigned j;
            bool found = false;

            while (*p == ',' || *p == ' ')
                p++;
            while (*p != '\0' && *p != ',' && *p != ' ' &&
                    len + 1 < sizeof(name))
                name[len++] = *p++;
            if (len == 0)
                break;
            name[len] = '\0';
            if (strcmp(name, "off") == 0 || strcmp(name, "none") == 0) {
                clear = true;
                continue;
            }
            for (j = 0; j < LEG_NAME_COUNT; j++) {
                if (strcmp(name, _leg_names[j].name) == 0) {
                    mask |= _leg_names[j].bit;
                    found = true;
                    break;
                }
            }
            if (!found)
                slog("qcom8gen3 powerd: legs: unknown leg '%s'\n", name);
        }
    }
    return clear ? 0u : mask;
}

static char* power_legs_report(void) {
    char buf[320];
    int off = snprintf(buf, sizeof(buf), "legs_skip=0x%03x", _leg_skip);
    unsigned j;

    for (j = 0; j < LEG_NAME_COUNT && off > 0 &&
            (size_t)off < sizeof(buf); j++) {
        if (_leg_skip & _leg_names[j].bit)
            off += snprintf(buf + off, sizeof(buf) - (size_t)off, " %s",
                    _leg_names[j].name);
    }
    if (off > 0 && (size_t)off < sizeof(buf))
        snprintf(buf + off, sizeof(buf) - (size_t)off, "%s\n",
                _leg_skip ? "" : " (none: full fan-out)");
    return dup_text(buf);
}

static int power_parse_u32(const char* s, uint32_t* out) {
    uint32_t v = 0;

    if (s == NULL || *s == '\0')
        return -1;
    while (*s != '\0') {
        if (*s < '0' || *s > '9')
            return -1;
        if (v > 429496729U)
            return -1;
        v = v * 10U + (uint32_t)(*s - '0');
        s++;
    }
    *out = v;
    return 0;
}

static int power_screen_live_brightness(void) {
    char* rep = dev_cmd("/dev/disp0", "brightness");
    int lv = -1;

    if (rep != NULL) {
        if (sscanf(rep, "brightness=%d", &lv) != 1)
            lv = -1;
        free(rep);
    }
    return lv;
}

static char* power_screen_status(void) {
    char buf[128];
    int lv = power_screen_live_brightness();

    if (lv < 0)
        lv = _screen_conf.brightness;
    snprintf(buf, sizeof(buf),
            "autosleep=%u brightness=%d sleeping=%s\n",
            (unsigned)_screen_conf.autosleep_sec, lv,
            _sleeping ? "yes" : "no");
    return dup_text(buf);
}

static char* power_screen_cmd(int argc, char** argv) {
    if (argc < 2 || strcmp(argv[1], "status") == 0)
        return power_screen_status();
    if (strcmp(argv[1], "autosleep") == 0) {
        uint32_t sec;
        char buf[48];

        if (argc < 3 || power_parse_u32(argv[2], &sec) != 0 ||
                sec > 86400U)
            return dup_text("usage: screen autosleep <0..86400 seconds>\n");
        _screen_conf.autosleep_sec = sec;
        _awake_since_ms = kernel_tic_ms(0);
        if (power_screen_save(&_screen_conf) != 0) {
            slog("qcom8gen3 powerd: screen config save failed\n");
            return dup_text("autosleep: save failed\n");
        }
        snprintf(buf, sizeof(buf), "autosleep=%u\n", (unsigned)sec);
        return dup_text(buf);
    }
    if (strcmp(argv[1], "brightness") == 0) {
        char buf[48];
        uint32_t lv;

        if (argc < 3)
            return power_screen_status();
        if (power_parse_u32(argv[2], &lv) != 0 || lv > 255U)
            return dup_text("usage: screen brightness <0..255>\n");
        _screen_conf.brightness = (int)lv;
        uint64_t save_failed = power_screen_save(&_screen_conf) != 0;
        if (save_failed)
            slog("qcom8gen3 powerd: screen config save failed\n");
        if (_sleeping) {
            _brightness_pending = true;
        }
        else if (!power_screen_push_brightness("devcmd")) {
            _brightness_pending = true;
            return dup_text("brightness: panel unavailable\n");
        }
        else {
            _brightness_pending = false;
        }
        if (save_failed)
            return dup_text("brightness: save failed\n");
        snprintf(buf, sizeof(buf), "brightness=%u\n", (unsigned)lv);
        return dup_text(buf);
    }
    return dup_text("usage: screen [status] | screen autosleep <sec> | "
            "screen brightness <0-255>\n");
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
    if (strcmp(argv[0], "telemetry") == 0)
        return power_telemetry();
    if (strcmp(argv[0], "screen") == 0)
        return power_screen_cmd(argc, argv);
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
    /* Arm/disarm secondary-core power-down for board sleep (default on;
     * see _cpu_sleep_armed).  Arming takes effect at the next sleep;
     * disarming also closes the gate now if the board is asleep.
     * Does not itself sleep/wake the display. */
    if (strcmp(argv[0], "cpusleep") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("cpusleep: permission denied\n");
        if (argc < 2 || (strcmp(argv[1], "on") != 0 &&
                strcmp(argv[1], "off") != 0))
            return dup_text("usage: cpusleep on|off\n");
        int on = strcmp(argv[1], "on") == 0;
        _cpu_sleep_armed = on;
        if (!on && _cpu_sleep)
            power_cpu_sleep(false, "devcmd cpusleep");
        return dup_text(on ? "cpu_sleep armed for the next sleep\n"
                           : "cpu_sleep disarmed\n");
    }
    /* Manual sleep/wake over the SAME power_set_sleep path the power key
     * and lid use, so an ssh harness can run full cycles without physical
     * access.  gpusleep/gpuwake only forward the GPU power hint to g2dd
     * (GPU-only isolation testing; no display/CPU fan-out). */
    if (strcmp(argv[0], "sleep") == 0 || strcmp(argv[0], "wake") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("sleep/wake: permission denied\n");
        int want = strcmp(argv[0], "sleep") == 0;
        power_set_sleep(want, "devcmd");
        return dup_text(_sleeping ? "sleeping\n" : "awake\n");
    }
    /* Opt-in sleep-drain logger: one raw telemetry line per 10 s sleep
     * window, read from the cache the gauge already refreshed on that tick
     * (see batt_log_step).  Off by default so normal sleeps stay silent. */
    if (strcmp(argv[0], "battlog") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("battlog: permission denied\n");
        if (argc < 2 || (strcmp(argv[1], "on") != 0 &&
                strcmp(argv[1], "off") != 0))
            return dup_text("usage: battlog on|off\n");
        int on = strcmp(argv[1], "on") == 0;
        _batt_log = on;
        _batt_log_err = false;
        return dup_text(on ? "battlog on (one line per 10 s sleep window)\n"
                           : "battlog off\n");
    }
    /* Attribution mask: skip one or more sleep legs entirely so a
     * standby-drain window can isolate them.  A masked leg is left alone in
     * both directions and is never re-commanded, so the measurement sees
     * that subsystem in its pre-sleep state for the whole cycle. */
    if (strcmp(argv[0], "legs") == 0) {
        if (argc < 2)
            return power_legs_report();
        if (!power_caller_is_system(from_pid))
            return dup_text("legs: permission denied\n");
        _leg_skip = power_legs_parse(argc - 1, (const char* const*)argv + 1);
        return power_legs_report();
    }
    if (strcmp(argv[0], "gpusleep") == 0 || strcmp(argv[0], "gpuwake") == 0) {
        if (!power_caller_is_system(from_pid))
            return dup_text("gpusleep/gpuwake: permission denied\n");
        const char* gcmd = strcmp(argv[0], "gpusleep") == 0 ? "sleep" : "wake";
        char* r = dev_cmd("/dev/g2d", gcmd);
        char* out = dup_text(r != NULL ? r : "g2d: no reply\n");
        if (r != NULL)
            free(r);
        return out;
    }
    return NULL;
}

/* Bring-up diagnostics.  Each stage prints directly to stdout so a hang
 * leaves the last completed stage visible on the wire.  All modes are
 * strictly read-only - the driver has no SPMI write path (writes to the
 * battery PMIC channels wedge the TW220 bus).  Run from a shell:
 *   /drivers/robokala/powerd --dump    map summary (safe core-register reads)
 *   /drivers/robokala/powerd --probe   + observer-read sweep
 *   /drivers/robokala/powerd --sample  + one live sample
 *   /drivers/robokala/powerd --mapall  full APID map listing
 *   /drivers/robokala/powerd --seed <chg_sid> <cap>
 *                                   bootstrap /etc/powerd.state (no SPMI
 *                                   access; run once at deployment)
 *   /drivers/robokala/powerd --read <apid> <reg> <len> ...
 *                                   raw observer reads (read-only) */
static int dump_mode(const char* stage) {
    printf("powerd: SPMI init...\n");
    power_pmu_verbose(true);
    if (power_pmu_init() != 0) {
        printf("powerd: SPMI init failed\n");
        return -1;
    }
    power_pmu_dump_map();
    if (strcmp(stage, "--probe") == 0)
        power_pmu_dump_probe();
    if (strcmp(stage, "--sample") == 0)
        power_pmu_dump_sample();
    if (strcmp(stage, "--mapall") == 0)
        power_pmu_dump_mapall();
    return 0;
}

/* --read <apid> <reg> <len> ... : raw observer reads, no writes. */
static int read_mode(int n, const char* const* args) {
    if (n == 0 || n % 3 != 0) {
        fprintf(stderr, "usage: powerd --read <apid> <reg> <len> ...\n");
        return -1;
    }
    printf("powerd: SPMI init...\n");
    power_pmu_verbose(true);
    if (power_pmu_init() != 0) {
        printf("powerd: SPMI init failed\n");
        return -1;
    }
    return power_pmu_read(n, args);
}

/* --key [secs]: live power-key monitor, strictly read-only.  Prints the
 * selected PON and every state transition for the given window (default
 * 10 s) - the bring-up check that the right PON was picked and that a
 * press/release actually moves the KPDPWR status bit. */
static int key_mode(int n, char** args) {
    uint32_t secs = 10;
    int apid, sid, subtype;
    int last = -2;
    uint64_t end;

    if (n > 0) {
        int v = atoi(args[0]);
        if (v <= 0 || v > 3600) {
            fprintf(stderr,
                    "usage: powerd --key [seconds (1..3600)]\n");
            return -1;
        }
        secs = (uint32_t)v;
    }
    power_key_verbose(true);
    if (power_key_init() != 0) {
        printf("key: no usable PON power key found\n");
        return -1;
    }
    if (power_key_info(&apid, &sid, &subtype) != 0) {
        printf("key: no usable PON power key found\n");
        return -1;
    }
    power_key_dump();
    printf("key: pon apid=%d sid=%d subtype=%d, monitoring %u s\n",
            apid, sid, subtype, (unsigned)secs);
    end = kernel_tic_ms(0) + (uint64_t)secs * 1000U;
    while (kernel_tic_ms(0) < end) {
        int ks = power_key_state();
        if (ks != last) {
            printf("key: %s\n",
                    ks < 0 ? "unknown" : (ks ? "down" : "up"));
            last = ks;
        }
        usleep(KEY_POLL_US);
    }
    return 0;
}

/* --lid [secs]: live hall-sensor monitor.  Prints the GPIO level and
 * every open/closed transition for the given window (default 10 s) -
 * the bring-up check that GPIO 107 is the right pad and that folding
 * the keyboard actually moves it.  Maps TLMM only, no SPMI access. */
static int lid_mode(int n, char** args) {
    uint32_t secs = 10;
    int last = -2;
    uint64_t end;

    if (n > 0) {
        int v = atoi(args[0]);
        if (v <= 0 || v > 3600) {
            fprintf(stderr,
                    "usage: powerd --lid [seconds (1..3600)]\n");
            return -1;
        }
        secs = (uint32_t)v;
    }
    if (power_lid_init() != 0) {
        printf("lid: TLMM mapping failed\n");
        return -1;
    }
    printf("lid: gpio%u (active-low), monitoring %u s\n",
            (unsigned)POWER_LID_GPIO, (unsigned)secs);
    end = kernel_tic_ms(0) + (uint64_t)secs * 1000U;
    while (kernel_tic_ms(0) < end) {
        int ls = power_lid_state();
        if (ls != last) {
            printf("lid: %s\n",
                    ls < 0 ? "unknown" : (ls ? "closed" : "open"));
            last = ls;
        }
        usleep(KEY_POLL_US);
    }
    return 0;
}

int main(int argc, char** argv) {
    const char* mount = "/dev/power0";
    bool bat_ok, key_ok, lid_ok, freq_ok;
    vdevice_t dev;

    if (argc > 1 && strcmp(argv[1], "--key") == 0)
        return key_mode(argc - 2, &argv[2]);
    if (argc > 1 && strcmp(argv[1], "--lid") == 0)
        return lid_mode(argc - 2, &argv[2]);
    if (argc > 1 && strcmp(argv[1], "--read") == 0)
        return read_mode(argc - 2, (const char* const*)&argv[2]);
    if (argc > 1 && strcmp(argv[1], "--seed") == 0)
        return power_pmu_seed_args(argc - 2, (const char* const*)&argv[2]);
    if (argc > 1 && strcmp(argv[1], "--cpufreq") == 0) {
        if (power_cpufreq_init() != 0)
            printf("cpufreq: no usable EPSS domain\n");
        power_cpufreq_dump();
        return 0;
    }
    if (argc > 1 &&
            (strcmp(argv[1], "--dump") == 0 ||
             strcmp(argv[1], "--probe") == 0 ||
             strcmp(argv[1], "--sample") == 0 ||
             strcmp(argv[1], "--mapall") == 0))
        return dump_mode(argv[1]);
    if (argc > 2 || (argc == 2 && argv[1][0] != '/')) {
        fprintf(stderr, "usage: powerd [/dev/power0] | "
                "--key [seconds] | --lid [seconds] | "
                "--dump | --probe | --sample | --mapall | "
                "--cpufreq | "
                "--seed <chg_sid> <cap> | "
                "--read <apid> <reg> <len> ...\n");
        return -1;
    }
    if (argc == 2)
        mount = argv[1];
    (void)power_screen_load(&_screen_conf);
    _awake_since_ms = kernel_tic_ms(0);
    /* Any one source is enough to run; each step stays idle when its
     * hardware is unavailable.  Without the charger PMIC the battery
     * protocol simply reports [0,0,0] (widget hidden), and without a
     * PON/lid the key/lid steps are no-ops. */
    bat_ok = power_pmu_init() == 0;
    key_ok = power_key_init() == 0;
    lid_ok = power_lid_init() == 0;
    if (!bat_ok && !key_ok && !lid_ok) {
        slog("qcom8gen3 powerd: no battery hardware, no power key and no lid "
                "sensor; not started\n");
        return -1;
    }
    /* Optional: without the EPSS block the board simply sleeps at its
     * awake frequency, as it did before. */
    freq_ok = power_cpufreq_init() == 0;
    /* Pin both clusters to the requested awake operating point; sleep
     * floors them to LUT row 0 and wake votes them back here. */
    if (freq_ok && power_cpufreq_awake() != 0)
        slog("qcom8gen3 powerd: cpufreq awake vote not applied\n");
    slog("qcom8gen3 powerd: battery=%s key=%s lid=%s cpufreq=%s "
            "autosleep=%us brightness=%d\n",
            bat_ok ? "yes" : "no", key_ok ? "yes" : "no",
            lid_ok ? "yes" : "no", freq_ok ? "yes" : "no",
            (unsigned)_screen_conf.autosleep_sec,
            _screen_conf.brightness);

    /* A warm reset (PSCI SYSTEM_RESET) can leave the AMOLED panel in DCS
     * sleep-in from the previous session: the screen then stays black
     * after reboot while the whole system is up, and only a cold boot
     * recovers it.  fbdisplayd starts assuming the panel is awake, and the
     * lid/key state machines only act on transitions, so nothing else
     * would ever wake it.  Force one display wake here (the panel driver
     * sends SLEEP_OUT + DISPLAY_ON unconditionally; both are no-ops on an
     * awake panel).  Best-effort: init.rd starts fbdisplayd before powerd,
     * and a missing node only logs.  A lid closed at boot re-sleeps the
     * panel right after via the first lid_step. */
    power_send_cmd("/dev/disp0", "wake", "boot panel wake");
    (void)power_screen_push_brightness("boot");

    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "powerd");
    dev.read = power_read;
    dev.loop_step = power_step;
    dev.cmd = power_dev_cmd;
    return device_run(&dev, mount, FS_TYPE_CHAR, 0444, false);
}