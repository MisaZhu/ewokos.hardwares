/*
 * bsp_usbpd.c - Apple SN201202X USB-C PD controller over SPMI (M4).
 *
 * MacBook Pro M4 (J604) has two SPMI buses: hpm0/hpm1 (Left Front / Left
 * Rear, USIDs 0x0c/0x0a on nub-spmi-a0 @0x388908000) and hpm3 (Right, USID
 * 0x0c on nub-spmi-a1 @0x388a08000).  The second bus is encoded as bit 7 of
 * the usid carried through the public port snapshot APIs.
 * Register access mirrors Linux's sn201202x glue: write the 7-bit register
 * selector through SPMI register-zero, then read from SPMI address 0x20 or
 * write at 0xa0.  No IRQs are used yet; the controller is woken with the SPMI
 * WAKEUP command and polled.
 */
#include <bsp/bsp_usbpd.h>
#include <bsp/bsp_spmi.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <pthread.h>
#include <ewoksys/proc.h>

#define TPS_REG_VID          0x00
#define TPS_REG_MODE         0x03
#define TPS_REG_CMD1         0x08
#define TPS_REG_VERSION      0x0f
#define TPS_REG_DATA1        0x09
#define TPS_REG_STATUS       0x1a
#define TPS_REG_SYS_PWR      0x20
#define TPS_REG_USB4_STATUS  0x24
#define TPS_REG_ACT_CONTRACT 0x35
#define TPS_REG_POWER_STATUS 0x3f
#define TPS_REG_PD_STATUS    0x40
#define TPS_REG_RX_IDENTITY  0x48
#define TPS_REG_DP_SID       0x58
#define TPS_REG_INTEL_VID    0x59
#define TPS_REG_DATA_STATUS  0x5f

#define TPS_CMD_INVALID      0x444d4321u

#define TPS_STATUS_PLUG_PRESENT  (1u << 0)
#define TPS_STATUS_UPSIDE_DOWN   (1u << 4)
#define TPS_STATUS_PORTROLE      (1u << 5)
#define TPS_STATUS_DATAROLE      (1u << 6)
#define TPS_DATA_DP_CONNECTION   (1u << 8)
#define TPS_DATA_TBT_CONNECTION  (1u << 16)
#define TPS_DATA_USB4_CONNECTION (1u << 23)

#define SPMI_USID_BUS1 0x80u

static const struct {
    uint8_t usid;
    const char* label;
} g_ports[BSP_USBPD_PORTS] = {
    { 0x0c, "USB-C Left Front" },            /* hpm0, a0 @c, ATC0 */
    { 0x0a, "USB-C Left Rear" },             /* hpm1, a0 @a, ATC1 */
    { SPMI_USID_BUS1 | 0x0c, "USB-C Right" },/* hpm3, a1 @c, ATC3 */
};

static inline int usid_bus(uint8_t usid) {
    return (usid & SPMI_USID_BUS1) ? 1 : 0;
}
static inline uint8_t usid_raw(uint8_t usid) {
    return (uint8_t)(usid & 0x7fu);
}
static inline int pd_cmd(uint8_t usid, uint8_t opc) {
    return bsp_spmi_cmd_bus(usid_bus(usid), usid_raw(usid), opc);
}
static inline int pd_reg_read(uint8_t usid, uint8_t addr5, uint8_t* val) {
    return bsp_spmi_reg_read_bus(usid_bus(usid), usid_raw(usid), addr5, val);
}
static inline int pd_reg_write(uint8_t usid, uint8_t addr5, uint8_t val) {
    return bsp_spmi_reg_write_bus(usid_bus(usid), usid_raw(usid), addr5, val);
}
static inline int pd_reg_zero_write(uint8_t usid, uint8_t data) {
    return bsp_spmi_reg_zero_write_bus(usid_bus(usid), usid_raw(usid), data);
}
static inline int pd_ext_read(uint8_t usid, uint8_t addr8, uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_read_bus(usid_bus(usid), usid_raw(usid), addr8, buf, len);
}
static inline int pd_ext_write(uint8_t usid, uint8_t addr8, const uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_write_bus(usid_bus(usid), usid_raw(usid), addr8, buf, len);
}

static inline uint64_t now_ns(void) {
    uint64_t t = 0;
    kernel_tic_nsec(&t);
    return t;
}

static void delay_us(uint32_t us) {
    uint64_t end = now_ns() + (uint64_t)us * 1000ULL;
    while ((int64_t)(now_ns() - end) < 0)
        __asm__ volatile("yield" ::: "memory");
}

#define SPMI_LOCK_PATH "/tmp/spmi.lock"
#define SPMI_LOCK_MAGIC 0x53504d4cu /* 'SPML' */
#define SPMI_LOCK_WAIT_NS 8000000000ULL
struct spmi_lock_info {
    uint32_t magic;
    int32_t pid;
    uint32_t uuid;
    uint32_t pad;
    uint64_t ts;
};
static pthread_mutex_t _spmi_state_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_t _spmi_lock_owner;
static int _spmi_lock_depth;

/* vfsd refuses to delete a node while another task has it open (refs > 0);
 * waiters briefly open the lock file to read the owner, so a single unlink can
 * race with that reader and fail with -1. Retry until the reader closes. */
static int spmi_unlink_lock(void) {
    for (int i = 0; i < 1000; i++) {
        if (unlink(SPMI_LOCK_PATH) == 0)
            return 0;
        delay_us(100);
    }
    return -1;
}

static int spmi_fill_owner(struct spmi_lock_info* li, int me, uint32_t uuid) {
    memset(li, 0, sizeof(*li));
    li->magic = SPMI_LOCK_MAGIC;
    li->pid = me;
    li->uuid = uuid;
    li->ts = now_ns();
    return 0;
}

/* Reclaim a stale lock file whose unlink can fail while a dead task's VFS
 * reference lingers: rewrite the existing record in place and verify we own
 * it. Used only after the recorded owner is dead (or it is our own leftover
 * from a failed unlock), never to steal a live holder's lock. */
static int spmi_takeover_lock(int me, uint32_t my_uuid) {
    struct spmi_lock_info li, check;
    int fd = open(SPMI_LOCK_PATH, O_WRONLY);
    if (fd < 0)
        return -1;
    spmi_fill_owner(&li, me, my_uuid);
    int wn = (int)write(fd, &li, sizeof(li));
    close(fd);
    if (wn != (int)sizeof(li))
        return -1;
    memset(&check, 0, sizeof(check));
    int rfd = open(SPMI_LOCK_PATH, O_RDONLY);
    if (rfd < 0)
        return -1;
    int rn = (int)read(rfd, &check, sizeof(check));
    close(rfd);
    if (rn != (int)sizeof(check) || check.magic != SPMI_LOCK_MAGIC ||
            check.pid != me || check.uuid != my_uuid)
        return -1;
    return 0;
}

static int spmi_lock(void) {
    pthread_t self = pthread_self();
    for (;;) {
        pthread_mutex_lock(&_spmi_state_mutex);
        if (_spmi_lock_depth == 0) {
            _spmi_lock_owner = self;
            _spmi_lock_depth = 1;
            pthread_mutex_unlock(&_spmi_state_mutex);
            break;
        }
        if (_spmi_lock_depth > 0 &&
                pthread_equal(_spmi_lock_owner, self)) {
            _spmi_lock_depth++;
            pthread_mutex_unlock(&_spmi_state_mutex);
            return 0;
        }
        pthread_mutex_unlock(&_spmi_state_mutex);
        delay_us(1000);
    }
    int me = getpid();
    uint32_t my_uuid = 0;
    procinfo_t pi;
    memset(&pi, 0, sizeof(pi));
    if (proc_info(me, &pi) == 0)
        my_uuid = pi.uuid;
    uint64_t start = now_ns();
    uint64_t next_check = start + 200000000ULL;
    int bad_checks = 0;
    for (;;) {
        int fd = open(SPMI_LOCK_PATH, O_WRONLY | O_CREAT | O_EXCL, 0600);
        if (fd >= 0) {
            struct spmi_lock_info li;
            spmi_fill_owner(&li, me, my_uuid);
            (void)write(fd, &li, sizeof(li));
            close(fd);
            return 0;
        }
        uint64_t now = now_ns();
        if (now >= next_check) {
            /* Read the owner only sparsely: the file must have refs == 0 for
             * the holder to unlink it, so waiters must not keep it open. */
            next_check = now + 200000000ULL;
            struct spmi_lock_info li;
            memset(&li, 0, sizeof(li));
            int rn = -1;
            int rfd = open(SPMI_LOCK_PATH, O_RDONLY);
            if (rfd >= 0) {
                rn = (int)read(rfd, &li, sizeof(li));
                close(rfd);
            }
            if (rn == (int)sizeof(li) && li.magic == SPMI_LOCK_MAGIC &&
                    li.pid > 0) {
                bad_checks = 0;
                if (li.pid == me) {
                    /* Our own record survived a failed unlink on unlock. */
                    if (spmi_takeover_lock(me, my_uuid) == 0)
                        return 0;
                } else {
                    procinfo_t oi;
                    memset(&oi, 0, sizeof(oi));
                    int alive = proc_info(li.pid, &oi) == 0 &&
                            oi.uuid == li.uuid &&
                            oi.state != UNUSED && oi.state != ZOMBIE;
                    if (!alive) {
                        (void)spmi_unlink_lock();
                        if (spmi_takeover_lock(me, my_uuid) == 0)
                            return 0;
                        continue;
                    }
                    /* Live owner: never break the lock by age (dp_info can
                     * hold it across a multi-second HPD/role-swap wait). */
                }
            } else if (++bad_checks >= 3) {
                bad_checks = 0;
                (void)spmi_unlink_lock();
                if (spmi_takeover_lock(me, my_uuid) == 0)
                    return 0;
                continue;
            }
        }
        if (now - start > SPMI_LOCK_WAIT_NS) {
            slog("usbpd: spmi_lock wait8s pid=%d tid=%d depth=%d owner=%d\n",
                    me, (int)self, _spmi_lock_depth, (int)_spmi_lock_owner);
            start = now;
        }
        delay_us(1000);
    }
}

static void spmi_unlock(void) {
    pthread_t self = pthread_self();
    pthread_mutex_lock(&_spmi_state_mutex);
    if (_spmi_lock_depth <= 0 ||
            !pthread_equal(_spmi_lock_owner, self)) {
        slog("usbpd: spmi_unlock mismatch pid=%d tid=%d depth=%d owner=%d\n",
                getpid(), (int)self, _spmi_lock_depth,
                (int)_spmi_lock_owner);
        pthread_mutex_unlock(&_spmi_state_mutex);
        return;
    }
    if (--_spmi_lock_depth == 0) {
        _spmi_lock_owner = 0;
        if (spmi_unlink_lock() != 0)
            slog("usbpd: spmi_unlock unlink failed pid=%d\n", getpid());
    }
    pthread_mutex_unlock(&_spmi_state_mutex);
}

static int select_reg(uint8_t usid, uint8_t reg, uint32_t timeout_us) {
    if (reg >= 0x80)
        return -1;
    if (pd_reg_zero_write(usid, reg) != 0)
        return -2;
    uint64_t end = now_ns() + (uint64_t)timeout_us * 1000ULL;
    for (;;) {
        uint8_t val = 0;
        if (pd_reg_read(usid, 0, &val) != 0)
            return -3;
        if (val == reg)
            return 0;
        if (val == (uint8_t)(reg | 0x80)) {
            /* selection in progress */
        } else if ((val & 0x7f) != reg) {
            /* transient; keep polling until timeout */
        }
        if ((int64_t)(now_ns() - end) >= 0)
            return -4;
        delay_us(100);
    }
}

static int wake_port(uint8_t usid) {    if (pd_cmd(usid, 0x13 /* WAKEUP */) != 0)
        return -1;
    uint64_t end = now_ns() + 500000000ULL;
    int tries = 0;
    while ((int64_t)(now_ns() - end) < 0) {
        tries++;
        if (tries % 20 == 0)
            pd_cmd(usid, 0x13);
        int r = select_reg(usid, TPS_REG_MODE, 5000);
        if (r == -4)
            continue;
        if (r != 0)
            return -2;
        uint8_t size = 0;
        if (pd_reg_read(usid, 0x1f, &size) == 0 && size)
            return 0;
        delay_us(1000);
    }
    return -3;
}

int bsp_usbpd_init(void) {
    spmi_lock();
    int r0 = bsp_spmi_init_bus(0);
    int r1 = bsp_spmi_init_bus(1);
    spmi_unlock();
    if (r0 != 0)
        return r0;
    return r1;
}

static int bsp_usbpd_read_reg_locked(uint8_t usid, uint8_t reg, uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 0x40)
        return -1;
    if (select_reg(usid, reg, 100000) != 0)
        return -2;
    uint8_t size = 0;
    if (pd_reg_read(usid, 0x1f, &size) == 0 && size) {
        if (size < len || size > 0x40)
            return -4;
    }
    uint32_t off = 0x20;
    uint32_t done = 0;
    while (done < len) {
        uint32_t chunk = len - done;
        if (chunk > 16)
            chunk = 16;
        if (pd_ext_read(usid, (uint8_t)off, buf + done, chunk) != 0)
            return -5;
        off += chunk;
        done += chunk;
    }
    return 0;
}

int bsp_usbpd_read_reg(uint8_t usid, uint8_t reg, uint8_t* buf, uint32_t len) {
    spmi_lock();
    int r = bsp_usbpd_read_reg_locked(usid, reg, buf, len);
    spmi_unlock();
    return r;
}

static int bsp_usbpd_write_reg_locked(uint8_t usid, uint8_t reg, const uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 0x40)
        return -1;
    if (select_reg(usid, reg, 100000) != 0)
        return -2;
    uint32_t off = 0xa0;
    uint32_t done = 0;
    while (done < len) {
        uint32_t chunk = len - done;
        if (chunk > 16)
            chunk = 16;
        if (pd_ext_write(usid, (uint8_t)off, buf + done, chunk) != 0)
            return -3;
        off += chunk;
        done += chunk;
    }
    return 0;
}

int bsp_usbpd_write_reg(uint8_t usid, uint8_t reg, const uint8_t* buf, uint32_t len) {
    spmi_lock();
    int r = bsp_usbpd_write_reg_locked(usid, reg, buf, len);
    spmi_unlock();
    return r;
}

static int bsp_usbpd_exec_cmd_locked(uint8_t usid, const char cmd[4],
        const uint8_t* in, uint32_t in_len,
        uint8_t* out, uint32_t out_len, uint32_t timeout_ms) {
    uint8_t cur[4] = { 0 };
    if (bsp_usbpd_read_reg(usid, TPS_REG_CMD1, cur, 4) != 0)
        return -1;
    uint32_t v;
    memcpy(&v, cur, 4);
    if (v && v != TPS_CMD_INVALID)
        return -2;
    if (in && in_len) {
        if (bsp_usbpd_write_reg(usid, TPS_REG_DATA1, in, in_len) != 0)
            return -3;
    }
    if (bsp_usbpd_write_reg(usid, TPS_REG_CMD1, (const uint8_t*)cmd, 4) != 0)
        return -4;
    uint64_t end = now_ns() + (uint64_t)timeout_ms * 1000000ULL;
    for (;;) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_CMD1, cur, 4) != 0)
            return -5;
        memcpy(&v, cur, 4);
        if (v == TPS_CMD_INVALID)
            return -6;
        if (v == 0)
            break;
        if ((int64_t)(now_ns() - end) >= 0)
            return -7;
        delay_us(1000);
    }
    uint8_t res = 0;
    if (out && out_len) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_DATA1, out, out_len) != 0)
            return -8;
        res = out[0];
    } else {
        if (bsp_usbpd_read_reg(usid, TPS_REG_DATA1, &res, 1) != 0)
            return -8;
    }
    /* Linux tps6598x_exec_cmd_tmo(): DATA1[0] is the standard task result
     * (1 = TASK_TIMEOUT, 3 = TASK_REJECTED). */
    if (res == 1)
        return -7;
    if (res == 3)
        return -6;
    return 0;
}

int bsp_usbpd_exec_cmd(uint8_t usid, const char cmd[4],
        const uint8_t* in, uint32_t in_len,
        uint8_t* out, uint32_t out_len, uint32_t timeout_ms) {
    spmi_lock();
    int r = bsp_usbpd_exec_cmd_locked(usid, cmd, in, in_len,
            out, out_len, timeout_ms);
    spmi_unlock();
    return r;
}

int bsp_usbpd_wake(uint8_t usid) {
    spmi_lock();
    int r = wake_port(usid);
    spmi_unlock();
    return r;
}


static int wait_cmd_idle(uint8_t usid, uint32_t timeout_ms) {
    uint64_t end = now_ns() + (uint64_t)timeout_ms * 1000000ULL;
    for (;;) {
        uint8_t cur[4] = {0};
        if (bsp_usbpd_read_reg(usid, TPS_REG_CMD1, cur, 4) != 0)
            return -1;
        uint32_t v;
        memcpy(&v, cur, 4);
        if (v == 0 || v == TPS_CMD_INVALID)
            return 0;
        if ((int64_t)(now_ns() - end) >= 0)
            return -2;
        delay_us(5000);
    }
}

static int bsp_usbpd_dp_info_locked(int index, int* flip, int* dp_pin, int* dp_hpd, int* attached) {
    if (index < 0 || index >= BSP_USBPD_PORTS)
        return -1;
    if (flip) *flip = 0;
    if (dp_pin) *dp_pin = 0;
    if (dp_hpd) *dp_hpd = 0;
    if (attached) *attached = 0;
    if (bsp_usbpd_init() != 0)
        return -1;
    uint64_t end = now_ns() + 2000000000ULL;
    int booted_s0 = 0;
    int usbw_sent = 0;
    uint64_t next_role = 0, next_pwr = 0;
    for (;;) {
        bsp_usbpd_port_t st;
        if (bsp_usbpd_probe(index, &st) != 0 || !st.ok)
            return -1;
        if (st.system_power_state != 0) {
            (void)bsp_usbpd_boot_s0(st.usid);
            booted_s0 = 1;
            memset(&st, 0, sizeof(st));
            if (bsp_usbpd_probe(index, &st) != 0 || !st.ok)
                return -1;
        }
        int plug = (st.status & BSP_USBPD_STATUS_PLUG) != 0;
        int dp_alt = plug && (st.data_status & BSP_USBPD_DATA_DP) != 0;
        if (dp_alt && attached) *attached = 1;
        if (plug) {
            uint64_t tnow = now_ns();
            if (!(st.status & BSP_USBPD_STATUS_DATAROLE) && tnow >= next_role) {
                next_role = tnow + 200000000ULL;
                (void)bsp_usbpd_set_data_role(st.usid, 1);
            }
            if (!(st.status & BSP_USBPD_STATUS_PORTROLE) && tnow >= next_pwr) {
                next_pwr = tnow + 200000000ULL;
                (void)bsp_usbpd_set_power_role(st.usid, 1);
            }
            if (!usbw_sent && bsp_usbpd_usbw(st.usid, 0x00) == 0)
                usbw_sent = 1;
        }
        if (plug && (st.data_status & BSP_USBPD_DATA_DP)) {
            if (flip) *flip = (st.status & BSP_USBPD_STATUS_FLIP) ? 1 : 0;
            if (dp_pin) *dp_pin = (int)BSP_USBPD_DP_PIN_ASSIGN(st.data_status);
            int hpd = ((st.dp_status_rx & (1u << 7)) ||
                    (st.data_status & BSP_USBPD_DATA_HPD_LEVEL)) ? 1 : 0;
            if (dp_hpd) *dp_hpd = hpd;
            if (hpd)
                return 0;
            /* Wait for the sink HPD before letting DCP connect, like Linux. */
            if ((int64_t)(now_ns() - end) >= 0)
                return 0;
        }
        /* Right after boot->S0 the controller needs time to report plug/alt mode. */
        if ((int64_t)(now_ns() - end) >= 0)
            return -1;
        delay_us(25000);
        (void)booted_s0;
    }
}

int bsp_usbpd_dp_info(int index, int* flip, int* dp_pin, int* dp_hpd, int* attached) {
    spmi_lock();
    int r = bsp_usbpd_dp_info_locked(index, flip, dp_pin, dp_hpd, attached);
    spmi_unlock();
    return r;
}

static int bsp_usbpd_orientation_locked(int index, int* flip) {
    if (!flip || index < 0 || index >= BSP_USBPD_PORTS)
        return -1;
    if (bsp_usbpd_init() != 0)
        return -1;
    bsp_usbpd_port_t st;
    if (bsp_usbpd_probe(index, &st) != 0 || !st.ok)
        return -1;
    if (st.system_power_state != 0) {
        (void)bsp_usbpd_boot_s0(st.usid);
        memset(&st, 0, sizeof(st));
        if (bsp_usbpd_probe(index, &st) != 0 || !st.ok)
            return -1;
    }
    if (!(st.status & BSP_USBPD_STATUS_PLUG))
        return -1;
    *flip = (st.status & BSP_USBPD_STATUS_FLIP) ? 1 : 0;
    return 0;
}

int bsp_usbpd_orientation(int index, int* flip) {
    spmi_lock();
    int r = bsp_usbpd_orientation_locked(index, flip);
    spmi_unlock();
    return r;
}

static int bsp_usbpd_boot_s0_locked(uint8_t usid) {
    if (wake_port(usid) != 0)
        return -1;
    uint8_t sp = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_SYS_PWR, &sp, 1) == 0 && sp == 0)
        return 0;
    int r = wait_cmd_idle(usid, 1500);
    if (r != 0)
        return -2;
    uint8_t hchk[64];
    uint8_t reply[64];
    memset(hchk, 0xfe, sizeof(hchk));
    memset(reply, 0, sizeof(reply));
    r = bsp_usbpd_exec_cmd(usid, "HChk", hchk, sizeof(hchk),
            reply, sizeof(reply), 1000);
    if (r != 0) {
        klog("usbpd: %02x HChk rc=%d\n", usid, r);
        (void)wait_cmd_idle(usid, 1000);
    }
    uint8_t s0 = 0;
    r = bsp_usbpd_exec_cmd(usid, "SSPS", &s0, 1, NULL, 0, 2000);
    if (r != 0) {
        klog("usbpd: %02x SSPS S0 rc=%d\n", usid, r);
        return -3;
    }
    sp = 0xff;
    bsp_usbpd_read_reg(usid, TPS_REG_SYS_PWR, &sp, 1);
    klog("usbpd: %02x entered S0 (sp=%02x)\n", usid, sp);
    return sp == 0 ? 0 : -4;
}

int bsp_usbpd_boot_s0(uint8_t usid) {
    spmi_lock();
    int r = bsp_usbpd_boot_s0_locked(usid);
    spmi_unlock();
    return r;
}

int bsp_usbpd_set_data_role(uint8_t usid, int host) {
    char cmd[4] = { 'S', 'W', host ? 'D' : 'U', 'F' };
    int r = bsp_usbpd_exec_cmd(usid, cmd, NULL, 0, NULL, 0, 1000);
    if (r)
        return r;
    uint8_t buf[4];
    if (bsp_usbpd_read_reg(usid, TPS_REG_STATUS, buf, 4) != 0)
        return -2;
    uint32_t st;
    memcpy(&st, buf, 4);
    if (!(st & TPS_STATUS_PLUG_PRESENT))
        return -3;
    int cur_host = (st & TPS_STATUS_DATAROLE) ? 1 : 0;
    return cur_host == (host ? 1 : 0) ? 0 : -4;
}

int bsp_usbpd_set_power_role(uint8_t usid, int source) {
    char cmd[4] = { 'S', 'W', 'S', source ? 'r' : 'k' };
    int r = bsp_usbpd_exec_cmd(usid, cmd, NULL, 0, NULL, 0, 2000);
    /* Linux tps6598x_pr_swap(): a swap command may report timeout while
     * the controller is still completing PS_RDY (tPSSourceOff 920ms /
     * tPSSourceOn 480ms); keep polling STATUS for the requested role for
     * the 1.4s settle window, then propagate the command timeout. */
    if (r != 0 && r != -7)
        return r;
    uint64_t end = now_ns() + 1400000000ULL;
    for (;;) {
        uint8_t buf[4];
        if (bsp_usbpd_read_reg(usid, TPS_REG_STATUS, buf, 4) == 0) {
            uint32_t st;
            memcpy(&st, buf, 4);
            if ((st & TPS_STATUS_PLUG_PRESENT) &&
                (((st & TPS_STATUS_PORTROLE) ? 1 : 0) == (source ? 1 : 0)))
                return 0;
        }
        if ((int64_t)(now_ns() - end) >= 0)
            return r ? r : -2;
        delay_us(10000);
    }
}

int bsp_usbpd_set_system_power_state(uint8_t usid, uint8_t state) {
    return bsp_usbpd_exec_cmd(usid, "SSPS", &state, 1, NULL, 0, 2000);
}

int bsp_usbpd_usbw(uint8_t usid, uint8_t mode) {
    return bsp_usbpd_exec_cmd(usid, "USBw", &mode, 1, NULL, 0, 1000);
}

const char* bsp_usbpd_port_label(int index) {
    if (index < 0 || index >= BSP_USBPD_PORTS)
        return "?";
    return g_ports[index].label;
}

static int bsp_usbpd_probe_usid_locked(uint8_t usid, const char* label,
        bsp_usbpd_port_t* out) {
    if (!out)
        return -1;
    memset(out, 0, sizeof(*out));
    out->usid = usid;
    out->label = label;

    if (wake_port(usid) != 0)
        return -2;

    uint8_t buf[32]; /* RX_IDENTITY_SOP read is 25 bytes */
    int ok = 1;
    if (bsp_usbpd_read_reg(usid, TPS_REG_MODE, buf, 4) == 0)
        memcpy(out->mode, buf, 4);
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_VID, buf, 4) == 0)
        memcpy(&out->vid, buf, 4);
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_STATUS, buf, 4) == 0)
        memcpy(&out->status, buf, 4);
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_POWER_STATUS, buf, 2) == 0)
        memcpy(&out->power_status, buf, 2);
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_PD_STATUS, buf, 1) == 0)
        out->pd_status = buf[0];
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_SYS_PWR, buf, 1) == 0)
        out->system_power_state = buf[0];
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_DATA_STATUS, buf, 4) == 0)
        memcpy(&out->data_status, buf, 4);
    else
        ok = 0;
    if (bsp_usbpd_read_reg(usid, TPS_REG_VERSION, buf, 4) == 0)
        memcpy(&out->fw_version, buf, 4);
    else
        ok = 0;
    if (!ok)
        return -5;

    if (out->status & TPS_STATUS_PLUG_PRESENT) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_ACT_CONTRACT, buf, 8) == 0) {
            memcpy(&out->rdo, buf, 4);
            memcpy(&out->pdo, buf + 4, 4);
        }
        if (bsp_usbpd_read_reg(usid, TPS_REG_RX_IDENTITY, buf, 25) == 0) {
            memcpy(&out->partner_id_header, buf + 1, 4);
            memcpy(&out->partner_cert_stat, buf + 5, 4);
            memcpy(&out->partner_product, buf + 9, 4);
            memcpy(&out->partner_vdo[0], buf + 13, 4);
            memcpy(&out->partner_vdo[1], buf + 17, 4);
            memcpy(&out->partner_vdo[2], buf + 21, 4);
        }
    }
    if (out->data_status & TPS_DATA_DP_CONNECTION) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_DP_SID, buf, 17) == 0) {
            out->dp_status = buf[0];
            memcpy(&out->dp_status_tx, buf + 1, 4);
            memcpy(&out->dp_status_rx, buf + 5, 4);
            memcpy(&out->dp_configure, buf + 9, 4);
            memcpy(&out->dp_mode_data, buf + 13, 4);
        }
    }
    if (out->data_status & TPS_DATA_TBT_CONNECTION) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_INTEL_VID, buf, 9) == 0) {
            out->tbt_mode_status = buf[0];
            memcpy(&out->tbt_attention_vdo, buf + 1, 4);
            memcpy(&out->tbt_enter_vdo, buf + 5, 2);
            memcpy(&out->tbt_device_mode, buf + 7, 2);
        }
    }
    if (out->data_status & TPS_DATA_USB4_CONNECTION) {
        if (bsp_usbpd_read_reg(usid, TPS_REG_USB4_STATUS, buf, 9) == 0) {
            out->usb4_mode_status = buf[0];
            memcpy(&out->usb4_eudo, buf + 1, 4);
        }
    }
    out->ok = 1;
    return 0;
}

static int bsp_usbpd_probe_usid_once(uint8_t usid, const char* label,
        bsp_usbpd_port_t* out) {
    spmi_lock();
    int r = bsp_usbpd_probe_usid_locked(usid, label, out);
    spmi_unlock();
    return r;
}

/* usbhostd polls all three PD controllers every second while displayd and
 * other clients may probe them concurrently over SPMI. A register
 * selection interleaved by another process can fail a size/read check or return
 * a stale/garbled block; validate obvious invariants and retry the snapshot. */
static int bsp_usbpd_probe_usid(uint8_t usid, const char* label,
        bsp_usbpd_port_t* out) {
    if (!out)
        return -1;
    int last = -1;
    for (int attempt = 0; attempt < 3; attempt++) {
        memset(out, 0, sizeof(*out));
        int r = bsp_usbpd_probe_usid_once(usid, label, out);
        last = r;
        if (r == 0) {
            int mode_ok = (memcmp(out->mode, "APP ", 4) == 0) ||
                    (memcmp(out->mode, "APP1", 4) == 0) ||
                    (memcmp(out->mode, "PTCH", 4) == 0) ||
                    (memcmp(out->mode, "BOOT", 4) == 0);
            int plug = (out->status & BSP_USBPD_STATUS_PLUG) != 0;
            int pwr_ok = !plug || (out->power_status & 1u);
            int ver_ok = out->fw_version != 0;
            if (mode_ok && pwr_ok && ver_ok)
                return 0;
            last = -6; /* keep an invalid snapshot from looking successful */
        }
        delay_us(2000);
    }
    return last;
}

int bsp_usbpd_probe(int index, bsp_usbpd_port_t* out) {
    if (!out || index < 0 || index >= BSP_USBPD_PORTS)
        return -1;
    return bsp_usbpd_probe_usid(g_ports[index].usid,
            g_ports[index].label, out);
}

/* J604 MagSafe 3: hpm5 on nub-spmi-a0 USID 0x08, Power In only, no USB
 * data path.  It is outside the BSP_USBPD_PORTS ATC/ACIO mapping. */
#define BSP_USBPD_MAGSAFE_USID 0x08

int bsp_usbpd_magsafe_boot(void) {
    int r = bsp_usbpd_init();
    if (r != 0)
        return r;
    return bsp_usbpd_boot_s0(BSP_USBPD_MAGSAFE_USID);
}

int bsp_usbpd_magsafe_probe(bsp_usbpd_port_t* out) {
    int r = bsp_usbpd_init();
    if (r != 0)
        return r;
    return bsp_usbpd_probe_usid(BSP_USBPD_MAGSAFE_USID, "MagSafe 3", out);
}
