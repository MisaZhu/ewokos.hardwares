/*
 * Apple M4 MacBook Pro (J604) internal keyboard / touchpad over
 * DockChannel MTP + AppleHIDTransport SCMFIFO.
 *
 * The MTP coprocessor firmware is preloaded by iBoot (device tree
 * pre-loaded/no-firmware-service).  This driver starts the MTP ASC, runs the
 * management handshake, parses MTP frames on the DockChannel FIFO, enables the
 * keyboard and multi-touch HID interfaces, handles the afe-reset SMC GPIO
 * request, and forwards normalized HID events through libhid's subscriber
 * fan-out (/dev/mtphid0):
 *   report id 2 -> 8-byte keyboard snapshots (hid_keybd)
 *   report id 1 -> 7-byte pointer events (hid_moused)
 *   report id 5 -> 58-byte PTP frames (hid_touchpadd)
 */
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>

#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/proto.h>
#include <ewoksys/ipc.h>
#include <x/xcntl.h>
#include <hid/hid_defs.h>
#include <hid/hid_srv.h>
#include <hid/hid_touchpad.h>
#include <hid/hid_report.h>

#include "smc.h"
#include "asc.h"
#include "adt.h"
#include "m4_plat.h"
#include "dart.h"
#include "utils.h"

void m4_logf(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof(buf))
            n = (int)sizeof(buf) - 1;
        klog("%s", buf);
    }
}

#define DOCKCH_IRQ_BASE     0x394b14000ULL
#define DOCKCH_FIFO_BASE    0x394b30000ULL
#define DOCKCH_DATA_OFF     0x4000u

#define DC_IRQ_MASK         0x00u
#define DC_IRQ_FLAG         0x04u

#define DC_TX_THRESH        0x00u
#define DC_RX_THRESH        0x04u
#define DC_TX_8             0x04u
#define DC_TX_32            0x10u
#define DC_TX_FREE          0x14u
#define DC_RX_8             0x1cu
#define DC_RX_32            0x28u
#define DC_RX_COUNT         0x2cu

#define DC_IRQ_IDX          1u
#define DC_TIMEOUT_US       200000ULL

#define MTP_RX_BUF_SIZE     8192
#define MTP_TX_BUF_SIZE     2048
#define MTP_MAX_IFACES      6
#define MTP_DC_QUEUE_LEN    8
#define MTP_DC_MAX          128
#define MTP_MAX_GPIOS       8

#define MTP_INTERFACE_COMM        0
#define MTP_INTERFACE_MULTITOUCH  1
#define MTP_INTERFACE_KEYBOARD    2

#define MTP_GPIO_AFE_RESET_KEY    0x67503163u /* 'gP1c' from function-afe-reset */
#define MTP_GPIO_STM_RESET_KEY    0x67503164u /* 'gP1d' from function-stm-reset */
/* gpio-macsmc CMD_OUTPUT on upper-bank gP key; active-low AFE reset has
   raw level 0 when asserted and 1 when released. */
#define MTP_GPIO_AFE_RESET_CMD    0x01000000u

/* Apple MTP trackpad reports (38-byte header including report id + 30-byte
   struct tp_finger records). */
#define MTP_TP_HEADER_SIZE  38
#define MTP_TP_FINGER_SIZE  30
#define MTP_TP_MAX_FINGERS  16

#define MTP_TP_STATE_NONE   0
#define MTP_TP_STATE_MAKE   3
#define MTP_TP_STATE_TOUCH  4
#define MTP_TP_STATE_OUT    7

#define MTP_TP_FALLBACK_MIN_X (-5900)
#define MTP_TP_FALLBACK_MAX_X 6500
#define MTP_TP_FALLBACK_MIN_Y (-200)
#define MTP_TP_FALLBACK_MAX_Y 7400

/* Older Magic Trackpad 2 USB/MTP report layout, kept as a fallback. */
#define MT2_REPORT_ID       0x02u
#define MT2_HEADER_SIZE     12
#define MT2_FINGER_SIZE     9
#define MT2_MAX_FINGERS     5
#define MT2_MAX_X           8134
#define MT2_MAX_Y           5206
#define MT2_RAW_MIN_X       (-3678)
#define MT2_RAW_MAX_X       3934
#define MT2_RAW_MIN_Y       (-2478)
#define MT2_RAW_MAX_Y       2587

#define MTP_CMD_RESET_INTERFACE   0x40u
#define MTP_CMD_SEND_FIRMWARE     0x95u
#define MTP_CMD_HOST_STATE        0xc1u
#define MTP_HOST_STATE_SLEEP      1u
#define MTP_HOST_STATE_AWAKE      2u
#define MTP_CMD_ENABLE_INTERFACE  0xb4u
#define MTP_CMD_ACK_GPIO          0xa1u
#define MTP_POWER_METHOD_2        2u
#define MTP_POWER_STATE_OFF       0u
#define MTP_POWER_STATE_ON        2u
#define MTP_FW_MAGIC              0x46444948u /* "HIDF" */
#define MTP_FW_VERSION            1u

#define MTP_FLAGS_SET_REPORT      0x80u
#define MTP_FLAGS_GET_REPORT      0x81u
#define MTP_FLAGS_SET_OUTPUT      0x40u
#define MTP_SYNC_TIMEOUT_MS       1000u
#define MTP_HOST_STATE_TIMEOUT_MS 400u
#define MTP_FW_TIMEOUT_MS         10000u

#define APPLE_TAPTIC_REPORT_MODE       0x21u
#define APPLE_TAPTIC_PRESS_WAVEFORM    0x22u
#define APPLE_TAPTIC_RELEASE_WAVEFORM  0x23u
#define APPLE_TAPTIC_PLAY_WAVEFORM     0x53u
#define APPLE_TAPTIC_WAVEFORM_STRENGTH 2u
#define APPLE_TAPTIC_WAVEFORM_MAX      64u

static volatile u32* _dc_cfg;
static volatile u32* _dc_data;
static volatile u32* _dc_irq;

static asc_dev_t* _asc;
static smc_dev_t* _smc;
static bool _inited;
static bool _asc_ready;

static uint8_t _seq[MTP_MAX_IFACES];
static uint8_t _rxbuf[MTP_RX_BUF_SIZE];
static int _rxlen;

struct iface_state {
    bool enable_sent;
    bool enable_acked;
    bool ready;
    bool deferred;
    uint8_t enable_tries;
    char name[17];
};
static struct iface_state _ifaces[MTP_MAX_IFACES];
static bool _stm_ready;
static bool _enable_gate;
static uint64_t _enable_deadline_ms;
static int _stm_devid = -1;
static bool _stm_query_needed;
static uint64_t _stm_retry_ms;
static int _host_state = -1;
static bool _host_awake_sent;
static bool _host_wake_retry;
static uint64_t _host_wake_retry_ms;
static bool _enable_pending;
static bool mtp_set_host_state(uint8_t state);
static int _kb_report_id = -1;
static int _kb_fn_bit = -1;
static int _fn_report_id = -1;
static int _fn_report_bit = -1;
static int _cons_report_id = -1;
static bool _cons_is_array;
static int _cons_bit_off;
static int _cons_size;
static int _cons_count;
static uint16_t _cons_usages[32];
static int _vendor_report_id = -1;
static int _vendor_bit_off;
static int _vendor_count;
static uint16_t _vendor_usages[16];

/* Linux hid-apple fnmode: 0=disabled (F-keys), 1=media-first, 2=F-keys first. */
static int _kb_fnmode = 1;
static bool _kb_fn_down;
static uint32_t _kb_media_held;
static uint32_t _kb_media_events;
static uint64_t _kb_repeat_ms;
static uint8_t _kb_repeat_act;
#define KBD_MEDIA_Q_LEN 16
static uint8_t _media_q[KBD_MEDIA_Q_LEN];
static int _media_q_head;
static int _media_q_count;

enum {
    KBD_ACT_NONE = 0,
    KBD_ACT_BRIGHT_DOWN,
    KBD_ACT_BRIGHT_UP,
    KBD_ACT_LAUNCHER,
    KBD_ACT_NEXT_FOCUS,
    KBD_ACT_KBD_BRIGHT_DOWN,
    KBD_ACT_KBD_BRIGHT_UP,
    KBD_ACT_PREV,
    KBD_ACT_PLAY_PAUSE,
    KBD_ACT_NEXT,
    KBD_ACT_MUTE,
    KBD_ACT_VOL_DOWN,
    KBD_ACT_VOL_UP,
};

struct gpio_map {
    bool valid;
    uint8_t devid;
    uint16_t gpio_id;
    uint32_t key;
    uint32_t val;
};
static struct gpio_map _gpios[MTP_MAX_GPIOS];

struct dc_cmd {
    uint8_t data[MTP_DC_MAX];
    uint16_t len;
    uint8_t kind;
    uint8_t devid;
};
static struct dc_cmd _dcq[MTP_DC_QUEUE_LEN];
static int _dcq_head;
static int _dcq_count;
static bool _dc_inflight;
static uint8_t _dc_cmd;
static uint8_t _dc_inflight_kind;
static uint8_t _dc_inflight_devid;
static uint64_t _dc_sent_us;

struct sync_cmd {
    bool active;
    bool got;
    uint8_t devid;
    uint8_t flags;
    uint8_t seq;
    uint8_t report_id;
    uint32_t retcode;
    uint8_t* resp;
    size_t resp_cap;
    size_t resp_len;
};
static struct sync_cmd _sync;

static uint32_t _kb_reports;
static uint32_t _tp_mouse_reports;
static uint32_t _tp_mt_reports;
static uint32_t _tp_other_reports;
static uint64_t _rewake_ms;
static bool mtp_cmd_sync(uint8_t devid, uint8_t flags, const uint8_t* body, int len,
        uint8_t* resp, size_t resp_cap, size_t* resp_len, uint32_t* retcode_out,
        int timeout_ms);
static void touchpad_start(void);
static void touchpad_query_dimensions(void);

#define DC_KIND_GPIO   1
#define DC_KIND_ENABLE 2

static dart_dev_t* _mtp_dart;
static uint8_t* _fw_data;
static size_t _fw_size;
static void* _fw_buf;
static u64 _fw_phys;
static u64 _fw_dva;
static size_t _fw_map_len;
static bool _tp_start_pending;
static bool _tp_started;
static bool _tp_ready;
static uint64_t _tp_retry_ms;
static uint64_t _tp_start_ms;
static uint64_t _tp_dim_retry_ms;
static bool _tp_dim_needed;
static bool _tp_dim_queried;
static int _tp_min_x = MTP_TP_FALLBACK_MIN_X;
static int _tp_max_x = MTP_TP_FALLBACK_MAX_X;
static int _tp_min_y = MTP_TP_FALLBACK_MIN_Y;
static int _tp_max_y = MTP_TP_FALLBACK_MAX_Y;
static int _tp_tool_res;
static uint8_t _tp_palm_ids[32];
static uint8_t _tp_palm_cands[32];
static uint8_t _tp_palm_landed[32];

static int _act_devid = -1;
static bool _act_ready;
static bool _act_init_needed;
static uint64_t _act_retry_ms;
static int _act_mode = -1;
static uint8_t _act_boot_strength[2];
static bool _act_boot_valid[2];
static uint8_t _act_user_strength[2];

static inline uint16_t get_le16(const uint8_t* p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t get_le32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void put_le16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)(v >> 8);
}

static inline void put_le32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline void put_le64(uint8_t* p, uint64_t v) {
    put_le32(p, (uint32_t)v);
    put_le32(p + 4, (uint32_t)(v >> 32));
}

static uint32_t mtp_checksum(const uint8_t* data, int len) {
    uint32_t sum = 0;
    for (int off = 0; off + 4 <= len; off += 4)
        sum += get_le32(data + off);
    return 0xffffffffu - sum;
}

static bool dc_init(void) {
    if (_dc_data != NULL)
        return true;
    if (_dc_cfg == NULL)
        _dc_cfg = (volatile u32*)m4_map_mmio(DOCKCH_FIFO_BASE, 0x8000);
    if (_dc_irq == NULL)
        _dc_irq = (volatile u32*)m4_map_mmio(DOCKCH_IRQ_BASE, 0x1000);
    if (_dc_cfg == NULL || _dc_irq == NULL) {
        printf("mtphid: failed to map DockChannel\n");
        return false;
    }
    _dc_data = (volatile u32*)((uintptr_t)_dc_cfg + DOCKCH_DATA_OFF);
    printf("mtphid: dockchannel regs irq_mask=%08x irq_flag=%08x tx_free=%08x rx_count=%08x\n",
            read32((uintptr_t)_dc_irq + DC_IRQ_MASK),
            read32((uintptr_t)_dc_irq + DC_IRQ_FLAG),
            read32((uintptr_t)_dc_data + DC_TX_FREE),
            read32((uintptr_t)_dc_data + DC_RX_COUNT));
    /* Real IRQ delivery is not used; poll RX_COUNT and keep the channel
       masked so stale firmware events do not assert. */
    write32((uintptr_t)_dc_irq + DC_IRQ_MASK, 0);
    write32((uintptr_t)_dc_irq + DC_IRQ_FLAG, 0xffffffffu);
    dma_mb();
    /* Do NOT drain RX here: a live-handoff MTP may already have its
       initial DockChannel HID announcements queued for us. */
    return true;
}

static bool dc_write_u32(uint32_t v) {
    if (_dc_data == NULL)
        return false;
    u64 deadline = timeout_calculate(DC_TIMEOUT_US);
    for (;;) {
        if (read32((uintptr_t)_dc_data + DC_TX_FREE) >= 4u)
            break;
        if (timeout_expired(deadline)) {
            printf("mtphid: DockChannel TX timeout\n");
            return false;
        }
        usleep(1);
    }
    dma_mb();
    write32((uintptr_t)_dc_data + DC_TX_32, v);
    dma_mb();
    return true;
}

static bool dc_write_bytes(const uint8_t* data, int len) {
    if (_dc_data == NULL)
        return false;
    int off = 0;
    while (off + 4 <= len) {
        if (!dc_write_u32(get_le32(data + off)))
            return false;
        off += 4;
    }
    while (off < len) {
        u64 deadline = timeout_calculate(DC_TIMEOUT_US);
        for (;;) {
            if (read32((uintptr_t)_dc_data + DC_TX_FREE) >= 1u)
                break;
            if (timeout_expired(deadline)) {
                printf("mtphid: DockChannel TX8 timeout\n");
                return false;
            }
            usleep(1);
        }
        dma_mb();
        write32((uintptr_t)_dc_data + DC_TX_8, data[off]);
        dma_mb();
        off++;
    }
    return true;
}

static void dc_pump_rx(int max_bytes) {
    if (_dc_data == NULL)
        return;
    u32 avail = read32((uintptr_t)_dc_data + DC_RX_COUNT);
    dma_rmb();
    int moved = 0;
    while (avail > 0 && moved < max_bytes && _rxlen < MTP_RX_BUF_SIZE) {
        if (avail >= 4 && _rxlen + 4 <= MTP_RX_BUF_SIZE) {
            u32 v = read32((uintptr_t)_dc_data + DC_RX_32);
            put_le32(_rxbuf + _rxlen, v);
            _rxlen += 4;
            avail -= 4;
            moved += 4;
        }
        else {
            u32 v = read32((uintptr_t)_dc_data + DC_RX_8);
            _rxbuf[_rxlen++] = (uint8_t)(v >> 8);
            avail -= 1;
            moved += 1;
        }
    }
    if (avail > 0 && _rxlen >= MTP_RX_BUF_SIZE)
        printf("mtphid: RX buffer full (avail=%u len=%d)\n", avail, _rxlen);
}

static bool mtp_send_hid(uint8_t devid, uint16_t flags, const uint8_t* body, int len) {
    if (devid >= MTP_MAX_IFACES)
        return false;
    int inner_len = 8 + len;
    int padded = (int)ALIGN_UP(inner_len, 4);
    if (padded > MTP_TX_BUF_SIZE) {
        printf("mtphid: MTP TX too large (%d)\n", inner_len);
        return false;
    }
    uint8_t inner[MTP_TX_BUF_SIZE];
    memset(inner, 0, (size_t)padded);
    inner[0] = (uint8_t)(flags & 0xffu);
    inner[1] = 0;
    put_le16(inner + 2, (uint16_t)len);
    put_le32(inner + 4, 0);
    if (len > 0 && body != NULL)
        memcpy(inner + 8, body, (size_t)len);

    uint8_t hdr[8];
    hdr[0] = 8;
    hdr[1] = 0x11;
    put_le16(hdr + 2, (uint16_t)padded);
    hdr[4] = _seq[devid]++;
    hdr[5] = devid;
    hdr[6] = 0;
    hdr[7] = 0;

    uint32_t sum = 0;
    for (int off = 0; off < 8; off += 4)
        sum += get_le32(hdr + off);
    for (int off = 0; off < padded; off += 4)
        sum += get_le32(inner + off);
    uint32_t cs = 0xffffffffu - sum;

    if (!dc_write_bytes(hdr, 8))
        return false;
    if (!dc_write_bytes(inner, padded))
        return false;
    return dc_write_u32(cs);
}

static void dc_queue(uint8_t kind, uint8_t devid, const uint8_t* body, int len) {
    if (len <= 0 || len > MTP_DC_MAX) {
        printf("mtphid: drop bad device-control len=%d\n", len);
        return;
    }
    if (_dcq_count >= MTP_DC_QUEUE_LEN) {
        printf("mtphid: device-control queue full\n");
        return;
    }
    int tail = (_dcq_head + _dcq_count) % MTP_DC_QUEUE_LEN;
    memcpy(_dcq[tail].data, body, (size_t)len);
    _dcq[tail].len = (uint16_t)len;
    _dcq[tail].kind = kind;
    _dcq[tail].devid = devid;
    _dcq_count++;
}

static void iface_enable_queue(uint8_t devid);

static void dc_step(void) {
    if (_sync.active)
        return;
    uint64_t now = m4_time_us();
    if (_dc_inflight && now - _dc_sent_us > 500000ULL) {
        uint8_t kind = _dc_inflight_kind;
        uint8_t devid = _dc_inflight_devid;
        printf("mtphid: device-control 0x%02x ack timeout\n", _dc_cmd);
        _dc_inflight = false;
        if (kind == DC_KIND_ENABLE && devid < MTP_MAX_IFACES) {
            _ifaces[devid].enable_sent = false;
            iface_enable_queue(devid);
        }
    }
    while (!_dc_inflight && _dcq_count > 0) {
        struct dc_cmd* c = &_dcq[_dcq_head];
        uint8_t cmd = c->data[0];
        uint8_t copy[MTP_DC_MAX];
        int len = c->len;
        uint8_t kind = c->kind;
        uint8_t devid = c->devid;
        memcpy(copy, c->data, (size_t)len);
        _dcq_head = (_dcq_head + 1) % MTP_DC_QUEUE_LEN;
        _dcq_count--;
        if (!mtp_send_hid(MTP_INTERFACE_COMM, MTP_FLAGS_SET_REPORT, copy, len)) {
            printf("mtphid: device-control 0x%02x send failed\n", cmd);
            continue;
        }
        _dc_inflight = true;
        _dc_inflight_kind = kind;
        _dc_inflight_devid = devid;
        _dc_cmd = cmd;
        _dc_sent_us = m4_time_us();
        break;
    }
}

static bool iface_name_known(const char* name) {
    return !strcmp(name, "keyboard") || !strcmp(name, "multi-touch") ||
           !strcmp(name, "stm") || !strcmp(name, "actuator") ||
           !strcmp(name, "tp_accel");
}

static void iface_enable_queue(uint8_t devid) {
    if (devid >= MTP_MAX_IFACES || _ifaces[devid].enable_sent)
        return;
    if (_ifaces[devid].enable_tries >= 5) {
        printf("mtphid: giving up enabling dev=%u (%s) after retries\n",
                devid, _ifaces[devid].name);
        return;
    }
    _ifaces[devid].enable_tries++;
    uint8_t enable[2] = { MTP_CMD_ENABLE_INTERFACE, devid };
    dc_queue(DC_KIND_ENABLE, devid, enable, 2);
    _ifaces[devid].enable_sent = true;
    _ifaces[devid].deferred = false;
    printf("mtphid: enabling dev=%u (%s) try=%u\n", devid,
            _ifaces[devid].name, _ifaces[devid].enable_tries);
}

static void iface_enable_deferred(void) {
    for (int i = 0; i < MTP_MAX_IFACES; i++) {
        if (_ifaces[i].deferred && !_ifaces[i].enable_sent &&
                iface_name_known(_ifaces[i].name))
            iface_enable_queue((uint8_t)i);
    }
}

static void gpio_add(uint8_t devid, uint16_t gpio_id, const char* name) {
    for (int i = 0; i < MTP_MAX_GPIOS; i++) {
        if (!_gpios[i].valid) {
            _gpios[i].valid = true;
            _gpios[i].devid = devid;
            _gpios[i].gpio_id = gpio_id;
            if (!strcmp(name, "afe-reset")) {
                _gpios[i].key = MTP_GPIO_AFE_RESET_KEY;
                _gpios[i].val = 0;
            }
            else if (!strcmp(name, "stm-reset")) {
                _gpios[i].key = MTP_GPIO_STM_RESET_KEY;
                _gpios[i].val = 0;
            }
            else {
                _gpios[i].key = 0;
                _gpios[i].val = 0;
            }
            printf("mtphid: gpio dev=%u id=%u name=%s key=%08x val=%08x\n",
                    devid, gpio_id, name, _gpios[i].key, _gpios[i].val);
            return;
        }
    }
}

static bool gpio_lookup(uint8_t devid, uint16_t gpio_id, uint32_t* key, uint32_t* val) {
    for (int i = 0; i < MTP_MAX_GPIOS; i++) {
        if (_gpios[i].valid && _gpios[i].devid == devid &&
                _gpios[i].gpio_id == gpio_id) {
            *key = _gpios[i].key;
            *val = _gpios[i].val;
            return true;
        }
    }
    return false;
}

static smc_dev_t* smc_get(void) {
    if (_smc == NULL) {
        _smc = smc_init();
        if (_smc == NULL)
            printf("mtphid: SMC init failed\n");
        else
            printf("mtphid: SMC ready\n");
    }
    return _smc;
}

static void handle_gpio_request(const uint8_t* body, int len) {
    if (len < 5)
        return;
    uint8_t devid = body[1];
    uint8_t gpio = body[2];
    uint16_t cmd = get_le16(body + 3);

    if (cmd == 3) {
        uint32_t key = 0, val = 0;
        if (gpio_lookup(devid, gpio, &key, &val) && key != 0) {
            smc_dev_t* smc = smc_get();
            if (smc != NULL) {
                /* gpio-macsmc active-low pulse: logical 1 (assert) then
                   logical 0 (release); raw template levels are 0 then 1. */
                int r1 = smc_write_u32(smc, key, MTP_GPIO_AFE_RESET_CMD);
                usleep(10000);
                int r2 = smc_write_u32(smc, key, MTP_GPIO_AFE_RESET_CMD | 1u);
                printf("mtphid: gpio reset dev=%u gpio=%u key=%08x r=%d,%d\n",
                        devid, gpio, key, r1, r2);
            }
        }
        else {
            printf("mtphid: gpio request dev=%u gpio=%u has no mapping\n", devid, gpio);
        }
    }

    uint8_t ack[MTP_DC_MAX];
    int alen = 5 + len;
    if (alen > MTP_DC_MAX) {
        printf("mtphid: gpio ack too large\n");
        return;
    }
    ack[0] = MTP_CMD_ACK_GPIO;
    put_le32(ack + 1, 0);
    memcpy(ack + 5, body, (size_t)len);
    dc_queue(DC_KIND_GPIO, 0, ack, alen);
}

static void kbd_parse_hid_descriptor(const uint8_t* desc, int len) {
    _kb_report_id = (int)hid_find_kbd_report_id(desc, len);
    _kb_fn_bit = -1;
    _fn_report_id = -1;
    _fn_report_bit = -1;
    _cons_report_id = -1;
    _cons_is_array = false;
    _cons_bit_off = 0;
    _cons_size = 0;
    _cons_count = 0;
    _vendor_report_id = -1;
    _vendor_bit_off = 0;
    _vendor_count = 0;

    uint32_t usage_page = 0;
    uint32_t report_id = 0;
    uint32_t report_size = 0;
    uint32_t report_count = 0;
    uint32_t usages[32];
    int usage_cnt = 0;
    uint32_t umin = 0, umax = 0;
    bool urange = false;
    int bit_off[256];
    memset(bit_off, 0, sizeof(bit_off));

    for (int off = 0; off < len; ) {
        uint8_t prefix = desc[off++];
        if (prefix == 0xFE) {
            if (off + 2 > len)
                break;
            int sz = desc[off];
            off += 2 + sz;
            continue;
        }
        int sc = prefix & 3;
        int sz = (sc == 3) ? 4 : sc;
        int type = (prefix >> 2) & 3;
        int tag = (prefix >> 4) & 0xf;
        if (off + sz > len)
            break;
        uint32_t val = 0;
        for (int i = 0; i < sz; i++)
            val |= (uint32_t)desc[off + i] << (i * 8);
        off += sz;

        if (type == 1) {
            if (tag == 0) usage_page = val;
            else if (tag == 7) report_size = val;
            else if (tag == 8) report_id = val & 0xffu;
            else if (tag == 9) report_count = val;
        } else if (type == 2) {
            if (tag == 0 && usage_cnt < 32)
                usages[usage_cnt++] = val;
            else if (tag == 1) { umin = val; urange = true; }
            else if (tag == 2) { umax = val; urange = true; }
        } else if (type == 0) {
            if (tag == 8) { /* Input */
                int cur_bit = bit_off[report_id];
                bool is_const = (val & 0x01u) != 0;
                bool is_var = (val & 0x02u) != 0;
                if (!is_const && report_size > 0 && report_count > 0) {
                    if (usage_page == 0x00ffu || usage_page == 0xff01u) {
                        for (uint32_t i = 0; i < report_count; i++) {
                            uint32_t u = (usage_cnt > 0)
                                    ? usages[i < (uint32_t)usage_cnt ? i : (uint32_t)(usage_cnt - 1)]
                                    : (urange ? (umin + i <= umax ? umin + i : umax) : 0);
                            if (u == 0x0003u && report_size == 1) {
                                if ((int)report_id == _kb_report_id ||
                                        (_kb_report_id == 0 && report_id == 0)) {
                                    _kb_fn_bit = cur_bit + (int)i;
                                } else if (_fn_report_id < 0) {
                                    _fn_report_id = (int)report_id;
                                    _fn_report_bit = cur_bit + (int)i;
                                }
                            }
                            if (report_id != (uint32_t)(_kb_report_id > 0 ? _kb_report_id : 0) &&
                                    report_size == 1 && is_var &&
                                    (_vendor_report_id < 0 || _vendor_report_id == (int)report_id)) {
                                if (_vendor_report_id < 0) {
                                    _vendor_report_id = (int)report_id;
                                    _vendor_bit_off = cur_bit;
                                }
                                if (_vendor_count < 16)
                                    _vendor_usages[_vendor_count++] = (uint16_t)u;
                            }
                        }
                    } else if (usage_page == 0x000cu && _cons_report_id < 0) {
                        _cons_report_id = (int)report_id;
                        _cons_bit_off = cur_bit;
                        _cons_size = (int)report_size;
                        _cons_is_array = !is_var;
                        _cons_count = (int)(report_count < 32 ? report_count : 32);
                        if (is_var) {
                            for (int i = 0; i < _cons_count; i++) {
                                uint32_t u = (usage_cnt > 0)
                                        ? usages[i < usage_cnt ? i : usage_cnt - 1]
                                        : (urange ? (umin + (uint32_t)i <= umax ? umin + (uint32_t)i : umax) : 0);
                                _cons_usages[i] = (uint16_t)u;
                            }
                        }
                    }
                }
                bit_off[report_id] += (int)(report_size * report_count);
            }
            usage_cnt = 0;
            urange = false;
        }
    }
    printf("mtphid: kbd desc rid=%d fn_bit=%d fn_rid=%d cons_rid=%d(arr=%d cnt=%d) vend_rid=%d\n",
            _kb_report_id, _kb_fn_bit, _fn_report_id,
            _cons_report_id, _cons_is_array ? 1 : 0, _cons_count,
            _vendor_report_id);
}

static void handle_init_msg(const uint8_t* body, int len) {
    if (len < 22 || body[0] != 0xf0 || body[1] != 0x01)
        return;
    uint8_t devid = body[3];
    char name[17];
    memcpy(name, body + 4, 16);
    name[16] = '\0';
    uint16_t more = get_le16(body + 20);

    if (devid < MTP_MAX_IFACES) {
        if (_ifaces[devid].name[0] == '\0') {
            memcpy(_ifaces[devid].name, name, 16);
            _ifaces[devid].name[16] = '\0';
        }
    }
    printf("mtphid: init dev=%u name=%s more=%u\n", devid, name, more);

    int off = 22;
    while (off + 4 <= len) {
        uint16_t type = get_le16(body + off);
        uint16_t blen = get_le16(body + off + 2);
        off += 4;
        if (off + blen > len) {
            printf("mtphid: init block truncated type=%u len=%u\n", type, blen);
            break;
        }
        const uint8_t* p = body + off;
        if (type == 0) {
            if ((!strcmp(name, "keyboard") || devid == MTP_INTERFACE_KEYBOARD) &&
                    blen > 0) {
                kbd_parse_hid_descriptor(p, blen);
            } else {
                printf("mtphid: dev=%u hid descriptor len=%u\n", devid, blen);
            }
        }
        else if (type == 1) {
            if (blen >= 4) {
                uint16_t gid = get_le16(p + 2);
                char gname[33];
                int n = blen - 4;
                if (n > 32)
                    n = 32;
                memcpy(gname, p + 4, (size_t)n);
                gname[n] = '\0';
                gpio_add(devid, gid, gname);
            }
        }
        else if (type == 7) {
            char product[33];
            int n = blen;
            if (n > 32)
                n = 32;
            memcpy(product, p, (size_t)n);
            product[n] = '\0';
            printf("mtphid: dev=%u product='%s'\n", devid, product);
        }
        else if (type == 2) {
            break; /* terminator block */
        }
        off += blen;
    }

    if (!more && devid < MTP_MAX_IFACES && devid != MTP_INTERFACE_COMM &&
            iface_name_known(name) && !_ifaces[devid].enable_sent) {
        if (!strcmp(name, "stm")) {
            iface_enable_queue(devid);
        } else if (_enable_gate || _stm_ready) {
            iface_enable_queue(devid);
        } else {
            _ifaces[devid].deferred = true;
            if (_enable_deadline_ms == 0)
                _enable_deadline_ms = kernel_tic_ms(0) + 1000ULL;
            printf("mtphid: defer dev=%u (%s) until STM ready\n", devid, name);
        }
    }
}

static void handle_device_ready(const uint8_t* body, int len) {
    if (len < 2 || body[0] != 0xf1)
        return;
    uint8_t devid = body[1];
    if (devid < MTP_MAX_IFACES) {
        _ifaces[devid].ready = true;
        printf("mtphid: ready dev=%u (%s)\n", devid, _ifaces[devid].name);
        if (!strcmp(_ifaces[devid].name, "stm")) {
            _stm_ready = true;
            _stm_devid = devid;
            _stm_query_needed = true;
            _enable_gate = true;
            _enable_deadline_ms = 0;
            _enable_pending = true;
        } else if (!strcmp(_ifaces[devid].name, "multi-touch")) {
            _tp_ready = true;
            _tp_dim_needed = true;
        } else if (!strcmp(_ifaces[devid].name, "actuator")) {
            _act_devid = devid;
            _act_ready = true;
            _act_init_needed = true;
            _act_retry_ms = 0;
        }
    }
}

static void handle_comm_report(const uint8_t* body, int len) {
    if (len <= 0)
        return;
    switch (body[0]) {
        case 0xf0:
            handle_init_msg(body, len);
            break;
        case 0xf1:
            handle_device_ready(body, len);
            break;
        case 0xa0:
            handle_gpio_request(body, len);
            break;
        default:
            break;
    }
}

static int sign_extend(int v, int bits) {
    int mask = 1 << (bits - 1);
    return (v ^ mask) - mask;
}

static void touchpad_dispatch_mouse(const uint8_t* body, int len) {
    uint8_t evt[HID_POINTER_EVENT_SIZE];
    memset(evt, 0, sizeof(evt));
    if (len >= 8 && body[0] == MT2_REPORT_ID) {
        evt[0] = body[1] & 0x07u;
        evt[1] = body[2];
        evt[2] = body[3];
    }
    else if (len >= 7) {
        evt[0] = body[0] & 0x07u;
        evt[1] = body[1];
        evt[2] = body[2];
    }
    else {
        return;
    }
    hid_dispatch_evt(HID_REPORT_ID_MOUSE, evt, HID_POINTER_EVENT_SIZE);
}

static uint16_t scale_coord(int v, int vmin, int vmax, int outmax) {
    if (v < vmin)
        v = vmin;
    if (v > vmax)
        v = vmax;
    long span = (long)(vmax - vmin);
    long out = (long)(v - vmin) * (long)outmax / span;
    if (out < 0)
        out = 0;
    if (out > outmax)
        out = outmax;
    return (uint16_t)out;
}

static bool touchpad_find_mtp_layout(const uint8_t* body, int len,
        int* start_out, unsigned* nf_out, uint8_t* buttons_out) {
    for (int s = 0; s <= 3; s++) {
        if (len < s + MTP_TP_HEADER_SIZE)
            continue;
        int rem = len - (s + MTP_TP_HEADER_SIZE);
        if (rem < 0 || (rem % MTP_TP_FINGER_SIZE) != 0)
            continue;
        int npoints = rem / MTP_TP_FINGER_SIZE;
        if (npoints > MTP_TP_MAX_FINGERS)
            continue;
        unsigned nf = body[s + 22];
        if (nf > (unsigned)npoints)
            continue;
        *start_out = s;
        *nf_out = nf;
        *buttons_out = body[s + 23];
        return true;
    }
    return false;
}

/* Linux magicmouse-mtp.h palm classification by controller contact class,
 * tool ellipse and broad touch.  Returns 0 clear, 1 candidate, 2 confirmed. */
static uint8_t touchpad_palm_signal(const uint8_t* f, bool landing,
        bool allow_light) {
    uint8_t cls = f[2]; /* unknown2 low byte */
    bool hand = (cls >= 6 && cls <= 8) || cls == 12 || cls == 13;
    if (!hand)
        return 0;
    int tool_major = (int16_t)get_le16(f + 12);
    int tool_minor = (int16_t)get_le16(f + 14);
    int touch_major = (int16_t)get_le16(f + 18);
    int wide = _tp_tool_res ? 12 * _tp_tool_res : 1200;
    if (wide > 32767)
        wide = 32767;
    int min_tool = _tp_tool_res ? (wide * 85 + 99) / 100 : 1020;
    if (min_tool > 32767)
        min_tool = 32767;
    bool broad = touch_major >= 680;
    if (tool_major > wide && tool_minor <= tool_major &&
            2 * tool_minor >= min_tool) {
        if (landing && (allow_light || broad) &&
                (long)tool_major * tool_minor >=
                    (long)min_tool * min_tool)
            return 2;
        return 1;
    }
    if (tool_major >= min_tool && broad)
        return 1;
    return 0;
}

static bool tp_bit(const uint8_t* m, unsigned id) {
    return (id < 256) && ((m[id >> 3] >> (id & 7)) & 1u);
}
static void tp_set_bit(uint8_t* m, unsigned id) {
    if (id < 256)
        m[id >> 3] |= (uint8_t)(1u << (id & 7));
}
static uint32_t tp_mask32(const uint8_t* m) {
    uint32_t v = 0;
    memcpy(&v, m, sizeof(v));
    return v;
}

static void touchpad_update_palms(const uint8_t* body, int start,
        unsigned nf, bool states_used) {
    uint8_t palms[32], cands[32], seen[32];
    memset(palms, 0, sizeof(palms));
    memset(cands, 0, sizeof(cands));
    memset(seen, 0, sizeof(seen));
    bool allow_light = _tp_tool_res != 0;
    if (!allow_light && nf > 1) {
        for (unsigned i = 0; i < nf; i++) {
            const uint8_t* f = body + start + MTP_TP_HEADER_SIZE +
                    i * MTP_TP_FINGER_SIZE;
            uint8_t id = f[0];
            int16_t touch_major = (int16_t)get_le16(f + 18);
            bool surface = states_used
                    ? ((f[1] == MTP_TP_STATE_MAKE ||
                        f[1] == MTP_TP_STATE_TOUCH) && touch_major > 0)
                    : touch_major > 0;
            if (tp_bit(_tp_palm_ids, id) && tp_bit(_tp_palm_landed, id) &&
                    surface) {
                allow_light = true;
                break;
            }
        }
    }
    for (unsigned i = 0; i < nf; i++) {
        const uint8_t* f = body + start + MTP_TP_HEADER_SIZE +
                i * MTP_TP_FINGER_SIZE;
        uint8_t id = f[0];
        uint8_t state = f[1];
        if (state == MTP_TP_STATE_NONE || state == MTP_TP_STATE_OUT)
            continue;
        int16_t touch_major = (int16_t)get_le16(f + 18);
        bool surface = states_used
                ? ((state == MTP_TP_STATE_MAKE ||
                    state == MTP_TP_STATE_TOUCH) && touch_major > 0)
                : touch_major > 0;
        if (surface || tp_bit(_tp_palm_landed, id))
            tp_set_bit(seen, id);
        bool landing = surface && !tp_bit(_tp_palm_landed, id);
        uint8_t sig = touchpad_palm_signal(f, landing, allow_light);
        if (sig == 1)
            tp_set_bit(cands, id);
        if (tp_bit(_tp_palm_ids, id) || sig == 2 ||
                (sig == 1 && tp_bit(_tp_palm_cands, id)))
            tp_set_bit(palms, id);
    }
    memcpy(_tp_palm_ids, palms, sizeof(_tp_palm_ids));
    memcpy(_tp_palm_cands, cands, sizeof(_tp_palm_cands));
    memcpy(_tp_palm_landed, seen, sizeof(_tp_palm_landed));
}

static void touchpad_dispatch_mtp(const uint8_t* body, int start,
        unsigned nf, uint8_t buttons) {
    touchpad_evt_t evt;
    memset(&evt, 0, sizeof(evt));
    evt.buttons = (uint8_t)(buttons & 0x07u);

    int xspan = _tp_max_x - _tp_min_x;
    int yspan = _tp_max_y - _tp_min_y;
    if (xspan <= 0) {
        _tp_min_x = MTP_TP_FALLBACK_MIN_X;
        _tp_max_x = MTP_TP_FALLBACK_MAX_X;
        xspan = _tp_max_x - _tp_min_x;
    }
    if (yspan <= 0) {
        _tp_min_y = MTP_TP_FALLBACK_MIN_Y;
        _tp_max_y = MTP_TP_FALLBACK_MAX_Y;
        yspan = _tp_max_y - _tp_min_y;
    }
    evt.x_max = xspan > 0xffff ? 0xffff : (uint16_t)xspan;
    evt.y_max = yspan > 0xffff ? 0xffff : (uint16_t)yspan;

    bool states_used = false;
    if (nf > 0) {
        bool any_state = false;
        bool valid = true;
        bool seen[256];
        memset(seen, 0, sizeof(seen));
        for (unsigned i = 0; i < nf; i++) {
            const uint8_t* f = body + start + MTP_TP_HEADER_SIZE +
                    i * MTP_TP_FINGER_SIZE;
            uint8_t id = f[0];
            uint8_t state = f[1];
            int16_t touch_major = (int16_t)get_le16(f + 18);
            /* Idle/out-of-range slots with zero area are ignored, as in
             * magicmouse_mtp_select_paths(); they commonly reuse id 0. */
            if ((state == MTP_TP_STATE_NONE ||
                 state == MTP_TP_STATE_OUT) && touch_major <= 0)
                continue;
            if (state != 0)
                any_state = true;
            if (state == 0 || state > MTP_TP_STATE_OUT)
                valid = false;
            if (seen[id]) {
                valid = false;
            }
            else {
                seen[id] = true;
            }
        }
        states_used = any_state && valid;
    }
    touchpad_update_palms(body, start, nf, states_used);

    const uint8_t* fingers = body + start + MTP_TP_HEADER_SIZE;
    int count = 0;
    for (unsigned i = 0; i < nf && count < HID_TOUCHPAD_MAX_CONTACTS; i++) {
        const uint8_t* f = fingers + i * MTP_TP_FINGER_SIZE;
        uint8_t id = f[0];
        uint8_t state = f[1];
        int16_t abs_x = (int16_t)get_le16(f + 4);
        int16_t abs_y = (int16_t)get_le16(f + 6);
        int16_t touch_major = (int16_t)get_le16(f + 18);
        int16_t touch_minor = (int16_t)get_le16(f + 20);
        bool on_surface;
        if (states_used)
            on_surface = (state == MTP_TP_STATE_MAKE ||
                          state == MTP_TP_STATE_TOUCH) && touch_major > 0;
        else
            on_surface = touch_major > 0;
        if (!on_surface)
            continue;
        if (tp_bit(_tp_palm_ids, id) || tp_bit(_tp_palm_cands, id))
            continue;
        touchpad_contact_t* c = &evt.contacts[count++];
        c->id = id;
        c->tip = 1;
        c->confidence = 1;
        c->x = scale_coord(abs_x, _tp_min_x, _tp_max_x,
                evt.x_max ? evt.x_max : xspan);
        c->y = scale_coord(-(int)abs_y, -_tp_max_y, -_tp_min_y,
                evt.y_max ? evt.y_max : yspan);
        c->width = touch_major > 0 ? (touch_major > 255 ? 255 : (uint8_t)touch_major) : 0;
        c->height = touch_minor > 0 ? (touch_minor > 255 ? 255 : (uint8_t)touch_minor) : 0;
    }
    evt.contact_count = (uint8_t)count;
    evt.in_range = count > 0 ? 1 : 0;

    uint8_t payload[HID_MAX_EVENT_SIZE];
    memset(payload, 0, sizeof(payload));
    memcpy(payload, &evt, sizeof(evt));
    hid_dispatch_evt(HID_REPORT_ID_TOUCHPAD, payload, HID_TOUCHPAD_EVENT_SIZE);
}

static void touchpad_dispatch_mt(const uint8_t* body, int len, int header_size) {
    int raw = (len - header_size) / MT2_FINGER_SIZE;
    if (raw > 15)
        raw = 15;

    touchpad_evt_t evt;
    memset(&evt, 0, sizeof(evt));
    evt.buttons = (uint8_t)(body[header_size - MT2_HEADER_SIZE + 1] & 0x07u);
    evt.x_max = MT2_MAX_X;
    evt.y_max = MT2_MAX_Y;

    int count = 0;
    for (int i = 0; i < raw && count < HID_TOUCHPAD_MAX_CONTACTS; i++) {
        const uint8_t* t = body + header_size + i * MT2_FINGER_SIZE;
        if ((t[3] & 0xc0u) != 0x80u)
            continue;
        int32_t x_raw = ((int32_t)(t[1] & 0x1fu) << 8) | t[0];
        int32_t x = sign_extend(x_raw, 13);
        int32_t y_raw = ((int32_t)(t[3] & 0x03u) << 11) |
                        ((int32_t)t[2] << 3) | (t[1] >> 5);
        int32_t y = -sign_extend(y_raw, 13);
        touchpad_contact_t* c = &evt.contacts[count++];
        c->id = (uint8_t)(t[8] & 0x0fu);
        c->tip = 1;
        c->confidence = 1;
        c->x = scale_coord(x, MT2_RAW_MIN_X, MT2_RAW_MAX_X, MT2_MAX_X);
        c->y = scale_coord(y, MT2_RAW_MIN_Y, MT2_RAW_MAX_Y, MT2_MAX_Y);
        c->width = (uint8_t)(t[4] >> 1);
        c->height = (uint8_t)(t[5] >> 1);
    }
    evt.contact_count = (uint8_t)count;
    evt.in_range = count > 0 ? 1 : 0;

    uint8_t payload[HID_MAX_EVENT_SIZE];
    memset(payload, 0, sizeof(payload));
    memcpy(payload, &evt, sizeof(evt));
    hid_dispatch_evt(HID_REPORT_ID_TOUCHPAD, payload, HID_TOUCHPAD_EVENT_SIZE);
}

static void kbd_fnmode_load(void) {
    int fd = open("/tmp/mtphid.fnmode", O_RDONLY);
    if (fd < 0)
        return;
    char b[16];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return;
    int v = atoi(b);
    if (v >= 0 && v <= 2)
        _kb_fnmode = v;
}

static void kbd_fnmode_save(void) {
    int fd = open("/tmp/mtphid.fnmode", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[16];
    int n = snprintf(b, sizeof(b), "%d\n", _kb_fnmode);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static bool kbd_act_repeatable(uint8_t act) {
    return act == KBD_ACT_BRIGHT_DOWN || act == KBD_ACT_BRIGHT_UP ||
           act == KBD_ACT_KBD_BRIGHT_DOWN || act == KBD_ACT_KBD_BRIGHT_UP ||
           act == KBD_ACT_VOL_DOWN || act == KBD_ACT_VOL_UP;
}

static void kbd_media_enqueue(uint8_t act) {
    if (act == KBD_ACT_NONE || _media_q_count >= KBD_MEDIA_Q_LEN)
        return;
    int tail = (_media_q_head + _media_q_count) % KBD_MEDIA_Q_LEN;
    _media_q[tail] = act;
    _media_q_count++;
    _kb_media_events++;
}

static void kbd_send_dev_cmd(const char* dev, const char* cmd) {
    char* ret = dev_cmd(dev, cmd);
    if (ret != NULL)
        free(ret);
}

static void kbd_send_x_cntl(int cmd) {
    int xpid = dev_get_pid("/dev/x");
    if (xpid <= 0)
        return;
    dev_cntl_by_pid(xpid, cmd, NULL, NULL);
}

static void kbd_media_execute(uint8_t act) {
    switch (act) {
        case KBD_ACT_BRIGHT_DOWN:
            kbd_send_dev_cmd("/dev/disp0", "brightness down 16");
            break;
        case KBD_ACT_BRIGHT_UP:
            kbd_send_dev_cmd("/dev/disp0", "brightness up 16");
            break;
        case KBD_ACT_LAUNCHER:
            kbd_send_x_cntl(X_DCNTL_LAUNCHER);
            break;
        case KBD_ACT_NEXT_FOCUS:
            kbd_send_x_cntl(X_DCNTL_NEXT_FOCUS);
            break;
        case KBD_ACT_KBD_BRIGHT_DOWN:
            kbd_send_dev_cmd("/dev/kbdlight0", "brightness down 16");
            break;
        case KBD_ACT_KBD_BRIGHT_UP:
            kbd_send_dev_cmd("/dev/kbdlight0", "brightness up 16");
            break;
        case KBD_ACT_PREV:
            printf("mtphid: media prev\n");
            break;
        case KBD_ACT_PLAY_PAUSE:
            printf("mtphid: media play/pause\n");
            break;
        case KBD_ACT_NEXT:
            printf("mtphid: media next\n");
            break;
        case KBD_ACT_MUTE:
            kbd_send_dev_cmd("/dev/sound0", "volume mute");
            break;
        case KBD_ACT_VOL_DOWN:
            kbd_send_dev_cmd("/dev/sound0", "volume down 5");
            break;
        case KBD_ACT_VOL_UP:
            kbd_send_dev_cmd("/dev/sound0", "volume up 5");
            break;
        default:
            break;
    }
}

static void kbd_media_pump(uint64_t now_ms) {
    while (_media_q_count > 0) {
        uint8_t act = _media_q[_media_q_head];
        _media_q_head = (_media_q_head + 1) % KBD_MEDIA_Q_LEN;
        _media_q_count--;
        kbd_media_execute(act);
    }
    if (_kb_repeat_act != KBD_ACT_NONE) {
        if ((_kb_media_held & (1u << _kb_repeat_act)) == 0) {
            _kb_repeat_act = KBD_ACT_NONE;
        } else if (now_ms >= _kb_repeat_ms) {
            _kb_repeat_ms = now_ms + 120ULL;
            kbd_media_execute(_kb_repeat_act);
        }
    }
}

static uint8_t kbd_consumer_to_act(uint16_t usage) {
    switch (usage) {
        case 0x006fu: return KBD_ACT_BRIGHT_UP;
        case 0x0070u: return KBD_ACT_BRIGHT_DOWN;
        case 0x0079u: return KBD_ACT_KBD_BRIGHT_UP;
        case 0x007au: return KBD_ACT_KBD_BRIGHT_DOWN;
        case 0x00b5u: return KBD_ACT_NEXT;
        case 0x00b6u: return KBD_ACT_PREV;
        case 0x00cdu: return KBD_ACT_PLAY_PAUSE;
        case 0x00e2u: return KBD_ACT_MUTE;
        case 0x00e9u: return KBD_ACT_VOL_UP;
        case 0x00eau: return KBD_ACT_VOL_DOWN;
        default: return KBD_ACT_NONE;
    }
}

static uint8_t kbd_vendor_to_act(uint16_t usage) {
    switch (usage) {
        case 0x0004u: return KBD_ACT_LAUNCHER;
        case 0x0005u: return KBD_ACT_NEXT_FOCUS;
        case 0x0008u: return KBD_ACT_KBD_BRIGHT_DOWN;
        case 0x0009u: return KBD_ACT_KBD_BRIGHT_UP;
        default: return KBD_ACT_NONE;
    }
}

static uint8_t kbd_fkey_to_act(uint8_t kc) {
    switch (kc) {
        case 0x3au: return KBD_ACT_BRIGHT_DOWN;     /* F1 */
        case 0x3bu: return KBD_ACT_BRIGHT_UP;       /* F2 */
        case 0x3cu: return KBD_ACT_LAUNCHER;        /* F3 */
        case 0x3du: return KBD_ACT_NEXT_FOCUS;      /* F4 */
        case 0x3eu: return KBD_ACT_KBD_BRIGHT_DOWN; /* F5 */
        case 0x3fu: return KBD_ACT_KBD_BRIGHT_UP;   /* F6 */
        case 0x40u: return KBD_ACT_PREV;            /* F7 */
        case 0x41u: return KBD_ACT_PLAY_PAUSE;      /* F8 */
        case 0x42u: return KBD_ACT_NEXT;            /* F9 */
        case 0x43u: return KBD_ACT_MUTE;            /* F10 */
        case 0x44u: return KBD_ACT_VOL_DOWN;        /* F11 */
        case 0x45u: return KBD_ACT_VOL_UP;          /* F12 */
        default: return KBD_ACT_NONE;
    }
}

static uint32_t hid_extract_bits(const uint8_t* data, int len, int bit_off, int bits) {
    if (bit_off < 0 || bits <= 0 || bits > 32)
        return 0;
    uint32_t v = 0;
    for (int i = 0; i < bits; i++) {
        int pos = bit_off + i;
        int bi = pos >> 3;
        if (bi >= len)
            break;
        if ((data[bi] >> (pos & 7)) & 1u)
            v |= 1u << i;
    }
    return v;
}

static void kbd_update_media_mask(uint32_t new_mask) {
    uint32_t pressed = new_mask & ~_kb_media_held;
    _kb_media_held = new_mask;
    if (!pressed) {
        if (_kb_repeat_act != KBD_ACT_NONE &&
                (_kb_media_held & (1u << _kb_repeat_act)) == 0)
            _kb_repeat_act = KBD_ACT_NONE;
        return;
    }
    uint64_t now = kernel_tic_ms(0);
    for (uint8_t act = 1; act <= KBD_ACT_VOL_UP; act++) {
        if (!(pressed & (1u << act)))
            continue;
        kbd_media_enqueue(act);
        if (kbd_act_repeatable(act)) {
            _kb_repeat_act = act;
            _kb_repeat_ms = now + 400ULL;
        }
    }
}

static void handle_keyboard_report(const uint8_t* body, int len) {
    if (len <= 0)
        return;
    /* Apple Vendor Top-Case report (Usage Page 0xFF01 / 0x00FF), which may
     * carry both the Fn/Globe bit (0x0003) and top-case media usages. */
    if (_vendor_report_id > 0 && body[0] == (uint8_t)_vendor_report_id) {
        const uint8_t* p = body + 1;
        int plen = len - 1;
        uint32_t mask = 0;
        bool has_fn = false;
        bool fn_val = false;
        for (int i = 0; i < _vendor_count; i++) {
            bool on = hid_extract_bits(p, plen, _vendor_bit_off + i, 1) != 0;
            if (_vendor_usages[i] == 0x0003u) {
                has_fn = true;
                fn_val = on;
            }
            if (!on)
                continue;
            uint8_t act = kbd_vendor_to_act(_vendor_usages[i]);
            if (act != KBD_ACT_NONE)
                mask |= 1u << act;
        }
        if (has_fn)
            _kb_fn_down = fn_val;
        else if (_vendor_report_id == _fn_report_id)
            _kb_fn_down = hid_extract_bits(p, plen, _fn_report_bit, 1) != 0;
        kbd_update_media_mask(mask);
        return;
    }
    /* Standalone Apple Fn/Globe report (when separate from vendor/kbd). */
    if (_fn_report_id > 0 && body[0] == (uint8_t)_fn_report_id) {
        _kb_fn_down = hid_extract_bits(body + 1, len - 1, _fn_report_bit, 1) != 0;
        return;
    }
    /* HID Consumer Control report (Usage Page 0x0C).  When the descriptor
       carries a consumer field inside the keyboard report ID, the keyboard
       layout takes precedence over that shared report ID. */
    bool shared_kbd_cons = (_kb_report_id > 0 &&
            _cons_report_id == _kb_report_id &&
            body[0] == (uint8_t)_kb_report_id && len >= 9);
    if (!shared_kbd_cons &&
            ((_cons_report_id > 0 && body[0] == (uint8_t)_cons_report_id) ||
             (_cons_report_id < 0 && _kb_report_id == 1 && body[0] == 0x02 &&
              len >= 2 && len <= 4))) {
        const uint8_t* p = body + 1;
        int plen = len - 1;
        uint32_t mask = 0;
        if (_cons_report_id > 0) {
            if (_cons_is_array) {
                for (int i = 0; i < _cons_count; i++) {
                    uint16_t u = (uint16_t)hid_extract_bits(p, plen,
                            _cons_bit_off + i * _cons_size, _cons_size);
                    uint8_t act = kbd_consumer_to_act(u);
                    if (act != KBD_ACT_NONE)
                        mask |= 1u << act;
                }
            } else {
                for (int i = 0; i < _cons_count; i++) {
                    if (hid_extract_bits(p, plen, _cons_bit_off + i, 1)) {
                        uint8_t act = kbd_consumer_to_act(_cons_usages[i]);
                        if (act != KBD_ACT_NONE)
                            mask |= 1u << act;
                    }
                }
            }
        } else if (plen >= 2) {
            uint8_t act = kbd_consumer_to_act(get_le16(p));
            if (act != KBD_ACT_NONE)
                mask |= 1u << act;
        }
        kbd_update_media_mask(mask);
        return;
    }

    const uint8_t* rep = NULL;
    int rlen = 0;
    if (_kb_report_id > 0) {
        if (len >= 9 && body[0] == (uint8_t)_kb_report_id) {
            rep = body + 1;
            rlen = len - 1;
        } else {
            return;
        }
    } else if (len >= 9 && body[0] == 0x01) {
        rep = body + 1;
        rlen = len - 1;
    } else if (len >= 8) {
        rep = body;
        rlen = len;
    }
    if (rep == NULL)
        return;

    /* Extract trailing Apple Fn/Globe bit (byte 8 of payload = byte 9 of report). */
    if (_kb_fn_bit >= 0) {
        _kb_fn_down = hid_extract_bits(rep, rlen, _kb_fn_bit, 1) != 0;
    } else if (rlen >= 9) {
        _kb_fn_down = (rep[8] & 0x01u) != 0;
    }

    bool do_media = (_kb_fnmode == 1 && !_kb_fn_down) ||
                    (_kb_fnmode == 2 && _kb_fn_down);
    uint8_t evt[HID_KEYBOARD_EVENT_SIZE];
    memset(evt, 0, sizeof(evt));
    evt[0] = rep[0];
    evt[1] = rep[1];
    int out_idx = 2;
    uint32_t media_mask = 0;
    for (int i = 2; i < 8; i++) {
        uint8_t kc = rep[i];
        if (kc == 0)
            continue;
        if (do_media) {
            uint8_t act = kbd_fkey_to_act(kc);
            if (act != KBD_ACT_NONE) {
                media_mask |= 1u << act;
                continue;
            }
        }
        if (_kb_fn_down) {
            if (kc == 0x2au) kc = 0x4cu;      /* Fn+Backspace -> Delete */
            else if (kc == 0x50u) kc = 0x4au; /* Fn+Left -> Home */
            else if (kc == 0x4fu) kc = 0x4du; /* Fn+Right -> End */
            else if (kc == 0x52u) kc = 0x4bu; /* Fn+Up -> PageUp */
            else if (kc == 0x51u) kc = 0x4eu; /* Fn+Down -> PageDown */
            else if (kc == 0x28u) kc = 0x58u; /* Fn+Return -> KP_Enter */
        }
        if (out_idx < 8)
            evt[out_idx++] = kc;
    }
    kbd_update_media_mask(media_mask);
    hid_dispatch_evt(HID_REPORT_ID_KEYBOARD, evt, HID_KEYBOARD_EVENT_SIZE);
    _kb_reports++;
}

static void handle_touchpad_report(const uint8_t* body, int len) {
    int start = 0;
    unsigned nf = 0;
    uint8_t buttons = 0;
    if (touchpad_find_mtp_layout(body, len, &start, &nf, &buttons)) {
        touchpad_dispatch_mtp(body, start, nf, buttons);
        _tp_mt_reports++;
        return;
    }
    if (len >= 1 && body[0] == MT2_REPORT_ID) {
        if (len == 8) {
            touchpad_dispatch_mouse(body, len);
            _tp_mouse_reports++;
            return;
        }
        if (len >= MT2_HEADER_SIZE &&
                ((len - MT2_HEADER_SIZE) % MT2_FINGER_SIZE) == 0) {
            touchpad_dispatch_mt(body, len, MT2_HEADER_SIZE);
            _tp_mt_reports++;
            return;
        }
    }
    if (len == 7) {
        touchpad_dispatch_mouse(body, len);
        _tp_mouse_reports++;
        return;
    }
    if (len >= MT2_HEADER_SIZE - 1 &&
            ((len - (MT2_HEADER_SIZE - 1)) % MT2_FINGER_SIZE) == 0) {
        touchpad_dispatch_mt(body, len, MT2_HEADER_SIZE - 1);
        _tp_mt_reports++;
        return;
    }
    _tp_other_reports++;
    static int other_logs;
    if (other_logs < 8) {
        other_logs++;
        printf("mtphid: touchpad unhandled len=%d first=%02x %02x %02x %02x\n",
                len, len > 0 ? body[0] : 0, len > 1 ? body[1] : 0,
                len > 2 ? body[2] : 0, len > 3 ? body[3] : 0);
    }
}

static void mtp_handle_rx_frame(uint8_t devid, uint8_t seq,
        const uint8_t* payload, int size) {
    if (size < 8)
        return;
    uint8_t flags = payload[0];
    uint16_t ilen = get_le16(payload + 2);
    uint32_t retcode = get_le32(payload + 4);
    const uint8_t* body = payload + 8;
    int blen = ilen;
    if (blen > size - 8)
        blen = size - 8;

    if ((flags & 0xc0u) != 0) {
        if (_sync.active && devid == _sync.devid && flags == _sync.flags &&
                seq == _sync.seq && blen >= 1 &&
                body[0] == _sync.report_id) {
            _sync.retcode = retcode;
            size_t copy = (size_t)(blen - 1);
            if (_sync.resp != NULL && _sync.resp_cap > 0) {
                if (copy > _sync.resp_cap)
                    copy = _sync.resp_cap;
                memcpy(_sync.resp, body + 1, copy);
            }
            _sync.resp_len = copy;
            _sync.got = true;
            return;
        }
        if (devid == MTP_INTERFACE_COMM && flags == MTP_FLAGS_SET_REPORT &&
                blen >= 1) {
            uint8_t cmd = body[0];
            if (_dc_inflight && cmd == _dc_cmd) {
                if (_dc_inflight_kind == DC_KIND_ENABLE &&
                        _dc_inflight_devid < MTP_MAX_IFACES) {
                    _ifaces[_dc_inflight_devid].enable_acked = true;
                    printf("mtphid: enabled dev=%u (%s)\n",
                            _dc_inflight_devid,
                            _ifaces[_dc_inflight_devid].name);
                    if (_dc_inflight_devid == MTP_INTERFACE_MULTITOUCH)
                        _tp_start_pending = true;
                }
                _dc_inflight = false;
            }
            else {
                printf("mtphid: unexpected control ack 0x%02x seq=%u\n", cmd, seq);
            }
            return;
        }
        static int ack_logs;
        if (ack_logs < 8) {
            ack_logs++;
            printf("mtphid: iface%u cmd resp flags=%02x seq=%u len=%d first=%02x ret=%08x\n",
                    devid, flags, seq, blen, blen > 0 ? body[0] : 0, retcode);
        }
        return;
    }

    if (devid >= MTP_MAX_IFACES)
        return;
    if (devid == MTP_INTERFACE_COMM) {
        handle_comm_report(body, blen);
        return;
    }
    const char* name = _ifaces[devid].name;
    if (!strcmp(name, "keyboard") ||
            (devid == MTP_INTERFACE_KEYBOARD && name[0] == '\0'))
        handle_keyboard_report(body, blen);
    else if (!strcmp(name, "multi-touch") ||
            (devid == MTP_INTERFACE_MULTITOUCH && name[0] == '\0'))
        handle_touchpad_report(body, blen);
}

static void mtp_parse_rxbuf(void) {
    while (_rxlen >= 8) {
        if (_rxbuf[0] != 8) {
            memmove(_rxbuf, _rxbuf + 1, (size_t)(_rxlen - 1));
            _rxlen--;
            continue;
        }
        uint16_t size = get_le16(_rxbuf + 2);
        if ((size & 3u) != 0 || size > MTP_RX_BUF_SIZE - 16) {
            printf("mtphid: bad MTP size=%u\n", size);
            memmove(_rxbuf, _rxbuf + 1, (size_t)(_rxlen - 1));
            _rxlen--;
            continue;
        }
        int need = 8 + size + 4;
        if (_rxlen < need)
            return;
        uint32_t expect = mtp_checksum(_rxbuf, 8 + size);
        uint32_t got = get_le32(_rxbuf + 8 + size);
        if (expect != got) {
            printf("mtphid: MTP checksum mismatch exp=%08x got=%08x\n", expect, got);
            memmove(_rxbuf, _rxbuf + 1, (size_t)(_rxlen - 1));
            _rxlen--;
            continue;
        }
        uint8_t seq = _rxbuf[4];
        uint8_t devid = _rxbuf[5];
        mtp_handle_rx_frame(devid, seq, _rxbuf + 8, size);
        memmove(_rxbuf, _rxbuf + need, (size_t)(_rxlen - need));
        _rxlen -= need;
    }
}

static bool asc_send_mgmt(uint64_t msg0) {
    if (_asc == NULL)
        return false;
    struct asc_message m;
    m.msg0 = msg0;
    m.msg1 = 0;
    return asc_send(_asc, &m);
}

static void asc_service(void) {
    if (_asc == NULL)
        return;
    struct asc_message m;
    while (asc_recv(_asc, &m)) {
        uint8_t ep = (uint8_t)(m.msg1 & 0xffu);
        uint8_t type = (uint8_t)((m.msg0 >> 52) & 0xffu);
        if (ep != 0) {
            /* Live handoff: service syslog/OSLog write notifications by
               echoing them back like the host RTKit handler does. */
            if (ep == 2 || ep == 8)
                (void)asc_send(_asc, &m);
            continue;
        }
        if (type == 3) {
            asc_send_mgmt(4ULL << 52); /* Pong */
        }
        else if (type == 0xb) {
            printf("mtphid: AP power state %x\n", (unsigned)(m.msg0 & 0xffffu));
        }
        else if (type == 7) {
            printf("mtphid: IOP power state %x\n", (unsigned)(m.msg0 & 0xffffu));
        }
    }
}

static bool mtp_asc_boot(void) {
    _asc = asc_init("/arm-io/mtp");
    if (_asc == NULL) {
        printf("mtphid: failed to init MTP ASC\n");
        return false;
    }
    bool was_running = asc_cpu_running(_asc);
    printf("mtphid: MTP ASC pre-state running=%d can_recv=%d\n",
            was_running ? 1 : 0, asc_can_recv(_asc) ? 1 : 0);
    if (was_running) {
        /* The bootloader/iBoot already started MTP and handed over a live
           RTKit session. Sending a cold IOP INIT/HELLO sequence would only
           disturb it; adopt the running CPU and read DockChannel directly. */
        _asc_ready = true;
        printf("mtphid: MTP live handoff detected, skipping ASC boot\n");
        return true;
    }
    asc_cpu_start(_asc);

    struct asc_message m;
    uint64_t start = m4_time_us();
    uint64_t deadline = timeout_calculate(2000000);
    bool sent_iop = false;
    bool sent_ap = false;
    bool got_epmap = false;
    uint32_t iop_state = 0;
    uint32_t ap_state = 0;

    while (!timeout_expired(deadline)) {
        bool got_msg = false;
        while (asc_recv(_asc, &m)) {
            got_msg = true;
            uint8_t ep = (uint8_t)(m.msg1 & 0xffu);
            if (ep != 0)
                continue;
            uint8_t type = (uint8_t)((m.msg0 >> 52) & 0xffu);
            switch (type) {
                case 1: {
                    uint32_t min_ver = (uint32_t)(m.msg0 & 0xffffu);
                    uint32_t max_ver = (uint32_t)((m.msg0 >> 16) & 0xffffu);
                    uint32_t want = max_ver;
                    uint64_t ack = (2ULL << 52) |
                                   ((uint64_t)want << 16) | want;
                    printf("mtphid: ASC Hello versions %u..%u -> %u\n",
                            min_ver, max_ver, want);
                    asc_send_mgmt(ack);
                    break;
                }
                case 8: {
                    uint32_t base = (uint32_t)((m.msg0 >> 32) & 0x7u);
                    uint32_t bitmap = (uint32_t)(m.msg0 & 0xffffffffu);
                    bool last = (m.msg0 & (1ULL << 51)) != 0;
                    printf("mtphid: ASC EPMap base=%u bitmap=%08x last=%d\n",
                            base, bitmap, last ? 1 : 0);
                    uint64_t ack = (8ULL << 52) | ((uint64_t)base << 32) |
                                   (last ? (1ULL << 51) : 0) |
                                   (last ? 0ULL : 1ULL);
                    asc_send_mgmt(ack);
                    if (last) {
                        got_epmap = true;
                        if (!sent_ap) {
                            asc_send_mgmt((0xbULL << 52) | 0x20ULL);
                            sent_ap = true;
                        }
                    }
                    break;
                }
                case 7:
                    iop_state = (uint32_t)(m.msg0 & 0xffffu);
                    printf("mtphid: ASC IOP power ack %x\n", iop_state);
                    break;
                case 0xb:
                    ap_state = (uint32_t)(m.msg0 & 0xffffu);
                    printf("mtphid: ASC AP power ack %x\n", ap_state);
                    break;
                case 4:
                    break; /* Pong */
                case 3:
                    asc_send_mgmt(4ULL << 52);
                    break;
                default:
                    printf("mtphid: ASC mgmt type %u\n", type);
                    break;
            }
        }
        if (got_epmap && iop_state == 0x20u && ap_state == 0x20u)
            break;
        if (!sent_iop && m4_time_us() - start > 200000ULL) {
            asc_send_mgmt((6ULL << 52) | 0x220ULL);
            sent_iop = true;
        }
        if (!got_msg)
            usleep(1000);
    }
    _asc_ready = got_epmap && iop_state == 0x20u && ap_state == 0x20u;
    if (!_asc_ready)
        printf("mtphid: MTP ASC boot did not complete (epmap=%d iop=%x ap=%x)\n",
                got_epmap ? 1 : 0, iop_state, ap_state);
    else
        printf("mtphid: MTP ASC boot complete\n");
    return _asc_ready;
}

#define MTP_FW_MAX_SIZE (1024u * 1024u)
#define MTP_FW_IFACE_MULTITOUCH 1u
#define MTP_GPIO_AFE_RESET_RAW_ASSERT 0u
#define MTP_GPIO_AFE_RESET_RAW_RELEASE 1u

static bool smc_afe_reset_set(bool asserted) {
    smc_dev_t* smc = smc_get();
    if (smc == NULL)
        return false;
    u32 value = MTP_GPIO_AFE_RESET_CMD |
            (asserted ? MTP_GPIO_AFE_RESET_RAW_ASSERT
                      : MTP_GPIO_AFE_RESET_RAW_RELEASE);
    int r = smc_write_u32(smc, MTP_GPIO_AFE_RESET_KEY, value);
    printf("mtphid: afe-reset %s val=%08x r=%d\n",
            asserted ? "assert" : "release", value, r);
    return r == 0;
}

static bool read_whole_file(const char* path, uint8_t** out, size_t* out_len) {
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return false;
    uint8_t* buf = (uint8_t*)malloc(MTP_FW_MAX_SIZE);
    if (buf == NULL) {
        close(fd);
        return false;
    }
    size_t len = 0;
    bool ok = true;
    while (len < MTP_FW_MAX_SIZE) {
        ssize_t n = read(fd, buf + len, MTP_FW_MAX_SIZE - len);
        if (n < 0) {
            ok = false;
            break;
        }
        if (n == 0)
            break;
        len += (size_t)n;
    }
    close(fd);
    if (!ok || len == 0) {
        free(buf);
        return false;
    }
    *out = buf;
    *out_len = len;
    return true;
}

static bool load_tp_firmware(void) {
    if (_fw_data != NULL && _fw_size > 0)
        return true;
    static const char* paths[] = {
        "/usr/lib/firmware/apple/tpmtfw-j604.bin",
        "/etc/firmware/apple/tpmtfw-j604.bin",
    };
    uint8_t* raw = NULL;
    size_t raw_len = 0;
    const char* used = NULL;
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        if (read_whole_file(paths[i], &raw, &raw_len)) {
            used = paths[i];
            break;
        }
    }
    if (raw == NULL) {
        printf("mtphid: touchpad firmware apple/tpmtfw-j604.bin not found\n");
        return false;
    }
    if (raw_len < 32) {
        printf("mtphid: touchpad firmware too short (%u) from %s\n",
                (unsigned)raw_len, used);
        free(raw);
        return false;
    }
    uint32_t magic = get_le32(raw);
    uint32_t version = get_le32(raw + 4);
    uint32_t hdr_len = get_le32(raw + 8);
    uint32_t data_len = get_le32(raw + 12);
    uint32_t iface_off = get_le32(raw + 16);
    if (magic != MTP_FW_MAGIC || version != MTP_FW_VERSION ||
            hdr_len < 32 || hdr_len > raw_len ||
            data_len == 0 || (size_t)hdr_len + (size_t)data_len > raw_len ||
            iface_off >= data_len) {
        printf("mtphid: invalid touchpad firmware header magic=%08x ver=%u "
                "hdr=%u data=%u iface_off=%u file=%u\n",
                magic, version, hdr_len, data_len, iface_off, (unsigned)raw_len);
        free(raw);
        return false;
    }
    uint8_t* data = (uint8_t*)malloc(data_len);
    if (data == NULL) {
        free(raw);
        return false;
    }
    memcpy(data, raw + hdr_len, data_len);
    free(raw);
    if (iface_off != 0)
        data[iface_off] = MTP_FW_IFACE_MULTITOUCH;
    _fw_data = data;
    _fw_size = data_len;
    printf("mtphid: loaded touchpad firmware %s size=%u hdr=%u iface_off=%u\n",
            used, data_len, hdr_len, iface_off);
    return true;
}

static bool map_tp_firmware(void) {
    if (_fw_dva != 0 && _fw_buf != NULL)
        return true;
    if (_fw_data == NULL || _fw_size == 0)
        return false;
    if (_mtp_dart == NULL) {
        _mtp_dart = dart_init_adt("/arm-io/dart-mtp", 0, 0, true);
        if (_mtp_dart == NULL) {
            printf("mtphid: dart-mtp init failed\n");
            return false;
        }
        for (u32 sid = 0; sid <= 3; sid++)
            dart_add_stream(_mtp_dart, sid);
    }
    if (_fw_buf == NULL) {
        _fw_map_len = (size_t)ALIGN_UP((u64)_fw_size, 0x4000ULL);
        _fw_buf = m4_dma_alloc((u32)_fw_map_len, &_fw_phys);
        if (_fw_buf == NULL) {
            printf("mtphid: touchpad firmware DMA alloc failed (%u)\n",
                    (unsigned)_fw_map_len);
            return false;
        }
        memcpy(_fw_buf, _fw_data, _fw_size);
        dma_wmb();
        u64 iova = dart_find_iova(_mtp_dart, 0x8000, _fw_map_len);
        if (iova == (u64)-1) {
            printf("mtphid: no MTP DART IOVA for %u bytes\n",
                    (unsigned)_fw_map_len);
            m4_dma_free(_fw_buf);
            _fw_buf = NULL;
            _fw_phys = 0;
            _fw_map_len = 0;
            return false;
        }
        if (dart_map(_mtp_dart, iova, (void*)(uintptr_t)_fw_phys,
                _fw_map_len) != 0) {
            printf("mtphid: MTP DART map failed iova=0x%lx phys=0x%lx len=%u\n",
                    iova, _fw_phys, (unsigned)_fw_map_len);
            m4_dma_free(_fw_buf);
            _fw_buf = NULL;
            _fw_phys = 0;
            _fw_map_len = 0;
            return false;
        }
        _fw_dva = iova | dart_dva_base(_mtp_dart);
        printf("mtphid: firmware DMA mapped len=%u\n",
                (unsigned)_fw_map_len);
    }
    return true;
}

static bool mtp_wait_comm_idle(int timeout_ms) {
    if (_sync.active)
        return false;
    uint64_t deadline = m4_time_us() + (u64)timeout_ms * 1000ULL;
    while (_dcq_count > 0 || _dc_inflight) {
        asc_service();
        dc_pump_rx(4096);
        mtp_parse_rxbuf();
        dc_step();
        if (_dcq_count == 0 && !_dc_inflight)
            break;
        if (m4_time_us() >= deadline) {
            printf("mtphid: comm not idle (queue=%d inflight=%d cmd=%02x)\n",
                    _dcq_count, _dc_inflight ? 1 : 0, _dc_cmd);
            return false;
        }
        usleep(200);
    }
    return true;
}

static bool mtp_cmd_sync(uint8_t devid, uint8_t flags, const uint8_t* body, int len,
        uint8_t* resp, size_t resp_cap, size_t* resp_len, uint32_t* retcode_out,
        int timeout_ms) {
    if (devid >= MTP_MAX_IFACES || body == NULL || len <= 0 || len > MTP_DC_MAX)
        return false;
    if (!mtp_wait_comm_idle(MTP_SYNC_TIMEOUT_MS))
        return false;

    memset(&_sync, 0, sizeof(_sync));
    _sync.active = true;
    _sync.devid = devid;
    _sync.flags = flags;
    _sync.seq = _seq[devid];
    _sync.report_id = body[0];
    _sync.resp = resp;
    _sync.resp_cap = resp_cap;

    if (!mtp_send_hid(devid, flags, body, len)) {
        _sync.active = false;
        return false;
    }

    uint64_t deadline = m4_time_us() + (u64)timeout_ms * 1000ULL;
    while (!_sync.got) {
        asc_service();
        dc_pump_rx(4096);
        mtp_parse_rxbuf();
        if (_sync.got)
            break;
        if (m4_time_us() >= deadline)
            break;
        usleep(200);
    }

    bool got = _sync.got;
    uint32_t rc = _sync.retcode;
    size_t rlen = _sync.resp_len;
    uint8_t seq = _sync.seq;
    _sync.active = false;

    if (!got) {
        printf("mtphid: cmd %02x dev=%u flags=%02x seq=%u timeout %dms\n",
                body[0], devid, flags, seq, timeout_ms);
        return false;
    }
    if (resp_len != NULL)
        *resp_len = rlen;
    if (retcode_out != NULL)
        *retcode_out = rc;
    if (rc != 0) {
        printf("mtphid: cmd %02x dev=%u rc=%08x\n", body[0], devid, rc);
        return false;
    }
    return true;
}


static bool touchpad_pm2_set(uint8_t state) {
    uint8_t msg[9];
    memset(msg, 0, sizeof(msg));
    msg[0] = MTP_CMD_RESET_INTERFACE;
    msg[1] = MTP_POWER_METHOD_2;
    msg[2] = MTP_INTERFACE_MULTITOUCH;
    msg[3] = state;
    msg[4] = 0;
    if (!mtp_cmd_sync(MTP_INTERFACE_COMM, MTP_FLAGS_SET_REPORT, msg, sizeof(msg),
            NULL, 0, NULL, NULL, 2000)) {
        printf("mtphid: pm2 %s will-change failed\n",
                state == MTP_POWER_STATE_ON ? "on" : "off");
        return false;
    }
    bool on = (state == MTP_POWER_STATE_ON);
    if (!smc_afe_reset_set(!on)) {
        printf("mtphid: afe-reset failed during pm2 %s\n", on ? "on" : "off");
        return false;
    }
    usleep(50000);
    msg[4] = 1;
    if (!mtp_cmd_sync(MTP_INTERFACE_COMM, MTP_FLAGS_SET_REPORT, msg, sizeof(msg),
            NULL, 0, NULL, NULL, 2000)) {
        printf("mtphid: pm2 %s has-changed failed\n", on ? "on" : "off");
        return false;
    }
    return true;
}

static void touchpad_start_fail(void) {
    _tp_retry_ms = kernel_tic_ms(0) + 3000ULL;
    _tp_start_pending = true;
}

static void touchpad_start(void) {
    _tp_start_pending = false;
    if (_tp_started)
        return;
    uint64_t now = kernel_tic_ms(0);
    if (now < _tp_retry_ms) {
        _tp_start_pending = true;
        return;
    }
    printf("mtphid: starting touchpad firmware upload + pm2 reset\n");
    if (smc_get() == NULL) {
        printf("mtphid: touchpad start without SMC\n");
        touchpad_start_fail();
        return;
    }
    if (!load_tp_firmware() || !map_tp_firmware()) {
        touchpad_start_fail();
        return;
    }

    uint8_t fwcmd[16];
    memset(fwcmd, 0, sizeof(fwcmd));
    fwcmd[0] = MTP_CMD_SEND_FIRMWARE;
    fwcmd[1] = 2;
    fwcmd[2] = 0;
    fwcmd[3] = MTP_INTERFACE_MULTITOUCH;
    put_le64(fwcmd + 4, _fw_dva);
    put_le32(fwcmd + 12, (uint32_t)_fw_size);
    uint32_t rc = 0;
    if (!mtp_cmd_sync(MTP_INTERFACE_COMM, MTP_FLAGS_SET_REPORT, fwcmd, sizeof(fwcmd),
            NULL, 0, NULL, &rc, MTP_FW_TIMEOUT_MS)) {
        printf("mtphid: send firmware failed rc=%08x\n", rc);
        touchpad_start_fail();
        return;
    }
    printf("mtphid: touchpad firmware uploaded (%u bytes)\n", (unsigned)_fw_size);

    /* J604 multi-touch uses power method 2.  Run the full OFF then ON
       transition: announce OFF, assert AFE reset, confirm; then announce
       ON, release AFE reset, confirm. */
    if (!touchpad_pm2_set(MTP_POWER_STATE_OFF)) {
        touchpad_start_fail();
        return;
    }
    if (!touchpad_pm2_set(MTP_POWER_STATE_ON)) {
        touchpad_start_fail();
        return;
    }
    _tp_started = true;
    _tp_start_ms = kernel_tic_ms(0);
    printf("mtphid: touchpad pm2 off/on sequence complete, waiting ready\n");
}

static void touchpad_query_dimensions(void) {
    _tp_dim_needed = false;
    if (_tp_dim_queried)
        return;
    _tp_dim_queried = true;
    static const uint8_t req[1] = { 0xd9 };
    uint8_t resp[16];
    size_t resp_len = 0;
    uint32_t rc = 0;
    memset(resp, 0, sizeof(resp));
    if (!mtp_cmd_sync(MTP_INTERFACE_MULTITOUCH, MTP_FLAGS_GET_REPORT,
            req, sizeof(req), resp, sizeof(resp), &resp_len, &rc,
            MTP_SYNC_TIMEOUT_MS)) {
        printf("mtphid: touchpad dimension query failed rc=%08x len=%u\n",
                rc, (unsigned)resp_len);
        _tp_dim_queried = false;
        _tp_dim_needed = true;
        _tp_dim_retry_ms = kernel_tic_ms(0) + 3000ULL;
        return;
    }
    if (resp_len < 16) {
        printf("mtphid: touchpad dimension response short len=%u\n",
                (unsigned)resp_len);
        _tp_dim_queried = false;
        _tp_dim_needed = true;
        _tp_dim_retry_ms = kernel_tic_ms(0) + 3000ULL;
        return;
    }
    uint32_t width = get_le32(resp);
    uint32_t height = get_le32(resp + 4);
    int16_t min_x = (int16_t)get_le16(resp + 8);
    int16_t min_y = (int16_t)get_le16(resp + 10);
    int16_t max_x = (int16_t)get_le16(resp + 12);
    int16_t max_y = (int16_t)get_le16(resp + 14);
    if (width == 0 || height == 0 || max_x <= min_x || max_y <= min_y) {
        printf("mtphid: touchpad dimension invalid %ux%u x=%d..%d y=%d..%d\n",
                width, height, min_x, max_x, min_y, max_y);
        _tp_dim_queried = false;
        _tp_dim_needed = true;
        _tp_dim_retry_ms = kernel_tic_ms(0) + 3000ULL;
        return;
    }
    _tp_min_x = min_x;
    _tp_max_x = max_x;
    _tp_min_y = min_y;
    _tp_max_y = max_y;
    u32 xspan = (u32)((int32_t)max_x - (int32_t)min_x);
    u32 yspan = (u32)((int32_t)max_y - (int32_t)min_y);
    u32 xres = (u32)((100ULL * xspan + width / 2u) / width);
    u32 yres = (u32)((100ULL * yspan + height / 2u) / height);
    int res = (int)((xres + yres) / 2u);
    if (res > 0 && res <= 32767)
        _tp_tool_res = res;
    printf("mtphid: touchpad dims %ux%u x=%d..%d y=%d..%d res=%u/%u\n",
            width, height, min_x, max_x, min_y, max_y, xres, yres);
}

static void haptic_strength_load(void) {
    int fd = open("/tmp/mtphid.haptic", O_RDONLY);
    if (fd < 0)
        return;
    char b[32];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return;
    unsigned p = 0, r = 0;
    if (sscanf(b, "%u %u", &p, &r) == 2) {
        _act_user_strength[0] = (uint8_t)(p > 255 ? 255 : p);
        _act_user_strength[1] = (uint8_t)(r > 255 ? 255 : r);
    }
}

static void haptic_strength_save(void) {
    int fd = open("/tmp/mtphid.haptic", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[32];
    int n = snprintf(b, sizeof(b), "%u %u\n",
            (unsigned)_act_user_strength[0],
            (unsigned)_act_user_strength[1]);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static void mtp_init(void) {
    if (_inited)
        return;
    _inited = true;
    memset(_ifaces, 0, sizeof(_ifaces));
    memset(_gpios, 0, sizeof(_gpios));
    memset(_seq, 0, sizeof(_seq));
    _rxlen = 0;
    _dcq_head = 0;
    _dcq_count = 0;
    _dc_inflight = false;
    _act_devid = -1;
    _act_mode = -1;
    _kb_report_id = -1;
    _kb_fn_bit = -1;
    _fn_report_id = -1;
    _cons_report_id = -1;
    _vendor_report_id = -1;
    _kb_fn_down = false;
    _kb_media_held = 0;
    _kb_repeat_act = KBD_ACT_NONE;
    _media_q_head = 0;
    _media_q_count = 0;
    kbd_fnmode_load();
    _stm_retry_ms = 0;
    _host_state = -1;
    _host_awake_sent = false;
    _host_wake_retry = false;
    _host_wake_retry_ms = 0;
    _enable_pending = false;
    _tp_tool_res = 0;
    _tp_dim_retry_ms = 0;
    memset(_tp_palm_ids, 0, sizeof(_tp_palm_ids));
    memset(_tp_palm_cands, 0, sizeof(_tp_palm_cands));
    memset(_tp_palm_landed, 0, sizeof(_tp_palm_landed));
    haptic_strength_load();

    if (!dc_init()) {
        printf("mtphid: DockChannel init failed\n");
        return;
    }
    smc_get();
    mtp_asc_boot();
    /* Drain anything left by firmware right after boot. */
    dc_pump_rx(4096);
    mtp_parse_rxbuf();
    dc_step();
}

static void stm_query_id(void) {
    _stm_query_needed = false;
    if (_stm_devid < 0 || _stm_devid >= MTP_MAX_IFACES)
        return;
    uint8_t req[1] = { 0x10 };
    uint8_t resp[16];
    size_t resp_len = 0;
    uint32_t rc = 0;
    memset(resp, 0, sizeof(resp));
    if (!mtp_cmd_sync((uint8_t)_stm_devid, MTP_FLAGS_GET_REPORT,
            req, sizeof(req), resp, sizeof(resp), &resp_len, &rc,
            MTP_SYNC_TIMEOUT_MS)) {
        printf("mtphid: stm id query failed rc=%08x len=%u\n",
                rc, (unsigned)resp_len);
        _stm_query_needed = true;
        _stm_retry_ms = kernel_tic_ms(0) + 3000ULL;
        return;
    }
    if (resp_len < 11) {
        printf("mtphid: stm id response short len=%u\n", (unsigned)resp_len);
        _stm_query_needed = true;
        _stm_retry_ms = kernel_tic_ms(0) + 3000ULL;
        return;
    }
    uint16_t vid = get_le16(resp + 1);
    uint16_t pid = get_le16(resp + 3);
    uint16_t ver = get_le16(resp + 5);
    printf("mtphid: stm id vid=%04x pid=%04x ver=%04x kbd_type=%u serial_len=%u\n",
            vid, pid, ver, resp[9], resp[10]);
    uint8_t sreq[1] = { 0x11 };
    resp_len = 0;
    rc = 0;
    if (mtp_cmd_sync((uint8_t)_stm_devid, MTP_FLAGS_GET_REPORT,
            sreq, sizeof(sreq), resp, sizeof(resp), &resp_len, &rc,
            MTP_SYNC_TIMEOUT_MS)) {
        printf("mtphid: stm serial len=%u\n", (unsigned)resp_len);
    }
}

static bool actuator_switch_mode(bool host) {
    if (_act_devid < 0)
        return false;
    uint8_t msg[2] = { APPLE_TAPTIC_REPORT_MODE, host ? 1u : 0u };
    uint32_t rc = 0;
    bool ok = mtp_cmd_sync((uint8_t)_act_devid, MTP_FLAGS_SET_REPORT,
            msg, sizeof(msg), NULL, 0, NULL, &rc, MTP_SYNC_TIMEOUT_MS);
    printf("mtphid: actuator mode %s ok=%d rc=%08x\n",
            host ? "host" : "device", ok ? 1 : 0, rc);
    if (ok)
        _act_mode = host ? 1 : 0;
    return ok;
}

static bool actuator_get_waveform(uint8_t report, uint8_t* out, size_t cap,
        size_t* out_len) {
    if (_act_devid < 0 || out == NULL || cap == 0)
        return false;
    uint8_t req[1] = { report };
    size_t rl = 0;
    uint32_t rc = 0;
    if (!mtp_cmd_sync((uint8_t)_act_devid, MTP_FLAGS_GET_REPORT,
            req, sizeof(req), out, cap, &rl, &rc, MTP_SYNC_TIMEOUT_MS)) {
        printf("mtphid: actuator waveform %02x query failed rc=%08x\n",
                report, rc);
        return false;
    }
    if (rl < 3 || out[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1] == 0) {
        printf("mtphid: actuator waveform %02x invalid len=%u\n",
                report, (unsigned)rl);
        return false;
    }
    if (out_len != NULL)
        *out_len = rl;
    return true;
}

static bool actuator_set_strength(uint8_t report, uint8_t strength) {
    uint8_t wf[APPLE_TAPTIC_WAVEFORM_MAX];
    size_t rl = 0;
    if (!actuator_get_waveform(report, wf, sizeof(wf), &rl))
        return false;
    if (rl + 1 > APPLE_TAPTIC_WAVEFORM_MAX)
        return false;
    uint8_t body[APPLE_TAPTIC_WAVEFORM_MAX];
    body[0] = report;
    memcpy(body + 1, wf, rl);
    body[APPLE_TAPTIC_WAVEFORM_STRENGTH] = strength;
    uint32_t rc = 0;
    bool ok = mtp_cmd_sync((uint8_t)_act_devid, MTP_FLAGS_SET_REPORT,
            body, (int)(rl + 1), NULL, 0, NULL, &rc, MTP_SYNC_TIMEOUT_MS);
    printf("mtphid: actuator waveform %02x strength %02x -> %02x ok=%d rc=%08x\n",
            report, wf[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1], strength,
            ok ? 1 : 0, rc);
    return ok;
}

static void actuator_apply_user_strength(void) {
    static const uint8_t reports[2] = {
        APPLE_TAPTIC_PRESS_WAVEFORM, APPLE_TAPTIC_RELEASE_WAVEFORM,
    };
    for (int i = 0; i < 2; i++) {
        if (_act_user_strength[i] == 0)
            continue;
        if (!_act_boot_valid[i] ||
                _act_user_strength[i] != _act_boot_strength[i])
            (void)actuator_set_strength(reports[i], _act_user_strength[i]);
    }
}

static void actuator_default_strength(uint8_t* strength, uint8_t* softness) {
    uint8_t wf[APPLE_TAPTIC_WAVEFORM_MAX];
    size_t rl = 0;
    memset(wf, 0, sizeof(wf));
    *strength = 0x28;
    *softness = 0x60;
    if (actuator_get_waveform(APPLE_TAPTIC_PRESS_WAVEFORM, wf, sizeof(wf), &rl) &&
            rl >= APPLE_TAPTIC_WAVEFORM_STRENGTH) {
        *strength = wf[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1];
        if (rl > APPLE_TAPTIC_WAVEFORM_STRENGTH)
            *softness = wf[APPLE_TAPTIC_WAVEFORM_STRENGTH];
    }
}

static bool actuator_play(uint8_t kind, uint8_t strength, uint8_t softness) {
    if (_act_devid < 0)
        return false;
    uint8_t msg[APPLE_TAPTIC_WAVEFORM_MAX];
    size_t len = 0;
    if (kind == 2) {
        static const uint8_t deep_click[] = {
            APPLE_TAPTIC_PLAY_WAVEFORM, 0x01, 0x00, 0x00,
            0x01, 0x07, 0x18, 0x18, 0x4f,
            0x02, 0x02, 0x60, 0x0c, 0x25,
        };
        uint8_t ds, df;
        actuator_default_strength(&ds, &df);
        if (strength == 0)
            strength = ds;
        if (softness == 0)
            softness = df;
        memcpy(msg, deep_click, sizeof(deep_click));
        msg[APPLE_TAPTIC_WAVEFORM_STRENGTH] = strength;
        msg[APPLE_TAPTIC_WAVEFORM_STRENGTH + 1] = softness;
        len = sizeof(deep_click);
    } else {
        uint8_t report = (kind == 1) ? APPLE_TAPTIC_RELEASE_WAVEFORM
                : APPLE_TAPTIC_PRESS_WAVEFORM;
        uint8_t wf[APPLE_TAPTIC_WAVEFORM_MAX];
        size_t rl = 0;
        memset(msg, 0, sizeof(msg));
        memset(wf, 0, sizeof(wf));
        if (!actuator_get_waveform(report, wf, sizeof(wf), &rl) ||
                rl == 0 || rl + 1 > sizeof(msg))
            return false;
        msg[0] = APPLE_TAPTIC_PLAY_WAVEFORM;
        memcpy(msg + 1, wf, rl);
        len = rl + 1;
        if (strength != 0) {
            msg[APPLE_TAPTIC_WAVEFORM_STRENGTH] = strength;
            if (len < APPLE_TAPTIC_WAVEFORM_STRENGTH + 1)
                len = APPLE_TAPTIC_WAVEFORM_STRENGTH + 1;
        }
        if (softness != 0) {
            msg[APPLE_TAPTIC_WAVEFORM_STRENGTH + 1] = softness;
            if (len < APPLE_TAPTIC_WAVEFORM_STRENGTH + 2)
                len = APPLE_TAPTIC_WAVEFORM_STRENGTH + 2;
        }
    }
    uint32_t rc = 0;
    bool ok = mtp_cmd_sync((uint8_t)_act_devid, MTP_FLAGS_SET_OUTPUT,
            msg, (int)len, NULL, 0, NULL, &rc, MTP_SYNC_TIMEOUT_MS);
    printf("mtphid: actuator play kind=%u len=%u strength=%02x softness=%02x ok=%d rc=%08x\n",
            kind, (unsigned)len,
            len > APPLE_TAPTIC_WAVEFORM_STRENGTH ?
                msg[APPLE_TAPTIC_WAVEFORM_STRENGTH] : 0,
            len > APPLE_TAPTIC_WAVEFORM_STRENGTH + 1 ?
                msg[APPLE_TAPTIC_WAVEFORM_STRENGTH + 1] : 0,
            ok ? 1 : 0, rc);
    return ok;
}

static void actuator_init(void) {
    _act_init_needed = false;
    if (!_act_ready || _act_devid < 0)
        return;
    uint64_t now = kernel_tic_ms(0);
    if (now < _act_retry_ms) {
        _act_init_needed = true;
        return;
    }
    /* Firmware click mode plays press/release waveforms on each Force Touch
     * stage; a previous host may have left the actuator host-controlled. */
    if (!actuator_switch_mode(false)) {
        _act_retry_ms = now + 3000ULL;
        _act_init_needed = true;
        return;
    }
    static const uint8_t reports[2] = {
        APPLE_TAPTIC_PRESS_WAVEFORM, APPLE_TAPTIC_RELEASE_WAVEFORM,
    };
    for (int i = 0; i < 2; i++) {
        uint8_t wf[APPLE_TAPTIC_WAVEFORM_MAX];
        size_t rl = 0;
        memset(wf, 0, sizeof(wf));
        if (!actuator_get_waveform(reports[i], wf, sizeof(wf), &rl) ||
                rl < APPLE_TAPTIC_WAVEFORM_STRENGTH)
            continue;
        _act_boot_strength[i] = wf[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1];
        _act_boot_valid[i] = true;
        printf("mtphid: actuator waveform %02x len=%u ver=%02x strength=%02x\n",
                reports[i], (unsigned)rl, wf[0], _act_boot_strength[i]);
    }
    actuator_apply_user_strength();
}

static int mtp_loop(vdevice_t* dev, void* p) {
    (void)p;
    /*
     * Single-task vdevice main context is hijackable at any preemption point
     * for an IPC request. The loop and the hid_vdev_* handlers share the
     * non-recursive libhid _hid_m mutex (and the heap lock); a hijack inside
     * those sections self-deadlocks because the suspended loop frame can
     * never resume to unlock. Mask inbound dispatch across the loop body,
     * matching xserverd's single-task step pattern; handlers still run
     * between ipc_enable() and the next iteration.
     */
    ipc_disable();
    if (!_inited)
        mtp_init();
    if (dev != NULL && dev->mnt_info.node != 0)
        hid_set_node(dev->mnt_info.node);

    asc_service();
    dc_pump_rx(4096);
    mtp_parse_rxbuf();
    dc_step();

    if (_stm_query_needed && _stm_ready &&
            kernel_tic_ms(0) >= _stm_retry_ms)
        stm_query_id();
    if (_tp_start_pending && !_tp_started)
        touchpad_start();
    uint64_t now = kernel_tic_ms(0);
    kbd_media_pump(now);
    if (_tp_started && !_tp_ready && _tp_start_ms != 0 &&
            now - _tp_start_ms >= 5000ULL) {
        printf("mtphid: touchpad ready timeout, restarting pm2 sequence\n");
        _tp_started = false;
        _tp_start_ms = 0;
        touchpad_start_fail();
    }
    if (_tp_dim_needed && !_tp_dim_queried && _tp_ready &&
            kernel_tic_ms(0) >= _tp_dim_retry_ms)
        touchpad_query_dimensions();
    if (_act_init_needed && _act_ready)
        actuator_init();

    if (!_enable_gate && _enable_deadline_ms != 0 &&
            now >= _enable_deadline_ms) {
        _enable_gate = true;
        _enable_deadline_ms = 0;
        _enable_pending = true;
        printf("mtphid: STM timeout, enabling deferred interfaces\n");
    }
    if (_enable_pending) {
        _enable_pending = false;
        if (!_host_awake_sent) {
            if (mtp_set_host_state(MTP_HOST_STATE_AWAKE))
                _host_awake_sent = true;
        }
        iface_enable_deferred();
    }
    if (_host_wake_retry && now >= _host_wake_retry_ms) {
        if (mtp_set_host_state(MTP_HOST_STATE_AWAKE)) {
            _host_wake_retry = false;
        } else {
            _host_wake_retry_ms = now + 2000ULL;
        }
    }
    if (now - _rewake_ms >= 20){
        _rewake_ms = now;
        if (hid_backlog())
            hid_rewake_backlog();
    }
    ipc_enable();
    usleep(1000);
    return 0;
}

static char* dup_text(const char* text) {
    char* ret = (char*)malloc(strlen(text) + 1);
    if (ret != NULL)
        strcpy(ret, text);
    return ret;
}

static bool mtp_set_host_state(uint8_t state) {
    uint8_t msg[2] = { MTP_CMD_HOST_STATE, state };
    bool ok = false;
    uint32_t rc = 0;
    int tries = (state == MTP_HOST_STATE_AWAKE) ? 2 : 1;
    for (int i = 0; i < tries; i++) {
        rc = 0;
        ok = mtp_cmd_sync(MTP_INTERFACE_COMM, MTP_FLAGS_SET_REPORT,
                msg, sizeof(msg), NULL, 0, NULL, &rc,
                MTP_HOST_STATE_TIMEOUT_MS);
        if (ok)
            break;
        usleep(100000);
    }
    printf("mtphid: host state %s ok=%d rc=%08x\n",
            state == MTP_HOST_STATE_SLEEP ? "sleep" : "awake",
            ok ? 1 : 0, rc);
    if (ok)
        _host_state = state;
    return ok;
}

static char* mtp_dev_cmd(vdevice_t* dev, int from_pid, int argc,
        char** argv, void* p) {
    (void)dev; (void)from_pid; (void)p;
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (!strcmp(argv[0], "sleep") || !strcmp(argv[0], "wake")) {
        bool sleep = !strcmp(argv[0], "sleep");
        uint8_t v = sleep ? MTP_HOST_STATE_SLEEP : MTP_HOST_STATE_AWAKE;
        if (sleep)
            _host_wake_retry = false;
        bool ok = mtp_set_host_state(v);
        if (!ok && !sleep) {
            _host_wake_retry = true;
            _host_wake_retry_ms = kernel_tic_ms(0) + 2000ULL;
        } else if (ok && !sleep) {
            _host_wake_retry = false;
        }
        return dup_text(ok ? (sleep ? "sleeping\n" : "awake\n")
                : "hoststate: failed\n");
    }
    if (!strcmp(argv[0], "touchstart")) {
        _tp_start_pending = true;
        _tp_started = false;
        _tp_ready = false;
        return dup_text("touchpad start queued\n");
    }
    if (!strcmp(argv[0], "hoststate")) {
        const char* st = argc > 1 && argv[1] ? argv[1] : "status";
        if (!strcmp(st, "status")) {
            char buf[64];
            snprintf(buf, sizeof(buf), "host_state=%d\n", _host_state);
            return dup_text(buf);
        }
        uint8_t v = 0;
        if (!strcmp(st, "sleep"))
            v = MTP_HOST_STATE_SLEEP;
        else if (!strcmp(st, "awake"))
            v = MTP_HOST_STATE_AWAKE;
        else
            return dup_text("usage: hoststate [status|sleep|awake]\n");
        if (v == MTP_HOST_STATE_SLEEP)
            _host_wake_retry = false;
        bool ok = mtp_set_host_state(v);
        if (!ok && v == MTP_HOST_STATE_AWAKE) {
            _host_wake_retry = true;
            _host_wake_retry_ms = kernel_tic_ms(0) + 2000ULL;
        } else if (ok && v == MTP_HOST_STATE_AWAKE) {
            _host_wake_retry = false;
        }
        return dup_text(ok ? "hoststate: ok\n" : "hoststate: failed\n");
    }
    if (!strcmp(argv[0], "fnmode")) {
        if (argc > 1 && argv[1] != NULL && strcmp(argv[1], "status") != 0) {
            int m = atoi(argv[1]);
            if (m < 0 || m > 2)
                return dup_text("usage: fnmode [status|0|1|2]\n");
            _kb_fnmode = m;
            kbd_fnmode_save();
        }
        char buf[64];
        snprintf(buf, sizeof(buf), "fnmode=%d fn=%d media=%u\n",
                _kb_fnmode, _kb_fn_down ? 1 : 0, _kb_media_events);
        return dup_text(buf);
    }
    if (!strcmp(argv[0], "status")) {
        char buf[576];
        snprintf(buf, sizeof(buf),
                "mtphid: asc=%d kb=%u media=%u fnmode=%d fn=%d tp_mouse=%u tp_mt=%u tp_other=%u "
                "iface1=%s/%d/%d start=%d/%d dim=%d res=%d x=%d..%d y=%d..%d iface2=%s/%d/%d "
                "act=%d/%d/%d mode=%d host=%d palm=0x%x cand=0x%x\n",
                _asc_ready ? 1 : 0, _kb_reports, _kb_media_events,
                _kb_fnmode, _kb_fn_down ? 1 : 0, _tp_mouse_reports,
                _tp_mt_reports, _tp_other_reports,
                _ifaces[1].name, _ifaces[1].enable_sent ? 1 : 0,
                _ifaces[1].ready ? 1 : 0, _tp_started ? 1 : 0,
                _tp_ready ? 1 : 0, _tp_dim_queried ? 1 : 0, _tp_tool_res,
                _tp_min_x, _tp_max_x, _tp_min_y, _tp_max_y,
                _ifaces[2].name, _ifaces[2].enable_sent ? 1 : 0,
                _ifaces[2].ready ? 1 : 0,
                _act_devid, (_act_devid >= 0 && _ifaces[_act_devid].enable_sent) ? 1 : 0,
                _act_ready ? 1 : 0, _act_mode, _host_state,
                tp_mask32(_tp_palm_ids), tp_mask32(_tp_palm_cands));
        return dup_text(buf);
    }
    if (!strcmp(argv[0], "haptic")) {
        char buf[192];
        const char* sub = argc > 1 && argv[1] != NULL ? argv[1] : "status";
        if (!strcmp(sub, "status")) {
            int press = -1, release = -1;
            uint8_t wf[APPLE_TAPTIC_WAVEFORM_MAX];
            size_t rl = 0;
            if (_act_devid >= 0 && _act_ready) {
                if (actuator_get_waveform(APPLE_TAPTIC_PRESS_WAVEFORM,
                            wf, sizeof(wf), &rl))
                    press = wf[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1];
                if (actuator_get_waveform(APPLE_TAPTIC_RELEASE_WAVEFORM,
                            wf, sizeof(wf), &rl))
                    release = wf[APPLE_TAPTIC_WAVEFORM_STRENGTH - 1];
            }
            snprintf(buf, sizeof(buf),
                    "haptic dev=%d ready=%d init=%d mode=%d press=%d release=%d\n",
                    _act_devid, _act_ready ? 1 : 0, _act_init_needed ? 1 : 0,
                    _act_mode, press, release);
            return dup_text(buf);
        }
        if (!strcmp(sub, "click")) {
            const char* kind = argc > 2 && argv[2] != NULL ? argv[2] : "press";
            uint8_t k = 0;
            if (!strcmp(kind, "press"))
                k = 0;
            else if (!strcmp(kind, "release"))
                k = 1;
            else if (!strcmp(kind, "deep"))
                k = 2;
            else
                return dup_text("haptic: click kind must be press|release|deep\n");
            int strength = argc > 3 && argv[3] != NULL ? atoi(argv[3]) : 0;
            int softness = argc > 4 && argv[4] != NULL ? atoi(argv[4]) : 0;
            if (strength < 0 || strength > 255 || softness < 0 || softness > 255)
                return dup_text("haptic: strength/softness must be 0..255\n");
            bool ok = actuator_play(k, (uint8_t)strength, (uint8_t)softness);
            snprintf(buf, sizeof(buf), "haptic click=%s ok=%d\n", kind,
                    ok ? 1 : 0);
            return dup_text(buf);
        }
        if (!strcmp(sub, "device") || !strcmp(sub, "host")) {
            bool host = !strcmp(sub, "host");
            bool ok = actuator_switch_mode(host);
            snprintf(buf, sizeof(buf), "haptic mode=%s ok=%d\n",
                    host ? "host" : "device", ok ? 1 : 0);
            return dup_text(buf);
        }
        if (!strcmp(sub, "strength") && argc >= 4) {
            int p = atoi(argv[2]);
            int r = atoi(argv[3]);
            if (p < 0 || p > 255 || r < 0 || r > 255)
                return dup_text("haptic: strength must be 0..255\n");
            _act_user_strength[0] = (uint8_t)p;
            _act_user_strength[1] = (uint8_t)r;
            haptic_strength_save();
            bool okp = true, okr = true;
            if (p != 0)
                okp = actuator_set_strength(APPLE_TAPTIC_PRESS_WAVEFORM,
                        (uint8_t)p);
            else if (_act_boot_valid[0])
                okp = actuator_set_strength(APPLE_TAPTIC_PRESS_WAVEFORM,
                        _act_boot_strength[0]);
            if (r != 0)
                okr = actuator_set_strength(APPLE_TAPTIC_RELEASE_WAVEFORM,
                        (uint8_t)r);
            else if (_act_boot_valid[1])
                okr = actuator_set_strength(APPLE_TAPTIC_RELEASE_WAVEFORM,
                        _act_boot_strength[1]);
            snprintf(buf, sizeof(buf),
                    "haptic strength press=%d/%d release=%d/%d\n",
                    p, okp ? 1 : 0, r, okr ? 1 : 0);
            return dup_text(buf);
        }
        return dup_text("usage: devcmd /dev/mtphid0 haptic [status|device|host|strength PRESS RELEASE|click press|release|deep [STRENGTH [SOFTNESS]]]\n");
    }
    if (!strcmp(argv[0], "help"))
        return dup_text("usage: devcmd /dev/mtphid0 status|touchstart|fnmode [status|0|1|2]|haptic [...]|hoststate [status|sleep|awake]|sleep|wake|help\n");
    return NULL;
}

static int mtp_vdev_open(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        int oflag, void* p) {
    return hid_vdev_open(dev, fd, from_pid, node, oflag, p);
}

static int mtp_vdev_close(vdevice_t* dev, int fd, int from_pid,
        ewokos_addr_t node, fsinfo_t* fsinfo, void* p) {
    return hid_vdev_close(dev, fd, from_pid, node, fsinfo, p);
}

static int mtp_vdev_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* node,
        void* buf, int size, off_t offset, void* p) {
    return hid_vdev_read(dev, fd, from_pid, node, buf, size, offset, p);
}

static int mtp_vdev_fcntl(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        int cmd, proto_t* in, proto_t* out, void* p) {
    return hid_vdev_fcntl(dev, fd, from_pid, info, cmd, in, out, p);
}

static uint32_t mtp_vdev_poll(vdevice_t* dev, int fd, int from_pid,
        fsinfo_t* node, void* p) {
    return hid_vdev_check_poll_events(dev, fd, from_pid, node, p);
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/mtphid0";
    vdevice_t dev;
    printf("mtphid: Apple M4 MacBook Pro internal keyboard/touchpad\n");
    mtp_init();
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "mtphid");
    dev.open = mtp_vdev_open;
    dev.close = mtp_vdev_close;
    dev.read = mtp_vdev_read;
    dev.fcntl = mtp_vdev_fcntl;
    dev.check_poll_events = mtp_vdev_poll;
    dev.loop_step = mtp_loop;
    dev.cmd = mtp_dev_cmd;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
}
