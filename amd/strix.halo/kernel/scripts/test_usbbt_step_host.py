#!/usr/bin/env python3
"""Full production MT7925 TU, deterministic host scheduling; no hardware access."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
BSP = BOARD / "system/libs/bsp"
USB = BSP / "src/bsp_usbbt.c"
MTK = BSP / "src/bsp_btmtk.c"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>
#include <bsp/bsp_usb.h>
#include <bsp/bsp_btmtk.h>
#include <ewoksys/usbhci.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>

/* Rename dependencies, never definitions of the functions under test. Native
 * libc/pthread types are used for execution; the separate freestanding build
 * compiles both unmodified TUs against the actual SDK libc/pthread headers. */
static int t_open(const char *, int, ...);
static ssize_t t_read(int, void *, size_t);
static int t_close(int);
static int t_sleep(useconds_t);
static int t_create(pthread_t *, const pthread_attr_t *, void *(*)(void *), void *);
static int t_detach(pthread_t);
static void *t_malloc(size_t);
static void *t_calloc(size_t, size_t);
static void t_free(void *);
#define open t_open
#define read t_read
#define close t_close
#define usleep t_sleep
#define pthread_create t_create
#define pthread_detach t_detach
#define malloc t_malloc
#define calloc t_calloc
#define free t_free
#include "@USB@"
#undef open
#undef read
#undef close
#undef usleep
#undef pthread_create
#undef pthread_detach
#undef malloc
#undef calloc
#undef free

/* The opaque USB handle owns a simulated xHCI arena. OUT submit must copy the
 * stack frame; failed/abandoned TDs poison the handle and cannot be reused. */
struct bsp_usb_dev {
    unsigned epoch;
    int live, poison, pending, in, waits;
    usb_setup_pkt_t setup;
    uint8_t arena[258];
};
static struct bsp_usb_dev devices[2];
static struct {
    uint64_t ms;
    unsigned submits, polls, files, creates, detaches, pumps, hid, ticks;
    unsigned reg, out, reset, ack, opens, closes;
    int worker, in_tick, pending, fail_submit, fail_poll, short_poll;
    int thread_fail, alloc_fail, file_mode, bad, bad_enable, zeros, progress;
    int patch_done, enable_status, acked, stream;
    uint32_t chip, version, sentinel;
} m;
static uint8_t fw[700];
static uint32_t fw_len;
static char expected_path[128];
static size_t file_pos, file_size;
static struct { void *p; size_t size; } allocations[8];
static unsigned live_allocs, frees, cases;
static struct { void *(*fn)(void *); void *arg; int detached; } queue[4];
static unsigned queued;

typedef struct { uint8_t flag; uint32_t length, offset; int probe; } command_t;
static command_t commands[24];
static unsigned command_count;
static void put_le32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}
static void image(uint32_t size) {
    assert(size <= 501);
    fw_len = 160 + size;
    for (unsigned i = 0; i < sizeof(fw); i++) fw[i] = (uint8_t)(0x83 + 17 * i);
    put_le32(fw + 44, 1);
    put_le32(fw + 100, 160);
    put_le32(fw + 112, size);
    command_count = 0;
    unsigned probes = m.progress == 2 ? 20 : m.progress == 1 ? 2 : 1;
    if (size) for (unsigned i = 0; i < probes; i++)
        commands[command_count++] = (command_t){0, 53, 0, 1};
    if (!m.patch_done) {
        for (uint32_t pos = 0; pos < size; ) {
            uint32_t n = size - pos > 250 ? 250 : size - pos;
            commands[command_count++] = (command_t){pos ? (pos + n == size ? 3 : 2) : 1,
                                                   n, 160 + pos, 0};
            pos += n;
        }
    }
}
static void *track(size_t size, int zero) {
    if ((m.alloc_fail == 1 && size == sizeof(mtk_fw_job_t)) ||
        (m.alloc_fail == 2 && size == MTK_FW_MAX)) return NULL;
    assert(live_allocs < 8);
    void *p = zero ? calloc(1, size) : malloc(size);
    assert(p);
    for (unsigned i = 0; i < 8; i++) if (!allocations[i].p) {
        allocations[i].p = p; allocations[i].size = size; live_allocs++; return p;
    }
    abort();
}
static void *t_malloc(size_t n) { return track(n, 0); }
static void *t_calloc(size_t n, size_t s) { return track(n * s, 1); }
static void t_free(void *p) {
    if (!p) return;
    for (unsigned i = 0; i < 8; i++) if (allocations[i].p == p) {
        memset(p, 0xdd, allocations[i].size);
        allocations[i].p = NULL; live_allocs--; frees++; free(p); return;
    }
    assert(!"free of unowned/arena/DMA pointer or double free");
}
static int t_sleep(useconds_t us) { (void)us; assert(!"main/worker slept"); return -1; }
/* Link the whole btmtk TU too: its legacy synchronous wrapper must never run. */
int usleep(useconds_t us) { return t_sleep(us); }
uint64_t kernel_tic_ms(int zone) { assert(zone == 0 && !m.worker); return m.ms; }
void klog(const char *fmt, ...) { assert(fmt && !m.worker); }
void slog(const char *fmt, ...) { assert(fmt); }
static int t_create(pthread_t *thread, const pthread_attr_t *attr,
                    void *(*fn)(void *), void *arg) {
    assert(m.in_tick && !m.worker && !attr && fn == mtk_load_worker);
    mtk_fw_job_t *job = arg;
    assert(job == _mtk.job && job->refs == 2 && !job->done && !job->data);
    m.creates++;
    if (m.thread_fail) return 11;
    assert(queued < 4);
    queue[queued].fn = fn; queue[queued].arg = arg; queue[queued].detached = 0;
    queued++;
    *thread = (pthread_t)(uintptr_t)queued;
    return 0;
}
static int t_detach(pthread_t thread) {
    unsigned i = (unsigned)(uintptr_t)thread;
    assert(i && i <= queued && queue[i - 1].fn && !queue[i - 1].detached);
    queue[i - 1].detached = 1; m.detaches++; return 0;
}
static void run_worker(unsigned i) {
    assert(!m.in_tick && i < queued && queue[i].fn && queue[i].detached);
    usb_bt_t before_bt = _bt;
    mtk_setup_t before_mtk = _mtk;
    struct bsp_usb_dev before_dev[2];
    memcpy(before_dev, devices, sizeof(devices));
    unsigned usb = m.submits + m.polls + m.pumps;
    m.worker = 1;
    assert(queue[i].fn(queue[i].arg) == NULL);
    m.worker = 0; queue[i].fn = NULL;
    /* Worker may only publish into its job, not the owner/claim or xHCI. */
    assert(!memcmp(&_bt, &before_bt, sizeof(_bt)));
    assert(!memcmp(&_mtk, &before_mtk, sizeof(_mtk)));
    assert(!memcmp(devices, before_dev, sizeof(devices)));
    assert(usb == m.submits + m.polls + m.pumps);
}
/* All filesystem calls are made by the independently scheduled worker. A small
 * synthetic image uses the real FW section map format, not real board FW. */
static int t_open(const char *path, int flags, ...) {
    assert(m.worker && !m.in_tick && flags == O_RDONLY && !strcmp(path, expected_path));
    m.files++; m.opens++; file_pos = 0;
    file_size = m.file_mode == 2 ? 0 : m.file_mode == 5 || m.file_mode == 8 ||
                m.file_mode == 9 ? MTK_FW_MAX : m.file_mode == 6 ? fw_len - 1 : fw_len;
    return m.file_mode == 1 ? -1 : 37;
}
static ssize_t t_read(int fd, void *buf, size_t n) {
    assert(m.worker && !m.in_tick && fd == 37 && n);
    m.files++;
    if (m.file_mode == 3 || (m.file_mode == 4 && file_pos == file_size) ||
        (m.file_mode == 9 && file_pos == MTK_FW_MAX)) return -1;
    if (file_pos == file_size) {
        if (m.file_mode == 5) { ((uint8_t *)buf)[0] = 0x55; return 1; }
        return 0;
    }
    size_t take = file_size - file_pos < n ? file_size - file_pos : n;
    if (file_size < MTK_FW_MAX && take > 37) take = 37;
    for (size_t i = 0; i < take; i++)
        ((uint8_t *)buf)[i] = file_pos + i < fw_len ? fw[file_pos + i] : 0xa5;
    file_pos += take;
    return (ssize_t)take;
}
static int t_close(int fd) {
    assert(m.worker && !m.in_tick && fd == 37); m.files++; m.closes++; return 0;
}
static void handle_ok(bsp_usb_dev_t *d) { assert(!m.worker && m.in_tick && d->live && !d->poison); }
int bsp_usb_xhci_control_submit(bsp_usb_dev_t *d, const usb_setup_pkt_t *s,
                                const void *data, bool in) {
    handle_ok(d); assert(!d->pending); m.submits++;
    assert(s && s->wLength <= sizeof(d->arena));
    if (s->bmRequestType == 0xc0 && s->bRequest == 0x63) {
        const uint32_t regs[] = {0x80000008, 0x70010200, 0x80021004, 0x70010020};
        assert(m.reg < 4 && in && !data && s->wLength == 4);
        assert(s->wValue == regs[m.reg] >> 16 && s->wIndex == (regs[m.reg] & 0xffff));
        m.reg++;
    } else if (s->bmRequestType == 0x20) {
        assert(!in && data && !s->bRequest && !s->wValue && !s->wIndex);
        const uint8_t *p = data;
        int enable = m.out == command_count;
        assert(m.out <= command_count);
        uint32_t length = enable ? 1 : commands[m.out].length;
        const uint8_t header[] = {0x6f, 0xfc, (uint8_t)(5 + length), 1,
                                  enable ? 6 : 1, (uint8_t)(length + 1), 0,
                                  enable ? 0 : commands[m.out].flag};
        assert(s->wLength == 8 + length && !memcmp(p, header, 8));
        if (enable) {
            assert(m.reset == 1 && _mtk.patch.phase == BSP_BTMTK_FW_DONE && p[8] == 1);
        } else if (commands[m.out].probe) {
            assert(p[8] == 0 && !memcmp(p + 9, fw + 108, 52));
        } else assert(!memcmp(p + 8, fw + commands[m.out].offset, length));
        m.out++;
    } else if (s->bmRequestType == 0xc0) {
        assert(in && !data && s->bRequest == 1 && s->wValue == 48 && !s->wIndex);
        assert(s->wLength == 64 && m.out);
    } else {
        const uint8_t value[] = {1, 0, 1, 0};
        assert(s->bmRequestType == 0x5e && s->bRequest == 2 && !in && data);
        assert(s->wValue == 0x7401 && s->wIndex == 0x1890 && s->wLength == 4);
        assert(!memcmp(data, value, 4) && !m.reset && m.out == command_count);
        assert(_mtk.patch.phase == BSP_BTMTK_FW_DONE);
        m.reset++;
    }
    if ((int)m.submits == m.fail_submit) { d->poison = 1; return -2; }
    d->setup = *s; d->in = in; d->pending = 1; d->waits = m.pending;
    if (!in) memcpy(d->arena, data, s->wLength);
    return 0;
}
static uint32_t event(uint8_t *p, int enable) {
    uint8_t raw[] = {0xe4, 5, 2, enable ? 6 : 1, 1, 0, 0, 0, 0};
    uint32_t n = 7;
    if (!enable) raw[6] = m.progress == 2 || (m.progress == 1 && !m.ack) ||
                         (m.progress == 3 && !commands[m.out - 1].probe) ? 1 :
                         m.patch_done ? 2 : 0;
    else if (m.enable_status) {
        raw[1] = 7; raw[4] = 3; raw[7] = 4; raw[8] = 4; n = 9;
    }
    int bad = enable ? m.bad_enable : m.bad;
    if (bad >= 1 && bad <= 6) n = (uint32_t)bad;
    if (bad == 7) raw[0] = 0xff;
    if (bad == 8) raw[2] = 1;
    if (bad == 9) raw[3] = enable ? 1 : 6;
    if (bad == 10) raw[1]++;
    if (bad == 11) raw[4] = 0;
    if (bad == 12) raw[5] = 1;
    if (bad == 13) raw[6] = 3;
    if (enable && bad >= 14) {
        raw[1] = 7; raw[4] = 3; raw[7] = bad == 14 ? 0x20 : 4;
        raw[8] = bad == 14 ? 4 : 0x20; n = 9;
    }
    memcpy(p, raw, n);
    if (enable && !bad) m.acked = 1;
    m.ack++;
    return n;
}
int bsp_usb_xhci_control_poll(bsp_usb_dev_t *d, void *data, uint32_t cap, uint32_t *actual) {
    handle_ok(d); assert(d->pending && actual); m.polls++;
    if (d->waits) { d->waits--; return 0; }
    if ((int)m.polls == m.fail_poll) { d->poison = 1; return -1; }
    d->pending = 0;
    uint32_t n = d->setup.wLength;
    if (d->setup.bRequest == 0x63) {
        const uint32_t values[] = {m.sentinel, m.chip, m.version, 0x80};
        assert(data && cap == 64); put_le32(data, values[m.reg - 1]);
    } else if (d->in) {
        assert(data && cap == 64);
        if (m.zeros) { m.zeros--; n = 0; }
        else n = event(data, m.out == command_count + 1);
    } else {
        assert(!data && cap == n);
        /* Simulated DMA retained its copy after the submitted stack died. */
        if (d->setup.bmRequestType == 0x20)
            assert(d->arena[0] == 0x6f && d->arena[1] == 0xfc);
        else assert(le32(d->arena) == 0x00010001);
    }
    if ((int)m.polls == m.short_poll) { assert(n); n--; }
    *actual = n; return 1;
}
int bsp_usb_control_xfer(bsp_usb_dev_t *d, const usb_setup_pkt_t *s, void *p, bool in) {
    (void)d; (void)s; (void)p; (void)in; assert(!"synchronous control transfer"); return -1;
}
int bsp_usb_bulk_xfer(bsp_usb_dev_t *d, uint8_t ep, void *p, int n, bool in) {
    (void)d; (void)ep; (void)p; (void)n; (void)in; assert(!"synchronous bulk transfer"); return -1;
}
bool bsp_usb_xhci_owned(bsp_usb_dev_t *d) { return d != NULL && d->live; }
int bsp_usb_int_in_open(bsp_usb_dev_t *d, uint8_t ep, uint16_t mps, uint8_t interval) {
    (void)d; (void)ep; (void)mps; (void)interval; return 0;
}
int bsp_usb_bulk_open(bsp_usb_dev_t *d, uint8_t ep, uint16_t mps) {
    (void)d; (void)ep; (void)mps; return 0;
}
int bsp_usb_int_in_poll(bsp_usb_dev_t *d, uint8_t ep, void *p, int n) {
    handle_ok(d); assert(_bt.ready && m.acked && ep == 0x81 && n == 64); m.pumps++;
    if (m.stream & 1) {
        const uint8_t evt[] = {0x0e, 4, 1, 3, 0x0c, 0};
        memcpy(p, evt, sizeof(evt)); m.stream &= ~1; return sizeof(evt);
    }
    return 0;
}
int bsp_usb_bulk_in_poll(bsp_usb_dev_t *d, uint8_t ep, void *p, int n) {
    handle_ok(d); assert(_bt.ready && m.acked && ep == 0x82 && n == 64); m.pumps++;
    if (m.stream & 2) {
        const uint8_t acl[] = {1, 0, 2, 0, 0xaa, 0xbb};
        memcpy(p, acl, sizeof(acl)); m.stream &= ~2; return sizeof(acl);
    }
    return 0;
}
static int32_t pf_ints[4];
static uint8_t pf_bytes[64];
static unsigned pf_count, pf_size;
static proto_factor_t *pf_addi(proto_t *p, int32_t i) {
    (void)p; assert(pf_count < 4); pf_ints[pf_count++] = i; return PF;
}
static proto_factor_t *pf_add(proto_t *p, const void *data, uint32_t n) {
    (void)p; assert(n <= sizeof(pf_bytes) - pf_size); memcpy(pf_bytes + pf_size, data, n);
    pf_size += n; return PF;
}
proto_factor_t *get_proto_factor(void) {
    static proto_factor_t pf = {.add = pf_add, .addi = pf_addi}; return &pf;
}
int32_t proto_read_int(proto_t *p) { (void)p; return 64; }
void *proto_read(proto_t *p, int32_t *n) { (void)p; (void)n; assert(!"unexpected SEND"); return NULL; }

static int setup_ipc(void) {
    unsigned before = m.submits + m.polls + m.files + m.creates;
    int r = bsp_usb_bt_cntl(NULL, 1, USBHCI_CMD_SETUP, NULL, NULL);
    assert(m.submits + m.polls + m.files + m.creates == before);
    return r;
}
static void tick(void) {
    unsigned usb = m.submits + m.polls, files = m.files, pumps = m.pumps;
    uint64_t now = m.ms;
    int was_ready = _bt.ready;
    /* Independent HID mock progresses on every main-loop iteration. This is
     * scheduling evidence, not a physical USB HID stability measurement. */
    m.hid++; m.ticks++; m.in_tick = 1; bsp_usb_bt_poll(); m.in_tick = 0;
    assert(m.submits + m.polls - usb <= 1 && m.files == files && m.ms == now);
    if (!was_ready) assert(m.pumps == pumps);
    if (_bt.ready) assert(m.acked && !_bt.busy && _mtk.stage == MTK_READY);
    assert(m.hid == m.ticks);
}
static void claim(unsigned i) {
    assert(i < 2);
    memset(&_bt, 0, sizeof(_bt));
    _bt.claimed = true; _bt.dev = &devices[i]; _bt.vid = MTK_VID; _bt.pid = 0x7925;
    _bt.ep_evt = 0x81; _bt.ep_acl_in = 0x82; _bt.ep_acl_out = 3;
    h4_asm_init(&_bt.evt_asm, _bt.evt_asm_buf, sizeof(_bt.evt_asm_buf), H4_EVT);
    h4_asm_init(&_bt.acl_asm, _bt.acl_asm_buf, sizeof(_bt.acl_asm_buf), H4_ACL);
    mtk_begin();
}
static void fixture(void) {
    assert(!live_allocs);
    memset(&_bt, 0, sizeof(_bt)); memset(&_mtk, 0, sizeof(_mtk));
    memset(&m, 0, sizeof(m)); memset(queue, 0, sizeof(queue)); queued = 0;
    memset(devices, 0, sizeof(devices));
    devices[0].epoch = 1; devices[1].epoch = 2; devices[0].live = devices[1].live = 1;
    m.ms = 1000; m.chip = 0x7925; m.version = 2; m.sentinel = 0x7925;
    image(501);
    snprintf(expected_path, sizeof(expected_path), "%smt7925/BT_RAM_CODE_MT7925_1_3_hdr.bin", MTK_FW_DIR);
    claim(0);
}
static void advance(int workers) {
    tick();
    if (workers && _mtk.stage == MTK_LOAD_POLL && queue[queued - 1].fn)
        run_worker(queued - 1);
    m.ms++;
}
static void until(mtk_stage_t stage, int workers) {
    for (unsigned guard = 0; guard < 1000; guard++) {
        if (_mtk.stage == stage) return;
        assert(_mtk.stage != MTK_FAILED && _mtk.stage != MTK_READY);
        advance(workers);
    }
    assert(!"stage deadline/guard exceeded");
}
static void finish(void) {
    for (unsigned guard = 0; guard < 5000; guard++) {
        if (_mtk.stage == MTK_FAILED || _mtk.stage == MTK_READY) return;
        advance(1);
    }
    assert(!"setup did not terminate");
}
static void permanent_failure(void) {
    assert(_mtk.stage == MTK_FAILED && !_bt.ready && !_bt.busy);
    assert(!_mtk.job && !_mtk.firmware);
    unsigned before = m.submits + m.polls + m.creates + m.files;
    for (unsigned i = 0; i < 5; i++) { tick(); assert(setup_ipc() == -1); }
    assert(before == m.submits + m.polls + m.creates + m.files);
}
static void cleanup(void) {
    bsp_usb_bt_reset();
    for (unsigned i = 0; i < queued; i++) if (queue[i].fn) run_worker(i);
    assert(!live_allocs && m.opens - (m.file_mode == 1 ? 1 : 0) == m.closes);
    cases++;
}
static void happy(void) {
    const uint32_t sizes[] = {0, 1, 250, 251, 500, 501};
    const uint32_t versions[] = {0, 1, 0xfe, 0xff, 0xdeadbe02, 2};
    for (unsigned i = 0; i < 6; i++) {
        fixture(); m.pending = 2; m.version = versions[i]; m.enable_status = i & 1;
        image(sizes[i]);
        snprintf(expected_path, sizeof(expected_path), "%smt7925/BT_RAM_CODE_MT7925_1_%x_hdr.bin",
                 MTK_FW_DIR, (m.version & 0xff) + 1);
        finish(); assert(_bt.ready && m.reg == 4 && m.reset == 1);
        assert(m.out == command_count + 1 && m.creates == 1 && m.detaches == 1);
        assert(!live_allocs && m.ack == command_count + 1);
        assert(setup_ipc() == 0 && setup_ipc() == 0);
        pf_count = 0;
        assert(bsp_usb_bt_cntl(NULL, 1, USBHCI_CMD_INFO, NULL, NULL) == 0);
        assert(pf_count == 4 && pf_ints[0] == 1 && pf_ints[1] == 1 && pf_ints[2] == MTK_VID);
        m.stream = 3; tick(); assert(m.pumps == 4 && _bt.rx_w - _bt.rx_r == 14);
        pf_size = 0;
        assert(bsp_usb_bt_cntl(NULL, 1, USBHCI_CMD_RECV, NULL, NULL) == 0);
        const uint8_t h4[] = {4, 0x0e, 4, 1, 3, 0x0c, 0, 2, 1, 0, 2, 0, 0xaa, 0xbb};
        assert(pf_size == sizeof(h4) && !memcmp(pf_bytes, h4, sizeof(h4)));
        cleanup();
    }
    fixture(); m.patch_done = 1; image(501); finish(); assert(_bt.ready && m.out == 2); cleanup();
}
static void timing(void) {
    fixture(); m.progress = 1; image(501); m.pending = 2;
    until(MTK_WMT_IN_POLL, 1);
    unsigned submits = m.submits;
    tick(); tick(); assert(_mtk.stage == MTK_WMT_IN_POLL && m.submits == submits);
    m.zeros = 1; tick(); assert(_mtk.stage == MTK_WMT_IN_SUBMIT);
    uint64_t backoff = m.ms + 1;
    assert(_mtk.not_before == backoff);
    tick(); tick(); assert(m.submits == submits);
    m.ms = backoff; tick(); assert(m.submits == submits + 1);
    tick(); tick(); tick(); assert(_mtk.stage == MTK_PATCH_NEXT && _mtk.patch.retry == 1);
    uint64_t progress = m.ms + 100;
    assert(_mtk.patch.not_before == progress);
    tick(); m.ms = progress - 1; tick(); assert(_mtk.stage == MTK_PATCH_NEXT);
    m.ms = progress; tick(); assert(_mtk.stage == MTK_WMT_OUT_SUBMIT);
    while (_mtk.patch.phase != BSP_BTMTK_FW_ACTIVATION) advance(1);
    assert(_mtk.stage == MTK_PATCH_NEXT);
    uint64_t activation = m.ms - 1 + 120;
    assert(_mtk.patch.not_before == activation);
    m.ms = activation - 1; tick(); assert(_mtk.stage == MTK_PATCH_NEXT && !m.reset);
    m.ms = activation; tick(); assert(_mtk.stage == MTK_EP_RESET_SUBMIT && !m.reset);
    until(MTK_WMT_IN_POLL, 1); assert(!_bt.ready && !_bt.bootloader);
    finish(); assert(_bt.ready); cleanup();
}
static void transport_errors(void) {
    fixture(); finish(); unsigned submits = m.submits, polls = m.polls; cleanup();
    /* Inject at every operation, including all four register pairs, each patch
     * block, endpoint reset, and FUNC_CTRL. Poison keeps abandoned TDs live. */
    for (unsigned kind = 0; kind < 2; kind++)
        for (unsigned at = 1; at <= (kind ? polls : submits); at++) {
            fixture(); if (kind) m.fail_poll = at; else m.fail_submit = at;
            finish(); permanent_failure(); assert(devices[0].poison); cleanup();
        }
    for (unsigned at = 1; at <= polls; at++) {
        fixture(); m.short_poll = at; finish(); permanent_failure(); cleanup();
    }
    for (unsigned bad = 1; bad <= 15; bad++) {
        if (bad == 13) continue; /* Linux maps any non-1/2 PATCH flag to UNDONE */
        for (unsigned enable = 0; enable < 2; enable++) {
            if (!enable && bad > 13) continue;
            fixture(); if (enable) m.bad_enable = bad; else m.bad = bad;
            finish(); permanent_failure(); cleanup();
        }
    }
    for (unsigned mode = 2; mode <= 3; mode++) {
        fixture(); m.progress = mode; image(501); finish(); permanent_failure();
        assert(m.out == (mode == 2 ? 20u : 2u) && !m.reset); cleanup();
    }
    fixture(); m.sentinel = 0x7663; finish(); permanent_failure(); assert(m.reg == 1); cleanup();
    fixture(); m.chip = 0x7922; finish(); permanent_failure(); assert(m.reg == 4 && !m.creates); cleanup();
    /* A pending TD at the WMT deadline is failed, never reset/reused. */
    for (unsigned mode = 0; mode < 3; mode++) {
        fixture(); until(MTK_WMT_IN_SUBMIT, 1);
        uint64_t deadline = _mtk.deadline;
        if (mode == 1) { m.pending = 100; tick(); assert(_mtk.stage == MTK_WMT_IN_POLL); }
        if (mode == 2) {
            m.zeros = 100; tick(); tick(); assert(_mtk.stage == MTK_WMT_IN_SUBMIT);
        }
        m.ms = deadline; tick(); permanent_failure();
        if (devices[0].pending) devices[0].poison = 1;
        cleanup();
    }
}
static void loading_errors(void) {
    for (unsigned mode = 1; mode <= 9; mode++) {
        fixture(); m.file_mode = mode;
        if (mode == 7) put_le32(fw + 100, UINT32_MAX);
        finish();
        if (mode == 8) assert(_bt.ready); /* Exact cap, EOF: not truncated. */
        else { permanent_failure(); assert(!m.out && !m.reset); }
        cleanup();
    }
    for (unsigned mode = 0; mode < 3; mode++) {
        fixture(); if (mode == 0) m.thread_fail = 1; else m.alloc_fail = mode;
        finish(); permanent_failure(); assert(!queued || m.alloc_fail == 2); cleanup();
    }
    fixture(); until(MTK_LOAD_POLL, 0);
    mtk_fw_job_t *job = _mtk.job;
    assert(job->refs == 2 && !job->done && !m.files);
    uint64_t deadline = _mtk.deadline;
    m.ms = deadline - 1; tick(); assert(_mtk.job == job && _bt.busy);
    m.ms = deadline; tick(); permanent_failure();
    assert(job->refs == 1 && live_allocs == 1);
    run_worker(0); assert(!live_allocs); permanent_failure(); cleanup();
    /* Worker-first: release/acquire publication, one owner ref, then transfer
     * data ownership into _mtk, free job, and finally free firmware at reset. */
    fixture(); until(MTK_LOAD_POLL, 0); job = _mtk.job;
    unsigned before = frees; run_worker(0);
    assert(__atomic_load_n(&job->done, __ATOMIC_ACQUIRE) == 1 && job->refs == 1);
    uint8_t *data = job->data; assert(data && job->length == fw_len && live_allocs == 2);
    tick(); assert(!_mtk.job && _mtk.firmware == data && live_allocs == 1 && frees == before + 1);
    cleanup(); assert(frees == before + 2);
}
/* Enumerate unique live phase contexts from the production run, then cancel at
 * each one. This covers repeated register/WMT stages, FW pending and published,
 * activation, reset and enable without a repeated giant scenario template. */
typedef struct { int stage; unsigned reg, op, flag, phase, done; } phase_key_t;
static phase_key_t key(void) {
    return (phase_key_t){_mtk.stage, _mtk.reg_index, _mtk.command.op, _mtk.command.flag,
                   _mtk.patch.phase, _mtk.job ? _mtk.job->done : 0};
}
static int equal(phase_key_t a, phase_key_t b) {
    return a.stage == b.stage && a.reg == b.reg && a.op == b.op && a.flag == b.flag &&
           a.phase == b.phase && a.done == b.done;
}
static void cancellation(void) {
    phase_key_t keys[80]; unsigned count = 0;
    fixture();
    for (unsigned guard = 0; guard < 1000; guard++) {
        phase_key_t k = key(); unsigned i;
        for (i = 0; i < count && !equal(keys[i], k); i++) {}
        if (i == count) { assert(count < 80); keys[count++] = k; }
        if (_mtk.stage == MTK_READY) break;
        /* Record LOAD_POLL both before and after worker publication. */
        if (_mtk.stage == MTK_LOAD_POLL && queue[0].fn) run_worker(0);
        else { tick(); m.ms++; }
    }
    assert(_bt.ready); cleanup();
    for (unsigned reset = 0; reset < 2; reset++) for (unsigned at = 0; at < count; at++) {
        fixture(); unsigned guard;
        for (guard = 0; guard < 1000 && !equal(key(), keys[at]); guard++) {
            if (_mtk.stage == MTK_LOAD_POLL && queue[0].fn) run_worker(0);
            else { tick(); m.ms++; }
        }
        assert(guard < 1000);
        mtk_fw_job_t *job = _mtk.job;
        int late = job && !job->done;
        devices[0].poison = 1; devices[0].live = 0;
        struct bsp_usb_dev before = devices[0];
        if (reset) bsp_usb_bt_reset(); else bsp_usb_bt_detach(&devices[0]);
        assert(!_bt.claimed && !_bt.dev && !_bt.busy && !_bt.ready);
        assert(_mtk.stage == MTK_IDLE && !_mtk.job && !_mtk.firmware);
        assert(!memcmp(&before, &devices[0], sizeof(before)));
        if (late) { assert(job->refs == 1 && live_allocs == 1); run_worker(0); }
        assert(!live_allocs); tick(); assert(setup_ipc() == -1); cleanup();
    }
    /* FAILED/IDLE and non-owner detach are also no-op hardware paths. */
    fixture(); until(MTK_LOAD_POLL, 0); mtk_fw_job_t *job = _mtk.job;
    bsp_usb_bt_detach(&devices[1]); assert(_mtk.job == job && job->refs == 2);
    cleanup();
    fixture(); m.thread_fail = 1; finish(); bsp_usb_bt_detach(&devices[0]); cleanup();
}
static void late_worker(void) {
    for (unsigned reset = 0; reset < 2; reset++) {
        fixture(); until(MTK_LOAD_POLL, 0); mtk_fw_job_t *old = _mtk.job;
        if (reset) bsp_usb_bt_reset(); else bsp_usb_bt_detach(&devices[0]);
        assert(old->refs == 1);
        devices[0].poison = 1; devices[0].live = 0;
        m.submits = m.polls = m.reg = m.out = m.reset = m.ack = 0;
        m.version = 0xfe; claim(1); until(MTK_LOAD_POLL, 0);
        mtk_fw_job_t *fresh = _mtk.job;
        assert(fresh != old && fresh->refs == 2 && !fresh->done);
        /* Late old job still opens its own immutable original filename. */
        run_worker(0); assert(_mtk.job == fresh && fresh->refs == 2 && !fresh->done);
        snprintf(expected_path, sizeof(expected_path), "%smt7925/BT_RAM_CODE_MT7925_1_ff_hdr.bin", MTK_FW_DIR);
        run_worker(1); assert(fresh->done && fresh->refs == 1);
        finish(); assert(_bt.ready && _bt.dev == &devices[1]); cleanup();
    }
}
static void ipc_probe(void) {
    fixture(); bsp_usb_bt_reset(); assert(setup_ipc() == -1); tick();
    _bt.claimed = true; _bt.dev = &devices[0]; _bt.vid = 0x8087;
    assert(setup_ipc() == -1 && _mtk.stage == MTK_IDLE);
    _bt.vid = MTK_VID; assert(setup_ipc() == -1 && _bt.busy && _mtk.stage == MTK_REG_SUBMIT);
    for (unsigned i = 0; i < 10; i++) assert(setup_ipc() == -1);
    cleanup();
    /* A valid MTK BT descriptor is now claimable; already-claimed or
     * non-MTK/NULL probes remain rejected without side effects. */
    const uint8_t cfg[] = {9, 4, 0, 0, 3, 0xe0, 1, 1, 0,
                          7, 5, 0x81, 3, 64, 0, 1,
                          7, 5, 0x82, 2, 64, 0, 0,
                          7, 5, 3, 2, 64, 0, 0};
    fixture();
    bsp_usb_bt_reset();
    assert(bsp_usb_bt_probe(NULL, 0x8087, 0, NULL, -1) == -1);
    assert(bsp_usb_bt_probe(&devices[0], 0x8087, 0, cfg, sizeof(cfg)) == -1);
    assert(bsp_usb_bt_probe(&devices[0], MTK_VID, 0x7925, cfg, sizeof(cfg)) == 0);
    assert(_bt.claimed && _bt.dev == &devices[0] && _bt.vid == MTK_VID && _bt.pid == 0x7925);
    assert(_bt.ep_evt == 0x81 && _bt.ep_acl_in == 0x82 && _bt.ep_acl_out == 3);
    assert(_bt.busy && _mtk.stage == MTK_REG_SUBMIT);
    assert(bsp_usb_bt_probe(&devices[0], MTK_VID, 0x7925, cfg, sizeof(cfg)) == -1);
    cleanup();
}
int main(int argc, char **argv) {
    assert(argc == 2);
    if (!strcmp(argv[1], "happy")) happy();
    else if (!strcmp(argv[1], "timing")) timing();
    else if (!strcmp(argv[1], "transport")) transport_errors();
    else if (!strcmp(argv[1], "loading")) loading_errors();
    else if (!strcmp(argv[1], "cancel")) cancellation();
    else if (!strcmp(argv[1], "late")) late_worker();
    else if (!strcmp(argv[1], "ipc")) ipc_probe();
    else assert(!"unknown suite");
    printf("PASS: %s: %u cases; host HID mock progresses every tick\n", argv[1], cases);
    return 0;
}
'''


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    includes = [BSP / "include", BOARD / "include", REPO / "system/gui/libs/usb/include",
                REPO / "system/gui/libs/hid/include", EWOKSYS, REPO / "kernel/kernel/include",
                REPO / "kernel/platform/x86/arch/common/include", REPO / "kernel/lib/include"]
    missing = [name for name in ("bsp_btmtk_wmt_encode", "bsp_btmtk_wmt_decode")
               if name not in MTK.read_text() or name not in (BSP / "include/bsp/bsp_btmtk.h").read_text()]
    failures = []
    with tempfile.TemporaryDirectory(prefix="strix-usbbt-step-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS.replace("@USB@", str(USB)))
        for opt in ("-O0", "-O2"):
            sdk = clang + ["--target=x86_64-none-elf", "-std=c99", opt, "-ffreestanding",
                           "-nostdinc", "-mno-red-zone", "-Wall", "-Wextra", "-Werror",
                           "-isystem", str(resource / "include"),
                           "-I", str(REPO / "system/basic/libc/libewoksys/include")]
            for include in includes:
                sdk += ["-I", str(include)]
            for source in (USB, MTK):
                result = subprocess.run(sdk + ["-c", str(source), "-o", str(root / (source.stem + opt + ".o"))],
                                        timeout=60)
                if result.returncode:
                    failures.append(f"freestanding {source.name} {opt}")
                else:
                    print(f"PASS: full {source.name}, x86_64 freestanding, real SDK headers {opt}", flush=True)
            if missing:
                continue
            binary = root / ("test" + opt)
            native = clang + ["-std=c99", "-D_DEFAULT_SOURCE", opt, "-g", "-Wall", "-Wextra", "-Werror",
                              "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                              "-fno-sanitize-recover=all"]
            for include in includes:
                native += ["-I", str(include)]
            result = subprocess.run(native + [str(harness), str(MTK), "-o", str(binary)], timeout=60)
            if result.returncode:
                failures.append("host compile " + opt)
                continue
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            for suite in ("happy", "timing", "transport", "loading", "cancel", "late", "ipc"):
                print(f"Run ASan/UBSan {opt}: {suite}", flush=True)
                result = subprocess.run([str(binary), suite], env=env, timeout=60)
                if result.returncode:
                    failures.append(f"{opt} {suite} (exit {result.returncode})")
    if missing:
        failures.append("WAIT: codec implementation/header not landed: " + ", ".join(missing))
    if failures:
        raise SystemExit("FAIL: " + "; ".join(failures))
    print("Conclusion: host-only checks passed; NOT physical HID/USB validation; board probe enablement is hardware-tested.")


if __name__ == "__main__":
    run()
