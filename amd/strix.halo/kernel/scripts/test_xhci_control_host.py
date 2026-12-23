#!/usr/bin/env python3
"""Run original EP0/ring/event/command functions with host-only MMIO/time mocks."""

import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
BSP = BOARD / "system/libs/bsp"
SOURCE_PATH = BSP / "src/xhci.c"
SOURCE = SOURCE_PATH.read_text()


def function(name):
    pattern = r"^(?:static\s+)?(?:inline\s+)?[\w*]+\s+" + name + r"\("
    matches = list(re.finditer(pattern, SOURCE, re.M))
    assert len(matches) == 1, name
    start = matches[0].start()
    return SOURCE[start:SOURCE.index("\n}", start) + 2] + "\n"


CONSTANTS = SOURCE[SOURCE.index("#define XHCI_CAPLENGTH"):
                   SOURCE.index("static inline uint64_t now_ms(")]
for late_define in ("XHCI_INT_IN_WEDGE_MS", "INT_IN_MIN_EXP"):
    CONSTANTS += re.search(r"^#define " + late_define + r".*$", SOURCE, re.M)[0] + "\n"
NAMES = ("xhci_copy16", "xhci_zero", "w64", "arena_take", "arena_free", "ring_push", "ring_doorbell",
         "handle_xfer_event", "hc_check_fatal", "xhci_process_events", "cmd_abort",
         "xhci_cmd", "xhci_port_connected", "xhci_device_detach", "control_device_ready",
         "ep_recover", "xhci_control_submit", "xhci_control_poll",
         "xhci_control_xfer", "int_interval", "int_in_arm", "xhci_int_in_poll")
FUNCTIONS = "\n".join(function(name) for name in NAMES)

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <bsp/xhci.h>
@CONSTANTS@
static uint64_t now_ms(void);
static int usleep(unsigned int);
static uint32_t get32(ewokos_addr_t);
static void put32(ewokos_addr_t, uint32_t);
static void test_fence(void);
#define xhci_dmb() test_fence()
#define klog(...) ((void)0)
@FUNCTIONS@

static xhci_hc_t hc;
static xhci_dev_t dev, hid;
static uint8_t pool[XHCI_DMA_POOL_SIZE], out[1025], target[1025];
static uint32_t events[EVT_TRBS * 4], commands[RING_TRBS * 4];
static uint64_t dcbaa[XHCI_MAX_SLOTS + 1];
static unsigned cases;
static struct {
    uint64_t ms;
    unsigned sleeps, time_reads, status_reads, port_reads, fences, bells;
    unsigned cmd_count, cmd_types[16], cmd_codes[16], cmd_fail_at, cmd_hang_at;
    unsigned evt_enq, evt_cycle, stage, link_fences, nr_stages;
    uint32_t fatal, start_enq, start_cycle;
    bool connected[3], checking_td, doorbell_fenced, abort_hang;
    unsigned sleep_action, action_at;
    usb_setup_pkt_t setup;
    bool dir_in;
} m;

static uint8_t *bounce(void) {
    return ((xhci_arena_t *)dev.arena)->virt + ARENA_OFF_CTRL_BUF;
}

static void enqueue(uint32_t slot, uint32_t dci, uint64_t trb,
                    uint32_t code, uint32_t residue, uint32_t type) {
    uint32_t *e = &events[m.evt_enq * 4];
    e[0] = (uint32_t)trb; e[1] = (uint32_t)(trb >> 32);
    e[2] = (code << 24) | residue;
    e[3] = (slot << 24) | (dci << 16) | TRB_TYPE(type) | m.evt_cycle;
    if (++m.evt_enq == EVT_TRBS) { m.evt_enq = 0; m.evt_cycle ^= 1; }
}

static void transfer(xhci_dev_t *d, unsigned dci, uint64_t trb,
                     unsigned code, unsigned residue) {
    enqueue(d->slot_id, dci, trb, code, residue, TRB_EVT_XFER);
}

static uint64_t preceding(uint64_t trb) {
    uint64_t base = dev.eps[1].ring_phys;
    unsigned index = (unsigned)((trb - base) / 16);
    return base + (uint64_t)((index + RING_TRBS - 2) % (RING_TRBS - 1)) * 16;
}

static void complete(unsigned code, unsigned residue) {
    transfer(&dev, 1, dev.eps[1].td_last_phys, code, residue);
}

static uint64_t now_ms(void) { m.time_reads++; return m.ms; }

static int usleep(unsigned int us) {
    assert(!m.checking_td && us == 100);
    m.sleeps++; m.ms++;
    if (m.sleep_action && m.sleeps == m.action_at) {
        unsigned action = m.sleep_action; m.sleep_action = 0;
        if (action == 1) { memset(bounce(), 0x5a, dev.ctrl_len); complete(CC_SUCCESS, 0); }
        if (action == 2) complete(CC_STALL, 0);
        if (action == 3) m.fatal = USBSTS_HSE;
        if (action == 4) m.connected[1] = false;
        if (action == 6) hc.present = false;
        if (action == 7) dev.used = false;
        if (action == 8) dev.hc = NULL;
        if (action == 5) {
            memset(bounce(), 0x5a, dev.ctrl_len);
            transfer(&dev, 1, preceding(dev.eps[1].td_last_phys), CC_SHORT_PKT, 3);
            complete(CC_SUCCESS, 0);
        }
    }
    return 0;
}

static uint32_t get32(ewokos_addr_t addr) {
    if (addr == hc.op + XHCI_USBSTS) { m.status_reads++; return m.fatal; }
    for (unsigned p = 1; p <= 2; p++) {
        if (addr == hc.op + XHCI_PORTSC(p)) {
            m.port_reads++; return m.connected[p] ? PORTSC_CCS : 0;
        }
    }
    if (addr == hc.op + XHCI_CRCR) return m.abort_hang ? CRCR_CRR : 0;
    assert(false); return 0;
}

static void verify_td(void) {
    xhci_ep_t *ep = &dev.eps[1];
    unsigned i = m.start_enq, cycle = m.start_cycle;
    uint32_t setup_lo, setup_hi;
    memcpy(&setup_lo, &m.setup, 4); memcpy(&setup_hi, (uint8_t *)&m.setup + 4, 4);
    for (unsigned s = 0; s < m.nr_stages; s++) {
        uint32_t *t = &ep->ring[i * 4];
        if (s == 0) {
            assert(t[0] == setup_lo && t[1] == setup_hi && t[2] == 8);
            assert(t[3] == (TRB_TYPE(TRB_SETUP) | TRB_IDT | cycle |
                    (m.setup.wLength ? (m.dir_in ? TRB_TRT_IN : TRB_TRT_OUT) : 0)));
        } else if (s == 1 && m.setup.wLength) {
            uint64_t bus = ((xhci_arena_t *)dev.arena)->bus + ARENA_OFF_CTRL_BUF;
            assert(t[0] == (uint32_t)bus && t[1] == (uint32_t)(bus >> 32));
            assert(t[2] == m.setup.wLength && t[3] == (TRB_TYPE(TRB_DATA) |
                    TRB_ISP | cycle | (m.dir_in ? TRB_DIR_IN : 0)));
        } else {
            assert(t[0] == 0 && t[1] == 0 && t[2] == 0);
            assert(t[3] == (TRB_TYPE(TRB_STATUS) | TRB_IOC | cycle |
                    ((!m.setup.wLength || !m.dir_in) ? TRB_DIR_IN : 0)));
            assert(ep->td_last_phys == ep->ring_phys + (uint64_t)i * 16);
        }
        if (++i == RING_TRBS - 1) {
            uint32_t *l = &ep->ring[i * 4];
            assert(l[0] == (uint32_t)ep->ring_phys && l[1] == (uint32_t)(ep->ring_phys >> 32));
            assert(l[2] == 0 && l[3] == (TRB_TYPE(TRB_LINK) | TRB_TC | cycle));
            i = 0; cycle ^= 1;
        }
    }
    assert(ep->enq == i && ep->cycle == cycle);
}

static void test_fence(void) {
    m.fences++;
    if (!m.checking_td) return;
    xhci_ep_t *ep = &dev.eps[1];
    assert(dev.ctrl_pending && !dev.ctrl_failed);
    if (ep->enq == RING_TRBS - 1) {
        uint32_t *l = &ep->ring[ep->enq * 4];
        assert(l[0] == (uint32_t)ep->ring_phys && l[1] == (uint32_t)(ep->ring_phys >> 32));
        assert(l[2] == 0 && (l[3] & 1) != ep->cycle);
        m.link_fences++; return;
    }
    if (m.stage == m.nr_stages) {
        assert(ep->in_flight); verify_td(); m.doorbell_fenced = true; return;
    }
    uint32_t *t = &ep->ring[ep->enq * 4];
    assert(!ep->in_flight && (t[3] & 1) != ep->cycle);
    if (m.stage == 0) {
        uint32_t lo, hi;
        memcpy(&lo, &m.setup, 4); memcpy(&hi, (uint8_t *)&m.setup + 4, 4);
        assert(t[0] == lo && t[1] == hi && t[2] == 8);
    } else if (m.stage == 1 && m.setup.wLength) {
        uint64_t bus = ((xhci_arena_t *)dev.arena)->bus + ARENA_OFF_CTRL_BUF;
        assert(t[0] == (uint32_t)bus && t[1] == (uint32_t)(bus >> 32));
        assert(t[2] == m.setup.wLength);
        if (!m.dir_in) assert(!memcmp(bounce(), out, m.setup.wLength));
    } else assert(t[0] == 0 && t[1] == 0 && t[2] == 0);
    m.stage++;
}

static void put32(ewokos_addr_t addr, uint32_t value) {
    if (addr == hc.db + dev.slot_id * 4u) {
        assert(value == 1 && dev.ctrl_pending && dev.eps[1].in_flight);
        if (m.checking_td) {
            assert(m.stage == m.nr_stages && m.doorbell_fenced);
            verify_td(); m.checking_td = false;
        }
        m.bells++; return;
    }
    if (addr == hc.db + hid.slot_id * 4u) { assert(value == 3); m.bells++; return; }
    if (addr == hc.db) {
        assert(value == 0 && !m.checking_td && m.cmd_count < 16);
        unsigned type = TRB_GET_TYPE(commands[((hc.cmd_enq + RING_TRBS - 2) %
                                              (RING_TRBS - 1)) * 4 + 3]);
        m.cmd_types[m.cmd_count++] = type;
        if (type == TRB_RESET_EP || type == TRB_SET_TR_DEQ) {
            assert(dev.ctrl_pending && dev.ctrl_failed);
            uint32_t *c = &commands[((hc.cmd_enq + RING_TRBS - 2) % (RING_TRBS - 1)) * 4];
            assert(c[3] == (TRB_TYPE(type) | (1u << 16) | (dev.slot_id << 24) | hc.cmd_cycle));
            if (type == TRB_SET_TR_DEQ) {
                uint64_t deq = (dev.eps[1].ring_phys + (uint64_t)dev.eps[1].enq * 16) |
                               dev.eps[1].cycle;
                assert(c[0] == (uint32_t)deq && c[1] == (uint32_t)(deq >> 32) && !c[2]);
            }
        } else assert(type == TRB_DISABLE_SLOT);
        if (m.cmd_count == m.cmd_hang_at) return;
        unsigned code = m.cmd_count == m.cmd_fail_at ? CC_TX_ERR : CC_SUCCESS;
        m.cmd_codes[m.cmd_count - 1] = code;
        enqueue(dev.slot_id, 0, hc.cmd_trb_phys, code, 0, TRB_EVT_CMD);
        return;
    }
    if (addr == hc.op + XHCI_USBSTS) { assert(value == USBSTS_HSE); m.fatal &= ~USBSTS_HSE; return; }
    if (addr == hc.op + XHCI_CRCR || addr == hc.op + XHCI_CRCR + 4) return;
    if (addr == hc.rt + XHCI_IR0_ERDP || addr == hc.rt + XHCI_IR0_ERDP + 4) return;
    assert(false);
}

static void init_dev(xhci_dev_t *d, unsigned slot) {
    xhci_arena_t *a = arena_take(); assert(a);
    d->used = true; d->hc = &hc; d->slot_id = slot; d->root_port = slot;
    d->arena = a; d->eps[1].open = true;
    d->eps[1].ring = (uint32_t *)(a->virt + ARENA_OFF_EP0_RING);
    d->eps[1].ring_phys = a->bus + ARENA_OFF_EP0_RING; d->eps[1].cycle = 1;
    hc.slot_dev[slot] = d; hc.dcbaa[slot] = a->bus;
}

static void reset(void) {
    memset(&m, 0, sizeof(m)); memset(&hc, 0, sizeof(hc));
    memset(&dev, 0, sizeof(dev)); memset(&hid, 0, sizeof(hid));
    memset(_arenas, 0, sizeof(_arenas)); memset(events, 0, sizeof(events));
    memset(commands, 0, sizeof(commands)); memset(dcbaa, 0, sizeof(dcbaa));
    _pool.virt = pool; _pool.bus = 0x100000000ull; _pool.used = 0;
    m.evt_cycle = 1; m.connected[1] = m.connected[2] = true; m.ms = 50;
    hc.present = true; hc.max_slots = XHCI_MAX_SLOTS; hc.num_ports = 2;
    hc.op = 0x100000; hc.rt = 0x200000; hc.db = 0x300000;
    hc.evt = events; hc.evt_phys = 0x200000000ull; hc.evt_cycle = 1;
    hc.cmd = commands; hc.cmd_phys = 0x300000000ull; hc.cmd_cycle = 1;
    hc.dcbaa = dcbaa; init_dev(&dev, 1); init_dev(&hid, 2);
    memset(bounce(), 0xcc, XHCI_CTRL_BUF_SIZE);
    for (unsigned i = 0; i < sizeof(out); i++) out[i] = (uint8_t)(i ^ 0x69);
    memset(target, 0xa5, sizeof(target)); cases++;
}

static usb_setup_pkt_t setup(unsigned len, bool in) {
    usb_setup_pkt_t s = {0}; s.bmRequestType = in ? 0xc0 : 0x40;
    s.bRequest = 0x1; s.wValue = 0x1234; s.wIndex = 0x5678; s.wLength = len;
    return s;
}

static void checked_submit(unsigned len, bool in) {
    m.setup = setup(len, in); m.dir_in = in;
    m.nr_stages = len ? 3 : 2; m.stage = m.link_fences = 0;
    m.start_enq = dev.eps[1].enq; m.start_cycle = dev.eps[1].cycle;
    m.doorbell_fenced = false; m.checking_td = true;
    unsigned sleeps = m.sleeps, cmds = m.cmd_count, bells = m.bells, fences = m.fences;
    assert(xhci_control_submit(&dev, &m.setup, in || !len ? NULL : out, in) == 0);
    assert(!m.checking_td && m.bells == bells + 1 && m.sleeps == sleeps && m.cmd_count == cmds);
    assert(m.fences == fences + m.nr_stages + m.link_fences + 1);
    assert(dev.ctrl_pending && !dev.ctrl_failed && dev.ctrl_len == len && dev.ctrl_dir_in == in);
    assert(dev.ctrl_started_ms == m.ms);
}

static int poll(void *data, unsigned capacity, unsigned *actual) {
    unsigned sleeps = m.sleeps, cmds = m.cmd_count, times = m.time_reads;
    unsigned reads = m.status_reads, bells = m.bells;
    int result = xhci_control_poll(&dev, data, capacity, actual);
    assert(m.sleeps == sleeps && m.cmd_count == cmds && m.bells == bells);
    assert(m.time_reads <= times + 1 && m.status_reads <= reads + 2);
    return result;
}

static void untouched(void) {
    for (unsigned i = 0; i < sizeof(target); i++) assert(target[i] == 0xa5);
}

static void rejected(void) {
    usb_setup_pkt_t s = setup(8, false);
    uint8_t saved[XHCI_CTRL_BUF_SIZE]; memcpy(saved, bounce(), sizeof(saved));
    unsigned enq = dev.eps[1].enq, bells = m.bells, cmds = m.cmd_count;
    assert(xhci_control_submit(&dev, &s, out, false) == -1);
    assert(dev.eps[1].enq == enq && m.bells == bells && m.cmd_count == cmds);
    assert(!memcmp(saved, bounce(), sizeof(saved)));
}

static void test_success(void) {
    for (unsigned in = 0; in < 2; in++) {
        for (unsigned len = 0; len <= 1024; len = len == 0 ? 8 : len == 8 ? 1024 : 1025) {
            reset(); checked_submit(len, in); unsigned actual = 99;
            assert(poll(NULL, 0, &actual) == 0 && actual == 0); untouched(); rejected();
            if (!in && len) {
                memset(out, 0, len); /* No pointer to the submitter survives. */
                for (unsigned i = 0; i < len; i++) assert(bounce()[i] == (uint8_t)(i ^ 0x69));
            }
            memset(bounce(), 0x5a, len); complete(CC_SUCCESS, 0);
            xhci_process_events(&hc);
            assert(dev.eps[1].done && !dev.eps[1].in_flight && dev.ctrl_pending);
            rejected(); untouched();
            if (len && in) {
                assert(poll(NULL, len, &actual) == -1 && !dev.ctrl_failed);
                rejected();
            }
            assert(poll(in && len ? target : NULL, len, &actual) == 1 && actual == len);
            assert(!dev.ctrl_pending && !dev.ctrl_failed && !dev.eps[1].done);
            for (unsigned i = 0; i < sizeof(target); i++)
                assert(target[i] == (in && i < len ? 0x5a : 0xa5));
            assert(poll(target, len, &actual) == -1 && actual == 0);
            checked_submit(0, false); complete(CC_SUCCESS, 0);
            assert(poll(NULL, 0, NULL) == 1);
        }
    }
    for (unsigned capacity = 0; capacity <= 10; capacity++) {
        reset(); checked_submit(8, true); memset(bounce(), 0x5a, 8);
        complete(CC_SUCCESS, 0); unsigned n;
        assert(poll(target, capacity, &n) == 1 && n == (capacity < 8 ? capacity : 8));
        for (unsigned i = 0; i < sizeof(target); i++) assert(target[i] == (i < n ? 0x5a : 0xa5));
    }
    reset(); checked_submit(8, false); complete(CC_SUCCESS, 0); unsigned n;
    assert(poll(NULL, 3, &n) == 1 && n == 3); untouched();
}

static void test_validation(void) {
    reset(); usb_setup_pkt_t s = setup(1025, false); unsigned n = 99;
    assert(xhci_control_submit(&dev, &s, out, false) == -1);
    assert(xhci_control_submit(NULL, &s, out, false) == -1);
    assert(xhci_control_submit(&dev, NULL, out, false) == -1);
    s.wLength = 1; assert(xhci_control_submit(&dev, &s, NULL, false) == -1);
    assert(xhci_control_poll(NULL, target, 8, &n) == -1 && n == 0);
    assert(xhci_control_xfer(&dev, &s, NULL, true) == -1 && !dev.ctrl_pending);
    for (unsigned kind = 0; kind < 16; kind++) {
        reset(); xhci_arena_t *a = dev.arena;
        switch (kind) {
        case 0: dev.used = false; break;
        case 1: dev.hc = NULL; break;
        case 2: hc.present = false; break;
        case 3: hc.failed = true; break;
        case 4: dev.arena = NULL; break;
        case 5: a->used = false; break;
        case 6: a->virt = NULL; break;
        case 7: a->bus = 0; break;
        case 8: dev.eps[1].open = false; break;
        case 9: dev.eps[1].ring = NULL; break;
        case 10: dev.slot_id = 0; break;
        case 11: dev.slot_id = XHCI_MAX_SLOTS + 1; break;
        case 12: hc.slot_dev[1] = NULL; break;
        case 13: dev.root_port = 0; break;
        case 14: hc.evt = NULL; break;
        case 15: dev.eps[1].in_flight = true; break;
        }
        assert(xhci_control_submit(&dev, &s, out, false) == -1 && !m.bells && !m.sleeps);
    }
    reset(); m.connected[1] = false; rejected();
    reset(); m.fatal = USBSTS_HSE; rejected(); assert(hc.failed && !hc.present);
    reset(); dev.root_port = 3; rejected();
    reset(); hc.max_slots = 0; rejected();
}

static void test_short_and_wrap(void) {
    for (unsigned residue = 0; residue <= 9; residue++) {
        reset(); checked_submit(8, true); memset(bounce(), 0x5a, 8);
        transfer(&dev, 1, preceding(dev.eps[1].td_last_phys), CC_SHORT_PKT, residue);
        unsigned n = 99; assert(poll(target, 8, &n) == 0 && n == 0);
        assert(dev.eps[1].in_flight && !dev.eps[1].done); untouched(); rejected();
        complete(CC_SUCCESS, 0); assert(poll(target, 8, &n) == 1);
        assert(n == (residue > 8 ? 0 : 8 - residue));
    }
    reset(); checked_submit(8, true); complete(CC_SHORT_PKT, 5); unsigned n;
    assert(poll(target, 8, &n) == 1 && n == 3);
    reset();
    for (unsigned i = 0; i < 180; i++) {
        checked_submit(i % 3 ? 8 : 0, i % 2);
        if (dev.ctrl_len) {
            transfer(&dev, 1, preceding(dev.eps[1].td_last_phys), CC_SHORT_PKT, 3);
        }
        complete(CC_SUCCESS, 0);
        assert(poll(target, 8, &n) == 1 && n == (dev.ctrl_len ? 5u : 0u));
    }
    assert(dev.eps[1].cycle == 0 && hc.evt_cycle == 0);
}

static void poisoned(void) {
    unsigned n = 99;
    assert(dev.ctrl_pending && dev.ctrl_failed); rejected(); untouched();
    /* DMA may still write after the caller has returned; a late success is not recovery. */
    memset(bounce(), 0xee, 8); complete(CC_SUCCESS, 0);
    assert(poll(target, 8, &n) == -1 && n == 0); rejected(); untouched();
}

static void test_failures(void) {
    for (unsigned kind = 0; kind < 10; kind++) {
        reset(); checked_submit(8, true); unsigned n;
        switch (kind) {
        case 0:
            m.ms += XHCI_CTRL_TIMEOUT_MS;
            assert(poll(target, 8, &n) == 0); m.ms++; break;
        case 1: complete(CC_STALL, 0); break;
        case 2: transfer(&dev, 1, preceding(dev.eps[1].td_last_phys), CC_STALL, 0); break;
        case 3: transfer(&dev, 1, preceding(preceding(dev.eps[1].td_last_phys)), CC_TX_ERR, 0); break;
        case 4: m.fatal = USBSTS_HSE; break;
        case 5: m.fatal = USBSTS_HCE; break;
        case 6: m.connected[1] = false; break;
        case 7: hc.present = false; break;
        case 8: hc.failed = true; break;
        case 9: dev.used = false; break;
        }
        assert(poll(target, 8, &n) == -1 && n == 0); poisoned();
        assert(!m.sleeps && !m.cmd_count);
    }
    for (unsigned kind = 0; kind < 3; kind++) {
        reset(); checked_submit(8, true); complete(CC_SUCCESS, 0);
        xhci_process_events(&hc); unsigned n;
        if (kind == 0) m.fatal = USBSTS_HSE;
        if (kind == 1) m.connected[1] = false;
        if (kind == 2) hc.failed = true;
        assert(poll(target, 8, &n) == -1); poisoned();
    }
    reset(); checked_submit(8, true);
    complete(CC_STALL, 0); complete(CC_SUCCESS, 0);
    unsigned n; assert(poll(target, 8, &n) == -1); poisoned();
    reset(); checked_submit(8, true);
    transfer(&dev, 1, dev.eps[1].ring_phys + 50 * 16, CC_STALL, 0);
    assert(poll(target, 8, &n) == 0 && !dev.ctrl_failed);
    complete(CC_SUCCESS, 0); assert(poll(target, 8, &n) == 1 && n == 8);
}

static void test_sync(void) {
    for (unsigned in = 0; in < 2; in++) {
        for (unsigned len = 0; len <= 8; len += 8) {
            reset(); usb_setup_pkt_t s = setup(len, in);
            m.sleep_action = 1; m.action_at = 2;
            assert(xhci_control_xfer(&dev, &s, len ? (in ? target : out) : NULL, in) == (int)len);
            assert(m.sleeps == 2 && !m.cmd_count && !dev.ctrl_pending);
            for (unsigned i = 0; i < sizeof(target); i++)
                assert(target[i] == (in && i < len ? 0x5a : 0xa5));
        }
    }
    reset(); usb_setup_pkt_t s = setup(8, true);
    m.sleep_action = 5; m.action_at = 1;
    assert(xhci_control_xfer(&dev, &s, target, true) == 5 && !dev.ctrl_pending);
    reset(); s = setup(8, false); m.sleep_action = 5; m.action_at = 1;
    assert(xhci_control_xfer(&dev, &s, out, false) == 8 && !dev.ctrl_pending);
    untouched(); s = setup(8, true);
    for (unsigned failure = 0; failure < 6; failure++) {
        reset(); m.sleep_action = 2; m.action_at = 1;
        if (failure == 1 || failure == 2) m.cmd_fail_at = failure;
        if (failure == 3 || failure == 4) m.cmd_hang_at = failure - 2;
        if (failure == 5) { m.cmd_hang_at = 1; m.abort_hang = true; }
        uint64_t old_status = dev.eps[1].ring_phys + 32;
        assert(xhci_control_xfer(&dev, &s, target, true) == -1); untouched();
        assert(m.cmd_types[0] == TRB_RESET_EP);
        if (!failure) {
            assert(m.cmd_count == 2 && m.cmd_types[1] == TRB_SET_TR_DEQ);
            assert(!dev.ctrl_pending && !dev.ctrl_failed && dev.eps[1].td_last_phys == 0);
            checked_submit(8, true);
            transfer(&dev, 1, old_status, CC_STALL, 0);
            transfer(&dev, 1, old_status - 16, CC_SHORT_PKT, 8);
            unsigned n; assert(poll(target, 8, &n) == 0 && !dev.ctrl_failed);
            complete(CC_SUCCESS, 0); assert(poll(target, 8, &n) == 1 && n == 8);
        } else {
            assert(m.cmd_count == (failure == 2 || failure == 4 ? 2u : 1u));
            poisoned();
        }
    }
    reset(); assert(xhci_control_xfer(&dev, &s, target, true) == -1);
    assert(m.sleeps == XHCI_CTRL_TIMEOUT_MS + 1 && m.cmd_count == 2);
    assert(!dev.ctrl_pending && !dev.ctrl_failed); untouched();
    for (unsigned action = 3; action <= 8; action++) {
        if (action == 5) continue;
        reset(); m.sleep_action = action; m.action_at = 1;
        assert(xhci_control_xfer(&dev, &s, target, true) == -1 && !m.cmd_count);
        poisoned();
    }
    reset(); checked_submit(8, true);
    assert(xhci_control_xfer(&dev, &s, target, true) == -1 && !m.cmd_count && !m.sleeps);
    rejected();
}

static void test_hid_and_lifecycle(void) {
    reset(); checked_submit(8, true);
    xhci_arena_t *a = hid.arena; xhci_ep_t *ep = &hid.eps[3];
    ep->open = true; ep->mps = 8; ep->cycle = 1;
    ep->ring = (uint32_t *)(a->virt + ARENA_BUMP_START);
    ep->ring_phys = a->bus + ARENA_BUMP_START;
    ep->data = a->virt + ARENA_BUMP_START + RING_BYTES;
    ep->data_phys = a->bus + ARENA_BUMP_START + RING_BYTES;
    assert(xhci_int_in_poll(&hid, 0x81, target, 8) == 0 && ep->in_flight);
    memset(ep->data, 0x42, 8); transfer(&hid, 3, ep->td_last_phys, CC_SUCCESS, 0);
    unsigned n; assert(poll(NULL, 0, &n) == 0 && ep->done);
    assert(xhci_int_in_poll(&hid, 0x81, target, 8) == 8 && target[7] == 0x42 && ep->in_flight);
    memset(target, 0xa5, sizeof(target));
    m.ms += XHCI_CTRL_TIMEOUT_MS + 1; assert(poll(target, 8, &n) == -1);
    transfer(&hid, 3, ep->td_last_phys, CC_SHORT_PKT, 4);
    assert(poll(target, 8, &n) == -1 && ep->done);
    assert(xhci_int_in_poll(&hid, 0x81, target, 8) == 4 && ep->in_flight);
    assert(!m.cmd_count && !m.sleeps);

    for (unsigned fail = 0; fail < 3; fail++) {
        reset(); checked_submit(8, true); m.ms += XHCI_CTRL_TIMEOUT_MS + 1;
        assert(poll(target, 8, &n) == -1); a = dev.arena;
        if (fail == 1) m.cmd_fail_at = 1;
        if (fail == 2) hc.failed = true;
        uint64_t old_status = dev.eps[1].td_last_phys;
        xhci_device_detach(&dev);
        assert(!dev.used && !dev.ctrl_pending && !dev.ctrl_failed && !hc.slot_dev[1]);
        assert(dcbaa[1] == (fail ? a->bus : 0));
        assert(a->used == (fail != 0));
        xhci_arena_t *next = arena_take(); assert(next && (next == a) == (fail == 0));
        if (fail) {
            memset(a->virt + ARENA_OFF_CTRL_BUF, 0xee, 8);
            for (unsigned i = 0; i < 8; i++) assert(next->virt[ARENA_OFF_CTRL_BUF + i] == 0);
        }
        enqueue(1, 1, old_status, CC_SUCCESS, 0, TRB_EVT_XFER);
        enqueue(1, 1, old_status, CC_STALL, 0, TRB_EVT_XFER);
        xhci_process_events(&hc);
        usb_setup_pkt_t s = setup(8, true);
        assert(xhci_control_submit(&dev, &s, NULL, true) == -1);
    }
}

static void test_int_in_interval(void) {
    /* full/low speed bInterval is in ms; floor and FS round-down rules */
    assert(int_interval(XHCI_SPEED_FULL, 1) == 3);
    assert(int_interval(XHCI_SPEED_FULL, 2) == 4);
    assert(int_interval(XHCI_SPEED_FULL, 3) == 4);
    assert(int_interval(XHCI_SPEED_FULL, 4) == 5);
    assert(int_interval(XHCI_SPEED_FULL, 8) == 6);
    assert(int_interval(XHCI_SPEED_FULL, 10) == 6);
    assert(int_interval(XHCI_SPEED_FULL, 16) == 7);
    assert(int_interval(XHCI_SPEED_LOW, 10) == 6);
    /* high/super speed bInterval is 2^(bInterval-1) microframes; clamp 500us
       and faster to the 1ms floor, honour 1ms and slower */
    assert(int_interval(XHCI_SPEED_HIGH, 1) == 3);
    assert(int_interval(XHCI_SPEED_HIGH, 4) == 3);
    assert(int_interval(XHCI_SPEED_HIGH, 5) == 4);
    assert(int_interval(XHCI_SPEED_HIGH, 7) == 6);
    assert(int_interval(XHCI_SPEED_HIGH, 16) == 15);
    assert(int_interval(XHCI_SPEED_SUPER, 4) == 3);
    assert(int_interval(XHCI_SPEED_SUPER, 16) == 15);
}

int main(void) {
    test_success(); test_validation(); test_short_and_wrap(); test_failures();
    test_sync(); test_hid_and_lifecycle(); test_int_in_interval();
    printf("PASS: %u fixtures; original submit/poll/sync, rings/events/commands/recovery, "
           "DMA ownership, poison/late events, HID interval/lifecycle and arena quarantine "
           "(host mocks only)\n", cases);
    return 0;
}
'''.replace("@CONSTANTS@", CONSTANTS).replace("@FUNCTIONS@", FUNCTIONS)


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    shared = [BSP / "include", REPO / "system/gui/libs/usb/include",
              REPO / "system/gui/libs/hid/include"]
    real_headers = shared + [BOARD / "include",
                             REPO / "system/basic/libc/libewoksys/include",
                             REPO / "system/basic/libc/libewoksys/ewoksys/include",
                             REPO / "kernel/kernel/include",
                             REPO / "kernel/platform/x86/arch/common/include",
                             REPO / "kernel/lib/include"]
    with tempfile.TemporaryDirectory(prefix="strix-xhci-control-host-") as directory:
        root = Path(directory)
        (root / "ewoksys").mkdir()
        (root / "ewoksys/ewokdef.h").write_text("#include <stdint.h>\ntypedef uintptr_t ewokos_addr_t;\n")
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            command = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                               "-ffreestanding", "-nostdinc", "-mno-red-zone",
                               "-Wall", "-Wextra", "-Werror", "-isystem", str(resource / "include")]
            for include in real_headers:
                command += ["-I", str(include)]
            subprocess.run(command + ["-c", str(SOURCE_PATH), "-o", str(root / ("xhci" + opt + ".o"))],
                           check=True, timeout=60)
            print("PASS: full production xhci.c, x86_64 freestanding, real source-tree headers " + opt,
                  flush=True)
            binary = root / ("test" + opt)
            command = clang + ["-std=c99", opt, "-g", "-Wall", "-Wextra", "-Werror",
                               "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                               "-fno-sanitize-recover=all", "-I", str(root)]
            for include in shared:
                command += ["-I", str(include)]
            subprocess.run(command + [str(harness), "-o", str(binary)], check=True, timeout=60)
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            subprocess.run([str(binary)], env=env, check=True, timeout=60)
    print("Conclusion: host checks passed; no actual xHCI/QEMU/board regression or hardware success claim.")


if __name__ == "__main__":
    run()
