/*
 * Apple M4 (T8132, Mac mini / MacBook Pro J604) BCM4388 PCIe Bluetooth HCI transport (0000:01:00.1).
 *
 * Ports the Linux hci_bcm4377 boot/RTI/ring protocol to EwokOS user space:
 * BAR mapping + FLR, DART shared with Wi-Fi, firmware boot, RTI context,
 * control/transfer/completion rings, HCI command/ACL rings, calibration and
 * PTB setup. The shared btd daemon supplies the HCI/L2CAP/HID stack.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <apple_m4_platform.h>
#include <bsp/bsp_pci.h>
#include <bsp/bsp_m4_dart_shared.h>
#include <bt/bsp_bt.h>

#define PCI_VENDOR_BROADCOM 0x14e4u
#define PCI_DEVICE_BCM4388_BT 0x5f72u

#define ECAM_PHYS   0x1cb0000000ULL
#define ECAM_SIZE   0x01000000u
#define ECAM_VA     0x5a000000ULL
#define BAR0_VA     0x5b000000ULL
#define BAR0_SIZE   0x00008000u
#define BAR2_VA     0x5c000000ULL
#define BAR2_SIZE   0x01000000u
#define DART_PHYS   0x490000000ULL
#define DART_VA     0x5d000000ULL
#define DART_SID    1u

#define BAR0_FW_DOORBELL      0x140u
#define BAR0_RTI_CONTROL      0x144u
#define BAR0_SLEEP_CONTROL    0x150u
#define BAR0_SLEEP_UNQUIESCE  0u
#define BAR0_SLEEP_AWAKE      2u
#define BAR0_SLEEP_QUIESCE    3u
#define BAR0_DOORBELL         0x174u
#define BAR0_HOST_WINDOW_LO   0x590u
#define BAR0_HOST_WINDOW_HI   0x594u
#define BAR0_HOST_WINDOW_SIZE 0x598u

#define BAR2_OFF            0x00200000u
#define BAR2_BOOTSTAGE      (BAR2_OFF + 0x200454u)
#define BAR2_FW_LO          (BAR2_OFF + 0x200478u)
#define BAR2_FW_HI          (BAR2_OFF + 0x20047cu)
#define BAR2_FW_SIZE        (BAR2_OFF + 0x200480u)
#define BAR2_CONTEXT_ADDR_LO (BAR2_OFF + 0x20048cu)
#define BAR2_CONTEXT_ADDR_HI (BAR2_OFF + 0x200450u)
#define BAR2_RTI_STATUS     (BAR2_OFF + 0x20045cu)
#define BAR2_RTI_WINDOW_LO  (BAR2_OFF + 0x200494u)
#define BAR2_RTI_WINDOW_HI  (BAR2_OFF + 0x200498u)
#define BAR2_RTI_WINDOW_SIZE (BAR2_OFF + 0x20049cu)

#define BCM4377_DMA_MASK 0xfffffe00ULL
#define N_TRANSFER_RINGS 9
#define N_COMPLETION_RINGS 6
#define RING_N_ENTRIES 128
#define CONTROL_MSG_SIZE 0x34u
#define MAX_EVENT_PAYLOAD_SIZE 0x108u   /* (260 + 2) aligned to 4 */
#define MAX_SCO_PAYLOAD_SIZE   0x104u   /* (255 + 3) aligned to 4 */
#define MAX_ACL_PAYLOAD_SIZE   0x408u   /* HCI_MAX_ACL_SIZE + 2*4 */

#define XFER_CONTROL 0
#define XFER_HCI_H2D 1
#define XFER_HCI_D2H 2
#define XFER_SCO_H2D 3
#define XFER_SCO_D2H 4
#define XFER_ACL_H2D 5
#define XFER_ACL_D2H 6

#define ACK_CONTROL 0
#define ACK_HCI_ACL 1
#define EVENT_HCI_ACL 2
#define ACK_SCO 3
#define EVENT_SCO 4

#define DB_CONTROL 0
#define DB_HCI_H2D 1
#define DB_HCI_D2H 2
#define DB_ACL_H2D 3
#define DB_ACL_D2H 4
#define DB_SCO 6

#define XFER_FLAG_PAYLOAD_MAPPED 0x01u
#define XFER_FLAG_PAYLOAD_IN_FOOTER 0x02u
#define XFER_FLAG_VIRTUAL 0x80u
#define XFER_FLAG_SYNC 0x100u

#define BT_RING_MEM_SIZE (2u * 1024u * 1024u)
#define BT_RX_BUF_SIZE   16384u

typedef struct {
    uint8_t flags;
    uint16_t len;
    uint8_t unk0;
    uint64_t payload;
    uint16_t id;
    uint8_t unk1[2];
} __attribute__((packed)) xfer_entry_t;

typedef struct {
    uint8_t flags;
    uint8_t unk0;
    uint16_t ring_id;
    uint16_t msg_id;
    uint32_t len;
    uint8_t unk1[6];
} __attribute__((packed)) comp_entry_t;

typedef struct {
    uint16_t version;
    uint16_t size;
    uint32_t enabled_caps;
    uint64_t peripheral_info_addr;
    uint64_t completion_ring_heads_addr;
    uint64_t xfer_ring_tails_addr;
    uint64_t completion_ring_tails_addr;
    uint64_t xfer_ring_heads_addr;
    uint16_t n_completion_rings;
    uint16_t n_xfer_rings;
    uint64_t control_completion_ring_addr;
    uint64_t control_xfer_ring_addr;
    uint16_t control_xfer_ring_n_entries;
    uint16_t control_completion_ring_n_entries;
    uint16_t control_xfer_ring_doorbell;
    uint16_t control_completion_ring_doorbell;
    uint16_t control_xfer_ring_msi;
    uint16_t control_completion_ring_msi;
    uint8_t control_xfer_ring_header_size;
    uint8_t control_xfer_ring_footer_size;
    uint8_t control_completion_ring_header_size;
    uint8_t control_completion_ring_footer_size;
    uint16_t unk0;
    uint16_t unk1;
    uint64_t scratch_pad;
    uint32_t scratch_pad_size;
    uint32_t unk3;
} __attribute__((packed)) bt_context_t;

typedef struct {
    uint16_t completion_ring_head[N_COMPLETION_RINGS];
    uint16_t completion_ring_tail[N_COMPLETION_RINGS];
    uint16_t xfer_ring_head[N_TRANSFER_RINGS];
    uint16_t xfer_ring_tail[N_TRANSFER_RINGS];
} __attribute__((packed)) ring_state_t;

typedef struct {
    uint8_t msg_type;
    uint8_t header_size;
    uint8_t footer_size;
    uint8_t unk0;
    uint16_t id;
    uint16_t id_again;
    uint64_t ring_iova;
    uint16_t n_elements;
    uint32_t unk;
    uint8_t unk1[6];
    uint16_t msi;
    uint16_t intmod_delay;
    uint32_t intmod_bytes;
    uint16_t unk2;
    uint32_t unk3;
    uint8_t unk4[10];
} __attribute__((packed)) create_comp_msg_t;

typedef struct {
    uint8_t msg_type;
    uint8_t header_size;
    uint8_t footer_size;
    uint8_t unk0;
    uint16_t ring_id;
    uint16_t ring_id_again;
    uint64_t ring_iova;
    uint8_t unk1[8];
    uint16_t n_elements;
    uint16_t completion_ring_id;
    uint16_t doorbell;
    uint16_t flags;
    uint8_t unk2[20];
} __attribute__((packed)) create_xfer_msg_t;

_Static_assert(sizeof(xfer_entry_t) == 0x10, "xfer entry size");
_Static_assert(sizeof(comp_entry_t) == 0x10, "comp entry size");
_Static_assert(sizeof(bt_context_t) == 0x68, "context size");
_Static_assert(sizeof(ring_state_t) == 60, "ring state size");
_Static_assert(sizeof(create_comp_msg_t) == CONTROL_MSG_SIZE, "cc msg");
_Static_assert(sizeof(create_xfer_msg_t) == CONTROL_MSG_SIZE, "cx msg");

typedef struct {
    uint32_t ring_id;
    uint32_t doorbell;
    uint32_t payload_size;
    uint32_t mapped_payload_size;
    uint32_t completion_ring;
    uint16_t n_entries;
    uint8_t generation;
    bool sync;
    bool virtual;
    bool d2h_buffers_only;
    bool allow_wait;
    bool enabled;
    uint8_t* ring;
    uint64_t ring_dma;
    uint8_t* payloads;
    uint64_t payloads_dma;
    uint8_t msgids[32];
} xfer_ring_t;

typedef struct {
    uint32_t ring_id;
    uint32_t payload_size;
    uint16_t delay;
    uint16_t n_entries;
    bool enabled;
    uint32_t transfer_mask;
    uint8_t* ring;
    uint64_t ring_dma;
} comp_ring_t;

static bsp_pci_t _pci;
static bsp_pci_loc_t _loc;
static volatile uint8_t* _bar0;
static volatile uint8_t* _bar2;
static int _mapped;
static bool _up;

static uint8_t* _ring_mem;
static uint64_t _ring_iova;
static uint64_t _ring_pa;
static uint32_t _ring_off;

static bt_context_t* _ctx;
static uint64_t _ctx_iova;
static uint8_t* _periph;
static uint64_t _periph_iova;
static ring_state_t* _rs;
static uint64_t _rs_iova;

static xfer_ring_t _xfer[N_TRANSFER_RINGS];
static comp_ring_t _comp[N_COMPLETION_RINGS];

static uint8_t _rx_buf[BT_RX_BUF_SIZE];
static uint32_t _rx_head, _rx_tail, _rx_count;
static uint8_t _last_bootstage, _last_rti;
static uint32_t _rx_packets, _tx_packets;

static uint32_t rd32(const volatile void* p) {
    return *(const volatile uint32_t*)p;
}
static void wr32(volatile void* p, uint32_t v) {
    *(volatile uint32_t*)p = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static uint32_t bar0_r32(uint32_t off) { return rd32(_bar0 + off); }
static uint32_t bar2_r32(uint32_t off) { return rd32(_bar2 + off); }
static void bar0_w32(uint32_t off, uint32_t v) { wr32(_bar0 + off, v); }
static void bar2_w32(uint32_t off, uint32_t v) { wr32(_bar2 + off, v); }
static void dsb(void) { __asm__ volatile("dsb sy" ::: "memory"); }

static void doorbell(uint32_t idx, uint16_t val) {
    uint32_t v = ((uint32_t)val << 16) | ((idx & 0xffu) << 8) | (1u << 5);
    bar0_w32(BAR0_DOORBELL, v);
}
static void wake_controller(void) {
    bar0_w32(BAR0_SLEEP_CONTROL, BAR0_SLEEP_AWAKE);
}

static uint8_t* carve(uint32_t off) {
    if (off + 16 > BT_RING_MEM_SIZE)
        return 0;
    return _ring_mem + off;
}
static uint32_t alloc_block(uint32_t sz, uint32_t align) {
    uint32_t off = (_ring_off + align - 1u) & ~(align - 1u);
    if (sz == 0 || off + sz > BT_RING_MEM_SIZE)
        return BT_RING_MEM_SIZE;
    _ring_off = off + sz;
    return off;
}

static void drain_all(void);
static void poll_all(void);

static void rx_clear(void) {
    _rx_head = _rx_tail = _rx_count = 0;
}
static bool rx_push_byte(uint8_t b) {
    if (_rx_count >= BT_RX_BUF_SIZE)
        return false;
    _rx_buf[_rx_head] = b;
    _rx_head = (_rx_head + 1u) % BT_RX_BUF_SIZE;
    _rx_count++;
    return true;
}
static bool rx_push_pkt(uint8_t type, const uint8_t* data, uint32_t len) {
    if (len + 1u > BT_RX_BUF_SIZE - _rx_count)
        return false;
    rx_push_byte(type);
    for (uint32_t i = 0; i < len; i++)
        rx_push_byte(data[i]);
    _rx_packets++;
    return true;
}
static bool rx_pop_byte(uint8_t* out) {
    if (_rx_count == 0)
        return false;
    *out = _rx_buf[_rx_tail];
    _rx_tail = (_rx_tail + 1u) % BT_RX_BUF_SIZE;
    _rx_count--;
    return true;
}

static bool msgid_used(const xfer_ring_t* r, uint32_t id) {
    return (r->msgids[id >> 3] & (1u << (id & 7u))) != 0;
}
static void msgid_set(xfer_ring_t* r, uint32_t id) {
    r->msgids[id >> 3] |= (uint8_t)(1u << (id & 7u));
}
static void msgid_clear(xfer_ring_t* r, uint32_t id) {
    r->msgids[id >> 3] &= (uint8_t)~(1u << (id & 7u));
}
static int msgid_alloc(xfer_ring_t* r) {
    for (uint32_t i = 0; i < r->n_entries; i++) {
        if (!msgid_used(r, i)) {
            msgid_set(r, i);
            return (int)i;
        }
    }
    return -1;
}

static void handle_ack(xfer_ring_t* ring, uint16_t raw) {
    if (!ring)
        return;
    uint8_t gen = (uint8_t)(raw >> 8);
    uint8_t id = (uint8_t)(raw & 0xffu);
    if (gen != ring->generation || id >= ring->n_entries)
        return;
    if (msgid_used(ring, id))
        msgid_clear(ring, id);
}

static void advance_d2h_ring(xfer_ring_t* ring) {
    if (!ring || ring->virtual || ring->d2h_buffers_only) {
        /* virtual/d2h rings still advance their head/credits below */
    }
    uint16_t h = _rs->xfer_ring_head[ring->ring_id];
    h = (uint16_t)((h + 1u) % ring->n_entries);
    _rs->xfer_ring_head[ring->ring_id] = h;
    dsb();
    doorbell(ring->doorbell, h);
}

static int handle_event_entry(uint16_t transfer_ring, uint16_t raw_msgid,
        uint8_t flags, const uint8_t* footer, uint32_t len) {
    xfer_ring_t* ring;
    uint8_t pkt_type;
    const uint8_t* payload = footer;
    uint32_t max_len;

    if (transfer_ring == XFER_HCI_D2H) {
        ring = &_xfer[XFER_HCI_D2H];
        pkt_type = 0x04;
        max_len = MAX_EVENT_PAYLOAD_SIZE;
    } else if (transfer_ring == XFER_ACL_D2H) {
        ring = &_xfer[XFER_ACL_D2H];
        pkt_type = 0x02;
        max_len = MAX_ACL_PAYLOAD_SIZE;
    } else {
        return 0;
    }
    if (!ring->enabled)
        return 0;
    if (len > max_len)
        return 0;
    if (ring->d2h_buffers_only && (flags & XFER_FLAG_PAYLOAD_MAPPED)) {
        uint8_t gen = (uint8_t)(raw_msgid >> 8);
        uint8_t id = (uint8_t)(raw_msgid & 0xffu);
        if (gen != ring->generation || id >= ring->n_entries)
            return 0;
        if (len > ring->mapped_payload_size)
            return 0;
        payload = ring->payloads + (uint32_t)id * ring->mapped_payload_size;
    }
    if (!rx_push_pkt(pkt_type, payload, len))
        return -1;
    advance_d2h_ring(ring);
    return 0;
}

static int poll_comp_ring(comp_ring_t* c) {
    if (!c->enabled || !c->ring)
        return 0;
    uint16_t tail = _rs->completion_ring_tail[c->ring_id];
    uint32_t esz = (uint32_t)sizeof(comp_entry_t) + c->payload_size;
    for (uint32_t guard = 0; guard < 1024; guard++) {
        dsb();
        uint16_t head = _rs->completion_ring_head[c->ring_id];
        if (tail == head)
            break;
        comp_entry_t* e = (comp_entry_t*)(c->ring + (uint32_t)tail * esz);
        uint16_t tr = e->ring_id;
        uint16_t msg = e->msg_id;
        uint32_t len = e->len;
        uint8_t flags = e->flags;
        const uint8_t* footer = (const uint8_t*)e + sizeof(*e);
        if ((c->transfer_mask & (1u << tr)) == 0) {
            /* ignore stray completion */
        } else if (tr == XFER_CONTROL) {
            handle_ack(&_xfer[XFER_CONTROL], msg);
        } else if (tr == XFER_HCI_H2D) {
            handle_ack(&_xfer[XFER_HCI_H2D], msg);
        } else if (tr == XFER_ACL_H2D) {
            handle_ack(&_xfer[XFER_ACL_H2D], msg);
        } else if (tr == XFER_SCO_H2D) {
            handle_ack(&_xfer[XFER_SCO_H2D], msg);
        } else if (tr == XFER_HCI_D2H || tr == XFER_ACL_D2H) {
            int r = handle_event_entry(tr, msg, flags, footer, len);
            if (r < 0)
                return -1;
        } else if (tr == XFER_SCO_D2H) {
            /* SCO is not used by btd; drop */
            advance_d2h_ring(&_xfer[XFER_SCO_D2H]);
        }
        tail = (uint16_t)((tail + 1u) % c->n_entries);
        _rs->completion_ring_tail[c->ring_id] = tail;
        dsb();
    }
    return 0;
}

static void poll_all(void) {
    if (!_rs || !_mapped)
        return;
    for (uint32_t i = 0; i < N_COMPLETION_RINGS; i++)
        (void)poll_comp_ring(&_comp[i]);
}

static int ring_enqueue(xfer_ring_t* ring, const void* data, uint32_t len,
        bool wait) {
    if (!_up && !wait)
        return -1;
    if (ring->virtual || len == 0)
        return -1;
    if (len > ring->payload_size && len > ring->mapped_payload_size)
        return -1;

    int msgid = msgid_alloc(ring);
    if (msgid < 0)
        return -1;
    uint16_t head = _rs->xfer_ring_head[ring->ring_id];
    uint16_t tail = _rs->xfer_ring_tail[ring->ring_id];
    uint16_t new_head = (uint16_t)((head + 1u) % ring->n_entries);
    if (new_head == tail) {
        msgid_clear(ring, (uint32_t)msgid);
        return -1;
    }
    uint16_t raw = (uint16_t)(((uint16_t)ring->generation << 8) |
            (uint16_t)msgid);
    uint32_t esz = (uint32_t)sizeof(xfer_entry_t) + ring->payload_size;
    xfer_entry_t* e = (xfer_entry_t*)(ring->ring + (uint32_t)head * esz);
    memset(e, 0, sizeof(*e));
    e->id = raw;
    e->len = (uint16_t)len;
    uint8_t* payload;
    if (len <= ring->payload_size) {
        e->flags = XFER_FLAG_PAYLOAD_IN_FOOTER;
        payload = (uint8_t*)e + sizeof(*e);
    } else {
        if (len > ring->mapped_payload_size) {
            msgid_clear(ring, (uint32_t)msgid);
            return -1;
        }
        e->flags = XFER_FLAG_PAYLOAD_MAPPED;
        e->payload = ring->payloads_dma +
                (uint64_t)msgid * ring->mapped_payload_size;
        payload = ring->payloads + (uint32_t)msgid * ring->mapped_payload_size;
    }
    memcpy(payload, data, len);
    wake_controller();
    _rs->xfer_ring_head[ring->ring_id] = new_head;
    dsb();
    if (!ring->sync)
        doorbell(ring->doorbell, new_head);

    if (wait) {
        for (uint32_t i = 0; i < 1000; i++) {
            poll_all();
            if (!msgid_used(ring, (uint32_t)msgid))
                return 0;
            usleep(1000);
        }
        msgid_clear(ring, (uint32_t)msgid);
        slog("m4bt: ring %u wait timeout msg=%d\n", ring->ring_id, msgid);
        return -1;
    }
    return 0;
}

static int create_completion_ring(comp_ring_t* c) {
    if (c->enabled)
        return 0;
    memset(c->ring, 0, (uint32_t)c->n_entries *
            ((uint32_t)sizeof(comp_entry_t) + c->payload_size));
    create_comp_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_type = 2;
    msg.id = (uint16_t)c->ring_id;
    msg.id_again = (uint16_t)c->ring_id;
    msg.ring_iova = c->ring_dma;
    msg.n_elements = c->n_entries;
    msg.unk = 0xffffffffu;
    msg.intmod_delay = c->delay;
    msg.intmod_bytes = 0xffffffffu;
    msg.footer_size = (uint8_t)(c->payload_size / 4u);
    if (ring_enqueue(&_xfer[XFER_CONTROL], &msg, sizeof(msg), true) != 0)
        return -1;
    c->enabled = true;
    return 0;
}

static int create_transfer_ring(xfer_ring_t* r) {
    uint16_t flags = 0;
    if (r->virtual)
        flags |= XFER_FLAG_VIRTUAL;
    if (r->sync)
        flags |= XFER_FLAG_SYNC;
    create_xfer_msg_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.msg_type = 1;
    msg.ring_id = (uint16_t)r->ring_id;
    msg.ring_id_again = (uint16_t)r->ring_id;
    msg.ring_iova = r->ring_dma;
    msg.n_elements = r->n_entries;
    msg.completion_ring_id = (uint16_t)r->completion_ring;
    msg.doorbell = (uint16_t)r->doorbell;
    msg.flags = flags;
    msg.footer_size = (uint8_t)(r->payload_size / 4u);

    _rs->xfer_ring_head[r->ring_id] = 0;
    _rs->xfer_ring_tail[r->ring_id] = 0;
    r->generation++;
    dsb();
    if (ring_enqueue(&_xfer[XFER_CONTROL], &msg, sizeof(msg), true) != 0)
        return -1;
    if (r->d2h_buffers_only) {
        for (uint32_t i = 0; i < r->n_entries; i++) {
            xfer_entry_t* e = (xfer_entry_t*)(r->ring +
                    i * sizeof(xfer_entry_t));
            memset(e, 0, sizeof(*e));
            uint16_t raw = (uint16_t)(((uint16_t)r->generation << 8) |
                    (uint16_t)i);
            e->id = raw;
            e->len = (uint16_t)r->mapped_payload_size;
            e->flags = XFER_FLAG_PAYLOAD_MAPPED;
            e->payload = r->payloads_dma +
                    (uint64_t)i * r->mapped_payload_size;
        }
    }
    if (r->virtual || r->d2h_buffers_only) {
        _rs->xfer_ring_head[r->ring_id] = 0x0f;
        dsb();
        doorbell(r->doorbell, 0x0f);
    }
    r->enabled = true;
    return 0;
}

static int alloc_rings(void) {
    memset(_xfer, 0, sizeof(_xfer));
    memset(_comp, 0, sizeof(_comp));
    _ring_off = 0;

    /* completion ring table */
    _comp[ACK_CONTROL].ring_id = ACK_CONTROL;
    _comp[ACK_CONTROL].n_entries = 32;
    _comp[ACK_CONTROL].transfer_mask = 1u << XFER_CONTROL;

    _comp[ACK_HCI_ACL].ring_id = ACK_HCI_ACL;
    _comp[ACK_HCI_ACL].n_entries = 2 * RING_N_ENTRIES;
    _comp[ACK_HCI_ACL].delay = 1000;
    _comp[ACK_HCI_ACL].transfer_mask =
            (1u << XFER_HCI_H2D) | (1u << XFER_ACL_H2D);

    _comp[EVENT_HCI_ACL].ring_id = EVENT_HCI_ACL;
    _comp[EVENT_HCI_ACL].payload_size = MAX_EVENT_PAYLOAD_SIZE;
    _comp[EVENT_HCI_ACL].n_entries = 2 * RING_N_ENTRIES;
    _comp[EVENT_HCI_ACL].delay = 1000;
    _comp[EVENT_HCI_ACL].transfer_mask =
            (1u << XFER_HCI_D2H) | (1u << XFER_ACL_D2H);

    _comp[ACK_SCO].ring_id = ACK_SCO;
    _comp[ACK_SCO].n_entries = RING_N_ENTRIES;
    _comp[ACK_SCO].transfer_mask = 1u << XFER_SCO_H2D;

    _comp[EVENT_SCO].ring_id = EVENT_SCO;
    _comp[EVENT_SCO].payload_size = MAX_SCO_PAYLOAD_SIZE;
    _comp[EVENT_SCO].n_entries = RING_N_ENTRIES;
    _comp[EVENT_SCO].transfer_mask = 1u << XFER_SCO_D2H;

    for (uint32_t i = 0; i < N_COMPLETION_RINGS; i++) {
        comp_ring_t* c = &_comp[i];
        if (c->n_entries == 0)
            continue;
        uint32_t bsz = c->n_entries *
                ((uint32_t)sizeof(comp_entry_t) + c->payload_size);
        uint32_t off = alloc_block(bsz, 64);
        if (off >= BT_RING_MEM_SIZE)
            return -1;
        c->ring = carve(off);
        c->ring_dma = _ring_iova + off;
    }

    /* transfer ring table */
    _xfer[XFER_CONTROL].ring_id = XFER_CONTROL;
    _xfer[XFER_CONTROL].doorbell = DB_CONTROL;
    _xfer[XFER_CONTROL].payload_size = CONTROL_MSG_SIZE;
    _xfer[XFER_CONTROL].completion_ring = ACK_CONTROL;
    _xfer[XFER_CONTROL].allow_wait = true;
    _xfer[XFER_CONTROL].n_entries = RING_N_ENTRIES;

    _xfer[XFER_HCI_H2D].ring_id = XFER_HCI_H2D;
    _xfer[XFER_HCI_H2D].doorbell = DB_HCI_H2D;
    _xfer[XFER_HCI_H2D].payload_size = MAX_EVENT_PAYLOAD_SIZE;
    _xfer[XFER_HCI_H2D].completion_ring = ACK_HCI_ACL;
    _xfer[XFER_HCI_H2D].n_entries = RING_N_ENTRIES;

    _xfer[XFER_HCI_D2H].ring_id = XFER_HCI_D2H;
    _xfer[XFER_HCI_D2H].doorbell = DB_HCI_D2H;
    _xfer[XFER_HCI_D2H].completion_ring = EVENT_HCI_ACL;
    _xfer[XFER_HCI_D2H].virtual = true;
    _xfer[XFER_HCI_D2H].n_entries = RING_N_ENTRIES;

    _xfer[XFER_SCO_H2D].ring_id = XFER_SCO_H2D;
    _xfer[XFER_SCO_H2D].doorbell = DB_SCO;
    _xfer[XFER_SCO_H2D].payload_size = MAX_SCO_PAYLOAD_SIZE;
    _xfer[XFER_SCO_H2D].completion_ring = ACK_SCO;
    _xfer[XFER_SCO_H2D].sync = true;
    _xfer[XFER_SCO_H2D].n_entries = RING_N_ENTRIES;

    _xfer[XFER_SCO_D2H].ring_id = XFER_SCO_D2H;
    _xfer[XFER_SCO_D2H].doorbell = DB_SCO;
    _xfer[XFER_SCO_D2H].completion_ring = EVENT_SCO;
    _xfer[XFER_SCO_D2H].virtual = true;
    _xfer[XFER_SCO_D2H].sync = true;
    _xfer[XFER_SCO_D2H].n_entries = RING_N_ENTRIES;

    _xfer[XFER_ACL_H2D].ring_id = XFER_ACL_H2D;
    _xfer[XFER_ACL_H2D].doorbell = DB_ACL_H2D;
    _xfer[XFER_ACL_H2D].mapped_payload_size = MAX_ACL_PAYLOAD_SIZE;
    _xfer[XFER_ACL_H2D].completion_ring = ACK_HCI_ACL;
    _xfer[XFER_ACL_H2D].n_entries = RING_N_ENTRIES;

    _xfer[XFER_ACL_D2H].ring_id = XFER_ACL_D2H;
    _xfer[XFER_ACL_D2H].doorbell = DB_ACL_D2H;
    _xfer[XFER_ACL_D2H].completion_ring = EVENT_HCI_ACL;
    _xfer[XFER_ACL_D2H].d2h_buffers_only = true;
    _xfer[XFER_ACL_D2H].mapped_payload_size = MAX_ACL_PAYLOAD_SIZE;
    _xfer[XFER_ACL_D2H].n_entries = RING_N_ENTRIES;

    for (uint32_t i = 0; i < N_TRANSFER_RINGS; i++) {
        xfer_ring_t* r = &_xfer[i];
        if (r->virtual || r->n_entries == 0)
            continue;
        uint32_t esz = (uint32_t)sizeof(xfer_entry_t) + r->payload_size;
        uint32_t rsz = r->n_entries * esz;
        uint32_t off = alloc_block(rsz, 64);
        if (off >= BT_RING_MEM_SIZE)
            return -1;
        r->ring = carve(off);
        r->ring_dma = _ring_iova + off;
        if (r->mapped_payload_size) {
            uint32_t psz = r->n_entries * r->mapped_payload_size;
            off = alloc_block(psz, 64);
            if (off >= BT_RING_MEM_SIZE)
                return -1;
            r->payloads = carve(off);
            r->payloads_dma = _ring_iova + off;
        }
    }

    uint32_t off = alloc_block((uint32_t)sizeof(bt_context_t), 64);
    if (off >= BT_RING_MEM_SIZE)
        return -1;
    _ctx = (bt_context_t*)carve(off);
    _ctx_iova = _ring_iova + off;
    off = alloc_block(0x40, 64);
    if (off >= BT_RING_MEM_SIZE)
        return -1;
    _periph = carve(off);
    _periph_iova = _ring_iova + off;
    off = alloc_block((uint32_t)sizeof(ring_state_t), 64);
    if (off >= BT_RING_MEM_SIZE)
        return -1;
    _rs = (ring_state_t*)carve(off);
    _rs_iova = _ring_iova + off;
    memset(_ctx, 0, sizeof(*_ctx));
    memset(_periph, 0, 0x40);
    memset(_rs, 0, sizeof(*_rs));
    slog("m4bt: rings carved %u/%u bytes\n", _ring_off, BT_RING_MEM_SIZE);
    return 0;
}

static void init_context(void) {
    _ctx->version = 1;
    _ctx->size = (uint16_t)sizeof(bt_context_t);
    _ctx->enabled_caps = 2;
    _ctx->peripheral_info_addr = _periph_iova;
    _ctx->completion_ring_heads_addr = _rs_iova +
            offsetof(ring_state_t, completion_ring_head);
    _ctx->completion_ring_tails_addr = _rs_iova +
            offsetof(ring_state_t, completion_ring_tail);
    _ctx->xfer_ring_heads_addr = _rs_iova +
            offsetof(ring_state_t, xfer_ring_head);
    _ctx->xfer_ring_tails_addr = _rs_iova +
            offsetof(ring_state_t, xfer_ring_tail);
    _ctx->n_completion_rings = N_COMPLETION_RINGS;
    _ctx->n_xfer_rings = N_TRANSFER_RINGS;
    _ctx->control_completion_ring_addr = _comp[ACK_CONTROL].ring_dma;
    _ctx->control_completion_ring_n_entries = _comp[ACK_CONTROL].n_entries;
    _ctx->control_completion_ring_doorbell = 0xffff;
    _ctx->control_completion_ring_msi = 0;
    _ctx->control_completion_ring_header_size = 0;
    _ctx->control_completion_ring_footer_size = 0;
    _ctx->control_xfer_ring_addr = _xfer[XFER_CONTROL].ring_dma;
    _ctx->control_xfer_ring_n_entries = _xfer[XFER_CONTROL].n_entries;
    _ctx->control_xfer_ring_doorbell = _xfer[XFER_CONTROL].doorbell;
    _ctx->control_xfer_ring_msi = 0;
    _ctx->control_xfer_ring_header_size = 0;
    _ctx->control_xfer_ring_footer_size =
            (uint8_t)(_xfer[XFER_CONTROL].payload_size / 4u);
    dsb();
}

static uint32_t* load_file(const char* path, uint32_t* out_len) {
    FILE* f = fopen(path, "rb");
    if (!f) {
        slog("m4bt: open failed %s\n", path);
        return 0;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) {
        fclose(f);
        return 0;
    }
    uint8_t* b = (uint8_t*)malloc((size_t)sz + 16);
    if (!b) {
        fclose(f);
        return 0;
    }
    size_t n = fread(b, 1, (size_t)sz, f);
    fclose(f);
    if (n != (size_t)sz) {
        free(b);
        return 0;
    }
    memset(b + sz, 0, 16);
    *out_len = (uint32_t)sz;
    return (uint32_t*)b;
}

static int bt_pci_setup(void) {
    if (bsp_pci_map_ecam(&_pci, ECAM_PHYS, ECAM_VA, ECAM_SIZE) != 0) {
        slog("m4bt: map ecam failed\n");
        return -1;
    }
    int found = -1;
    for (int attempt = 0; attempt < 20 && found != 0; attempt++) {
        for (unsigned bus = 0; bus < 4; bus++) {
            if (bsp_pci_find(&_pci, bus, PCI_VENDOR_BROADCOM,
                    PCI_DEVICE_BCM4388_BT, &_loc) == 0) {
                found = 0;
                break;
            }
        }
        if (found != 0)
            usleep(100000);
    }
    if (found != 0) {
        slog("m4bt: bcm4388 bt function not found\n");
        return -1;
    }
    slog("m4bt: found 14e4:5f72 bus=%u dev=%u fn=%u\n",
            _loc.bus, _loc.dev, _loc.fn);
    /* Keep both BCM4388 functions inside the same 32-bit bridge window:
     * WiFi BAR0 0x82000000, WiFi BAR2 0x80000000, BT BAR0 0x82010000,
     * BT BAR2 0x81000000 (CPU view adds the 0xb_00000000 outbound offset). */
    uint32_t pci_cmd = bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x04);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x04, pci_cmd & ~2u);
    bsp_pci_write32(&_pci, 0, 0, 0, 0x20, 0x82008000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x10, 0x82010004u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x14, 0u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x18, 0x81000004u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x1c, 0u);
    dsb();

    /* Function level reset. */
    uint32_t cap = bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x34) & 0xffu;
    if (cap >= 0x40 && cap < 0x100) {
        uint32_t idw = bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn,
                cap & ~3u);
        uint32_t id = (idw >> ((cap & 3u) * 8u)) & 0xffu;
        if (id == 0x10u) {
            uint32_t dctl = bsp_pci_read32(&_pci, _loc.bus, _loc.dev,
                    _loc.fn, cap + 0x08u);
            bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn,
                    cap + 0x08u, dctl | (1u << 15));
            dsb();
            for (uint32_t i = 0; i < 1000; i++) {
                dctl = bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn,
                        cap + 0x08u);
                if ((dctl & (1u << 15)) == 0)
                    break;
                usleep(1000);
            }
        }
    }
    usleep(100000);
    if (bsp_pci_enable(&_pci, _loc, 1) != 0) {
        slog("m4bt: pci enable failed\n");
        return -1;
    }

    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x80, 0x18002000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x70, 0x18109000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x74, 0x18011000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x78, 0x18106000u);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x84, 0x19000000u);
    uint32_t sub = bsp_pci_read32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x88);
    bsp_pci_write32(&_pci, _loc.bus, _loc.dev, _loc.fn, 0x88, sub | (1u << 16));
    dsb();

    uint64_t bar0 = 0, bar2 = 0;
    if (bsp_pci_bar_addr(&_pci, _loc, 0, &bar0) != 0 ||
            bsp_pci_bar_addr(&_pci, _loc, 2, &bar2) != 0) {
        slog("m4bt: bar decode failed\n");
        return -1;
    }
    uint64_t cpu0 = (bar0 && bar0 < 0x100000000ULL) ? bar0 + 0xb00000000ULL : bar0;
    uint64_t cpu2 = (bar2 && bar2 < 0x100000000ULL) ? bar2 + 0xb00000000ULL : bar2;
    if (syscall3(SYS_MEM_MAP, BAR0_VA, cpu0, BAR0_SIZE) != BAR0_VA ||
            syscall3(SYS_MEM_MAP, BAR2_VA, cpu2, BAR2_SIZE) != BAR2_VA) {
        slog("m4bt: map bars failed bar0=0x%lx bar2=0x%lx\n",
                (unsigned long)cpu0, (unsigned long)cpu2);
        return -1;
    }
    _bar0 = (volatile uint8_t*)(uintptr_t)BAR0_VA;
    _bar2 = (volatile uint8_t*)(uintptr_t)BAR2_VA;
    _mapped = 1;
    slog("m4bt: pci ready bar0=0x%lx bar2=0x%lx cap=0x%x\n",
            (unsigned long)bar0, (unsigned long)bar2, cap);
    return 0;
}

static int alloc_dma_ring_mem(void) {
    ewokos_addr_t va = dma_alloc(BT_RING_MEM_SIZE);
    if (!va) {
        slog("m4bt: dma_alloc rings failed\n");
        return -1;
    }
    _ring_mem = (uint8_t*)(uintptr_t)va;
    _ring_pa = dma_phy_addr(va);
    if (!_ring_pa || (_ring_pa & 0x3fffu)) {
        slog("m4bt: bad ring_pa 0x%lx\n", (unsigned long)_ring_pa);
        return -1;
    }
    memset(_ring_mem, 0, BT_RING_MEM_SIZE);
    if (bsp_m4_dart_shared_alloc_iova(BT_RING_MEM_SIZE, true,
            &_ring_iova) != 0 ||
            bsp_m4_dart_shared_map(_ring_iova, _ring_pa,
                    BT_RING_MEM_SIZE) != 0) {
        slog("m4bt: dart map rings failed iova=0x%lx pa=0x%lx\n",
                (unsigned long)_ring_iova, (unsigned long)_ring_pa);
        return -1;
    }
    return alloc_rings();
}

static int boot_firmware(void) {
    uint32_t bootstage = bar2_r32(BAR2_BOOTSTAGE);
    uint32_t rti = bar2_r32(BAR2_RTI_STATUS);
    slog("m4bt: pre-boot stage=%u rti=%u\n", bootstage, rti);
    if (bootstage != 0 || rti != 0) {
        slog("m4bt: device not in reset state\n");
        return -1;
    }
    uint32_t len = 0;
    uint8_t* fw = (uint8_t*)load_file(
            "/etc/firmware/brcm/brcmbt4388c2-apple,guam-a.bin", &len);
    if (!fw)
        fw = (uint8_t*)load_file(
                "/etc/firmware/brcm/brcmbt4388c2-apple,guam-u.bin", &len);
    if (!fw) {
        slog("m4bt: bt firmware missing\n");
        return -1;
    }
    uint32_t sz = (len + 0x3fffu) & ~0x3fffu;
    ewokos_addr_t va = dma_alloc(sz);
    if (!va) {
        free(fw);
        return -1;
    }
    uint8_t* buf = (uint8_t*)(uintptr_t)va;
    uint64_t pa = dma_phy_addr(va);
    memset(buf, 0, sz);
    memcpy(buf, fw, len);
    free(fw);
    uint64_t iova = 0;
    if (bsp_m4_dart_shared_alloc_iova(sz, true, &iova) != 0 ||
            bsp_m4_dart_shared_map(iova, pa, sz) != 0) {
        slog("m4bt: dart map fw failed\n");
        return -1;
    }
    bar0_w32(BAR0_HOST_WINDOW_LO, 0);
    bar0_w32(BAR0_HOST_WINDOW_HI, 0);
    bar0_w32(BAR0_HOST_WINDOW_SIZE, (uint32_t)BCM4377_DMA_MASK);
    bar2_w32(BAR2_FW_LO, (uint32_t)(iova & 0xffffffffu));
    bar2_w32(BAR2_FW_HI, (uint32_t)(iova >> 32));
    bar2_w32(BAR2_FW_SIZE, len);
    bar0_w32(BAR0_FW_DOORBELL, 0);
    for (uint32_t i = 0; i < 5000; i++) {
        bootstage = bar2_r32(BAR2_BOOTSTAGE);
        if (bootstage == 2)
            break;
        usleep(1000);
    }
    _last_bootstage = (uint8_t)bootstage;
    slog("m4bt: fw boot stage=%u fwlen=%u iova=0x%lx\n",
            bootstage, len, (unsigned long)iova);
    return bootstage == 2 ? 0 : -1;
}

static int setup_rti(void) {
    init_context();
    bar0_w32(BAR0_RTI_CONTROL, 1);
    uint32_t rti = 0;
    for (uint32_t i = 0; i < 1000; i++) {
        rti = bar2_r32(BAR2_RTI_STATUS);
        if (rti == 1)
            break;
        usleep(1000);
    }
    _last_rti = (uint8_t)rti;
    if (rti != 1) {
        slog("m4bt: RTI state1 timeout rti=%u\n", rti);
        return -1;
    }
    bar2_w32(BAR2_RTI_WINDOW_LO, 0);
    bar2_w32(BAR2_RTI_WINDOW_HI, 0);
    bar2_w32(BAR2_RTI_WINDOW_SIZE, (uint32_t)BCM4377_DMA_MASK);
    bar2_w32(BAR2_CONTEXT_ADDR_LO, (uint32_t)(_ctx_iova & 0xffffffffu));
    bar2_w32(BAR2_CONTEXT_ADDR_HI, (uint32_t)(_ctx_iova >> 32));
    bar0_w32(BAR0_RTI_CONTROL, 2);
    for (uint32_t i = 0; i < 1000; i++) {
        rti = bar2_r32(BAR2_RTI_STATUS);
        if (rti == 2)
            break;
        usleep(1000);
    }
    _last_rti = (uint8_t)rti;
    if (rti != 2) {
        slog("m4bt: RTI state2 timeout rti=%u\n", rti);
        return -1;
    }
    _comp[ACK_CONTROL].enabled = true;
    slog("m4bt: RTI ready ctx=0x%lx\n", (unsigned long)_ctx_iova);
    return 0;
}

static int create_all_rings(void) {
    static const uint32_t comps[] = {ACK_HCI_ACL, EVENT_HCI_ACL,
            ACK_SCO, EVENT_SCO};
    for (unsigned i = 0; i < sizeof(comps) / sizeof(comps[0]); i++) {
        if (create_completion_ring(&_comp[comps[i]]) != 0) {
            slog("m4bt: create comp ring %u failed\n", comps[i]);
            return -1;
        }
    }
    static const uint32_t xfers[] = {XFER_HCI_H2D, XFER_HCI_D2H,
            XFER_SCO_H2D, XFER_SCO_D2H, XFER_ACL_H2D, XFER_ACL_D2H};
    for (unsigned i = 0; i < sizeof(xfers) / sizeof(xfers[0]); i++) {
        if (create_transfer_ring(&_xfer[xfers[i]]) != 0) {
            slog("m4bt: create xfer ring %u failed\n", xfers[i]);
            return -1;
        }
    }
    slog("m4bt: rings created\n");
    return 0;
}

int bsp_bt_init(bool recovery) {
    (void)recovery;
    if (_up)
        return 0;
    _mapped = 0;
    _up = false;
    rx_clear();
    if (bt_pci_setup() != 0)
        return -1;
    if (bsp_m4_dart_shared_init(DART_VA, DART_PHYS, DART_SID) != 0)
        return -1;
    if (alloc_dma_ring_mem() != 0)
        return -1;
    if (boot_firmware() != 0)
        return -1;
    if (setup_rti() != 0)
        return -1;
    if (create_all_rings() != 0)
        return -1;
    _up = true;
    slog("m4bt: transport up\n");
    return 0;
}

void bsp_bt_power_off(void) {
    if (_mapped)
        bar0_w32(BAR0_SLEEP_CONTROL, BAR0_SLEEP_QUIESCE);
    _up = false;
    _mapped = 0;
}

int bsp_bt_send(uint8_t pkt_type, const uint8_t* data, size_t len) {
    if (!_up || !data || len == 0)
        return -1;
    poll_all();
    xfer_ring_t* ring;
    if (pkt_type == 0x01)
        ring = &_xfer[XFER_HCI_H2D];
    else if (pkt_type == 0x02)
        ring = &_xfer[XFER_ACL_H2D];
    else
        return -1;
    if (len > 0xffffu)
        return -1;
    if (ring_enqueue(ring, data, (uint32_t)len, false) != 0)
        return -1;
    _tx_packets++;
    return 0;
}

int bsp_bt_recv(uint32_t timeout_ms) {
    if (!_up)
        return -1;
    uint32_t waited = 0;
    for (;;) {
        uint8_t b;
        if (rx_pop_byte(&b))
            return (int)b;
        poll_all();
        if (rx_pop_byte(&b))
            return (int)b;
        if (waited >= timeout_ms)
            return -1;
        usleep(1000);
        waited++;
    }
}

int bsp_bt_wait_readable(uint32_t timeout_ms) {
    if (!_up)
        return -1;
    uint32_t waited = 0;
    for (;;) {
        if (_rx_count > 0)
            return 1;
        poll_all();
        if (_rx_count > 0)
            return 1;
        if (waited >= timeout_ms)
            return 0;
        usleep(1000);
        waited++;
    }
}

int bsp_bt_flush(void) {
    poll_all();
    int n = (int)_rx_count;
    rx_clear();
    return n;
}

void bsp_bt_firmware(const uint8_t** data, uint32_t* len) {
    if (data)
        *data = 0;
    if (len)
        *len = 0;
}

void bsp_bt_diag_str(char* buf, size_t size) {
    if (!buf || size == 0)
        return;
    snprintf(buf, size, "up=%d bs=%u rti=%u rx=%u tx=%u",
            _up ? 1 : 0, _last_bootstage, _last_rti,
            _rx_packets, _tx_packets);
}

/* ---- post-reset controller setup (calibration / PTB / BD_ADDR) ---- */

static void hci_drop_packet(int type) {
    int len = -1;
    if (type == 0x01) { /* HCI command: opcode(2) + plen(1) */
        int a = bsp_bt_recv(10), b = bsp_bt_recv(10);
        if (a < 0 || b < 0)
            return;
        len = bsp_bt_recv(10);
    } else if (type == 0x02) { /* ACL: handle/flags(2) + len(2 LE) */
        int a = bsp_bt_recv(10), b = bsp_bt_recv(10);
        int c = bsp_bt_recv(10), d = bsp_bt_recv(10);
        if (a < 0 || b < 0 || c < 0 || d < 0)
            return;
        len = c | (d << 8);
    } else if (type == 0x03) { /* SCO: handle/flags(2) + len(1) */
        int a = bsp_bt_recv(10), b = bsp_bt_recv(10);
        if (a < 0 || b < 0)
            return;
        len = bsp_bt_recv(10);
    }
    if (len < 0)
        return;
    for (int i = 0; i < len; i++) {
        if (bsp_bt_recv(10) < 0)
            break;
    }
}

static int hci_wait_event(uint8_t* evt, uint8_t* payload, uint8_t* plen,
        uint32_t timeout_ms) {
    uint64_t deadline = kernel_tic_ms(0) + timeout_ms;
    for (;;) {
        if (kernel_tic_ms(0) > deadline)
            break;
        int t = bsp_bt_recv(1);
        if (t < 0) {
            poll_all();
            continue;
        }
        if (t != 0x04) {
            /* Drop unexpected non-event H4 packets during setup. */
            hci_drop_packet(t);
            continue;
        }
        int e = bsp_bt_recv(200);
        int l = bsp_bt_recv(200);
        if (e < 0 || l < 0 || l > 255)
            return -1;
        for (int i = 0; i < l; i++) {
            int c = bsp_bt_recv(200);
            if (c < 0)
                return -1;
            payload[i] = (uint8_t)c;
        }
        *evt = (uint8_t)e;
        *plen = (uint8_t)l;
        return 0;
    }
    return -1;
}

static int hci_sync_command(uint16_t opcode, const uint8_t* params,
        uint8_t param_len, uint8_t* resp, uint32_t resp_cap,
        uint32_t* resp_len, uint32_t timeout_ms) {
    uint8_t cmd[3 + 255];
    if (param_len > 255)
        return -1;
    cmd[0] = (uint8_t)(opcode & 0xffu);
    cmd[1] = (uint8_t)(opcode >> 8);
    cmd[2] = param_len;
    if (param_len)
        memcpy(cmd + 3, params, param_len);
    if (bsp_bt_send(0x01, cmd, (size_t)param_len + 3u) != 0)
        return -1;
    uint8_t evt = 0, payload[256], plen = 0;
    uint64_t deadline = kernel_tic_ms(0) + timeout_ms;
    for (;;) {
        if (kernel_tic_ms(0) > deadline)
            break;
        if (hci_wait_event(&evt, payload, &plen, 10) != 0)
            continue;
        if (evt == 0x0e && plen >= 3) {
            uint16_t ev_op = (uint16_t)payload[1] |
                    ((uint16_t)payload[2] << 8);
            if (ev_op != opcode)
                continue;
            uint8_t status = plen >= 4 ? payload[3] : 0;
            if (resp && plen > 4 && resp_cap) {
                uint32_t n = (uint32_t)plen - 4u;
                if (n > resp_cap)
                    n = resp_cap;
                memcpy(resp, payload + 4, n);
                if (resp_len)
                    *resp_len = n;
            } else if (resp_len) {
                *resp_len = 0;
            }
            return status;
        }
        /* Ignore command status / other events during synchronous setup. */
    }
    return -2;
}

static bool bt_mac_platform(uint8_t mac[6]) {
    sys_info_t si;
    if (sys_get_sys_info(&si) != 0)
        return false;
    const apple_m4_platform_data_t* pd =
        (const apple_m4_platform_data_t*)si.platform_data;
    if (!pd)
        return false;
    memcpy(mac, pd->bt_mac, 6);
    slog("m4bt: platform bt_mac %02x:%02x:%02x:%02x:%02x:%02x\n",
            mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
    if ((mac[5] & 1u) != 0)
        return false;
    uint32_t any = mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5];
    uint32_t all = mac[0] & mac[1] & mac[2] & mac[3] & mac[4] & mac[5];
    return any != 0 && all != 0xffu;
}

static uint32_t bt_be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static bool fdt_name_eq(const uint8_t* s, uint32_t max, const char* want) {
    uint32_t i = 0;
    for (;;) {
        if (i >= max)
            return false;
        uint8_t c = s[i];
        uint8_t w = (uint8_t)want[i];
        if (c != w)
            return false;
        if (c == 0)
            return true;
        i++;
    }
}

static uint8_t* bt_calibration_from_dtb(uint32_t* out_len) {
    *out_len = 0;
    sys_info_t si;
    if (sys_get_sys_info(&si) != 0)
        return NULL;
    const apple_m4_platform_data_t* pd =
        (const apple_m4_platform_data_t*)si.platform_data;
    if (!pd || pd->dtb_addr == 0 || pd->dtb_size < 40)
        return NULL;
    uint64_t base = pd->dtb_addr & ~0x3fffULL;
    uint32_t off = (uint32_t)(pd->dtb_addr & 0x3fffULL);
    uint32_t map = (uint32_t)((pd->dtb_size + off + 0x3fffu) & ~0x3fffu);
    ewokos_addr_t va = syscall3(SYS_MEM_MAP_NOCACHE, 0x5e000000ULL,
            base, map);
    if (va != 0x5e000000ULL)
        return NULL;
    const uint8_t* fdt = (const uint8_t*)(uintptr_t)va + off;
    if (bt_be32(fdt) != 0xd00dfeedu)
        return NULL;
    uint32_t total = bt_be32(fdt + 4);
    if (total < 40 || total > pd->dtb_size)
        return NULL;
    uint32_t off_struct = bt_be32(fdt + 8);
    uint32_t off_strings = bt_be32(fdt + 12);
    uint32_t size_strings = bt_be32(fdt + 32);
    uint32_t size_struct = bt_be32(fdt + 36);
    if (off_struct > total || size_struct > total - off_struct ||
            off_strings > total || size_strings > total - off_strings)
        return NULL;
    const uint8_t* st = fdt + off_struct;
    const uint8_t* str = fdt + off_strings;
    uint32_t pos = 0;
    while (pos + 4 <= size_struct) {
        uint32_t tok = bt_be32(st + pos);
        pos += 4;
        if (tok == 1) {
            while (pos < size_struct && st[pos] != 0)
                pos++;
            if (pos >= size_struct)
                return NULL;
            pos++;
            pos = (pos + 3u) & ~3u;
        } else if (tok == 2 || tok == 4) {
            continue;
        } else if (tok == 3) {
            if (pos + 8 > size_struct)
                return NULL;
            uint32_t plen = bt_be32(st + pos);
            uint32_t nameoff = bt_be32(st + pos + 4);
            pos += 8;
            if (plen > size_struct - pos)
                return NULL;
            const uint8_t* data = st + pos;
            pos = (pos + plen + 3u) & ~3u;
            if (pos > size_struct)
                return NULL;
            if (nameoff >= size_strings)
                continue;
            const uint8_t* nm = str + nameoff;
            uint32_t nrem = size_strings - nameoff;
            if (!fdt_name_eq(nm, nrem, "bluetooth-taurus-calibration-bf") &&
                    !fdt_name_eq(nm, nrem, "brcm,taurus-bf-cal-blob"))
                continue;
            if (plen < 4 || plen > 32768 || data[0] != 'B' ||
                    data[1] != 'L' || data[2] != 'O' || data[3] != 'B')
                continue;
            uint8_t* copy = (uint8_t*)malloc(plen);
            if (!copy)
                return NULL;
            memcpy(copy, data, plen);
            *out_len = plen;
            return copy;
        } else if (tok == 9) {
            break;
        } else {
            break;
        }
    }
    return NULL;
}

static int send_calibration(void) {
    uint32_t len = 0;
    uint8_t* cal = bt_calibration_from_dtb(&len);
    if (cal)
        slog("m4bt: calibration from DTB %u bytes\n", len);
    else
        cal = (uint8_t*)load_file(
                "/etc/firmware/brcm/brcmbt4388c2-btbf-cal.bin", &len);
    if (!cal) {
        slog("m4bt: calibration missing\n");
        return -1;
    }
    const uint32_t chunk = 0xe6;
    uint32_t blocks = (len + chunk - 1u) / chunk;
    slog("m4bt: calibration %u bytes %u chunks\n", len, blocks);
    for (uint32_t i = 0; i < blocks; i++) {
        uint32_t off = i * chunk;
        uint32_t n = len - off;
        if (n > chunk)
            n = chunk;
        uint8_t params[3 + 0xe6];
        memset(params, 0, sizeof(params));
        params[0] = 0x03;
        uint16_t left = (uint16_t)(blocks - i - 1u);
        params[1] = (uint8_t)(left & 0xffu);
        params[2] = (uint8_t)(left >> 8);
        memcpy(params + 3, cal + off, n);
        int st = hci_sync_command(0xfd97, params, (uint8_t)sizeof(params),
                0, 0, 0, 1000);
        if (st != 0) {
            slog("m4bt: cal chunk %u/%u failed st=%d\n", i + 1, blocks, st);
            free(cal);
            return -1;
        }
    }
    free(cal);
    slog("m4bt: calibration done\n");
    return 0;
}

static int send_ptb(void) {
    uint32_t len = 0;
    uint8_t* ptb = (uint8_t*)load_file(
            "/etc/firmware/brcm/brcmbt4388c2-apple,guam-a.ptb", &len);
    if (!ptb)
        ptb = (uint8_t*)load_file(
                "/etc/firmware/brcm/brcmbt4388c2-apple,guam-u.ptb", &len);
    if (!ptb) {
        slog("m4bt: ptb missing\n");
        return 0;
    }
    const uint32_t chunk = 0xcf;
    uint32_t blocks = (len + chunk - 1u) / chunk;
    int last = 0;
    for (uint32_t i = 0; i < blocks; i++) {
        uint32_t off = i * chunk;
        uint32_t n = len - off;
        if (n > chunk)
            n = chunk;
        uint8_t params[2 + 0xcf];
        memset(params, 0, sizeof(params));
        uint16_t left = (uint16_t)(blocks - i - 1u);
        params[0] = (uint8_t)(left & 0xffu);
        params[1] = (uint8_t)(left >> 8);
        memcpy(params + 2, ptb + off, n);
        int st = hci_sync_command(0xfe0d, params, (uint8_t)sizeof(params),
                0, 0, 0, 1000);
        if (st != 0) {
            last = st;
            break;
        }
    }
    free(ptb);
    slog("m4bt: ptb %u bytes %u chunks last=%d\n", len, blocks, last);
    return last == 0 ? 0 : -1;
}

int bsp_bt_hci_setup(void) {
    if (!_up)
        return -1;
    if (send_calibration() != 0)
        return -1;
    if (send_ptb() != 0)
        return -1;

    uint8_t resp[16] = {0};
    uint32_t rlen = 0;
    int st = hci_sync_command(0x1009, 0, 0, resp, sizeof(resp), &rlen, 1000);
    slog("m4bt: read bdaddr st=%d len=%u\n", st, rlen);
    bool invalid = (st != 0 || rlen < 6);
    if (!invalid) {
        invalid = (resp[0] == 0x93 && resp[1] == 0x76 &&
                resp[2] == 0x00 && resp[4] == 0x88 && resp[5] == 0x43);
    }
    if (invalid) {
        uint8_t mac[6] = {0};
        if (bt_mac_platform(mac)) {
            int wst = hci_sync_command(0xfc01, mac, 6, 0, 0, 0, 1000);
            slog("m4bt: write bdaddr %02x:%02x:%02x:%02x:%02x:%02x st=%d\n",
                    mac[5], mac[4], mac[3], mac[2], mac[1], mac[0], wst);
        } else {
            slog("m4bt: invalid bdaddr and no platform bt_mac\n");
        }
    } else {
        slog("m4bt: controller bdaddr %02x:%02x:%02x:%02x:%02x:%02x\n",
                resp[5], resp[4], resp[3], resp[2], resp[1], resp[0]);
    }
    return 0;
}
