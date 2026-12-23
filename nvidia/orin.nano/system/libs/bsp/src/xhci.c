/*
 * Polled xHCI driver for the Tegra234 XUSB host controller (Orin Nano).
 * See xhci.h for the big picture. Everything here follows the xHCI 1.1
 * spec register/TRB layout; bsp_xusb prepares the XUSB host role before
 * entering this controller layer.
 *
 * Concurrency model: single threaded, one in-flight TD per endpoint.
 * TDs are only written while their ring is idle (previous TD completed,
 * doorbell not yet rung), so the deferred-cycle-bit trick from Linux is
 * not needed: the controller never fetches a partially written TD.
 *
 * The sys_dma pool is uncached; UEFI already used this controller for its
 * own USB stack, so controller addresses equal CPU physical addresses.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <bsp/xhci.h>

#define xhci_dmb() __asm__ volatile("dmb sy" ::: "memory")

/* CPU physical -> XUSB bus address (UEFI-inherited stream state). */
#define XHCI_DMA_BUS_OFFSET 0ULL

/* capability registers (offsets from cap base) */
#define XHCI_CAPLENGTH   0x00 /* [7:0] length, [31:16] HCIVERSION */
#define XHCI_HCSPARAMS1  0x04
#define XHCI_HCSPARAMS2  0x08
#define XHCI_HCCPARAMS1  0x10
#define XHCI_DBOFF       0x14
#define XHCI_RTSOFF      0x18

/* operational registers (offsets from op base) */
#define XHCI_USBCMD      0x00
#define XHCI_USBSTS      0x04
#define XHCI_PAGESIZE    0x08
#define XHCI_CRCR        0x18
#define XHCI_DCBAAP      0x30
#define XHCI_CONFIG      0x38
#define XHCI_PORTSC(p)   (0x400 + ((p) - 1) * 0x10) /* p is 1-based */

#define USBCMD_RUN       (1u << 0)
#define USBCMD_HCRST     (1u << 1)

#define USBSTS_HCH       (1u << 0)
#define USBSTS_HSE       (1u << 2)  /* RW1C: host system error (bus fault) */
#define USBSTS_CNR       (1u << 11)
#define USBSTS_HCE       (1u << 12) /* RO: internal controller error */

/* CRCR: command ring control */
#define CRCR_CS          (1u << 1)  /* command stop */
#define CRCR_CA          (1u << 2)  /* command abort */
#define CRCR_CRR         (1u << 3)  /* RO: command ring running */

/* PORTSC bits */
#define PORTSC_CCS       (1u << 0)
#define PORTSC_PED       (1u << 1)  /* RW1C: writing 1 disables the port! */
#define PORTSC_PR        (1u << 4)
#define PORTSC_PP        (1u << 9)
#define PORTSC_SPEED(v)  (((v) >> 10) & 0xfu)
#define PORTSC_CSC       (1u << 17)
#define PORTSC_PEC       (1u << 18)
#define PORTSC_WRC       (1u << 19)
#define PORTSC_OCC       (1u << 20)
#define PORTSC_PRC       (1u << 21)
#define PORTSC_PLC       (1u << 22)
#define PORTSC_CEC       (1u << 23)
#define PORTSC_CHANGE_BITS (PORTSC_CSC | PORTSC_PEC | PORTSC_WRC | \
        PORTSC_OCC | PORTSC_PRC | PORTSC_PLC | PORTSC_CEC)
/* Read-only status plus RWS bits (PLS, PP, indicator, wake enables) that a
 * write must preserve; change bits stay out so a 1 clears them as needed. */
#define PORTSC_RO_MASK   (PORTSC_CCS | (1u << 3) | (0xfu << 10) | (1u << 30))
#define PORTSC_RWS_MASK  ((0xfu << 5) | PORTSC_PP | (3u << 14) | (7u << 25))
#define PORTSC_PRESERVE  (PORTSC_RO_MASK | PORTSC_RWS_MASK)

/* runtime registers: interrupter 0 register set */
#define XHCI_IR0_IMAN    0x20
#define XHCI_IR0_IMAN_IE (1u << 1)
#define XHCI_IR0_IMAN_IP (1u << 0) /* RW1C */
#define XHCI_IR0_ERSTSZ  0x28
#define XHCI_IR0_ERSTBA  0x30
#define XHCI_IR0_ERDP    0x38
#define ERDP_EHB         (1u << 3)
/* microframe index (low 14 bits), for isochronous scheduling */
#define XHCI_MFINDEX     0x400

/* TRB types */
#define TRB_NORMAL       1
#define TRB_SETUP        2
#define TRB_DATA         3
#define TRB_STATUS       4
#define TRB_LINK         6
#define TRB_ISOC         8
#define TRB_ENABLE_SLOT  9
#define TRB_DISABLE_SLOT 10
#define TRB_ADDR_DEV     11
#define TRB_CONFIG_EP    12
#define TRB_EVAL_CTX     13
#define TRB_RESET_EP     14
#define TRB_STOP_EP      15
#define TRB_SET_TR_DEQ   16
#define TRB_EVT_XFER     32
#define TRB_EVT_CMD      33
#define TRB_EVT_PORT     34

#define TRB_TYPE(t)      ((uint32_t)(t) << 10)
#define TRB_GET_TYPE(d3) (((d3) >> 10) & 0x3fu)

/* generic TRB dword3 flags */
#define TRB_TC           (1u << 1)  /* link: toggle cycle */
#define TRB_ISP          (1u << 2)
#define TRB_SIA          (1u << 3)  /* isoc: start isochronous ASAP */
#define TRB_CH           (1u << 4)
#define TRB_IOC          (1u << 5)
#define TRB_IDT          (1u << 6)
#define TRB_BSR          (1u << 9)  /* address device: block set address */
#define TRB_DIR_IN       (1u << 16)
#define TRB_TRT_OUT      (2u << 16) /* setup stage transfer type */
#define TRB_TRT_IN       (3u << 16)

/* completion codes */
#define CC_SUCCESS       1
#define CC_BABBLE        3
#define CC_TX_ERR        4
#define CC_STALL         6
#define CC_SHORT_PKT     13
#define CC_MISSED_SRV    21  /* isoc: service interval missed (no data) */
#define CC_RING_OVERRUN  22  /* isoc IN: device had more data than buffers */
#define CC_RING_UNDERRUN 23  /* isoc OUT: no data ready in time */
#define CC_CMD_RING_STOP 24
#define CC_CMD_ABORTED   25

/* ring geometry: 64 TRBs, last one reserved for the link TRB */
#define RING_TRBS        64
#define RING_BYTES       (RING_TRBS * 16)
#define EVT_TRBS         256
#define EVT_BYTES        (EVT_TRBS * 16)

/* timeouts */
#define XHCI_CMD_TIMEOUT_MS   1000
#define XHCI_CMD_ABORT_TIMEOUT_MS 100
#define XHCI_CTRL_TIMEOUT_MS  1000
#define XHCI_RESET_TIMEOUT_MS 500

/*
 * DMA pool: one big uncached sys_dma allocation carved into
 *  - separate bump regions for per-controller globals (reused after HCRST)
 *  - fixed 16KB per-device arenas (freed on detach)
 *
 * xHCI 1.2 4.11.5.1 requires that a TRB ring segment never cross a 64KB
 * boundary, and 6.1/6.2 that a device/input context never cross a page.
 * dma_alloc() only guarantees PAGE_SIZE alignment (the kernel rounds the
 * *size* up to a page and splits its free list), so the pool base is
 * realigned to 64KB here. With a 64KB-aligned base every block handed out
 * at its own natural (power-of-two) alignment is automatically inside a
 * single 64KB window, which is why the ring allocations below ask for
 * align == size rather than 64.
 */
#define XHCI_DMA_POOL_SIZE  (4 * 1024 * 1024)
#define XHCI_RING_BOUNDARY  0x10000u
#define XHCI_ARENA_SIZE     0x8000
#define XHCI_ARENA_COUNT    16
#define XHCI_HC_DMA_SIZE    0x20000u

#if XHCI_MAX_CONTROLLERS * XHCI_HC_DMA_SIZE > XHCI_DMA_POOL_SIZE - XHCI_ARENA_COUNT * XHCI_ARENA_SIZE
#error "xHCI controller DMA regions overlap the device arenas"
#endif

/*
 * Video (isochronous) DMA region: one 1MB block past the device arenas,
 * claimed by a single device at a time (one camera). Holds the isoc
 * transfer ring plus ISOC_TDS packet buffers; far larger than an arena
 * because video packets are up to 3KB each and dozens stay in flight.
 */
#define XHCI_VIDEO_OFF      (XHCI_ARENA_COUNT * XHCI_ARENA_SIZE)
#define XHCI_VIDEO_SIZE     0x100000u
#if XHCI_VIDEO_OFF + XHCI_VIDEO_SIZE > XHCI_DMA_POOL_SIZE
#error "xHCI video DMA region exceeds the pool"
#endif

/* Bulk bounce pool: one 64KB, 64KB-aligned slot per open bulk endpoint so a
 * 64KB MSC data phase is a single TRB (a TRB must not cross a 64KB boundary).
 * It sits in the unused gap between the video region and the device arenas. */
#define XHCI_BULK_POOL_OFF   0x180000u
#define XHCI_BULK_BUF_SIZE   (64u * 1024u)
#define XHCI_BULK_POOL_SLOTS 8u
#define XHCI_BULK_POOL_SIZE  (XHCI_BULK_POOL_SLOTS * XHCI_BULK_BUF_SIZE)
#if XHCI_BULK_POOL_OFF + XHCI_BULK_POOL_SIZE > XHCI_DMA_POOL_SIZE - XHCI_ARENA_COUNT * XHCI_ARENA_SIZE
#error "xHCI bulk DMA pool overlaps the device arenas"
#endif

/* fixed offsets inside a device arena */
#define ARENA_OFF_DEVCTX    0x0000 /* <= 2048 (csz 64 * 32 entries) */
#define ARENA_OFF_INCTX     0x1000 /* <= 2112 (csz 64 * 33 entries) */
#define ARENA_OFF_EP0_RING  0x2000 /* 1024 */
#define ARENA_OFF_CTRL_BUF  0x2400 /* 1024: control data stage bounce */
#define ARENA_BUMP_START    0x2800 /* interrupt EP rings + buffers */
#define XHCI_CTRL_BUF_SIZE  1024

typedef struct {
    bool used;
    xhci_hc_t* owner;
    uint8_t* virt;
    uint64_t bus;
    uint32_t bump;
} xhci_arena_t;

static struct {
    uint8_t* virt;
    uint64_t bus;
} _pool;

static xhci_arena_t _arenas[XHCI_ARENA_COUNT];
static bool _bulk_slot_used[XHCI_BULK_POOL_SLOTS];
static uint32_t _hc_dma_used[XHCI_MAX_CONTROLLERS];

static inline uint64_t now_ms(void) {
    return kernel_tic_ms(0);
}

static inline void w64(ewokos_addr_t addr, uint64_t val) {
    put32(addr, (uint32_t)val);
    put32(addr + 4, (uint32_t)(val >> 32));
}

static inline uint64_t r64(ewokos_addr_t addr) {
    uint32_t lo = get32(addr);
    uint32_t hi = get32(addr + 4);
    return (uint64_t)lo | ((uint64_t)hi << 32);
}

static uint32_t xhci_pick_page_size(ewokos_addr_t op_base) {
    sys_info_t sysinfo;
    uint32_t page_bits = get32(op_base + XHCI_PAGESIZE);
    uint32_t preferred = 4096;

    if(sys_get_sys_info(&sysinfo) == 0 &&
            sysinfo.page_size >= 4096 &&
            (sysinfo.page_size & (sysinfo.page_size - 1u)) == 0) {
        preferred = sysinfo.page_size;
    }

    if((page_bits & (preferred >> 12)) != 0)
        return preferred;

    for(uint32_t shift = 12; shift < 32; shift++) {
        if((page_bits & (1u << (shift - 12))) != 0)
            return 1u << shift;
    }

    return 4096;
}

int xhci_dma_init(void) {
    /* over-allocate one boundary so the pool can start on a 64KB line */
    ewokos_addr_t raw = dma_alloc(XHCI_DMA_POOL_SIZE + XHCI_RING_BOUNDARY);
    if (raw == 0) {
        slog("xhci: dma pool alloc failed (%u bytes)\n",
                XHCI_DMA_POOL_SIZE + XHCI_RING_BOUNDARY);
        return -1;
    }
    ewokos_addr_t phy = dma_phy_addr(raw);
    if (phy == 0) {
        slog("xhci: dma pool phy addr failed\n");
        return -1;
    }
    /* the DMA window is mapped linearly, so the same pad aligns both views;
       the bus offset is 64KB-aligned and does not disturb it */
    uint32_t pad = (uint32_t)((XHCI_RING_BOUNDARY - (phy & (XHCI_RING_BOUNDARY - 1u)))
            & (XHCI_RING_BOUNDARY - 1u));
    _pool.virt = (uint8_t*)(raw + pad);
    _pool.bus = (uint64_t)(phy + pad) + XHCI_DMA_BUS_OFFSET;
    memset(_pool.virt, 0, XHCI_DMA_POOL_SIZE);
    memset(_arenas, 0, sizeof(_arenas));
    memset(_bulk_slot_used, 0, sizeof(_bulk_slot_used));
    memset(_hc_dma_used, 0, sizeof(_hc_dma_used));
    slog("xhci: dma pool bus=%llx size=%u\n",
            (unsigned long long)_pool.bus, XHCI_DMA_POOL_SIZE);
    return 0;
}

/* Only this controller has stopped DMA after its HCRST. Leave every other
 * controller's command/event rings, scratchpads and device arenas intact. */
static void xhci_dma_reset(xhci_hc_t* hc) {
    _hc_dma_used[hc->id] = 0;
    memset(_pool.virt + (uint32_t)hc->id * XHCI_HC_DMA_SIZE, 0,
            XHCI_HC_DMA_SIZE);
    for (int i = 0; i < XHCI_ARENA_COUNT; ++i) {
        if (_arenas[i].owner == hc) {
            _arenas[i].used = false;
            _arenas[i].owner = NULL;
        }
    }
    memset(_bulk_slot_used, 0, sizeof(_bulk_slot_used));
}

static void* xhci_dma_alloc(xhci_hc_t* hc, uint32_t size, uint32_t align,
        uint64_t* bus) {
    uint32_t off = (_hc_dma_used[hc->id] + align - 1u) & ~(align - 1u);
    if (off + size > XHCI_HC_DMA_SIZE) {
        slog("xhci%d: dma region exhausted (%u + %u > %u)\n", hc->id,
                off, size, XHCI_HC_DMA_SIZE);
        return NULL;
    }
    _hc_dma_used[hc->id] = off + size;
    off += (uint32_t)hc->id * XHCI_HC_DMA_SIZE;
    if (bus != NULL) {
        *bus = _pool.bus + off;
    }
    return _pool.virt + off;
}

static xhci_arena_t* arena_take(xhci_hc_t* hc) {
    uint32_t strip = XHCI_DMA_POOL_SIZE - XHCI_ARENA_COUNT * XHCI_ARENA_SIZE;
    for (int i = 0; i < XHCI_ARENA_COUNT; ++i) {
        if (_arenas[i].used) {
            continue;
        }
        uint32_t off = strip + (uint32_t)i * XHCI_ARENA_SIZE;
        _arenas[i].used = true;
        _arenas[i].owner = hc;
        _arenas[i].virt = _pool.virt + off;
        _arenas[i].bus = _pool.bus + off;
        _arenas[i].bump = ARENA_BUMP_START;
        memset(_arenas[i].virt, 0, XHCI_ARENA_SIZE);
        return &_arenas[i];
    }
    return NULL;
}

static void arena_free(xhci_arena_t* a) {
    if (a != NULL) {
        a->used = false;
    }
}

/* bump-allocate inside a device arena (freed all at once on detach) */
static void* arena_alloc(xhci_arena_t* a, uint32_t size, uint32_t align,
        uint64_t* bus) {
    uint32_t off = (a->bump + align - 1u) & ~(align - 1u);
    if (off + size > XHCI_ARENA_SIZE) {
        return NULL;
    }
    a->bump = off + size;
    if (bus != NULL) {
        *bus = a->bus + off;
    }
    return a->virt + off;
}

static void* bulk_buf_alloc(uint64_t* bus) {
    for (uint32_t i = 0; i < XHCI_BULK_POOL_SLOTS; ++i) {
        if (_bulk_slot_used[i])
            continue;
        _bulk_slot_used[i] = true;
        uint32_t off = XHCI_BULK_POOL_OFF + i * XHCI_BULK_BUF_SIZE;
        if (bus != NULL)
            *bus = _pool.bus + off;
        return _pool.virt + off;
    }
    return NULL;
}

static void bulk_buf_free(const void* p) {
    uintptr_t base, addr;
    if (p == NULL)
        return;
    base = (uintptr_t)_pool.virt;
    addr = (uintptr_t)p;
    if (addr < base + XHCI_BULK_POOL_OFF)
        return;
    uint32_t rel = (uint32_t)(addr - base - XHCI_BULK_POOL_OFF);
    if (rel % XHCI_BULK_BUF_SIZE != 0)
        return;
    uint32_t slot = rel / XHCI_BULK_BUF_SIZE;
    if (slot < XHCI_BULK_POOL_SLOTS)
        _bulk_slot_used[slot] = false;
}

/*
 * Video DMA region: single global claim (one isochronous camera at a
 * time). The region is zeroed on claim; freed on detach/close.
 */
static struct {
    bool used;
    xhci_dev_t* owner;
    uint8_t* virt;
    uint64_t bus;
    uint32_t bump;
} _video;

static void* video_take(xhci_dev_t* dev) {
    if (_video.used) {
        return NULL;
    }
    _video.used = true;
    _video.owner = dev;
    _video.virt = _pool.virt + XHCI_VIDEO_OFF;
    _video.bus = _pool.bus + XHCI_VIDEO_OFF;
    _video.bump = 0;
    memset(_video.virt, 0, XHCI_VIDEO_SIZE);
    dev->video = &_video;
    return _video.virt;
}

static void video_free(xhci_dev_t* dev) {
    if (dev->video == &_video) {
        _video.used = false;
        _video.owner = NULL;
        dev->video = NULL;
    }
}

static void* video_alloc(uint32_t size, uint32_t align, uint64_t* bus) {
    uint32_t off = (_video.bump + align - 1u) & ~(align - 1u);
    if (off + size > XHCI_VIDEO_SIZE) {
        return NULL;
    }
    _video.bump = off + size;
    if (bus != NULL) {
        *bus = _video.bus + off;
    }
    return _video.virt + off;
}

/*
 * Rings. The producer writes dwords 0-2 first and flips the cycle bit in
 * dword3 last; the link TRB in the final slot is (re)written on wrap with
 * the current cycle so the controller follows it back to the top.
 */
static uint64_t ring_push(uint32_t* ring, uint64_t bus, uint32_t* enq,
        uint32_t* cycle, uint32_t ring_trbs, bool chain_link,
        uint32_t d0, uint32_t d1, uint32_t d2, uint32_t d3) {
    uint32_t i = *enq;
    uint64_t trb_bus = bus + (uint64_t)i * 16u;

    ring[i * 4 + 0] = d0;
    ring[i * 4 + 1] = d1;
    ring[i * 4 + 2] = d2;
    xhci_dmb();
    ring[i * 4 + 3] = d3 | *cycle;

    (*enq)++;
    if (*enq == ring_trbs - 1) {
        uint32_t* l = &ring[(ring_trbs - 1) * 4];
        l[0] = (uint32_t)bus;
        l[1] = (uint32_t)(bus >> 32);
        l[2] = 0;
        xhci_dmb();
        l[3] = TRB_TYPE(TRB_LINK) | TRB_TC |
                (chain_link ? TRB_CH : 0) | *cycle;
        *enq = 0;
        *cycle ^= 1u;
    }
    return trb_bus;
}

static void ring_doorbell(xhci_hc_t* hc, uint32_t slot, uint32_t val) {
    xhci_dmb();
    put32(hc->db + slot * 4u, val);
}

/* ---------------- isochronous IN (video) ---------------- */

/*
 * Isochronous endpoints keep many TDs in flight (one per service
 * interval) so the controller never runs dry between usbhostd loop
 * passes. Each TD is a single ISOC TRB with its own packet buffer;
 * completions are matched by TRB address back to the ring slot.
 */
#define ISOC_RING_TRBS   128
#define ISOC_TDS         64
#define ISOC_MAX_MPS     3072u  /* HS high-bandwidth: 3 x 1024 */

typedef struct xhci_isoc {
    uint32_t mps;         /* max bytes per service interval (ESIT payload) */
    uint32_t interval_us; /* service interval in microseconds */
    uint32_t interval_exp;/* xHCI interval field (FS/LS: 125us * 2^exp) */
    uint32_t deq;         /* next ring slot to consume */
    uint32_t in_flight;
    uint32_t next_frame;  /* next frame id to schedule */
    bool     started;
    struct {
        uint64_t trb_phys;
        uint64_t buf_phys;
        uint8_t* buf;
        uint32_t len;
        bool     done;
        uint8_t  code;
    } td[ISOC_RING_TRBS];
} xhci_isoc_t;

static uint32_t isoc_mfindex(xhci_hc_t* hc) {
    return get32(hc->rt + XHCI_MFINDEX) & 0x3fffu;
}

static void handle_isoc_event(xhci_ep_t* ep, uint32_t d0, uint32_t d1,
        uint32_t d2) {
    xhci_isoc_t* s = ep->isoc;
    uint64_t trb = (uint64_t)d0 | ((uint64_t)d1 << 32);
    uint8_t code = (uint8_t)(d2 >> 24);
    uint32_t residue = d2 & 0xffffffu;

    if (trb < ep->ring_phys ||
            trb >= ep->ring_phys + (uint64_t)ISOC_RING_TRBS * 16u) {
        return;
    }
    uint32_t idx = (uint32_t)((trb - ep->ring_phys) / 16u);
    if (idx >= ISOC_RING_TRBS || s->td[idx].trb_phys != trb) {
        return; /* stale event from a previous ring generation */
    }
    s->td[idx].done = true;
    s->td[idx].code = code;
    if (code == CC_SUCCESS || code == CC_SHORT_PKT) {
        uint32_t n = s->mps > residue ? s->mps - residue : 0;
        s->td[idx].len = n;
    }
    else {
        /* missed service / ring overrun / transaction errors: no usable
           data this interval; the stream keeps going */
        s->td[idx].len = 0;
    }
    if (s->in_flight > 0) {
        s->in_flight--;
    }
}

/* ---------------- event handling ---------------- */

static void handle_xfer_event(xhci_hc_t* hc, uint32_t d0, uint32_t d1,
        uint32_t d2, uint32_t d3) {
    uint32_t slot = d3 >> 24;
    uint32_t dci = (d3 >> 16) & 0x1fu;
    uint8_t code = (uint8_t)(d2 >> 24);
    uint32_t residue = d2 & 0xffffffu;
    uint64_t trb = (uint64_t)d0 | ((uint64_t)d1 << 32);

    if (slot > XHCI_MAX_SLOTS || dci >= XHCI_MAX_EPS) {
        return;
    }
    xhci_dev_t* dev = hc->slot_dev[slot];
    if (dev == NULL || !dev->eps[dci].open) {
        return;
    }
    xhci_ep_t* ep = &dev->eps[dci];

    if (ep->isoc != NULL) {
        handle_isoc_event(ep, d0, d1, d2);
        return;
    }

    if (trb != ep->td_last_phys) {
        /* mid-TD event: a short data stage inside a control TD */
        if (code == CC_SHORT_PKT) {
            ep->short_left = residue;
        }
        else if (code != CC_SUCCESS) {
            /* error mid-TD halts the EP; no more events will come */
            ep->done = true;
            ep->in_flight = false;
            ep->comp_code = code;
            ep->xfer_len = 0;
            ep->short_left = 0;
        }
        return;
    }

    ep->done = true;
    ep->in_flight = false;
    ep->comp_code = code;
    if (code == CC_SHORT_PKT) {
        ep->xfer_len = ep->buf_len - residue;
    }
    else if (code == CC_SUCCESS) {
        ep->xfer_len = ep->buf_len - ep->short_left;
    }
    else {
        ep->xfer_len = 0;
    }
    ep->short_left = 0;
}

/*
 * HSE (a bus fault while the controller was mastering DMA) and HCE (an
 * internal controller error) both stop the controller dead: xHCI 1.2 4.10.2.6
 * and 5.4.2 say the only way out is a full HCRST + re-init. Re-init is not
 * performed from the event loop; the BSP owns reinitialization of the USB
 * policy and controller state. Latch the failure and stop poking the hardware.
 * Without this check every
 * later command sits out its full timeout and the event ring reads back
 * garbage that would be mistaken for real completions.
 */
static bool hc_check_fatal(xhci_hc_t* hc) {
    uint32_t sts;

    if (hc->failed) {
        return true;
    }
    sts = get32(hc->op + XHCI_USBSTS);
    if ((sts & (USBSTS_HSE | USBSTS_HCE)) == 0) {
        return false;
    }
    if ((sts & USBSTS_HSE) != 0) {
        put32(hc->op + XHCI_USBSTS, USBSTS_HSE); /* RW1C, ack it once */
    }
    slog("xhci%d: fatal controller error usbsts=%08x, disabling\n",
            hc->id, sts);
    hc->failed = true;
    hc->present = false;
    return true;
}

void xhci_process_events(xhci_hc_t* hc) {
    int handled = 0;

    if (hc->failed) {
        return;
    }
    /*
     * Fast path: peek the event ring's cycle bit (a plain uncached-RAM
     * read) and leave when nothing new is posted. The USBSTS read inside
     * hc_check_fatal() is a PCIe non-posted MMIO round trip, and this
     * function runs several times per usbhostd loop, so the fatal check
     * only happens when an event is actually visible. A dead controller
     * posting no events is caught by the explicit hc_check_fatal() calls
     * in the xhci_cmd()/ep_wait() timeout loops instead.
     */
    if ((hc->evt[hc->evt_deq * 4 + 3] & 1u) != hc->evt_cycle) {
        return;
    }
    if (hc_check_fatal(hc)) {
        return;
    }

    while (handled < EVT_TRBS) {
        uint32_t* e = &hc->evt[hc->evt_deq * 4];
        uint32_t d3 = e[3];
        if ((d3 & 1u) != hc->evt_cycle) {
            break;
        }
        xhci_dmb();
        uint32_t d0 = e[0];
        uint32_t d1 = e[1];
        uint32_t d2 = e[2];
        uint32_t type = TRB_GET_TYPE(d3);

        if (type == TRB_EVT_CMD) {
            uint64_t trb = (uint64_t)d0 | ((uint64_t)d1 << 32);
            if (trb == hc->cmd_trb_phys) {
                hc->cmd_done = true;
                hc->cmd_code = (uint8_t)(d2 >> 24);
                hc->cmd_slot = (uint8_t)(d3 >> 24);
            }
        }
        else if (type == TRB_EVT_XFER) {
            handle_xfer_event(hc, d0, d1, d2, d3);
        }
        else if (type == TRB_EVT_PORT) {
            uint32_t port = d0 >> 24;
            if (port >= 1 && port <= hc->num_ports) {
                hc->port_change |= 1u << (port - 1);
            }
        }
        /* other event types (MFINDEX wrap etc.) are ignored */

        hc->evt_deq++;
        if (hc->evt_deq == EVT_TRBS) {
            hc->evt_deq = 0;
            hc->evt_cycle ^= 1u;
        }
        handled++;
    }

    if (handled > 0) {
        w64(hc->rt + XHCI_IR0_ERDP,
                (hc->evt_phys + (uint64_t)hc->evt_deq * 16u) | ERDP_EHB);
        /* A level-like xHCI interrupter stays asserted until IP is cleared.
         * Preserve IE while acknowledging the batch just drained. */
        put32(hc->rt + XHCI_IR0_IMAN, XHCI_IR0_IMAN_IE | XHCI_IR0_IMAN_IP);
    }
}

void xhci_irq_enable(xhci_hc_t* hc) {
    if (hc == NULL || !hc->present || hc->failed) {
        return;
    }
    /* The platform registers the GIC handler before calling this function.
     * Clear a stale pending edge and then enable only interrupter 0. */
    put32(hc->rt + XHCI_IR0_IMAN, XHCI_IR0_IMAN_IE | XHCI_IR0_IMAN_IP);
    xhci_dmb();
}

/* ---------------- commands ---------------- */

/*
 * A timed-out command is still queued on the controller's command ring, so
 * simply returning would leave the ring and our enqueue pointer out of step
 * and every later command would be matched against a stale TRB address.
 * xHCI 1.2 4.6.1.2: write CRCR.CA, wait for CRR to drop, then restart the
 * ring from a known-good state.
 */
static void cmd_abort(xhci_hc_t* hc) {
    uint64_t deadline;
    uint64_t crcr;

    /* Preserve the command-ring pointer in both dwords. CA may stop the ring
       between the low and high MMIO writes; writing a zero upper dword then
       corrupts CRCR on controllers with a 64-bit DMA address. */
    crcr = r64(hc->op + XHCI_CRCR);
    w64(hc->op + XHCI_CRCR, crcr | CRCR_CA);
    deadline = now_ms() + XHCI_CMD_ABORT_TIMEOUT_MS;
    while ((get32(hc->op + XHCI_CRCR) & CRCR_CRR) != 0) {
        if (now_ms() > deadline) {
            slog("xhci%d: command abort timeout, controller wedged\n", hc->id);
            hc->failed = true;
            hc->present = false;
            return;
        }
        xhci_process_events(hc);
        usleep(100);
    }
    /* drain the Command Ring Stopped/Aborted events the abort generated */
    xhci_process_events(hc);
    memset(hc->cmd, 0, RING_BYTES);
    hc->cmd_enq = 0;
    hc->cmd_cycle = 1;
    hc->cmd_done = false;
    hc->cmd_trb_phys = 0;
    w64(hc->op + XHCI_CRCR, hc->cmd_phys | 1u); /* RCS = 1 */
}

/* submit one command TRB and poll for its completion event */
static int xhci_cmd(xhci_hc_t* hc, uint32_t d0, uint32_t d1, uint32_t d2,
        uint32_t d3, uint8_t* slot_out) {
    if (hc->failed) {
        return -1;
    }
    hc->cmd_done = false;
    hc->cmd_trb_phys = ring_push(hc->cmd, hc->cmd_phys,
            &hc->cmd_enq, &hc->cmd_cycle, RING_TRBS, false, d0, d1, d2, d3);
    ring_doorbell(hc, 0, 0);

    uint64_t deadline = now_ms() + XHCI_CMD_TIMEOUT_MS;
    while (!hc->cmd_done) {
        xhci_process_events(hc);
        if (hc->cmd_done) {
            break;
        }
        /* xhci_process_events() only reads USBSTS when an event is
           visible; a fatal error that posts none must be caught here */
        if (hc_check_fatal(hc)) {
            return -1;
        }
        if (now_ms() > deadline) {
            slog("xhci%d: cmd type=%u timeout\n", hc->id, TRB_GET_TYPE(d3));
            cmd_abort(hc);
            return -1;
        }
        usleep(100);
    }
    if (slot_out != NULL) {
        *slot_out = hc->cmd_slot;
    }
    return hc->cmd_code;
}

/* ---------------- controller init ---------------- */

/* Log xHCI Supported Protocol capabilities so the USB3/USB2 root-port split
 * is visible in the board log (Tegra234: USB3 ports 1..4, USB2 ports 5..8). */
static void xhci_log_protocols(xhci_hc_t* hc, uint32_t hcc) {
    uint32_t off = ((hcc >> 16) & 0xffffu) << 2;
    for (int guard = 0; guard < 50 && off >= 0x40 && off < 0x10000; guard++) {
        uint32_t d0 = get32(hc->base + off);
        if (d0 == 0xffffffffu)
            break;
        uint8_t id = (uint8_t)(d0 & 0xffu);
        uint8_t next = (uint8_t)((d0 >> 8) & 0xffu);
        if (id == 2) {
            uint32_t d2 = get32(hc->base + off + 8);
            uint32_t first = d2 & 0xffu;
            uint32_t count = (d2 >> 8) & 0xffu;
            slog("xhci%d: proto USB%x.%02x ports %u..%u\n", hc->id,
                    (d0 >> 24) & 0xffu, (d0 >> 16) & 0xffu,
                    first, count ? first + count - 1u : first);
        }
        if (next == 0)
            break;
        off += (uint32_t)next << 2;
    }
}

int xhci_init(xhci_hc_t* hc, int id, ewokos_addr_t cap_base) {
    if (id < 0 || id >= XHCI_MAX_CONTROLLERS)
        return -1;
    memset(hc, 0, sizeof(*hc));
    hc->id = id;
    hc->base = cap_base;

    uint32_t cap = get32(cap_base);
    uint16_t version = (uint16_t)(cap >> 16);
    if (version < 0x0090 || version == 0xffff) {
        slog("xhci%d: no controller (HCIVERSION=%04x)\n", id, version);
        return -1;
    }
    hc->op = cap_base + (cap & 0xffu);
    hc->db = cap_base + (get32(cap_base + XHCI_DBOFF) & ~0x3u);
    hc->rt = cap_base + (get32(cap_base + XHCI_RTSOFF) & ~0x1fu);

    uint32_t hcs1 = get32(cap_base + XHCI_HCSPARAMS1);
    hc->num_ports = hcs1 >> 24;
    if (hc->num_ports > XHCI_MAX_PORTS) {
        hc->num_ports = XHCI_MAX_PORTS;
    }
    hc->max_slots = hcs1 & 0xffu;
    if (hc->max_slots > XHCI_MAX_SLOTS) {
        hc->max_slots = XHCI_MAX_SLOTS;
    }
    uint32_t hcc = get32(cap_base + XHCI_HCCPARAMS1);
    hc->csz = (hcc & (1u << 2)) ? 64 : 32;
    xhci_log_protocols(hc, hcc);

    /* halt, then reset */
    uint64_t deadline = now_ms() + XHCI_RESET_TIMEOUT_MS;
    put32(hc->op + XHCI_USBCMD, get32(hc->op + XHCI_USBCMD) & ~USBCMD_RUN);
    while ((get32(hc->op + XHCI_USBSTS) & USBSTS_HCH) == 0) {
        if (now_ms() > deadline) {
            slog("xhci%d: halt timeout cmd=%08x sts=%08x\n", id,
                    get32(hc->op + XHCI_USBCMD),
                    get32(hc->op + XHCI_USBSTS));
            return -1;
        }
        usleep(100);
    }
    put32(hc->op + XHCI_USBCMD, USBCMD_HCRST);
    deadline = now_ms() + XHCI_RESET_TIMEOUT_MS;
    while ((get32(hc->op + XHCI_USBCMD) & USBCMD_HCRST) != 0 ||
            (get32(hc->op + XHCI_USBSTS) & USBSTS_CNR) != 0) {
        if (now_ms() > deadline) {
            slog("xhci%d: HCRST timeout cmd=%08x sts=%08x\n", id,
                    get32(hc->op + XHCI_USBCMD),
                    get32(hc->op + XHCI_USBSTS));
            return -1;
        }
        usleep(100);
    }

    xhci_dma_reset(hc);

    /* DCBAA + scratchpad buffers */
    hc->dcbaa = xhci_dma_alloc(hc, (hc->max_slots + 1) * 8, 64, &hc->dcbaa_phys);
    if (hc->dcbaa == NULL) {
        return -1;
    }
    uint32_t hcs2 = get32(cap_base + XHCI_HCSPARAMS2);
    uint32_t n_scratch = (((hcs2 >> 21) & 0x1fu) << 5) | ((hcs2 >> 27) & 0x1fu);
    uint32_t scratch_page_size = xhci_pick_page_size(hc->op);
    if (n_scratch > 0) {
        uint64_t arr_bus;
        uint64_t* arr = xhci_dma_alloc(hc, n_scratch * 8, 64, &arr_bus);
        if (arr == NULL) {
            return -1;
        }
        for (uint32_t i = 0; i < n_scratch; ++i) {
            uint64_t page_bus;
            if (xhci_dma_alloc(hc, scratch_page_size, scratch_page_size, &page_bus) == NULL) {
                return -1;
            }
            arr[i] = page_bus;
        }
        hc->dcbaa[0] = arr_bus;
    }

    /* command ring: aligned to its own size so it stays in one 64KB window */
    hc->cmd = xhci_dma_alloc(hc, RING_BYTES, RING_BYTES, &hc->cmd_phys);
    /* event ring + single-entry ERST, same 64KB rule */
    hc->evt = xhci_dma_alloc(hc, EVT_BYTES, EVT_BYTES, &hc->evt_phys);
    uint64_t* erst = xhci_dma_alloc(hc, 16, 64, &hc->erst_phys);
    if (hc->cmd == NULL || hc->evt == NULL || erst == NULL) {
        return -1;
    }
    hc->cmd_enq = 0;
    hc->cmd_cycle = 1;
    hc->evt_deq = 0;
    hc->evt_cycle = 1;
    erst[0] = hc->evt_phys;
    erst[1] = EVT_TRBS; /* size in low 16 bits, rest reserved */

    put32(hc->op + XHCI_CONFIG, hc->max_slots);
    w64(hc->op + XHCI_DCBAAP, hc->dcbaa_phys);
    w64(hc->op + XHCI_CRCR, hc->cmd_phys | 1u); /* RCS=1 */

    put32(hc->rt + XHCI_IR0_ERSTSZ, 1);
    w64(hc->rt + XHCI_IR0_ERDP, hc->evt_phys | ERDP_EHB);
    w64(hc->rt + XHCI_IR0_ERSTBA, hc->erst_phys);
    /* IMAN.IE is enabled by the QCOM8GEN3 glue after its user IRQ handler is ready. */

    put32(hc->op + XHCI_USBCMD, USBCMD_RUN);
    deadline = now_ms() + XHCI_RESET_TIMEOUT_MS;
    while ((get32(hc->op + XHCI_USBSTS) & USBSTS_HCH) != 0) {
        if (now_ms() > deadline) {
            slog("xhci%d: run timeout cmd=%08x sts=%08x\n", id,
                    get32(hc->op + XHCI_USBCMD),
                    get32(hc->op + XHCI_USBSTS));
            return -1;
        }
        usleep(100);
    }

    /* power up all root ports */
    for (uint32_t p = 1; p <= hc->num_ports; ++p) {
        uint32_t sc = get32(hc->op + XHCI_PORTSC(p));
        if ((sc & PORTSC_PP) == 0) {
            put32(hc->op + XHCI_PORTSC(p), (sc & PORTSC_PRESERVE) | PORTSC_PP);
            sc = get32(hc->op + XHCI_PORTSC(p));
        }
        if ((sc & PORTSC_CCS) != 0)
            hc->port_change |= 1u << (p - 1);
        slog("xhci%d: port%u sc=%08x connected=%u enabled=%u speed=%u\n",
                id, p, sc, (sc & PORTSC_CCS) != 0,
                (sc & PORTSC_PED) != 0, PORTSC_SPEED(sc));
    }

    hc->present = true;
    slog("xhci%d: v%x.%02x ports=%u slots=%u csz=%u scratch=%u page=%u\n",
            id, version >> 8, version & 0xff,
            hc->num_ports, hc->max_slots, hc->csz, n_scratch, scratch_page_size);
    return 0;
}

/* ---------------- root ports ---------------- */

uint32_t xhci_port_status(xhci_hc_t* hc, int port) {
    return get32(hc->op + XHCI_PORTSC(port));
}

bool xhci_port_connected(xhci_hc_t* hc, int port) {
    return (get32(hc->op + XHCI_PORTSC(port)) & PORTSC_CCS) != 0;
}

uint32_t xhci_port_take_changes(xhci_hc_t* hc) {
    uint32_t changes = hc->port_change;
    hc->port_change = 0;

    for (uint32_t p = 1; p <= hc->num_ports; ++p) {
        uint32_t sc = get32(hc->op + XHCI_PORTSC(p));
        if (sc & PORTSC_CSC) {
            changes |= 1u << (p - 1);
            put32(hc->op + XHCI_PORTSC(p),
                    (sc & PORTSC_PRESERVE) | PORTSC_CSC);
        }
    }
    return changes;
}

int xhci_port_reset(xhci_hc_t* hc, int port) {
    uint32_t sc = get32(hc->op + XHCI_PORTSC(port));
    uint32_t bit = (port >= 1 && port <= 32) ? (1u << (port - 1)) : 0;
    if ((sc & PORTSC_CCS) == 0) {
        hc->port_retry_mask &= ~bit;
        return -1;
    }
    /* SS ports train by themselves; only skip the hot reset while the port
     * has never failed an attach.  After a failed enumerate the device may
     * still be addressed, so Address Device would fail (code 4) unless we
     * reset the port back to Default state. */
    if ((sc & PORTSC_PED) != 0 && PORTSC_SPEED(sc) >= XHCI_SPEED_SUPER &&
            (hc->port_retry_mask & bit) == 0) {
        return (int)PORTSC_SPEED(sc);
    }
    hc->port_retry_mask &= ~bit;

    put32(hc->op + XHCI_PORTSC(port), (sc & PORTSC_PRESERVE) | PORTSC_PR);
    uint64_t deadline = now_ms() + XHCI_RESET_TIMEOUT_MS;
    while (1) {
        xhci_process_events(hc);
        sc = get32(hc->op + XHCI_PORTSC(port));
        if (sc & PORTSC_PRC) {
            put32(hc->op + XHCI_PORTSC(port),
                    (sc & PORTSC_PRESERVE) | PORTSC_PRC | PORTSC_PEC);
            break;
        }
        if (now_ms() > deadline) {
            return -1;
        }
        usleep(1000);
    }
    /* Give SuperSpeed link training a bounded window to report PED+CCS. */
    deadline = now_ms() + XHCI_RESET_TIMEOUT_MS;
    while (1) {
        sc = get32(hc->op + XHCI_PORTSC(port));
        if ((sc & PORTSC_PED) != 0 && (sc & PORTSC_CCS) != 0)
            break;
        if (now_ms() > deadline)
            return -1;
        usleep(1000);
    }
    usleep(50000);
    return (int)PORTSC_SPEED(sc);
}

/* ---------------- contexts ---------------- */

/* output (device) context entry: 0=slot, dci>=1 endpoints */
static inline uint32_t* octx(xhci_dev_t* dev, uint32_t idx) {
    return (uint32_t*)(dev->dev_ctx + dev->hc->csz * idx);
}

/* input context entry: 0=input control, 1=slot, 1+dci endpoints */
static inline uint32_t* ictx(xhci_dev_t* dev, uint32_t idx) {
    return (uint32_t*)(dev->in_ctx + dev->hc->csz * idx);
}

static void ictx_clear(xhci_dev_t* dev) {
    memset(dev->in_ctx, 0, dev->hc->csz * 33);
}

/* copy the live output slot context into the input context */
static void ictx_copy_slot(xhci_dev_t* dev) {
    memcpy(ictx(dev, 1), octx(dev, 0), 32);
    ictx(dev, 1)[7] = 0; /* clear xHC-owned state fields */
}

static uint32_t slot_ctx_entries(xhci_dev_t* dev) {
    return (octx(dev, 0)[0] >> 27) & 0x1fu;
}

/* ---------------- device lifecycle ---------------- */

static uint16_t default_mps0(int speed) {
    switch (speed) {
    case XHCI_SPEED_LOW:
    case XHCI_SPEED_FULL:
        return 8;
    case XHCI_SPEED_HIGH:
        return 64;
    default:
        return 512;
    }
}

int xhci_device_attach(xhci_hc_t* hc, int root_port, int speed,
        const xhci_dev_t* parent_hub, int hub_port, xhci_dev_t* dev) {
    memset(dev, 0, sizeof(*dev));

    uint32_t route = 0;
    uint8_t depth = 0;
    uint8_t tt_slot = 0;
    uint8_t tt_port = 0;
    if (parent_hub != NULL) {
        depth = parent_hub->depth + 1;
        if (depth > 5) {
            return -1;
        }
        uint32_t nib = hub_port > 15 ? 15u : (uint32_t)hub_port;
        route = parent_hub->route | (nib << (4u * parent_hub->depth));
        root_port = parent_hub->root_port;
        if (speed == XHCI_SPEED_LOW || speed == XHCI_SPEED_FULL) {
            if (parent_hub->speed == XHCI_SPEED_HIGH) {
                tt_slot = parent_hub->slot_id;
                tt_port = (uint8_t)hub_port;
            }
            else {
                tt_slot = parent_hub->tt_slot;
                tt_port = parent_hub->tt_port;
            }
        }
    }

    xhci_arena_t* arena = arena_take(hc);
    if (arena == NULL) {
        slog("xhci%d: out of device arenas\n", hc->id);
        return -1;
    }

    uint8_t slot_id = 0;
    int code = xhci_cmd(hc, 0, 0, 0, TRB_TYPE(TRB_ENABLE_SLOT), &slot_id);
    if (code != CC_SUCCESS || slot_id == 0 || slot_id > hc->max_slots) {
        slog("xhci%d: enable slot failed code=%d slot=%u\n",
                hc->id, code, slot_id);
        arena_free(arena);
        return -1;
    }

    dev->used = true;
    dev->hc = hc;
    dev->slot_id = slot_id;
    dev->speed = (uint8_t)speed;
    dev->root_port = (uint8_t)root_port;
    dev->route = route;
    dev->depth = depth;
    dev->tt_slot = tt_slot;
    dev->tt_port = tt_port;
    dev->mps0 = 0;
    dev->arena = arena;
    dev->dev_ctx = arena->virt + ARENA_OFF_DEVCTX;
    dev->dev_ctx_phys = arena->bus + ARENA_OFF_DEVCTX;
    dev->in_ctx = arena->virt + ARENA_OFF_INCTX;
    dev->in_ctx_phys = arena->bus + ARENA_OFF_INCTX;

    /* EP0 transfer ring at its fixed arena slot */
    xhci_ep_t* ep0 = &dev->eps[1];
    ep0->open = true;
    ep0->ring = (uint32_t*)(arena->virt + ARENA_OFF_EP0_RING);
    ep0->ring_phys = arena->bus + ARENA_OFF_EP0_RING;
    ep0->enq = 0;
    ep0->cycle = 1;
    ep0->mps = default_mps0(speed);

    /* input context: address device with slot + EP0 */
    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x3; /* add slot + EP0 */
    uint32_t* slot = ictx(dev, 1);
    slot[0] = route | ((uint32_t)speed << 20) | (1u << 27);
    slot[1] = (uint32_t)root_port << 16;
    if (tt_slot != 0) {
        slot[2] = tt_slot | ((uint32_t)tt_port << 8);
    }
    uint32_t* ep = ictx(dev, 2);
    ep[1] = (3u << 1) | (4u << 3) | ((uint32_t)ep0->mps << 16);
    ep[2] = (uint32_t)(ep0->ring_phys | 1u);
    ep[3] = (uint32_t)(ep0->ring_phys >> 32);
    ep[4] = 8;

    hc->dcbaa[slot_id] = dev->dev_ctx_phys;
    hc->slot_dev[slot_id] = dev;

    code = xhci_cmd(hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_ADDR_DEV) | ((uint32_t)slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        klog("xhci%d: address device slot=%u failed code=%d\n",
                hc->id, slot_id, code);
        if (parent_hub == NULL && root_port >= 1 && root_port <= 32)
            hc->port_retry_mask |= 1u << (root_port - 1);
        xhci_device_detach(dev);
        return -1;
    }
    dev->mps0 = ep0->mps;
    return 0;
}

void xhci_device_detach(xhci_dev_t* dev) {
    if (!dev->used) {
        return;
    }
    xhci_hc_t* hc = dev->hc;
    /* drop any isochronous endpoint before the slot goes away */
    for (uint32_t dci = 2; dci < XHCI_MAX_EPS; ++dci) {
        if (dev->eps[dci].open && dev->eps[dci].isoc != NULL) {
            xhci_isoc_in_close(dev, (uint8_t)((dci - 1u) / 2u) | 0x80u);
        }
    }
    xhci_cmd(hc, 0, 0, 0,
            TRB_TYPE(TRB_DISABLE_SLOT) | ((uint32_t)dev->slot_id << 24), NULL);
    hc->dcbaa[dev->slot_id] = 0;
    hc->slot_dev[dev->slot_id] = NULL;
    for (uint32_t dci = 0; dci < XHCI_MAX_EPS; ++dci)
        bulk_buf_free(dev->eps[dci].data);
    arena_free((xhci_arena_t*)dev->arena);
    video_free(dev);
    memset(dev, 0, sizeof(*dev));
}

/*
 * USB 2.0 9.6.1 / USB 3.x 9.6.1: for full/high speed bMaxPacketSize0 is the
 * size in bytes (8/16/32/64), but for SuperSpeed it is an exponent and the
 * only legal value is 9, meaning 512. Taking it literally would program a
 * 9-byte EP0 and every control transfer on an SS device would fail.
 */
static uint16_t decode_mps0(int speed, uint8_t mps0) {
    if (speed >= XHCI_SPEED_SUPER) {
        return mps0 == 0 ? 512 : (uint16_t)(1u << (mps0 > 9 ? 9 : mps0));
    }
    return mps0 == 0 ? 8 : (uint16_t)mps0;
}

int xhci_update_mps0(xhci_dev_t* dev, uint8_t mps0) {
    xhci_ep_t* ep0 = &dev->eps[1];
    uint16_t mps = decode_mps0(dev->speed, mps0);
    if (ep0->mps == mps) {
        return 0;
    }
    ep0->mps = mps;

    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x2; /* evaluate EP0 only */
    uint32_t* ep = ictx(dev, 2);
    ep[1] = (3u << 1) | (4u << 3) | ((uint32_t)mps << 16);
    ep[2] = (uint32_t)((ep0->ring_phys + (uint64_t)ep0->enq * 16u) | ep0->cycle);
    ep[3] = (uint32_t)(ep0->ring_phys >> 32);
    ep[4] = 8;

    int code = xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_EVAL_CTX) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        return -1;
    }
    dev->mps0 = mps;
    return 0;
}

int xhci_configure_hub(xhci_dev_t* dev, int num_ports,
        uint8_t tt_think_time, bool multi_tt) {
    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x1; /* update slot context only */
    ictx_copy_slot(dev);
    uint32_t* slot = ictx(dev, 1);
    slot[0] |= 1u << 26; /* hub */
    if (multi_tt)
        slot[0] |= 1u << 25; /* multi-TT hub */
    slot[1] = (slot[1] & 0x00ffffffu) | ((uint32_t)num_ports << 24);
    slot[2] = (slot[2] & ~(3u << 16)) |
            ((uint32_t)(tt_think_time & 3u) << 16);
    slot[3] = 0; /* xHC-owned dev_state/address must be zero in input ctx */

    int code = xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_CONFIG_EP) | ((uint32_t)dev->slot_id << 24), NULL);
    return code == CC_SUCCESS ? 0 : -1;
}

/* ---------------- transfers ---------------- */

/* wait for a specific endpoint's TD to complete, driving the event loop */
static uint32_t _waits, _wait_us, _wait_pauses;

void xhci_get_wait_stats(usbmsc_stats_t* stats) {
    stats->waits = _waits;
    stats->wait_us = _wait_us;
    stats->pauses = _wait_pauses;
}

static int ep_wait(xhci_dev_t* dev, xhci_ep_t* ep, uint32_t timeout_ms) {
    uint64_t deadline = now_ms() + timeout_ms;
    uint64_t start = 0, end = 0, poll_mark = 0;
    kernel_tic_nsec(&start);
    poll_mark = start;
    _waits++;
    int ret = 0;
    while (!ep->done) {
        xhci_process_events(dev->hc);
        if (ep->done) {
            break;
        }
        if (now_ms() > deadline) {
            ret = -1;
            break;
        }
        /* xHCI bulk completions normally arrive within a few tens of
         * microseconds. Sleeping on the first miss adds a scheduler round
         * trip to every CBW, DATA and CSW. Spin briefly, then retain the
         * old bounded sleep for a stalled device so unplug/timeouts remain
         * CPU-friendly.  USBSTS is also a non-posted MMIO read, so the
         * fatal-error probe rides the slow path instead of every spin. */
        uint64_t now_ns = 0;
        kernel_tic_nsec(&now_ns);
        if (now_ns - poll_mark < 80000ULL)
            continue;
        /* see xhci_cmd(): fatal errors without events are only visible
           through an explicit USBSTS check */
        if (hc_check_fatal(dev->hc)) {
            ret = -1;
            break;
        }
        _wait_pauses++;
        usleep(100);
        poll_mark = now_ns;
    }
    kernel_tic_nsec(&end);
    _wait_us += (uint32_t)((end - start) / 1000);
    return ret;
}

/*
 * A timed-out TD can still be running and must be stopped before moving its
 * dequeue pointer. A completed STALL/transaction error instead leaves the
 * endpoint halted and needs Reset Endpoint. In either case Set TR Dequeue
 * discards the failed TD so the ring can be reused.
 */
static void ep_recover(xhci_dev_t* dev, uint32_t dci) {
    xhci_ep_t* ep = &dev->eps[dci];
    xhci_hc_t* hc = dev->hc;
    bool was_in_flight = ep->in_flight;
    int code;

    /*
     * The usual reason a transfer fails is that the device was unplugged.
     * Recovery commands would then sit out their full timeout, so the
     * poll loop would freeze for seconds on every yank. Check the root port
     * first and let the periodic scan tear the slot down instead.
     */
    if (hc->failed || !xhci_port_connected(hc, dev->root_port)) {
        ep->in_flight = false;
        ep->done = false;
        ep->short_left = 0;
        return;
    }

    code = xhci_cmd(hc, 0, 0, 0,
            TRB_TYPE(was_in_flight ? TRB_STOP_EP : TRB_RESET_EP) |
            (dci << 16) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        slog("xhci%d: %s ep recovery failed slot=%u dci=%u code=%d\n",
                hc->id, was_in_flight ? "stop" : "reset",
                dev->slot_id, dci, code);
        ep->in_flight = false;
        ep->done = false;
        ep->short_left = 0;
        /* The command ring could not stop/reset this endpoint.  Its
         * dequeue state is no longer trustworthy; posting another TD would
         * only repeat the timeout and block the USB policy loop.  Leave the
         * device present so the policy layer can observe the failed request
         * and remove the dead device tree on its normal scan. */
        ep->open = false;
        return;
    }

    ep->in_flight = false;
    ep->done = false;
    ep->short_left = 0;
    uint64_t deq = (ep->ring_phys + (uint64_t)ep->enq * 16u) | ep->cycle;
    code = xhci_cmd(hc, (uint32_t)deq, (uint32_t)(deq >> 32), 0,
            TRB_TYPE(TRB_SET_TR_DEQ) |
            (dci << 16) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        slog("xhci%d: set dequeue failed slot=%u dci=%u code=%d\n",
                hc->id, dev->slot_id, dci, code);
        ep->open = false;
    }
}

int xhci_control_xfer(xhci_dev_t* dev, const usb_setup_pkt_t* setup,
        void* data, bool dir_in) {
    xhci_ep_t* ep0 = &dev->eps[1];
    xhci_arena_t* arena = (xhci_arena_t*)dev->arena;
    uint8_t* bounce = arena->virt + ARENA_OFF_CTRL_BUF;
    uint64_t bounce_bus = arena->bus + ARENA_OFF_CTRL_BUF;
    uint16_t len = setup->wLength;

    if (len > XHCI_CTRL_BUF_SIZE) {
        return -1;
    }
    if (!ep0->open || ep0->in_flight) {
        return -1; /* single outstanding control transfer */
    }
    if (len > 0 && !dir_in) {
        memcpy(bounce, data, len);
    }

    uint32_t setup_lo, setup_hi;
    memcpy(&setup_lo, setup, 4);
    memcpy(&setup_hi, (const uint8_t*)setup + 4, 4);

    ep0->done = false;
    ep0->short_left = 0;
    ep0->comp_code = 0;
    ep0->buf_len = len;

    /* setup stage (IDT: the packet rides in the TRB itself) */
    ring_push(ep0->ring, ep0->ring_phys, &ep0->enq, &ep0->cycle,
            RING_TRBS, false,
            setup_lo, setup_hi, 8,
            TRB_TYPE(TRB_SETUP) | TRB_IDT |
            (len > 0 ? (dir_in ? TRB_TRT_IN : TRB_TRT_OUT) : 0));
    /* data stage */
    if (len > 0) {
        ring_push(ep0->ring, ep0->ring_phys, &ep0->enq, &ep0->cycle,
                RING_TRBS, false,
                (uint32_t)bounce_bus, (uint32_t)(bounce_bus >> 32), len,
                TRB_TYPE(TRB_DATA) | TRB_ISP | (dir_in ? TRB_DIR_IN : 0));
    }
    /* status stage: opposite direction, IOC */
    ep0->td_last_phys = ring_push(ep0->ring, ep0->ring_phys,
            &ep0->enq, &ep0->cycle, RING_TRBS, false,
            0, 0, 0,
            TRB_TYPE(TRB_STATUS) | TRB_IOC |
            ((len == 0 || !dir_in) ? TRB_DIR_IN : 0));

    ep0->in_flight = true;
    ring_doorbell(dev->hc, dev->slot_id, 1);

    if (ep_wait(dev, ep0, XHCI_CTRL_TIMEOUT_MS) != 0) {
        slog("xhci%d: ctrl timeout slot=%u req=%02x/%02x\n", dev->hc->id,
                dev->slot_id, setup->bmRequestType, setup->bRequest);
        ep_recover(dev, 1);
        return -1;
    }
    if (ep0->comp_code != CC_SUCCESS && ep0->comp_code != CC_SHORT_PKT) {
        /* EP0 halts on STALL; Reset Endpoint alone un-stalls it */
        ep_recover(dev, 1);
        return -1;
    }
    uint32_t got = len; /* status-stage event: data stage went full length */
    if (dir_in && len > 0) {
        /* short data stage latched its residue via short_left/xfer_len */
        got = ep0->xfer_len > len ? len : ep0->xfer_len;
        memcpy(data, bounce, got);
    }
    return (int)got;
}

/*
 * Interrupt-IN interval floor.  Orin's onboard USB2 hub carries the mouse
 * on a shared periodic schedule; floor at 2ms (125us * 2^4) instead of
 * 8ms so a 2ms mouse is not quantized to 8ms while mass storage runs.
 */
#define INT_IN_MIN_EXP 4u /* 125us * 2^4 = 2ms */

/* interrupt interval -> xHCI EP context interval exponent (125us * 2^n) */
static uint32_t int_interval(int speed, uint8_t bInterval) {
    uint32_t exp;
    if (speed == XHCI_SPEED_HIGH || speed >= XHCI_SPEED_SUPER) {
        /* bInterval is 1-16, period = 2^(bInterval-1) microframes */
        uint32_t bi = bInterval == 0 ? 1u : (bInterval > 16u ? 16u : bInterval);
        exp = bi - 1u;
    }
    else {
        /*
         * LS/FS: bInterval is in ms and xHCI 1.2 table 6-12 wants it
         * rounded *down* to the nearest base-2 multiple, i.e. the largest
         * 2^exp * 125us that still fits in bInterval ms. Rounding up
         * would poll slower than the device asked for (a 10ms mouse
         * would land on 16ms) and, worse, can exceed the 255ms cap the
         * spec puts on the FS/LS interval field.
         */
        uint32_t ms = bInterval == 0 ? 1 : bInterval;
        exp = 3; /* 1ms */
        while (exp < 10 && (1u << (exp + 1u)) <= ms * 8u) {
            exp++;
        }
    }
    if (exp < INT_IN_MIN_EXP)
        exp = INT_IN_MIN_EXP;
    return exp > 15 ? 15 : exp;
}

int xhci_int_in_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps,
        uint8_t bInterval) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + 1u; /* IN endpoint */
    if (ep_num == 0 || dci >= XHCI_MAX_EPS || dev->eps[dci].open) {
        return -1;
    }
    xhci_arena_t* arena = (xhci_arena_t*)dev->arena;
    xhci_ep_t* ep = &dev->eps[dci];

    memset(ep, 0, sizeof(*ep));
    ep->ring = arena_alloc(arena, RING_BYTES, RING_BYTES, &ep->ring_phys);
    uint32_t buf_size = (mps + 63u) & ~63u;
    ep->data = arena_alloc(arena, buf_size, 64, &ep->data_phys);
    if (ep->ring == NULL || ep->data == NULL) {
        slog("xhci%d: arena full for slot=%u ep=%02x\n",
                dev->hc->id, dev->slot_id, ep_addr);
        return -1;
    }
    memset(ep->ring, 0, RING_BYTES);
    ep->enq = 0;
    ep->cycle = 1;
    ep->mps = mps;

    /* configure endpoint: keep already-configured EPs, add this one */
    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x1u | (1u << dci);
    ictx_copy_slot(dev);
    uint32_t* slot = ictx(dev, 1);
    uint32_t entries = slot_ctx_entries(dev);
    if (dci > entries) {
        entries = dci;
    }
    slot[0] = (slot[0] & ~(0x1fu << 27)) | (entries << 27);

    uint32_t* epc = ictx(dev, 1 + dci);
    /* EP type 7 = interrupt IN; CErr=3 */
    epc[0] = int_interval(dev->speed, bInterval) << 16;
    epc[1] = (3u << 1) | (7u << 3) | ((uint32_t)mps << 16);
    epc[2] = (uint32_t)(ep->ring_phys | 1u);
    epc[3] = (uint32_t)(ep->ring_phys >> 32);
    /*
     * Low 16 bits: Average TRB Length. High 16 bits: Max ESIT Payload Lo
     * (xHCI 1.2 6.2.3.6) = mps * (MaxBurst+1) * (Mult+1); both are 0 here,
     * so it is just mps. Leaving it at zero makes the controller reserve no
     * periodic bandwidth for the endpoint, and Configure Endpoint is
     * rejected with a bandwidth error on the stricter DWC3 cores.
     */
    epc[4] = (uint32_t)mps | ((uint32_t)mps << 16);

    int code = xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_CONFIG_EP) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        slog("xhci%d: config ep slot=%u dci=%u failed code=%d\n",
                dev->hc->id, dev->slot_id, dci, code);
        return -1;
    }
    ep->open = true;
    slog("xhci%d: int-in open slot=%u ep=%02x dci=%u mps=%u interval=%u exp=%u\n",
            dev->hc->id, dev->slot_id, ep_addr, dci, mps, bInterval,
            int_interval(dev->speed, bInterval));
    return 0;
}

/* arm one interrupt-IN TD; the controller polls the device in hardware
   until it completes, so a permanently armed EP loses no reports */
static void int_in_arm(xhci_dev_t* dev, xhci_ep_t* ep, uint32_t dci) {
    ep->buf_len = ep->mps;
    ep->short_left = 0;
    ep->td_last_phys = ring_push(ep->ring, ep->ring_phys,
            &ep->enq, &ep->cycle, RING_TRBS, false,
            (uint32_t)ep->data_phys, (uint32_t)(ep->data_phys >> 32),
            ep->mps, TRB_TYPE(TRB_NORMAL) | TRB_ISP | TRB_IOC);
    ep->in_flight = true;
    ep->armed_ms = now_ms();
    ring_doorbell(dev->hc, dev->slot_id, dci);
}

int xhci_int_in_poll(xhci_dev_t* dev, uint8_t ep_addr, void* buf, int size) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + 1u;
    if (dci >= XHCI_MAX_EPS || !dev->eps[dci].open) {
        return -1;
    }
    xhci_ep_t* ep = &dev->eps[dci];

    /* a completion latched earlier (by bsp_usb_poll's drain, which always
       runs before the input polls each usbhostd pass) is consumed below
       without touching the event ring again */
    if (!ep->done) {
        xhci_process_events(dev->hc);
    }

    if (ep->done) {
        ep->done = false;
        if (ep->comp_code == CC_SUCCESS || ep->comp_code == CC_SHORT_PKT) {
            int n = (int)ep->xfer_len;
            if (n > size) {
                n = size;
            }
            if (n > 0) {
                memcpy(buf, ep->data, n);
            }
            /* re-arm immediately: otherwise the next report waits a whole
               usbhostd loop cycle (~2ms quantized sleep) for a fresh TD */
            int_in_arm(dev, ep, dci);
            if (n > 0) {
                static uint32_t report_log_count;
                if (report_log_count < 16) {
                    slog("xhci%d: int-in report slot=%u ep=%02x len=%d\n",
                            dev->hc->id, dev->slot_id, ep_addr, n);
                    report_log_count++;
                }
            }
            return n;
        }
        /* STALL/error: recover the ring; caller decides on re-poll/drop */
        slog("xhci%d: int-in completion error slot=%u ep=%02x code=%u\n",
                dev->hc->id, dev->slot_id, ep_addr, ep->comp_code);
        ep_recover(dev, dci);
        return ep->comp_code == CC_STALL ? -2 : -1;
    }

    if (!ep->in_flight) {
        int_in_arm(dev, ep, dci);
    }
    return 0;
}

/* ---------------- bulk endpoints ---------------- */

int xhci_bulk_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps) {
    uint32_t ep_num = ep_addr & 0x0fu;
    bool dir_in = (ep_addr & USB_ENDPOINT_IN) != 0;
    uint32_t dci = ep_num * 2u + (dir_in ? 1u : 0u);
    xhci_arena_t* arena;
    xhci_ep_t* ep;
    uint32_t* slot;
    uint32_t* epc;
    uint32_t entries;
    int code;

    if (ep_num == 0 || dci >= XHCI_MAX_EPS || dev->eps[dci].open)
        return -1;

    arena = (xhci_arena_t*)dev->arena;
    ep = &dev->eps[dci];
    bulk_buf_free(ep->data);
    memset(ep, 0, sizeof(*ep));
    ep->ring = arena_alloc(arena, RING_BYTES, RING_BYTES, &ep->ring_phys);
    ep->data = bulk_buf_alloc(&ep->data_phys);
    if (ep->ring == NULL || ep->data == NULL) {
        slog("xhci%d: arena full for slot=%u bulk ep=%02x\n",
                dev->hc->id, dev->slot_id, ep_addr);
        bulk_buf_free(ep->data);
        memset(ep, 0, sizeof(*ep));
        return -1;
    }
    memset(ep->ring, 0, RING_BYTES);
    ep->enq = 0;
    ep->cycle = 1;
    ep->mps = mps;
    ep->buf_cap = XHCI_BULK_BUF_SIZE;

    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x1u | (1u << dci);
    ictx_copy_slot(dev);
    slot = ictx(dev, 1);
    entries = slot_ctx_entries(dev);
    if (dci > entries)
        entries = dci;
    slot[0] = (slot[0] & ~(0x1fu << 27)) | (entries << 27);

    epc = ictx(dev, 1 + dci);
    epc[0] = 0;
    epc[1] = (3u << 1) | ((dir_in ? 6u : 2u) << 3) |
            ((uint32_t)mps << 16);
    epc[2] = (uint32_t)(ep->ring_phys | 1u);
    epc[3] = (uint32_t)(ep->ring_phys >> 32);
    epc[4] = (uint32_t)mps;

    code = xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_CONFIG_EP) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        slog("xhci%d: config bulk ep slot=%u dci=%u failed code=%d\n",
                dev->hc->id, dev->slot_id, dci, code);
        bulk_buf_free(ep->data);
        memset(ep, 0, sizeof(*ep));
        return -1;
    }
    ep->open = true;
    return 0;
}

static int bulk_td(xhci_dev_t* dev, xhci_ep_t* ep, uint32_t dci,
        uint64_t trb_phys, uint32_t chunk, bool dir_in, uint32_t timeout_ms) {
    ep->done = false;
    ep->short_left = 0;
    ep->comp_code = 0;
    ep->buf_len = chunk;
    ep->td_last_phys = ring_push(ep->ring, ep->ring_phys,
            &ep->enq, &ep->cycle, RING_TRBS, false,
            (uint32_t)trb_phys, (uint32_t)(trb_phys >> 32),
            chunk, TRB_TYPE(TRB_NORMAL) | TRB_ISP | TRB_IOC);
    ep->in_flight = true;
    ring_doorbell(dev->hc, dev->slot_id, dci);

    if (ep_wait(dev, ep, timeout_ms) != 0 ||
            (ep->comp_code != CC_SUCCESS &&
             ep->comp_code != CC_SHORT_PKT)) {
        slog("xhci%d: bulk %s failed slot=%u dci=%u code=%u\n",
                dev->hc->id, dir_in ? "in" : "out", dev->slot_id,
                dci, ep->comp_code);
        /* A disconnect can race the transfer completion.  Do not submit
         * STOP_EP/SET_TR_DEQ after the link is gone: those commands can
         * wait for a slot that the controller has already lost. */
        if (!xhci_port_connected(dev->hc, dev->root_port)) {
            ep->in_flight = false;
            ep->done = false;
            ep->short_left = 0;
            return -1;
        }
        ep_recover(dev, dci);
        return -1;
    }
    if (!dir_in && ep->xfer_len != chunk) {
        slog("xhci%d: short bulk out slot=%u dci=%u got=%u want=%u\n",
                dev->hc->id, dev->slot_id, dci, ep->xfer_len, chunk);
        return -1;
    }
    return (int)ep->xfer_len;
}

int xhci_bulk_xfer(xhci_dev_t* dev, uint8_t ep_addr, void* data,
        uint32_t len, bool dir_in, uint32_t timeout_ms) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + (dir_in ? 1u : 0u);
    xhci_ep_t* ep;
    uint8_t* p = (uint8_t*)data;
    uint32_t done = 0;

    if (ep_num == 0 || dci >= XHCI_MAX_EPS || !dev->eps[dci].open ||
            data == NULL || len == 0 ||
            (((ep_addr & USB_ENDPOINT_IN) != 0) != dir_in))
        return -1;

    ep = &dev->eps[dci];
    if (ep->in_flight)
        return -1;

    while (done < len) {
        uint32_t cap = ep->buf_cap ? ep->buf_cap : XHCI_BULK_BUF_SIZE;
        uint32_t chunk = len - done;
        if (chunk > cap)
            chunk = cap;
        if (!dir_in)
            memcpy(ep->data, p + done, chunk);

        int n = bulk_td(dev, ep, dci, ep->data_phys, chunk, dir_in, timeout_ms);
        if (n < 0)
            return -1;
        if (dir_in)
            memcpy(p + done, ep->data, (uint32_t)n);
        done += (uint32_t)n;
        if ((uint32_t)n < chunk)
            break;
    }
    return (int)done;
}

static void (*_bulk_yield)(void);

void xhci_set_yield_hook(void (*fn)(void)) {
    _bulk_yield = fn;
}

#define XHCI_BULK_DMA_CHUNK (16u * 1024u)

int xhci_bulk_xfer_dma(xhci_dev_t* dev, uint8_t ep_addr, void* data,
        uint64_t data_phys, uint32_t len, bool dir_in, uint32_t timeout_ms) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + (dir_in ? 1u : 0u);

    if (ep_num == 0 || dci >= XHCI_MAX_EPS || !dev->eps[dci].open ||
            data == NULL || data_phys == 0 || len == 0 ||
            (((ep_addr & USB_ENDPOINT_IN) != 0) != dir_in))
        return -1;

    xhci_ep_t* ep = &dev->eps[dci];
    if (ep->in_flight)
        return -1;

    uint32_t done = 0;
    while (done < len) {
        uint32_t chunk = len - done;
        uint32_t off = (uint32_t)((data_phys + done) &
                (XHCI_BULK_BUF_SIZE - 1u));
        uint32_t room = XHCI_BULK_BUF_SIZE - off;
        if (chunk > room)
            chunk = room;
        uint32_t cap = dir_in ? XHCI_BULK_DMA_CHUNK : XHCI_BULK_BUF_SIZE;
        if (chunk > cap)
            chunk = cap;
        int n = bulk_td(dev, ep, dci, data_phys + done, chunk, dir_in,
                timeout_ms);
        if (n < 0)
            return -1;
        done += (uint32_t)n;
        if (_bulk_yield != NULL)
            _bulk_yield();
        if ((uint32_t)n < chunk)
            break;
    }
    return (int)done;
}

/* ---------------- isochronous IN endpoints ---------------- */

/* FS/LS isoc: bInterval is the period in ms, rounded down to a power of
   two in 125us units (xHCI 1.2 table 6-12); minimum 1ms. HS/SS: period
   is 2^(bInterval-1) microframes. */
static uint32_t isoc_interval(int speed, uint8_t bInterval,
        uint32_t* interval_us) {
    uint32_t exp;
    if (speed == XHCI_SPEED_HIGH || speed >= XHCI_SPEED_SUPER) {
        uint32_t bi = bInterval == 0 ? 1u : (bInterval > 16u ? 16u : bInterval);
        exp = bi - 1u;
        *interval_us = 125u << exp;
    }
    else {
        uint32_t ms = bInterval == 0 ? 1 : bInterval;
        exp = 3;
        while (exp < 10 && (1u << (exp + 1u)) <= ms * 8u) {
            exp++;
        }
        *interval_us = 125u << exp;
    }
    return exp > 15 ? 15 : exp;
}

int xhci_isoc_in_open(xhci_dev_t* dev, uint8_t ep_addr, uint16_t mps,
        uint8_t bInterval) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + 1u;
    if (ep_num == 0 || dci >= XHCI_MAX_EPS || (ep_addr & USB_ENDPOINT_IN) == 0) {
        return -1;
    }
    uint32_t base = mps & 0x07ffu;
    if (base == 0 || mps > ISOC_MAX_MPS) {
        return -1;
    }
    xhci_ep_t* ep = &dev->eps[dci];
    bool reconfig = ep->open && ep->isoc != NULL;
    if (ep->open && !reconfig) {
        return -1; /* DCI already used by another transfer type */
    }

    uint32_t interval_us = 0;
    uint32_t exp = isoc_interval(dev->speed, bInterval, &interval_us);

    if (!reconfig) {
        if (video_take(dev) == NULL) {
            slog("xhci%d: video dma region busy, isoc open refused\n",
                    dev->hc->id);
            return -1;
        }
        ep->ring = video_alloc(ISOC_RING_TRBS * 16, ISOC_RING_TRBS * 16,
                &ep->ring_phys);
        xhci_isoc_t* s = (xhci_isoc_t*)malloc(sizeof(xhci_isoc_t));
        if (ep->ring == NULL || s == NULL) {
            free(s);
            video_free(dev);
            ep->ring = NULL;
            return -1;
        }
        memset(s, 0, sizeof(*s));
        for (uint32_t i = 0; i < ISOC_TDS; ++i) {
            s->td[i].buf = video_alloc(ISOC_MAX_MPS, 64, &s->td[i].buf_phys);
            if (s->td[i].buf == NULL) {
                free(s);
                video_free(dev);
                ep->ring = NULL;
                return -1;
            }
        }
        ep->isoc = s;
    }

    xhci_isoc_t* s = ep->isoc;
    memset(ep->ring, 0, ISOC_RING_TRBS * 16);
    ep->enq = 0;
    ep->cycle = 1;
    ep->mps = (uint16_t)mps;
    s->mps = mps;
    s->interval_us = interval_us;
    s->interval_exp = exp;
    s->deq = 0;
    s->in_flight = 0;
    s->started = false;
    for (uint32_t i = 0; i < ISOC_RING_TRBS; ++i) {
        s->td[i].trb_phys = 0;
        s->td[i].done = false;
        s->td[i].len = 0;
    }

    /* configure endpoint: keep already-configured EPs, add this one;
       on an alt-setting change drop the old context first (same DCI) */
    ictx_clear(dev);
    ictx(dev, 0)[1] = 0x1u | (1u << dci);
    if (reconfig) {
        ictx(dev, 0)[0] = 1u << dci;
    }
    ictx_copy_slot(dev);
    uint32_t* slot = ictx(dev, 1);
    uint32_t entries = slot_ctx_entries(dev);
    if (dci > entries) {
        entries = dci;
    }
    slot[0] = (slot[0] & ~(0x1fu << 27)) | (entries << 27);

    uint32_t* epc = ictx(dev, 1 + dci);
    /* EP type 5 = isochronous IN; CErr=0 (no retries on isoc) */
    epc[0] = exp << 16;
    epc[1] = (5u << 3) | ((uint32_t)base << 16);
    epc[2] = (uint32_t)(ep->ring_phys | 1u);
    epc[3] = (uint32_t)(ep->ring_phys >> 32);
    /* Average TRB Length = base packet size; Max ESIT Payload = full
       wMaxPacketSize incl. the HS additional-transactions bits */
    epc[4] = base | ((uint32_t)mps << 16);

    int code = xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
            (uint32_t)(dev->in_ctx_phys >> 32), 0,
            TRB_TYPE(TRB_CONFIG_EP) | ((uint32_t)dev->slot_id << 24), NULL);
    if (code != CC_SUCCESS) {
        slog("xhci%d: config isoc ep slot=%u dci=%u failed code=%d\n",
                dev->hc->id, dev->slot_id, dci, code);
        if (!reconfig) {
            free(ep->isoc);
            ep->isoc = NULL;
            video_free(dev);
            ep->ring = NULL;
        }
        return -1;
    }
    ep->open = true;
    slog("xhci%d: isoc-in open slot=%u ep=%02x dci=%u mps=%u exp=%u period=%uus\n",
            dev->hc->id, dev->slot_id, ep_addr, dci, mps, exp, interval_us);
    return 0;
}

/* arm one isoc TD into the next free ring slot */
static void isoc_arm(xhci_dev_t* dev, xhci_ep_t* ep) {
    xhci_isoc_t* s = ep->isoc;
    uint32_t idx = ep->enq;
    uint32_t d3 = TRB_TYPE(TRB_ISOC) | TRB_IOC;
    if (!s->started) {
        /* first TD: let the controller pick the next service opportunity */
        d3 |= TRB_SIA;
        s->next_frame = (isoc_mfindex(dev->hc) + 2u) & 0x3fffu;
        s->started = true;
    }
    else {
        uint32_t now = isoc_mfindex(dev->hc);
        /* if software fell behind, resync ahead of the hardware clock
           instead of scheduling a burst of already-missed intervals */
        if (((now - s->next_frame) & 0x3fffu) < 0x2000u) {
            s->next_frame = (now + 16u) & 0x3fffu;
        }
        d3 |= (s->next_frame & 0x3fffu) << 16;
    }
    s->td[idx].trb_phys = ring_push(ep->ring, ep->ring_phys,
            &ep->enq, &ep->cycle, ISOC_RING_TRBS, false,
            (uint32_t)s->td[idx].buf_phys,
            (uint32_t)(s->td[idx].buf_phys >> 32),
            s->mps, d3);
    s->td[idx].done = false;
    s->td[idx].len = 0;
    s->td[idx].code = 0;
    s->in_flight++;
    s->next_frame = (s->next_frame +
            (s->interval_us / 125u)) & 0x3fffu;
}

int xhci_isoc_in_poll(xhci_dev_t* dev, uint8_t ep_addr, void* buf, int size) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + 1u;
    if (dci >= XHCI_MAX_EPS || !dev->eps[dci].open ||
            dev->eps[dci].isoc == NULL) {
        return -1;
    }
    xhci_ep_t* ep = &dev->eps[dci];
    xhci_isoc_t* s = ep->isoc;
    int ret = 0;
    bool armed = false;

    xhci_process_events(dev->hc);

    if (s->td[s->deq].done) {
        uint32_t idx = s->deq;
        uint32_t n = s->td[idx].len;
        uint8_t code = s->td[idx].code;
        s->td[idx].done = false;
        /* slot ISOC_RING_TRBS-1 is the link TRB, never a data slot */
        s->deq = (s->deq + 1) % (ISOC_RING_TRBS - 1);
        if (n > 0) {
            if ((int)n > size) {
                n = (uint32_t)size;
            }
            memcpy(buf, s->td[idx].buf, n);
            ret = (int)n;
        }
        else if (code != CC_SUCCESS && code != CC_SHORT_PKT &&
                code != CC_MISSED_SRV && code != CC_RING_OVERRUN &&
                code != CC_RING_UNDERRUN) {
            static uint32_t isoc_err_logs;
            if (isoc_err_logs < 16) {
                slog("xhci%d: isoc completion error slot=%u ep=%02x code=%u\n",
                        dev->hc->id, dev->slot_id, ep_addr, code);
                isoc_err_logs++;
            }
        }
        /* refill the consumed slot right away */
        if (s->in_flight < ISOC_TDS) {
            isoc_arm(dev, ep);
            armed = true;
        }
    }

    /* top up after (re)open so the ring stays saturated */
    while (s->in_flight < ISOC_TDS) {
        isoc_arm(dev, ep);
        armed = true;
    }
    if (armed) {
        ring_doorbell(dev->hc, dev->slot_id, dci);
    }
    return ret;
}

void xhci_isoc_in_close(xhci_dev_t* dev, uint8_t ep_addr) {
    uint32_t ep_num = ep_addr & 0x0fu;
    uint32_t dci = ep_num * 2u + 1u;
    if (dci >= XHCI_MAX_EPS || !dev->eps[dci].open ||
            dev->eps[dci].isoc == NULL) {
        return;
    }
    xhci_ep_t* ep = &dev->eps[dci];

    if (dev->hc->present && !dev->hc->failed &&
            xhci_port_connected(dev->hc, dev->root_port)) {
        ictx_clear(dev);
        ictx(dev, 0)[0] = 1u << dci; /* drop only */
        ictx(dev, 0)[1] = 0x1u;
        ictx_copy_slot(dev);
        xhci_cmd(dev->hc, (uint32_t)dev->in_ctx_phys,
                (uint32_t)(dev->in_ctx_phys >> 32), 0,
                TRB_TYPE(TRB_CONFIG_EP) | ((uint32_t)dev->slot_id << 24),
                NULL);
    }
    free(ep->isoc);
    video_free(dev);
    memset(ep, 0, sizeof(*ep));
}
