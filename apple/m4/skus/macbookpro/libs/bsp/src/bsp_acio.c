/* Apple M4 ACIO (Cortex-M3) minimal boot scaffold, ported from
 * GravityLinux drivers/thunderbolt/apple.c and reset-apple-cio.c. */
#include <bsp/bsp_acio.h>
#include <bsp/bsp_usbpd.h>
#include <ewoksys/klog.h>
#include <stdbool.h>
#include <string.h>
#include "asc.h"
#include "dart.h"
#include "rtkit.h"
#include "m4_plat.h"
#include "utils.h"
#include "bsp_acio_tunables.h"

#define ACIO_RC_SIZE        0xc000u
#define ACIO_SRAM_SIZE      0x20000u
#define ACIO_MBOX_SIZE      0x4000u
#define ACIO_SRAM_IOVA_BASE 0x10000000ULL
#define ACIO_NHI_TX_DESC_BASE 0x10000u
#define ACIO_NHI_RX_DESC_BASE 0x80000u
#define ACIO_NHI_RING_STRIDE 0x4000u
#define ACIO_NHI_PDF_STRIDE 0x4000u
#define ACIO_NHI_RING_COUNT 12
#define ACIO_NHI_RING_SIZE 64
#define ACIO_NHI_RING_BYTES (ACIO_NHI_RING_SIZE * 16)
#define ACIO_NHI_RING_PAGES 0x4000u
#define ACIO_RING_FLAG_RAW 0x40000000u
#define ACIO_RING_FLAG_ENABLE 0x80000000u
#define ACIO_NHI_IRQ_STATUS 0xd0000u
#define ACIO_NHI_IRQ_ENABLE 0xd0010u
#define ACIO_M3_CTRL_OFF        0x0cu
#define ACIO_LSTX_CTRL_LEVEL    (1u << 0)
#define ACIO_LSTX_CTRL_ENABLE   (1u << 1)
#define ACIO_M3_STAT_OFF        0xa8u
#define ACIO_M3_STAT_STATE      0x7f000000u
#define ACIO_M3_STAT_READY      1u
#define ACIO_M3_STAT_CODE_VALID (1u << 31)
#define ACIO_M3_STAT_CODE      0x00ffffffu

#define PMGR_PHYS 0x380700000ULL
#define PMGR_SIZE 0x14000u
#define CIO_RST_PHYS 0x380780000ULL
#define CIO_RST_SIZE 0x4000u

struct acio_port_hw {
    uint64_t rc_phys;
    uint64_t sram_phys;
    uint64_t mbox_phys;
    uint64_t nhi_phys;
    uint64_t pdf_phys;
    int reset_id;
    uint32_t pd_common;
    uint32_t pd[4]; /* cio, cio_pcie, cio_usb, pcie */
};

static rtkit_dev_t* g_acio_rtk[BSP_USBPD_PORTS];
static asc_dev_t* g_acio_asc[BSP_USBPD_PORTS];
static dart_dev_t* g_acio_dart[BSP_USBPD_PORTS];
static volatile uint8_t* g_acio_nhi[BSP_USBPD_PORTS];
static volatile uint8_t* g_acio_pdf[BSP_USBPD_PORTS];
static uint32_t g_acio_cable_info[BSP_USBPD_PORTS];
struct acio_nhi_ring {
    void* va;
    u64 phys;
    u64 iova;
    u32 size;
    u32 head;
    u32 tail;
};
struct acio_ring_desc {
    u64 phys;
    u32 length:12;
    u32 eof:4;
    u32 sof:4;
    u32 flags:12;
    u32 time;
} __attribute__((packed));
#define ACIO_RING_DESC_COMPLETED 0x2u
#define ACIO_RING_DESC_POSTED    0x4u
#define ACIO_RING_DESC_INTERRUPT 0x8u
static struct acio_nhi_ring g_acio_rings[BSP_USBPD_PORTS][ACIO_NHI_RING_COUNT * 2];
static int g_acio_started[BSP_USBPD_PORTS];

#define ACIO_CFG_PKG_READ     1
#define ACIO_CFG_PKG_WRITE    2
#define ACIO_CFG_PKG_ERROR    3
#define ACIO_CFG_PKG_EVENT    5
#define ACIO_CFG_FRAME_SIZE   256
#define ACIO_CFG_POOL_PAGES   0x4000u
#define ACIO_CFG_TX_FRAMES    6
#define ACIO_CFG_RX_FRAMES    10
#define ACIO_CFG_RETRIES      4
#define ACIO_CFG_TIMEOUT      (-110) /* ETIMEDOUT */
#define ACIO_CFG_EIO          (-5)
#define ACIO_CFG_EPROTO       (-71)  /* EBADMSG-ish */
#define ACIO_CFG_VSE_APPLE    0x00u
#define ACIO_CFG_VSE_CABLE_INFO 0x01u

struct acio_ctl_state {
    void* va;
    uint64_t phys;
    uint64_t iova;
    int ready;
    int tx_desc[ACIO_CFG_TX_FRAMES];
};
static struct acio_ctl_state g_acio_ctl[BSP_USBPD_PORTS];

static const struct acio_port_hw acio_ports[BSP_USBPD_PORTS] = {
    { 0x401ac0000ULL, 0x401080000ULL, 0x401108000ULL, 0x401f00000ULL, 0x401db0000ULL,
      0, 0x378, { 0x3a8, 0x3b0, 0x420, 0x3a0 } }, /* ACIO0 / USB-C Left Front (ATC0) */
    { 0x409ac0000ULL, 0x409080000ULL, 0x409108000ULL, 0x409f00000ULL, 0x409db0000ULL,
      1, 0x428, { 0x438, 0x440, 0x448, 0x430 } }, /* ACIO1 / USB-C Left Rear (ATC1) */
    { 0x419ac0000ULL, 0x419080000ULL, 0x419108000ULL, 0x419f00000ULL, 0x419db0000ULL,
      3, 0x480, { 0x4a0, 0x4b0, 0x4b8, 0x498 } }, /* ACIO3 / USB-C Right (ATC3) */
};

static int acio_pmgr_on(volatile uint8_t* pmgr, uint32_t off) {
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(pmgr + off);
    uint32_t v = *r;
    v &= ~((1u << 28) | (1u << 9) | (1u << 8) | 0xfu);
    v |= 0xfu;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    for (int i = 0; i < 2000; i++) {
        if (((*r >> 4) & 0xfu) == 0xfu) {
            v = *r;
            v &= ~((1u << 9) | (1u << 8));
            v |= (1u << 28);
            *r = v;
            __asm__ volatile("dsb sy" ::: "memory");
            return 0;
        }
        usleep(100);
    }
    return -1;
}

static void acio_pmgr_off(volatile uint8_t* pmgr, uint32_t off) {
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(pmgr + off);
    uint32_t v = *r;
    v &= ~((1u << 28) | (1u << 9) | (1u << 8) | 0xfu);
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int acio_reset_deassert(int id) {
    uint8_t* base = (uint8_t*)m4_map_mmio(CIO_RST_PHYS, CIO_RST_SIZE);
    if (!base)
        return -1;
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(base + 8);
    *r = 1u << id;
    __asm__ volatile("dsb sy" ::: "memory");
    for (int i = 0; i < 1000; i++) {
        if (!(*r & (1u << (16 + id))))
            return 0;
        usleep(100);
    }
    return -2;
}

static void acio_apply_rc_tunables(volatile uint8_t* rc) {
    size_t n = sizeof(acio_rc_tunables) / sizeof(acio_rc_tunables[0]);
    for (size_t i = 0; i < n; i++) {
        uint32_t off = acio_rc_tunables[i][0];
        uint32_t mask = acio_rc_tunables[i][1];
        uint32_t val = acio_rc_tunables[i][2];
        if (off + 4 > ACIO_RC_SIZE)
            continue;
        volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(rc + off);
        uint32_t old = *r;
        uint32_t nv = (old & ~mask) | val;
        if (nv != old) {
            *r = nv;
            __asm__ volatile("dsb sy" ::: "memory");
        }
    }
}

static int acio_nhi_ring_init(int port, volatile uint8_t* nhi,
        volatile uint8_t* pdf, dart_dev_t* dart, int hop, int is_tx) {
    int idx = is_tx ? hop : (ACIO_NHI_RING_COUNT + hop);
    struct acio_nhi_ring* r = &g_acio_rings[port][idx];
    void* va = m4_dma_alloc(ACIO_NHI_RING_PAGES, &r->phys);
    if (!va)
        return -1;
    memset(va, 0, ACIO_NHI_RING_PAGES);
    u64 iova = dart_find_iova(dart, 0x1000000ULL, ACIO_NHI_RING_PAGES);
    if (iova == (u64)-1 ||
        dart_map_flags(dart, (uintptr_t)iova, (void*)(uintptr_t)r->phys,
                       ACIO_NHI_RING_PAGES, 0) != 0) {
        m4_dma_free(va);
        return -1;
    }
    r->va = va;
    r->iova = iova;
    r->size = ACIO_NHI_RING_SIZE;
    r->head = r->tail = 0;
    u32 base_off = (is_tx ? ACIO_NHI_TX_DESC_BASE : ACIO_NHI_RX_DESC_BASE) +
            (u32)hop * ACIO_NHI_RING_STRIDE;
    write32((uintptr_t)(nhi + base_off + 0), (u32)iova);
    write32((uintptr_t)(nhi + base_off + 4), (u32)(iova >> 32));
    u32 count = is_tx ? (u32)ACIO_NHI_RING_SIZE :
            ((0x100u << 16) | (u32)ACIO_NHI_RING_SIZE);
    write32((uintptr_t)(nhi + base_off + 12), count);
    u32 opt_off = base_off + 0x10;
    if (is_tx) {
        u32 shared = hop == 0 ? 2u : (hop <= 5 ? 40u : 5u);
        write32((uintptr_t)(nhi + opt_off + 4), shared);
    } else {
        write32((uintptr_t)(nhi + opt_off + 4), 0);
        write32((uintptr_t)(pdf + (u32)hop * ACIO_NHI_PDF_STRIDE), 0);
    }
    /* Leave rings disabled; the TB connection manager enables them. */
    return 0;
}

static void acio_nhi_rings_free(int port, dart_dev_t* dart) {
    for (int i = 0; i < ACIO_NHI_RING_COUNT * 2; i++) {
        struct acio_nhi_ring* r = &g_acio_rings[port][i];
        if (r->va) {
            if (dart && r->iova)
                dart_unmap(dart, (uintptr_t)r->iova, ACIO_NHI_RING_PAGES);
            m4_dma_free(r->va);
        }
        memset(r, 0, sizeof(*r));
    }
}

int bsp_acio_probe_mode(int pd_port) {
    if (bsp_usbpd_init() != 0)
        return -1;
    bsp_usbpd_port_t st;
    memset(&st, 0, sizeof(st));
    if (bsp_usbpd_probe(pd_port, &st) != 0 || !st.ok)
        return -1;
    return (st.data_status & (BSP_USBPD_DATA_USB4 | BSP_USBPD_DATA_TBT)) ? 1 : 0;
}

static uint32_t acio_compute_cable_info(const bsp_usbpd_port_t* st) {
    uint32_t ds = st->data_status;
    int reverse = (st->status & BSP_USBPD_STATUS_FLIP) != 0;
    uint32_t ci = 1u; /* PRESENT */
    if (reverse)
        ci |= 1u << 1; /* ORIENTATION_REVERSE */
    if (ds & BSP_USBPD_DATA_TBT) {
        uint32_t cable_mode = 1u | (((ds >> 25) & 7u) << 16) |
                (((ds >> 28) & 3u) << 19);
        ci |= 1u << 10; /* TBT2_3 */
        if (ds & BSP_USBPD_DATA_ACTIVE_CABLE) {
            ci |= 1u << 2; /* ACTIVE_CABLE */
            if (!(cable_mode & (1u << 23)))
                ci |= 1u << 3; /* BIDIR_LSRX */
        }
        if (st->tbt_device_mode & 1u)
            ci |= 1u << 9; /* LEGACY_ADAPTER */
        if (((cable_mode >> 16) & 7u) == 3u)
            ci |= 1u << 4; /* 20_GBPS */
    } else if (ds & BSP_USBPD_DATA_USB4) {
        uint32_t eudo = st->usb4_eudo;
        if (((eudo >> 19) & 3u) != 0u)
            ci |= 1u << 2;
        if (((eudo >> 21) & 7u) == 3u)
            ci |= 1u << 4;
    }
    return ci;
}

int bsp_acio_drom(int pd_port, uint32_t out[20]) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !out)
        return -1;
    for (int i = 0; i < 20; i++)
        out[i] = acio_drom[pd_port][i];
    return 0;
}

uint32_t bsp_acio_cable_info(int pd_port) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return 0;
    return g_acio_cable_info[pd_port];
}

/* ---- host-router control channel (NHI ring 0) ---- */

static uint32_t acio_crc32c(const uint8_t* data, size_t len) {
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0x82f63b78u & (0u - (crc & 1u)));
    }
    return crc ^ 0xffffffffu;
}

static uint32_t acio_get_be32(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void acio_put_be32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static uint8_t acio_crc8(const uint8_t* data, size_t len) {
    uint8_t val = 0xff;
    for (size_t i = 0; i < len; i++) {
        val ^= data[i];
        for (int j = 0; j < 8; j++)
            val = (uint8_t)((val << 1) ^ ((val & 0x80) ? 7 : 0));
    }
    return val;
}

static void acio_drom_copy_name(char* dst, size_t dst_len,
        const uint8_t* src, size_t src_len) {
    if (dst_len == 0)
        return;
    size_t n = src_len < dst_len - 1 ? src_len : dst_len - 1;
    memcpy(dst, src, n);
    dst[n] = 0;
    while (n > 0 && dst[n - 1] == 0)
        dst[--n] = 0;
}

static int acio_drom_parse_buf(const uint8_t* drom, size_t len,
        struct bsp_acio_drom_info* info) {
    memset(info, 0, sizeof(*info));
    if (!drom || len < 16)
        return -3;
    uint64_t uid = 0;
    for (int i = 8; i >= 1; i--)
        uid = (uid << 8) | drom[i];
    uint32_t dcrc = (uint32_t)drom[9] | ((uint32_t)drom[10] << 8) |
            ((uint32_t)drom[11] << 16) | ((uint32_t)drom[12] << 24);
    uint32_t dlen = ((uint32_t)drom[14] | ((uint32_t)drom[15] << 8)) & 0xfff;
    info->uid = uid;
    info->data_crc32 = dcrc;
    info->data_len = dlen;
    info->revision = drom[13];
    info->header_size = info->revision == 3 ? 16 : 22;
    info->crc8_ok = acio_crc8(drom + 1, 8) == drom[0];
    uint32_t total = 13 + dlen;
    if (dlen == 0 || total > len || total < info->header_size)
        return -3;
    info->crc32_ok = acio_crc32c(drom + 13, dlen) == dcrc;

    uint32_t pos = info->header_size;
    int entries_ok = 1;
    while (pos + 2 <= total) {
        uint8_t elen = drom[pos];
        uint8_t hdr = drom[pos + 1];
        uint8_t index = hdr & 0x3fu;
        uint8_t type = (hdr >> 7) & 1u;
        if (elen < 2 || elen > total - pos) {
            entries_ok = 0;
            break;
        }
        if (type == 0) { /* TB_DROM_ENTRY_GENERIC */
            const uint8_t* data = drom + pos + 2;
            size_t dlen_s = elen - 2;
            if (index == 1)
                acio_drom_copy_name(info->vendor,
                        sizeof(info->vendor), data, dlen_s);
            else if (index == 2)
                acio_drom_copy_name(info->device,
                        sizeof(info->device), data, dlen_s);
        } else { /* TB_DROM_ENTRY_PORT */
            info->port_entries++;
            if (index > info->max_port_index)
                info->max_port_index = index;
        }
        pos += elen;
    }
    if (pos != total)
        entries_ok = 0;
    return entries_ok ? 0 : -4;
}

int bsp_acio_drom_parse(int pd_port, struct bsp_acio_drom_info* info) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !info)
        return -1;
    /* DTS cells are the big-endian u32 words of the DT byte array. */
    uint8_t drom[80];
    for (int i = 0; i < 20; i++)
        acio_put_be32(drom + i * 4, acio_drom[pd_port][i]);
    return acio_drom_parse_buf(drom, sizeof(drom), info);
}

/* RX/TX descriptor rings keep Linux semantics: tail only moves past completed
 * descriptors and is never written to the NHI doorbell; only the driver's
 * posted/producer head (TX <<16, RX low16) is written to desc_base + 8. */
static void acio_nhi_tx_reclaim(int pd_port) {
    struct acio_nhi_ring* r = &g_acio_rings[pd_port][0];
    if (!r->va || r->size == 0)
        return;
    struct acio_ring_desc* desc = (struct acio_ring_desc*)r->va;
    __asm__ volatile("dsb sy" ::: "memory");
    while (r->tail != r->head &&
           (desc[r->tail].flags & ACIO_RING_DESC_COMPLETED))
        r->tail = (r->tail + 1u) % r->size;
}

static void acio_ctl_release(int pd_port) {
    struct acio_ctl_state* st = &g_acio_ctl[pd_port];
    if (st->va) {
        if (g_acio_dart[pd_port] && st->iova)
            dart_unmap(g_acio_dart[pd_port], (uintptr_t)st->iova,
                       ACIO_CFG_POOL_PAGES);
        m4_dma_free(st->va);
    }
    memset(st, 0, sizeof(*st));
}

static int acio_switch_enumerate(int pd_port) {
    uint32_t hdr[5] = {0, 0, 0, 0, 0};
    int rc = bsp_acio_cfg_read(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH, 0, 5,
                               hdr, 100);
    if (rc != 0)
        return rc;
    uint32_t tbver = (hdr[4] >> 24) & 0xffu;
    uint32_t major = (tbver >> 5) & 7u;
    uint32_t cmuv = (major > 0) ? (major < 2 ? 0x10u : 0x20u) :
            ((hdr[4] >> 8) & 0xffu);
    hdr[3] |= 0x80000000u;
    hdr[4] = (hdr[4] & 0xffff0000u) | (cmuv << 8) | 0xffu;
    rc = bsp_acio_cfg_write(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH, 1, 4,
                            &hdr[1], 100);
    if (rc == 0)
        klog("acio: host switch %04x:%04x tbver=%02x cmuv=%02x enumerated\n",
             hdr[0] & 0xffffu, hdr[0] >> 16, tbver, cmuv);
    return rc;
}

static int acio_ctl_ensure(int pd_port) {
    struct acio_ctl_state* st = &g_acio_ctl[pd_port];
    if (st->ready)
        return 0;
    if (!g_acio_started[pd_port] || !g_acio_nhi[pd_port] ||
        !g_acio_dart[pd_port])
        return -19;
    uint64_t phys = 0;
    void* va = m4_dma_alloc(ACIO_CFG_POOL_PAGES, &phys);
    if (!va)
        return -12;
    uint64_t iova = dart_find_iova(g_acio_dart[pd_port], 0x2000000ULL,
                                   ACIO_CFG_POOL_PAGES);
    if (iova == (uint64_t)-1 ||
        dart_map_flags(g_acio_dart[pd_port], (uintptr_t)iova,
                       (void*)(uintptr_t)phys, ACIO_CFG_POOL_PAGES, 0) != 0) {
        m4_dma_free(va);
        return ACIO_CFG_EIO;
    }
    memset(va, 0, ACIO_CFG_POOL_PAGES);
    st->va = va;
    st->phys = phys;
    st->iova = iova;
    for (int i = 0; i < ACIO_CFG_TX_FRAMES; i++)
        st->tx_desc[i] = -1;
    if (bsp_acio_nhi_ring_enable(pd_port, 0, 1, 1) != 0 ||
        bsp_acio_nhi_ring_enable(pd_port, 0, 0, 1) != 0) {
        (void)bsp_acio_nhi_ring_enable(pd_port, 0, 1, 0);
        (void)bsp_acio_nhi_ring_enable(pd_port, 0, 0, 0);
        acio_ctl_release(pd_port);
        return ACIO_CFG_EIO;
    }
    /* Pre-post RX buffers: frames ACIO_CFG_TX_FRAMES..+RX_FRAMES-1. */
    for (int i = 0; i < ACIO_CFG_RX_FRAMES; i++) {
        uint64_t fphys = iova +
                (uint64_t)(ACIO_CFG_TX_FRAMES + i) * ACIO_CFG_FRAME_SIZE;
        if (bsp_acio_nhi_rx_post(pd_port, 0, fphys) != 0) {
            (void)bsp_acio_nhi_ring_enable(pd_port, 0, 1, 0);
            (void)bsp_acio_nhi_ring_enable(pd_port, 0, 0, 0);
            acio_ctl_release(pd_port);
            return ACIO_CFG_EIO;
        }
    }
    st->ready = 1;
    klog("acio: control channel ready port=%d\n", pd_port);
    return 0;
}

static int acio_ctl_tx_slot(int pd_port) {
    struct acio_ctl_state* st = &g_acio_ctl[pd_port];
    struct acio_nhi_ring* r = &g_acio_rings[pd_port][0];
    if (!r->va)
        return -1;
    struct acio_ring_desc* desc = (struct acio_ring_desc*)r->va;
    acio_nhi_tx_reclaim(pd_port);
    for (int slot = 0; slot < ACIO_CFG_TX_FRAMES; slot++) {
        int di = st->tx_desc[slot];
        if (di < 0 || (desc[di].flags & ACIO_RING_DESC_COMPLETED))
            return slot;
    }
    return -1;
}

static int acio_cfg_async_error(uint32_t err) {
    switch (err) {
    case 1:  /* LINK_ERROR */
    case 12: /* HEC_ERROR_DETECTED */
    case 13: /* FLOW_CONTROL_ERROR */
    case 32: /* DP_BW */
    case 33: /* ROP_CMPLT */
    case 34: /* POP_CMPLT */
    case 35: /* PCIE_WAKE */
    case 36: /* DP_CON_CHANGE */
    case 37: /* DPTX_DISCOVERY */
    case 38: /* LINK_RECOVERY */
    case 39: /* ASYM_LINK */
        return 1;
    default:
        return 0;
    }
}

/* Send one config request and wait for its reply. Returns 0 when a matching
 * reply or TB error arrived (res filled), -ACIO_CFG_TIMEOUT on timeout, or a
 * negative transport/protocol error. */
static int acio_cfg_transact(int pd_port, int type, uint64_t route,
        uint32_t port, int space, uint32_t offset, uint32_t length,
        const uint32_t* req_data, uint32_t* resp_data, int timeout_ms,
        uint32_t seq, struct bsp_acio_cfg_result* res) {
    struct acio_ctl_state* st = &g_acio_ctl[pd_port];
    if (!st->ready || length > 60 || (uint32_t)space > 3 || (port & ~0x3fu))
        return -22;
    int slot = acio_ctl_tx_slot(pd_port);
    if (slot < 0)
        return ACIO_CFG_EIO;
    uint8_t* frame = (uint8_t*)st->va + slot * ACIO_CFG_FRAME_SIZE;
    memset(frame, 0, ACIO_CFG_FRAME_SIZE);
    uint32_t w0 = (uint32_t)((route >> 32) & 0x3fffffu);
    uint32_t w1 = (uint32_t)route;
    uint32_t addr = (offset & 0x1fffu) |
            ((length & 0x3fu) << 13) |
            ((port & 0x3fu) << 19) |
            (((uint32_t)space & 3u) << 25) |
            ((seq & 3u) << 27);
    acio_put_be32(frame + 0, w0);
    acio_put_be32(frame + 4, w1);
    acio_put_be32(frame + 8, addr);
    uint32_t payload = 12;
    if (type == ACIO_CFG_PKG_WRITE) {
        for (uint32_t i = 0; i < length; i++)
            acio_put_be32(frame + 12 + i * 4,
                          req_data ? req_data[i] : 0);
        payload = 12 + length * 4;
    }
    uint32_t crc = acio_crc32c(frame, payload);
    acio_put_be32(frame + payload, crc);
    uint32_t total = payload + 4;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t head_before = g_acio_rings[pd_port][0].head;
    if (bsp_acio_nhi_tx_post(pd_port, 0, st->iova + (uint64_t)slot *
                              ACIO_CFG_FRAME_SIZE, total,
                              (uint8_t)type, (uint8_t)type, 0) != 0)
        return ACIO_CFG_EIO;
    st->tx_desc[slot] = (int)head_before;

    int loops = timeout_ms * 5;
    if (loops < 1)
        loops = 1;
    uint8_t rxbuf[ACIO_CFG_FRAME_SIZE];
    for (int loop = 0; loop < loops; loop++) {
        for (;;) {
            uint64_t phys = 0;
            uint32_t len = 0, flags = 0;
            uint8_t eof = 0, sof = 0;
            int rr = bsp_acio_nhi_rx_reclaim(pd_port, 0, &phys, &len,
                                             &eof, &sof, &flags);
            if (rr <= 0)
                break;
            int valid = 0;
            if (phys >= st->iova &&
                phys + ACIO_CFG_FRAME_SIZE <=
                        st->iova + ACIO_CFG_POOL_PAGES &&
                len <= ACIO_CFG_FRAME_SIZE && len > 0) {
                uint8_t* src = (uint8_t*)st->va + (phys - st->iova);
                __asm__ volatile("dsb sy" ::: "memory");
                memcpy(rxbuf, src, ACIO_CFG_FRAME_SIZE);
                valid = 1;
            }
            /* Return the RX buffer to the ring before parsing. */
            (void)bsp_acio_nhi_rx_post(pd_port, 0, phys);
            if (!valid || len < 4 || (len & 3u))
                continue;
            uint32_t rpayload = len - 4;
            if (acio_crc32c(rxbuf, rpayload) !=
                    acio_get_be32(rxbuf + rpayload))
                continue;
            uint32_t h0 = acio_get_be32(rxbuf + 0);
            uint32_t h1 = acio_get_be32(rxbuf + 4);
            uint64_t rroute = ((uint64_t)(h0 & 0x3fffffu) << 32) | h1;
            uint32_t unknown = (h0 >> 22) & 0x3ffu;

            if (eof == ACIO_CFG_PKG_ERROR && rpayload >= 12) {
                uint32_t ew = acio_get_be32(rxbuf + 8);
                uint32_t err = ew & 0xffu;
                if (acio_cfg_async_error(err))
                    continue;
                res->response_route = rroute;
                res->response_port = (ew >> 8) & 0x3fu;
                res->err = 1;
                res->tb_error = err;
                return 0;
            }
            if (eof != (uint8_t)type || rroute != route)
                continue;
            uint32_t expect = (type == ACIO_CFG_PKG_READ) ?
                    12 + length * 4 : 12;
            if (rpayload != expect || rpayload < 12)
                continue;
            uint32_t raddr = acio_get_be32(rxbuf + 8);
            if (((raddr >> 27) & 3u) != (seq & 3u))
                continue;
            res->response_route = rroute;
            res->response_port = (raddr >> 19) & 0x3fu;
            if (unknown != 0x200u || sof != 0 ||
                (raddr >> 29) != 0 ||
                ((raddr >> 25) & 3u) != (uint32_t)space ||
                ((raddr >> 13) & 0x3fu) != length ||
                (raddr & 0x1fffu) != offset) {
                res->err = ACIO_CFG_EPROTO;
                return 0;
            }
            res->err = 0;
            res->tb_error = 0;
            if (type == ACIO_CFG_PKG_READ && resp_data) {
                for (uint32_t i = 0; i < length; i++)
                    resp_data[i] = acio_get_be32(rxbuf + 12 + i * 4);
            }
            return 0;
        }
        usleep(200);
    }
    return ACIO_CFG_TIMEOUT;
}

struct bsp_acio_cfg_result bsp_acio_cfg_read_raw(int pd_port, uint64_t route,
        uint32_t port, int space, uint32_t offset, uint32_t length,
        uint32_t* data, int timeout_ms) {
    struct bsp_acio_cfg_result res;
    memset(&res, 0, sizeof(res));
    res.err = -22;
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !data ||
        length == 0 || length > 60 || space < 0 || space > 3)
        return res;
    int rc = acio_ctl_ensure(pd_port);
    if (rc != 0) {
        res.err = rc;
        return res;
    }
    if (timeout_ms <= 0)
        timeout_ms = 100;
    for (int retry = 0; retry < ACIO_CFG_RETRIES; retry++) {
        memset(&res, 0, sizeof(res));
        rc = acio_cfg_transact(pd_port, ACIO_CFG_PKG_READ, route, port,
                               space, offset, length, NULL, data,
                               timeout_ms, (uint32_t)retry, &res);
        if (rc == 0)
            return res;
        res.err = rc;
        if (rc != ACIO_CFG_TIMEOUT)
            return res;
        usleep(100);
    }
    return res;
}

struct bsp_acio_cfg_result bsp_acio_cfg_write_raw(int pd_port, uint64_t route,
        uint32_t port, int space, uint32_t offset, uint32_t length,
        const uint32_t* data, int timeout_ms) {
    struct bsp_acio_cfg_result res;
    memset(&res, 0, sizeof(res));
    res.err = -22;
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !data ||
        length == 0 || length > 60 || space < 0 || space > 3)
        return res;
    int rc = acio_ctl_ensure(pd_port);
    if (rc != 0) {
        res.err = rc;
        return res;
    }
    if (timeout_ms <= 0)
        timeout_ms = 100;
    for (int retry = 0; retry < ACIO_CFG_RETRIES; retry++) {
        memset(&res, 0, sizeof(res));
        rc = acio_cfg_transact(pd_port, ACIO_CFG_PKG_WRITE, route, port,
                               space, offset, length, data, NULL,
                               timeout_ms, (uint32_t)retry, &res);
        if (rc == 0)
            return res;
        res.err = rc;
        if (rc != ACIO_CFG_TIMEOUT)
            return res;
        usleep(100);
    }
    return res;
}

static int acio_cfg_result_err(const struct bsp_acio_cfg_result* res) {
    if (res->err == 0)
        return 0;
    if (res->err == 1) {
        switch (res->tb_error) {
        case 0:  return -107; /* PORT_NOT_CONNECTED */
        case 15: return -13;  /* LOCK */
        case 2:  return -19;  /* INVALID_CONFIG_SPACE */
        default: return ACIO_CFG_EIO;
        }
    }
    return res->err;
}

int bsp_acio_cfg_read(int pd_port, uint64_t route, uint32_t port, int space,
        uint32_t offset, uint32_t length, uint32_t* data, int timeout_ms) {
    struct bsp_acio_cfg_result res = bsp_acio_cfg_read_raw(pd_port, route,
            port, space, offset, length, data, timeout_ms);
    return acio_cfg_result_err(&res);
}

int bsp_acio_cfg_write(int pd_port, uint64_t route, uint32_t port, int space,
        uint32_t offset, uint32_t length, const uint32_t* data,
        int timeout_ms) {
    struct bsp_acio_cfg_result res = bsp_acio_cfg_write_raw(pd_port, route,
            port, space, offset, length, data, timeout_ms);
    return acio_cfg_result_err(&res);
}

#define ACIO_ROUTER_CS_9   0x09u
#define ACIO_ROUTER_CS_25  0x19u
#define ACIO_ROUTER_CS_26  0x1au
#define ACIO_ROUTER_CS_26_OV    (1u << 31)
#define ACIO_ROUTER_CS_26_ONS   (1u << 30)
#define ACIO_ROUTER_CS_26_STATUS_MASK 0x3f000000u
#define ACIO_USB4_OP_DROM_READ 0x24u
#define ACIO_USB4_DATA_DWORDS 16u
#define ACIO_DROM_MAX_BYTES 512u

int bsp_acio_usb4_switch_op(int pd_port, uint64_t route, uint16_t opcode,
        uint32_t* metadata, uint8_t* status,
        const uint32_t* tx_data, uint32_t tx_dwords,
        uint32_t* rx_data, uint32_t rx_dwords) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -22;
    if (tx_dwords > ACIO_USB4_DATA_DWORDS ||
            rx_dwords > ACIO_USB4_DATA_DWORDS)
        return -22;
    if (!g_acio_started[pd_port])
        return -19;
    if (metadata &&
        bsp_acio_cfg_write(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                           ACIO_ROUTER_CS_25, 1, metadata, 100) != 0)
        return -5;
    if (tx_dwords &&
        bsp_acio_cfg_write(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                           ACIO_ROUTER_CS_9, tx_dwords, tx_data, 100) != 0)
        return -5;
    uint32_t val = (uint32_t)opcode | ACIO_ROUTER_CS_26_OV;
    if (bsp_acio_cfg_write(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                           ACIO_ROUTER_CS_26, 1, &val, 100) != 0)
        return -5;
    uint32_t st = ACIO_ROUTER_CS_26_OV;
    int rc = -110;
    u64 deadline = timeout_calculate(500000ULL);
    do {
        uint32_t cur = 0;
        if (bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                              ACIO_ROUTER_CS_26, 1, &cur, 100) == 0 &&
                !(cur & ACIO_ROUTER_CS_26_OV)) {
            st = cur;
            rc = 0;
            break;
        }
        usleep(1000);
    } while (!timeout_expired(deadline));
    if (rc != 0)
        return rc;
    if (st & ACIO_ROUTER_CS_26_ONS)
        return -95;
    if (status)
        *status = (uint8_t)((st & ACIO_ROUTER_CS_26_STATUS_MASK) >> 24);
    if (metadata &&
        bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                          ACIO_ROUTER_CS_25, 1, metadata, 100) != 0)
        return -5;
    if (rx_dwords &&
        bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                          ACIO_ROUTER_CS_9, rx_dwords, rx_data, 100) != 0)
        return -5;
    return 0;
}

static int acio_usb4_drom_block(int pd_port, uint64_t route,
        uint32_t dwaddr, void* buf, uint32_t dwords) {
    uint32_t metadata = ((dwords << 15) & 0x000f8000u) |
            ((dwaddr << 2) & 0x00007ffcu);
    for (int tries = 0; tries < 4; tries++) {
        uint8_t st = 0;
        uint32_t rx[ACIO_USB4_DATA_DWORDS];
        memset(rx, 0, sizeof(rx));
        int rc = bsp_acio_usb4_switch_op(pd_port, route,
                ACIO_USB4_OP_DROM_READ, &metadata, &st, NULL, 0,
                rx, dwords);
        if (rc == -95)
            return rc;
        if (rc == 0 && st == 0) {
            memcpy(buf, rx, dwords * 4u);
            return 0;
        }
        usleep(1000);
    }
    return -5;
}

int bsp_acio_usb4_drom_read(int pd_port, uint64_t route, uint32_t address,
        void* buf, uint32_t size) {
    if (!buf || !size)
        return -22;
    uint8_t* out = (uint8_t*)buf;
    while (size > 0) {
        uint32_t off = address & 3u;
        uint32_t nbytes = size + off;
        if (nbytes > ACIO_USB4_DATA_DWORDS * 4u)
            nbytes = ACIO_USB4_DATA_DWORDS * 4u;
        uint32_t dwaddr = address / 4u;
        uint32_t dwords = (nbytes + 3u) / 4u;
        uint8_t data[ACIO_USB4_DATA_DWORDS * 4u];
        int rc = acio_usb4_drom_block(pd_port, route, dwaddr, data, dwords);
        if (rc != 0)
            return rc;
        uint32_t copy = nbytes - off;
        if (copy > size)
            copy = size;
        memcpy(out, data + off, copy);
        out += copy;
        address += copy;
        size -= copy;
    }
    return 0;
}

int bsp_acio_usb4_drom_info(int pd_port, uint64_t route,
        struct bsp_acio_drom_info* info) {
    if (!info)
        return -22;
    memset(info, 0, sizeof(*info));
    uint8_t szb[2] = {0, 0};
    int rc = bsp_acio_usb4_drom_read(pd_port, route, 14, szb, 2);
    if (rc != 0)
        return rc;
    uint32_t dlen = (uint32_t)szb[0] | ((uint32_t)szb[1] << 8);
    if (!dlen || dlen > 0xfff)
        return -22;
    uint32_t total = 13 + dlen;
    if (total > ACIO_DROM_MAX_BYTES)
        return -22;
    uint8_t drom[ACIO_DROM_MAX_BYTES];
    memset(drom, 0, sizeof(drom));
    rc = bsp_acio_usb4_drom_read(pd_port, route, 0, drom, total);
    if (rc != 0)
        return rc;
    return acio_drom_parse_buf(drom, total, info);
}

int bsp_acio_find_vse_cap(int pd_port, uint32_t vsec, uint32_t* offset) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !offset)
        return -22;
    uint32_t hdr[5];
    int rc = bsp_acio_cfg_read(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH, 0, 5,
                               hdr, 100);
    if (rc != 0)
        return rc;
    uint32_t off = hdr[1] & 0xffu;
    for (int i = 0; i < 64 && off != 0; i++) {
        uint32_t h[2] = {0, 0};
        rc = bsp_acio_cfg_read(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH, off, 2,
                               h, 100);
        if (rc != 0)
            return rc;
        uint32_t cap = (h[0] >> 8) & 0xffu;
        uint32_t vs = (h[0] >> 16) & 0xffu;
        uint32_t len = (h[0] >> 24) & 0xffu;
        if (cap == 5u && vs == vsec) {
            *offset = off;
            return 0;
        }
        uint32_t next = 0;
        if (cap == 5u)
            next = (len == 0) ? (h[1] & 0xffffu) : (h[0] & 0xffu);
        else if (cap == 3u)
            next = h[0] & 0xffu;
        else
            return -19;
        off = (next >= 0xffffu) ? 0 : next;
    }
    return -19;
}

int bsp_acio_unlock_ports(int pd_port) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -22;
    uint32_t hdr[5];
    int rc = bsp_acio_cfg_read(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH, 0, 5,
                               hdr, 100);
    if (rc != 0)
        return rc;
    uint32_t max_port = (hdr[1] >> 14) & 0x3fu;
    for (uint32_t p = 1; p <= max_port && p < 64; p++) {
        uint32_t ph[3];
        if (bsp_acio_cfg_read(pd_port, 0, p, BSP_ACIO_CFG_PORT, 0, 3,
                              ph, 100) != 0)
            continue;
        if ((ph[2] & 0xffffffu) != 0x000001u) /* TB_TYPE_PORT */
            continue;
        uint32_t cs4 = 0;
        if (bsp_acio_cfg_read(pd_port, 0, p, BSP_ACIO_CFG_PORT, 4, 1,
                              &cs4, 100) != 0)
            continue;
        if (!(cs4 & 0x80000000u)) /* ADP_CS_4_LCK */
            continue;
        cs4 &= ~0x80000000u;
        (void)bsp_acio_cfg_write(pd_port, 0, p, BSP_ACIO_CFG_PORT, 4, 1,
                                 &cs4, 100);
    }
    return 0;
}

int bsp_acio_write_cable_info(int pd_port, uint32_t cable_info) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -22;
    if (!g_acio_started[pd_port])
        return -19;
    uint32_t cap = 0;
    int rc = bsp_acio_find_vse_cap(pd_port, ACIO_CFG_VSE_APPLE, &cap);
    if (rc != 0) {
        klog("acio: Apple VSE cap not found port=%d rc=%d\n", pd_port, rc);
        return rc;
    }
    rc = bsp_acio_unlock_ports(pd_port);
    if (rc != 0)
        klog("acio: unlock ports failed port=%d rc=%d\n", pd_port, rc);
    uint32_t val = cable_info;
    rc = bsp_acio_cfg_write(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH,
                            cap + ACIO_CFG_VSE_CABLE_INFO, 1, &val, 100);
    if (rc != 0) {
        klog("acio: VSE cable info write failed port=%d rc=%d\n", pd_port, rc);
        return rc;
    }
    g_acio_cable_info[pd_port] = cable_info;
    klog("acio: cable info 0x%x written port=%d cap=0x%x\n",
         cable_info, pd_port, cap);
    return 0;
}


static uint8_t g_acio_link_state[BSP_USBPD_PORTS][64];
static uint8_t g_acio_link_seen[BSP_USBPD_PORTS][64];
static uint8_t g_acio_poll_ready[BSP_USBPD_PORTS];
#define BSP_ACIO_MAX_CHILD_ENTRIES 32
struct acio_child_state {
    uint64_t port_route;
    uint8_t port;
    uint8_t link_up;
};
static struct acio_child_state
        g_acio_child[BSP_USBPD_PORTS][BSP_ACIO_MAX_CHILD_ENTRIES];
static uint8_t g_acio_child_count[BSP_USBPD_PORTS];

static int acio_port_find_cap(int pd_port, uint32_t port, uint8_t first_cap,
        uint32_t cap_id) {
    uint32_t off = first_cap;
    for (int i = 0; i < 64 && off != 0; i++) {
        if (off >= 0x1fffu)
            return -1;
        uint32_t w = 0;
        if (bsp_acio_cfg_read(pd_port, 0, port, BSP_ACIO_CFG_PORT, off, 1,
                              &w, 100) != 0)
            return -1;
        uint32_t id = (w >> 8) & 0xffu;
        if (id == cap_id)
            return (int)off;
        uint32_t next = w & 0xffu;
        if (id == 5u && ((w >> 24) & 0xffu) == 0u) {
            uint32_t w2 = 0;
            if (bsp_acio_cfg_read(pd_port, 0, port, BSP_ACIO_CFG_PORT,
                                  off + 1, 1, &w2, 100) != 0)
                return -1;
            next = w2 & 0xffffu;
        }
        if (next >= 0xffffu)
            break;
        off = next;
    }
    return -1;
}

static void acio_switch_read_tmu(int pd_port, uint64_t route,
        struct bsp_acio_switch_info* sw) {
    sw->tmu_present = 0;
    sw->tmu_ucap = 0;
    sw->tmu_freq_window = 0;
    sw->tmu_ts_interval = 0;
    if (!sw->cap_tmu)
        return;
    uint32_t w0 = 0, w3 = 0;
    if (bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                          sw->cap_tmu, 1, &w0, 100) != 0)
        return;
    if (bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                          sw->cap_tmu + 3u, 1, &w3, 100) != 0)
        w3 = 0;
    sw->tmu_present = 1;
    sw->tmu_ucap = (uint8_t)((w0 >> 30) & 1u);
    sw->tmu_freq_window = (uint16_t)((w0 >> 16) & 0x7ffu);
    sw->tmu_ts_interval = (uint16_t)((w3 >> 16) & 0xffffu);
}

static void acio_port_read_time1(int pd_port, uint64_t route,
        struct bsp_acio_port_info* pi, uint8_t first_cap) {
    pi->cap_time1 = 0;
    pi->tmu_port_has = 0;
    pi->tmu_port_udm = 0;
    pi->tmu_adp_cs3 = pi->tmu_adp_cs8 = pi->tmu_adp_cs9 = 0;
    if (!pi->type || first_cap == 0)
        return;
    int cap = acio_port_find_cap(pd_port, pi->port, first_cap, 3u);
    if (cap <= 0 || cap >= 0x100)
        return;
    pi->cap_time1 = (uint8_t)cap;
    uint32_t cs3 = 0, cs8 = 0, cs9 = 0;
    if (bsp_acio_cfg_read(pd_port, route, pi->port, BSP_ACIO_CFG_PORT,
                          pi->cap_time1 + 3u, 1, &cs3, 100) != 0)
        return;
    if (bsp_acio_cfg_read(pd_port, route, pi->port, BSP_ACIO_CFG_PORT,
                          pi->cap_time1 + 8u, 1, &cs8, 100) != 0)
        cs8 = 0;
    if (bsp_acio_cfg_read(pd_port, route, pi->port, BSP_ACIO_CFG_PORT,
                          pi->cap_time1 + 9u, 1, &cs9, 100) != 0)
        cs9 = 0;
    pi->tmu_port_has = 1;
    pi->tmu_adp_cs3 = cs3;
    pi->tmu_adp_cs8 = cs8;
    pi->tmu_adp_cs9 = cs9;
    pi->tmu_port_udm = (uint8_t)((cs3 >> 29) & 1u);
}

static void acio_port_decode_link(struct bsp_acio_port_info* pi,
        const uint32_t phy[2]) {
    pi->supported_width = (uint8_t)((phy[0] >> 20) & 0x3fu);
    pi->supported_speed = (uint8_t)((phy[0] >> 16) & 0xfu);
    pi->target_width = (uint8_t)((phy[1] >> 4) & 3u);
    pi->link_width = (uint8_t)((phy[1] >> 20) & 0x3fu);
    pi->current_speed_code = (uint8_t)((phy[1] >> 16) & 0xfu);
    pi->link_speed_gbps = pi->current_speed_code == 2u ? 40 :
            (pi->current_speed_code == 4u ? 20 : 10);
    pi->link_gen = pi->link_speed_gbps == 40 ? 4 :
            (pi->link_speed_gbps == 20 ? 3 : 2);
    pi->link_bonded = (uint8_t)((pi->link_width & 0x0eu) != 0);
}

static void acio_pair_dual_ports(struct bsp_acio_port_info* ports,
        uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        struct bsp_acio_port_info* pi = &ports[i];
        if (pi->type != BSP_ACIO_PORT_TYPE_PORT || pi->dual_port)
            continue;
        if (i + 1 >= count)
            continue;
        struct bsp_acio_port_info* nxt = &ports[i + 1];
        if (nxt->type != BSP_ACIO_PORT_TYPE_PORT || nxt->dual_port ||
                nxt->port != pi->port + 1)
            continue;
        pi->link_nr = 0;
        pi->dual_port = nxt->port;
        nxt->link_nr = 1;
        nxt->dual_port = pi->port;
    }
}

static int acio_lane_read(int pd_port, uint64_t route, uint32_t port,
        uint8_t cap_phy, uint32_t* val) {
    return bsp_acio_cfg_read(pd_port, route, port, BSP_ACIO_CFG_PORT,
            (uint32_t)cap_phy + 1u, 1, val, 100);
}

static int acio_lane_write(int pd_port, uint64_t route, uint32_t port,
        uint8_t cap_phy, uint32_t val) {
    return bsp_acio_cfg_write(pd_port, route, port, BSP_ACIO_CFG_PORT,
            (uint32_t)cap_phy + 1u, 1, &val, 100);
}

static int acio_lane_set_target_width(int pd_port, uint64_t route,
        uint32_t port, uint8_t cap_phy, uint32_t width_field) {
    uint32_t val = 0;
    if (acio_lane_read(pd_port, route, port, cap_phy, &val) != 0)
        return -1;
    val &= ~(3u << 4);
    val |= (width_field & 3u) << 4;
    return acio_lane_write(pd_port, route, port, cap_phy, val) == 0 ? 0 : -1;
}

static int acio_lane_set_bonding(int pd_port, uint64_t route,
        uint32_t port, uint8_t cap_phy, int enable) {
    uint32_t val = 0;
    if (acio_lane_read(pd_port, route, port, cap_phy, &val) != 0)
        return -1;
    if (enable)
        val |= (1u << 15);
    else
        val &= ~(1u << 15);
    return acio_lane_write(pd_port, route, port, cap_phy, val) == 0 ? 0 : -1;
}

int bsp_acio_port_lane_bonding_enable(int pd_port, uint64_t route,
        uint32_t port0, uint8_t cap_phy0,
        uint32_t port1, uint8_t cap_phy1, int port0_is_upstream) {
    if (!cap_phy0 || !cap_phy1)
        return -22;
    uint32_t v0 = 0, v1 = 0;
    if (acio_lane_read(pd_port, route, port0, cap_phy0, &v0) != 0 ||
            acio_lane_read(pd_port, route, port1, cap_phy1, &v1) != 0)
        return -5;
    uint32_t w0 = (v0 >> 20) & 0x3fu;
    uint32_t w1 = (v1 >> 20) & 0x3fu;
    if (w0 == BSP_ACIO_LINK_WIDTH_SINGLE &&
            acio_lane_set_target_width(pd_port, route, port0, cap_phy0, 3) != 0)
        return -5;
    if (w1 == BSP_ACIO_LINK_WIDTH_SINGLE &&
            acio_lane_set_target_width(pd_port, route, port1, cap_phy1, 3) != 0) {
        if (w0 == BSP_ACIO_LINK_WIDTH_SINGLE)
            (void)acio_lane_set_target_width(pd_port, route, port0, cap_phy0, 1);
        return -5;
    }
    if (w1 == BSP_ACIO_LINK_WIDTH_SINGLE && !port0_is_upstream) {
        if (acio_lane_set_bonding(pd_port, route, port0, cap_phy0, 1) != 0) {
            if (w1 == BSP_ACIO_LINK_WIDTH_SINGLE)
                (void)acio_lane_set_target_width(pd_port, route, port1, cap_phy1, 1);
            if (w0 == BSP_ACIO_LINK_WIDTH_SINGLE)
                (void)acio_lane_set_target_width(pd_port, route, port0, cap_phy0, 1);
            return -5;
        }
    }
    return 0;
}

int bsp_acio_port_lane_bonding_disable(int pd_port, uint64_t route,
        uint32_t port0, uint8_t cap_phy0,
        uint32_t port1, uint8_t cap_phy1) {
    if (!cap_phy0 || !cap_phy1)
        return -22;
    (void)acio_lane_set_bonding(pd_port, route, port0, cap_phy0, 0);
    (void)acio_lane_set_target_width(pd_port, route, port1, cap_phy1, 1);
    (void)acio_lane_set_target_width(pd_port, route, port0, cap_phy0, 1);
    return 0;
}

static void acio_switch_tmu_mode(struct bsp_acio_switch_info* sw,
        const struct bsp_acio_port_info* ports, uint8_t count) {
    sw->tmu_mode = BSP_ACIO_TMU_MODE_OFF;
    if (!sw->tmu_present)
        return;
    uint16_t rate = sw->tmu_ts_interval;
    if (sw->route == 0) {
        if (rate)
            sw->tmu_mode = BSP_ACIO_TMU_MODE_HIFI_BI;
        return;
    }
    const struct bsp_acio_port_info* up = NULL;
    for (uint8_t i = 0; i < count; i++) {
        if (ports[i].port == sw->upstream_port) {
            up = &ports[i];
            break;
        }
    }
    uint32_t usb4_ver = (sw->tb_version >> 5) & 7u;
    int enhanced = usb4_ver > 1u;
    if (up && enhanced && (up->tmu_adp_cs8 & (1u << 15))) {
        sw->tmu_mode = BSP_ACIO_TMU_MODE_MEDRES_ENHANCED_UNI;
    } else if (up && sw->tmu_ucap && up->tmu_port_udm) {
        if (rate == 1000)
            sw->tmu_mode = BSP_ACIO_TMU_MODE_LOWRES;
        else if (rate == 16)
            sw->tmu_mode = BSP_ACIO_TMU_MODE_HIFI_UNI;
    } else if (rate) {
        sw->tmu_mode = BSP_ACIO_TMU_MODE_HIFI_BI;
    }
}

static int acio_scan_switch_ports(int pd_port, uint64_t route,
        struct bsp_acio_switch_info* sw, struct bsp_acio_port_info* ports,
        uint8_t max_ports, uint8_t* out_count) {
    uint32_t hdr[5] = {0, 0, 0, 0, 0};
    struct bsp_acio_cfg_result res = bsp_acio_cfg_read_raw(pd_port, route, 0,
            BSP_ACIO_CFG_SWITCH, 0, 5, hdr, 100);
    int rc = acio_cfg_result_err(&res);
    if (rc != 0)
        return rc;
    memset(sw, 0, sizeof(*sw));
    sw->vendor_id = (uint16_t)(hdr[0] & 0xffffu);
    sw->device_id = (uint16_t)(hdr[0] >> 16);
    sw->first_cap_offset = (uint8_t)(hdr[1] & 0xffu);
    sw->upstream_port = (uint8_t)((hdr[1] >> 8) & 0x3fu);
    sw->max_port = (uint8_t)((hdr[1] >> 14) & 0x3fu);
    sw->depth = (uint8_t)((hdr[1] >> 20) & 0x7u);
    sw->revision = (uint8_t)((hdr[1] >> 24) & 0xffu);
    uint32_t route_hi = hdr[3] & 0x7fffffffu;
    sw->enabled = (uint8_t)((hdr[3] >> 31) & 1u);
    sw->route = ((uint64_t)route_hi << 32) | hdr[2];
    sw->plug_events_delay = (uint8_t)(hdr[4] & 0xffu);
    sw->cmuv = (uint8_t)((hdr[4] >> 8) & 0xffu);
    sw->tb_version = (uint8_t)((hdr[4] >> 24) & 0xffu);
    sw->response_port = res.response_port;

    uint32_t cap_off = sw->first_cap_offset;
    for (int ci = 0; ci < 64 && cap_off != 0 && cap_off < 0x1fffu; ci++) {
        uint32_t ch[2] = {0, 0};
        if (bsp_acio_cfg_read(pd_port, route, 0, BSP_ACIO_CFG_SWITCH,
                              cap_off, 2, ch, 100) != 0)
            break;
        uint32_t cid = (ch[0] >> 8) & 0xffu;
        uint32_t next = ch[0] & 0xffu;
        if (cid == 3u) {
            if (!sw->cap_tmu)
                sw->cap_tmu = (uint16_t)cap_off;
        } else if (cid == 5u) {
            uint32_t vsec = (ch[0] >> 16) & 0xffu;
            uint32_t clen = (ch[0] >> 24) & 0xffu;
            if (clen == 0u)
                next = ch[1] & 0xffffu;
            switch (vsec) {
            case 0u: if (!sw->cap_apple_vse) sw->cap_apple_vse = (uint16_t)cap_off; break;
            case 1u: if (!sw->cap_plug_events) sw->cap_plug_events = (uint16_t)cap_off; break;
            case 3u: if (!sw->cap_time2) sw->cap_time2 = (uint16_t)cap_off; break;
            case 4u: if (!sw->cap_lp) sw->cap_lp = (uint16_t)cap_off; break;
            case 6u: if (!sw->cap_lc) sw->cap_lc = (uint16_t)cap_off; break;
            default: break;
            }
        } else {
            break;
        }
        if (next >= 0xffffu)
            next = 0;
        cap_off = next;
    }

    acio_switch_read_tmu(pd_port, route, sw);

    uint8_t count = 0;
    uint32_t maxp = sw->max_port;
    if (maxp > max_ports)
        maxp = max_ports;
    if (maxp > 63u)
        maxp = 63u;
    for (uint32_t p = 1; p <= maxp; p++) {
        uint32_t ph[8] = {0,0,0,0,0,0,0,0};
        res = bsp_acio_cfg_read_raw(pd_port, route, p, BSP_ACIO_CFG_PORT,
                                    0, 8, ph, 100);
        if (acio_cfg_result_err(&res) != 0)
            continue;
        struct bsp_acio_port_info* pi = &ports[count];
        memset(pi, 0, sizeof(*pi));
        pi->port = (uint8_t)p;
        pi->type = ph[2] & 0xffffffu;
        pi->tb_version = (uint8_t)((ph[2] >> 24) & 0xffu);
        pi->revision = (uint8_t)((ph[1] >> 24) & 0xffu);
        pi->nfc_credits = ph[4] & 0x3ffu;
        pi->total_buffers = (ph[4] >> 20) & 0x3ffu;
        pi->max_in_hop = (uint16_t)(ph[5] & 0x7ffu);
        pi->max_out_hop = (uint16_t)((ph[5] >> 11) & 0x7ffu);
        uint8_t first_cap = (uint8_t)(ph[1] & 0xffu);
        int cap;
        if (pi->type == BSP_ACIO_PORT_TYPE_PORT) {
            cap = acio_port_find_cap(pd_port, p, first_cap, 1u);
            if (cap > 0)
                pi->cap_phy = (uint8_t)cap;
            cap = acio_port_find_cap(pd_port, p, first_cap, 6u);
            if (cap > 0)
                pi->cap_usb4 = (uint8_t)cap;
            if (pi->cap_phy) {
                uint32_t phy[2] = {0, 0};
                if (bsp_acio_cfg_read(pd_port, route, p, BSP_ACIO_CFG_PORT,
                                      pi->cap_phy, 2, phy, 100) == 0) {
                    pi->disabled = (uint8_t)((phy[1] >> 14) & 1u);
                    pi->phy_state = (uint8_t)((phy[1] >> 26) & 0xfu);
                    pi->link_up = (uint8_t)(!pi->disabled &&
                            pi->phy_state >= 2u && pi->phy_state <= 6u);
                    acio_port_decode_link(pi, phy);
                }
            }
            if (pi->link_up) {
                u32 d = sw->depth;
                pi->child_route = sw->route | ((uint64_t)p << (d * 8u));
            }
        } else {
            cap = acio_port_find_cap(pd_port, p, first_cap, 4u);
            if (cap > 0)
                pi->cap_adap = (uint8_t)cap;
        }
        acio_port_read_time1(pd_port, route, pi, first_cap);
        count++;
    }
    acio_pair_dual_ports(ports, count);
    acio_switch_tmu_mode(sw, ports, count);
    *out_count = count;
    return 0;
}

int bsp_acio_scan_topology(int pd_port, struct bsp_acio_topology* topo) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS || !topo)
        return -22;
    memset(topo, 0, sizeof(*topo));
    if (!g_acio_started[pd_port])
        return -19;
    uint32_t hdr[5] = {0, 0, 0, 0, 0};
    struct bsp_acio_cfg_result res = bsp_acio_cfg_read_raw(pd_port, 0, 0,
            BSP_ACIO_CFG_SWITCH, 0, 5, hdr, 100);
    int rc = acio_cfg_result_err(&res);
    if (rc != 0)
        return rc;
    struct bsp_acio_switch_info* sw = &topo->root;
    sw->vendor_id = (uint16_t)(hdr[0] & 0xffffu);
    sw->device_id = (uint16_t)(hdr[0] >> 16);
    sw->first_cap_offset = (uint8_t)(hdr[1] & 0xffu);
    sw->upstream_port = (uint8_t)((hdr[1] >> 8) & 0x3fu);
    sw->max_port = (uint8_t)((hdr[1] >> 14) & 0x3fu);
    sw->depth = (uint8_t)((hdr[1] >> 20) & 0x7u);
    sw->revision = (uint8_t)((hdr[1] >> 24) & 0xffu);
    uint32_t route_hi = hdr[3] & 0x7fffffffu;
    sw->enabled = (uint8_t)((hdr[3] >> 31) & 1u);
    sw->route = ((uint64_t)route_hi << 32) | hdr[2];
    sw->plug_events_delay = (uint8_t)(hdr[4] & 0xffu);
    sw->cmuv = (uint8_t)((hdr[4] >> 8) & 0xffu);
    sw->tb_version = (uint8_t)((hdr[4] >> 24) & 0xffu);
    sw->response_port = res.response_port;

    /* Walk switch capabilities: basic TMU (3) and VSE capabilities (5). */
    uint32_t cap_off = sw->first_cap_offset;
    for (int ci = 0; ci < 64 && cap_off != 0 && cap_off < 0x1fffu; ci++) {
        uint32_t ch[2] = {0, 0};
        if (bsp_acio_cfg_read(pd_port, 0, 0, BSP_ACIO_CFG_SWITCH,
                              cap_off, 2, ch, 100) != 0)
            break;
        uint32_t cid = (ch[0] >> 8) & 0xffu;
        uint32_t next = ch[0] & 0xffu;
        if (cid == 3u) {
            if (!sw->cap_tmu)
                sw->cap_tmu = (uint16_t)cap_off;
        } else if (cid == 5u) {
            uint32_t vsec = (ch[0] >> 16) & 0xffu;
            uint32_t clen = (ch[0] >> 24) & 0xffu;
            if (clen == 0u)
                next = ch[1] & 0xffffu;
            switch (vsec) {
            case 0u: if (!sw->cap_apple_vse) sw->cap_apple_vse = (uint16_t)cap_off; break;
            case 1u: if (!sw->cap_plug_events) sw->cap_plug_events = (uint16_t)cap_off; break;
            case 3u: if (!sw->cap_time2) sw->cap_time2 = (uint16_t)cap_off; break;
            case 4u: if (!sw->cap_lp) sw->cap_lp = (uint16_t)cap_off; break;
            case 6u: if (!sw->cap_lc) sw->cap_lc = (uint16_t)cap_off; break;
            default: break;
            }
        } else {
            break;
        }
        if (next >= 0xffffu)
            next = 0;
        cap_off = next;
    }

    acio_switch_read_tmu(pd_port, 0, sw);

    uint32_t max_port = sw->max_port;
    if (max_port > 63u)
        max_port = 63u;
    for (uint32_t p = 1; p <= max_port &&
                        topo->port_count < BSP_ACIO_MAX_PORTS; p++) {
        uint32_t ph[8] = {0,0,0,0,0,0,0,0};
        res = bsp_acio_cfg_read_raw(pd_port, 0, p, BSP_ACIO_CFG_PORT, 0, 8,
                                    ph, 100);
        if (acio_cfg_result_err(&res) != 0)
            continue;
        struct bsp_acio_port_info* pi = &topo->ports[topo->port_count];
        memset(pi, 0, sizeof(*pi));
        pi->port = (uint8_t)p;
        pi->type = ph[2] & 0xffffffu;
        pi->tb_version = (uint8_t)((ph[2] >> 24) & 0xffu);
        pi->revision = (uint8_t)((ph[1] >> 24) & 0xffu);
        pi->nfc_credits = ph[4] & 0x3ffu;
        pi->total_buffers = (ph[4] >> 20) & 0x3ffu;
        pi->max_in_hop = (uint16_t)(ph[5] & 0x7ffu);
        pi->max_out_hop = (uint16_t)((ph[5] >> 11) & 0x7ffu);
        uint8_t first_cap = (uint8_t)(ph[1] & 0xffu);
        int cap;
        if (pi->type == BSP_ACIO_PORT_TYPE_PORT) {
            cap = acio_port_find_cap(pd_port, p, first_cap, 1u);
            if (cap > 0)
                pi->cap_phy = (uint8_t)cap;
            cap = acio_port_find_cap(pd_port, p, first_cap, 6u);
            if (cap > 0)
                pi->cap_usb4 = (uint8_t)cap;
            if (pi->cap_phy) {
                uint32_t phy[2] = {0, 0};
                if (bsp_acio_cfg_read(pd_port, 0, p, BSP_ACIO_CFG_PORT,
                                      pi->cap_phy, 2, phy, 100) == 0) {
                    pi->disabled = (uint8_t)((phy[1] >> 14) & 1u);
                    pi->phy_state = (uint8_t)((phy[1] >> 26) & 0xfu);
                    pi->link_up = (uint8_t)(!pi->disabled &&
                            pi->phy_state >= 2u && pi->phy_state <= 6u);
                    acio_port_decode_link(pi, phy);
                }
            }
            if (pi->link_up) {
                uint32_t depth = sw->depth;
                pi->child_route = sw->route |
                        ((uint64_t)p << (depth * 8u));
            }
        } else {
            cap = acio_port_find_cap(pd_port, p, first_cap, 4u);
            if (cap > 0)
                pi->cap_adap = (uint8_t)cap;
        }
        acio_port_read_time1(pd_port, 0, pi, first_cap);
        topo->port_count++;
    }
    acio_pair_dual_ports(topo->ports, topo->port_count);
    acio_switch_tmu_mode(sw, topo->ports, topo->port_count);

    /* Downstream routers: follow link-up root ports by child_route. */
    for (uint8_t i = 0; i < topo->port_count && topo->router_count < BSP_ACIO_MAX_ROUTERS; i++) {
        const struct bsp_acio_port_info* pi = &topo->ports[i];
        if (!pi->link_up || pi->type != BSP_ACIO_PORT_TYPE_PORT ||
                pi->child_route == 0)
            continue;
        struct bsp_acio_router* r = &topo->routers[topo->router_count];
        memset(r, 0, sizeof(*r));
        r->parent_port = pi->port;
        if (acio_scan_switch_ports(pd_port, pi->child_route, &r->sw,
                    r->ports, BSP_ACIO_MAX_CHILD_PORTS,
                    &r->port_count) == 0) {
            r->drom_valid = (bsp_acio_usb4_drom_info(pd_port,
                    r->sw.route, &r->drom) == 0);
            topo->router_count++;
        }
    }
    for (uint8_t ri = 0; ri < topo->router_count &&
                            topo->router_count < BSP_ACIO_MAX_ROUTERS; ri++) {
        struct bsp_acio_router* parent = &topo->routers[ri];
        for (uint8_t i = 0; i < parent->port_count &&
                topo->router_count < BSP_ACIO_MAX_ROUTERS; i++) {
            const struct bsp_acio_port_info* pi = &parent->ports[i];
            if (!pi->link_up || pi->type != BSP_ACIO_PORT_TYPE_PORT ||
                    pi->child_route == 0)
                continue;
            struct bsp_acio_router* r = &topo->routers[topo->router_count];
            memset(r, 0, sizeof(*r));
            r->parent_port = pi->port;
            if (acio_scan_switch_ports(pd_port, pi->child_route, &r->sw,
                        r->ports, BSP_ACIO_MAX_CHILD_PORTS,
                        &r->port_count) == 0) {
                r->drom_valid = (bsp_acio_usb4_drom_info(pd_port,
                        r->sw.route, &r->drom) == 0);
                topo->router_count++;
            }
        }
    }
    return 0;
}

static int acio_poll_children(int pd_port, const struct bsp_acio_topology* topo,
        int init) {
    if (init) {
        memset(g_acio_child[pd_port], 0, sizeof(g_acio_child[pd_port]));
        g_acio_child_count[pd_port] = 0;
    }
    int changes = 0;
    for (uint8_t ri = 0; ri < topo->router_count; ri++) {
        const struct bsp_acio_router* r = &topo->routers[ri];
        for (uint8_t i = 0; i < r->port_count; i++) {
            const struct bsp_acio_port_info* pi = &r->ports[i];
            uint64_t pr = r->sw.route |
                    ((uint64_t)pi->port << (r->sw.depth * 8u));
            int idx = -1;
            for (uint8_t j = 0; j < g_acio_child_count[pd_port]; j++) {
                if (g_acio_child[pd_port][j].port_route == pr) {
                    idx = (int)j;
                    break;
                }
            }
            if (idx < 0) {
                if (init) {
                    if (g_acio_child_count[pd_port] >= BSP_ACIO_MAX_CHILD_ENTRIES)
                        continue;
                    struct acio_child_state* cs =
                            &g_acio_child[pd_port][g_acio_child_count[pd_port]++];
                    cs->port_route = pr;
                    cs->port = pi->port;
                    cs->link_up = pi->link_up;
                } else {
                    if (g_acio_child_count[pd_port] >= BSP_ACIO_MAX_CHILD_ENTRIES)
                        continue;
                    struct acio_child_state* cs =
                            &g_acio_child[pd_port][g_acio_child_count[pd_port]++];
                    cs->port_route = pr;
                    cs->port = pi->port;
                    cs->link_up = pi->link_up;
                    if (pi->link_up) {
                        klog("acio: router%u port %u appeared type=%06x link=1 state=%u route=%llx\n",
                             ri, pi->port, pi->type, pi->phy_state,
                             (unsigned long long)pr);
                    }
                    changes++;
                }
                continue;
            }
            if (init)
                continue;
            if (g_acio_child[pd_port][idx].link_up != pi->link_up) {
                klog("acio: router%u port %u link %u -> %u type=%06x state=%u route=%llx\n",
                     ri, pi->port, g_acio_child[pd_port][idx].link_up,
                     pi->link_up, pi->type, pi->phy_state,
                     (unsigned long long)pr);
                g_acio_child[pd_port][idx].link_up = pi->link_up;
                changes++;
            }
        }
    }
    return changes;
}

int bsp_acio_poll_hotplug(int pd_port) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -22;
    if (!g_acio_started[pd_port])
        return -19;
    struct bsp_acio_topology topo;
    int rc = bsp_acio_scan_topology(pd_port, &topo);
    if (rc != 0)
        return rc;
    int changes = 0;
    if (!g_acio_poll_ready[pd_port]) {
        memset(g_acio_link_state[pd_port], 0, 64);
        memset(g_acio_link_seen[pd_port], 0, 64);
        for (uint8_t i = 0; i < topo.port_count; i++) {
            const struct bsp_acio_port_info* pi = &topo.ports[i];
            if (pi->port < 64) {
                g_acio_link_state[pd_port][pi->port] = pi->link_up;
                g_acio_link_seen[pd_port][pi->port] = 1;
            }
        }
        g_acio_poll_ready[pd_port] = 1;
        klog("acio: router %04x:%04x tbver=%u rev=%u max_port=%u depth=%u ports=%u caps tmu=%x pe=%x t2=%x lc=%x lp=%x avse=%x tmu_ucap=%u tmu_ts=%u tmu_fw=%u tmu_mode=%u\n",
             topo.root.vendor_id, topo.root.device_id, topo.root.tb_version,
             topo.root.revision, topo.root.max_port, topo.root.depth,
             topo.port_count, topo.root.cap_tmu, topo.root.cap_plug_events,
             topo.root.cap_time2, topo.root.cap_lc, topo.root.cap_lp,
             topo.root.cap_apple_vse, topo.root.tmu_ucap,
             topo.root.tmu_ts_interval, topo.root.tmu_freq_window,
             topo.root.tmu_mode);
        for (uint8_t i = 0; i < topo.port_count; i++) {
            const struct bsp_acio_port_info* pi = &topo.ports[i];
            klog("acio: port %u type=%06x link=%u phy_state=%u caps=%u/%u/%u/%u route=%llx dual=%u ln=%u tmu_udm=%u speed=%uG gen=%u width=%x tw=%x sw=%x bond=%u\n",
                 pi->port, pi->type, pi->link_up, pi->phy_state,
                 pi->cap_phy, pi->cap_usb4, pi->cap_adap, pi->cap_time1,
                 (unsigned long long)pi->child_route, pi->dual_port,
                 pi->link_nr, pi->tmu_port_udm, pi->link_speed_gbps,
                 pi->link_gen, pi->link_width, pi->target_width,
                 pi->supported_width, pi->link_bonded);
        }
        for (uint8_t ri = 0; ri < topo.router_count; ri++) {
            const struct bsp_acio_router* r = &topo.routers[ri];
            klog("acio: router%u parent_port=%u route=%llx %04x:%04x tbver=%u rev=%u depth=%u max_port=%u ports=%u caps tmu=%x avse=%x tmu_ucap=%u tmu_ts=%u tmu_mode=%u\n",
                 ri, r->parent_port, (unsigned long long)r->sw.route,
                 r->sw.vendor_id, r->sw.device_id, r->sw.tb_version,
                 r->sw.revision, r->sw.depth, r->sw.max_port,
                 r->port_count, r->sw.cap_tmu, r->sw.cap_apple_vse,
                 r->sw.tmu_ucap, r->sw.tmu_ts_interval, r->sw.tmu_mode);
            if (r->drom_valid) {
                klog("acio: router%u drom uid=%llx rev=%u crc8=%u crc32=%u vendor=\"%s\" device=\"%s\" ports=%u max_port=%u\n",
                     ri, (unsigned long long)r->drom.uid,
                     r->drom.revision, r->drom.crc8_ok, r->drom.crc32_ok,
                     r->drom.vendor, r->drom.device,
                     r->drom.port_entries, r->drom.max_port_index);
            }
            for (uint8_t i = 0; i < r->port_count; i++) {
                const struct bsp_acio_port_info* pi = &r->ports[i];
                klog("acio: router%u port %u type=%06x link=%u phy_state=%u route=%llx dual=%u ln=%u speed=%uG gen=%u width=%x tw=%x sw=%x bond=%u\n",
                     ri, pi->port, pi->type, pi->link_up, pi->phy_state,
                     (unsigned long long)pi->child_route, pi->dual_port,
                     pi->link_nr, pi->link_speed_gbps, pi->link_gen,
                     pi->link_width, pi->target_width, pi->supported_width,
                     pi->link_bonded);
            }
        }
        (void)acio_poll_children(pd_port, &topo, 1);
        return 0;
    }
    for (uint8_t i = 0; i < topo.port_count; i++) {
        const struct bsp_acio_port_info* pi = &topo.ports[i];
        if (pi->port >= 64)
            continue;
        uint8_t p = pi->port;
        if (!g_acio_link_seen[pd_port][p]) {
            g_acio_link_seen[pd_port][p] = 1;
            g_acio_link_state[pd_port][p] = pi->link_up;
            klog("acio: port %u appeared type=%06x link=%u state=%u\n",
                 p, pi->type, pi->link_up, pi->phy_state);
            changes++;
            continue;
        }
        if (g_acio_link_state[pd_port][p] != pi->link_up) {
            klog("acio: port %u link %u -> %u state=%u route=%llx\n",
                 p, g_acio_link_state[pd_port][p], pi->link_up,
                 pi->phy_state, (unsigned long long)pi->child_route);
            g_acio_link_state[pd_port][p] = pi->link_up;
            changes++;
        }
    }
    changes += acio_poll_children(pd_port, &topo, 0);
    return changes;
}

static int acio_start_common(int pd_port, int phy_tb_ready,
        uint32_t forced_cable_info, int force) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -1;
    if (g_acio_started[pd_port])
        return 0;
    if (!phy_tb_ready) {
        printf("acio: refusing start, Type-C PHY TB/USB4 mode not configured\n");
        return -2;
    }
    if (force) {
        g_acio_cable_info[pd_port] = forced_cable_info;
    } else {
        if (bsp_usbpd_init() != 0)
            return -3;
        bsp_usbpd_port_t st;
        memset(&st, 0, sizeof(st));
        if (bsp_usbpd_probe(pd_port, &st) != 0 || !st.ok)
            return -3;
        if (!(st.data_status & (BSP_USBPD_DATA_USB4 | BSP_USBPD_DATA_TBT))) {
            printf("acio: PD port %d not in USB4/TBT mode\n", pd_port);
            return -4;
        }
        g_acio_cable_info[pd_port] = acio_compute_cable_info(&st);
    }
    int ret = 0;
    const struct acio_port_hw* hw = &acio_ports[pd_port];
    volatile uint8_t* pmgr = (volatile uint8_t*)m4_map_mmio(PMGR_PHYS, PMGR_SIZE);
    if (!pmgr)
        return -5;
    if (acio_pmgr_on(pmgr, hw->pd_common) != 0)
        goto fail_power;
    for (int i = 0; i < 4; i++) {
        if (acio_pmgr_on(pmgr, hw->pd[i]) != 0)
            goto fail_power;
    }
    if (acio_reset_deassert(hw->reset_id) != 0)
        goto fail_power;
    volatile uint8_t* rc = (volatile uint8_t*)m4_map_mmio(hw->rc_phys, ACIO_RC_SIZE);
    if (!rc)
        goto fail_power;
    asc_dev_t* asc = asc_init_phys(hw->mbox_phys, ACIO_MBOX_SIZE);
    if (!asc)
        goto fail_power;
    rtkit_dev_t* rtk = rtkit_init("acio", asc, NULL, NULL, NULL, true);
    if (!rtk) {
        asc_free(asc);
        goto fail_power;
    }
    rtkit_set_sram_range(rtk, hw->sram_phys, ACIO_SRAM_SIZE);
    rtkit_set_sram_iova_base(rtk, ACIO_SRAM_IOVA_BASE);
    rtkit_set_skip_cpu_start(rtk, true);
    rtkit_set_deadline(rtk, 10000000);
    if (!rtkit_boot(rtk)) {
        klog("acio: RTKit boot failed\n");
        ret = -6;
        goto fail_rtk;
    }
    /* T8132 keeps LSTX low and hands the pin to the router after RTKit boot. */
    write32((uintptr_t)(rc + ACIO_M3_CTRL_OFF), ACIO_LSTX_CTRL_ENABLE);
    __asm__ volatile("dsb sy" ::: "memory");
    u32 m3stat = 0;
    int ready = 0;
    for (int i = 0; i < 5000; i++) {
        m3stat = read32((uintptr_t)(rc + ACIO_M3_STAT_OFF));
        if (m3stat & ACIO_M3_STAT_CODE_VALID) {
            klog("acio: M3 firmware assert code=0x%06x stat=0x%08x\n",
                 m3stat & ACIO_M3_STAT_CODE, m3stat);
            ret = -7;
            goto fail_rtk;
        }
        if (((m3stat & ACIO_M3_STAT_STATE) >> 24) == ACIO_M3_STAT_READY) {
            ready = 1;
            break;
        }
        usleep(100);
    }
    if (!ready) {
        klog("acio: M3 firmware not ready stat=0x%08x\n", m3stat);
        ret = -7;
        goto fail_rtk;
    }
    acio_apply_rc_tunables(rc);
    volatile uint8_t* nhi = (volatile uint8_t*)m4_map_mmio(hw->nhi_phys, 0x100000);
    if (!nhi) {
        ret = -8;
        goto fail_rtk;
    }
    volatile uint8_t* pdf = (volatile uint8_t*)m4_map_mmio(hw->pdf_phys, 0x30004);
    if (!pdf) {
        ret = -8;
        goto fail_rtk;
    }
    size_t nn = sizeof(acio_nhi_tunables) / sizeof(acio_nhi_tunables[0]);
    for (size_t i = 0; i < nn; i++) {
        uint32_t off = acio_nhi_tunables[i][0];
        if (off + 4 > 0x100000u)
            continue;
        volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(nhi + off);
        uint32_t old = *r;
        uint32_t nv = (old & ~acio_nhi_tunables[i][1]) | acio_nhi_tunables[i][2];
        if (nv != old) {
            *r = nv;
            __asm__ volatile("dsb sy" ::: "memory");
        }
    }
    u32 hops = read32((uintptr_t)nhi) & 0x3ffu;
    klog("acio: M3 RTKit ready port=%d NHI hop_count=%u\n", pd_port, hops);
    if (hops != 12) {
        ret = -9;
        goto fail_rtk;
    }
    const char* dpath = pd_port == 0 ? "/arm-io/dart-acio0" :
            (pd_port == 1 ? "/arm-io/dart-acio1" : "/arm-io/dart-acio3");
    dart_dev_t* dart = dart_init_adt(dpath, 0, 0, false);
    if (!dart) {
        ret = -10;
        goto fail_rtk;
    }
    for (u32 sid = 0; sid <= 0x0bu; sid++)
        (void)dart_add_stream(dart, sid);
    for (u32 sid = 0x10u; sid <= 0x1bu; sid++)
        (void)dart_add_stream(dart, sid);
    for (int hop = 0; hop < ACIO_NHI_RING_COUNT; hop++) {
        if (acio_nhi_ring_init(pd_port, nhi, pdf, dart, hop, 1) != 0 ||
            acio_nhi_ring_init(pd_port, nhi, pdf, dart, hop, 0) != 0) {
            acio_nhi_rings_free(pd_port, dart);
            ret = -11;
            goto fail_rtk;
        }
    }
    g_acio_dart[pd_port] = dart;
    g_acio_nhi[pd_port] = nhi;
    g_acio_pdf[pd_port] = pdf;
    g_acio_rtk[pd_port] = rtk;
    g_acio_asc[pd_port] = asc;
    g_acio_started[pd_port] = 1;
    int ci_rc = acio_ctl_ensure(pd_port);
    if (ci_rc == 0)
        ci_rc = acio_switch_enumerate(pd_port);
    if (ci_rc == 0)
        ci_rc = bsp_acio_write_cable_info(pd_port, g_acio_cable_info[pd_port]);
    if (ci_rc != 0) {
        klog("acio: host-router cable-info init failed port=%d rc=%d\n",
             pd_port, ci_rc);
        (void)bsp_acio_stop(pd_port);
        return ci_rc;
    }
    int prc = bsp_acio_poll_hotplug(pd_port);
    if (prc != 0)
        klog("acio: initial topology scan failed port=%d rc=%d\n", pd_port, prc);
    return 0;
fail_rtk:
    rtkit_free(rtk);
    asc_free(asc);
fail_power:
    for (int i = 3; i >= 0; i--)
        acio_pmgr_off(pmgr, hw->pd[i]);
    acio_pmgr_off(pmgr, hw->pd_common);
    return ret == 0 ? -8 : ret;
}

int bsp_acio_start(int pd_port, int phy_tb_ready) {
    return acio_start_common(pd_port, phy_tb_ready, 0, 0);
}

int bsp_acio_start_forced(int pd_port, int phy_tb_ready, uint32_t cable_info) {
    return acio_start_common(pd_port, phy_tb_ready, cable_info, 1);
}

int bsp_acio_nhi_tx_post(int pd_port, int hop, uint64_t phys, uint32_t len,
        uint8_t eof, uint8_t sof, int interrupt) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS ||
        hop < 0 || hop >= ACIO_NHI_RING_COUNT || len > 0xfffu)
        return -1;
    struct acio_nhi_ring* r = &g_acio_rings[pd_port][hop];
    volatile uint8_t* nhi = g_acio_nhi[pd_port];
    if (!nhi || !r->va || r->size == 0)
        return -2;
    if (hop == 0)
        acio_nhi_tx_reclaim(pd_port);
    if (((r->head + 1u) % r->size) == r->tail)
        return -3;
    struct acio_ring_desc* desc = (struct acio_ring_desc*)r->va;
    desc[r->head].phys = phys;
    desc[r->head].time = 0;
    desc[r->head].length = len;
    desc[r->head].eof = eof & 0xfu;
    desc[r->head].sof = sof & 0xfu;
    desc[r->head].flags = (ACIO_RING_DESC_POSTED |
            (interrupt ? ACIO_RING_DESC_INTERRUPT : 0)) & 0xfffu;
    __asm__ volatile("dsb sy" ::: "memory");
    r->head = (r->head + 1u) % r->size;
    u32 base_off = ACIO_NHI_TX_DESC_BASE + (u32)hop * ACIO_NHI_RING_STRIDE;
    write32((uintptr_t)(nhi + base_off + 8), r->head << 16);
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

int bsp_acio_nhi_rx_post(int pd_port, int hop, uint64_t phys) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS ||
        hop < 0 || hop >= ACIO_NHI_RING_COUNT)
        return -1;
    int idx = ACIO_NHI_RING_COUNT + hop;
    struct acio_nhi_ring* r = &g_acio_rings[pd_port][idx];
    volatile uint8_t* nhi = g_acio_nhi[pd_port];
    if (!nhi || !r->va || r->size == 0)
        return -2;
    if (((r->head + 1u) % r->size) == r->tail)
        return -3;
    struct acio_ring_desc* desc = (struct acio_ring_desc*)r->va;
    desc[r->head].phys = phys;
    desc[r->head].time = 0;
    desc[r->head].length = 0;
    desc[r->head].eof = 0;
    desc[r->head].sof = 0;
    desc[r->head].flags = ACIO_RING_DESC_POSTED;
    __asm__ volatile("dsb sy" ::: "memory");
    r->head = (r->head + 1u) % r->size;
    u32 base_off = ACIO_NHI_RX_DESC_BASE + (u32)hop * ACIO_NHI_RING_STRIDE;
    write32((uintptr_t)(nhi + base_off + 8), r->head);
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

int bsp_acio_nhi_rx_reclaim(int pd_port, int hop, uint64_t* phys,
        uint32_t* len, uint8_t* eof, uint8_t* sof, uint32_t* flags) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS ||
        hop < 0 || hop >= ACIO_NHI_RING_COUNT)
        return -1;
    int idx = ACIO_NHI_RING_COUNT + hop;
    struct acio_nhi_ring* r = &g_acio_rings[pd_port][idx];
    volatile uint8_t* nhi = g_acio_nhi[pd_port];
    if (!nhi || !r->va || r->size == 0)
        return -2;
    if (r->head == r->tail)
        return 0;
    struct acio_ring_desc* desc = (struct acio_ring_desc*)r->va;
    struct acio_ring_desc* d = &desc[r->tail];
    if (!(d->flags & ACIO_RING_DESC_COMPLETED))
        return 0;
    if (phys) *phys = d->phys;
    if (len) *len = d->length;
    if (eof) *eof = d->eof;
    if (sof) *sof = d->sof;
    if (flags) *flags = d->flags;
    r->tail = (r->tail + 1u) % r->size;
    __asm__ volatile("dsb sy" ::: "memory");
    return 1;
}

int bsp_acio_nhi_ring_enable(int pd_port, int hop, int is_tx, int enable) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS ||
        hop < 0 || hop >= ACIO_NHI_RING_COUNT)
        return -1;
    volatile uint8_t* nhi = g_acio_nhi[pd_port];
    if (!nhi)
        return -2;
    u32 base_off = (is_tx ? ACIO_NHI_TX_DESC_BASE : ACIO_NHI_RX_DESC_BASE) +
            (u32)hop * ACIO_NHI_RING_STRIDE;
    u32 opt_off = base_off + 0x10;
    u32 idx = (u32)(is_tx ? hop : (ACIO_NHI_RING_COUNT + hop));
    /* Polled rings: keep this ring's NHI interrupt bit masked. */
    u32 en = read32((uintptr_t)(nhi + ACIO_NHI_IRQ_ENABLE));
    en &= ~(1u << idx);
    write32((uintptr_t)(nhi + ACIO_NHI_IRQ_ENABLE), en);
    if (enable) {
        if (!is_tx && hop == 0) {
            write32((uintptr_t)(nhi + opt_off + 4), 0xffffffffu);
            if (g_acio_pdf[pd_port])
                write32((uintptr_t)(g_acio_pdf[pd_port] +
                        (u32)hop * ACIO_NHI_PDF_STRIDE), 0xffffffffu);
        }
        write32((uintptr_t)(nhi + opt_off),
                ACIO_RING_FLAG_ENABLE | ACIO_RING_FLAG_RAW);
    } else {
        write32((uintptr_t)(nhi + opt_off), 0);
        write32((uintptr_t)(nhi + ACIO_NHI_IRQ_STATUS), 1u << idx);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}

int bsp_acio_stop(int pd_port) {
    if (pd_port < 0 || pd_port >= BSP_USBPD_PORTS)
        return -1;
    if (!g_acio_started[pd_port])
        return 0;
    for (int hop = 0; hop < ACIO_NHI_RING_COUNT; hop++) {
        (void)bsp_acio_nhi_ring_enable(pd_port, hop, 1, 0);
        (void)bsp_acio_nhi_ring_enable(pd_port, hop, 0, 0);
    }
    acio_ctl_release(pd_port);
    if (g_acio_rtk[pd_port]) {
        (void)rtkit_sleep(g_acio_rtk[pd_port]);
        rtkit_free(g_acio_rtk[pd_port]);
        g_acio_rtk[pd_port] = NULL;
    }
    if (g_acio_asc[pd_port]) {
        asc_free(g_acio_asc[pd_port]);
        g_acio_asc[pd_port] = NULL;
    }
    acio_nhi_rings_free(pd_port, g_acio_dart[pd_port]);
    g_acio_dart[pd_port] = NULL;
    g_acio_nhi[pd_port] = NULL;
    g_acio_pdf[pd_port] = NULL;
    const struct acio_port_hw* hw = &acio_ports[pd_port];
    volatile uint8_t* pmgr = (volatile uint8_t*)m4_map_mmio(PMGR_PHYS, PMGR_SIZE);
    if (pmgr) {
        for (int i = 3; i >= 0; i--)
            acio_pmgr_off(pmgr, hw->pd[i]);
        acio_pmgr_off(pmgr, hw->pd_common);
    }
    g_acio_started[pd_port] = 0;
    g_acio_cable_info[pd_port] = 0;
    g_acio_poll_ready[pd_port] = 0;
    memset(g_acio_link_state[pd_port], 0, 64);
    memset(g_acio_link_seen[pd_port], 0, 64);
    memset(g_acio_child[pd_port], 0, sizeof(g_acio_child[pd_port]));
    g_acio_child_count[pd_port] = 0;
    klog("acio: stopped port=%d\n", pd_port);
    return 0;
}
