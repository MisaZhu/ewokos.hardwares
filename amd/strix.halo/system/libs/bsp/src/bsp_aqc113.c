/* Polled AQC113 hw_atl2 and legacy atlantic Ethernet. */
#include <bsp/bsp_eth.h>
#include <bsp/x86_pio.h>
#include <bsp/x86_pci_walk.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <sysinfo.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>

/* PDPT[3] is shared by every process (shared_kernel_pdpt()), so two drivers
 * mapping different BARs at one VA clobber each other; keep this distinct
 * from R8125_BAR_VA (0xE0600000). */
#define AQC_BAR_VA   0x8200600000ULL

/* DMA buffers are uncached dma_alloc() memory; avoid libc rep movsb. */
static void aqc_copy16(uint8_t *dst, const uint8_t *src, uint32_t bytes) {
#if defined(__x86_64__)
    if (bytes >= 16) {
        const void *s = src;
        void *d = dst;
        uint64_t n = bytes >> 4;
        __asm__ __volatile__(
            "1:\n\t"
            "movdqu (%0), %%xmm0\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "add $16, %0\n\t"
            "add $16, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(s), "+r"(d), "+r"(n)
            :: "xmm0", "memory");
        uint32_t tail = bytes & 15u;
        if (tail)
            memcpy((uint8_t *)d, (const uint8_t *)s, tail);
        return;
    }
#endif
    memcpy(dst, src, bytes);
}

static void aqc_zero(uint8_t *dst, uint32_t bytes) {
#if defined(__x86_64__)
    if (bytes >= 16) {
        void *p = dst;
        uint64_t n = bytes >> 4;
        __asm__ __volatile__(
            "pxor %%xmm0, %%xmm0\n\t"
            "1:\n\t"
            "movdqu %%xmm0, (%0)\n\t"
            "add $16, %0\n\t"
            "dec %1\n\t"
            "jnz 1b\n\t"
            : "+r"(p), "+r"(n)
            :: "xmm0", "memory");
        uint32_t tail = bytes & 15u;
        if (tail)
            memset((uint8_t *)p, 0, tail);
        return;
    }
#endif
    memset(dst, 0, bytes);
}

/* MPI firmware mailbox */
#define MPI_RPC      0x334
#define MPI_MBOX     0x360
#define MPI_EFUSE    0x364
/* hw_atl_utils_get_mac_permanent() takes the efuse base from 0x374
 * (HW_ATL_FW2X_MPI_STATE2_ADDR), not from the MPI register at 0x364. */
#define MPI_EFUSE_BASE 0x374
#define MPI_CONTROL  0x368   /* HW_ATL_FW2X_MPI_CONTROL_ADDR: link rate mask */
#define MPI_CONTROL2 0x36C
/* hw_atl_utils.h FW2X_RATE_*: 100M/1G/2.5G/5G/10G */
#define FW2X_RATE_ALL (0x20u | 0x100u | 0x200u | 0x400u | 0x800u)
#define MPI_STATE    0x370
#define CAPS_HI_LINK_DROP 0  /* bit index in CONTROL2 */

/* MIF firmware memory interface */
#define MIF_CMD      0x200
#define MIF_ADDR     0x208
#define MIF_VAL      0x20C
#define GLB_CPU_SEM  0x3A0
/* hw_atl_reg_glb_mif_id_get(): low nibble = chip revision (1=A0, 2=B0, 0xA=B1).
 * B1 completes a MIF read by updating MIF_ADDR; the others clear MIF_CMD bit 8. */
#define GLB_MIF_ID   0x01C
#define FW_SM_RAM    0x2

/* ring registers (idx 0) */
#define TX_BASE_LSW  0x7C00
#define TX_BASE_MSW  0x7C04
#define TX_DESC_CTL  0x7C08   /* len bits[...:3], en bit31 */
#define TX_HEAD      0x7C0C
#define TX_TAIL      0x7C10
#define RX_BASE_LSW  0x5B00
#define RX_BASE_MSW  0x5B04
#define RX_DESC_CTL  0x5B08
#define RX_HEAD      0x5B0C
#define RX_TAIL      0x5B10
#define TX_BUFF_EN   0x7900
#define RX_BUFF_EN   0x5700

#define DESC_LEN_MSK        0x00001ff8u  /* desc{d}_len[9:0] */
#define DESC_LEN_SHIFT      3
#define RX_DATA_SIZE_MSK    0x0000001fu  /* desc{d}_data_size[4:0], KiB */
#define RX_DATA_SIZE_SHIFT  0

#define TXD_CTL_BLEN     0x000FFFF0u   /* HW_ATL_B0_TXD_CTL_BLEN, len << 4 */
#define TXD_CTL_EOP      0x00200000u   /* HW_ATL_B0_TXD_CTL_EOP */
#define TXD_CTL2_LEN     0xFFFFC000u   /* HW_ATL_B0_TXD_CTL2_LEN, pay_len << 14 */

#define TXD_DESC_TYPE_TXD 0x1
#define TXD_CMD_FCS       (1u << 23)
#define TXD_CMD_WB        (1u << 27)
#define RXD_WB_DD         0x1
#define RXD_WB_EOP        0x2

#define TX_RING   16
#define RX_RING   64
#define TX_BUF_SIZE 2048
#define RX_BUF_SIZE 2048
#define RX_MAX_FRAME 1536
#define RXQ_SLOTS 64

/* Linux hw_atl_txd_s: buf_addr FIRST, then ctl/ctl2 (HW_ATL_B0_TXD_SIZE 16) */
typedef struct { uint64_t buf_addr; uint32_t ctl; uint32_t ctl2; } __attribute__((packed)) aqc_txd_t;
/* Linux hw_atl_rxd_s: the driver fills buf_addr + hdr_addr; the hardware
 * overwrites the slot with the writeback below. */
typedef struct { uint64_t buf_addr; uint64_t hdr_addr; } __attribute__((packed)) aqc_rxd_t;
typedef struct { uint32_t type; uint32_t rss_hash; uint16_t status; uint16_t pkt_len;
                 uint16_t next_desc_ptr; uint16_t vlan; } __attribute__((packed)) aqc_rxd_wb_t;

typedef struct { uint8_t data[RX_MAX_FRAME]; uint16_t len; } rxq_slot_t;

static volatile uint8_t *_regs;
static bool _is_a2;
static uint32_t _a2_rates;
static bool _present;
static uint8_t _mac[6];
static uint8_t *_dma;
static ewokos_addr_t _dma_pa;
static aqc_txd_t *_tx_desc;
static aqc_rxd_t *_rx_desc;
static uint8_t *_tx_buf[TX_RING];
static uint8_t *_rx_buf[RX_RING];
static ewokos_addr_t _tx_phys[TX_RING];
static ewokos_addr_t _rx_phys[RX_RING];
static uint32_t _tx_cur, _tx_dirty, _rx_cur;
static rxq_slot_t _rxq[RXQ_SLOTS];
static uint32_t _rxq_head, _rxq_count;

static uint32_t rd32(uint32_t off) { return *(volatile uint32_t *)(_regs + off); }
static void wr32(uint32_t off, uint32_t v) { *(volatile uint32_t *)(_regs + off) = v; }
static void wr32_bit(uint32_t off, uint32_t mask, uint32_t shift, uint32_t val) {
    uint32_t r = rd32(off);
    r = (r & ~mask) | ((val << shift) & mask);
    wr32(off, r);
}

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return x86_pci_read32(bus, dev, func, off);
}

static uint32_t pci_cfg_read32_stable(uint8_t bus, uint8_t dev, uint8_t func,
        uint8_t off) {
    return pci_cfg_read32(bus, dev, func, off);
}
static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off, uint16_t v) {
    x86_pci_write16(bus, dev, func, off, v);
}

static int pci_activate(uint8_t bus, uint8_t dev, uint8_t fn) {
    uint32_t command = pci_cfg_read32(bus, dev, fn, 4);
    uint8_t cap = (command & 0x00100000u) ?
            (uint8_t)pci_cfg_read32(bus, dev, fn, 0x34) : 0;
    for (uint32_t i = 0; cap && i < 48; i++) {
        if (cap < 0x40 || (cap & 3))
            return -1;
        uint32_t entry = pci_cfg_read32(bus, dev, fn, cap);
        if ((entry & 255) == 1) {
            if (cap > 0xF8)
                return -1;
            uint16_t state = (uint16_t)pci_cfg_read32(bus, dev, fn, cap + 4);
            if (state & 3) {
                pci_cfg_write16(bus, dev, fn, cap + 4, state & ~3u);
                usleep(10000);
                if (pci_cfg_read32(bus, dev, fn, cap + 4) & 3)
                    return -1;
            }
        }
        cap = (uint8_t)(entry >> 8);
    }
    if (cap)
        return -1;
    pci_cfg_write16(bus, dev, fn, 4, (uint16_t)command | 0x0406);
    return 0;
}

typedef struct { uint64_t *bar; } aqc_pci_ctx_t;

static int aqc_pci_match(const x86_pci_dev_t* d, void* p) {
    if(d->vendor != 0x1D6A)
        return 0;
    uint16_t dev_id = d->device;
    bool a2 = dev_id == 0x00C0 || dev_id == 0x04C0 || dev_id == 0x94C0 ||
            dev_id == 0x93C0 || dev_id == 0x14C0 || dev_id == 0x12C0 ||
            dev_id == 0x34C0 || dev_id == 0x11C0;
    if(!a2 && dev_id != 0x0001 && dev_id != 0xD100 &&
            dev_id != 0xD107 && dev_id != 0xD108 && dev_id != 0x07C0)
        return 0;
    _is_a2 = a2;
    _a2_rates = dev_id == 0x11C0 ? 0x0700 : dev_id == 0x12C0 ? 0x1F00 : 0xFF00;
    if(pci_activate(d->bus, d->dev, d->fn) != 0)
        return -1;
    uint32_t lo = pci_cfg_read32_stable(d->bus, d->dev, d->fn, 0x10);
    uint64_t base;
    if(lo & 1)
        return 0;
    base = lo & ~0xFu;
    if((lo & 0x6) == 0x4) {     /* 64-bit BAR0: high half in BAR1 */
        base |= (uint64_t)pci_cfg_read32_stable(d->bus, d->dev, d->fn, 0x14) << 32;
    }
    aqc_pci_ctx_t* c = (aqc_pci_ctx_t*)p;
    *c->bar = base;
    return 1;
}

static int aqc_find(uint64_t *bar) {
    aqc_pci_ctx_t c;
    c.bar = bar;
    int r = x86_pci_walk(aqc_pci_match, &c);
    return r == 1 ? 0 : -1;
}

/* read cnt dwords of firmware memory at addr a via the MIF interface
 * (hw_atl_utils_fw_downld_dwords); -1 when a transfer never completes */
static int fw_read_dwords(uint32_t a, uint32_t *p, uint32_t cnt) {
    uint32_t sem = GLB_CPU_SEM + FW_SM_RAM * 4;
    uint32_t tries = 10000;
    bool b1 = (rd32(GLB_MIF_ID) & 0xFu) == 0xAu;
    int ret = 0;

    while (tries-- && rd32(sem) != 1) usleep(1);
    wr32(sem, 1);  /* acquire RAM semaphore */
    wr32(MIF_ADDR, a);
    for (uint32_t i = 0; i < cnt; i++) {
        wr32(MIF_CMD, 0x00008000u);
        uint32_t t = 1000;
        if (b1) {
            while (t-- && rd32(MIF_ADDR) == a) usleep(1);
        } else {
            while (t-- && (rd32(MIF_CMD) & 0x100)) usleep(1);
        }
        if (t == 0) {          /* readx_poll_timeout_atomic() gives up here */
            ret = -1;
            break;
        }
        p[i] = rd32(MIF_VAL);
        a += 4;
    }
    wr32(sem, 1);  /* release */
    return ret;
}

static uint32_t _art_base, _art_count, _l2_base;

static int a2_fw_read(uint32_t offset, uint32_t *data, uint32_t words) {
    for (uint32_t i = 0; i < 10000; i++) {
        uint32_t before = rd32(0x13000);
        if ((before & 0xFFFF) == (before >> 16)) {
            for (uint32_t j = 0; j < words; j++)
                data[j] = rd32(0x13000 + offset + j * 4);
            uint32_t after = rd32(0x13000);
            if (after == before)
                return 0;
        }
        usleep(100);
    }
    return -1;
}

static int a2_fw_ack(uint32_t timeout_ms) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    wr32_bit(0xE00, 1, 0, 1);
    uint32_t loops = timeout_ms * 10u;
    for (uint32_t i = 0; i <= loops; i++) {
        if (!(rd32(0xE04) & 1))
            return 0;
        if (i < loops)
            usleep(100);
    }
    klog("aqc113: firmware shared-buffer timeout\n");
    return -1;
}

static int a2_fw_reset(void) {
    wr32(0xF08, 1);
    wr32(0x3040, 1);
    bool started = false;
    for (uint32_t i = 0; i <= 2000; i++) {
        uint32_t status = rd32(0x3040);
        if (status != UINT32_MAX && (status & (1u << 24))) {
            started = true;
            break;
        }
        if (i < 2000)
            usleep(100);
    }
    if (!started) {
        klog("aqc113: boot loader did not start\n");
        return -1;
    }
    for (uint32_t i = 0; i <= 20000; i++) {
        uint32_t status = rd32(0x3040);
        uint32_t host_request = rd32(0xF00) & 1;
        if ((status & 0xB8000000u) || host_request) {
            if ((status & 0x38000000u) || host_request || !(status & 0x80000000u)) {
                klog("aqc113: firmware reboot failed status=%x host-request=%u\n", status, host_request);
                return -1;
            }
            return 0;
        }
        if (i < 20000)
            usleep(100);
    }
    klog("aqc113: firmware reboot timeout\n");
    return -1;
}

static int a2_fw_init(void) {
    uint32_t words[3];
    if (a2_fw_read(1908, words, 3) != 0)
        return -1;
    const uint8_t *caps = (const uint8_t *)words;
    _l2_base = caps[0] & 63;
    _art_base = (uint32_t)caps[10] * 8;
    _art_count = (uint32_t)caps[11] * 8;
    if (_l2_base >= 38 || _art_base >= 128)
        return -1;
    if (!_art_count)
        _art_count = 128 - _art_base;
    if (_art_count < 3 || _art_count > 128 - _art_base)
        return -1;
    wr32_bit(0x12010, 15, 0, 1);
    wr32_bit(0x12010, 1u << 10, 10, 1);
    wr32_bit(0x12010, 1u << 11, 11, 0);
    wr32(0x12000, 1522);
    return a2_fw_ack(5000);
}

static int a2_rx_filter_init(void) {
    uint32_t sem = GLB_CPU_SEM + 3u * 4;
    bool acquired = false;
    for (uint32_t i = 0; i < 10000; i++) {
        if (rd32(sem) == 1) {
            acquired = true;
            break;
        }
        usleep(1);
    }
    if (!acquired)
        return -1;
    /* Records before the firmware-advertised base belong to firmware. */
    for (uint32_t i = _art_base; i < _art_base + _art_count; i++) {
        wr32(0x14000 + i * 16, 0);
        wr32(0x14004 + i * 16, 0);
        wr32_bit(0x14008 + i * 16, 0x7FF, 0, 0);
    }
    wr32(0x14004 + _art_base * 16, 0x7F);
    wr32_bit(0x14008 + _art_base * 16, 0x7FF, 0, 1);
    wr32(0x14004 + (_art_base + 1) * 16, 0x7C00);
    wr32_bit(0x14008 + (_art_base + 2) * 16, 0x7FF, 0, 0x101);
    uint32_t sections = ((1u << ((_art_base + _art_count) / 8)) - 1u) &
            ~((1u << (_art_base / 8)) - 1u);
    wr32_bit(0x6FF0, 0xFFFF, 0, rd32(0x6FF0) | sections);
    wr32(sem, 1);

    uint32_t mac_hi = ((uint32_t)_mac[0] << 8) | _mac[1];
    uint32_t mac_lo = ((uint32_t)_mac[2] << 24) | ((uint32_t)_mac[3] << 16) |
            ((uint32_t)_mac[4] << 8) | _mac[5];
    uint32_t hi = 0x5114 + _l2_base * 8;
    wr32_bit(hi, 0x80000000, 31, 0);
    wr32(hi - 4, mac_lo);
    wr32_bit(hi, 0xFFFF, 0, mac_hi);
    wr32_bit(hi, 0x70000, 16, 1);
    wr32_bit(hi, 0xFC00000, 22, 1);
    wr32_bit(hi, 0x80000000, 31, 1);
    wr32_bit(0x50F0, 63, 0, 1);
    wr32_bit(0x5100, 1, 0, 1);
    wr32_bit(0x5100, 0x7000, 12, 1);
    wr32_bit(0x5100, 0xFFFF0000, 16, 255);
    wr32(0x5270, 0);
    wr32(0x5250, 0x10FFF);
    wr32(0x5284, 0x88A88100);
    wr32_bit(0x5280, 2, 1, 1);
    wr32_bit(0x5280, 4, 2, 1);
    wr32_bit(0x5280, 0x38, 3, 1);
    wr32_bit(0x6500, 0x800000, 23, 1);
    wr32_bit(0x5104, 0x800, 11, 1);
    return 0;
}

static int aqc113_rx_filter_init(void) {
    uint32_t h, l;
    int i;

    if (_is_a2)
        return a2_rx_filter_init();

    /* unicast filters 0..32 (HW_ATL_B0_MAC_MAX): only filter 0 enabled, all
     * left in "accept" action */
    for (i = 32; i-- > 0; ) {
        wr32_bit(0x5114 + (uint32_t)i * 8u, 0x80000000u, 31, (i == 0) ? 1u : 0u);
        wr32_bit(0x5114 + (uint32_t)i * 8u, 0x00070000u, 16, 1u);
    }

    h = ((uint32_t)_mac[0] << 8) | _mac[1];
    l = ((uint32_t)_mac[2] << 24) | ((uint32_t)_mac[3] << 16) |
        ((uint32_t)_mac[4] << 8) | _mac[5];
    wr32_bit(0x5114, 0x80000000u, 31, 0);   /* disable while programming */
    wr32(0x5110, l);                        /* RPFL2UC_DAFLSW */
    wr32_bit(0x5114, 0x0000ffffu, 0, h);    /* RPFL2UC_DAFMSW */
    wr32_bit(0x5114, 0x80000000u, 31, 1);   /* enable */

    /* broadcast: accept, threshold 0xFFFF */
    wr32_bit(0x5100, 0x00007000u, 12, 1u);
    wr32_bit(0x5100, 0xffff0000u, 16, 0xFFFFu);

    /* multicast: no mask, table[0] = 0x00010FFF */
    wr32(0x5270, 0);
    wr32(0x5250, 0x00010FFFu);

    /* VLAN: promiscuous mode + accept untagged */
    wr32_bit(0x5280, 0x00000002u, 1, 1u);
    wr32_bit(0x5280, 0x00000004u, 2, 1u);
    wr32_bit(0x5280, 0x00000038u, 3, 1u);
    return 0;
}

int aqc113_init(void) {
    uint64_t bar = 0;
    if (_present) return 0;
    if (aqc_find(&bar) != 0 || bar == 0) return -1;
    if (syscall3(SYS_MEM_MAP_NOCACHE, AQC_BAR_VA, bar, 0x20000) !=
            (ewokos_addr_t)AQC_BAR_VA)
        return -1;
    _regs = (volatile uint8_t *)(uintptr_t)AQC_BAR_VA;

    wr32(0x2070, UINT32_MAX);
    wr32_bit(TX_DESC_CTL, 1u << 31, 31, 0);
    wr32_bit(RX_DESC_CTL, 1u << 31, 31, 0);
    wr32_bit(TX_BUFF_EN, 1, 0, 0);
    wr32_bit(RX_BUFF_EN, 1, 0, 0);
    if (_is_a2) {
        if (a2_fw_reset() != 0)
            return -1;
        wr32(0x2070, UINT32_MAX);
        if (a2_fw_init() != 0) {
            klog("aqc113: hw_atl2 firmware init failed\n");
            return -1;
        }
    } else {
        uint32_t tries = 100;
        while (tries-- && rd32(MPI_MBOX) == 0) usleep(1000);
        tries = 1000;
        while (tries-- && rd32(MPI_RPC) == 0) usleep(1000);
        if (rd32(MPI_RPC) == 0) {
            klog("aqc113: firmware rpc not ready\n");
            return -1;
        }
    }

    if (_is_a2) {
        /* hw_atl2 (AQC113): aq_a2_fw_get_mac_permanent() takes the station
         * address from the FW shared buffer, which is memory mapped
         * (HW_ATL2_MIF_SHARED_BUFFER_IN_ADR). In struct fw_interface_in it
         * follows u32 mtu + u32 rsvd1, i.e. dword 2, two dwords long. */
        uint32_t m[2];
        m[0] = rd32(0x12000u + 2u * 4u);
        m[1] = rd32(0x12000u + 3u * 4u);
        memcpy(_mac, m, 6);
    }
    else {
        /* hw_atl B0/B1: station address from efuse (+160), two dwords
         * byte-swapped */
        uint32_t efuse = rd32(MPI_EFUSE_BASE);
        if (efuse != 0) {
            uint32_t m[2] = {0, 0};
            if (fw_read_dwords(efuse + 40 * 4, m, 2) == 0) {
                m[0] = __builtin_bswap32(m[0]);
                m[1] = __builtin_bswap32(m[1]);
                memcpy(_mac, m, 6);
            } else {
                klog("aqc113: efuse read timed out\n");
            }
        }
    }
    if ((_mac[0] & 0x01u) || ((_mac[0] | _mac[1] | _mac[2] | _mac[3] | _mac[4] | _mac[5]) == 0)) {
        if (_is_a2) {
            klog("aqc113: hw_atl2 firmware MAC invalid\n");
            return -1;
        }
        /* hw_atl_utils_get_mac_permanent(): a multicast or all-zero station
         * address must not reach the unicast filter - synthesize one from
         * the chip revision instead */
        uint32_t l = 0xE3000000u | (0xFFFFu & rd32(MPI_STATE));
        uint32_t h = 0x8001300Eu;
        _mac[5] = (uint8_t)(l & 0xFF); l >>= 8;
        _mac[4] = (uint8_t)(l & 0xFF); l >>= 8;
        _mac[3] = (uint8_t)(l & 0xFF); l >>= 8;
        _mac[2] = (uint8_t)(l & 0xFF); l >>= 8;
        _mac[1] = (uint8_t)(h & 0xFF); h >>= 8;
        _mac[0] = (uint8_t)(h & 0xFF);
        klog("aqc113: efuse MAC invalid, synthesized %02x:%02x:%02x:%02x:%02x:%02x\n",
             _mac[0], _mac[1], _mac[2], _mac[3], _mac[4], _mac[5]);
    }

    /* DMA rings */
    uint8_t *raw = (uint8_t *)dma_alloc(0x41000);
    if (raw == NULL) return -1;
    ewokos_addr_t raw_pa = dma_phy_addr((ewokos_addr_t)raw);
    uint32_t bump = (uint32_t)(0u - (uint32_t)raw_pa) & 4095u;
    _dma = raw + bump;
    _dma_pa = raw_pa + bump;
    aqc_zero(_dma, 0x40000);
    _tx_desc = (aqc_txd_t *)(uintptr_t)_dma;                 /* 0x0000 */
    _rx_desc = (aqc_rxd_t *)(uintptr_t)(_dma + 0x1000);      /* 0x1000 */
    for (int i = 0; i < TX_RING; i++) {
        _tx_buf[i] = _dma + 0x4000 + i * TX_BUF_SIZE;
        _tx_phys[i] = _dma_pa + 0x4000 + i * TX_BUF_SIZE;
    }
    for (int i = 0; i < RX_RING; i++) {
        _rx_buf[i] = _dma + 0x10000 + i * RX_BUF_SIZE;
        _rx_phys[i] = _dma_pa + 0x10000 + i * RX_BUF_SIZE;
        _rx_desc[i].buf_addr = _rx_phys[i];
        _rx_desc[i].hdr_addr = 0;
    }
    _tx_cur = _tx_dirty = _rx_cur = 0;
    _rxq_head = _rxq_count = 0;

    wr32(TX_BASE_LSW, (uint32_t)_dma_pa);
    wr32(TX_BASE_MSW, (uint32_t)(_dma_pa >> 32));
    wr32(RX_BASE_LSW, (uint32_t)(_dma_pa + 0x1000));
    wr32(RX_BASE_MSW, (uint32_t)((_dma_pa + 0x1000) >> 32));
    /* Ring length and RX data size occupy different registers. */
    wr32_bit(TX_DESC_CTL, DESC_LEN_MSK, DESC_LEN_SHIFT, TX_RING / 8);
    wr32_bit(RX_DESC_CTL, DESC_LEN_MSK, DESC_LEN_SHIFT, RX_RING / 8);
    wr32_bit(0x5B18, RX_DATA_SIZE_MSK, RX_DATA_SIZE_SHIFT, RX_BUF_SIZE / 1024);
    wr32(TX_TAIL, 0);
    wr32(RX_TAIL, RX_RING - 1);
    if (aqc113_rx_filter_init() != 0) {
        klog("aqc113: RX filter init failed\n");
        return -1;
    }
    if (_is_a2) {
        wr32_bit(0x7310, 0x80000000u, 31, 0);
        wr32_bit(0x7310, 0x7FF, 0, 10);
        wr32_bit(0x7300, 1, 0, 0);
        wr32_bit(0x7100, 3, 0, 0);
        wr32_bit(0x7200, 3, 0, 0);
        wr32_bit(0x7210, 0x0FFF0000, 16, 255);
        wr32_bit(0x7210, 0x1FF, 0, 30);
        wr32_bit(0x7110, 0xFFFF0000u, 16, 0xFFF0);
        wr32_bit(0x7110, 0x7FFF, 0, 0x640);
        wr32_bit(0x7408, 0x80000000u, 31, 0);
        wr32_bit(0x7408, 0x03FF0000, 16, 1);
        wr32_bit(0x7408, 0x3FFF, 0, 0);
        wr32_bit(TX_BUFF_EN, 0x80, 7, 0);
        wr32_bit(TX_BUFF_EN, 0x200, 9, 1);
        wr32_bit(TX_BUFF_EN, 0x100, 8, 1);
        wr32_bit(RX_BUFF_EN, 0x100, 8, 1);
        wr32_bit(0x799C, 7, 0, 0);
        wr32_bit(0x5900, 7, 0, 0);
        for (uint32_t tc = 0; tc < 8; tc++) {
            wr32_bit(0x7910 + tc * 16, 0xFF, 0, tc == 0 ? 128 : 0);
            wr32_bit(0x5710 + tc * 16, 0x1FF, 0, tc == 0 ? 172 : 0);
        }
        wr32_bit(0x7914, 0x1FFF1FFF, 0, ((128u * 32 * 66 / 100) << 16) | (128u * 32 / 2));
        wr32_bit(0x5714, 0x3FFF3FFF, 0, ((172u * 32 * 66 / 100) << 16) | (172u * 32 / 2));
        wr32_bit(TX_BUFF_EN, 0x20, 5, 0);
        wr32_bit(TX_BUFF_EN, 4, 2, 1);
        wr32_bit(RX_BUFF_EN, 0x30, 4, 1);
        uint32_t options = rd32(0x12018);
        options &= ~(0xFF00u | 0x1F0000u | 0x3000000u);
        options |= 1u | _a2_rates;
        wr32(0x12018, options);
        if (a2_fw_ack(100) != 0)
            return -1;
    } else {
        wr32(MPI_CONTROL, FW2X_RATE_ALL);
        uint32_t ctl2 = rd32(MPI_CONTROL2);
        ctl2 &= ~(1u << CAPS_HI_LINK_DROP);
        wr32(MPI_CONTROL2, ctl2);
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    wr32_bit(TX_DESC_CTL, 1u << 31, 31, 1);
    wr32_bit(RX_DESC_CTL, 1u << 31, 31, 1);
    wr32_bit(TX_BUFF_EN, 1, 0, 1);
    wr32_bit(RX_BUFF_EN, 1, 0, 1);

    _present = true;
    klog("aqc113: MAC %02x:%02x:%02x:%02x:%02x:%02x initialized (polled)\n",
         _mac[0], _mac[1], _mac[2], _mac[3], _mac[4], _mac[5]);
    return 0;
}

int aqc113_read_mac(uint8_t mac[6]) {
    if (!_present) return -1;
    memcpy(mac, _mac, 6);
    return 0;
}

/* TX completion comes from the hardware head pointer register
 * (hw_atl_b0_hw_ring_tx_head_update -> HW_ATL_TDM_DESCDHD), NOT from a
 * descriptor bit: CMD_WB is set by this driver on submit to request the
 * writeback, so polling it would never free a descriptor. */
static uint32_t aqc113_tx_hw_head(void) {
    return rd32(TX_HEAD) & 0x1FFFu;   /* HW_ATL_TDM_DESCDHD_MSK */
}

static uint32_t aqc113_tx_inflight(void) {
    uint32_t hw_head = aqc113_tx_hw_head();
    if (hw_head < TX_RING) {
        _tx_dirty = hw_head;
    }
    return (_tx_cur + TX_RING - _tx_dirty) % TX_RING;
}

void aqc113_poll(void) {
    if (!_present) return;
    (void)aqc113_tx_inflight();   /* resync _tx_dirty with the hardware head */
    int budget = RXQ_SLOTS;
    while (budget-- > 0) {
        if (_rxq_count == RXQ_SLOTS)
            break;
        volatile aqc_rxd_wb_t *wb = (volatile aqc_rxd_wb_t *)&_rx_desc[_rx_cur];
        uint16_t status = wb->status;
        if (!(status & RXD_WB_DD)) break;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t len = wb->pkt_len;
        if ((status & RXD_WB_EOP) && !(status & 4) && !(wb->type & 0x1000) &&
                len >= 14 && len <= RX_MAX_FRAME) {
            int slot = (_rxq_head + _rxq_count) % RXQ_SLOTS;
            uint32_t flen = len;
            aqc_copy16(_rxq[slot].data, _rx_buf[_rx_cur], flen);
            _rxq[slot].len = (uint16_t)flen;
            _rxq_count++;
        }
        /* re-arm: restore the descriptor the writeback overwrote */
        _rx_desc[_rx_cur].buf_addr = _rx_phys[_rx_cur];
        _rx_desc[_rx_cur].hdr_addr = 0;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        wr32(RX_TAIL, _rx_cur);
        _rx_cur = (_rx_cur + 1) % RX_RING;
    }
}

int aqc113_pending_rx(void) { return _present ? _rxq_count : 0; }

int aqc113_can_write(void) {
    if (!_present) return 0;
    /* keep one slot free: a full ring makes in-flight ambiguous mod TX_RING */
    return aqc113_tx_inflight() < (TX_RING - 1) ? 1 : 0;
}

int aqc113_read(void *buf, uint32_t size) {
    if (!_present || _rxq_count == 0 || !buf) return 0;
    int slot = _rxq_head;
    uint16_t len = _rxq[slot].len;
    if (len > size) len = (uint16_t)size;
    memcpy(buf, _rxq[slot].data, len);
    _rxq_head = (_rxq_head + 1) % RXQ_SLOTS;
    _rxq_count--;
    return len;
}

static int _lb_mode = -1;
static uint32_t _lb_save_tpb;
static uint32_t _lb_save_rpb;

int aqc113_set_loopback(int mode) {
    if (!_present)
        return -1;
    if (_lb_mode >= 0) {
        wr32(0x7000, _lb_save_tpb);
        wr32(0x5000, _lb_save_rpb);
        _lb_mode = -1;
    }
    if (mode < 0)
        return 0;
    _lb_save_tpb = rd32(0x7000);
    _lb_save_rpb = rd32(0x5000);
    if (mode == 0) {
        wr32_bit(0x7000, 0x40, 6, 1);
        wr32_bit(0x5000, 0x40, 6, 1);
    } else {
        return -1;
    }
    _lb_mode = mode;
    return 0;
}

int aqc113_write(const void *buf, uint32_t size) {
    if (!_present || !buf || size == 0 || size > TX_BUF_SIZE) return 0;
    int d = _tx_cur;
    if (aqc113_tx_inflight() >= (TX_RING - 1)) return 0;
    aqc_copy16(_tx_buf[d], buf, size);
    _tx_desc[d].buf_addr = _tx_phys[d];
    _tx_desc[d].ctl2 = TXD_CTL2_LEN & ((uint32_t)size << 14);
    _tx_desc[d].ctl = TXD_DESC_TYPE_TXD | (TXD_CTL_BLEN & ((uint32_t)size << 4)) |
                      TXD_CTL_EOP | TXD_CMD_FCS | TXD_CMD_WB;
    _tx_cur = (_tx_cur + 1) % TX_RING;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    wr32(TX_TAIL, _tx_cur);
    return (int)size;
}