#include <bsp/bsp_eth.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/mmio.h>
#include <ewoksys/sys.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/* MTT E300 gem0: Cadence MACB/GEM at 0x734000 (RGMII, PHY addr 0).
 * U-Boot already enabled clocks/pins/PHY; this driver re-arms the DMA
 * rings with 64-bit descriptors and polls RX/TX. */

#define GEM_OFF            0x734000u
#define GEM_NCR            0x0000
#define GEM_NCFGR          0x0004
#define GEM_NSR            0x0008
#define GEM_DMACFG         0x0010
#define GEM_RBQP           0x0018
#define GEM_TBQP           0x001c
#define GEM_MAN            0x0034
#define GEM_SA1B           0x0088
#define GEM_SA1T           0x008c
#define GEM_TBQPH          0x04c8
#define GEM_RBQPH          0x04d4

#define NCR_RE             (1u << 2)
#define NCR_TE             (1u << 3)
#define NCR_MPE            (1u << 4)
#define NCR_TSTART         (1u << 9)

#define NCFGR_SPD          (1u << 0)
#define NCFGR_FD           (1u << 1)
#define NCFGR_BIG          (1u << 8)
#define NCFGR_GBE          (1u << 10)
#define NCFGR_DRFCS        (1u << 17)
#define NCFGR_CLK_MASK     (7u << 18)
#define NCFGR_DBW_MASK     (3u << 21)
#define NCFGR_DBW64        (1u << 21)

#define DMACFG_ADDR64      (1u << 30)
#define DMACFG_RXBS_2048   ((2048u / 64u) << 16)
#define DMACFG_TXPBMS      (1u << 10)
#define DMACFG_RXBMS       (3u << 8)
#define DMACFG_FBLDO_16    16u

#define TX_DESC_USED       (1u << 31)
#define TX_DESC_WRAP       (1u << 30)
#define TX_DESC_ERROR      (1u << 29)
#define TX_DESC_UNDERRUN   (1u << 28)
#define TX_DESC_LAST       (1u << 15)

#define RX_DESC_USED       (1u << 0)
#define RX_DESC_WRAP       (1u << 1)
#define RX_CTRL_SOF        (1u << 14)
#define RX_CTRL_EOF        (1u << 15)
#define RX_CTRL_LEN_MASK   0x0fffu

#define ETH_RING_SIZE      128u
#define ETH_BUF_SIZE       2048u
#define ETH_DESC_SIZE      16u
#define ETH_RXQ_SIZE       256u
#define ETH_FRAME_SLOT     1536u

#define PHY_ADDR           0u
#define PHY_BMSR           1u
#define PHY_PHYSID1        2u
#define PHY_PHYSID2        3u
#define PHY_BMSR_LINK      (1u << 2)

typedef struct {
    uint16_t len;
    uint8_t data[ETH_FRAME_SLOT];
} eth_rx_slot_t;

static volatile uint8_t* _gem;
static bool _present;
static uint8_t _mac[6];
static uint8_t* _tx_desc;
static uint8_t* _rx_desc;
static uint64_t _tx_desc_phys;
static uint64_t _rx_desc_phys;
static uint8_t* _tx_buf;
static uint8_t* _rx_buf;
static uint64_t _tx_buf_phys;
static uint64_t _rx_buf_phys;
static uint32_t _tx_idx;
static uint32_t _rx_idx;
static eth_rx_slot_t _rxq[ETH_RXQ_SIZE];
static uint32_t _rxq_head, _rxq_count;
static uint32_t _rx_packets, _tx_packets, _rx_dropped, _rx_errors, _tx_errors;
static uint32_t _phy_id1, _phy_id2, _bmsr;
static bool _link_up;
static int _link_generation;
static bool _rx_cached;
static bool _tx_cached;

#define dma_barrier() __asm__ volatile("dmb sy" ::: "memory")

static inline uint32_t gem_rd(uint32_t off) {
    return get32((ewokos_addr_t)(uintptr_t)(_gem + off));
}
static inline void gem_wr(uint32_t off, uint32_t v) {
    put32((ewokos_addr_t)(uintptr_t)(_gem + off), v);
    dma_barrier();
}
static inline volatile uint32_t* tx_desc_w(uint32_t i, uint32_t w) {
    return (volatile uint32_t*)(uintptr_t)(_tx_desc + i * ETH_DESC_SIZE + w * 4);
}
static inline volatile uint32_t* rx_desc_w(uint32_t i, uint32_t w) {
    return (volatile uint32_t*)(uintptr_t)(_rx_desc + i * ETH_DESC_SIZE + w * 4);
}

static int gem_mdio_wait(void) {
    for (uint32_t i = 0; i < 1000; i++) {
        if (gem_rd(GEM_NSR) & (1u << 2))
            return 0;
    }
    return -1;
}

static int gem_mdio_read(uint32_t phy, uint32_t reg, uint16_t* out) {
    if (gem_mdio_wait() != 0)
        return -1;
    uint32_t man = (1u << 30) | (2u << 28) |
            ((phy & 0x1fu) << 23) | ((reg & 0x1fu) << 18) |
            (2u << 16);
    gem_wr(GEM_MAN, man);
    if (gem_mdio_wait() != 0)
        return -1;
    *out = (uint16_t)(gem_rd(GEM_MAN) & 0xffffu);
    return 0;
}

static void gem_set_addr(uint32_t i, uint64_t addr) {
    *tx_desc_w(i, 2) = (uint32_t)(addr >> 32);
    *tx_desc_w(i, 0) = (uint32_t)addr;
}

static int gem_init_rings(void) {
    for (uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        volatile uint32_t* dw = (volatile uint32_t*)(uintptr_t)
                (_tx_desc + i * ETH_DESC_SIZE);
        dw[0] = 0;
        dw[1] = TX_DESC_USED | (i == ETH_RING_SIZE - 1 ? TX_DESC_WRAP : 0);
        dw[2] = 0;
        dw[3] = 0;
    }
    for (uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        volatile uint32_t* rw = (volatile uint32_t*)(uintptr_t)
                (_rx_desc + i * ETH_DESC_SIZE);
        rw[1] = 0;
        rw[2] = (uint32_t)((_rx_buf_phys + (uint64_t)i * ETH_BUF_SIZE) >> 32);
        dma_barrier();
        uint32_t lo = (uint32_t)(_rx_buf_phys + (uint64_t)i * ETH_BUF_SIZE);
        if (i == ETH_RING_SIZE - 1)
            lo |= RX_DESC_WRAP;
        rw[0] = lo;
    }
    dma_barrier();
    return 0;
}

int bsp_eth_init(void) {
    ewokos_addr_t base = mmio_map();
    if (base == 0)
        return -1;
    _gem = (volatile uint8_t*)(uintptr_t)(base + GEM_OFF);

    _tx_desc = (uint8_t*)(uintptr_t)dma_alloc(ETH_RING_SIZE * ETH_DESC_SIZE);
    _rx_desc = (uint8_t*)(uintptr_t)dma_alloc(ETH_RING_SIZE * ETH_DESC_SIZE);
    _tx_buf = (uint8_t*)(uintptr_t)dma_alloc_cached(ETH_RING_SIZE * ETH_BUF_SIZE);
    _tx_cached = _tx_buf != NULL;
    if (_tx_buf == NULL)
        _tx_buf = (uint8_t*)(uintptr_t)dma_alloc(ETH_RING_SIZE * ETH_BUF_SIZE);
    _rx_buf = (uint8_t*)(uintptr_t)dma_alloc_cached(ETH_RING_SIZE * ETH_BUF_SIZE);
    _rx_cached = _rx_buf != NULL;
    if (_rx_buf == NULL)
        _rx_buf = (uint8_t*)(uintptr_t)dma_alloc(ETH_RING_SIZE * ETH_BUF_SIZE);
    if (_tx_desc == NULL || _rx_desc == NULL ||
            _tx_buf == NULL || _rx_buf == NULL) {
        klog("e300 eth: dma alloc failed\n");
        return -1;
    }
    _tx_desc_phys = dma_phy_addr((ewokos_addr_t)_tx_desc);
    _rx_desc_phys = dma_phy_addr((ewokos_addr_t)_rx_desc);
    _tx_buf_phys = dma_phy_addr((ewokos_addr_t)_tx_buf);
    _rx_buf_phys = dma_phy_addr((ewokos_addr_t)_rx_buf);
    if (_rx_cached)
        sys_cache_op(_rx_buf, ETH_RING_SIZE * ETH_BUF_SIZE,
                SYS_CACHE_OP_INVAL);
    memset(_tx_desc, 0, ETH_RING_SIZE * ETH_DESC_SIZE);
    memset(_rx_desc, 0, ETH_RING_SIZE * ETH_DESC_SIZE);

    gem_wr(GEM_NCR, 0);
    gem_wr(GEM_NCR, NCR_MPE);

    uint32_t sa1b = gem_rd(GEM_SA1B);
    uint32_t sa1t = gem_rd(GEM_SA1T);
    _mac[0] = (uint8_t)sa1b;
    _mac[1] = (uint8_t)(sa1b >> 8);
    _mac[2] = (uint8_t)(sa1b >> 16);
    _mac[3] = (uint8_t)(sa1b >> 24);
    _mac[4] = (uint8_t)sa1t;
    _mac[5] = (uint8_t)(sa1t >> 8);
    bool valid = false;
    for (int i = 0; i < 6; i++) if (_mac[i]) valid = true;
    if (!valid) {
        klog("e300 eth: invalid MAC\n");
        return -1;
    }
    gem_wr(GEM_SA1B, sa1b);
    gem_wr(GEM_SA1T, sa1t & 0xffffu);

    uint16_t bmsr = 0;
    uint16_t id1 = 0, id2 = 0;
    (void)gem_mdio_read(PHY_ADDR, PHY_PHYSID1, &id1);
    (void)gem_mdio_read(PHY_ADDR, PHY_PHYSID2, &id2);
    (void)gem_mdio_read(PHY_ADDR, PHY_BMSR, &bmsr);
    _phy_id1 = id1; _phy_id2 = id2; _bmsr = bmsr;
    _link_up = (bmsr & PHY_BMSR_LINK) != 0;

    uint32_t orig_cfg = gem_rd(GEM_NCFGR);
    uint32_t ncfgr = (orig_cfg & (NCFGR_CLK_MASK | NCFGR_DBW_MASK));
    if ((ncfgr & NCFGR_DBW_MASK) == 0)
        ncfgr |= NCFGR_DBW64;
    ncfgr |= NCFGR_GBE | NCFGR_FD | NCFGR_DRFCS | NCFGR_BIG;
    gem_wr(GEM_NCFGR, ncfgr);

    gem_wr(GEM_DMACFG, DMACFG_ADDR64 | DMACFG_RXBS_2048 |
            DMACFG_TXPBMS | DMACFG_RXBMS | DMACFG_FBLDO_16);

    gem_init_rings();
    gem_wr(GEM_TBQPH, (uint32_t)(_tx_desc_phys >> 32));
    gem_wr(GEM_RBQPH, (uint32_t)(_rx_desc_phys >> 32));
    gem_wr(GEM_TBQP, (uint32_t)_tx_desc_phys);
    gem_wr(GEM_RBQP, (uint32_t)_rx_desc_phys);
    dma_barrier();
    gem_wr(GEM_NCR, NCR_MPE | NCR_RE | NCR_TE);

    _tx_idx = 0;
    _rx_idx = 0;
    _rxq_head = _rxq_count = 0;
    _rx_packets = _tx_packets = _rx_dropped = _rx_errors = _tx_errors = 0;
    _present = true;
    _link_generation = _link_up ? 1 : 0;
    klog("e300 eth: ready mac=%02x:%02x:%02x:%02x:%02x:%02x phy=%04x:%04x "
            "link=%u\n", _mac[0], _mac[1], _mac[2], _mac[3], _mac[4],
            _mac[5], (unsigned)_phy_id1, (unsigned)_phy_id2, _link_up);
    return 0;
}

int bsp_eth_read_mac(uint8_t mac[6]) {
    if (!_present || mac == NULL)
        return -1;
    memcpy(mac, _mac, 6);
    return 0;
}

static void gem_recycle_rx(uint32_t i) {
    volatile uint32_t* rw = (volatile uint32_t*)(uintptr_t)
            (_rx_desc + i * ETH_DESC_SIZE);
    rw[1] = 0;
    dma_barrier();
    uint32_t lo = rw[0];
    lo &= ~RX_DESC_USED;
    rw[0] = lo;
    dma_barrier();
}

void bsp_eth_poll(void) {
    if (!_present)
        return;
    for (uint32_t n = 0; n < ETH_RING_SIZE; n++) {
        uint32_t i = _rx_idx;
        volatile uint32_t* rw = (volatile uint32_t*)(uintptr_t)
                (_rx_desc + i * ETH_DESC_SIZE);
        uint32_t lo = rw[0];
        if (!(lo & RX_DESC_USED))
            break;
        uint32_t ctrl = rw[1];
        uint32_t len = ctrl & RX_CTRL_LEN_MASK;
        if ((ctrl & (RX_CTRL_SOF | RX_CTRL_EOF)) !=
                (RX_CTRL_SOF | RX_CTRL_EOF) || len > ETH_BUF_SIZE) {
            _rx_errors++;
        } else if (_rxq_count < ETH_RXQ_SIZE) {
            eth_rx_slot_t* slot = &_rxq[(_rxq_head + _rxq_count) % ETH_RXQ_SIZE];
            slot->len = (uint16_t)len;
            if (_rx_cached)
                sys_cache_op(_rx_buf + i * ETH_BUF_SIZE, len,
                        SYS_CACHE_OP_INVAL);
            memcpy(slot->data, _rx_buf + i * ETH_BUF_SIZE, len);
            _rxq_count++;
            _rx_packets++;
        } else {
            _rx_dropped++;
        }
        gem_recycle_rx(i);
        _rx_idx = (i + 1) % ETH_RING_SIZE;
    }
}

int bsp_eth_pending_rx(void) { return _present ? (int)_rxq_count : 0; }
int bsp_eth_can_write(void) {
    if (!_present)
        return 0;
    uint32_t i = _tx_idx;
    uint32_t next = (i + 1) % ETH_RING_SIZE;
    return ((*tx_desc_w(i, 1) & TX_DESC_USED) &&
            (*tx_desc_w(next, 1) & TX_DESC_USED)) ? 1 : 0;
}

int bsp_eth_read(void *buf, uint32_t size) {
    if (!_present || buf == NULL || _rxq_count == 0)
        return 0;
    eth_rx_slot_t* slot = &_rxq[_rxq_head];
    uint32_t len = slot->len;
    if (len > size)
        len = size;
    memcpy(buf, slot->data, len);
    _rxq_head = (_rxq_head + 1) % ETH_RXQ_SIZE;
    _rxq_count--;
    return (int)len;
}

int bsp_eth_write(const void *buf, uint32_t size) {
    if (!_present || buf == NULL || size == 0 || size > 1518)
        return 0;
    uint32_t i = _tx_idx;
    uint32_t next = (i + 1) % ETH_RING_SIZE;
    if (next == i)
        return 0;
    /* Wait only when the ring is full; the common case queues the next
     * descriptor and returns without waiting for TX completion. */
    uint32_t spins = 0;
    while (!(*tx_desc_w(i, 1) & TX_DESC_USED) ||
            !(*tx_desc_w(next, 1) & TX_DESC_USED)) {
        bsp_eth_poll();
        if (++spins > 2000000u) {
            _tx_errors++;
            return 0;
        }
    }
    /* set the terminator descriptor so the GEM stops after this frame */
    *tx_desc_w(next, 1) = TX_DESC_USED |
            (next == ETH_RING_SIZE - 1 ? TX_DESC_WRAP : 0);
    dma_barrier();
    memcpy(_tx_buf + i * ETH_BUF_SIZE, buf, size);
    if (_tx_cached)
        sys_cache_op(_tx_buf + i * ETH_BUF_SIZE, size, SYS_CACHE_OP_CLEAN);
    uint64_t pa = _tx_buf_phys + (uint64_t)i * ETH_BUF_SIZE;
    gem_set_addr(i, pa);
    dma_barrier();
    uint32_t ctrl = size | TX_DESC_LAST |
            (i == ETH_RING_SIZE - 1 ? TX_DESC_WRAP : 0);
    *tx_desc_w(i, 1) = ctrl;
    dma_barrier();
    gem_wr(GEM_NCR, NCR_MPE | NCR_RE | NCR_TE | NCR_TSTART);
    _tx_idx = next;
    _tx_packets++;
    return (int)size;
}

int bsp_eth_link_query(int *generation) {
    if (!_present)
        return -1;
    uint16_t bmsr = 0;
    bool link = _link_up;
    if (gem_mdio_read(PHY_ADDR, PHY_BMSR, &bmsr) == 0) {
        _bmsr = bmsr;
        link = (bmsr & PHY_BMSR_LINK) != 0;
    }
    if (link != _link_up) {
        _link_up = link;
        if (_link_up)
            _link_generation++;
    }
    if (generation != NULL)
        *generation = _link_generation;
    return 0;
}

void bsp_eth_stats(char *buf, uint32_t size) {
    if (!_present) {
        snprintf(buf, size, "not present\n");
        return;
    }
    snprintf(buf, size,
            "phy=%04x:%04x bmsr=%04x link=%u\n"
            "rx=%u tx=%u dropped=%u rxe=%u txe=%u queued=%u\n",
            _phy_id1, _phy_id2, _bmsr, _link_up, _rx_packets,
            _tx_packets, _rx_dropped, _rx_errors, _tx_errors, _rxq_count);
}
