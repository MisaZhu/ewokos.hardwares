#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <sys/shm.h>
#include <bsp/bsp_eth.h>
#include <bsp/bsp_pcie.h>
#include <ewoksys/syscall.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/netdev.h>
#include <ewoksys/shm.h>
#include <ewoksys/sys.h>
#include <orin_net.h>

/*
 * Realtek RTL8168 gigabit ethernet MAC driver (polled), on Tegra234 PCIe C8.
 *
 * Inherits the UEFI PCIe state: bsp_pcie enumerates the NIC and returns its
 * BAR0 physical address; this driver maps the BAR and drives the MAC.  No
 * BPMP / root-complex / PHY-firmware bring-up.  Register layout from the
 * upstream Linux r8169 driver (ChipCmd=0x37, descriptors {opts1,opts2,addr}).
 *
 * The PHY is internal to the RTL8168 and auto-negotiates; link state is read
 * from PHYstatus (0x6c) so no MDIO/OCP PHY programming is required for basic
 * operation.  DMA buffers come from the kernel DMA32 pool (physical < 4GB).
 */

#define ETH_RING_SIZE   256u
#define ETH_BUF_SIZE    2048u
#define ETH_RXQ_SIZE    1024u
#define ETH_DESC_SIZE   16u

/* Frames reaped per bsp_eth_poll() call. The caller holds ipc_disable()
 * across it, so a full 256-frame pass blocks every device IPC for ~3ms of
 * non-cacheable copying -- an idle reader measured 13.6us per call, a loaded
 * one 142us. A short pass keeps that window bounded; the main loop calls
 * poll() back to back anyway. */
#define ETH_POLL_BUDGET 16u
/* Completed TX descriptors reaped per poll pass. */
#define ETH_TX_REAP_BUDGET 16u

#define MAC_VA          0x62000000ULL

/* RTL8168 register offsets (r8169 enum rtl_registers). */
#define R_MAC0          0x00
#define R_TX_DESC_LO    0x20
#define R_TX_DESC_HI    0x24
#define R_CHIPCMD       0x37
#define R_TXPOLL        0x38
#define R_INTRMASK      0x3c
#define R_INTRSTATUS    0x3e
#define R_TXCONFIG      0x40
#define R_RXCONFIG      0x44
#define R_CFG9346       0x50
#define R_PHYSTATUS     0x6c
#define R_RXMAXSIZE     0xda
#define R_CPLUSCMD      0xe0
#define R_RX_DESC_LO    0xe4
#define R_RX_DESC_HI    0xe8
#define R_MAXTXPKT      0xec

/* ChipCmd bits */
#define CMD_RESET       0x10
#define CMD_RXENB       0x08
#define CMD_TXENB       0x04
/* Cfg9346 */
#define CFG_UNLOCK      0xc0
#define CFG_LOCK        0x00
/* TxPoll */
#define NPQ             0x40
/* descriptor opts1 bits */
#define DESC_OWN        0x80000000u
#define DESC_RINGEND    0x40000000u
#define DESC_FIRST      0x20000000u
#define DESC_LAST       0x10000000u
#define DESC_RXLEN_MASK 0x00003fffu
/* RxConfig */
#define RX_FIFO_THRESH  (7u << 13)
#define RX_DMA_BURST    (7u << 8)
#define RX_ACCEPT       0x0eu   /* broadcast | multicast | my-phys */
/* TxConfig */
#define TX_DMA_BURST    (7u << 8)
#define TX_IFG          (3u << 24)
/* CPlusCmd */
#define CP_RXVLAN       0x40
#define CP_RXCHKSUM     0x20
#define PCIDAC          0x10
#define PCIMULRW        0x08
/* PHYstatus */
#define PHY_LINK        0x02
#define PHY_FULLDUP     0x01
#define PHY_1000        0x10
#define PHY_100         0x08
#define PHY_10          0x04

typedef struct {
    uint32_t opts1;
    uint32_t opts2;
    uint64_t addr;
} __attribute__((packed)) rtl_desc_t;

static ewokos_addr_t _mac;
static int _present;
static uint8_t _mac_addr[6];

static rtl_desc_t* _tx_desc;
static rtl_desc_t* _rx_desc;
static uint64_t _tx_desc_phy;
static uint64_t _rx_desc_phy;
static uint8_t* _tx_buf[ETH_RING_SIZE];
static uint8_t* _rx_buf[ETH_RING_SIZE];
static uint64_t _tx_buf_phy[ETH_RING_SIZE];
static uint64_t _rx_buf_phy[ETH_RING_SIZE];
static int _tx_busy[ETH_RING_SIZE];
static uint32_t _tx_prod;
static uint32_t _tx_cons;
/* Descriptors filled but not yet handed to the MAC. */
static uint32_t _tx_committed;
/* Descriptors known to be free, so the common write path does not have to read
   the non-cacheable ownership bit at all. */
static uint32_t _tx_free;
static uint16_t _tx_pend_len[ETH_RING_SIZE];
static uint32_t _tx_pend_count;
static uint32_t _rx_cons;
static uint32_t _poll_seq;

typedef struct {
    uint8_t  data[ETH_BUF_SIZE];
    uint16_t len;
} __attribute__((aligned(8))) rxq_slot_t;

static rxq_slot_t _rxq[ETH_RXQ_SIZE];
static uint32_t _rxq_head;
static uint32_t _rxq_count;

static uint32_t _rx_packets, _tx_packets, _rx_dropped, _rx_errors, _rxq_full;
static volatile int _polling;

static inline uint32_t rd32(uint32_t off) {
    return *(volatile uint32_t*)(uintptr_t)(_mac + off);
}
static inline void wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(_mac + off) = v;
}
static inline uint8_t rd8(uint32_t off) {
    return *(volatile uint8_t*)(uintptr_t)(_mac + off);
}
static inline void wr8(uint32_t off, uint8_t v) {
    *(volatile uint8_t*)(uintptr_t)(_mac + off) = v;
}
static inline uint16_t rd16(uint32_t off) {
    return *(volatile uint16_t*)(uintptr_t)(_mac + off);
}
static inline void wr16(uint32_t off, uint16_t v) {
    *(volatile uint16_t*)(uintptr_t)(_mac + off) = v;
}
static inline uint64_t arch_ticks(void) {
    uint64_t v;
    __asm__ volatile("mrs %0, cntvct_el0" : "=r"(v));
    return v;
}
static inline uint64_t arch_tick_hz(void) {
    uint64_t v;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
}
static uint64_t _tx_write_ticks, _tx_kick_ticks, _tx_write_calls, _tx_kick_calls;

static inline void dma_barrier(void) {
    __asm__ volatile("dsb sy" ::: "memory");
}

/*
 * Cache maintenance for the payload buffers, which live in a cacheable shm
 * segment: reading a non-cacheable buffer costs ~32us per 1514-byte frame on
 * Orin against ~0.5us cached, so that read was the whole RX budget. EL0 cannot
 * run DC CVAC/CIVAC/IVAC here, so the kernel does it -- once per contiguous
 * run of descriptors, not once per frame, or the syscalls cost more than the
 * copy they replace.
 */
static inline void cache_clean(const void *p, uint32_t n) {
    sys_cache_op((void *)p, n, SYS_CACHE_OP_CLEAN);
}

static inline void cache_inval(const void *p, uint32_t n) {
    sys_cache_op((void *)p, n, SYS_CACHE_OP_INVAL);
}

static inline void cache_release(const void *p, uint32_t n) {
    sys_cache_op((void *)p, n, SYS_CACHE_OP_CLEAN_INVAL);
}

/* Payload halves are contiguous, so a run of ring indices maps to one range
 * (two when it wraps). */
static uint8_t *_tx_base;
static uint64_t _tx_base_phy;
static uint8_t *_rx_base;

static void buf_range_clean(uint8_t *base, uint32_t start, uint32_t count) {
    if (count == 0)
        return;
    uint32_t first = start % ETH_RING_SIZE;
    uint32_t run = ETH_RING_SIZE - first;
    if (run > count)
        run = count;
    cache_clean(base + (uintptr_t)first * ETH_BUF_SIZE, run * ETH_BUF_SIZE);
    if (count > run)
        cache_clean(base, (count - run) * ETH_BUF_SIZE);
}

static void buf_range_inval(uint8_t *base, uint32_t start, uint32_t count) {
    if (count == 0)
        return;
    uint32_t first = start % ETH_RING_SIZE;
    uint32_t run = ETH_RING_SIZE - first;
    if (run > count)
        run = count;
    cache_inval(base + (uintptr_t)first * ETH_BUF_SIZE, run * ETH_BUF_SIZE);
    if (count > run)
        cache_inval(base, (count - run) * ETH_BUF_SIZE);
}

static void buf_range_release(uint8_t *base, uint32_t start, uint32_t count) {
    if (count == 0)
        return;
    uint32_t first = start % ETH_RING_SIZE;
    uint32_t run = ETH_RING_SIZE - first;
    if (run > count)
        run = count;
    cache_release(base + (uintptr_t)first * ETH_BUF_SIZE, run * ETH_BUF_SIZE);
    if (count > run)
        cache_release(base, (count - run) * ETH_BUF_SIZE);
}

static int mac_map(uint64_t phys, uint32_t size) {
    ewokos_addr_t ret = syscall3(SYS_MEM_MAP, (ewokos_addr_t)MAC_VA,
            (ewokos_addr_t)phys, (ewokos_addr_t)size);
    if (ret != (ewokos_addr_t)MAC_VA) {
        klog("orin eth: BAR0 map failed phys=%llx\n",
                (unsigned long long)phys);
        return -1;
    }
    _mac = (ewokos_addr_t)MAC_VA;
    return 0;
}

static int32_t _buf_shm = -1;

/*
 * Descriptor rings stay in the non-cacheable DMA pool: the MAC polls them and
 * the CPU must see every ownership bit change without cache maintenance.
 * Payload buffers come from a cacheable shm segment, laid out as two
 * contiguous halves so a run of descriptors is one cache-maintenance range.
 */
static int dma_alloc_rings(void) {
    uint32_t ring_bytes = ETH_RING_SIZE * ETH_DESC_SIZE;
    uint32_t desc_total = ring_bytes * 2u;
    uint32_t half = ETH_RING_SIZE * ETH_BUF_SIZE;

    ewokos_addr_t virt = dma_alloc(desc_total);
    if (virt == 0)
        return -1;
    uint64_t phy = (uint64_t)dma_phy_addr(virt);
    if (phy == 0)
        return -1;
    memset((void*)(uintptr_t)virt, 0, desc_total);

    _buf_shm = shmget(0, (int)(half * 2u), 0666);
    if (_buf_shm < 0) {
        klog("orin eth: payload shmget failed\n");
        return -1;
    }
    uint8_t *buf = (uint8_t *)shmat(_buf_shm, NULL, 0);
    if (buf == NULL) {
        klog("orin eth: payload shmat failed\n");
        return -1;
    }
    if (shm_dma_pin(_buf_shm) != 0) {
        klog("orin eth: payload shm pin failed\n");
        return -1;
    }
    memset(buf, 0, half * 2u);
    _tx_base = buf;
    _rx_base = buf + half;
    _tx_base_phy = 0;

    uint32_t off = 0;
    _tx_desc = (rtl_desc_t*)(uintptr_t)(virt + off);
    _tx_desc_phy = phy + off;
    off += ring_bytes;
    _rx_desc = (rtl_desc_t*)(uintptr_t)(virt + off);
    _rx_desc_phy = phy + off;

    for (uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        _tx_buf[i] = _tx_base + (uintptr_t)i * ETH_BUF_SIZE;
        _tx_buf_phy[i] = (uint64_t)shm_phy_addr(_buf_shm,
                (ewokos_addr_t)(uintptr_t)_tx_buf[i]);
        _rx_buf[i] = _rx_base + (uintptr_t)i * ETH_BUF_SIZE;
        _rx_buf_phy[i] = (uint64_t)shm_phy_addr(_buf_shm,
                (ewokos_addr_t)(uintptr_t)_rx_buf[i]);
        if (_tx_buf_phy[i] == 0 || _rx_buf_phy[i] == 0) {
            klog("orin eth: payload phy addr failed\n");
            return -1;
        }
    }
    return 0;
}

static int mac_valid(const uint8_t* m) {
    int all0 = 1, allff = 1;
    for (int i = 0; i < 6; i++) {
        if (m[i] != 0x00) all0 = 0;
        if (m[i] != 0xff) allff = 0;
    }
    return !all0 && !allff && !(m[0] & 0x01); /* unicast */
}

static void mac_reset(void) {
    wr8(R_CFG9346, CFG_UNLOCK);
    wr8(R_CHIPCMD, CMD_RESET);
    for (volatile uint32_t i = 0; i < 1000000u; i++) {
        if ((rd8(R_CHIPCMD) & CMD_RESET) == 0)
            break;
    }
}

int bsp_eth_init(void) {
    orin_pcie_dev_t nic;
    /* C8 is BPMP power-gated after UEFI ExitBootServices, so an inherit ECAM
     * read RAS-faults.  Cold-own the root complex via BPMP (power/clock/reset
     * + P2U + LTSSM), then enumerate the RTL8168. */
    if (bsp_pcie_cold_own(ORIN_PCIE_CTL_C8) != 0) {
        klog("orin eth: PCIe C8 cold-own failed\n");
        return -1;
    }
    if (bsp_pcie_find_device(ORIN_PCIE_CTL_C8, ORIN_RTL8168_VENDOR,
                ORIN_RTL8168_DEVICE, &nic) != 0 &&
            bsp_pcie_find_device(ORIN_PCIE_CTL_C8, ORIN_RTL8168_VENDOR,
                ORIN_RTL8168_DEVICE2, &nic) != 0) {
        klog("orin eth: RTL8168 not found after cold-own\n");
        return -1;
    }
    bsp_pcie_link_info();
    if (mac_map(nic.bar0_phys, nic.bar0_size) != 0)
        return -1;

    mac_reset();

    /* MAC address: firmware normally programmed it; read IDR0..5. */
    for (int i = 0; i < 6; i++)
        _mac_addr[i] = rd8(R_MAC0 + i);
    if (!mac_valid(_mac_addr)) {
        /* Locally-administered unicast fallback so RX AcceptMyPhys works. */
        const uint8_t def[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
        memcpy(_mac_addr, def, 6);
        for (int i = 0; i < 6; i++)
            wr8(R_MAC0 + i, _mac_addr[i]);
        klog("orin eth: no firmware MAC, using %02x:%02x:%02x:%02x:%02x:%02x\n",
                _mac_addr[0], _mac_addr[1], _mac_addr[2],
                _mac_addr[3], _mac_addr[4], _mac_addr[5]);
    }

    if (dma_alloc_rings() != 0) {
        klog("orin eth: DMA ring alloc failed\n");
        return -1;
    }

    buf_range_release(_rx_base, 0, ETH_RING_SIZE);
    for (uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        uint32_t eor = (i == ETH_RING_SIZE - 1) ? DESC_RINGEND : 0;
        _rx_desc[i].addr = _rx_buf_phy[i];
        _rx_desc[i].opts2 = 0;
        _rx_desc[i].opts1 = DESC_OWN | eor | ETH_BUF_SIZE;
        _tx_desc[i].addr = _tx_buf_phy[i];
        _tx_desc[i].opts2 = 0;
        _tx_desc[i].opts1 = eor;
        _tx_busy[i] = 0;
    }
    _tx_prod = 0;
    _tx_cons = 0;
    _tx_committed = 0;
    _tx_pend_count = 0;
    _tx_free = ETH_RING_SIZE;
    _rx_cons = 0;
    _rxq_head = 0;
    _rxq_count = 0;
    dma_barrier();

    wr8(R_CFG9346, CFG_UNLOCK);
    wr32(R_TX_DESC_LO, (uint32_t)_tx_desc_phy);
    wr32(R_TX_DESC_HI, (uint32_t)(_tx_desc_phy >> 32));
    wr32(R_RX_DESC_LO, (uint32_t)_rx_desc_phy);
    wr32(R_RX_DESC_HI, (uint32_t)(_rx_desc_phy >> 32));

    wr32(R_TXCONFIG, TX_DMA_BURST | TX_IFG);
    wr32(R_RXCONFIG, RX_FIFO_THRESH | RX_DMA_BURST | RX_ACCEPT);
    wr16(R_RXMAXSIZE, ETH_BUF_SIZE);
    wr8(R_MAXTXPKT, 8064 >> 7);
    wr16(R_CPLUSCMD, CP_RXVLAN | CP_RXCHKSUM | PCIDAC | PCIMULRW);
    wr16(R_INTRMASK, 0);            /* polled: no interrupts */
    wr16(R_INTRSTATUS, 0xffff);

    wr8(R_CHIPCMD, CMD_RXENB | CMD_TXENB);
    wr8(R_CFG9346, CFG_LOCK);
    dma_barrier();

    _present = 1;
    klog("orin eth: RTL8168 up mac=%02x:%02x:%02x:%02x:%02x:%02x phystatus=%02x\n",
            _mac_addr[0], _mac_addr[1], _mac_addr[2],
            _mac_addr[3], _mac_addr[4], _mac_addr[5], rd8(R_PHYSTATUS));
    return 0;
}

int bsp_eth_read_mac(uint8_t mac[6]) {
    if (!_present)
        return -1;
    memcpy(mac, _mac_addr, 6);
    return 0;
}

void bsp_eth_poll(void) {
    if (!_present || _polling)
        return;
    _polling = 1;

    /* Reap only the descriptors between the consumer and the committed
     * producer, and only a bounded number per pass: each ownership check is a
     * non-cacheable load (~146ns measured on Orin), so an unbounded walk of a
     * 256-entry ring costs ~37us and the main loop spins on it continuously,
     * starving the reader/writer IPC handlers. */
    uint32_t reaped = 0;
    while (_tx_cons != _tx_committed && reaped < ETH_TX_REAP_BUDGET) {
        if (_tx_desc[_tx_cons].opts1 & DESC_OWN)
            break;
        _tx_busy[_tx_cons] = 0;
        _tx_free++;
        _tx_cons = (_tx_cons + 1u) % ETH_RING_SIZE;
        reaped++;
    }

    /*
     * Reap into the software queue rather than letting the reader consume the
     * ring directly: the main loop keeps draining the NIC ring even while the
     * reader is parked, so a burst is absorbed instead of overflowing the
     * device's own 256 descriptors.
     */
    uint32_t ready = 0;
    while (ready < ETH_POLL_BUDGET) {
        if (_rx_desc[(_rx_cons + ready) % ETH_RING_SIZE].opts1 & DESC_OWN)
            break;
        ready++;
    }
    buf_range_inval(_rx_base, _rx_cons, ready);

    uint32_t budget = ready;
    while (budget-- > 0) {
        uint32_t i = _rx_cons;
        uint32_t opts1 = _rx_desc[i].opts1;

        uint32_t pkt = opts1 & DESC_RXLEN_MASK;   /* includes 4-byte FCS */
        if (pkt >= 64 && pkt <= ETH_BUF_SIZE) {
            uint32_t len = pkt - 4;
            if (_rxq_count == ETH_RXQ_SIZE) {
                _rxq_full++;
                _rx_dropped++;
            } else {
                uint32_t slot = (_rxq_head + _rxq_count) % ETH_RXQ_SIZE;
                memcpy(_rxq[slot].data, _rx_buf[i], len);
                _rxq[slot].len = (uint16_t)len;
                _rxq_count++;
                _rx_packets++;
            }
        } else {
            _rx_dropped++;
            _rx_errors++;
            if (_rx_dropped <= 4u)
                klog("orin eth: rx drop desc=%u opts1=%08x pkt=%u\n",
                        i, opts1, pkt);
        }

        _rx_cons = (i + 1u) % ETH_RING_SIZE;
    }
    if (ready > 0) {
        uint32_t first = (_rx_cons + ETH_RING_SIZE - ready) % ETH_RING_SIZE;
        buf_range_release(_rx_base, first, ready);
        for (uint32_t k = 0; k < ready; k++) {
            uint32_t i = (first + k) % ETH_RING_SIZE;
            uint32_t eor = (i == ETH_RING_SIZE - 1) ? DESC_RINGEND : 0;
            _rx_desc[i].addr = _rx_buf_phy[i];
            _rx_desc[i].opts2 = 0;
            _rx_desc[i].opts1 = DESC_OWN | eor | ETH_BUF_SIZE;
        }
        dma_barrier();
    }

    /* Ack any latched interrupt status (polled mode). The MAC sits behind
     * PCIe, so each read/write pair is a full PCIe transaction; rate-limit it
     * instead of paying it on every poll. */
    if ((_poll_seq++ & 63u) == 0) {
        uint16_t st = rd16(R_INTRSTATUS);
        if (st != 0)
            wr16(R_INTRSTATUS, st);
    }
    _polling = 0;
}

int bsp_eth_pending_rx(void) {
    return _present ? (int)_rxq_count : 0;
}

int bsp_eth_can_write(void) {
    if (!_present)
        return 0;
    if (_tx_busy[_tx_prod] && (_tx_desc[_tx_prod].opts1 & DESC_OWN) == 0)
        _tx_busy[_tx_prod] = 0;
    return _tx_busy[_tx_prod] ? 0 : 1;
}

int bsp_eth_read(void* buf, uint32_t size) {
    if (!_present || buf == NULL || _rxq_count == 0)
        return 0;
    uint32_t len = _rxq[_rxq_head].len;
    if (len > size)
        len = size;
    memcpy(buf, _rxq[_rxq_head].data, len);
    _rxq_head = (_rxq_head + 1u) % ETH_RXQ_SIZE;
    _rxq_count--;
    return (int)len;
}

int bsp_eth_read_batch(void* buf, uint32_t size) {
    if (!_present || buf == NULL || _rxq_count == 0 || size == 0)
        return 0;
    if (_rxq_count == 0) {
        bsp_eth_poll();
        if (_rxq_count == 0)
            return -1;
    }
    uint8_t* out = (uint8_t*)buf;
    uint32_t pos = 0;
    uint32_t frames = 0;
    while (_rxq_count > 0 && frames < NETDEV_RX_BATCH_FRAMES) {
        uint32_t len = _rxq[_rxq_head].len;
        if (len + 2u > size - pos)
            break;
        out[pos] = (uint8_t)len;
        out[pos + 1u] = (uint8_t)(len >> 8);
        memcpy(out + pos + 2u, _rxq[_rxq_head].data, len);
        pos += len + 2u;
        _rxq_head = (_rxq_head + 1u) % ETH_RXQ_SIZE;
        _rxq_count--;
        frames++;
    }
    return pos > 0 ? (int)pos : -1;
}

int bsp_eth_write(const void* buf, uint32_t size) {
    if (!_present || buf == NULL || size == 0 || size > ETH_BUF_SIZE)
        return 0;
    uint64_t t0 = arch_ticks();
    uint32_t i = _tx_prod;
    if (_tx_free == 0) {
        /* Ring reported full: the reap may simply be behind, so ask the
           descriptor. This is the only non-cacheable read on the path. */
        if (_tx_busy[i] && (_tx_desc[i].opts1 & DESC_OWN) == 0) {
            _tx_busy[i] = 0;
            _tx_free++;
        }
        if (_tx_free == 0)
            return 0;
    }

    memcpy(_tx_buf[i], buf, size);
    _tx_desc[i].addr = _tx_buf_phy[i];
    _tx_desc[i].opts2 = 0;
    _tx_pend_len[_tx_pend_count++] = (uint16_t)size;
    _tx_busy[i] = 1;
    _tx_free--;
    _tx_prod = (i + 1u) % ETH_RING_SIZE;
    _tx_packets++;
    _tx_write_ticks += arch_ticks() - t0;
    _tx_write_calls++;
    return (int)size;
}

/*
 * Hand the queued descriptors to the MAC. The payload and the ownership bit
 * are published with one barrier each for the whole batch: a per-frame dsb sy
 * has to wait for every outstanding access in the system, PCIe included, and
 * measured ~20us per frame on Orin -- more than the copy it was protecting.
 */
void bsp_eth_kick_tx(void) {
    if (!_present || _tx_pend_count == 0)
        return;
    uint64_t t0 = arch_ticks();
    buf_range_clean(_tx_base, _tx_committed, _tx_pend_count);
    dma_barrier();
    uint32_t i = _tx_committed;
    for (uint32_t n = 0; n < _tx_pend_count; n++) {
        uint32_t eor = (i == ETH_RING_SIZE - 1) ? DESC_RINGEND : 0;
        _tx_desc[i].opts1 = DESC_OWN | DESC_FIRST | DESC_LAST | eor |
                (_tx_pend_len[n] & 0xffffu);
        i = (i + 1u) % ETH_RING_SIZE;
    }
    dma_barrier();
    _tx_committed = i;
    _tx_pend_count = 0;
    wr8(R_TXPOLL, NPQ);
    _tx_kick_ticks += arch_ticks() - t0;
    _tx_kick_calls++;
}

void bsp_eth_stats(char* buf, uint32_t size) {
    if (!_present) {
        snprintf(buf, size, "not present\n");
        return;
    }
    uint8_t ps = rd8(R_PHYSTATUS);
    const char* speed = (ps & PHY_1000) ? "1000" :
            (ps & PHY_100) ? "100" : (ps & PHY_10) ? "10" : "?";
    snprintf(buf, size,
            "link=%s%s speed=%s phystatus=%02x chipcmd=%02x\n"
            "rx=%u tx=%u dropped=%u errors=%u qfull=%u queued=%u\n"
            "rxcons=%u txprod=%u txconfig=%08x rxconfig=%08x cplus=%04x\n"
            "txwrite=%llu ticks/%llu calls  txkick=%llu ticks/%llu calls\n",
            (ps & PHY_LINK) ? "up" : "down",
            (ps & PHY_FULLDUP) ? "/full" : "/half",
            speed, ps, rd8(R_CHIPCMD),
            _rx_packets, _tx_packets, _rx_dropped, _rx_errors,
            _rxq_full, _rxq_count,
            _rx_cons, _tx_prod, rd32(R_TXCONFIG), rd32(R_RXCONFIG),
            rd16(R_CPLUSCMD),
            (unsigned long long)_tx_write_ticks, (unsigned long long)_tx_write_calls,
            (unsigned long long)_tx_kick_ticks, (unsigned long long)_tx_kick_calls);
}