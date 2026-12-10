#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>

#include <bsp/bsp_eth.h>
#include <k3_platform.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/sys.h>
#include <sysinfo.h>

#define K3_GMAC_VA 0x54000000ULL
#define K3_APMU_VA 0x54002000ULL

#define EQOS_MAC_CONFIG 0x000
#define EQOS_MAC_PACKET_FILTER 0x008
#define EQOS_MAC_RXQ_CTRL0 0x0a0
#define EQOS_MAC_HW_FEATURE1 0x120
#define EQOS_MAC_MDIO_ADDRESS 0x200
#define EQOS_MAC_MDIO_DATA 0x204
#define EQOS_MAC_ADDR0_HIGH 0x300
#define EQOS_MAC_ADDR0_LOW 0x304
#define EQOS_MTL_TXQ0_OPMODE 0xd00
#define EQOS_MTL_RXQ0_OPMODE 0xd30
#define EQOS_DMA_MODE 0x1000
#define EQOS_DMA_SYSBUS_MODE 0x1004
#define EQOS_DMA_CH0_CONTROL 0x1100
#define EQOS_DMA_CH0_TX_CONTROL 0x1104
#define EQOS_DMA_CH0_RX_CONTROL 0x1108
#define EQOS_DMA_CH0_TXDESC_HI 0x1110
#define EQOS_DMA_CH0_TXDESC_LO 0x1114
#define EQOS_DMA_CH0_RXDESC_HI 0x1118
#define EQOS_DMA_CH0_RXDESC_LO 0x111c
#define EQOS_DMA_CH0_TX_TAIL 0x1120
#define EQOS_DMA_CH0_RX_TAIL 0x1128
#define EQOS_DMA_CH0_TX_RING 0x112c
#define EQOS_DMA_CH0_RX_RING 0x1130

#define EQOS_MAC_TE (1U << 1)
#define EQOS_MAC_RE (1U << 0)
#define EQOS_MAC_DM (1U << 13)
#define EQOS_MAC_FES (1U << 14)
#define EQOS_MAC_PS (1U << 15)
#define EQOS_MAC_RA (1U << 31)
#define EQOS_MAC_PM (1U << 4)
#define EQOS_MAC_PR (1U << 0)

#define EQOS_MDIO_GB (1U << 0)
#define EQOS_MDIO_GOC_SHIFT 2
#define EQOS_MDIO_GOC_WRITE 1U
#define EQOS_MDIO_GOC_READ 3U
#define EQOS_MDIO_CR_SHIFT 8
#define EQOS_MDIO_CR 5U
#define EQOS_MDIO_RDA_SHIFT 16
#define EQOS_MDIO_PA_SHIFT 21

#define EQOS_MTL_TXQ_ENABLED (2U << 2)
#define EQOS_MTL_TX_TSF (1U << 1)
#define EQOS_MTL_RX_RSF (1U << 5)
#define EQOS_DMA_SWR (1U << 0)
#define EQOS_DMA_EAME (1U << 11)
#define EQOS_DMA_PBLX8 (1U << 16)
#define EQOS_DMA_TX_PBL_SHIFT 16
#define EQOS_DMA_RX_PBL_SHIFT 16
#define EQOS_DMA_RX_RBSZ_SHIFT 1
#define EQOS_DMA_TX_START (1U << 0)
#define EQOS_DMA_RX_START (1U << 0)

#define EQOS_DESC_OWN (1U << 31)
#define EQOS_DESC_FD (1U << 29)
#define EQOS_DESC_LD (1U << 28)
#define EQOS_DESC_BUF1V (1U << 24)
#define EQOS_RX_ERROR (1U << 15)
#define EQOS_RX_LEN_MASK 0x7fffU

#define PHY_BMCR 0
#define PHY_BMSR 1
#define PHY_PHYSID1 2
#define PHY_PHYSID2 3
#define PHY_ADVERTISE 4
#define PHY_STAT1000 10
#define PHY_STATUS 0x11
#define PHY_BMCR_RESET (1U << 15)
#define PHY_BMCR_ANENABLE (1U << 12)
#define PHY_BMCR_ANRESTART (1U << 9)
#define PHY_BMSR_LINK (1U << 2)
#define PHY_BMSR_ANEGCOMPLETE (1U << 5)
#define PHY_BMSR_100FULL (1U << 6)
#define PHY_BMSR_100HALF (1U << 7)
#define PHY_BMSR_10FULL (1U << 8)
#define PHY_BMSR_10HALF (1U << 9)
#define PHY_STATUS_1000FULL (1U << 12)
#define PHY_STATUS_1000HALF (1U << 13)

#define ETH_RING_SIZE 32U
#define ETH_BUF_SIZE 2048U
#define ETH_DESC_SIZE 16U
#define ETH_RXQ_SIZE 64U

typedef struct {
    volatile uint32_t des0;
    volatile uint32_t des1;
    volatile uint32_t des2;
    volatile uint32_t des3;
} eqos_desc_t;

typedef struct {
    uint16_t len;
    uint8_t data[ETH_BUF_SIZE];
} rx_slot_t;

static bool _present;
static k3_platform_data_t _platform;
static ewokos_addr_t _mac_base;
static ewokos_addr_t _apmu_base;
static uint8_t _mac[6];
static eqos_desc_t *_tx_desc;
static eqos_desc_t *_rx_desc;
static uint64_t _tx_desc_phy;
static uint64_t _rx_desc_phy;
static uint8_t *_tx_buf[ETH_RING_SIZE];
static uint8_t *_rx_buf[ETH_RING_SIZE];
static uint64_t _tx_buf_phy[ETH_RING_SIZE];
static uint64_t _rx_buf_phy[ETH_RING_SIZE];
static bool _tx_busy[ETH_RING_SIZE];
static uint32_t _tx_prod;
static uint32_t _rx_cons;
static rx_slot_t _rxq[ETH_RXQ_SIZE];
static uint32_t _rxq_head;
static uint32_t _rxq_count;
static uint32_t _rx_packets;
static uint32_t _tx_packets;
static uint32_t _rx_dropped;
static uint32_t _rx_errors;
static uint32_t _rx_queue_full;
static uint16_t _phy_id1;
static uint16_t _phy_id2;
static uint16_t _phy_bmsr;
static uint16_t _phy_status;
static uint32_t _speed = 10;
static bool _duplex;
static bool _link_up;
static int _link_generation;

static inline void dma_barrier(void) {
    __asm__ volatile("fence" ::: "memory");
}

static inline void reg_write32(ewokos_addr_t address, uint32_t value) {
    put32(address, value);
    dma_barrier();
}

static bool valid_mac(const uint8_t mac[6]) {
    uint8_t bits = 0;
    for(uint32_t i = 0; i < 6; i++)
        bits |= mac[i];
    return bits != 0 && (mac[0] & 1U) == 0;
}

static int mdio_wait_idle(void) {
    for(uint32_t i = 0; i < 100000; i++) {
        if((get32(_mac_base + EQOS_MAC_MDIO_ADDRESS) & EQOS_MDIO_GB) == 0)
            return 0;
    }
    return -1;
}

static int mdio_read(uint8_t phy, uint8_t reg, uint16_t *value) {
    uint32_t address;
    if(mdio_wait_idle() != 0)
        return -1;
    address = ((uint32_t)phy << EQOS_MDIO_PA_SHIFT) |
              ((uint32_t)reg << EQOS_MDIO_RDA_SHIFT) |
              (EQOS_MDIO_CR << EQOS_MDIO_CR_SHIFT) |
              (EQOS_MDIO_GOC_READ << EQOS_MDIO_GOC_SHIFT) | EQOS_MDIO_GB;
    reg_write32(_mac_base + EQOS_MAC_MDIO_ADDRESS, address);
    if(mdio_wait_idle() != 0)
        return -1;
    *value = (uint16_t)get32(_mac_base + EQOS_MAC_MDIO_DATA);
    return 0;
}

static int mdio_write(uint8_t phy, uint8_t reg, uint16_t value) {
    uint32_t address;
    if(mdio_wait_idle() != 0)
        return -1;
    reg_write32(_mac_base + EQOS_MAC_MDIO_DATA, value);
    address = ((uint32_t)phy << EQOS_MDIO_PA_SHIFT) |
              ((uint32_t)reg << EQOS_MDIO_RDA_SHIFT) |
              (EQOS_MDIO_CR << EQOS_MDIO_CR_SHIFT) |
              (EQOS_MDIO_GOC_WRITE << EQOS_MDIO_GOC_SHIFT) | EQOS_MDIO_GB;
    reg_write32(_mac_base + EQOS_MAC_MDIO_ADDRESS, address);
    return mdio_wait_idle();
}

static int phy_reset(void) {
    uint16_t value;
    if(mdio_write(_platform.phy_addr, PHY_BMCR, PHY_BMCR_RESET) != 0)
        return -1;
    for(uint32_t i = 0; i < 100000; i++) {
        if(mdio_read(_platform.phy_addr, PHY_BMCR, &value) == 0 &&
           (value & PHY_BMCR_RESET) == 0)
            break;
        usleep(1);
        if(i == 99999)
            return -1;
    }
    return mdio_write(_platform.phy_addr, PHY_BMCR,
                      PHY_BMCR_ANENABLE | PHY_BMCR_ANRESTART);
}

static int phy_poll_link(void) {
    uint16_t ctrl1000 = 0;
    bool link;
    bool complete;
    uint32_t speed;
    bool duplex;

    if(mdio_read(_platform.phy_addr, PHY_BMSR, &_phy_bmsr) != 0)
        return -1;
    link = (_phy_bmsr & PHY_BMSR_LINK) != 0;
    complete = (_phy_bmsr & PHY_BMSR_ANEGCOMPLETE) != 0;
    if(!link || !complete) {
        _link_up = false;
        return 0;
    }
    (void)mdio_read(_platform.phy_addr, PHY_STATUS, &_phy_status);
    (void)mdio_read(_platform.phy_addr, PHY_STAT1000, &ctrl1000);
    if((ctrl1000 & (PHY_STATUS_1000FULL | PHY_STATUS_1000HALF)) != 0) {
        speed = 1000;
        duplex = (ctrl1000 & PHY_STATUS_1000FULL) != 0;
    } else if((_phy_bmsr & (PHY_BMSR_100FULL | PHY_BMSR_100HALF)) != 0) {
        speed = 100;
        duplex = (_phy_bmsr & PHY_BMSR_100FULL) != 0;
    } else {
        speed = 10;
        duplex = (_phy_bmsr & PHY_BMSR_10FULL) != 0;
    }
    if(!_link_up || speed != _speed || duplex != _duplex)
        _link_generation++;
    _link_up = true;
    _speed = speed;
    _duplex = duplex;
    return 1;
}

static void mac_set_speed(void) {
    uint32_t config = get32(_mac_base + EQOS_MAC_CONFIG) &
                      ~(EQOS_MAC_FES | EQOS_MAC_PS | EQOS_MAC_DM);
    if(_speed == 100)
        config |= EQOS_MAC_PS | EQOS_MAC_FES;
    else if(_speed == 10)
        config |= EQOS_MAC_PS;
    if(_duplex)
        config |= EQOS_MAC_DM;
    reg_write32(_mac_base + EQOS_MAC_CONFIG, config);
}

static int eqos_dma_alloc(void) {
    uint32_t ring_bytes = ETH_RING_SIZE * ETH_DESC_SIZE;
    uint32_t total = ring_bytes * 2U + ETH_RING_SIZE * ETH_BUF_SIZE * 2U;
    ewokos_addr_t virt = dma_alloc(total);
    uint64_t phy;
    uint32_t offset = 0;

    if(virt == 0)
        return -1;
    phy = (uint64_t)dma_phy_addr(virt);
    if(phy == 0)
        return -1;
    memset((void *)(uintptr_t)virt, 0, total);
    _tx_desc = (eqos_desc_t *)(uintptr_t)(virt + offset);
    _tx_desc_phy = phy + offset;
    offset += ring_bytes;
    _rx_desc = (eqos_desc_t *)(uintptr_t)(virt + offset);
    _rx_desc_phy = phy + offset;
    offset += ring_bytes;
    for(uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        _tx_buf[i] = (uint8_t *)(uintptr_t)(virt + offset);
        _tx_buf_phy[i] = phy + offset;
        offset += ETH_BUF_SIZE;
        _rx_buf[i] = (uint8_t *)(uintptr_t)(virt + offset);
        _rx_buf_phy[i] = phy + offset;
        offset += ETH_BUF_SIZE;
    }
    return 0;
}

static int eqos_dma_reset(void) {
    reg_write32(_mac_base + EQOS_DMA_MODE,
                get32(_mac_base + EQOS_DMA_MODE) | EQOS_DMA_SWR);
    for(uint32_t i = 0; i < 100000; i++) {
        if((get32(_mac_base + EQOS_DMA_MODE) & EQOS_DMA_SWR) == 0)
            return 0;
    }
    return -1;
}

static void desc_set_addr(eqos_desc_t *desc, uint64_t phy) {
    desc->des0 = (uint32_t)phy;
    desc->des1 = (uint32_t)(phy >> 32);
}

static int eqos_start(void) {
    uint32_t config;
    uint16_t id1, id2;

    if(eqos_dma_alloc() != 0)
        return -1;
    for(uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        desc_set_addr(&_rx_desc[i], _rx_buf_phy[i]);
        _rx_desc[i].des2 = 0;
        _rx_desc[i].des3 = EQOS_DESC_OWN | EQOS_DESC_BUF1V;
        _tx_busy[i] = false;
    }
    dma_barrier();

    config = get32(_mac_base + EQOS_MAC_CONFIG) & ~(EQOS_MAC_TE | EQOS_MAC_RE);
    reg_write32(_mac_base + EQOS_MAC_CONFIG, config);
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_CONTROL,
                get32(_mac_base + EQOS_DMA_CH0_TX_CONTROL) & ~EQOS_DMA_TX_START);
    reg_write32(_mac_base + EQOS_DMA_CH0_RX_CONTROL,
                get32(_mac_base + EQOS_DMA_CH0_RX_CONTROL) & ~EQOS_DMA_RX_START);
    if(eqos_dma_reset() != 0)
        return -1;

    reg_write32(_mac_base + EQOS_DMA_SYSBUS_MODE,
                (2U << 16) | EQOS_DMA_EAME | (1U << 1) | (1U << 2) | (1U << 3));
    reg_write32(_mac_base + EQOS_DMA_CH0_CONTROL,
                get32(_mac_base + EQOS_DMA_CH0_CONTROL) | EQOS_DMA_PBLX8);
    config = get32(_mac_base + EQOS_DMA_CH0_TX_CONTROL) &
             ~((0x3fU << EQOS_DMA_TX_PBL_SHIFT) | EQOS_DMA_TX_START);
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_CONTROL,
                config | (32U << EQOS_DMA_TX_PBL_SHIFT) | (1U << 4));
    config = get32(_mac_base + EQOS_DMA_CH0_RX_CONTROL) &
             ~((0x3fU << EQOS_DMA_RX_PBL_SHIFT) |
               (0x3fffU << EQOS_DMA_RX_RBSZ_SHIFT) | EQOS_DMA_RX_START);
    reg_write32(_mac_base + EQOS_DMA_CH0_RX_CONTROL,
                config | (8U << EQOS_DMA_RX_PBL_SHIFT) |
                (ETH_BUF_SIZE << EQOS_DMA_RX_RBSZ_SHIFT));

    reg_write32(_mac_base + EQOS_DMA_CH0_TXDESC_HI, (uint32_t)(_tx_desc_phy >> 32));
    reg_write32(_mac_base + EQOS_DMA_CH0_TXDESC_LO, (uint32_t)_tx_desc_phy);
    reg_write32(_mac_base + EQOS_DMA_CH0_RXDESC_HI, (uint32_t)(_rx_desc_phy >> 32));
    reg_write32(_mac_base + EQOS_DMA_CH0_RXDESC_LO, (uint32_t)_rx_desc_phy);
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_RING, ETH_RING_SIZE - 1U);
    reg_write32(_mac_base + EQOS_DMA_CH0_RX_RING, ETH_RING_SIZE - 1U);
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_TAIL, (uint32_t)_tx_desc_phy);
    reg_write32(_mac_base + EQOS_DMA_CH0_RX_TAIL,
                (uint32_t)(_rx_desc_phy + (ETH_RING_SIZE - 1U) * ETH_DESC_SIZE));

    config = get32(_mac_base + EQOS_MTL_TXQ0_OPMODE);
    config &= ~((0x1ffU << 16) | (3U << 2));
    reg_write32(_mac_base + EQOS_MTL_TXQ0_OPMODE,
                config | (31U << 16) | EQOS_MTL_TXQ_ENABLED | EQOS_MTL_TX_TSF);
    config = get32(_mac_base + EQOS_MTL_RXQ0_OPMODE) & ~(0x3ffU << 20);
    reg_write32(_mac_base + EQOS_MTL_RXQ0_OPMODE,
                config | (31U << 20) | EQOS_MTL_RX_RSF);
    config = get32(_mac_base + EQOS_MAC_RXQ_CTRL0) & ~3U;
    reg_write32(_mac_base + EQOS_MAC_RXQ_CTRL0, config | 2U);

    reg_write32(_mac_base + EQOS_MAC_ADDR0_LOW,
                (uint32_t)_mac[0] | (uint32_t)_mac[1] << 8 |
                (uint32_t)_mac[2] << 16 | (uint32_t)_mac[3] << 24);
    reg_write32(_mac_base + EQOS_MAC_ADDR0_HIGH,
                (1U << 31) | (uint32_t)_mac[4] | (uint32_t)_mac[5] << 8);
    reg_write32(_mac_base + EQOS_MAC_PACKET_FILTER,
                EQOS_MAC_RA | EQOS_MAC_PM | EQOS_MAC_PR);

    if(mdio_read(_platform.phy_addr, PHY_PHYSID1, &id1) != 0 ||
       mdio_read(_platform.phy_addr, PHY_PHYSID2, &id2) != 0 ||
       (id1 == 0 && id2 == 0) || (id1 == 0xffff && id2 == 0xffff))
        return -1;
    _phy_id1 = id1;
    _phy_id2 = id2;
    if(phy_reset() != 0)
        return -1;
    for(uint32_t i = 0; i < 3000; i++) {
        int link = phy_poll_link();
        if(link > 0)
            break;
        if(link < 0)
            return -1;
        usleep(1000);
        if(i == 2999)
            return -1;
    }
    mac_set_speed();
    config = get32(_mac_base + EQOS_MAC_CONFIG) |
             EQOS_MAC_TE | EQOS_MAC_RE;
    reg_write32(_mac_base + EQOS_MAC_CONFIG, config);
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_CONTROL,
                get32(_mac_base + EQOS_DMA_CH0_TX_CONTROL) | EQOS_DMA_TX_START);
    reg_write32(_mac_base + EQOS_DMA_CH0_RX_CONTROL,
                get32(_mac_base + EQOS_DMA_CH0_RX_CONTROL) | EQOS_DMA_RX_START);
    return 0;
}

int bsp_eth_init(void) {
    sys_info_t info;
    uint32_t feature0, feature1, feature2;
    uint32_t mac_lo, mac_hi;

    if(sys_get_sys_info(&info) != 0)
        return -1;
    memcpy(&_platform, info.platform_data, sizeof(_platform));
    if(_platform.magic != K3_PLATFORM_DATA_MAGIC ||
       _platform.version != K3_PLATFORM_DATA_VERSION ||
       _platform.gmac_paddr == 0 || _platform.apmu_paddr == 0)
        return -1;
    if(syscall3(SYS_MEM_MAP, K3_GMAC_VA, _platform.gmac_paddr,
                _platform.gmac_size) != K3_GMAC_VA)
        return -1;
    if(syscall3(SYS_MEM_MAP, K3_APMU_VA, _platform.apmu_paddr, 0x1000) !=
       K3_APMU_VA)
        return -1;
    _mac_base = K3_GMAC_VA;
    _apmu_base = K3_APMU_VA;

    feature0 = get32(_mac_base + 0x11c);
    feature1 = get32(_mac_base + EQOS_MAC_HW_FEATURE1);
    feature2 = get32(_mac_base + 0x124);
    if((feature0 == 0 && feature1 == 0 && feature2 == 0) ||
       feature0 == 0xffffffffU || feature1 == 0xffffffffU ||
       feature2 == 0xffffffffU) {
        slog("k3 eth: EQOS hardware features unavailable\n");
        return -1;
    }

    reg_write32(_apmu_base + _platform.ctrl_offset,
                (get32(_apmu_base + _platform.ctrl_offset) & ~0x18U) | 0x08U);
    {
        uint32_t dline = get32(_apmu_base + _platform.dline_offset);
        dline |= 0x00010001U;
        dline &= ~((0xffU << 8) | (0xffU << 24));
        dline |= (_platform.rx_phase & 0xffU) << 8;
        dline |= (_platform.tx_phase & 0xffU) << 24;
        reg_write32(_apmu_base + _platform.dline_offset, dline);
    }

    mac_lo = get32(_mac_base + EQOS_MAC_ADDR0_LOW);
    mac_hi = get32(_mac_base + EQOS_MAC_ADDR0_HIGH);
    _mac[0] = (uint8_t)mac_lo;
    _mac[1] = (uint8_t)(mac_lo >> 8);
    _mac[2] = (uint8_t)(mac_lo >> 16);
    _mac[3] = (uint8_t)(mac_lo >> 24);
    _mac[4] = (uint8_t)mac_hi;
    _mac[5] = (uint8_t)(mac_hi >> 8);
    if(!valid_mac(_mac))
        memcpy(_mac, _platform.mac, 6);
    if(!valid_mac(_mac)) {
        slog("k3 eth: no valid MAC address\n");
        return -1;
    }
    if(eqos_start() != 0) {
        slog("k3 eth: EQOS start failed\n");
        return -1;
    }
    _present = true;
    _link_generation = _link_up ? 1 : 0;
    slog("k3 eth: EQOS ready base=%llx mac=%02x:%02x:%02x:%02x:%02x:%02x phy=%04x:%04x link=%u speed=%u\n",
         (unsigned long long)_platform.gmac_paddr,
         _mac[0], _mac[1], _mac[2], _mac[3], _mac[4], _mac[5],
         _phy_id1, _phy_id2, _link_up, _speed);
    return 0;
}

int bsp_eth_read_mac(uint8_t mac[6]) {
    if(!_present)
        return -1;
    memcpy(mac, _mac, 6);
    return 0;
}

void bsp_eth_poll(void) {
    if(!_present)
        return;
    for(uint32_t i = 0; i < ETH_RING_SIZE; i++) {
        if(_tx_busy[i] && (_tx_desc[i].des3 & EQOS_DESC_OWN) == 0)
            _tx_busy[i] = false;
    }
    for(uint32_t budget = 0; budget < ETH_RING_SIZE; budget++) {
        uint32_t i = _rx_cons;
        uint32_t des3 = _rx_desc[i].des3;
        uint32_t len = des3 & EQOS_RX_LEN_MASK;
        if((des3 & EQOS_DESC_OWN) != 0)
            break;
        dma_barrier();
        if((des3 & (EQOS_RX_ERROR | EQOS_DESC_FD | EQOS_DESC_LD)) ==
           (EQOS_DESC_FD | EQOS_DESC_LD) && len > 0 && len <= ETH_BUF_SIZE) {
            if(_rxq_count == ETH_RXQ_SIZE) {
                _rx_queue_full++;
                break;
            }
            uint32_t slot = (_rxq_head + _rxq_count) % ETH_RXQ_SIZE;
            memcpy(_rxq[slot].data, _rx_buf[i], len);
            _rxq[slot].len = (uint16_t)len;
            _rxq_count++;
            _rx_packets++;
        } else {
            _rx_dropped++;
            _rx_errors++;
        }
        desc_set_addr(&_rx_desc[i], _rx_buf_phy[i]);
        _rx_desc[i].des2 = 0;
        dma_barrier();
        _rx_desc[i].des3 = EQOS_DESC_OWN | EQOS_DESC_BUF1V;
        dma_barrier();
        reg_write32(_mac_base + EQOS_DMA_CH0_RX_TAIL,
                    (uint32_t)(_rx_desc_phy + i * ETH_DESC_SIZE));
        _rx_cons = (i + 1U) % ETH_RING_SIZE;
    }
    if(phy_poll_link() > 0)
        mac_set_speed();
}

int bsp_eth_pending_rx(void) {
    return _present ? (int)_rxq_count : 0;
}

int bsp_eth_can_write(void) {
    if(!_present)
        return 0;
    if(_tx_busy[_tx_prod] && (_tx_desc[_tx_prod].des3 & EQOS_DESC_OWN) == 0)
        _tx_busy[_tx_prod] = false;
    return _tx_busy[_tx_prod] ? 0 : 1;
}

int bsp_eth_read(void *buf, uint32_t size) {
    uint32_t len;
    if(!_present || buf == NULL || _rxq_count == 0)
        return 0;
    len = _rxq[_rxq_head].len;
    if(len > size)
        len = size;
    memcpy(buf, _rxq[_rxq_head].data, len);
    _rxq_head = (_rxq_head + 1U) % ETH_RXQ_SIZE;
    _rxq_count--;
    return (int)len;
}

int bsp_eth_write(const void *buf, uint32_t size) {
    uint32_t i;
    if(!_present || buf == NULL || size == 0 || size > ETH_BUF_SIZE)
        return 0;
    i = _tx_prod;
    if(_tx_busy[i] && (_tx_desc[i].des3 & EQOS_DESC_OWN) == 0)
        _tx_busy[i] = false;
    if(_tx_busy[i])
        return 0;
    memcpy(_tx_buf[i], buf, size);
    desc_set_addr(&_tx_desc[i], _tx_buf_phy[i]);
    _tx_desc[i].des2 = size;
    dma_barrier();
    _tx_desc[i].des3 = EQOS_DESC_OWN | EQOS_DESC_FD | EQOS_DESC_LD | size;
    dma_barrier();
    _tx_busy[i] = true;
    _tx_prod = (i + 1U) % ETH_RING_SIZE;
    reg_write32(_mac_base + EQOS_DMA_CH0_TX_TAIL,
                (uint32_t)(_tx_desc_phy + _tx_prod * ETH_DESC_SIZE));
    _tx_packets++;
    return (int)size;
}

int bsp_eth_link_query(int *generation) {
    if(!_present)
        return -1;
    if(generation != NULL)
        *generation = _link_generation;
    return 0;
}

void bsp_eth_stats(char *buf, uint32_t size) {
    if(!_present) {
        snprintf(buf, size, "not present\n");
        return;
    }
    snprintf(buf, size,
             "phy=%04x:%04x bmsr=%04x status=%04x link=%u speed=%u duplex=%u\n"
             "rx=%u tx=%u dropped=%u errors=%u queue_full=%u queued=%u\n",
             _phy_id1, _phy_id2, _phy_bmsr, _phy_status,
             _link_up, _speed, _duplex, _rx_packets, _tx_packets,
             _rx_dropped, _rx_errors, _rx_queue_full, _rxq_count);
}
