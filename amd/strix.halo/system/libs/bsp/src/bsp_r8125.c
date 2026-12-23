/* RTL8125 / RTL8168-family (r8169) polled Ethernet back end.
 *
 * Register offsets taken from the Linux r8169 driver (drivers/net/ethernet/
 * realtek/r8169_main.c).  The 8125 moves IntrMask/IntrStatus to 0x38/0x3c and
 * TxPoll to 0x90; descriptor rings are {opts1,opts2,addr64} with DescOwn in
 * opts1 bit31.  Polled (no interrupts) so it is independent of MSI/IOAPIC
 * bring-up, mirroring bsp_eth.c's rtl8139 backend.
 *
 * NOTE: untested on hardware.  The 8125 PHY usually needs the rtl_nic
 * firmware patch (rtl_nic/rtl8125*.fw) for full link training; r8125_phy_start()
 * applies it when the file is present and logs when it is not, matching
 * firmware_request_nowarn().  Selected only when no rtl8139 is present (see
 * bsp_eth.c). */
#include <bsp/bsp_eth.h>
#include <bsp/x86_pio.h>
#include <bsp/x86_pci_walk.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sysinfo.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>

#define R8125_BAR_VA   0x8200200000ULL

/* DMA ring buffers use uncached dma_alloc() memory; libc memcpy's
   rep movsb path is ~16x slower there than 16-byte SSE stores. */
static void r8125_copy(uint8_t *dst, const uint8_t *src, uint32_t bytes) {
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

/* This board exposes no COM1, so SYS_KPRINT (klog) is invisible; slog lands in
 * /dev/log, which is the only channel that reaches the operator here. */
#define R8125_LOG(...) slog(__VA_ARGS__)

/* r8169 register map */
#define MAC0            0x00
#define MAR0            0x08
#define TX_DESC_LOW     0x20
#define TX_DESC_HIGH    0x24
#define CHIP_CMD        0x37
#define TX_POLL_8125    0x90
#define INTR_MASK_8125  0x38
#define INTR_STAT_8125  0x3c
/* rtl8169_poll(): "At least the RTL8125B stops receiving after running out of
 * RX descriptors until RxOverflow is cleared." A polled driver that masks all
 * interrupts must still ack these, or the first overflow wedges RX for good
 * while TX keeps working. */
#define RX_OVERFLOW     0x0010
#define RX_FIFO_OVER    0x0040
#define TX_CONFIG       0x40
#define RX_CONFIG       0x44
#define CFG9346         0x50
#define CONFIG0         0x51
#define CONFIG1         0x52
#define CONFIG2         0x53
#define CONFIG3         0x54
#define CONFIG4         0x55
#define CONFIG5         0x56
#define PHYAR           0x60
#define PHY_STATUS      0x6c
#define RX_MAX_SIZE     0xda
#define CPLUS_CMD       0xe0
#define INTR_MITIGATE   0xe2
#define RX_DESC_LOW     0xe4
#define RX_DESC_HIGH    0xe8
#define MAX_TX_PKT      0xec
#define GPHY_OCP        0xb8

/* EPHY indirect access (r8169_main.c EPHYAR): the PCIe-side analog/serdes
   registers are reached through one 32-bit command register. */
#define EPHYAR              0x80
#define   EPHYAR_FLAG       0x80000000u
#define   EPHYAR_WRITE_CMD  0x80000000u
#define   EPHYAR_REG_MASK   0x1fu
#define   EPHYAR_REG_SHIFT  16
#define   EPHYAR_DATA_MASK  0xffffu

#define CMD_RESET       0x10
#define CMD_RX_ENB      0x08
#define CMD_TX_ENB      0x04
#define CFG_UNLOCK      0xc0
#define CFG_LOCK        0x00

#define RCR_AB          0x08
#define RCR_AM          0x04
#define RCR_APM         0x02
#define RCR_AAP         0x01
#define RX_PAUSE_SLOT_ON (1u << 11)   /* 8125b and later */
#define RX_DMA_BURST    (7u << 8)
/* rtl_init_rxcfg(): the 8125 (VER_61+) uses RX_FETCH_DFLT_8125, not the
 * RX_FIFO_THRESH the older r8168/r8169 chips take. */
#define RX_FETCH_DFLT_8125  (8u << 27)
/* rtl_set_rx_config_features(): 8125-only RxConfig bits, enabled by Linux
 * because NETIF_F_HW_VLAN_CTAG_RX is in the chip's default feature set.
 * Verified against a live r8169 register dump on this board: RxConfig reads
 * back 0x40c20f4e there, and bits 22/23 are exactly this pair. */
#define RX_VLAN_INNER_8125  (1u << 22)
#define RX_VLAN_OUTER_8125  (1u << 23)
#define RX_VLAN_8125        (RX_VLAN_INNER_8125 | RX_VLAN_OUTER_8125)
#define TCR_DMA_BURST   (7u << 8)
#define TCR_IFG         (3u << 24)

#define DESC_OWN        (1u << 31)
#define DESC_RING_END   (1u << 30)
#define DESC_FIRST      (1u << 29)
#define DESC_LAST       (1u << 28)
#define DESC_LEN_MASK   0x3fffu
/* RxStatusDesc: RxRES summarises CRC/runt/receive-watchdog errors. Linux drops
 * these (and any frame not carried in a single descriptor) before handing the
 * payload up; accepting them puts corrupt frames in front of the stack. */
#define DESC_RX_RES     (1u << 21)


#define TX_RING         128
#define RX_RING         128
/* Match Linux r8169's 16K RX buffers / RxMaxSize: this chip dislikes a low
 * RxMaxSize ("Low hurts. Let's disable the filtering"), and 0x3fff is the
 * largest size encodable in the descriptor length field. */
#define RX_BUF_SIZE     16384
#define RX_DESC_BUFSZ   (RX_BUF_SIZE - 1)
#define TX_BUF_SIZE     2048
#define RXQ_SLOTS       128
#define RX_MAX_FRAME    1514

/* DMA layout: both descriptor rings, then the TX buffers, then the RX buffers.
 * The RX area must start past the END of the TX area -- sizing it at 0x20000
 * while TX ran to 0x22000 aliased TX slots 60..63 onto RX slots 0..3, so once
 * TX wrapped that far the chip overwrote in-flight frames in both directions. */
#define RX_DESC_OFF     0x1000
#define TX_BUF_OFF      0x2000
#define RX_BUF_OFF      (TX_BUF_OFF + TX_RING * TX_BUF_SIZE)
#define DMA_TOTAL       (RX_BUF_OFF + RX_RING * RX_BUF_SIZE)

typedef struct { uint32_t opts1, opts2; uint64_t addr; } r8125_desc_t;

static volatile uint8_t *_regs;
static bool _present;
static uint8_t _pci_bus, _pci_dev, _pci_fn;
static uint8_t _mac[6];

static volatile r8125_desc_t *_tx_desc;
static volatile r8125_desc_t *_rx_desc;
static uint8_t *_tx_buf[TX_RING];
static uint8_t *_rx_buf[RX_RING];
static uint32_t _tx_phys[TX_RING];
static uint32_t _rx_phys[RX_RING];
static int _tx_cur, _tx_dirty;
static int _tx_count;
static int _rx_cur;
static uint32_t _tx_no_reap_polls;
static uint32_t _tx_stall_logs;
static uint32_t _tx_full_logs;
static uint32_t _rx_of_logs;
static uint32_t _rxq_full_logs;
static uint32_t _poll_seq;
static uint32_t _rx_pkts;
static uint32_t _rx_drops;
static uint32_t _rx_overflow_cnt;
static uint32_t _tx_pkts;
static uint32_t _tx_full_cnt;

static struct { uint16_t len; uint8_t data[RX_MAX_FRAME]; } _rxq[RXQ_SLOTS];
static int _rxq_head, _rxq_count;

static uint32_t rd32(uint32_t r) { return *(volatile uint32_t *)(_regs + r); }
static void wr32(uint32_t r, uint32_t v) { *(volatile uint32_t *)(_regs + r) = v; }
static uint16_t rd16(uint32_t r) { return *(volatile uint16_t *)(_regs + r); }
static void wr16(uint32_t r, uint16_t v) { *(volatile uint16_t *)(_regs + r) = v; }
static uint8_t rd8(uint32_t r) { return *(volatile uint8_t *)(_regs + r); }
static void wr8(uint32_t r, uint8_t v) { *(volatile uint8_t *)(_regs + r) = v; }

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return x86_pci_read32(bus, dev, func, off);
}
static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off, uint16_t v) {
    x86_pci_write16(bus, dev, func, off, v);
}

static uint32_t pci_cfg_read32_stable(uint8_t bus, uint8_t dev, uint8_t func,
        uint8_t off) {
    return pci_cfg_read32(bus, dev, func, off);
}

typedef struct { uint64_t *bar; } r8125_pci_ctx_t;

static int r8125_pci_match(const x86_pci_dev_t* d, void* p) {
    if(d->vendor != 0x10EC)
        return 0;
    /* 8125-only register map (TxPoll 0x90, IntrMask 0x38): the
     * 8168/8169 use TxPoll 0x38 / IntrMask 0x3c and a different
     * RxConfig, so do not claim them here. */
    if(d->device != 0x8125)
        return 0;
    _pci_bus = d->bus;
    _pci_dev = d->dev;
    _pci_fn = d->fn;
    pci_cfg_write16(d->bus, d->dev, d->fn, 0x04,
            (uint16_t)(pci_cfg_read32(d->bus, d->dev, d->fn, 0x04) | 0x0006));
    /* BAR2 = MMIO (BAR0 is I/O on these chips) */
    uint32_t lo = pci_cfg_read32_stable(d->bus, d->dev, d->fn, 0x18);
    if(lo & 1)
        return 0;
    r8125_pci_ctx_t* c = (r8125_pci_ctx_t*)p;
    *c->bar = lo & ~0xFu;
    if((lo & 0x6) == 0x4) {     /* 64-bit BAR2: high half in BAR3 */
        *c->bar |= (uint64_t)(pci_cfg_read32_stable(d->bus, d->dev,
                d->fn, 0x1c) & ~0xFu) << 32;
    }
    return 1;
}

static int r8125_find(uint64_t *bar) {
    r8125_pci_ctx_t c;
    c.bar = bar;
    return x86_pci_walk(r8125_pci_match, &c) == 1 ? 0 : -1;
}

/* ---- minimal PHY bring-up -------------------------------------------------
 * The 8125 reaches its PHY registers through the OCP window (r8168g_mdio_read/
 * write: GPHY_OCP, address = ocp_base + reg * 2, completion = OCPAR_FLAG).
 * Linux first runs the chip-specific rtl8125a_2_hw_phy_config() sequence (~40
 * paged register writes) and optionally an rtl_nic firmware patch, then lets
 * phylib program the standard MII advertisement and restart autonegotiation.
 * Only that last, standard part is implemented here: enough to give the link a
 * chance at 1000/100/10; the tuning sequence and firmware are still missing. */
#define OCP_STD_PHY_BASE 0xA400u
#define OCPAR_FLAG       0x80000000u
#define MII_BMCR         0x00
#define MII_ADVERTISE    0x04
#define MII_CTRL1000     0x09

static uint32_t _ocp_base = OCP_STD_PHY_BASE;

static int ocp_read(uint32_t reg) {
    if (reg & 0xffff0001u) {              /* rtl_ocp_reg_failure() */
        return -1;
    }
    wr32(GPHY_OCP, reg << 15);
    for (int i = 0; i < 25; i++) {       /* rtl_loop_wait_high(25, 10) */
        uint32_t v = rd32(GPHY_OCP);
        if (v & OCPAR_FLAG) {
            return (int)(v & 0xffffu);
        }
        usleep(10);
    }
    return -1;
}

static int ocp_write(uint32_t reg, uint32_t data) {
    if (reg & 0xffff0001u) {
        return -1;
    }
    wr32(GPHY_OCP, OCPAR_FLAG | (reg << 15) | data);
    for (int i = 0; i < 25; i++) {       /* rtl_loop_wait_low(25, 10) */
        if (!(rd32(GPHY_OCP) & OCPAR_FLAG)) {
            return 0;
        }
        usleep(10);
    }
    return -1;
}

/* reg 0x1f selects the page; every other register sits at ocp_base + reg * 2 */
static int phy_read(int reg) {
    if (reg == 0x1f) {
        return (_ocp_base == OCP_STD_PHY_BASE) ? 0 : (int)(_ocp_base >> 4);
    }
    if (_ocp_base != OCP_STD_PHY_BASE) {
        reg -= 0x10;
    }
    return ocp_read(_ocp_base + (uint32_t)reg * 2u);
}

static int phy_write(int reg, int value) {
    if (reg == 0x1f) {
        _ocp_base = value ? ((uint32_t)value << 4) : OCP_STD_PHY_BASE;
        return 0;
    }
    if (_ocp_base != OCP_STD_PHY_BASE) {
        reg -= 0x10;
    }
    return ocp_write(_ocp_base + (uint32_t)reg * 2u, (uint32_t)value);
}

/* ---- chip-specific PHY configuration (rtl8125a_2_hw_phy_config) ---------- */
#define MII_MMD_CTRL        13
#define MII_MMD_DATA        14
#define MII_MMD_CTRL_NOINCR 0x4000
#define MDIO_MMD_VEND2      31

/* clause-22 indirect MMD access: mmd_phy_indirect() + mmd_phy_write/read */
static void mmd_indirect(int devad, uint16_t regnum) {
    phy_write(MII_MMD_CTRL, devad);
    phy_write(MII_MMD_DATA, regnum);
    phy_write(MII_MMD_CTRL, devad | MII_MMD_CTRL_NOINCR);
}

static int mmd_write(int devad, uint32_t regnum, uint16_t val) {
    mmd_indirect(devad, (uint16_t)regnum);
    return phy_write(MII_MMD_DATA, val);
}

static int mmd_read(int devad, uint32_t regnum) {
    mmd_indirect(devad, (uint16_t)regnum);
    return phy_read(MII_MMD_DATA);
}

static int mmd_modify(int devad, uint32_t regnum, uint16_t mask, uint16_t val) {
    int cur = mmd_read(devad, regnum);
    if (cur < 0) {
        return cur;
    }
    return mmd_write(devad, regnum,
            (uint16_t)(((uint16_t)cur & ~mask) | (val & mask)));
}

/* phy_select_page()/phy_write_paged()/phy_modify_paged(): reg 0x1f = page */
static int phy_write_paged(int page, int reg, uint16_t val) {
    int old = phy_read(0x1f);
    int r;
    phy_write(0x1f, page);
    r = phy_write(reg, val);
    phy_write(0x1f, old);
    return r;
}

static int phy_modify(int reg, uint16_t mask, uint16_t val) {
    int cur = phy_read(reg);
    if (cur < 0) {
        return cur;
    }
    return phy_write(reg, (uint16_t)(((uint16_t)cur & ~mask) | (val & mask)));
}

static int phy_modify_paged(int page, int reg, uint16_t mask, uint16_t val) {
    int old = phy_read(0x1f);
    int r;
    phy_write(0x1f, page);
    r = phy_modify(reg, mask, val);
    phy_write(0x1f, old);
    return r;
}

/* rtl8125_phy_param() / r8168g_phy_param() */
static void rtl8125_phy_param(uint16_t parm, uint16_t mask, uint16_t val) {
    mmd_write(MDIO_MMD_VEND2, 0xb87c, parm);
    mmd_modify(MDIO_MMD_VEND2, 0xb87e, mask, val);
}

static void r8168g_phy_param(uint16_t parm, uint16_t mask, uint16_t val) {
    int old = phy_read(0x1f);
    phy_write(0x1f, 0x0a43);
    phy_write(0x13, parm);
    phy_modify(0x14, mask, val);
    phy_write(0x1f, old);
}

/* ---- rtl_nic firmware patch (r8169_firmware.c) ----------------------------
 * Linux runs r8169_apply_firmware() as the first step of both 8125 PHY
 * configs. The blob is optional there too (firmware_request_nowarn): without
 * the file the driver logs and continues with the register sequence alone. */
#define R8125_FW_DIR   "/usr/lib/firmware/rtl_nic/"
#define RTL_VER_SIZE   32
#define FW_OPCODE_SIZE 4
#define FW_INFO_SIZE   (4 + RTL_VER_SIZE + 4 + 4 + 1)   /* struct fw_info */
#define FW_MAX_SIZE    (256 * 1024)
#define OCPDR          0xb0                             /* MAC OCP data reg */
#define BMCR_RESET     0x8000

enum {
    FW_PHY_READ = 0x0, FW_PHY_DATA_OR = 0x1, FW_PHY_DATA_AND = 0x2,
    FW_PHY_BJMPN = 0x3, FW_PHY_MDIO_CHG = 0x4, FW_PHY_CLEAR_READCOUNT = 0x7,
    FW_PHY_WRITE = 0x8, FW_PHY_READCOUNT_EQ_SKIP = 0x9,
    FW_PHY_COMP_EQ_SKIPN = 0xa, FW_PHY_COMP_NEQ_SKIPN = 0xb,
    FW_PHY_WRITE_PREVIOUS = 0xc, FW_PHY_SKIPN = 0xd, FW_PHY_DELAY_MS = 0xe,
};

static uint32_t fw_le32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* r8168_mac_ocp_write/read(): OCPDR with the address << 15, no completion
 * poll (unlike the GPHY OCP window at 0xb8). */
static int mac_ocp_write(uint32_t reg, uint32_t data) {
    if (reg & 0xffff0001u) {
        return -1;                              /* rtl_ocp_reg_failure() */
    }
    wr32(OCPDR, OCPAR_FLAG | (reg << 15) | data);
    return 0;
}

static int mac_ocp_read(uint32_t reg) {
    if (reg & 0xffff0001u) {
        return -1;
    }
    wr32(OCPDR, reg << 15);
    /* Linux returns u16 here (__r8168_mac_ocp_read), so the completion flag in
     * bit 31 must not leak into the firmware's predata. */
    return (int)(rd32(OCPDR) & 0xffffu);
}

/* r8168_mac_ocp_modify() */
static void mac_ocp_modify(uint32_t reg, uint32_t mask, uint32_t val) {
    uint32_t data = (uint32_t)mac_ocp_read(reg);
    mac_ocp_write(reg, (data & ~mask) | val);
}

/* rtl_ephy_read()/rtl_ephy_write(): EPHYAR carries the register index in
   bits 20:16 and the data in 15:0; bit 31 is the busy/complete flag, set by
   the command write and cleared by the chip when it is done. rtl_loop_wait
   takes (usecs, n) in that order, so Linux's rtl_loop_wait_*(cond, 25, 10)
   is 10 tries 25us apart - usleep here is tick-quantized, so each try costs
   about a millisecond instead, which only lengthens the timeout. */
static uint16_t ephy_read(uint32_t reg) {
    wr32(EPHYAR, (reg & EPHYAR_REG_MASK) << EPHYAR_REG_SHIFT);
    for (int i = 0; i < 10; i++) {
        uint32_t v = rd32(EPHYAR);
        if (v & EPHYAR_FLAG) {
            return (uint16_t)(v & EPHYAR_DATA_MASK);
        }
        usleep(25);
    }
    return 0xffffu;   /* Linux returns ~0 on timeout */
}

static void ephy_write(uint32_t reg, uint16_t value) {
    wr32(EPHYAR, EPHYAR_WRITE_CMD | (uint32_t)value |
            ((reg & EPHYAR_REG_MASK) << EPHYAR_REG_SHIFT));
    for (int i = 0; i < 10; i++) {
        if (!(rd32(EPHYAR) & EPHYAR_FLAG)) {
            break;
        }
        usleep(25);
    }
    usleep(10);
}

typedef struct {
    uint16_t offset;
    uint16_t mask;
    uint16_t bits;
} ephy_info_t;

/* __rtl_ephy_init(): read-modify-write each entry. */
static void ephy_init(const ephy_info_t* e, int len) {
    while (len-- > 0) {
        uint16_t w = (uint16_t)((ephy_read(e->offset) & ~e->mask) | e->bits);
        ephy_write(e->offset, w);
        e++;
    }
}

/* rtl_hw_start_8125b() runs this before rtl_hw_start_8125_common(); without
   it the PCIe-side analog settings stay at their reset values. */
static const ephy_info_t e_info_8125b[] = {
    { 0x0b, 0xffff, 0xa908 },
    { 0x1e, 0xffff, 0x20eb },
    { 0x4b, 0xffff, 0xa908 },
    { 0x5e, 0xffff, 0x20eb },
    { 0x22, 0x0030, 0x0020 },
    { 0x62, 0x0030, 0x0020 },
};

/* mac_mcu_write/read(): the firmware switches between the PHY window and this
 * MAC window with PHY_MDIO_CHG; both share tp->ocp_base. */
static int fw_phy_write(int reg, int val) { return phy_write(reg, val); }
static int fw_phy_read(int reg) { return phy_read(reg); }

/* Link state is only visible through a register read, and the bring-up lines
 * go to /dev/log via R8125_LOG (see the macro above). */
static int _last_link = -1;

static void r8125_report_link(const char *tag) {
    uint32_t st = rd8(PHY_STATUS);
    int bmsr = phy_read(1);
    R8125_LOG("r8125: %s PHYstatus=%02x bmsr=%04x link=%d\n",
         tag, (unsigned)st, (unsigned)(bmsr & 0xffff), (bmsr & 0x4) ? 1 : 0);
}

static int fw_mcu_write(int reg, int val) {
    if (reg == 0x1f) {
        _ocp_base = (uint32_t)val << 4;
        return 0;
    }
    return mac_ocp_write(_ocp_base + (uint32_t)reg, (uint32_t)val);
}

static int fw_mcu_read(int reg) {
    return mac_ocp_read(_ocp_base + (uint32_t)reg);
}

/* rtl_fw_format_ok() */
static int fw_format_ok(const uint8_t* fw, uint32_t len,
                        const uint8_t** code, uint32_t* size) {
    if (len < FW_OPCODE_SIZE) {
        return -1;
    }
    if (fw_le32(fw) == 0) {                     /* header format */
        uint32_t start, n;
        uint8_t sum = 0;
        if (len < FW_INFO_SIZE) {
            return -1;
        }
        for (uint32_t i = 0; i < len; i++) {
            sum = (uint8_t)(sum + fw[i]);
        }
        if (sum != 0) {
            return -1;
        }
        start = fw_le32(fw + 4 + RTL_VER_SIZE);
        n = fw_le32(fw + 4 + RTL_VER_SIZE + 4);
        if (start > len || n > (len - start) / FW_OPCODE_SIZE) {
            return -1;
        }
        *code = fw + start;
        *size = n;
    }
    else {                                      /* raw action array */
        if (len % FW_OPCODE_SIZE) {
            return -1;
        }
        *code = fw;
        *size = len / FW_OPCODE_SIZE;
    }
    return 0;
}

/* rtl_fw_data_ok(): every jump must stay inside the action array */
static int fw_data_ok(const uint8_t* code, uint32_t size) {
    for (uint32_t i = 0; i < size; i++) {
        uint32_t action = fw_le32(code + i * FW_OPCODE_SIZE);
        uint32_t val = action & 0xffffu;
        uint32_t regno = (action & 0x0fff0000u) >> 16;
        switch (action >> 28) {
        case FW_PHY_READ:
        case FW_PHY_DATA_OR:
        case FW_PHY_DATA_AND:
        case FW_PHY_CLEAR_READCOUNT:
        case FW_PHY_WRITE:
        case FW_PHY_WRITE_PREVIOUS:
        case FW_PHY_DELAY_MS:
            break;
        case FW_PHY_MDIO_CHG:
            if (val > 1) {
                return -1;
            }
            break;
        case FW_PHY_BJMPN:
            if (regno > i) {
                return -1;
            }
            break;
        case FW_PHY_READCOUNT_EQ_SKIP:
            if (i + 2 >= size) {
                return -1;
            }
            break;
        case FW_PHY_COMP_EQ_SKIPN:
        case FW_PHY_COMP_NEQ_SKIPN:
        case FW_PHY_SKIPN:
            if (i + 1 + regno >= size) {
                return -1;
            }
            break;
        default:
            return -1;
        }
    }
    return 0;
}

/* rtl_fw_write_firmware(): signed index so a backward jump past the start
 * ends the run instead of wrapping, plus a step budget so a malformed blob
 * cannot spin forever. */
static int fw_run(const uint8_t* code, uint32_t size) {
    int predata = 0, count = 0;
    int (*wr)(int, int) = fw_phy_write;
    int (*rd)(int) = fw_phy_read;
    int32_t budget = (int32_t)size * 64 + 4096;

    for (int32_t i = 0; i < (int32_t)size; i++) {
        uint32_t action;
        uint32_t data, regno, op;

        if (--budget < 0) {
            return -1;
        }
        action = fw_le32(code + (uint32_t)i * FW_OPCODE_SIZE);
        data = action & 0xffffu;
        regno = (action & 0x0fff0000u) >> 16;
        op = action >> 28;

        switch (op) {
        case FW_PHY_READ:
            predata = rd((int)regno);
            if (predata < 0) {
                return -1;      /* OCP read timed out: stop, do not guess */
            }
            count++;
            break;
        case FW_PHY_DATA_OR:
            predata |= (int)data;
            break;
        case FW_PHY_DATA_AND:
            predata &= (int)data;
            break;
        case FW_PHY_BJMPN:
            i -= (int32_t)(regno + 1);
            break;
        case FW_PHY_MDIO_CHG:
            if (data) {
                wr = fw_mcu_write;
                rd = fw_mcu_read;
            }
            else {
                wr = fw_phy_write;
                rd = fw_phy_read;
            }
            break;
        case FW_PHY_CLEAR_READCOUNT:
            count = 0;
            break;
        case FW_PHY_WRITE:
            if (wr((int)regno, (int)data) != 0) {
                return -1;
            }
            break;
        case FW_PHY_READCOUNT_EQ_SKIP:
            if (count == (int)data) {
                i++;
            }
            break;
        case FW_PHY_COMP_EQ_SKIPN:
            if (predata == (int)data) {
                i += (int32_t)regno;
            }
            break;
        case FW_PHY_COMP_NEQ_SKIPN:
            if (predata != (int)data) {
                i += (int32_t)regno;
            }
            break;
        case FW_PHY_WRITE_PREVIOUS:
            if (wr((int)regno, predata) != 0) {
                return -1;
            }
            break;
        case FW_PHY_SKIPN:
            i += (int32_t)regno;
            break;
        case FW_PHY_DELAY_MS:
            usleep(data * 1000);
            break;
        default:
            return -1;
        }
    }
    return 0;
}

/* r8169_apply_firmware(): load, validate, run, then reset the OCP page and
 * wait out a PHY soft reset the patch may have started. */
static void r8125_apply_firmware(const char* name) {
    char path[128];
    uint8_t* fw;
    uint32_t len = 0;
    const uint8_t* code = NULL;
    uint32_t size = 0;
    int fd;

    snprintf(path, sizeof(path), "%s%s", R8125_FW_DIR, name);
    fd = open(path, O_RDONLY);
    if (fd < 0) {
        R8125_LOG("r8125: rtl_nic firmware %s not present (optional in Linux)\n",
             name);
        return;
    }
    fw = (uint8_t*)malloc(FW_MAX_SIZE);
    if (fw == NULL) {
        close(fd);
        return;
    }
    while (len < FW_MAX_SIZE) {
        int r = read(fd, fw + len, FW_MAX_SIZE - len);
        if (r <= 0) {
            break;
        }
        len += (uint32_t)r;
    }
    close(fd);
    if (len == 0 || len == FW_MAX_SIZE) {
        R8125_LOG("r8125: rtl_nic firmware %s unreadable or too large\n", name);
        free(fw);
        return;
    }
    if (fw_format_ok(fw, len, &code, &size) != 0 ||
            fw_data_ok(code, size) != 0) {
        R8125_LOG("r8125: rtl_nic firmware %s rejected by validation\n", name);
        free(fw);
        return;
    }
    R8125_LOG("r8125: applying rtl_nic firmware %s (%u actions)\n", name, size);
    if (fw_run(code, size) != 0) {
        R8125_LOG("r8125: rtl_nic firmware %s aborted\n", name);
    }
    free(fw);

    _ocp_base = OCP_STD_PHY_BASE;       /* one firmware leaves the page dirty */
    for (int i = 0; i < 12; i++) {      /* 12 x 50ms, Linux polls up to 600ms */
        int bmcr = phy_read(MII_BMCR);
        if (bmcr < 0 || !(bmcr & BMCR_RESET)) {
            break;
        }
        usleep(50000);
    }
}

static void rtl8125a_2_hw_phy_config(void) {
    int i;

    phy_modify_paged(0xad4, 0x17, 0x0000, 0x0010);
    phy_modify_paged(0xad1, 0x13, 0x03ff, 0x03ff);
    phy_modify_paged(0xad3, 0x11, 0x003f, 0x0006);
    phy_modify_paged(0xac0, 0x14, 0x1100, 0x0000);
    phy_modify_paged(0xacc, 0x10, 0x0003, 0x0002);
    phy_modify_paged(0xad4, 0x10, 0x00e7, 0x0044);
    phy_modify_paged(0xac1, 0x12, 0x0080, 0x0000);
    phy_modify_paged(0xac8, 0x10, 0x0300, 0x0000);
    phy_modify_paged(0xac5, 0x17, 0x0007, 0x0002);
    phy_write_paged(0xad4, 0x16, 0x00a8);
    phy_write_paged(0xac5, 0x16, 0x01ff);
    phy_modify_paged(0xac8, 0x15, 0x00f0, 0x0030);

    rtl8125_phy_param(0x80a2, 0xffff, 0x0153);
    rtl8125_phy_param(0x809c, 0xffff, 0x0153);

    phy_write(0x1f, 0x0a43);
    phy_write(0x13, 0x81B3);
    phy_write(0x14, 0x0043);
    phy_write(0x14, 0x00A7);
    phy_write(0x14, 0x00D6);
    phy_write(0x14, 0x00EC);
    phy_write(0x14, 0x00F6);
    phy_write(0x14, 0x00FB);
    phy_write(0x14, 0x00FD);
    phy_write(0x14, 0x00FF);
    phy_write(0x14, 0x00BB);
    phy_write(0x14, 0x0058);
    phy_write(0x14, 0x0029);
    phy_write(0x14, 0x0013);
    phy_write(0x14, 0x0009);
    phy_write(0x14, 0x0004);
    phy_write(0x14, 0x0002);
    for (i = 0; i < 25; i++) {
        phy_write(0x14, 0x0000);
    }
    phy_write(0x1f, 0x0000);

    r8168g_phy_param(0x8257, 0xffff, 0x020F);
    r8168g_phy_param(0x80ea, 0xffff, 0x7843);

    /* r8169_apply_firmware(): the optional rtl_nic patch is not implemented */

    phy_modify_paged(0xd06, 0x14, 0x0000, 0x2000);

    r8168g_phy_param(0x81a2, 0x0000, 0x0100);

    phy_modify_paged(0xb54, 0x16, 0xff00, 0xdb00);
    phy_modify_paged(0xa45, 0x12, 0x0001, 0x0000);
    phy_modify_paged(0xa5d, 0x12, 0x0000, 0x0020);
    phy_modify_paged(0xad4, 0x17, 0x0010, 0x0000);
    phy_modify_paged(0xa86, 0x15, 0x0001, 0x0000);
    /* rtl8168g_enable_gphy_10m() */
    phy_modify_paged(0x0a44, 0x11, 0x0000, 0x0800);
    /* rtl8168g_disable_aldps() */
    phy_modify_paged(0x0a43, 0x10, 0x0004, 0x0000);
    /* rtl8125_config_eee_phy() = rtl8168g_config_eee_phy() + common */
    phy_modify_paged(0x0a43, 0x11, 0x0000, 0x0010);
    phy_modify_paged(0xa6d, 0x14, 0x0010, 0x0000);
    phy_modify_paged(0xa42, 0x14, 0x0080, 0x0000);
    phy_modify_paged(0xa4a, 0x11, 0x0200, 0x0000);
}

/* rtl8125b_hw_phy_config(): the RTL8125B (XID 641) sequence. Linux runs
 * r8169_apply_firmware() as the first line of its version of this function;
 * here the caller (r8125_phy_start) applies rtl8125b-2.fw immediately before
 * calling it, so the resulting register order is the same. */
static void rtl8125b_hw_phy_config(void) {
    /* rtl8168g_enable_gphy_10m() */
    phy_modify_paged(0x0a44, 0x11, 0x0000, 0x0800);

    phy_modify_paged(0xac4, 0x13, 0x00f0, 0x0090);
    phy_modify_paged(0xad3, 0x10, 0x0003, 0x0001);

    rtl8125_phy_param(0x80f5, 0xffff, 0x760e);
    rtl8125_phy_param(0x8107, 0xffff, 0x360e);
    rtl8125_phy_param(0x8551, 0xff00, 0x0800);

    phy_modify_paged(0xbf0, 0x10, 0xe000, 0xa000);
    phy_modify_paged(0xbf4, 0x13, 0x0f00, 0x0300);

    r8168g_phy_param(0x8044, 0xffff, 0x2417);
    r8168g_phy_param(0x804a, 0xffff, 0x2417);
    r8168g_phy_param(0x8050, 0xffff, 0x2417);
    r8168g_phy_param(0x8056, 0xffff, 0x2417);
    r8168g_phy_param(0x805c, 0xffff, 0x2417);
    r8168g_phy_param(0x8062, 0xffff, 0x2417);
    r8168g_phy_param(0x8068, 0xffff, 0x2417);
    r8168g_phy_param(0x806e, 0xffff, 0x2417);
    r8168g_phy_param(0x8074, 0xffff, 0x2417);
    r8168g_phy_param(0x807a, 0xffff, 0x2417);

    phy_modify_paged(0xa4c, 0x15, 0x0000, 0x0040);
    phy_modify_paged(0xbf8, 0x12, 0xe000, 0xa000);

    /* rtl8125_legacy_force_mode() */
    phy_modify_paged(0xa5b, 0x12, 0x8000, 0x0000);
    /* rtl8168g_disable_aldps() */
    phy_modify_paged(0x0a43, 0x10, 0x0004, 0x0000);
    /* rtl8125_config_eee_phy() */
    phy_modify_paged(0x0a43, 0x11, 0x0000, 0x0010);
    phy_modify_paged(0xa6d, 0x14, 0x0010, 0x0000);
    phy_modify_paged(0xa42, 0x14, 0x0080, 0x0000);
    phy_modify_paged(0xa4a, 0x11, 0x0200, 0x0000);
}

static void r8125_phy_start(uint32_t xid) {
    int id1 = phy_read(2);               /* MII_PHYSID1 */
    int id2 = phy_read(3);               /* MII_PHYSID2 */
    /* rtl8169_get_chip_version(): xid = (TxConfig >> 20) & 0xfcf, matched
     * against mask 0x7cf - 0x609 is the 8125A, 0x641 the 8125B (this board:
     * "r8169 ... RTL8125B, XID 641" in the real machine's kernel log).
     * Linux reads it at probe time, before TxConfig is ever written; r8125_init
     * now does the same and passes it in, because this function runs after
     * init programmed TxConfig = (7<<8)|(3<<24), which zeroes the whole
     * bits 27:20 XID field and made every chip land in the "unknown XID"
     * branch - no 8125B PHY config, no rtl_nic firmware. */

    R8125_LOG("r8125: phy id %04x:%04x xid %03x\n", (unsigned)id1, (unsigned)id2,
         (unsigned)(xid & 0x7cf));
    if ((xid & 0x7cf) == 0x641) {
        R8125_LOG("r8125: RTL8125B PHY config\n");
        r8125_apply_firmware("rtl8125b-2.fw");
        rtl8125b_hw_phy_config();
    }
    else if ((xid & 0x7cf) == 0x609) {
        R8125_LOG("r8125: RTL8125A PHY config\n");
        r8125_apply_firmware("rtl8125a-3.fw");
        rtl8125a_2_hw_phy_config();
    }
    else {
        R8125_LOG("r8125: unknown XID, skipping chip-specific PHY config\n");
    }
    phy_write(MII_ADVERTISE, 0x01E1);    /* 100FD/100HD/10FD/10HD + selector */
    phy_write(MII_CTRL1000, 0x0300);     /* 1000FD/1000HD */
    phy_write(MII_BMCR, 0x1200);         /* ANEG_ENABLE | RESTART_ANEG */
}

/* rtl_hw_start_8125_common(): every 8125 generation runs this before the rings
 * are handed to the chip (Linux r8169_main.c:3861). Two of the steps are
 * load-bearing for a driver that programs the classic 16-byte descriptors and
 * a single RxDescArray:
 *   - 0xeb58 bit0 must be clear ("disable new tx descriptor format"), else the
 *     opts1/opts2/addr descriptors are misread;
 *   - RSS_CTRL / Q_NUM_CTRL must be 0, else frames are steered to queues whose
 *     rings were never programmed.
 * The rest is the MAC tuning Linux applies. Untested on hardware (QEMU has no
 * RTL8125 model): values copied verbatim, with the VER_63 (8125B) branches
 * selected by XID 0x641. usleep() here is tick-quantized, so the 1us 0xeb54
 * pulse and the 10us 0xe00e poll are correspondingly longer - both are
 * set-then-clear / wait-until, so a longer duration is harmless. */
#define RSS_CTRL_8125    0x4500
#define Q_NUM_CTRL_8125  0x4800
#define MISC_REG         0xf0
#define RXDV_GATED_EN    (1u << 19)
#define RDY_TO_L23       (1u << 1)

static void r8125_hw_start_8125_common(bool is_8125b) {
    wr8(CONFIG3, rd8(CONFIG3) & ~RDY_TO_L23);   /* L2/L3 reset workaround */
    wr16(0x382, 0x221b);
    wr32(RSS_CTRL_8125, 0);
    wr16(Q_NUM_CTRL_8125, 0);

    mac_ocp_modify(0xd40a, 0x0010, 0x0000);      /* disable UPS */
    wr8(CONFIG1, rd8(CONFIG1) & ~0x10u);

    mac_ocp_write(0xc140, 0xffff);
    mac_ocp_write(0xc142, 0xffff);

    mac_ocp_modify(0xd3e2, 0x0fff, 0x03a9);
    mac_ocp_modify(0xd3e4, 0x00ff, 0x0000);
    mac_ocp_modify(0xe860, 0x0000, 0x0080);

    mac_ocp_modify(0xeb58, 0x0001, 0x0000);      /* disable new tx descriptor format */

    mac_ocp_modify(0xe614, 0x0700, is_8125b ? 0x0200 : 0x0300);
    mac_ocp_modify(0xe63e, 0x0c30, is_8125b ? 0x0000 : 0x0020);

    mac_ocp_modify(0xc0b4, 0x0000, 0x000c);
    mac_ocp_modify(0xeb6a, 0x00ff, 0x0033);
    mac_ocp_modify(0xeb50, 0x03e0, 0x0040);
    mac_ocp_modify(0xe056, 0x00f0, 0x0000);
    mac_ocp_modify(0xe040, 0x1000, 0x0000);
    mac_ocp_modify(0xea1c, 0x0003, 0x0001);
    mac_ocp_modify(0xea1c, 0x0004, 0x0000);
    mac_ocp_modify(0xe0c0, 0x4f0f, 0x4403);
    mac_ocp_modify(0xe052, 0x0080, 0x0068);
    mac_ocp_modify(0xd430, 0x0fff, 0x047f);

    mac_ocp_modify(0xea1c, 0x0004, 0x0000);
    mac_ocp_modify(0xeb54, 0x0000, 0x0001);
    usleep(1);
    mac_ocp_modify(0xeb54, 0x0001, 0x0000);
    wr16(0x1880, rd16(0x1880) & ~0x0030);

    mac_ocp_write(0xe098, 0xc302);

    /* rtl_loop_wait_low(rtl_mac_ocp_e00e_cond, 1000, 10): 0xe00e bit13 low.
     * rtl_loop_wait(tp, c, usecs, n, high) takes the delay first, so this is
     * 10 tries 1ms apart - not 1000 tries 10us apart. */
    for (int i = 0; i < 10; i++) {
        if ((mac_ocp_read(0xe00e) & (1 << 13)) == 0) {
            break;
        }
        usleep(1000);
    }

    wr32(MISC_REG, rd32(MISC_REG) & ~RXDV_GATED_EN);   /* rtl_disable_rxdvgate */
}

int r8125_init(void) {
    uint64_t bar = 0;
    ewokos_addr_t dma;
    uint32_t phys;
    int i;

    if (_present) return 0;
    if (r8125_find(&bar) != 0 || bar == 0) {
        R8125_LOG("r8125: init failed - no 10ec:8125 found\n");
        return -1;
    }
    if (syscall3(SYS_MEM_MAP_NOCACHE, R8125_BAR_VA, bar, 0x10000) !=
            (ewokos_addr_t)R8125_BAR_VA) {
        R8125_LOG("r8125: init failed - BAR map bar=%llx\n",
             (unsigned long long)bar);
        return -1;
    }
    _regs = (volatile uint8_t *)(uintptr_t)R8125_BAR_VA;

    /* Linux reads the XID at probe time - before the chip is ever reset and
     * long before TxConfig is written, whose bits 27:20 are the XID field.
     * Reading it after the TxConfig write below yields 0x000 and every chip
     * falls into the "unknown XID" branch (no 8125B PHY config, no rtl_nic
     * firmware); reading it before the reset also matches Linux exactly. */
    uint32_t xid = (rd32(TX_CONFIG) >> 20) & 0xfcf;
    bool is_8125b = ((xid & 0x7cf) == 0x641);

    wr8(CFG9346, CFG_UNLOCK);
    wr8(CHIP_CMD, CMD_RESET);
    for (i = 0; i < 1000 && (rd8(CHIP_CMD) & CMD_RESET); i++) usleep(1000);
    if (rd8(CHIP_CMD) & CMD_RESET) {
        R8125_LOG("r8125: init failed - chip reset did not complete\n");
        return -1;
    }

    for (i = 0; i < 6; i++) _mac[i] = rd8(MAC0 + i);

    /* rtl_hw_start_8125b(): EPHY init first, then the common sequence. The
     * per-chip e_info table belongs to the 8125B; other 8125 variants run
     * their own hw_start in Linux. */
    if (is_8125b) {
        ephy_init(e_info_8125b,
                (int)(sizeof(e_info_8125b) / sizeof(e_info_8125b[0])));
    }
    /* before any ring/register programming, exactly where Linux runs it */
    r8125_hw_start_8125_common(is_8125b);

    dma = dma_alloc(DMA_TOTAL);
    if (dma == 0) {
        R8125_LOG("r8125: init failed - dma_alloc(%u)\n", (unsigned)DMA_TOTAL);
        return -1;
    }
    phys = (uint32_t)dma_phy_addr(dma);
    memset((void *)dma, 0, DMA_TOTAL);

    _tx_desc = (volatile r8125_desc_t *)(uintptr_t)dma;
    _rx_desc = (volatile r8125_desc_t *)(uintptr_t)(dma + RX_DESC_OFF);
    for (i = 0; i < TX_RING; i++) {
        _tx_buf[i] = (uint8_t *)(uintptr_t)(dma + TX_BUF_OFF + i * TX_BUF_SIZE);
        _tx_phys[i] = phys + TX_BUF_OFF + i * TX_BUF_SIZE;
    }
    for (i = 0; i < RX_RING; i++) {
        _rx_buf[i] = (uint8_t *)(uintptr_t)(dma + RX_BUF_OFF + i * RX_BUF_SIZE);
        _rx_phys[i] = phys + RX_BUF_OFF + i * RX_BUF_SIZE;
        _rx_desc[i].opts1 = DESC_OWN | RX_DESC_BUFSZ |
                            (i == RX_RING - 1 ? DESC_RING_END : 0);
        _rx_desc[i].opts2 = 0;
        _rx_desc[i].addr = _rx_phys[i];
    }
    _tx_cur = _tx_dirty = _rx_cur = 0;
    _tx_count = 0;
    _rxq_head = _rxq_count = 0;

    wr32(TX_DESC_LOW, phys);
    wr32(TX_DESC_HIGH, 0);
    wr32(RX_DESC_LOW, phys + RX_DESC_OFF);
    wr32(RX_DESC_HIGH, 0);
    /* rtl_set_rx_max_size(): "Low hurts. Let's disable the filtering." */
    wr16(RX_MAX_SIZE, RX_BUF_SIZE);
    /* rtl_init_rxcfg(): VER_61 gets RX_FETCH_DFLT_8125 | RX_DMA_BURST, VER_63
     * and later add RX_PAUSE_SLOT_ON. netd only implements IPv4/ARP and drops
     * multicast frames itself, so do not drain the descriptor ring for
     * irrelevant multicast traffic. */
    wr32(RX_CONFIG, RCR_AB | RCR_APM | RX_DMA_BURST | RX_FETCH_DFLT_8125 |
            RX_VLAN_8125 | (is_8125b ? RX_PAUSE_SLOT_ON : 0));
    wr32(MAR0 + 0, 0);
    wr32(MAR0 + 4, 0);
    wr32(TX_CONFIG, TCR_DMA_BURST | TCR_IFG);
    wr16(INTR_MITIGATE, 0);
    wr32(INTR_MASK_8125, 0);      /* polled */
    wr32(INTR_STAT_8125, 0xFFFFFFFF);
    wr8(CHIP_CMD, CMD_RX_ENB | CMD_TX_ENB);
    wr8(CFG9346, CFG_LOCK);

    r8125_phy_start(xid);

    _present = true;
    R8125_LOG("r8125: MAC %02x:%02x:%02x:%02x:%02x:%02x up (polled)\n",
        _mac[0], _mac[1], _mac[2], _mac[3], _mac[4], _mac[5]);
    r8125_report_link("after init");
    return 0;
}

uint16_t r8125_irq_devid(void) {
    if(!_present) return 0;
    return (uint16_t)(((uint16_t)_pci_bus << 8) |
            ((uint16_t)_pci_dev << 3) | _pci_fn);
}

uint32_t r8125_irq_ack(void) {
    if(!_present) return 0;
    uint32_t st = rd32(INTR_STAT_8125);
    if(st != 0)
        wr32(INTR_STAT_8125, st);
    return st;
}

void r8125_irq_enable(int enable) {
    if(!_present) return;
    wr32(INTR_MASK_8125, 0);
    wr32(INTR_STAT_8125, 0xFFFFFFFFu);
    if(enable)
        wr32(INTR_MASK_8125, 0x00000023u); /* RxOK | RxErr | LinkChg */
}

int r8125_read_mac(uint8_t mac[6]) {
    if (!_present) return -1;
    memcpy(mac, _mac, 6);
    return 0;
}

void r8125_poll(void) {
    int budget = RX_RING;
    if (!_present) return;

    if ((_poll_seq & 0x7fffu) == 0) {
        R8125_LOG("r8125: stats polls=%u rx=%u drops=%u ovf=%u tx=%u full=%u q=%d/%d\n",
                (unsigned)_poll_seq, (unsigned)_rx_pkts,
                (unsigned)_rx_drops, (unsigned)_rx_overflow_cnt,
                (unsigned)_tx_pkts, (unsigned)_tx_full_cnt,
                _rxq_count, (int)RXQ_SLOTS);
    }
    _poll_seq++;

    {
        int link = (rd8(PHY_STATUS) & 0x01) ? 1 : 0;
        if (link != _last_link) {
            _last_link = link;
            r8125_report_link(link ? "link up" : "link down");
        }
    }

    uint32_t reaped = 0;
    while (_tx_count > 0) {
        if (_tx_desc[_tx_dirty].opts1 & DESC_OWN) break;
        _tx_dirty = (_tx_dirty + 1) % TX_RING;
        _tx_count--;
        reaped++;
    }
    /*
     * Re-kick only after a completion was reaped and more frames remain
     * (Linux rtl_tx does the same). Re-writing TxPoll on every poll while the
     * chip still owns the current descriptor can retrigger/reorder TX under a
     * burst; at the same time a genuinely lost doorbell must not wedge TX, so
     * a bounded retry after repeated no-reap polls keeps that recovery.
     */
    if (reaped > 0) {
        _tx_no_reap_polls = 0;
        if (_tx_count > 0) {
            wr16(TX_POLL_8125, 1);
        }
    } else if (_tx_count > 0) {
        _tx_no_reap_polls++;
        if (_tx_no_reap_polls == 16 || _tx_no_reap_polls == 256) {
            if (_tx_stall_logs < 16) {
                _tx_stall_logs++;
                R8125_LOG("r8125: tx no-reap polls=%u dirty=%d cur=%d cnt=%d opts1=%08x opts2=%08x\n",
                        (unsigned)_tx_no_reap_polls, _tx_dirty, _tx_cur, _tx_count,
                        (unsigned)_tx_desc[_tx_dirty].opts1,
                        (unsigned)_tx_desc[_tx_dirty].opts2);
            }
        }
        if ((_tx_no_reap_polls & 15u) == 0) {
            wr16(TX_POLL_8125, 1);
        }
    } else {
        _tx_no_reap_polls = 0;
    }

    while (budget-- > 0) {
        r8125_desc_t *d = &_rx_desc[_rx_cur];
        uint32_t st = d->opts1;
        uint32_t len;
        if (st & DESC_OWN) break;
        /* Order the payload reads after the ownership check. */
        __asm__ __volatile__("" ::: "memory");
        /* Queue full: stop here and leave the frame in the hardware ring.
         * Recycling the descriptor anyway would silently discard it, and on a
         * busy LAN ambient broadcast bursts keep the queue saturated, so the
         * unicast replies we depend on (ARP, DHCP) get dropped while every
         * counter still looks healthy. The ring has the same depth as the
         * queue, and netd drains it in batches, so pending_rx stays nonzero
         * and we catch up on the next poll. */
        if (_rxq_count >= RXQ_SLOTS) {
            if (_rxq_full_logs < 8) {
                _rxq_full_logs++;
                R8125_LOG("r8125: rxq full rx_cur=%d head=%d cnt=%d st=%08x\n",
                        _rx_cur, _rxq_head, _rxq_count, (unsigned)st);
            }
            break;
        }
        len = st & DESC_LEN_MASK;
        if ((st & DESC_RX_RES) == 0 &&
                (st & (DESC_FIRST | DESC_LAST)) == (DESC_FIRST | DESC_LAST) &&
                len >= 18 && len <= RX_MAX_FRAME + 4) {
            int slot = (_rxq_head + _rxq_count) % RXQ_SLOTS;
            uint32_t flen = len - 4;   /* strip CRC */
            r8125_copy(_rxq[slot].data, _rx_buf[_rx_cur], flen);
            _rxq[slot].len = (uint16_t)flen;
            _rxq_count++;
            _rx_pkts++;
        } else {
            _rx_drops++;
        }
        /* Linux rtl8169_mark_to_asic(): clear opts2 and make the frame copy
         * and status reset visible before handing the descriptor back. */
        d->opts2 = 0;
        __sync_synchronize();
        d->opts1 = DESC_OWN | RX_DESC_BUFSZ |
                   (_rx_cur == RX_RING - 1 ? DESC_RING_END : 0);
        __sync_synchronize();
        _rx_cur = (_rx_cur + 1) % RX_RING;
    }

    /* Ack every poll: the chip latches RxOverflow when it runs out of
     * descriptors and then stops receiving until it is cleared. Nothing here
     * services interrupts, so this write is the only thing that re-arms RX.
     * Clear all latched status bits (write-1-to-clear), including
     * TxDescUnavail, so a later overflow is not confused with stale state. */
    {
        uint32_t is = rd32(INTR_STAT_8125);
        if ((is & (RX_OVERFLOW | RX_FIFO_OVER)) != 0) {
            _rx_overflow_cnt++;
            if (_rx_of_logs < 8) {
                _rx_of_logs++;
                R8125_LOG("r8125: rx status=%08x ovf=%u rx=%u drops=%u q=%d\n",
                        (unsigned)is, (unsigned)_rx_overflow_cnt,
                        (unsigned)_rx_pkts, (unsigned)_rx_drops, _rxq_count);
            }
        }
        if (is != 0) {
            wr32(INTR_STAT_8125, is);
        }
    }
}

int r8125_pending_rx(void) { return _present ? _rxq_count : 0; }

int r8125_can_write(void) {
    if (!_present) return 0;
    if (_tx_count >= TX_RING) return 0;
    return (_tx_desc[_tx_cur].opts1 & DESC_OWN) ? 0 : 1;
}

int r8125_read(void *buf, uint32_t size) {
    int slot; uint16_t len;
    if (!_present || _rxq_count == 0 || !buf) return 0;
    slot = _rxq_head;
    len = _rxq[slot].len;
    if (len > size) len = (uint16_t)size;
    memcpy(buf, _rxq[slot].data, len);
    _rxq_head = (_rxq_head + 1) % RXQ_SLOTS;
    _rxq_count--;
    return len;
}

int r8125_write(const void *buf, uint32_t size) {
    int d;
    if (!_present || !buf || size == 0 || size > TX_BUF_SIZE) return 0;
    if (_tx_count >= TX_RING) {
        _tx_full_cnt++;
        if (_tx_full_logs < 8) {
            _tx_full_logs++;
            R8125_LOG("r8125: tx ring full dirty=%d cur=%d cnt=%d opts1=%08x\n",
                    _tx_dirty, _tx_cur, _tx_count,
                    (unsigned)_tx_desc[_tx_dirty].opts1);
        }
        return 0;
    }
    d = _tx_cur;
    if (_tx_desc[d].opts1 & DESC_OWN) {
        _tx_full_cnt++;
        return 0;
    }
    r8125_copy(_tx_buf[d], buf, size);
    _tx_desc[d].addr = _tx_phys[d];
    _tx_desc[d].opts2 = 0;
    /* rtl8169_tx_map(): the last descriptor must carry RingEnd or the chip
     * never wraps -- it walks past the ring into the zeroed padding, sees
     * DescOwn clear and parks there forever, so TX dies after TX_RING frames
     * (a few seconds of traffic). The RX ring already set it at init. */
    __sync_synchronize();
    _tx_desc[d].opts1 = DESC_OWN | DESC_FIRST | DESC_LAST | (size & DESC_LEN_MASK) |
                        (d == TX_RING - 1 ? DESC_RING_END : 0);
    __sync_synchronize();
    _tx_count++;
    _tx_pkts++;
    wr16(TX_POLL_8125, 1);   /* rtl8169_doorbell(): RTL_W16(TxPoll_8125, BIT(0)) */
    _tx_cur = (_tx_cur + 1) % TX_RING;
    return (int)size;
}