/* SDHCI (SD Host Controller Interface) PCI backend, PIO mode.
 *
 * Register map per the SD Host Controller Standard Specification.  Probes
 * PCI class 0x0805 (SDHCI), maps BAR0, resets the host, brings the card up
 * (CMD0/CMD8/ACMD41/CMD2/CMD3/CMD9/CMD7/CMD16) and serves 512-byte sectors
 * through CMD17/CMD24 (single) and CMD18/CMD25 (multi) using the buffer data
 * port.  Interrupts are not used: status is polled, which keeps the backend
 * independent of the interrupt controller (IOAPIC/MSI) bring-up state.
 *
 * NOTE: the Strix Halo on-board card reader is a Realtek RTS525A (rtsx_pci),
 * not an SDHCI host; this driver covers standard SDHCI hosts (and the QEMU
 * sdhci-pci model used for verification). */
#include <bsp/bsp_sdhci.h>
#include <bsp/x86_pio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <sysinfo.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <sd/sd.h>

#define SDHCI_BAR_VA      0x8200000000ULL

#define R_SDMA_ADDR       0x00
#define R_BLOCK_SIZE      0x04
#define R_BLOCK_COUNT     0x06
#define R_ARGUMENT        0x08
#define R_TRANSFER_MODE   0x0C
#define R_COMMAND         0x0E
#define R_RESPONSE        0x10
#define R_BUFFER_PORT     0x20
#define R_PRESENT_STATE   0x24
#define R_HOST_CONTROL    0x28
#define R_POWER_CONTROL   0x29
#define R_CLOCK_CONTROL   0x2C
#define R_TIMEOUT_CTRL    0x2E
#define R_SOFTWARE_RESET  0x2F
#define R_NORM_INT_STAT   0x30
#define R_ERR_INT_STAT    0x32
#define R_NORM_INT_STAT_EN 0x34
#define R_ERR_INT_STAT_EN 0x36
#define R_NORM_INT_SIG_EN 0x38
#define R_ERR_INT_SIG_EN  0x3A
#define R_CAPABILITIES    0x40
#define R_HOST_VERSION    0xFE

#define NINT_CMD_COMPLETE (1u << 0)
#define NINT_XFER_COMPLETE (1u << 1)
#define NINT_BUFFER_READ  (1u << 5)
#define NINT_BUFFER_WRITE (1u << 4)
#define NINT_CARD_INSERT  (1u << 6)

#define CMD_RESP_NONE     0
#define CMD_RESP_136      (1u << 0)
#define CMD_RESP_48     (2u << 0)
#define CMD_RESP_48BUSY (3u << 0)
#define CMD_CRC_CHK     (1u << 3)
#define CMD_IDX_CHK     (1u << 4)
#define CMD_DATA_PRESENT (1u << 5)

#define TM_DMA_ENABLE   (1u << 0)
#define TM_BLK_COUNT_EN (1u << 1)
#define TM_DIR_READ     (1u << 4)
#define TM_MULTI_BLOCK  (1u << 5)

static volatile uint8_t *_regs;
static uint64_t _sectors;
static uint32_t _rca;
static bool _ready;
static uint8_t *_sdma_buf;
static ewokos_addr_t _sdma_pa;
static bool _sdhc;     /* OCR CCS: 1 = SDHC/SDXC (block addr), 0 = SDSC (byte addr) */

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return x86_pci_read32(bus, dev, func, off);
}

static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off, uint16_t val) {
    x86_pci_write16(bus, dev, func, off, val);
}

static uint32_t rd(uint32_t off) {
    return *(volatile uint32_t *)(_regs + off);
}
static void wr(uint32_t off, uint32_t val) {
    *(volatile uint32_t *)(_regs + off) = val;
}
static uint16_t rd16(uint32_t off) {
    return *(volatile uint16_t *)(_regs + off);
}
static void wr16(uint32_t off, uint16_t val) {
    *(volatile uint16_t *)(_regs + off) = val;
}

static void sdhci_sleep_us(uint32_t us) {
    /* coarse busy wait; only used during init */
    volatile uint32_t n = us * 100;
    while (n--) { __asm__ volatile("pause"); }
}

static int wait_reg_clear(uint32_t off, uint32_t mask, uint32_t tries) {
    while (tries--) {
        if ((rd(off) & mask) == 0) return 0;
        sdhci_sleep_us(10);
    }
    return -1;
}

static void clear_ints(void) {
    wr(R_NORM_INT_STAT, rd(R_NORM_INT_STAT));
    wr(R_ERR_INT_STAT, rd(R_ERR_INT_STAT));
}

/* Issue a command; on success copy the response (up to 4 words). */
static int sdhci_cmd(uint32_t index, uint32_t arg, uint32_t flags, uint32_t *resp) {
    uint32_t tries = 100000;
    uint16_t cmd;

    while (tries--) {
        if ((rd(R_PRESENT_STATE) & (1u | 2u)) == 0) break;
        sdhci_sleep_us(1);
    }
    if (tries == 0) return -1;

    clear_ints();
    wr(R_ARGUMENT, arg);
    cmd = (uint16_t)((index << 8) | flags);
    wr16(R_COMMAND, cmd);

    tries = 1000000;
    while (tries--) {
        uint32_t st = rd(R_NORM_INT_STAT);
        uint32_t er = rd(R_ERR_INT_STAT);
        if (er & 0xFFFF) { clear_ints(); return -1; }
        if (st & NINT_CMD_COMPLETE) {
            wr(R_NORM_INT_STAT, NINT_CMD_COMPLETE);
            if (resp) {
                resp[0] = rd(R_RESPONSE + 0);
                resp[1] = rd(R_RESPONSE + 4);
                resp[2] = rd(R_RESPONSE + 8);
                resp[3] = rd(R_RESPONSE + 12);
            }
            return 0;
        }
        sdhci_sleep_us(1);
    }
    return -1;
}

static int sdhci_set_clock(uint32_t hz) {
    uint32_t cap = rd(R_CAPABILITIES);
    uint32_t base_mhz = (cap >> 8) & 0xFF;
    uint32_t base = base_mhz * 1000000u;
    uint32_t div = 1;
    uint16_t clk;

    if (base == 0) base = 50000000u;
    while (base / (div * 2) > hz && div < 128) div *= 2;

    clk = rd16(R_CLOCK_CONTROL);
    clk &= ~(1u << 2);              /* stop sd clock */
    wr16(R_CLOCK_CONTROL, clk);
    clk &= ~(1u << 0);              /* stop internal clock */
    wr16(R_CLOCK_CONTROL, clk);
    clk = (uint16_t)((clk & 0x00FF) | ((div >> 1) << 8));
    wr16(R_CLOCK_CONTROL, clk);
    clk |= 1u << 0;                 /* internal clock enable */
    wr16(R_CLOCK_CONTROL, clk);
    if (wait_reg_clear(R_CLOCK_CONTROL, 0, 100000) != 0) {
        /* wait for internal clock stable (bit1) */
    }
    {
        uint32_t tries = 100000;
        while (tries-- && (rd16(R_CLOCK_CONTROL) & (1u << 1)) == 0)
            sdhci_sleep_us(1);
    }
    clk |= 1u << 2;                 /* sd clock enable */
    wr16(R_CLOCK_CONTROL, clk);
    sdhci_sleep_us(100);
    return 0;
}

static int sdhci_init_card(void) {
    uint32_t resp[4];
    uint32_t tries;
    uint32_t csd[4];

    /* software reset all */
    wr(R_SOFTWARE_RESET, 1u << 0);
    if (wait_reg_clear(R_SOFTWARE_RESET, 1u << 0, 100000) != 0) { klog("sdhci: reset timeout\n"); return -1; }

    /* enable all interrupt statuses (we poll, but keep signals masked) */
    wr(R_NORM_INT_STAT_EN, 0xFFFF);
    wr(R_ERR_INT_STAT_EN, 0xFFFF);
    wr(R_NORM_INT_SIG_EN, 0);
    wr(R_ERR_INT_SIG_EN, 0);
    wr(R_TIMEOUT_CTRL, 0x0E);       /* max timeout */

    /* bus power 3.3V */
    wr(R_POWER_CONTROL, 0x0E | 0x01);
    sdhci_sleep_us(1000);

    sdhci_set_clock(400000);        /* init clock */

    if (sdhci_cmd(0, 0, CMD_RESP_NONE, NULL) != 0) { klog("sdhci: CMD0 fail\n"); return -1; }   /* GO_IDLE */

    if (sdhci_cmd(8, 0x1AA, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) == 0) {
        if ((resp[0] & 0xFFF) != 0x1AA) { klog("sdhci: CMD8 echo %x\n", resp[0]); return -1; }
    }

    /* ACMD41 until busy bit clears (HCS set for SDHC/SDXC) */
    tries = 2000;
    while (tries--) {
        if (sdhci_cmd(55, 0, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0) { klog("sdhci: CMD55 fail\n"); return -1; }
        if (sdhci_cmd(41, 0x40FF8000u, CMD_RESP_48, resp) != 0) { klog("sdhci: ACMD41 fail\n"); return -1; }
        if (resp[0] & (1u << 31)) break;
        sdhci_sleep_us(1000);
    }
    if (tries == 0) { klog("sdhci: ACMD41 busy timeout\n"); return -1; }
    _sdhc = (resp[0] >> 30) & 1u;   /* OCR CCS bit: SDHC/SDXC vs SDSC addressing */

    if (sdhci_cmd(2, 0, CMD_RESP_136 | CMD_CRC_CHK, resp) != 0) return -1;  /* ALL_SEND_CID */
    if (sdhci_cmd(3, 0, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0) return -1; /* RCA */
    _rca = resp[0] & 0xFFFF0000u;

    if (sdhci_cmd(9, _rca, CMD_RESP_136 | CMD_CRC_CHK, csd) != 0) return -1; /* SEND_CSD */
    /* The 136-bit R2 response holds CSD[127:8] across RESPONSE0..3 (an 8-bit
     * shift): rsp0=CSD[39:8], rsp1=CSD[71:40], rsp2=CSD[103:72],
     * rsp3=CSD[127:104]. Re-align into standard words w0=CSD[31:0] ..
     * w3=CSD[127:96] before extracting fields. */
    {
        uint32_t w[4];
        w[3] = (csd[3] << 8) | (csd[2] >> 24);
        w[2] = (csd[2] << 8) | (csd[1] >> 24);
        w[1] = (csd[1] << 8) | (csd[0] >> 24);
        w[0] = (csd[0] << 8);
        if ((w[3] >> 30) == 1) {     /* CSD v2 (SDHC/SDXC): C_SIZE = bits[69:48] */
            uint32_t c_size = ((w[2] & 0x3F) << 16) | (w[1] >> 16);
            _sectors = (uint64_t)(c_size + 1) * 1024u;
        } else {                     /* CSD v1: C_SIZE[73:62], MULT[49:47], BL_LEN[83:80] */
            uint32_t c_size = ((w[2] & 0x3FF) << 2) | (w[1] >> 30);
            uint32_t mult = 1u << (((w[1] >> 15) & 0x7) + 2);
            uint32_t read_bl = (w[2] >> 16) & 0xF;
            _sectors = (uint64_t)(c_size + 1) * mult * (1u << read_bl) / 512u;
        }
    }

    sdhci_set_clock(25000000);      /* operational clock */

    if (sdhci_cmd(7, _rca, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0) return -1; /* SELECT */
    if (sdhci_cmd(16, 512, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0) return -1; /* BLOCK_LEN */
    wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
    return 0;
}

static int sdhci_xfer(uint32_t sector, void *buf, uint32_t count, bool read) {
    uint8_t *p = (uint8_t *)buf;
    uint32_t tries;
    /* Single-block SDMA per sector into a non-cacheable bounce buffer: the
     * controller DMAs straight to/from guest physical memory, avoiding the
     * PIO buffer-port DATA_AVAILABLE/timing quirks. */
    uint32_t cmd = read ? 17 : 24;

    while (count) {
        if (!read)
            memcpy(_sdma_buf, p, 512);
        clear_ints();
        wr(R_SDMA_ADDR, (uint32_t)_sdma_pa);
        wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
        wr16(R_BLOCK_COUNT, 1);
        wr(R_ARGUMENT, _sdhc ? sector : (sector << 9));
        wr16(R_TRANSFER_MODE, (read ? TM_DIR_READ : 0) | TM_DMA_ENABLE |
                TM_BLK_COUNT_EN);
        wr16(R_COMMAND, (uint16_t)((cmd << 8) | CMD_RESP_48 | CMD_CRC_CHK |
                    CMD_IDX_CHK | CMD_DATA_PRESENT));

        tries = 1000000;
        while (tries--) {
            uint32_t st = rd(R_NORM_INT_STAT);
            if (rd(R_ERR_INT_STAT) & 0xFFFF) { clear_ints(); return -1; }
            if (st & NINT_XFER_COMPLETE) {
                wr(R_NORM_INT_STAT, NINT_XFER_COMPLETE);
                break;
            }
            sdhci_sleep_us(1);
        }
        if (tries == 0) { klog("sdhci: xfer timeout sec=%u st=%x err=%x\n", sector, rd(R_NORM_INT_STAT), rd(R_ERR_INT_STAT)); return -1; }
        if (read)
            memcpy(p, _sdma_buf, 512);
        p += 512;
        sector += 1;
        count -= 1;
    }
    return 0;
}

static int32_t sdhci_read_sector(int32_t sector, void *buf) {
    return sdhci_xfer((uint32_t)sector, buf, 1, true) == 0 ? 0 : -1;
}
static int32_t sdhci_read_sectors(int32_t sector, void *buf, uint32_t count) {
    return sdhci_xfer((uint32_t)sector, buf, count, true) == 0 ? 0 : -1;
}
static int32_t sdhci_write_sector(int32_t sector, const void *buf) {
    return sdhci_xfer((uint32_t)sector, (void *)buf, 1, false) == 0 ? 0 : -1;
}
static int32_t sdhci_write_sectors(int32_t sector, const void *buf, uint32_t count) {
    return sdhci_xfer((uint32_t)sector, (void *)buf, count, false) == 0 ? 0 : -1;
}
static int32_t sdhci_flush(void) { return 0; }

static uint32_t pci_cfg_read_stable(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return pci_cfg_read32(bus, dev, func, off);
}

static int32_t sdhci_controller_init(void) {
    uint64_t bar = 0;
    uint32_t bus, dev, fn;

    if (_ready) return 0;
    /* Retry discovery if no controller BAR is available. */
    for (int attempt = 0; attempt < 4 && bar == 0; attempt++) {
        if (attempt)
            sdhci_sleep_us(20000);
        uint32_t seen = 0;
        for (bus = 0; bus < 256 && bar == 0; bus++) {
            for (dev = 0; dev < 32 && bar == 0; dev++) {
                for (fn = 0; fn < 8 && bar == 0; fn++) {
                    uint32_t id = pci_cfg_read_stable(bus, dev, fn, 0);
                    uint32_t cls;
                    if ((id & 0xFFFF) == 0xFFFF) { if (fn == 0) break; continue; }
                    seen++;
                    cls = pci_cfg_read_stable(bus, dev, fn, 8) >> 16;
                    if (cls != 0x0805) continue;
                    pci_cfg_write16(bus, dev, fn, 0x04,
                            pci_cfg_read32(bus, dev, fn, 0x04) | 0x0006);
                    uint32_t lo = pci_cfg_read_stable(bus, dev, fn, 0x10);
                    if (lo & 1) continue;             /* I/O BAR */
                    bar = lo & ~0xFu;
                    if ((lo & 0x6) == 0x4) {         /* 64-bit BAR0: high half in BAR1 */
                        bar |= (uint64_t)(pci_cfg_read_stable(bus, dev, fn, 0x14) &
                                ~0xFu) << 32;
                    }
                }
            }
        }
        if (bar == 0)
            klog("sdhci: scan attempt %d saw %u pci device(s), no 0x0805 host\n",
                    attempt + 1, seen);
    }
    if (bar == 0) {
        klog("sdhci: no SDHCI host controller found\n");
        return -1;
    }
    if (syscall3(SYS_MEM_MAP_NOCACHE, SDHCI_BAR_VA, bar, 0x1000) !=
            (ewokos_addr_t)SDHCI_BAR_VA) {
        klog("sdhci: BAR map failed\n");
        return -1;
    }
    _regs = (volatile uint8_t *)(uintptr_t)SDHCI_BAR_VA;
    _sdma_buf = (uint8_t *)dma_alloc(512);
    if (_sdma_buf == NULL) {
        klog("sdhci: SDMA bounce alloc failed\n");
        return -1;
    }
    _sdma_pa = dma_phy_addr((ewokos_addr_t)_sdma_buf);
    if (sdhci_init_card() != 0) {
        klog("sdhci: card init failed\n");
        return -1;
    }
    _ready = true;
    klog("sdhci: ready, %llu sectors\n", (unsigned long long)_sectors);
    return 0;
}

int bsp_sdhci_init(void) {
    return sd_init_ex(sdhci_controller_init, sdhci_read_sector,
            sdhci_read_sectors, sdhci_write_sector, sdhci_write_sectors,
            sdhci_flush);
}

uint64_t bsp_sdhci_get_block_count(void) { return _sectors; }
uint32_t bsp_sdhci_get_block_size(void) { return 512; }