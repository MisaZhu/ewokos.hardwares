#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <ewoksys/mmio.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <arch/bcm2712/mmc.h>

/*
 * SDHCI/EMMC host controller driver for BCM2712 (Raspberry Pi 5).
 *
 * Adapted from kernel/lib/bcm2712/src/sdhci.c.
 * The SD card is wired to the dedicated EMMC host at:
 *   Host physical: 0x1000FFF000
 *   Userspace virt: _mmio_base + 0x04000000 + 0x001FF000
 *
 * Data phase runs through SDMA, PIO stays as the automatic fallback.
 * Quirks: BROKEN_VOLTAGE | BROKEN_R1B | WAIT_SEND_CMD | NO_HISPD_BIT.
 */

/* EMMC base relative to _mmio_base */
#define EMMC_WIN_OFF  0x04000000
#define EMMC_OFF      0x001FF000
#define EMMC_BASE     (_mmio_base + EMMC_WIN_OFF + EMMC_OFF)

#define SDHCI_CMD_MAX_TIMEOUT           3200
/* Upper bound for the inhibit wait before a command. Normal inhibit
 * clears in microseconds; the longest legitimate hold is DAT0 busy
 * after a write (spec-worst well under a second), so 2s is generous.
 * Keep this small: sdfsd serves all clients from one IPC slot, and a
 * wedged controller must fail fast into recovery instead of stalling
 * every SD request for many seconds. */
#define SDHCI_CMD_DEFAULT_TIMEOUT       2000
#define SDHCI_READ_STATUS_TIMEOUT       1000

#define SDHCI_DMA_ADDRESS       0x00
#define SDHCI_BLOCK_SIZE        0x04
#define  SDHCI_MAKE_BLKSZ(dma, blksz) (((dma & 0x7) << 12) | (blksz & 0xFFF))
#define SDHCI_BLOCK_COUNT       0x06
#define SDHCI_ARGUMENT          0x08
#define SDHCI_TRANSFER_MODE     0x0C
#define  SDHCI_TRNS_DMA         BIT(0)
#define  SDHCI_TRNS_BLK_CNT_EN  BIT(1)
#define  SDHCI_TRNS_ACMD12      BIT(2)
#define  SDHCI_TRNS_READ        BIT(4)
#define  SDHCI_TRNS_MULTI       BIT(5)

#define SDHCI_COMMAND           0x0E
#define  SDHCI_CMD_RESP_MASK    0x03
#define  SDHCI_CMD_CRC          0x08
#define  SDHCI_CMD_INDEX        0x10
#define  SDHCI_CMD_DATA         0x20
#define  SDHCI_CMD_ABORTCMD     0xC0

#define  SDHCI_CMD_RESP_NONE    0x00
#define  SDHCI_CMD_RESP_LONG    0x01
#define  SDHCI_CMD_RESP_SHORT   0x02
#define  SDHCI_CMD_RESP_SHORT_BUSY 0x03

#define SDHCI_MAKE_CMD(c, f) (((c & 0xff) << 8) | (f & 0xff))
#define SDHCI_GET_CMD(c) ((c>>8) & 0x3f)

#define SDHCI_RESPONSE          0x10
#define SDHCI_BUFFER            0x20

#define SDHCI_PRESENT_STATE     0x24
#define  SDHCI_CMD_INHIBIT      BIT(0)
#define  SDHCI_DATA_INHIBIT     BIT(1)
#define  SDHCI_DAT_ACTIVE       BIT(2)
#define  SDHCI_DOING_WRITE      BIT(8)
#define  SDHCI_DOING_READ       BIT(9)
#define  SDHCI_SPACE_AVAILABLE  BIT(10)
#define  SDHCI_DATA_AVAILABLE   BIT(11)
#define  SDHCI_CARD_PRESENT     BIT(16)
#define  SDHCI_CARD_STATE_STABLE BIT(17)
#define  SDHCI_CARD_DETECT_PIN_LEVEL BIT(18)
#define  SDHCI_WRITE_PROTECT    BIT(19)
#define  SDHCI_DATA_LVL_MASK    0x00F00000
#define   SDHCI_DATA_0_LVL_MASK BIT(20)
#define SDHCI_HOST_CONTROL      0x28
#define  SDHCI_CTRL_LED         BIT(0)
#define  SDHCI_CTRL_4BITBUS     BIT(1)
#define  SDHCI_CTRL_HISPD       BIT(2)
#define  SDHCI_CTRL_DMA_MASK    0x18
#define   SDHCI_CTRL_SDMA       0x00
#define   SDHCI_CTRL_ADMA1      0x08
#define   SDHCI_CTRL_ADMA32     0x10
#define   SDHCI_CTRL_ADMA64     0x18
#define  SDHCI_CTRL_8BITBUS     BIT(5)
#define  SDHCI_CTRL_CD_TEST_INS BIT(6)
#define  SDHCI_CTRL_CD_TEST     BIT(7)

#define SDHCI_POWER_CONTROL     0x29
#define  SDHCI_POWER_ON         0x01
#define  SDHCI_POWER_180        0x0A
#define  SDHCI_POWER_300        0x0C
#define  SDHCI_POWER_330        0x0E

#define SDHCI_BLOCK_GAP_CONTROL 0x2A

#define SDHCI_WAKE_UP_CONTROL   0x2B
#define  SDHCI_WAKE_ON_INT      BIT(0)
#define  SDHCI_WAKE_ON_INSERT   BIT(1)
#define  SDHCI_WAKE_ON_REMOVE   BIT(2)

#define SDHCI_CLOCK_CONTROL     0x2C
#define  SDHCI_DIVIDER_SHIFT    8
#define  SDHCI_DIVIDER_HI_SHIFT 6
#define  SDHCI_DIV_MASK         0xFF
#define  SDHCI_DIV_MASK_LEN     8
#define  SDHCI_DIV_HI_MASK      0x300
#define  SDHCI_PROG_CLOCK_MODE  BIT(5)
#define  SDHCI_CLOCK_CARD_EN    BIT(2)
#define  SDHCI_CLOCK_INT_STABLE BIT(1)
#define  SDHCI_CLOCK_INT_EN     BIT(0)

#define SDHCI_TIMEOUT_CONTROL   0x2E

#define SDHCI_SOFTWARE_RESET    0x2F
#define  SDHCI_RESET_ALL        0x01
#define  SDHCI_RESET_CMD        0x02
#define  SDHCI_RESET_DATA       0x04

#define SDHCI_INT_STATUS        0x30
#define SDHCI_INT_ENABLE        0x34
#define SDHCI_SIGNAL_ENABLE     0x38
#define  SDHCI_INT_RESPONSE     BIT(0)
#define  SDHCI_INT_DATA_END     BIT(1)
#define  SDHCI_INT_DMA_END      BIT(3)
#define  SDHCI_INT_SPACE_AVAIL  BIT(4)
#define  SDHCI_INT_DATA_AVAIL   BIT(5)
#define  SDHCI_INT_CARD_INSERT  BIT(6)
#define  SDHCI_INT_CARD_REMOVE  BIT(7)
#define  SDHCI_INT_CARD_INT     BIT(8)
#define  SDHCI_INT_ERROR        BIT(15)
#define  SDHCI_INT_TIMEOUT      BIT(16)
#define  SDHCI_INT_CRC          BIT(17)
#define  SDHCI_INT_END_BIT      BIT(18)
#define  SDHCI_INT_INDEX        BIT(19)
#define  SDHCI_INT_DATA_TIMEOUT BIT(20)
#define  SDHCI_INT_DATA_CRC     BIT(21)
#define  SDHCI_INT_DATA_END_BIT BIT(22)
#define  SDHCI_INT_BUS_POWER    BIT(23)
#define  SDHCI_INT_ACMD12ERR    BIT(24)
#define  SDHCI_INT_ADMA_ERROR   BIT(25)

#define  SDHCI_INT_NORMAL_MASK  0x00007FFF
#define  SDHCI_INT_ERROR_MASK   0xFFFF8000

#define  SDHCI_INT_CMD_MASK     (SDHCI_INT_RESPONSE | SDHCI_INT_TIMEOUT | \
            SDHCI_INT_CRC | SDHCI_INT_END_BIT | SDHCI_INT_INDEX)
#define  SDHCI_INT_DATA_MASK    (SDHCI_INT_DATA_END | SDHCI_INT_DMA_END | \
            SDHCI_INT_DATA_AVAIL | SDHCI_INT_SPACE_AVAIL | \
            SDHCI_INT_DATA_TIMEOUT | SDHCI_INT_DATA_CRC | \
            SDHCI_INT_DATA_END_BIT | SDHCI_INT_ADMA_ERROR)
#define SDHCI_INT_ALL_MASK      ((unsigned int)-1)

#define SDHCI_ACMD12_ERR        0x3C
#define SDHCI_AUTO_CMD_STATUS   0x3C

#define SDHCI_HOST_CONTROL2     0x3E
#define  SDHCI_CTRL_UHS_MASK    0x0007
#define  SDHCI_CTRL_UHS_SDR12   0x0000
#define  SDHCI_CTRL_UHS_SDR25   0x0001
#define  SDHCI_CTRL_UHS_SDR50   0x0002
#define  SDHCI_CTRL_UHS_SDR104  0x0003
#define  SDHCI_CTRL_UHS_DDR50   0x0004
#define  SDHCI_CTRL_HS400       0x0005
#define  SDHCI_CTRL_VDD_180     0x0008

#define SDHCI_CAPABILITIES      0x40
#define  SDHCI_TIMEOUT_CLK_MASK  0x0000003F
#define  SDHCI_TIMEOUT_CLK_SHIFT 0
#define  SDHCI_TIMEOUT_CLK_UNIT  0x00000080
#define  SDHCI_CLOCK_BASE_MASK   0x00003F00
#define  SDHCI_CLOCK_V3_BASE_MASK 0x0000FF00
#define  SDHCI_CLOCK_BASE_SHIFT  8
#define  SDHCI_MAX_BLOCK_MASK    0x00030000
#define  SDHCI_MAX_BLOCK_SHIFT   16
#define  SDHCI_CAN_DO_8BIT       BIT(18)
#define  SDHCI_CAN_DO_ADMA2      BIT(19)
#define  SDHCI_CAN_DO_ADMA1      BIT(20)
#define  SDHCI_CAN_DO_HISPD      BIT(21)
#define  SDHCI_CAN_DO_SDMA       BIT(22)
#define  SDHCI_CAN_VDD_330       BIT(24)
#define  SDHCI_CAN_VDD_300       BIT(25)
#define  SDHCI_CAN_VDD_180       BIT(26)
#define  SDHCI_CAN_64BIT         BIT(28)

#define SDHCI_CAPABILITIES_1    0x44
#define  SDHCI_SUPPORT_SDR50    0x00000001
#define  SDHCI_SUPPORT_SDR104   0x00000002
#define  SDHCI_SUPPORT_DDR50    0x00000004
#define  SDHCI_SUPPORT_HS400    BIT(31)
#define  SDHCI_USE_SDR50_TUNING 0x00002000

#define  SDHCI_CLOCK_MUL_MASK   0x00FF0000
#define  SDHCI_CLOCK_MUL_SHIFT  16

#define SDHCI_MAX_CURRENT       0x48

#define SDHCI_SET_ACMD12_ERROR  0x50
#define SDHCI_SET_INT_ERROR     0x52

#define SDHCI_ADMA_ERROR        0x54

#define SDHCI_ADMA_ADDRESS      0x58
#define SDHCI_ADMA_ADDRESS_HI   0x5c

#define SDHCI_SLOT_INT_STATUS   0xFC

#define SDHCI_HOST_VERSION      0xFE
#define  SDHCI_VENDOR_VER_MASK  0xFF00
#define  SDHCI_VENDOR_VER_SHIFT 8
#define  SDHCI_SPEC_VER_MASK    0x00FF
#define  SDHCI_SPEC_VER_SHIFT   0
#define   SDHCI_SPEC_100        0
#define   SDHCI_SPEC_200        1
#define   SDHCI_SPEC_300        2


#define SDHCI_MAX_DIV_SPEC_200  256
#define SDHCI_MAX_DIV_SPEC_300  2046
#define SDHCI_QUIRK_32BIT_DMA_ADDR   (1 << 0)
#define SDHCI_QUIRK_REG32_RW         (1 << 1)
#define SDHCI_QUIRK_BROKEN_R1B       (1 << 2)
#define SDHCI_QUIRK_NO_HISPD_BIT     (1 << 3)
#define SDHCI_QUIRK_BROKEN_VOLTAGE   (1 << 4)
#define SDHCI_QUIRK_BROKEN_HISPD_MODE BIT(5)
#define SDHCI_QUIRK_WAIT_SEND_CMD    (1 << 6)
#define SDHCI_QUIRK_USE_WIDE8        (1 << 8)
#define SDHCI_QUIRK_NO_1_8_V         (1 << 9)
#define SDHCI_QUIRK_SUPPORT_SINGLE   (1 << 10)
#define SDHCI_QUIRK_CAPS_BIT63_FOR_HS400 BIT(11)

#define SDHCI_DEFAULT_BOUNDARY_ARG   (7)

#define SDHCI_GET_VERSION(x) (x->version & SDHCI_SPEC_VER_MASK)

#define SDHCI_TRANSFER_TIMEOUT_MS  3000
#define SDHCI_R1B_BUSY_TIMEOUT_MS  3000

/* Elapsed ms since "start" (unsigned delta, wrap-safe) */
#define get_timer(x)    (kernel_tic_ms(0) - (x))

#define readl(addr)  (*((volatile uint32_t *)(addr)))
#define writel(val, addr) (*((volatile uint32_t *)(addr)) = (uint32_t)(val))
static inline uint16_t readw(uint32_t *reg)
{
    uint32_t val = readl(((uintptr_t)reg & ~3));
    uint32_t word_num = ((uintptr_t)reg >> 1) & 1;
    uint32_t word_shift = word_num * 16;
    uint32_t word = (val >> word_shift) & 0xffff;

    return word;
}

static inline uint8_t readb(uint32_t *reg)
{
    uint32_t val = readl(((uintptr_t)reg & ~3));
    uint32_t byte_num = (uintptr_t)reg & 3;
    uint32_t byte_shift = byte_num * 8;
    uint32_t byte = (val >> byte_shift) & 0xff;

    return byte;
}

struct sdhci_host {
    const char *name;
    uint8_t *ioaddr;
    unsigned int quirks;
    unsigned int host_caps;
    unsigned int version;
    unsigned int max_clk;
    unsigned int clk_mul;
    unsigned int clock;
    struct mmc *mmc;
    int index;
    int bus_width;
    unsigned int voltages;
    struct mmc_config cfg;
    void *align_buffer;
    bool force_align_buffer;
    void* start_addr;
    int flags;
#define USE_SDMA    (0x1 << 0)
#define USE_ADMA    (0x1 << 1)
#define USE_ADMA64  (0x1 << 2)
    unsigned int twoticks_delay;
    unsigned long last_write;
};

static struct sdhci_host _host;

/*
 * SDMA bounce buffer for the data phase.
 *
 * PIO copies the FIFO 4 bytes per MMIO access: ~131 register accesses
 * for every 512-byte block. Each access to the BCM2712 EMMC2 register
 * file costs microseconds, which pins bulk reads near 1MB/s no matter
 * the 25MHz/4-bit bus clock (12.5MB/s on paper) - the PIO loop itself,
 * not the card, is the bottleneck.
 *
 * SDMA on this exact IP is already proven in-tree by the sibling WLAN
 * driver: sdio2 sits at 0x1001100000, the same EMMC window as this SD
 * card host at 0x1000FFF000, and it takes plain ARM physical addresses
 * in its 32-bit system-address register (no bcm2711-style 0xC0000000
 * bus alias). The dma pool is mapped uncached, so no cache maintenance
 * is needed around the transfer.
 *
 * Sized to the vfs transfer chunk (SHM_MAX, 256KB), which is also
 * SD_STREAM_MAX_BATCH_PAGES in bsp_sd.c, so bulk reads/writes stay on
 * SDMA instead of silently dropping back to PIO. Anything larger runs
 * on PIO exactly as before.
 */
#define SDHCI_SDMA_BOUNCE_SIZE  (256 * 1024)
/* A single transient controller error must not permanently drop the
 * data phase back to the slow PIO copy, but this is the rootfs: after
 * this many consecutive SDMA failures the card is far better served by
 * the proven PIO path than by retrying DMA on every transfer. Any clean
 * transfer resets the streak. The demotion is not permanent: PIO is
 * ~18x slower and busy-polls the FIFO, so after SDHCI_SDMA_RETRY_MS the
 * next transfer probes SDMA again (failures are usually transient). */
#define SDHCI_SDMA_FAIL_LIMIT   3
#define SDHCI_SDMA_RETRY_MS     5000
/* Set to 0 to pin the data phase to PIO (same switch style as the
 * raspix eMMC2 driver, which keeps SDMA off until proven stable). */
#define SDHCI_SD_ENABLE_SDMA    1

static uint8_t* _sdma_bounce;
static uint32_t _sdma_bounce_phys;
static bool _sdma_unavailable;
static uint32_t _sdma_fail_streak;
static uint64_t _sdma_fail_ms;   /* last fail-streak demotion, 0 = never */
static bool _sdma_path_logged;

static int sdhci_sdma_init(void)
{
    ewokos_addr_t vaddr, phys;

    if (_sdma_bounce != NULL)
        return 0;
    if (_sdma_unavailable)
        return -1;

    vaddr = dma_alloc(SDHCI_SDMA_BOUNCE_SIZE);
    if (vaddr == 0) {
        _sdma_unavailable = true;
        slog("sdhci: dma_alloc(%u) failed, staying on PIO\n",
                (unsigned)SDHCI_SDMA_BOUNCE_SIZE);
        return -1;
    }

    /* The system-address register is 32-bit: an out-of-window pool must
     * never be truncated and handed to the controller. */
    phys = dma_phy_addr(vaddr);
    if (phys == 0 || phys > 0xffffffffUL) {
        dma_free(vaddr);
        _sdma_unavailable = true;
        slog("sdhci: SDMA bounce phys 0x%lx outside 32-bit window, staying on PIO\n",
                (unsigned long)phys);
        return -1;
    }

    _sdma_bounce = (uint8_t*)(uintptr_t)vaddr;
    _sdma_bounce_phys = (uint32_t)phys;
    return 0;
}

static void dump(struct sdhci_host *host)
{
    printf(": =========== REGISTER DUMP ===========\n");

    printf(": Sys addr: 0x%08x | Version:  0x%08x\n",
        readl(host->ioaddr + SDHCI_DMA_ADDRESS),
        readw((uint32_t*)(host->ioaddr + SDHCI_HOST_VERSION)));
    printf(": Blk size: 0x%08x | Blk cnt:  0x%08x\n",
        readw((uint32_t*)(host->ioaddr + SDHCI_BLOCK_SIZE)),
        readw((uint32_t*)(host->ioaddr + SDHCI_BLOCK_COUNT)));
    printf(": Argument: 0x%08x | Trn mode: 0x%08x\n",
        readl(host->ioaddr + SDHCI_ARGUMENT),
        readw((uint32_t*)(host->ioaddr + SDHCI_TRANSFER_MODE)));
    printf(": Present:  0x%08x | Host ctl: 0x%08x\n",
        readl(host->ioaddr + SDHCI_PRESENT_STATE),
        readb((uint32_t*)(host->ioaddr + SDHCI_HOST_CONTROL)));
    printf(": Power:    0x%08x | Blk gap:  0x%08x\n",
        readb((uint32_t*)(host->ioaddr + SDHCI_POWER_CONTROL)),
        readb((uint32_t*)(host->ioaddr + SDHCI_BLOCK_GAP_CONTROL)));
    printf(": Wake-up:  0x%08x | Clock:    0x%08x\n",
        readb((uint32_t*)(host->ioaddr + SDHCI_WAKE_UP_CONTROL)),
        readw((uint32_t*)(host->ioaddr + SDHCI_CLOCK_CONTROL)));
    printf(": Timeout:  0x%08x | Int stat: 0x%08x\n",
        readb((uint32_t*)(host->ioaddr + SDHCI_TIMEOUT_CONTROL)),
        readl(host->ioaddr + SDHCI_INT_STATUS));
    printf(": Int enab: 0x%08x | Sig enab: 0x%08x\n",
        readl(host->ioaddr + SDHCI_INT_ENABLE),
        readl(host->ioaddr + SDHCI_SIGNAL_ENABLE));
    printf(": AC12 err: 0x%08x | Slot int: 0x%08x\n",
        readw((uint32_t*)(host->ioaddr + SDHCI_AUTO_CMD_STATUS)),
        readw((uint32_t*)(host->ioaddr + SDHCI_SLOT_INT_STATUS)));
    printf(": Caps:     0x%08x | Caps_1:   0x%08x\n",
        readl(host->ioaddr + SDHCI_CAPABILITIES),
        readl(host->ioaddr + SDHCI_CAPABILITIES_1));
    printf(": Cmd:      0x%08x | Max curr: 0x%08x\n",
        readw((uint32_t*)(host->ioaddr + SDHCI_COMMAND)),
        readl(host->ioaddr + SDHCI_MAX_CURRENT));
    printf(": Host ctl2: 0x%08x\n",
        readw((uint32_t*)(host->ioaddr + SDHCI_HOST_CONTROL2)));

    printf(": ===========================================\n");
}

/*
 * Write to SDHCI register with a delay, matching the kernel's
 * bcm2835_sdhci_raw_writel.  The delay cycle after each write is
 * necessary for the BCM2835/BCM2712 SDHCI host controller.
 */
static inline void bcm2835_sdhci_raw_writel(struct sdhci_host *host, uint32_t val,
                         int reg)
{
    volatile int delay = 20;
    writel(val, host->ioaddr + reg);
    while(delay--);
}

static inline uint32_t bcm2835_sdhci_raw_readl(struct sdhci_host *host, int reg)
{
    return readl(host->ioaddr + reg);
}


static void sdhci_writeb(struct sdhci_host *host, uint8_t val, uint32_t reg){
    uint32_t oldval = bcm2835_sdhci_raw_readl(host, reg & ~3);
    uint32_t byte_num = reg & 3;
    uint32_t byte_shift = byte_num * 8;
    uint32_t mask = 0xff << byte_shift;
    uint32_t newval = (oldval & ~mask) | (val << byte_shift);

    bcm2835_sdhci_raw_writel(host, newval, reg & ~3);
}

static uint8_t sdhci_readb(struct sdhci_host *host, uint32_t reg){
    uint32_t val = bcm2835_sdhci_raw_readl(host, (reg & ~3));
    uint32_t byte_num = reg & 3;
    uint32_t byte_shift = byte_num * 8;
    uint32_t byte = (val >> byte_shift) & 0xff;

    return byte;
}

/*
 * Shadow register for the command/transfer-mode word.
 * On BCM2835/BCM2712, reading SDHCI_COMMAND (offset 0xE) has
 * side-effects.  The COMMAND and TRANSFER_MODE registers share a
 * 32-bit word (at offset 0xC).  To avoid the read side-effect,
 * we keep a software shadow and avoid reading back the register
 * when writing COMMAND.
 */
static void sdhci_writew(struct sdhci_host *host, uint16_t val, uint32_t reg){
    static uint32_t shadow;
    uint32_t oldval = (reg == SDHCI_COMMAND) ? shadow :
        bcm2835_sdhci_raw_readl(host, reg & ~3);
    uint32_t word_num = (reg >> 1) & 1;
    uint32_t word_shift = word_num * 16;
    uint32_t mask = 0xffff << word_shift;
    uint32_t newval = (oldval & ~mask) | (val << word_shift);

    if (reg == SDHCI_TRANSFER_MODE)
        shadow = newval;
    else
        bcm2835_sdhci_raw_writel(host, newval, reg & ~3);
}

static uint16_t sdhci_readw(struct sdhci_host *host, uint32_t reg){
    uint32_t val = bcm2835_sdhci_raw_readl(host, (reg & ~3));
    uint32_t word_num = (reg >> 1) & 1;
    uint32_t word_shift = word_num * 16;
    uint32_t word = (val >> word_shift) & 0xffff;

    return word;
}

static void sdhci_writel(struct sdhci_host *host, uint32_t val, uint32_t reg){
    bcm2835_sdhci_raw_writel(host, val, reg);
}

static int32_t sdhci_readl(struct sdhci_host *host, uint32_t reg){
    uint32_t val = bcm2835_sdhci_raw_readl(host, reg);
    return val;
}


static void sdhci_set_power(struct sdhci_host *host, uint32_t power)
{
    uint8_t pwr = 0;
    switch (power) {
    case MMC_VDD_165_195:
        pwr = SDHCI_POWER_180;
        break;
    case MMC_VDD_29_30:
    case MMC_VDD_30_31:
        pwr = SDHCI_POWER_300;
        break;
    case MMC_VDD_32_33:
    case MMC_VDD_33_34:
        pwr = SDHCI_POWER_330;
        break;
    }

    if (pwr == 0) {
        sdhci_writeb(host, 0, SDHCI_POWER_CONTROL);
        return;
    }

    pwr |= SDHCI_POWER_ON;

    sdhci_writeb(host, pwr, SDHCI_POWER_CONTROL);
}

int sdhci_set_clock(struct sdhci_host *host, unsigned int clock)
{
    unsigned int div, clk = 0, timeout;

    /* Wait max 20 ms */
    timeout = 200;
    while (sdhci_readl(host, SDHCI_PRESENT_STATE) &
               (SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT)) {
        if (timeout == 0) {
            printf("%s: Timeout to wait cmd & data inhibit\n",
                   __func__);
            return -EBUSY;
        }

        timeout--;
        usleep(100);
    }

    sdhci_writew(host, 0, SDHCI_CLOCK_CONTROL);

    if (clock == 0)
        return 0;

    if (SDHCI_GET_VERSION(host) >= SDHCI_SPEC_300) {
        if (host->clk_mul) {
            for (div = 1; div <= 1024; div++) {
                if ((host->max_clk / div) <= clock)
                    break;
            }
            clk = SDHCI_PROG_CLOCK_MODE;
            div--;
        } else {
            if (host->max_clk <= clock) {
                div = 1;
            } else {
                for (div = 2;
                     div < SDHCI_MAX_DIV_SPEC_300;
                     div += 2) {
                    if ((host->max_clk / div) <= clock)
                        break;
                }
            }
            /*
             * SDHCI v3.00 divided-clock encoding: the register
             * field is (div/2) and the controller divides by 2x
             * that value. U-Boot/Linux use "div >>= 1" here; the
             * previous "div <<= 1" wrote 2*div, running the SD bus
             * at 1/4 of the intended clock (e.g. 6.25MHz instead of
             * 25MHz). Same fix as the kernel-side and wland SDIO
             * copies.
             */
            div >>= 1;
        }
    } else {
        for (div = 1; div < SDHCI_MAX_DIV_SPEC_200; div *= 2) {
            if ((host->max_clk / div) <= clock)
                break;
        }
        div >>= 1;
    }


    clk |= (div & SDHCI_DIV_MASK) << SDHCI_DIVIDER_SHIFT;
    clk |= ((div & SDHCI_DIV_HI_MASK) >> SDHCI_DIV_MASK_LEN)
        << SDHCI_DIVIDER_HI_SHIFT;
    clk |= SDHCI_CLOCK_INT_EN;
    sdhci_writew(host, clk, SDHCI_CLOCK_CONTROL);

    /* Wait max 20 ms */
    timeout = 20;
    while (!((clk = sdhci_readw(host, SDHCI_CLOCK_CONTROL))
        & SDHCI_CLOCK_INT_STABLE)) {
        if (timeout == 0) {
            printf("%s: Internal clock never stabilised.\n",
                   __func__);
            return -EBUSY;
        }
        timeout--;
        usleep(1000);
    }

    clk |= SDHCI_CLOCK_CARD_EN;
    sdhci_writew(host, clk, SDHCI_CLOCK_CONTROL);
    return 0;
}

static void sdhci_set_bus_width(struct sdhci_host *host, int bus_width){
    uint8_t ctrl = sdhci_readb(host, SDHCI_HOST_CONTROL);
    if (bus_width == 8) {
        ctrl &= ~SDHCI_CTRL_4BITBUS;
        if ((SDHCI_GET_VERSION(host) >= SDHCI_SPEC_300) ||
                (host->quirks & SDHCI_QUIRK_USE_WIDE8))
            ctrl |= SDHCI_CTRL_8BITBUS;
    } else {
        if ((SDHCI_GET_VERSION(host) >= SDHCI_SPEC_300) ||
                (host->quirks & SDHCI_QUIRK_USE_WIDE8))
            ctrl &= ~SDHCI_CTRL_8BITBUS;
        if (bus_width == 4)
            ctrl |= SDHCI_CTRL_4BITBUS;
        else
            ctrl &= ~SDHCI_CTRL_4BITBUS;
    }
    sdhci_writeb(host, ctrl, SDHCI_HOST_CONTROL);
}

static int sdhci_get_info(struct sdhci_host *host)
{
    uint32_t caps, caps_1 = 0;
    caps = sdhci_readl(host, SDHCI_CAPABILITIES);
    host->version = sdhci_readw(host, SDHCI_HOST_VERSION);

#if SDHCI_SD_ENABLE_SDMA
    /*
     * Force SDMA on regardless of the advertised capability bit: the
     * sibling WLAN driver on this same EMMC2 IP found SDHCI_CAN_DO_SDMA
     * unreliable, and leaving the data phase on PIO caps the card at
     * ~1MB/s. Both fallbacks keep the card usable if DMA turns out not
     * to work here: sdhci_sdma_init() stays on PIO when the dma pool is
     * unusable, sdhci_transfer_data_sdma() drops USE_SDMA permanently
     * after SDHCI_SDMA_FAIL_LIMIT consecutive failures.
     */
    host->flags |= USE_SDMA;
    slog("sdhci: caps=0x%08x can_do_sdma=%d, USE_SDMA forced on\n",
            caps, (caps & SDHCI_CAN_DO_SDMA) ? 1 : 0);
#endif

    if (SDHCI_GET_VERSION(host) >= SDHCI_SPEC_300) {
        caps_1 = sdhci_readl(host, SDHCI_CAPABILITIES_1);
        host->clk_mul = (caps_1 & SDHCI_CLOCK_MUL_MASK) >>
                SDHCI_CLOCK_MUL_SHIFT;
    }

    if (host->max_clk == 0) {
        if (SDHCI_GET_VERSION(host) >= SDHCI_SPEC_300)
            host->max_clk = (caps & SDHCI_CLOCK_V3_BASE_MASK) >>
                SDHCI_CLOCK_BASE_SHIFT;
        else
            host->max_clk = (caps & SDHCI_CLOCK_BASE_MASK) >>
                SDHCI_CLOCK_BASE_SHIFT;
        host->max_clk *= 1000000;
        if (host->clk_mul)
            host->max_clk *= host->clk_mul;
    }
    if (host->max_clk == 0) {
        printf("%s: Hardware doesn't specify base clock frequency\n",
               __func__);
        return -EINVAL;
    }

    return 0;
}


static void sdhci_set_uhs_timing(struct sdhci_host *host, uint32_t mode)
{
    uint32_t reg;

    reg = sdhci_readw(host, SDHCI_HOST_CONTROL2);
    reg &= ~SDHCI_CTRL_UHS_MASK;

    switch (mode) {
    case UHS_SDR25:
    case MMC_HS:
        reg |= SDHCI_CTRL_UHS_SDR25;
        break;
    case UHS_SDR50:
    case MMC_HS_52:
        reg |= SDHCI_CTRL_UHS_SDR50;
        break;
    case UHS_DDR50:
    case MMC_DDR_52:
        reg |= SDHCI_CTRL_UHS_DDR50;
        break;
    case UHS_SDR104:
    case MMC_HS_200:
        reg |= SDHCI_CTRL_UHS_SDR104;
        break;
    case MMC_HS_400:
    case MMC_HS_400_ES:
        reg |= SDHCI_CTRL_HS400;
        break;
    default:
        reg |= SDHCI_CTRL_UHS_SDR12;
    }

    sdhci_writew(host, reg, SDHCI_HOST_CONTROL2);
}


void sdhci_reset(uint8_t mask)
{
    unsigned long timeout;

    /* Wait max 100 ms */
    timeout = 100;
    sdhci_writeb(&_host, mask, SDHCI_SOFTWARE_RESET);
    while (sdhci_readb(&_host, SDHCI_SOFTWARE_RESET) & mask) {
        if (timeout == 0) {
            printf("%s: Reset 0x%x never completed.\n",
                   __func__, (int)mask);
            return;
        }
        timeout--;
        usleep(1000);
    }
}


static void sdhci_transfer_pio(struct sdhci_host *host, struct mmc_data *data)
{
    uint32_t i;
    uint8_t *offs;
    for (i = 0; i < data->blocksize; i += 4) {
                if (data->flags == MMC_DATA_READ) {
                        offs = (uint8_t*)data->dest + i;
            *(uint32_t *)offs = sdhci_readl(host, SDHCI_BUFFER);
                }
                else {
                        offs = (uint8_t*)data->src + i;
                        sdhci_writel(host, *(uint32_t *)offs, SDHCI_BUFFER);
                }
    }
}

static int sdhci_transfer_data(struct sdhci_host *host, struct mmc_data *data)
{
    unsigned int stat, rdy, mask, block = 0;
    bool transfer_done = false;
    uint64_t start = get_timer(0);

    rdy = SDHCI_INT_SPACE_AVAIL | SDHCI_INT_DATA_AVAIL;
    mask = SDHCI_DATA_AVAILABLE | SDHCI_SPACE_AVAILABLE;
    do {
        stat = sdhci_readl(host, SDHCI_INT_STATUS);
        if (stat & SDHCI_INT_ERROR) {
            printf("%s: Error detected in status(0x%X)!\n",
                 __func__, stat);
            return -EIO;
        }
        if (!transfer_done && (stat & rdy)) {
            if (sdhci_readl(host, SDHCI_PRESENT_STATE) & mask) {
                sdhci_writel(host, rdy, SDHCI_INT_STATUS);
                sdhci_transfer_pio(host, data);
                if (data->flags == MMC_DATA_READ)
                    data->dest += data->blocksize;
                else
                    data->src += data->blocksize;
                if (++block >= data->blocks) {
                    /* Keep looping until SDHCI_INT_DATA_END is
                     * seen, even if we finished sending all the
                     * blocks.
                     */
                    transfer_done = true;
                }
            }
        }
        /* Wall-clock bound, not an iteration budget: for writes
         * DATA_END only fires once the card releases busy after the
         * last block (flash programming), which on slow cards takes
         * far longer than the old 100000-tight-iteration budget,
         * reporting writes as failed although the data had been
         * accepted. The timeout must also be checked on every path
         * (the old "continue" branches skipped it and could hang
         * forever on a stuck FIFO). */
        if (get_timer(start) > SDHCI_TRANSFER_TIMEOUT_MS) {
            printf("%s: Transfer data timeout (stat 0x%x)\n",
                   __func__, stat);
            return -ETIMEDOUT;
        }
    } while (!(stat & SDHCI_INT_DATA_END));

    return 0;
}

/*
 * Wait out an SDMA data phase. Only two events matter: DMA_END (the
 * engine stopped at a buffer boundary and must be restarted from the
 * address it latched) and DATA_END (transfer complete). The FIFO is
 * never touched here, so a whole 256KB batch costs a couple of register
 * reads per poll instead of ~131 per 512-byte block.
 *
 * Writes reuse the PIO wall-clock bound: DATA_END only fires once the
 * card releases busy after the last block, which on slow cards takes far
 * longer than a fixed iteration budget would allow.
 */
static int sdhci_transfer_data_sdma(struct sdhci_host *host, struct mmc_data *data)
{
    unsigned int stat;
    uint64_t start = get_timer(0);

    while (1) {
        stat = sdhci_readl(host, SDHCI_INT_STATUS);
        if (stat & SDHCI_INT_ERROR) {
            if (++_sdma_fail_streak >= SDHCI_SDMA_FAIL_LIMIT) {
                host->flags &= ~USE_SDMA;
                _sdma_fail_ms = get_timer(0);
                slog("sdhci: SDMA error status=0x%x, %u consecutive fails -> PIO\n",
                        stat, _sdma_fail_streak);
            }
            return -EIO;
        }
        if (stat & SDHCI_INT_DMA_END) {
            /* boundary reached: restart from the latched system address */
            sdhci_writel(host, sdhci_readl(host, SDHCI_DMA_ADDRESS),
                    SDHCI_DMA_ADDRESS);
            sdhci_writel(host, SDHCI_INT_DMA_END, SDHCI_INT_STATUS);
        }
        if (stat & SDHCI_INT_DATA_END)
            break;
        if (get_timer(start) > SDHCI_TRANSFER_TIMEOUT_MS) {
            if (++_sdma_fail_streak >= SDHCI_SDMA_FAIL_LIMIT) {
                host->flags &= ~USE_SDMA;
                _sdma_fail_ms = get_timer(0);
                slog("sdhci: SDMA timeout status=0x%x, %u consecutive fails -> PIO\n",
                        stat, _sdma_fail_streak);
            }
            return -ETIMEDOUT;
        }
    }

    /* A full burst completed cleanly: drop any transient-failure streak
     * and recover a cooldown demotion (a failed probe re-demotes and
     * renews the cooldown timestamp). */
    _sdma_fail_streak = 0;
    host->flags |= USE_SDMA;
    if (data->flags == MMC_DATA_READ)
        memcpy(data->dest, _sdma_bounce, data->blocks * data->blocksize);
    return 0;
}

static void sdhci_cmd_done(struct sdhci_host *host, struct mmc_cmd *cmd)
{
    int i;
    if (cmd->resp_type & MMC_RSP_136) {
        for (i = 0; i < 4; i++) {
            cmd->response[i] = sdhci_readl(host,
                    SDHCI_RESPONSE + (3-i)*4) << 8;
            if (i != 3)
                cmd->response[i] |= sdhci_readb(host,
                        SDHCI_RESPONSE + (3-i)*4-1);
        }
    } else {
        cmd->response[0] = sdhci_readl(host, SDHCI_RESPONSE);
    }
}

static int sdhci_send_command(struct mmc_cmd *cmd, struct mmc_data *data)
{
    struct sdhci_host *host = &_host;
    unsigned int stat = 0;
    int ret = 0;
    int trans_bytes = 0, is_aligned = 1;
    uint32_t mask, flags, mode = 0;
    uint64_t start;
    bool use_sdma = false;

    host->start_addr = 0;

    mask = SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT;

    if (cmd->cmdidx == MMC_CMD_STOP_TRANSMISSION ||
        ((cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK ||
          cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK_HS200) && !data))
        mask &= ~SDHCI_DATA_INHIBIT;

    /* DATA inhibit stays set while the card holds DAT0 low after a
     * write (flash programming). Wait on wall-clock time: the old
     * delay-less counter spin burned its budget within a few ms and
     * its count leaked into the response wait below, so commands sent
     * while the card was still programming failed with fake timeouts. */
    start = get_timer(0);
    while (sdhci_readl(host, SDHCI_PRESENT_STATE) & mask) {
        if (get_timer(start) >= SDHCI_CMD_DEFAULT_TIMEOUT) {
            printf("%s: inhibit timeout, state 0x%x\n", __func__,
                   sdhci_readl(host, SDHCI_PRESENT_STATE));
            /* The inhibit bits are wedged: without a reset every
             * following command (including the CMD12 recovery the
             * mmc layer sends) would burn this whole timeout again
             * and fail too, stalling all SD I/O. */
            sdhci_reset(SDHCI_RESET_CMD);
            sdhci_reset(SDHCI_RESET_DATA);
            return -ECOMM;
        }
        usleep(1000);
    }

    sdhci_writel(host, SDHCI_INT_ALL_MASK, SDHCI_INT_STATUS);

    mask = SDHCI_INT_RESPONSE;
    if ((cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK ||
         cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK_HS200) && !data)
        mask = SDHCI_INT_DATA_AVAIL;

    if (!(cmd->resp_type & MMC_RSP_PRESENT))
        flags = SDHCI_CMD_RESP_NONE;
    else if (cmd->resp_type & MMC_RSP_136)
        flags = SDHCI_CMD_RESP_LONG;
    else if (cmd->resp_type & MMC_RSP_BUSY) {
        flags = SDHCI_CMD_RESP_SHORT_BUSY;
    } else
        flags = SDHCI_CMD_RESP_SHORT;

    if (cmd->resp_type & MMC_RSP_CRC)
        flags |= SDHCI_CMD_CRC;
    if (cmd->resp_type & MMC_RSP_OPCODE)
        flags |= SDHCI_CMD_INDEX;
    if (data || cmd->cmdidx ==  MMC_CMD_SEND_TUNING_BLOCK ||
        cmd->cmdidx == MMC_CMD_SEND_TUNING_BLOCK_HS200)
        flags |= SDHCI_CMD_DATA;

    if (data) {
        sdhci_writeb(host, 0xe, SDHCI_TIMEOUT_CONTROL);

        mode = SDHCI_TRNS_BLK_CNT_EN;
        trans_bytes = data->blocks * data->blocksize;
        if (data->blocks > 1)
            /*
             * Do NOT use AUTO CMD12 (SDHCI_TRNS_ACMD12) on this
             * controller: BCM2712's EMMC2 does not handle it and
             * both reads and writes fail with it enabled. The
             * proven path (same as the kernel boot driver, which
             * reliably reads the SD card on real Pi5 hardware) is
             * MULTI + BLK_CNT_EN with a manual CMD12 issued by
             * mmc.c after DATA_END. DATA_END here fires only after
             * the card releases busy, so the manual stop cannot
             * race the card's programming state.
             */
            mode |= SDHCI_TRNS_MULTI | SDHCI_TRNS_BLK_CNT_EN;

        if (data->flags == MMC_DATA_READ)
            mode |= SDHCI_TRNS_READ;

        /* Cooldown elapsed after a fail-streak demotion: probe SDMA
         * again instead of staying on the ~1MB/s PIO path until reboot.
         * _sdma_fail_ms == 0 means SDMA was never demoted (e.g. compiled
         * off), so this can never override a deliberate kill switch. */
        bool sdma_wanted = (host->flags & USE_SDMA) != 0;
        if (!sdma_wanted && _sdma_fail_ms != 0 && !_sdma_unavailable &&
                get_timer(_sdma_fail_ms) >= SDHCI_SDMA_RETRY_MS)
            sdma_wanted = true;
        if (sdma_wanted && trans_bytes > 0 &&
                (uint32_t)trans_bytes <= SDHCI_SDMA_BOUNCE_SIZE &&
                sdhci_sdma_init() == 0) {
            use_sdma = true;
            mode |= SDHCI_TRNS_DMA;
            if (data->flags != MMC_DATA_READ)
                memcpy(_sdma_bounce, data->src, trans_bytes);
            sdhci_writel(host, _sdma_bounce_phys, SDHCI_DMA_ADDRESS);
        }

        if (!_sdma_path_logged) {
            _sdma_path_logged = true;
            slog("sdhci: first data xfer path=%s trans_bytes=%d\n",
                    use_sdma ? "SDMA" : "PIO", trans_bytes);
        }

        sdhci_writew(host, SDHCI_MAKE_BLKSZ(SDHCI_DEFAULT_BOUNDARY_ARG,
                data->blocksize),
                SDHCI_BLOCK_SIZE);
        sdhci_writew(host, data->blocks, SDHCI_BLOCK_COUNT);
        sdhci_writew(host, mode, SDHCI_TRANSFER_MODE);
    } else if (cmd->resp_type & MMC_RSP_BUSY) {
        sdhci_writeb(host, 0xe, SDHCI_TIMEOUT_CONTROL);
    }

    sdhci_writel(host, cmd->cmdarg, SDHCI_ARGUMENT);
    sdhci_writew(host, SDHCI_MAKE_CMD(cmd->cmdidx, flags), SDHCI_COMMAND);

    start = get_timer(0);
    do {
        stat = sdhci_readl(host, SDHCI_INT_STATUS);
        if (stat & SDHCI_INT_ERROR)
            break;

        /* BROKEN_R1B: for R1b commands without data (CMD12...) this
         * controller intermittently never raises INT_RESPONSE, so a
         * manual stop after a multi-block read eventually fakes a
         * timeout, the card is left in the data state and every
         * following transfer wedges. Use the EXACT condition of the
         * kernel boot driver, which sustains full-rootfs reads on
         * real Pi5 hardware: DAT lines idle == command done. Do NOT
         * additionally require DAT0 high here — that extra condition
         * may never be met on this controller during a read-stop and
         * would disable the workaround entirely. Post-stop busy
         * safety (writes) is guaranteed by mmc.c polling CMD13
         * (mmc_poll_for_busy) after every stop instead. */
        if ((host->quirks & SDHCI_QUIRK_BROKEN_R1B) &&
            (cmd->resp_type & MMC_RSP_BUSY) && !data) {
            uint32_t state = sdhci_readl(host, SDHCI_PRESENT_STATE);
            if (!(state & SDHCI_DAT_ACTIVE)) {
                sdhci_cmd_done(host, cmd);
                sdhci_writel(host, SDHCI_INT_ALL_MASK,
                        SDHCI_INT_STATUS);
                return 0;
            }
        }

        if (get_timer(start) >= SDHCI_READ_STATUS_TIMEOUT) {
            printf("%s: Timeout for status update: %08x %08x\n",
                   __func__, stat, mask);
            dump(host);
            /* A command was issued and never completed: reset the
             * CMD/DATA lines like the normal error path below does,
             * or the controller stays wedged for every later command. */
            sdhci_reset(SDHCI_RESET_CMD);
            sdhci_reset(SDHCI_RESET_DATA);
            return -ETIMEDOUT;
        }
    } while ((stat & mask) != mask);

    if ((stat & (SDHCI_INT_ERROR | mask)) == mask) {
        sdhci_cmd_done(host, cmd);
        sdhci_writel(host, mask, SDHCI_INT_STATUS);
    } else
        ret = -1;

    /* R1b without data (CMD12/...): this controller's busy signalling
     * for such commands is unreliable (SDHCI_QUIRK_BROKEN_R1B), so
     * poll DAT0 directly. Returning while the card still holds DAT0
     * low made a "successful" stop command race the card's internal
     * programming. */
    if (!ret && (cmd->resp_type & MMC_RSP_BUSY) && !data) {
        start = get_timer(0);
        while (!(sdhci_readl(host, SDHCI_PRESENT_STATE) &
                SDHCI_DATA_0_LVL_MASK)) {
            if (get_timer(start) > SDHCI_R1B_BUSY_TIMEOUT_MS) {
                printf("%s: R1b busy timeout\n", __func__);
                ret = -ETIMEDOUT;
                break;
            }
            usleep(100);
        }
    }

    if (!ret && data) {
        if (use_sdma)
            ret = sdhci_transfer_data_sdma(host, data);
        else
            ret = sdhci_transfer_data(host, data);
    }

    if (host->quirks & SDHCI_QUIRK_WAIT_SEND_CMD)
        usleep(10);

    stat = sdhci_readl(host, SDHCI_INT_STATUS);
    sdhci_writel(host, SDHCI_INT_ALL_MASK, SDHCI_INT_STATUS);

    if (!ret) {
        if ((host->quirks & SDHCI_QUIRK_32BIT_DMA_ADDR) &&
                !is_aligned && (data->flags == MMC_DATA_READ))
            memcpy(data->dest, host->align_buffer, trans_bytes);
        return 0;
    }
    sdhci_reset(SDHCI_RESET_CMD);
    sdhci_reset(SDHCI_RESET_DATA);

    if (stat & SDHCI_INT_TIMEOUT)
        return -ETIMEDOUT;
    else
        return -ECOMM;
}

static int sdhci_set_ios(struct mmc *mmc)
{
    struct sdhci_host *host = &_host;

    if (mmc->clock != host->clock) {
        if (sdhci_set_clock(host, mmc->clock) != 0)
            return -1;
        host->clock = mmc->clock;
    }

    if (mmc->clk_disable)
        sdhci_set_clock(host, 0);

    sdhci_set_bus_width(host, mmc->bus_width);
    sdhci_set_uhs_timing(host, mmc->selected_mode);
    return 0;
}

static struct bus_ops _ops = {
    .set_ios = sdhci_set_ios,
    .send_command = sdhci_send_command,
    /* BCM2712 EMMC2 AUTO CMD12 is unusable: mmc.c must issue the
     * manual CMD12 after every multi-block transfer. */
    .auto_stop = false,
};

struct bus_ops* bcm2712_sdhci_init(void)
{
    /*
     * On BCM2712 the SD card slot is wired to the dedicated EMMC host
     * at 0x1000FFF000; no GPIO pinmux or host selection is needed.
     */

    _host.bus_width  = 1;
    /* bcm2712.dtsi wires both SDHCI hosts through the dedicated EMMC
     * clock domain; the sibling raspi5 WLAN sdio2 path already uses
     * the fixed 200MHz clk_emmc2 rate for the exact same divider math.
     * Keeping 50MHz here makes every requested SD clock 4x too fast on
     * real hardware once sdhci_set_clock() encodes the v3 divider. */
    _host.max_clk = 200000000;
    _host.clock = 400000;
    _host.name = "sdhci";
    _host.ioaddr = (uint8_t*)EMMC_BASE;
    _host.twoticks_delay = ((2 * 1000000) / 400000) + 1;
    _host.last_write = 0;
    _host.quirks = SDHCI_QUIRK_BROKEN_VOLTAGE | SDHCI_QUIRK_BROKEN_R1B |
        SDHCI_QUIRK_WAIT_SEND_CMD | SDHCI_QUIRK_NO_HISPD_BIT;
    _host.voltages = MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;

    sdhci_reset(SDHCI_RESET_ALL);
    sdhci_set_power(&_host, MMC_VDD_33_34);

    sdhci_get_info(&_host);

    /* Select SDMA in HOST_CONTROL (the field defaults to SDMA=0 after
     * reset, write it explicitly anyway - same as the WLAN sdio2 path). */
    if (_host.flags & USE_SDMA) {
        uint8_t ctrl = sdhci_readb(&_host, SDHCI_HOST_CONTROL);
        ctrl &= ~SDHCI_CTRL_DMA_MASK;
        ctrl |= SDHCI_CTRL_SDMA;
        sdhci_writeb(&_host, ctrl, SDHCI_HOST_CONTROL);
    }

    sdhci_set_clock(&_host, 25000000);
    sdhci_set_bus_width(&_host, 4);
    sdhci_set_uhs_timing(&_host, 0);
    /* Enable only interrupts served by the SD controller */
    sdhci_writel(&_host, SDHCI_INT_DATA_MASK | SDHCI_INT_CMD_MASK,
            SDHCI_INT_ENABLE);

    /* Mask all sdhci interrupt sources */
    sdhci_writel(&_host, SDHCI_INT_DATA_MASK | SDHCI_INT_CMD_MASK,
            SDHCI_SIGNAL_ENABLE);
    return &_ops;
}
