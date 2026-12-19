/* Realtek RTS525A / RTS5249-family PCIe SD card reader (rtsx_pci), polled.
 *
 * The Strix Halo on-board reader is a Realtek RTS525A (10ec:525a), NOT an
 * SDHCI host; bsp_sdhci.c only covers standard SDHCI (QEMU). This backend
 * drives the rtsx chip directly. Register access uses the HAIMR indirect
 * register (0x10): a single read/write transaction polled to completion,
 * which avoids the batched host-command-buffer interface for plain register
 * IO. SD commands and data still go through the SD transfer engine.
 *
 * Reference: Linux drivers/misc/cardreader/rtsx_pcr.c + rts5249.c and
 * drivers/mmc/host/rtsx_pci_sdmmc.c (register map in include/linux/rtsx_pci.h).
 * Polled (no interrupts), mirroring the other strix.halo storage backends.
 *
 * NOTE: untested on hardware (no QEMU rtsx model); bring-up logs use klog. */
#include <bsp/bsp_sd.h>
#include <bsp/x86_pio.h>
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
#include <sd/sd.h>

#define RTSX_BAR_VA   0x8200100000ULL

/* PCI MMIO registers (BAR0 on most PIDs, BAR1 on the RTS525A) */
#define RTSX_HCBAR    0x00
#define RTSX_HCBCTLR  0x04
#define RTSX_HDBAR    0x08
#define RTSX_HDBCTLR  0x0C
#define RTSX_HAIMR    0x10
#define RTSX_BIPR     0x14
#define RTSX_BIER     0x18

#define HAIMR_TRANS_START  (1u << 31)
#define HAIMR_READ         0x00
#define HAIMR_WRITE        (1u << 30)
#define HAIMR_READ_START   (HAIMR_TRANS_START | HAIMR_READ)
#define HAIMR_WRITE_START  (HAIMR_TRANS_START | HAIMR_WRITE)

#define TRIG_DMA      (1u << 31)
#define STOP_DMA      (1u << 28)
#define SDMA_MODE     0x00

#define TRANS_OK_INT    (1u << 29)
#define TRANS_FAIL_INT  (1u << 28)
#define SD_EXIST        (1u << 16)
#define DMA_DONE_INT    0x80
#define LINK_RDY_INT    0x20

/* SD engine registers (HAIMR address space) */
#define SD_CFG1       0xFDA0
#define   SD_CLK_DIVIDE_MASK  0xC0
#define   SD_CLK_DIVIDE_0     0x00
#define   SD_CLK_DIVIDE_128   0x80
#define   SD_MODE_SELECT_MASK 0x0C
#define   SD_20_MODE          0x00   /* 0x04 is DDR, 0x08 SD 3.0 */
#define SD_CFG2       0xFDA1
#define   SD_NO_CALCULATE_CRC7   0x80
#define   SD_NO_CHECK_CRC16      0x40
#define   SD_NO_CHECK_WAIT_CRC_TO 0x20
#define   SD_NO_WAIT_BUSY_END    0x00
#define   SD_NO_CHECK_CRC7       0x04
#define   SD_RSP_LEN_0           0x00
#define   SD_RSP_TYPE_R0         0x04
#define   SD_RSP_TYPE_R1         0x01
#define   SD_RSP_TYPE_R1b        0x09
#define   SD_RSP_TYPE_R2         0x02
#define   SD_RSP_TYPE_R3         0x05
#define SD_STAT1      0xFDA3
#define   SD_CRC7_ERR            0x80
#define   SD_CRC16_ERR           0x40
#define SD_BUS_STAT   0xFDA5
#define SD_PAD_CTL    0xFDA6
#define   SD_IO_USING_3V3        0x7F
#define SD_CMD0       0xFDA9
#define   SD_CMD_START           0x40
#define SD_CMD1       0xFDAA
#define SD_CMD2       0xFDAB
#define SD_CMD3       0xFDAC
#define SD_CMD4       0xFDAD
#define SD_BYTE_CNT_L 0xFDAF
#define SD_BYTE_CNT_H 0xFDB0
#define SD_BLOCK_CNT_L 0xFDB1
#define SD_BLOCK_CNT_H 0xFDB2
#define SD_TRANSFER   0xFDB3
#define   SD_TRANSFER_START      0x80
#define   SD_TRANSFER_END        0x40
#define   SD_STAT_IDLE           0x20
#define   SD_TM_AUTO_WRITE_3     0x01
#define   SD_TM_CMD_RSP          0x08
#define   SD_TM_AUTO_READ_2      0x0E

#define CARD_PWR_CTL  0xFD50
#define CARD_DATA_SOURCE 0xFD5B
#define   PINGPONG_BUFFER        0x01
#define   RING_BUFFER            0x00
#define CARD_DRIVE_SEL 0xFD53
#define CARD_CLK_EN   0xFD69
#define   SD_CLK_EN              0x04
#define FPDCTL        0xFC00
#define   SSC_POWER_DOWN         0x01
#define CLK_DIV       0xFC03
#define SSC_CTL1      0xFC11
#define   SSC_8X_EN              0x40
#define   SSC_SEL_4M             0x10
#define SSC_CTL2      0xFC12
#define RCCTL         0xFC14
#define IRQSTAT0      0xFE21
#define DMATC0        0xFE28
#define DMACTL        0xFE2C
#define   DMA_DIR_TO_CARD        0x00
#define   DMA_DIR_FROM_CARD      0x02
#define   DMA_EN                 0x01
#define   DMA_512                (2 << 4)
#define ASPM_FORCE_CTL 0xFE57
#define PM_CLK_FORCE_CTL 0xFE58
#define CHANGE_LINK_STATE 0xFE5B
#define PERST_GLITCH_WIDTH 0xFE5C
#define HOST_SLEEP_STATE 0xFE60
#define NFTS_TX_CTRL  0xFE72
#define GPIO_CTL      0xFC1F
#define LDO_PWR_SEL   0xFE78
#define OLT_LED_CTL   0xFC1E
#define PETXCFG       0xFF03
#define L1SUB_CONFIG3 0xFE8F
#define PPBUF_BASE2   0xFA00
/* rts5249_fill_driving(): 3V3 pad drive, sd30_drive_sel_3v3 = CFG_DRIVER_TYPE_B */
#define SD30_CLK_DRIVE_SEL 0xFD5A
#define SD30_CMD_DRIVE_SEL 0xFD5E
#define SD30_DAT_DRIVE_SEL 0xFD5F
#define   SD30_DRIVE_3V3_TYPE_B 0x96
/* rtsx_pci.h RTSX_CARD_DRIVE_DEFAULT = MS_DRIVE_8mA | GPIO_DRIVE_8mA */
#define   CARD_DRIVE_DEFAULT   0x41

static volatile uint8_t *_regs;
static bool _present;
static uint64_t _sectors;
static uint32_t _rca;
static bool _sdhc;
static uint8_t *_dma_buf;
static ewokos_addr_t _dma_pa;

static uint32_t pci_cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off) {
    return x86_pci_read32(bus, dev, func, off);
}
static void pci_cfg_write16(uint8_t bus, uint8_t dev, uint8_t func, uint8_t off, uint16_t val) {
    x86_pci_write16(bus, dev, func, off, val);
}

static uint32_t rd32(uint32_t off) { return *(volatile uint32_t *)(_regs + off); }
static void wr32(uint32_t off, uint32_t val) { *(volatile uint32_t *)(_regs + off) = val; }

static void rtsx_delay_us(uint32_t us) {
    volatile uint32_t n = us * 100;
    while (n--) { __asm__ volatile("pause"); }
}

/* HAIMR indirect register write: addr/mask/data, poll TRANS_END clear. */
static int wr_reg(uint16_t addr, uint8_t mask, uint8_t data) {
    uint32_t val = HAIMR_WRITE_START | ((uint32_t)(addr & 0x3FFF) << 16) |
                   ((uint32_t)mask << 8) | data;
    wr32(RTSX_HAIMR, val);
    for (int i = 0; i < 100000; i++) {
        val = rd32(RTSX_HAIMR);
        if ((val & HAIMR_TRANS_START) == 0)
            return 0;
        rtsx_delay_us(1);
    }
    return -1;
}

static int rd_reg(uint16_t addr, uint8_t *data) {
    uint32_t val = HAIMR_READ_START | ((uint32_t)(addr & 0x3FFF) << 16);
    wr32(RTSX_HAIMR, val);
    for (int i = 0; i < 100000; i++) {
        val = rd32(RTSX_HAIMR);
        if ((val & HAIMR_TRANS_START) == 0) {
            if (data) *data = (uint8_t)(val & 0xFF);
            return 0;
        }
        rtsx_delay_us(1);
    }
    return -1;
}

/* rts5249.c: rts52xa_save_content_to_autoload_space() registers */
#define RTSX_RESET_LOAD_REG          0xFE5E
#define RTSX_RTS524A_PME_FORCE_CTL   0xFF78
#define RTSX_REG_EFUSE_BYPASS        0x08
#define RTSX_REG_EFUSE_POR           0x04
#define RTSX_REG_EFUSE_POWER_MASK    0x03
#define RTSX_REG_EFUSE_POWERON       0x03
#define RTSX_RTS525A_BIOS_CFG        0xFF2D
#define RTSX_RTS525A_LOAD_BIOS_FLAG  0x01
#define RTSX_RTS525A_CLEAR_BIOS_FLAG 0x00
#define RTSX_RTS525A_EFUSE_CTL       0xFC32
#define RTSX_RTS525A_EFUSE_ADD       0xFC33
#define RTSX_RTS525A_EFUSE_DATA      0xFC35
#define RTSX_REG_EFUSE_ENABLE        0x80
#define RTSX_REG_EFUSE_MODE          0x40
#define RTSX_REG_EFUSE_ADD_MASK      0x3F
#define RTSX_PID_524A                0x524A
#define RTSX_PID_525A                0x525A

static uint16_t _rtsx_pid;

/* wait for the efuse transfer to end (ctl bit7 clear), bounded like Linux */
static void rtsx_efuse_wait(void) {
    uint8_t tmp = 0;
    for (int j = 0; j < 1024; j++) {
        if (rd_reg(RTSX_RTS525A_EFUSE_CTL, &tmp) != 0)
            return;
        if ((tmp & 0x80) == 0)
            return;
    }
}

/* rts52xa_save_content_from_efuse(): copy efuse content into the autoload
 * space the chip reloads its registers from. */
static void rtsx_save_content_from_efuse(void) {
    uint8_t val = 0, cnt, sv;

    wr_reg(RTSX_RTS524A_PME_FORCE_CTL,
           RTSX_REG_EFUSE_BYPASS | RTSX_REG_EFUSE_POR, RTSX_REG_EFUSE_POR);
    rtsx_delay_us(1);

    wr_reg(RTSX_RTS525A_EFUSE_ADD, RTSX_REG_EFUSE_ADD_MASK, 0x00);
    wr_reg(RTSX_RTS525A_EFUSE_CTL, RTSX_REG_EFUSE_ENABLE | RTSX_REG_EFUSE_MODE,
           RTSX_REG_EFUSE_ENABLE);
    rtsx_efuse_wait();
    if (rd_reg(RTSX_RTS525A_EFUSE_DATA, &val) != 0)
        return;
    cnt = val & 0x0F;
    sv = val & 0x10;

    if (sv) {
        for (int i = 0; i < 4; i++) {
            wr_reg(RTSX_RTS525A_EFUSE_ADD, RTSX_REG_EFUSE_ADD_MASK, 0x04 + i);
            wr_reg(RTSX_RTS525A_EFUSE_CTL,
                   RTSX_REG_EFUSE_ENABLE | RTSX_REG_EFUSE_MODE, RTSX_REG_EFUSE_ENABLE);
            rtsx_efuse_wait();
            if (rd_reg(RTSX_RTS525A_EFUSE_DATA, &val) != 0)
                return;
            wr_reg(0xFF04 + i, 0xFF, val);
        }
    } else {
        wr_reg(0xFF04, 0xFF, (uint8_t)(0x10EC & 0xFF));
        wr_reg(0xFF05, 0xFF, (uint8_t)(0x10EC >> 8));
        wr_reg(0xFF06, 0xFF, (uint8_t)(_rtsx_pid & 0xFF));
        wr_reg(0xFF07, 0xFF, (uint8_t)(_rtsx_pid >> 8));
    }

    for (int i = 0; i < cnt * 4; i++) {
        wr_reg(RTSX_RTS525A_EFUSE_ADD, RTSX_REG_EFUSE_ADD_MASK,
               (uint8_t)((sv ? 0x08 : 0x04) + i));
        wr_reg(RTSX_RTS525A_EFUSE_CTL,
               RTSX_REG_EFUSE_ENABLE | RTSX_REG_EFUSE_MODE, RTSX_REG_EFUSE_ENABLE);
        rtsx_efuse_wait();
        if (rd_reg(RTSX_RTS525A_EFUSE_DATA, &val) != 0)
            return;
        wr_reg(0xFF08 + i, 0xFF, val);
    }
    wr_reg(0xFF00, 0xFF, (uint8_t)((cnt & 0x7F) | 0x80));
    wr_reg(RTSX_RTS524A_PME_FORCE_CTL,
           RTSX_REG_EFUSE_BYPASS | RTSX_REG_EFUSE_POR, RTSX_REG_EFUSE_BYPASS);
}

/* rts52xa_save_content_to_autoload_space(): 524A/525A only */
static void rtsx_save_content_to_autoload_space(void) {
    uint8_t val = 0;

    if (_rtsx_pid != RTSX_PID_524A && _rtsx_pid != RTSX_PID_525A)
        return;
    if (rd_reg(RTSX_RESET_LOAD_REG, &val) != 0)
        return;

    if (val & 0x02) {
        if (rd_reg(RTSX_RTS525A_BIOS_CFG, &val) != 0)
            return;
        if (val & RTSX_RTS525A_LOAD_BIOS_FLAG) {
            wr_reg(RTSX_RTS525A_BIOS_CFG, RTSX_RTS525A_LOAD_BIOS_FLAG,
                   RTSX_RTS525A_CLEAR_BIOS_FLAG);
            wr_reg(RTSX_RTS524A_PME_FORCE_CTL, RTSX_REG_EFUSE_POWER_MASK,
                   RTSX_REG_EFUSE_POWERON);
            rtsx_delay_us(1000);
            rtsx_save_content_from_efuse();
        } else {
            if (rd_reg(RTSX_RTS524A_PME_FORCE_CTL, &val) != 0)
                return;
            if (!(val & 0x08))
                rtsx_save_content_from_efuse();
        }
    } else {
        /* Load from autoload */
        wr_reg(0xFF00, 0xFF, 0x80);
        wr_reg(0xFF04, 0xFF, (uint8_t)(0x10EC & 0xFF));
        wr_reg(0xFF05, 0xFF, (uint8_t)(0x10EC >> 8));
        wr_reg(0xFF06, 0xFF, (uint8_t)(_rtsx_pid & 0xFF));
        wr_reg(0xFF07, 0xFF, (uint8_t)(_rtsx_pid >> 8));
    }
}

static uint32_t pci_cfg_read32_stable(uint8_t bus, uint8_t dev, uint8_t func,
        uint8_t off) {
    return pci_cfg_read32(bus, dev, func, off);
}

static int rtsx_find(uint64_t *bar) {
    for (uint32_t bus = 0; bus < 256; bus++) {
        for (uint32_t dev = 0; dev < 32; dev++) {
            for (uint32_t fn = 0; fn < 8; fn++) {
                uint32_t id = pci_cfg_read32_stable((uint8_t)bus, (uint8_t)dev,
                        (uint8_t)fn, 0);
                uint16_t ven = id & 0xFFFF, dev_id = id >> 16;
                uint8_t off;
                uint32_t lo;
                uint64_t base;
                if (ven == 0xFFFF) { if (fn == 0) break; continue; }
                if (ven != 0x10EC) continue;
                if (dev_id != 0x525A && dev_id != 0x5249 && dev_id != 0x5250 &&
                    dev_id != 0x524A)
                    continue;
                pci_cfg_write16(bus, dev, fn, 0x04,
                        pci_cfg_read32(bus, dev, fn, 0x04) | 0x0006);
                /* rtsx_pcr.c: the RTS525A (and 0x5264) keep their register
                 * window in BAR1, every other PID in BAR0. The real machine's
                 * RTS525A has BAR0 unassigned and BAR1 @0xd5200000, so
                 * decoding BAR0 and taking BAR1 as its high half yields a
                 * bogus 64-bit base. */
                off = (dev_id == 0x525A) ? 0x14 : 0x10;
                lo = pci_cfg_read32_stable((uint8_t)bus, (uint8_t)dev,
                        (uint8_t)fn, off);
                if (lo & 1) continue;
                base = lo & ~0xFu;
                if ((lo & 0x6) == 0x4) {
                    base |= (uint64_t)(pci_cfg_read32_stable((uint8_t)bus,
                            (uint8_t)dev, (uint8_t)fn, (uint8_t)(off + 4)) &
                            ~0xFu) << 32;
                }
                *bar = base;
                _rtsx_pid = dev_id;
                return 0;
            }
        }
    }
    return -1;
}

/* rts5249.c: post-send 524A/525A writes, rts525a_extra_init_hw() and
 * rts525a_optimize_phy(). Offsets and bits taken from include/linux/rtsx_pci.h
 * and drivers/misc/cardreader/rtsx_pcr.h. */
#define RTSX_REG_VREF               0xFE97
#define   RTSX_PWD_SUSPND_EN        0x10
#define RTSX_RTS524A_AUTOLOAD_CFG1  0xFF7C
#define   RTSX_CD_RESUME_EN_MASK    0xF0
#define RTSX_RTS524A_PM_CTRL3       0xFF7E
#define   RTSX_D3_DELINK_MODE_EN    0x10
#define RTSX_PM_CTRL3               0xFF46
#define RTSX_RTS5250_CLK_CFG3       0xFF79
#define   RTSX_RTS525A_CFG_MEM_PD   0xF0
#define RTSX_PCLK_CTL               0xFE55
#define   RTSX_PCLK_MODE_SEL        0x20
#define RTSX_L1SUB_CONFIG2          0xFE8E
#define   RTSX_L1SUB_AUTO_CFG       0x02
#define RTSX_RREF_CFG               0xFF6C
#define   RTSX_RREF_VBGSEL_MASK     0x38
#define   RTSX_RREF_VBGSEL_1V25     0x28
#define RTSX_OOBS_CONFIG            0xFF6E
#define   RTSX_OOBS_AUTOK_DIS       0x80
#define   RTSX_OOBS_VAL_MASK        0x1F
#define RTSX_LDO_VCC_CFG0           0xFF72
#define   RTSX_LDO_VCC_LMTVTH_MASK  0x30
#define   RTSX_LDO_VCC_LMTVTH_2A    0x10
#define RTSX_LDO_VCC_CFG1           0xFF73
#define   RTSX_LDO_VCC_TUNE_MASK    0x07
#define   RTSX_LDO_VCC_3V3          0x07
#define RTSX_PWR_GATE_CTRL          0xFE75
#define   RTSX_LDO3318_PWR_MASK     0x06
#define   RTSX_SD_POWER_MASK        0x03
#define   RTSX_SD_VCC_PARTIAL_POWER_ON 0x02
#define   RTSX_SD_VCC_POWER_ON      0x00
#define RTSX_LDO_VIO_CFG            0xFF75
#define   RTSX_LDO_VIO_TUNE_MASK    0x07
#define   RTSX_LDO_VIO_1V7          0x03
#define RTSX_LDO_DV12S_CFG          0xFF76
#define   RTSX_LDO_D12_TUNE_MASK    0x07
#define   RTSX_LDO_D12_TUNE_DF      0x04
#define RTSX_LDO_AV12S_CFG          0xFF77
#define   RTSX_LDO_AV12_TUNE_MASK   0x07
#define   RTSX_LDO_AV12_TUNE_DF     0x04
#define RTSX_DUMMY_REG_RESET_0      0xFE90
#define   RTSX_IC_VER_A             0x00
#define   RTSX_FORCE_CLKREQ_DELINK_MASK 0x80
#define   RTSX_FORCE_CLKREQ_HIGH    0x00
#define RTSX_REG_EFUSE_POWEROFF     0x00

/* PHY access: rtsx_pcr.c __rtsx_pci_write_phy_register() */
#define RTSX_PHYRWCTL 0xFE3C
#define RTSX_PHYDATA0 0xFE3D
#define RTSX_PHYDATA1 0xFE3E
#define RTSX_PHYADDR  0xFE3F
#define RTSX_PHY_FLD0 0x1D      /* Linux _PHY_FLD0; PHY_FLD0 is a different 0x1A reg */
#define   RTSX_PHY_FLD0_CLK_REQ_20C  0x8000
#define   RTSX_PHY_FLD0_RX_IDLE_EN   0x1000
#define   RTSX_PHY_FLD0_BIT_ERR_RSTN 0x0800
#define   RTSX_PHY_FLD0_BER_COUNT    0x01E0
#define   RTSX_PHY_FLD0_BER_TIMER    0x001E
#define   RTSX_PHY_FLD0_CHECK_EN     0x0001
#define RTSX_PHY_ANA03 0x03
#define   RTSX_PHY_ANA03_TIMER_MAX   0x2700
#define   RTSX_PHY_ANA03_OOBS_DEB_EN 0x0040
#define   RTSX_PHY_CMU_DEBUG_EN      0x0008
#define RTSX_PHY_REV0 0x19
#define   RTSX_PHY_REV0_FILTER_OUT   0x3800
#define   RTSX_PHY_REV0_CDR_BYPASS_PFD 0x0100
#define   RTSX_PHY_REV0_CDR_RX_IDLE_BYPASS 0x0002

static int rtsx_write_phy(uint8_t addr, uint16_t val) {
    uint8_t tmp = 0;
    if (wr_reg(RTSX_PHYDATA0, 0xFF, (uint8_t)val) != 0) return -1;
    if (wr_reg(RTSX_PHYDATA1, 0xFF, (uint8_t)(val >> 8)) != 0) return -1;
    if (wr_reg(RTSX_PHYADDR, 0xFF, addr) != 0) return -1;
    if (wr_reg(RTSX_PHYRWCTL, 0xFF, 0x81) != 0) return -1;
    for (int i = 0; i < 100000; i++) {
        if (rd_reg(RTSX_PHYRWCTL, &tmp) != 0) return -1;
        if (!(tmp & 0x80)) return 0;
    }
    return -1;
}

/* rts5249_get_ic_version(): DUMMY_REG_RESET_0[3:0] */
static uint8_t rtsx_ic_version(void) {
    uint8_t v = 0xFF;
    if (rd_reg(RTSX_DUMMY_REG_RESET_0, &v) != 0) return 0xFF;
    return v & 0x0F;
}

/* rts525a_optimize_phy(); Linux runs it before the base register batch. The
 * 5249/524A variants are a different, much longer PHY sequence and are not
 * ported: this board's reader is a 525A. */
static void rtsx_optimize_phy(void) {
    if (_rtsx_pid != RTSX_PID_525A) return;
    wr_reg(RTSX_RTS524A_PM_CTRL3, RTSX_D3_DELINK_MODE_EN, 0x00);
    rtsx_write_phy(RTSX_PHY_FLD0,
                   RTSX_PHY_FLD0_CLK_REQ_20C | RTSX_PHY_FLD0_RX_IDLE_EN |
                   RTSX_PHY_FLD0_BIT_ERR_RSTN | RTSX_PHY_FLD0_BER_COUNT |
                   RTSX_PHY_FLD0_BER_TIMER | RTSX_PHY_FLD0_CHECK_EN);
    rtsx_write_phy(RTSX_PHY_ANA03, RTSX_PHY_ANA03_TIMER_MAX |
                   RTSX_PHY_ANA03_OOBS_DEB_EN | RTSX_PHY_CMU_DEBUG_EN);
    if (rtsx_ic_version() == RTSX_IC_VER_A) {
        rtsx_write_phy(RTSX_PHY_REV0, RTSX_PHY_REV0_FILTER_OUT |
                       RTSX_PHY_REV0_CDR_BYPASS_PFD |
                       RTSX_PHY_REV0_CDR_RX_IDLE_BYPASS);
    }
}

static int rtsx_init_hw(void) {
    /* power on SSC */
    wr_reg(FPDCTL, SSC_POWER_DOWN, 0);
    rtsx_delay_us(200);

    rtsx_optimize_phy();

    wr_reg(CLK_DIV, 0x07, 0x07);
    wr_reg(HOST_SLEEP_STATE, 0x03, 0x00);
    wr_reg(CARD_CLK_EN, 0x1E, 0);
    wr_reg(CHANGE_LINK_STATE, 0x0A, 0);
    wr_reg(CARD_DRIVE_SEL, 0xFF, CARD_DRIVE_DEFAULT);
    wr_reg(SSC_CTL1, 0xFF, SSC_8X_EN | SSC_SEL_4M);
    wr_reg(SSC_CTL2, 0xFF, 0x12);
    wr_reg(CHANGE_LINK_STATE, 0x16, 0x10);
    wr_reg(IRQSTAT0, LINK_RDY_INT, LINK_RDY_INT);
    wr_reg(PERST_GLITCH_WIDTH, 0xFF, 0x80);
    wr_reg(RCCTL, 0x01, 0x00);
    wr_reg(NFTS_TX_CTRL, 0x02, 0);
    wr_reg(PM_CLK_FORCE_CTL, 1, 1);

    /* rts5249_extra_init_hw() command batch */
    rtsx_save_content_to_autoload_space();
    wr_reg(L1SUB_CONFIG3, 0xFF, 0x00);
    wr_reg(GPIO_CTL, 0x02, 0x02);
    wr_reg(ASPM_FORCE_CTL, 0x3F, 0);
    wr_reg(LDO_PWR_SEL, 0x03, 0x00);
    wr_reg(LDO_PWR_SEL, 0x03, 0x01);
    wr_reg(OLT_LED_CTL, 0x0F, 0x02);
    wr_reg(SD30_CLK_DRIVE_SEL, 0xFF, SD30_DRIVE_3V3_TYPE_B);
    wr_reg(SD30_CMD_DRIVE_SEL, 0xFF, SD30_DRIVE_3V3_TYPE_B);
    wr_reg(SD30_DAT_DRIVE_SEL, 0xFF, SD30_DRIVE_3V3_TYPE_B);
    wr_reg(PETXCFG, 0x30, 0x30);

    /* post-send writes of rts5249_extra_init_hw() */
    if (_rtsx_pid == RTSX_PID_524A || _rtsx_pid == RTSX_PID_525A) {
        wr_reg(RTSX_REG_VREF, RTSX_PWD_SUSPND_EN, RTSX_PWD_SUSPND_EN);
        wr_reg(RTSX_RTS524A_AUTOLOAD_CFG1, RTSX_CD_RESUME_EN_MASK,
               RTSX_CD_RESUME_EN_MASK);
        /* no RTD3 */
        wr_reg(RTSX_RTS524A_PM_CTRL3, 0x01, 0x00);
        wr_reg(RTSX_RTS524A_PME_FORCE_CTL, 0x30, 0x20);
    }
    /* no vendor cfg: CLKREQ# stays high */
    wr_reg(PETXCFG, RTSX_FORCE_CLKREQ_DELINK_MASK, RTSX_FORCE_CLKREQ_HIGH);
    wr_reg((_rtsx_pid == RTSX_PID_524A || _rtsx_pid == RTSX_PID_525A) ?
           RTSX_RTS524A_PM_CTRL3 : RTSX_PM_CTRL3, 0x10, 0x00);
    if (_rtsx_pid == RTSX_PID_524A || _rtsx_pid == RTSX_PID_525A) {
        wr_reg(RTSX_RTS524A_PME_FORCE_CTL, RTSX_REG_EFUSE_POWER_MASK,
               RTSX_REG_EFUSE_POWEROFF);
    }

    /* rts525a_extra_init_hw() on top of the 5249 sequence */
    if (_rtsx_pid == RTSX_PID_525A) {
        wr_reg(RTSX_RTS5250_CLK_CFG3, RTSX_RTS525A_CFG_MEM_PD,
               RTSX_RTS525A_CFG_MEM_PD);
        wr_reg(RTSX_PCLK_CTL, RTSX_PCLK_MODE_SEL, RTSX_PCLK_MODE_SEL);
        if (rtsx_ic_version() == RTSX_IC_VER_A) {
            wr_reg(RTSX_L1SUB_CONFIG2, RTSX_L1SUB_AUTO_CFG, RTSX_L1SUB_AUTO_CFG);
            wr_reg(RTSX_RREF_CFG, RTSX_RREF_VBGSEL_MASK, RTSX_RREF_VBGSEL_1V25);
            wr_reg(RTSX_LDO_VIO_CFG, RTSX_LDO_VIO_TUNE_MASK, RTSX_LDO_VIO_1V7);
            wr_reg(RTSX_LDO_DV12S_CFG, RTSX_LDO_D12_TUNE_MASK, RTSX_LDO_D12_TUNE_DF);
            wr_reg(RTSX_LDO_AV12S_CFG, RTSX_LDO_AV12_TUNE_MASK, RTSX_LDO_AV12_TUNE_DF);
            wr_reg(RTSX_LDO_VCC_CFG0, RTSX_LDO_VCC_LMTVTH_MASK, RTSX_LDO_VCC_LMTVTH_2A);
            wr_reg(RTSX_OOBS_CONFIG, RTSX_OOBS_AUTOK_DIS | RTSX_OOBS_VAL_MASK, 0x89);
        }
    }

    /* card power on (3.3V), enable SD clock.
     * rts525a_card_power_on() -> rtsx_base_card_power_on(): the LDO3318 gate
     * (PWR_GATE_CTRL) has to be opened and the VCC tuned (LDO_VCC_CFG1), or
     * the slot stays unpowered and CMD0 never answers. The old single
     * "CARD_PWR_CTL = 0" only happened to select SD_VCC_POWER_ON in bits[1:0]
     * and left the gate at whatever reset left it. */
    if (_rtsx_pid == RTSX_PID_525A) {
        wr_reg(RTSX_LDO_VCC_CFG1, RTSX_LDO_VCC_TUNE_MASK, RTSX_LDO_VCC_3V3);
    }
    wr_reg(CARD_PWR_CTL, RTSX_SD_POWER_MASK, RTSX_SD_VCC_PARTIAL_POWER_ON);
    wr_reg(RTSX_PWR_GATE_CTRL, RTSX_LDO3318_PWR_MASK, 0x02);
    rtsx_delay_us(5000);
    wr_reg(CARD_PWR_CTL, RTSX_SD_POWER_MASK, RTSX_SD_VCC_POWER_ON);
    wr_reg(RTSX_PWR_GATE_CTRL, RTSX_LDO3318_PWR_MASK, 0x06);
    rtsx_delay_us(1000);
    wr_reg(SD_CFG1, SD_MODE_SELECT_MASK | SD_CLK_DIVIDE_MASK,
           SD_20_MODE | SD_CLK_DIVIDE_128);
    wr_reg(CARD_CLK_EN, SD_CLK_EN, SD_CLK_EN);
    rtsx_delay_us(1000);
    return 0;
}

/* Issue an SD command via the transfer engine; return response words. */
static int sd_cmd(uint32_t index, uint32_t arg, uint32_t rsp_type, uint32_t *resp) {
    uint8_t stat = 0;
    uint8_t r[5];
    int i;

    wr_reg(SD_CMD0, 0xFF, (uint8_t)(index | SD_CMD_START));
    wr_reg(SD_CMD1, 0xFF, (uint8_t)(arg >> 24));
    wr_reg(SD_CMD2, 0xFF, (uint8_t)(arg >> 16));
    wr_reg(SD_CMD3, 0xFF, (uint8_t)(arg >> 8));
    wr_reg(SD_CMD4, 0xFF, (uint8_t)arg);
    wr_reg(SD_CFG2, 0xFF, (uint8_t)rsp_type);
    wr_reg(CARD_DATA_SOURCE, 0x01, PINGPONG_BUFFER);
    wr_reg(SD_TRANSFER, 0xFF, SD_TM_CMD_RSP | SD_TRANSFER_START);

    for (i = 0; i < 100000; i++) {
        uint8_t st;
        if (rd_reg(SD_TRANSFER, &st) != 0) return -1;
        if (st & SD_TRANSFER_END) break;
        rtsx_delay_us(1);
    }
    if (i == 100000) return -1;

    if (rsp_type == SD_RSP_TYPE_R0) return 0;

    if (rsp_type == SD_RSP_TYPE_R2) {
        /* 128-bit response from ping-pong buffer */
        uint8_t b[17];
        for (i = 0; i < 16; i++)
            rd_reg(PPBUF_BASE2 + i, &b[i]);
        b[16] = 1;
        if (resp) {
            for (i = 0; i < 4; i++)
                resp[i] = ((uint32_t)b[1 + i * 4] << 24) |
                          ((uint32_t)b[2 + i * 4] << 16) |
                          ((uint32_t)b[3 + i * 4] << 8) | b[4 + i * 4];
        }
    } else {
        for (i = 0; i < 5; i++)
            rd_reg(SD_CMD0 + i, &r[i]);
        if ((r[0] & 0xC0) != 0) return -1;
        if (resp)
            resp[0] = ((uint32_t)r[1] << 24) | ((uint32_t)r[2] << 16) |
                      ((uint32_t)r[3] << 8) | r[4];
    }
    rd_reg(SD_STAT1, &stat);
    if ((rsp_type != SD_RSP_TYPE_R3) && (stat & SD_CRC7_ERR))
        return -1;
    return 0;
}

static int sd_init_card(void) {
    uint32_t resp[4];
    uint32_t csd[4];
    bool card_ready = false;

    if (sd_cmd(0, 0, SD_RSP_TYPE_R0, NULL) != 0) { klog("rtsx: CMD0 fail\n"); return -1; }
    if (sd_cmd(8, 0x1AA, SD_RSP_TYPE_R1, resp) == 0) {
        if ((resp[0] & 0xFFF) != 0x1AA) { klog("rtsx: CMD8 echo %x\n", resp[0]); return -1; }
    }
    for (uint32_t tries = 0; tries < 2000; tries++) {
        if (sd_cmd(55, 0, SD_RSP_TYPE_R1, resp) != 0) return -1;
        if (sd_cmd(41, 0x40FF8000u, SD_RSP_TYPE_R3, resp) != 0) return -1;
        if (resp[0] & (1u << 31)) { card_ready = true; break; }
        rtsx_delay_us(1000);
    }
    if (!card_ready) { klog("rtsx: ACMD41 timeout\n"); return -1; }
    _sdhc = (resp[0] >> 30) & 1u;

    if (sd_cmd(2, 0, SD_RSP_TYPE_R2, resp) != 0) return -1;
    if (sd_cmd(3, 0, SD_RSP_TYPE_R1, resp) != 0) return -1;
    _rca = resp[0] & 0xFFFF0000u;
    if (sd_cmd(9, _rca, SD_RSP_TYPE_R2, csd) != 0) return -1;
    /* R2 response words here are big-endian CSD[127:96]..[31:0] (resp[0]=MSB) */
    if ((csd[0] >> 30) == 1) {
        uint32_t c_size = ((csd[1] & 0x3F) << 16) | (csd[2] >> 16);
        _sectors = (uint64_t)(c_size + 1) * 1024u;
    } else {
        uint32_t c_size = ((csd[1] & 0x3FF) << 2) | (csd[2] >> 30);
        uint32_t mult = 1u << (((csd[2] >> 15) & 0x7) + 2);
        uint32_t read_bl = (csd[1] >> 16) & 0xF;
        _sectors = (uint64_t)(c_size + 1) * mult * (1u << read_bl) / 512u;
    }

    /* switch to operational clock */
    if (wr_reg(SD_CFG1, SD_CLK_DIVIDE_MASK, SD_CLK_DIVIDE_0) != 0) return -1;
    if (sd_cmd(7, _rca, SD_RSP_TYPE_R1, resp) != 0) return -1;
    if (sd_cmd(16, 512, SD_RSP_TYPE_R1, resp) != 0) return -1;
    return 0;
}

static int sd_dma_xfer(uint32_t sector, void *buf, uint32_t count, bool read) {
    uint8_t *p = (uint8_t *)buf;
    uint32_t cmd = read ? 17 : 24;
    uint32_t resp[4];

    while (count) {
        uint32_t arg = _sdhc ? sector : (sector << 9);
        if (!read) memcpy(_dma_buf, p, 512);

        if (sd_cmd(cmd, arg, SD_RSP_TYPE_R1, resp) != 0) return -1;

        if (wr_reg(IRQSTAT0, DMA_DONE_INT, DMA_DONE_INT) != 0) return -1;
        if (wr_reg(DMATC0 + 3, 0xFF, 0) != 0) return -1;
        if (wr_reg(DMATC0 + 2, 0xFF, 0) != 0) return -1;
        if (wr_reg(DMATC0 + 1, 0xFF, (uint8_t)(512 >> 8)) != 0) return -1;
        if (wr_reg(DMATC0, 0xFF, (uint8_t)512) != 0) return -1;
        if (wr_reg(DMACTL, 0x03 | 0x30,
               (read ? DMA_DIR_FROM_CARD : DMA_DIR_TO_CARD) | DMA_EN | DMA_512) != 0) return -1;
        if (wr_reg(CARD_DATA_SOURCE, 0x01, RING_BUFFER) != 0) return -1;
        /* Linux enables the data-phase CRC16 check here (SD_CHECK_CRC16 is
         * 0x00); SD_NO_CHECK_CRC16 would let a corrupted block through as a
         * successful read/write. */
        if (wr_reg(SD_CFG2, 0xFF, SD_NO_CALCULATE_CRC7 |
               SD_NO_WAIT_BUSY_END | SD_NO_CHECK_CRC7 | SD_RSP_LEN_0 |
               SD_NO_CHECK_WAIT_CRC_TO) != 0) return -1;
        if (wr_reg(SD_BYTE_CNT_L, 0xFF, (uint8_t)512) != 0) return -1;
        if (wr_reg(SD_BYTE_CNT_H, 0xFF, (uint8_t)(512 >> 8)) != 0) return -1;
        if (wr_reg(SD_BLOCK_CNT_L, 0xFF, 1) != 0) return -1;
        if (wr_reg(SD_BLOCK_CNT_H, 0xFF, 0) != 0) return -1;

        wr32(RTSX_HDBAR, (uint32_t)_dma_pa);
        wr32(RTSX_HDBCTLR, TRIG_DMA | SDMA_MODE);
        if (wr_reg(SD_TRANSFER, 0xFF, SD_TRANSFER_START |
               (read ? SD_TM_AUTO_READ_2 : SD_TM_AUTO_WRITE_3)) != 0) goto dma_fail;

        bool dma_done = false;
        for (uint32_t tries = 0; tries < 1000000; tries++) {
            uint8_t st = 0;
            if (rd_reg(IRQSTAT0, &st) != 0) goto dma_fail;
            if (st & DMA_DONE_INT) { dma_done = true; break; }
            rtsx_delay_us(1);
        }
        if (!dma_done) { klog("rtsx: dma timeout sec=%u\n", sector); goto dma_fail; }
        if (wr_reg(IRQSTAT0, DMA_DONE_INT, DMA_DONE_INT) != 0) goto dma_fail;
        wr32(RTSX_HDBCTLR, STOP_DMA);

        /* card-side completion: Linux waits for SD_TRANSFER_END, the DMA
         * engine's done bit alone does not mean the card finished shifting */
        bool transfer_done = false;
        for (uint32_t end_tries = 0; end_tries < 1000000; end_tries++) {
            uint8_t st2 = 0;
            if (rd_reg(SD_TRANSFER, &st2) != 0) goto dma_fail;
            if (st2 & SD_TRANSFER_END) { transfer_done = true; break; }
            rtsx_delay_us(1);
        }
        if (!transfer_done) {
            klog("rtsx: transfer end timeout sec=%u\n", sector);
            goto dma_fail;
        }
        {
            uint8_t stat1 = 0;
            if (rd_reg(SD_STAT1, &stat1) != 0) goto dma_fail;
            if (stat1 & SD_CRC16_ERR) {
                klog("rtsx: data crc16 error sec=%u stat=%02x\n", sector, stat1);
                goto dma_fail;
            }
        }

        if (read) memcpy(p, _dma_buf, 512);
        p += 512;
        sector += 1;
        count -= 1;
    }
    return 0;

dma_fail:
    wr32(RTSX_HDBCTLR, STOP_DMA);
    return -1;
}

static int32_t rtsx_read_sector(int32_t sector, void *buf) {
    return sd_dma_xfer((uint32_t)sector, buf, 1, true) == 0 ? 0 : -1;
}
static int32_t rtsx_read_sectors(int32_t sector, void *buf, uint32_t count) {
    return sd_dma_xfer((uint32_t)sector, buf, count, true) == 0 ? 0 : -1;
}
static int32_t rtsx_write_sector(int32_t sector, const void *buf) {
    return sd_dma_xfer((uint32_t)sector, (void *)buf, 1, false) == 0 ? 0 : -1;
}
static int32_t rtsx_write_sectors(int32_t sector, const void *buf, uint32_t count) {
    return sd_dma_xfer((uint32_t)sector, (void *)buf, count, false) == 0 ? 0 : -1;
}
static int32_t rtsx_flush(void) { return 0; }

static int32_t rtsx_controller_init(void) {
    uint64_t bar = 0;
    if (_present) return 0;
    if (rtsx_find(&bar) != 0 || bar == 0) {
        klog("rtsx: no RTS525A/5249 controller found\n");
        return -1;
    }
    if (syscall3(SYS_MEM_MAP_NOCACHE, RTSX_BAR_VA, bar, 0x1000) !=
            (ewokos_addr_t)RTSX_BAR_VA) {
        klog("rtsx: BAR map failed\n");
        return -1;
    }
    _regs = (volatile uint8_t *)(uintptr_t)RTSX_BAR_VA;
    _dma_buf = (uint8_t *)dma_alloc(512);
    if (_dma_buf == NULL) { klog("rtsx: dma alloc failed\n"); return -1; }
    _dma_pa = dma_phy_addr((ewokos_addr_t)_dma_buf);

    if (rtsx_init_hw() != 0) { klog("rtsx: hw init failed\n"); return -1; }
    if (sd_init_card() != 0) { klog("rtsx: card init failed\n"); return -1; }
    _present = true;
    klog("rtsx: ready, %llu sectors (%s)\n",
         (unsigned long long)_sectors, _sdhc ? "SDHC" : "SDSC");
    return 0;
}

int bsp_rtsx_init(void) {
    return sd_init_ex(rtsx_controller_init, rtsx_read_sector,
            rtsx_read_sectors, rtsx_write_sector, rtsx_write_sectors,
            rtsx_flush);
}

uint64_t bsp_rtsx_get_block_count(void) { return _sectors; }
uint32_t bsp_rtsx_get_block_size(void) { return 512; }