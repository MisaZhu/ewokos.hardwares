/* SPDX-License-Identifier: MIT */
/*
 * J604 SD card reader: Parade GL9755 on PCIe port02.
 *
 * SDHCI backend with dart-apcie2 SDMA (64 KiB aligned buffer, 8-sector
 * chunks) and PIO fallback when DMA is unavailable.  SMC gP19 powers the
 * reader; BAR0 and ECAM are mapped through the M4 PCIe ranges used by the
 * Wi-Fi/Bluetooth drivers.
 */
#include <bsp/bsp_sdhci.h>
#include <bsp/bsp_pci.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <ewoksys/sys.h>
#include <ewoksys/kernel_tic.h>
#include <sd/sd.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include "smc.h"
#include "dart.h"
#include "m4_plat.h"

#define ECAM_PHYS   0x1cb0000000ULL
#define ECAM_SIZE   0x01000000u
#define ECAM_VA     0x5b000000ULL
#define BAR_VA      0x5c000000ULL
/* J604 pcie0 memory window: PCI 0x80000000 -> CPU 0xb80000000. */
#define PCIE_CPU_OFFSET 0xb00000000ULL

#define GL9755_VENDOR 0x17a0u
#define GL9755_DEVICE 0x9755u

#define SMC_GPIO_SD_PWR_KEY 0x67503139u /* 'gP19' from function-sd_pwr_en */
#define SMC_GPIO_CMD_OUTPUT 0x01000000u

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
#define R_HOST_CONTROL2   0x3E
#define R_CAPABILITIES    0x40
#define R_CAPABILITIES_1  0x44
#define R_HOST_VERSION    0xFE

#define NINT_CMD_COMPLETE  (1u << 0)
#define NINT_XFER_COMPLETE (1u << 1)

#define CMD_RESP_NONE     0
#define CMD_RESP_136      (1u << 0)
#define CMD_RESP_48       (2u << 0)
#define CMD_CRC_CHK       (1u << 3)
#define CMD_IDX_CHK       (1u << 4)
#define CMD_DATA_PRESENT  (1u << 5)

#define SD_CMD_SWITCH_FUNC 6u
#define SD_CMD_VOLTAGE_SWITCH 11u
#define SD_CMD_SEND_TUNING_BLOCK 19u
#define SD_ACMD_SET_BUS_WIDTH 6u
#define SD_SWITCH_SET_HS   0x80fffff1u
#define SD_SWITCH_SET_SDR50 0x80fffff2u
#define SD_SWITCH_SET_SDR104 0x80fffff3u
#define SD_SWITCH_SET_SDR25 0x80fffff1u

#define HC_4BIT_BUS       (1u << 1)
#define HC_HIGH_SPEED     (1u << 2)
#define HC2_UHS_MASK      0x0007u
#define HC2_UHS_SDR12     0x0000u
#define HC2_UHS_SDR50     0x0002u
#define HC2_UHS_SDR104    0x0003u
#define HC2_VDD_180       0x0008u
#define HC2_EXEC_TUNING   0x0040u
#define HC2_TUNED_CLK     0x0080u

#define NINT_DATA_AVAIL   (1u << 5)
#define NINT_RETUNE       (1u << 12)

#define CAP_HIGH_SPEED    (1u << 21)
#define CAP_SDMA          (1u << 22)
#define TM_DMA_EN         (1u << 0)
#define SDHCI_DMA_SIZE    0x10000u
#define SDHCI_DMA_CHUNK_SECTORS 8u

#define CAP_VDD_180       (1u << 26)
#define CAP1_SDR50        (1u << 0)
#define CAP1_SDR104       (1u << 1)

#define TM_BLK_COUNT_EN   (1u << 1)
#define TM_AUTO_CMD12     (1u << 2)
#define TM_DIR_READ       (1u << 4)
#define TM_MULTI_BLOCK    (1u << 5)

#define PS_BUF_WR_READY   (1u << 10)
#define PS_BUF_RD_READY   (1u << 11)
#define PS_CARD_INSERTED  (1u << 16)
#define PS_WRITE_PROTECT  (1u << 19)
#define PS_DATA_0_LVL     (1u << 20)

static volatile uint8_t* _regs;
static uint64_t _sectors;
static uint32_t _rca;
static bool _ready;
static bool _sdhc;
static bool _sdr104;
static uint64_t _sdr104_retune_ms;
static uint32_t _sdr104_retune_fails;
static dart_dev_t* _dart;
static uint8_t* _dma_va;
static uint64_t _dma_phys;
static uint64_t _dma_iova;
static bool _dma_ok;
static bool _write_protect;

static uint32_t rd(uint32_t off) {
    return *(volatile uint32_t*)(_regs + off);
}
static void wr(uint32_t off, uint32_t val) {
    *(volatile uint32_t*)(_regs + off) = val;
}
static uint16_t rd16(uint32_t off) {
    return *(volatile uint16_t*)(_regs + off);
}
static void wr16(uint32_t off, uint16_t val) {
    *(volatile uint16_t*)(_regs + off) = val;
}
static uint8_t rd8(uint32_t off) {
    return *(volatile uint8_t*)(_regs + off);
}
static void wr8(uint32_t off, uint8_t val) {
    *(volatile uint8_t*)(_regs + off) = val;
}

static void sdhci_sleep_us(uint32_t us) {
    volatile uint32_t n = us * 100u;
    while (n--)
        __asm__ volatile("yield" ::: "memory");
}

static void clear_ints(void);

static void sdhci_abort_xfer(void) {
    wr8(R_SOFTWARE_RESET, 0x06u); /* RESET_CMD | RESET_DATA */
    for (int i = 0; i < 1000; i++) {
        if ((rd8(R_SOFTWARE_RESET) & 0x06u) == 0)
            break;
        sdhci_sleep_us(10);
    }
    clear_ints();
}

static void clear_ints(void) {
    wr(R_NORM_INT_STAT, rd(R_NORM_INT_STAT));
}

static int sdhci_wait_inhibit(void) {
    for (uint32_t i = 0; i < 200000; i++) {
        if ((rd(R_PRESENT_STATE) & 3u) == 0)
            return 0;
        sdhci_sleep_us(1);
    }
    return -1;
}

static int sdhci_cmd(uint32_t index, uint32_t arg, uint32_t flags, uint32_t* resp) {
    if (sdhci_wait_inhibit() != 0)
        return -1;

    clear_ints();
    wr(R_ARGUMENT, arg);
    wr16(R_COMMAND, (uint16_t)((index << 8) | flags));
    for (uint32_t i = 0; i < 200000; i++) {
        uint32_t ist = rd(R_NORM_INT_STAT);
        uint32_t er = ist >> 16;
        uint32_t st = ist;
        if (er) {
            sdhci_abort_xfer();
            return -1;
        }
        if (st & NINT_CMD_COMPLETE) {
            wr(R_NORM_INT_STAT, NINT_CMD_COMPLETE);
            if (resp) {
                resp[0] = rd(R_RESPONSE);
                resp[1] = rd(R_RESPONSE + 4);
                resp[2] = rd(R_RESPONSE + 8);
                resp[3] = rd(R_RESPONSE + 12);
            }
            return 0;
        }
        sdhci_sleep_us(1);
    }
    sdhci_abort_xfer();
    return -1;
}

static int sdhci_set_clock(uint32_t hz) {
    uint32_t cap = rd(R_CAPABILITIES);
    uint32_t base = ((cap >> 8) & 0xffu) * 1000000u;
    uint32_t div;
    if (base == 0)
        base = 50000000u;
    if (base <= hz) {
        div = 1;
    } else {
        for (div = 2; div < 2046; div += 2) {
            if (base / div <= hz)
                break;
        }
    }
    uint32_t field = div >> 1;
    if (field > 0x3ffu)
        field = 0x3ffu;

    uint16_t clk = rd16(R_CLOCK_CONTROL);
    clk &= ~(1u << 2);
    wr16(R_CLOCK_CONTROL, clk);
    clk &= ~1u;
    wr16(R_CLOCK_CONTROL, clk);
    clk &= (uint16_t)~0xffc0u;
    clk |= (uint16_t)(((field & 0xffu) << 8) | (((field >> 8) & 0x3u) << 6));
    wr16(R_CLOCK_CONTROL, clk);
    clk |= 1u;
    wr16(R_CLOCK_CONTROL, clk);
    bool stable = false;
    for (uint32_t i = 0; i < 200000; i++) {
        if (rd16(R_CLOCK_CONTROL) & (1u << 1)) {
            stable = true;
            break;
        }
        sdhci_sleep_us(1);
    }
    if (!stable)
        return -1;
    clk |= 1u << 2;
    wr16(R_CLOCK_CONTROL, clk);
    sdhci_sleep_us(100);
    return 0;
}

/* CMD6 switch-function carries a 64-byte status block over PIO. */
static int sdhci_switch_func(uint32_t arg, uint8_t status[64]) {
    if (!status || sdhci_wait_inhibit() != 0)
        return -1;
    clear_ints();
    wr(R_SDMA_ADDR, 0);
    wr16(R_BLOCK_SIZE, (7u << 12) | 64u);
    wr16(R_BLOCK_COUNT, 1);
    wr(R_ARGUMENT, arg);
    wr16(R_TRANSFER_MODE, TM_BLK_COUNT_EN | TM_DIR_READ);
    wr16(R_COMMAND, (uint16_t)((SD_CMD_SWITCH_FUNC << 8) | CMD_RESP_48 |
                CMD_CRC_CHK | CMD_IDX_CHK | CMD_DATA_PRESENT));
    bool ready = false;
    for (uint32_t i = 0; i < 200000; i++) {
        if (rd(R_NORM_INT_STAT) & 0xffff0000u) {
            sdhci_abort_xfer();
            return -1;
        }
        if (rd(R_PRESENT_STATE) & PS_BUF_RD_READY) {
            ready = true;
            break;
        }
        sdhci_sleep_us(1);
    }
    if (!ready) {
        sdhci_abort_xfer();
        return -1;
    }
    for (uint32_t i = 0; i < 16; i++) {
        uint32_t w = rd(R_BUFFER_PORT);
        memcpy(status + i * 4u, &w, 4);
    }
    bool done = false;
    for (uint32_t i = 0; i < 200000; i++) {
        if (rd(R_NORM_INT_STAT) & 0xffff0000u) {
            sdhci_abort_xfer();
            return -1;
        }
        if (rd(R_NORM_INT_STAT) & NINT_XFER_COMPLETE) {
            done = true;
            break;
        }
        sdhci_sleep_us(1);
    }
    if (!done) {
        sdhci_abort_xfer();
        return -1;
    }
    clear_ints();
    return 0;
}

static int sdhci_switch_1v8(void) {
    uint32_t resp[4];
    if (!(rd(R_CAPABILITIES) & CAP_VDD_180) ||
            !(rd(R_CAPABILITIES_1) & CAP1_SDR50))
        return -1;
    if (sdhci_cmd(SD_CMD_VOLTAGE_SWITCH, 0,
                CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0)
        return -1;
    /* SDHCI 3.0 1.8V switch: gate off SD clock while card holds DAT0 low. */
    uint16_t clk = rd16(R_CLOCK_CONTROL);
    wr16(R_CLOCK_CONTROL, (uint16_t)(clk & ~(1u << 2)));
    sdhci_sleep_us(1000);
    if (rd(R_PRESENT_STATE) & PS_DATA_0_LVL) {
        wr16(R_CLOCK_CONTROL, clk);
        return -1;
    }
    uint16_t hc2 = rd16(R_HOST_CONTROL2);
    hc2 |= HC2_VDD_180;
    wr16(R_HOST_CONTROL2, hc2);
    sdhci_sleep_us(5000);
    if (!(rd16(R_HOST_CONTROL2) & HC2_VDD_180)) {
        wr16(R_CLOCK_CONTROL, clk);
        return -1;
    }
    wr16(R_CLOCK_CONTROL, (uint16_t)(clk | (1u << 2)));
    sdhci_sleep_us(1000);
    if (!(rd(R_PRESENT_STATE) & PS_DATA_0_LVL))
        return -1;
    return 0;
}

static int sdhci_tune_sdr104(void) {
    uint16_t hc2 = rd16(R_HOST_CONTROL2);
    hc2 |= HC2_EXEC_TUNING;
    wr16(R_HOST_CONTROL2, hc2);
    wr16(R_BLOCK_SIZE, (7u << 12) | 64u);
    wr16(R_BLOCK_COUNT, 1);
    for (int pass = 0; pass < 40; pass++) {
        clear_ints();
        wr(R_ARGUMENT, 0);
        wr16(R_TRANSFER_MODE, TM_DIR_READ);
        wr16(R_COMMAND, (uint16_t)((SD_CMD_SEND_TUNING_BLOCK << 8) |
                    CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK |
                    CMD_DATA_PRESENT));
        bool seen = false;
        for (uint32_t i = 0; i < 200000; i++) {
            if (rd(R_NORM_INT_STAT) & 0xffff0000u) {
                sdhci_abort_xfer();
                goto fail;
            }
            if (rd(R_NORM_INT_STAT) & NINT_DATA_AVAIL) {
                seen = true;
                break;
            }
            sdhci_sleep_us(1);
        }
        if (!seen) {
            sdhci_abort_xfer();
            goto fail;
        }
        wr(R_NORM_INT_STAT, NINT_DATA_AVAIL);
        hc2 = rd16(R_HOST_CONTROL2);
        if (!(hc2 & HC2_EXEC_TUNING)) {
            clear_ints();
            wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
            if (hc2 & HC2_TUNED_CLK)
                return 0;
            break;
        }
    }
fail:
    hc2 = rd16(R_HOST_CONTROL2);
    hc2 &= (uint16_t)~(HC2_EXEC_TUNING | HC2_TUNED_CLK);
    wr16(R_HOST_CONTROL2, hc2);
    wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
    clear_ints();
    return -1;
}

static int sdhci_init_card_mode(int allow_uhs, int allow_sdr104);

static int sdhci_init_card(void) {
    uint32_t cap = rd(R_CAPABILITIES);
    uint32_t cap1 = rd(R_CAPABILITIES_1);
    int allow_uhs = (cap & CAP_VDD_180) && (cap1 & CAP1_SDR50);
    int allow_sdr104 = allow_uhs && (cap1 & CAP1_SDR104);
    int ret = sdhci_init_card_mode(allow_uhs, allow_sdr104);
    if (ret == -3) {
        klog("sdhci: SDR104 tuning failed, power-cycling for SDR50\n");
        wr8(R_POWER_CONTROL, 0);
        sdhci_sleep_us(10000);
        ret = sdhci_init_card_mode(allow_uhs, 0);
    }
    if (ret != -2)
        return ret;
    klog("sdhci: 1.8V switch failed, power-cycling card in 3.3V mode\n");
    wr8(R_POWER_CONTROL, 0);
    sdhci_sleep_us(10000);
    return sdhci_init_card_mode(0, 0);
}

static int sdhci_init_card_mode(int allow_uhs, int allow_sdr104) {
    uint32_t resp[4];
    uint32_t tries;
    uint32_t csd[4];

    _sdr104 = false;
    wr8(R_SOFTWARE_RESET, 1u);
    {
        bool reset_ok = false;
        for (uint32_t i = 0; i < 100000; i++) {
            if ((rd8(R_SOFTWARE_RESET) & 1u) == 0) {
                reset_ok = true;
                break;
            }
            sdhci_sleep_us(10);
        }
        if (!reset_ok) {
            klog("sdhci: reset timeout\n");
            return -1;
        }
    }

    wr(R_NORM_INT_STAT_EN, 0xffffffffu);
    wr(R_NORM_INT_SIG_EN, 0);
    wr8(R_TIMEOUT_CTRL, 0x0e);

    /* 3.3 V bus power; clear any 1.8V/UHS selection from an earlier attempt */
    {
        uint16_t hc2 = rd16(R_HOST_CONTROL2);
        hc2 &= (uint16_t)~(HC2_VDD_180 | HC2_UHS_MASK |
                HC2_EXEC_TUNING | HC2_TUNED_CLK);
        wr16(R_HOST_CONTROL2, hc2);
    }
    wr8(R_POWER_CONTROL, 0x0e | 0x01);
    sdhci_sleep_us(5000);
    sdhci_set_clock(400000);

    if (sdhci_cmd(0, 0, CMD_RESP_NONE, NULL) != 0) {
        klog("sdhci: CMD0 fail\n");
        return -1;
    }
    if (sdhci_cmd(8, 0x1aa, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) == 0) {
        if ((resp[0] & 0xfffu) != 0x1aau) {
            klog("sdhci: CMD8 echo %x\n", resp[0]);
            return -1;
        }
    }

    int uhs18 = 0;
    bool ready = false;
    for (tries = 0; tries < 2000; tries++) {
        if (sdhci_cmd(55, 0, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0) {
            klog("sdhci: CMD55 fail\n");
            return -1;
        }
        if (sdhci_cmd(41, allow_uhs ? 0x41ff8000u : 0x40ff8000u,
                    CMD_RESP_48, resp) != 0) {
            klog("sdhci: ACMD41 fail\n");
            return -1;
        }
        if (resp[0] & (1u << 31)) {
            ready = true;
            break;
        }
        sdhci_sleep_us(1000);
    }
    if (!ready) {
        klog("sdhci: ACMD41 busy timeout\n");
        return -1;
    }
    if (allow_uhs && (resp[0] & (1u << 24))) {
        if (sdhci_switch_1v8() == 0) {
            uhs18 = 1;
        } else {
            return -2;
        }
    }
    _sdhc = (resp[0] >> 30) & 1u;

    if (sdhci_cmd(2, 0, CMD_RESP_136 | CMD_CRC_CHK, resp) != 0)
        return -1;
    if (sdhci_cmd(3, 0, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0)
        return -1;
    _rca = resp[0] & 0xffff0000u;

    if (sdhci_cmd(9, _rca, CMD_RESP_136 | CMD_CRC_CHK, csd) != 0)
        return -1;
    {
        uint32_t w[4];
        w[3] = (csd[3] << 8) | (csd[2] >> 24);
        w[2] = (csd[2] << 8) | (csd[1] >> 24);
        w[1] = (csd[1] << 8) | (csd[0] >> 24);
        w[0] = (csd[0] << 8);
        if ((w[3] >> 30) == 1) {
            uint32_t c_size = ((w[2] & 0x3fu) << 16) | (w[1] >> 16);
            _sectors = (uint64_t)(c_size + 1u) * 1024u;
        } else {
            uint32_t c_size = ((w[2] & 0x3ffu) << 2) | (w[1] >> 30);
            uint32_t mult = 1u << (((w[1] >> 15) & 0x7u) + 2);
            uint32_t read_bl = (w[2] >> 16) & 0xfu;
            _sectors = (uint64_t)(c_size + 1u) * mult * (1u << read_bl) / 512u;
        }
    }

    sdhci_set_clock(25000000);
    if (sdhci_cmd(7, _rca, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0)
        return -1;
    if (!_sdhc && sdhci_cmd(16, 512, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) != 0)
        return -1;

    int hs = 0;
    int sdr50 = 0;
    int sdr104 = 0;
    int sdr104_candidate = 0;
    if (uhs18) {
        uint8_t status[64];
        if (allow_sdr104 &&
                sdhci_switch_func(SD_SWITCH_SET_SDR104, status) == 0 &&
                (status[16] & 0x0fu) == 3u) {
            uint16_t hc2 = rd16(R_HOST_CONTROL2);
            hc2 = (uint16_t)((hc2 & ~HC2_UHS_MASK) | HC2_UHS_SDR104);
            wr16(R_HOST_CONTROL2, hc2);
            sdr104_candidate = 1;
        } else if (sdhci_switch_func(SD_SWITCH_SET_SDR50, status) == 0 &&
                (status[16] & 0x0fu) == 2u) {
            uint16_t hc2 = rd16(R_HOST_CONTROL2);
            hc2 = (uint16_t)((hc2 & ~HC2_UHS_MASK) | HC2_UHS_SDR50);
            wr16(R_HOST_CONTROL2, hc2);
            sdr50 = 1;
        } else {
            uint16_t hc2 = rd16(R_HOST_CONTROL2);
            hc2 = (uint16_t)((hc2 & ~HC2_UHS_MASK) | HC2_UHS_SDR12);
            wr16(R_HOST_CONTROL2, hc2);
        }
    } else if (rd(R_CAPABILITIES) & CAP_HIGH_SPEED) {
        uint8_t status[64];
        if (sdhci_switch_func(SD_SWITCH_SET_HS, status) == 0 &&
                (status[16] & 0x0fu) == 1u)
            hs = 1;
    }
    int wide4 = 0;
    int hispd = hs || sdr104_candidate || sdr50;
    if (sdhci_cmd(55, _rca, CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) == 0 &&
            sdhci_cmd(SD_ACMD_SET_BUS_WIDTH, 2,
                CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK, resp) == 0) {
        uint8_t hc = rd8(R_HOST_CONTROL);
        if (hispd)
            hc |= HC_HIGH_SPEED;
        else
            hc &= (uint8_t)~HC_HIGH_SPEED;
        hc |= HC_4BIT_BUS;
        wr8(R_HOST_CONTROL, hc);
        wide4 = 1;
    } else if (hispd || hs) {
        uint8_t hc = rd8(R_HOST_CONTROL);
        if (hispd)
            hc |= HC_HIGH_SPEED;
        else
            hc &= (uint8_t)~HC_HIGH_SPEED;
        wr8(R_HOST_CONTROL, hc);
    }
    if (sdr104_candidate) {
        sdhci_set_clock(200000000);
        if (sdhci_tune_sdr104() != 0) {
            klog("sdhci: SDR104 tuning failed\n");
            return -3;
        }
        sdr104 = 1;
        _sdr104 = true;
        _sdr104_retune_ms = kernel_tic_ms(0);
        _sdr104_retune_fails = 0;
    } else if (sdr50)
        sdhci_set_clock(100000000);
    else if (uhs18)
        sdhci_set_clock(25000000);
    else if (hs)
        sdhci_set_clock(50000000);
    wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
    klog("sdhci: card %d-bit %s\n", wide4 ? 4 : 1,
            sdr104 ? "UHS SDR104 1.8V" :
            (sdr50 ? "UHS SDR50 1.8V" :
             (uhs18 ? "UHS SDR12 1.8V" :
              (hs ? "high-speed 50 MHz" : "default 25 MHz"))));
    return 0;
}

static void sdhci_dma_setup(void) {
    if (_dma_ok || !(rd(R_CAPABILITIES) & CAP_SDMA))
        return;
    _dart = dart_init_adt("/arm-io/dart-apcie2", 0, 1, true);
    if (_dart == NULL) {
        klog("sdhci: dart-apcie2 init failed, using PIO\n");
        return;
    }
    if (dart_dva_base(_dart) != 0) {
        klog("sdhci: dart-apcie2 locked (dva=0x%lx), using PIO\n",
                (unsigned long)dart_dva_base(_dart));
        return;
    }
    u64 phys = 0;
    uint8_t* raw = (uint8_t*)m4_dma_alloc(SDHCI_DMA_SIZE + 0x4000u, &phys);
    if (raw == NULL) {
        klog("sdhci: DMA buffer alloc failed, using PIO\n");
        return;
    }
    u64 off = (0x4000ULL - (phys & 0x3fffULL)) & 0x3fffULL;
    _dma_va = raw + off;
    _dma_phys = phys + off;
    _dma_iova = dart_find_iova(_dart, 0x10000000ULL, SDHCI_DMA_SIZE);
    if (_dma_iova == (u64)-1 ||
            _dma_iova > 0xffffffffULL - SDHCI_DMA_SIZE ||
            dart_map(_dart, (uintptr_t)_dma_iova,
                (void*)(uintptr_t)_dma_phys, SDHCI_DMA_SIZE) != 0) {
        klog("sdhci: dart-apcie2 map failed, using PIO\n");
        m4_dma_free(raw);
        _dma_va = NULL;
        _dma_phys = 0;
        return;
    }
    _dma_ok = true;
    klog("sdhci: SDMA buffer phys=0x%lx iova=0x%lx size=%u\n",
            (unsigned long)_dma_phys, (unsigned long)_dma_iova,
            SDHCI_DMA_SIZE);
}

static int sdhci_dma_chunk(uint32_t sector, void* buf, uint32_t blocks,
        bool read) {
    if (!_dma_ok || !buf || blocks == 0 ||
            blocks > SDHCI_DMA_CHUNK_SECTORS)
        return -1;
    uint32_t bytes = blocks * 512u;
    uint8_t* p = (uint8_t*)buf;
    if (read) {
        sys_cache_op(_dma_va, bytes, SYS_CACHE_OP_CLEAN_INVAL);
    } else {
        memcpy(_dma_va, p, bytes);
        sys_cache_op(_dma_va, bytes, SYS_CACHE_OP_CLEAN);
    }
    if (sdhci_wait_inhibit() != 0) {
        sdhci_abort_xfer();
        return -1;
    }
    clear_ints();
    uint8_t hc = rd8(R_HOST_CONTROL);
    wr8(R_HOST_CONTROL, (uint8_t)(hc & ~0x18u));
    wr(R_SDMA_ADDR, (uint32_t)_dma_iova);
    wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
    wr16(R_BLOCK_COUNT, (uint16_t)blocks);
    wr(R_ARGUMENT, _sdhc ? sector : (sector << 9));
    uint32_t command = read ? (blocks == 1u ? 17u : 18u) :
            (blocks == 1u ? 24u : 25u);
    uint32_t tmode = TM_BLK_COUNT_EN | TM_DMA_EN |
            (read ? TM_DIR_READ : 0);
    if (blocks > 1u)
        tmode |= TM_MULTI_BLOCK | TM_AUTO_CMD12;
    wr16(R_TRANSFER_MODE, tmode);
    wr16(R_COMMAND, (uint16_t)((command << 8) |
                CMD_RESP_48 | CMD_CRC_CHK | CMD_IDX_CHK |
                CMD_DATA_PRESENT));
    bool done = false;
    for (uint32_t i = 0; i < 2000000; i++) {
        if (rd(R_NORM_INT_STAT) & 0xffff0000u) {
            sdhci_abort_xfer();
            return -1;
        }
        if (rd(R_NORM_INT_STAT) & NINT_XFER_COMPLETE) {
            wr(R_NORM_INT_STAT, NINT_XFER_COMPLETE);
            done = true;
            break;
        }
        sdhci_sleep_us(1);
    }
    if (!done) {
        sdhci_abort_xfer();
        return -1;
    }
    if (read) {
        sys_cache_op(_dma_va, bytes, SYS_CACHE_OP_INVAL);
        memcpy(p, _dma_va, bytes);
    }
    return 0;
}

static int sdhci_xfer(uint32_t sector, void* buf, uint32_t count, bool read) {
    uint8_t* p = (uint8_t*)buf;
    if (_sdr104) {
        uint64_t now = kernel_tic_ms(0);
        bool due = now - _sdr104_retune_ms >= 1000ULL ||
                (rd(R_NORM_INT_STAT) & NINT_RETUNE) != 0;
        if (due) {
            if (rd(R_NORM_INT_STAT) & NINT_RETUNE)
                wr(R_NORM_INT_STAT, NINT_RETUNE);
            _sdr104_retune_ms = now;
            if (sdhci_tune_sdr104() == 0) {
                _sdr104_retune_fails = 0;
            } else if (++_sdr104_retune_fails >= 3) {
                klog("sdhci: disabling SDR104 periodic retune after failures\n");
                _sdr104 = false;
            }
        }
    }
    if (!read && _write_protect) {
        klog("sdhci: write blocked by card write-protect switch\n");
        return -1;
    }
    while (count) {
        if (_dma_ok) {
            uint32_t n = count > SDHCI_DMA_CHUNK_SECTORS ?
                    SDHCI_DMA_CHUNK_SECTORS : count;
            if (sdhci_dma_chunk(sector, p, n, read) == 0) {
                sector += n;
                p += (size_t)n * 512u;
                count -= n;
                continue;
            }
            klog("sdhci: SDMA failed, falling back to PIO\n");
            _dma_ok = false;
        }
        if (sdhci_wait_inhibit() != 0) {
            sdhci_abort_xfer();
            klog("sdhci: PIO inhibit timeout sec=%u read=%d\n", sector, read);
            return -1;
        }
        uint32_t command = read ? 17u : 24u;
        clear_ints();
        wr(R_SDMA_ADDR, 0);
        wr16(R_BLOCK_SIZE, (7u << 12) | 512u);
        wr16(R_BLOCK_COUNT, 1);
        wr(R_ARGUMENT, _sdhc ? sector : (sector << 9));
        wr16(R_TRANSFER_MODE, TM_BLK_COUNT_EN | (read ? TM_DIR_READ : 0));
        wr16(R_COMMAND, (uint16_t)((command << 8) | CMD_RESP_48 |
                    CMD_CRC_CHK | CMD_IDX_CHK | CMD_DATA_PRESENT));

        uint32_t ready = read ? PS_BUF_RD_READY : PS_BUF_WR_READY;
        bool buf_ok = false;
        for (uint32_t i = 0; i < 200000; i++) {
            if (rd(R_NORM_INT_STAT) & 0xffff0000u) {
                sdhci_abort_xfer();
                return -1;
            }
            if (rd(R_PRESENT_STATE) & ready) {
                buf_ok = true;
                break;
            }
            sdhci_sleep_us(1);
        }
        if (!buf_ok) {
            sdhci_abort_xfer();
            klog("sdhci: PIO buffer timeout sec=%u read=%d\n", sector, read);
            return -1;
        }

        if (read) {
            for (uint32_t i = 0; i < 128; i++) {
                uint32_t w = rd(R_BUFFER_PORT);
                memcpy(p + i * 4u, &w, 4);
            }
        } else {
            for (uint32_t i = 0; i < 128; i++) {
                uint32_t w;
                memcpy(&w, p + i * 4u, 4);
                wr(R_BUFFER_PORT, w);
            }
        }

        bool xfer_ok = false;
        for (uint32_t i = 0; i < 200000; i++) {
            uint32_t ist = rd(R_NORM_INT_STAT);
            uint32_t er = ist >> 16;
            uint32_t st = ist;
            if (er) {
                sdhci_abort_xfer();
                return -1;
            }
            if (st & NINT_XFER_COMPLETE) {
                wr(R_NORM_INT_STAT, NINT_XFER_COMPLETE);
                xfer_ok = true;
                break;
            }
            sdhci_sleep_us(1);
        }
        if (!xfer_ok) {
            sdhci_abort_xfer();
            return -1;
        }
        p += 512;
        sector++;
        count--;
    }
    return 0;
}

static int32_t sdhci_read_sector(int32_t sector, void* buf) {
    return sdhci_xfer((uint32_t)sector, buf, 1, true) == 0 ? 0 : -1;
}
static int32_t sdhci_read_sectors(int32_t sector, void* buf, uint32_t count) {
    return sdhci_xfer((uint32_t)sector, buf, count, true) == 0 ? 0 : -1;
}
static int32_t sdhci_write_sector(int32_t sector, const void* buf) {
    return sdhci_xfer((uint32_t)sector, (void*)buf, 1, false) == 0 ? 0 : -1;
}
static int32_t sdhci_write_sectors(int32_t sector, const void* buf, uint32_t count) {
    return sdhci_xfer((uint32_t)sector, (void*)buf, count, false) == 0 ? 0 : -1;
}
static int32_t sdhci_flush(void) {
    return 0;
}

static void sdhci_power_set(bool on) {
    smc_dev_t* smc = smc_init();
    if (smc == NULL) {
        klog("sdhci: SMC init failed for gP19 power\n");
        return;
    }
    int r = smc_write_u32(smc, SMC_GPIO_SD_PWR_KEY,
            SMC_GPIO_CMD_OUTPUT | (on ? 1u : 0u));
    smc_release(smc);
    klog("sdhci: gP19 sd_pwr_en=%d rc=%d\n", on ? 1 : 0, r);
    if (on)
        sdhci_sleep_us(100000);
    else
        sdhci_sleep_us(10000);
}

static int sdhci_card_present(void) {
    int stable = 0;
    for (int i = 0; i < 100; i++) {
        if (rd(R_PRESENT_STATE) & PS_CARD_INSERTED) {
            if (++stable >= 10)
                return 1;
        } else {
            stable = 0;
        }
        sdhci_sleep_us(1000);
    }
    return 0;
}

static int sdhci_write_protect(void) {
    /* SDHCI PRESENT_STATE bit 19 is active-low (1 = writable, 0 = read-only). */
    int ro = 0;
    for (int i = 0; i < 10; i++) {
        if ((rd(R_PRESENT_STATE) & PS_WRITE_PROTECT) == 0)
            ro++;
        sdhci_sleep_us(1000);
    }
    return ro >= 8 ? 1 : 0;
}

static int32_t sdhci_controller_init(void) {
    if (_ready)
        return 0;

    sdhci_power_set(true);

    static bsp_pci_t pci;
    memset(&pci, 0, sizeof(pci));
    if (bsp_pci_map_ecam(&pci, ECAM_PHYS, ECAM_VA, ECAM_SIZE) != 0) {
        klog("sdhci: ECAM map failed\n");
        sdhci_power_set(false);
        return -1;
    }
    bsp_pci_loc_t loc;
    int found = -1;
    for (int i = 0; i < 20; i++) {
        found = bsp_pci_find_tree(&pci, GL9755_VENDOR, GL9755_DEVICE, &loc);
        if (found == 0)
            break;
        sdhci_sleep_us(10000);
    }
    if (found != 0) {
        klog("sdhci: GL9755 not found\n");
        sdhci_power_set(false);
        return -1;
    }
    if (bsp_pci_enable(&pci, loc, 1) != 0) {
        klog("sdhci: GL9755 PCI enable failed\n");
        sdhci_power_set(false);
        return -1;
    }
    uint64_t bar = 0;
    if (bsp_pci_bar_addr(&pci, loc, 0, &bar) != 0 || bar == 0) {
        /* iBoot may leave the SD reader BAR unassigned; put it in the free
         * slot inside the shared pcie0 32-bit window (WiFi/BT BARs occupy
         * 0x80000000..0x8201ffff). */
        uint32_t cmd = bsp_pci_read32(&pci, loc.bus, loc.dev, loc.fn, 0x04);
        bsp_pci_write32(&pci, loc.bus, loc.dev, loc.fn, 0x04, cmd & ~2u);
        bsp_pci_write32(&pci, loc.bus, loc.dev, loc.fn, 0x10, 0x82020000u);
        bsp_pci_write32(&pci, loc.bus, loc.dev, loc.fn, 0x14, 0u);
        __asm__ volatile("dsb sy" ::: "memory");
        if (bsp_pci_enable(&pci, loc, 1) != 0 ||
                bsp_pci_bar_addr(&pci, loc, 0, &bar) != 0 || bar == 0) {
            klog("sdhci: GL9755 BAR0 invalid\n");
            sdhci_power_set(false);
            return -1;
        }
    }
    uint64_t cpu_bar = (bar < 0x100000000ULL) ? bar + PCIE_CPU_OFFSET : bar;
    if (syscall3(SYS_MEM_MAP_NOCACHE, BAR_VA, cpu_bar, 0x1000u) != BAR_VA) {
        klog("sdhci: BAR map failed (bar=%lx cpu=%lx)\n",
                (unsigned long)bar, (unsigned long)cpu_bar);
        sdhci_power_set(false);
        return -1;
    }
    _regs = (volatile uint8_t*)(uintptr_t)BAR_VA;
    int present = sdhci_card_present();
    _write_protect = sdhci_write_protect() != 0;
    klog("sdhci: card_detect=%d write_protect=%d\n",
            present, _write_protect ? 1 : 0);
    if (!present) {
        klog("sdhci: no card inserted\n");
        sdhci_power_set(false);
        return -1;
    }
    sdhci_dma_setup();

    if (sdhci_init_card() != 0) {
        klog("sdhci: card init failed, power-cycle retry\n");
        wr8(R_POWER_CONTROL, 0);
        sdhci_sleep_us(20000);
        if (sdhci_init_card() != 0) {
            klog("sdhci: card init failed after retry\n");
            sdhci_power_set(false);
            return -1;
        }
    }
    _ready = true;
    klog("sdhci: GL9755 ready, %llu sectors\n",
            (unsigned long long)_sectors);
    return 0;
}

int bsp_sdhci_init(void) {
    return sd_init_ex(sdhci_controller_init, sdhci_read_sector,
            sdhci_read_sectors, sdhci_write_sector, sdhci_write_sectors,
            sdhci_flush);
}

uint64_t bsp_sdhci_get_block_count(void) {
    return _sectors;
}

uint32_t bsp_sdhci_get_block_size(void) {
    return 512;
}
