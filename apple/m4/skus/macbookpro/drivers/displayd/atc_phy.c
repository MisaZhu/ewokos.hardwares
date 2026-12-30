/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal Apple T8132 ATC3 PHY DisplayPort bring-up for the M4 user-space
 * display driver. Ported from the Linux phy-apple-atc T8130 DP path.
 */
#include "atc_phy.h"
#include <string.h>
#include "adt.h"
#include "m4_plat.h"
#include "utils.h"
#include "atc_tunables_data.h"
#include "atc_j604_cio_data.h"
#include <bsp/bsp_usbpd.h>

#define AUSPLL_APB_CMD_OVERRIDE         0x2000
#define AUSPLL_APB_CMD_OVERRIDE_REQ     BIT(0)
#define AUSPLL_APB_CMD_OVERRIDE_ACK     BIT(1)
#define AUSPLL_APB_CMD_OVERRIDE_UNK28   BIT(28)
#define AUSPLL_APB_CMD_OVERRIDE_CMD     GENMASK(27, 3)

#define AUSPLL_FREQ_DESC_A              0x2080
#define AUSPLL_FD_FREQ_COUNT_TARGET     GENMASK(9, 0)
#define AUSPLL_FD_KI_MAN                GENMASK(17, 14)
#define AUSPLL_FD_KI_EXP                GENMASK(21, 18)
#define AUSPLL_FD_KP_MAN                GENMASK(25, 22)
#define AUSPLL_FD_KP_EXP                GENMASK(29, 26)

#define AUSPLL_FREQ_DESC_B              0x2084
#define AUSPLL_FD_FBDIVN_FRAC_DEN       GENMASK(13, 0)
#define AUSPLL_FD_FBDIVN_FRAC_NUM       GENMASK(27, 14)

#define AUSPLL_FREQ_DESC_C              0x2088
#define AUSPLL_FD_PCLK_DIV_SEL          GENMASK(13, 9)
#define AUSPLL_FD_LFSDM_DIV             GENMASK(15, 14)
#define AUSPLL_FD_LFCLK_CTRL            GENMASK(19, 16)
#define AUSPLL_FD_VCLK_OP_DIVN          GENMASK(21, 20)
#define AUSPLL_FD_VCLK_PRE_DIVN         BIT(22)

#define AUSPLL_CLKOUT_MASTER            0x2200
#define AUSPLL_CLKOUT_DIV               0x2208
#define AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI GENMASK(20, 16)

#define ACIOPHY_CFG0                    0x08
#define ACIOPHY_LANE_MODE_T8122         0x60
#define ACIOPHY_LANE_MODE_RX0           GENMASK(2, 0)
#define ACIOPHY_LANE_MODE_TX0           GENMASK(5, 3)
#define ACIOPHY_LANE_MODE_RX1           GENMASK(8, 6)
#define ACIOPHY_LANE_MODE_TX1           GENMASK(11, 9)
#define ACIOPHY_LANE_MODE_DP            2
#define ACIOPHY_CROSSBAR_T8122          0x64
#define ACIOPHY_CROSSBAR_PROTOCOL       GENMASK(4, 0)
#define ACIOPHY_CROSSBAR_PROTOCOL_DP    0x14
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA  GENMASK(16, 5)
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100 0x100
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008 0x008
#define ACIOPHY_CROSSBAR_DP_BOTH_PMA    BIT(17)

#define ATCPHY_POWER_CTRL               0x20000
#define ATCPHY_POWER_STAT               0x20004
#define ATCPHY_POWER_SLEEP_SMALL        BIT(0)
#define ATCPHY_POWER_SLEEP_BIG          BIT(1)
#define ATCPHY_POWER_CLAMP_EN           BIT(2)
#define ATCPHY_POWER_APB_RESET_N        BIT(3)
#define ATCPHY_POWER_PHY_RESET_N        BIT(4)
#define ATCPHY_MISC                     0x20008
#define ATCPHY_MISC_RESET_N             BIT(0)
#define ATCPHY_MISC_LANE_SWAP           BIT(2)
#define ATCPHY_MISC_T8130_UNK3          BIT(3)

#define DP_PMA_BYTECLK_RESET            BIT(0)
#define DP_MAC_DIV20_CLK_SEL            BIT(1)
#define DPTXPHY_PMA_LANE_RESET_N        BIT(2)
#define DPTXPHY_PMA_LANE_RESET_N_OV     BIT(3)
#define DPTX_PCLK1_SELECT               GENMASK(6, 4)
#define DPTX_PCLK2_SELECT               GENMASK(9, 7)
#define DPRX_PCLK_SELECT                GENMASK(12, 10)
#define DPTX_PCLK1_ENABLE               BIT(13)
#define DPTX_PCLK2_ENABLE               BIT(14)
#define DPRX_PCLK_ENABLE                BIT(15)
#define ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0 0x7000

#define LN0_AUSPMA_RX_TOP               0x9000
#define LN0_AUSPMA_TX_TOP               0xC000
#define LN1_AUSPMA_RX_TOP               0x10000
#define LN1_AUSPMA_TX_TOP               0x13000

#define T8130_AUX_CTRL                  0x16000
#define T8130_AUX_PWRDN                 BIT(0)
#define T8130_AUX_SHIM                  0x16400
#define T8130_AUX_SMALL_OV              BIT(0)
#define T8130_AUX_SMALL                 BIT(1)
#define T8130_AUX_BIG_OV                BIT(2)
#define T8130_AUX_BIG                   BIT(3)
#define T8130_AUX_CLAMP_OV              BIT(8)
#define T8130_AUX_CLAMP                 BIT(9)

#define T8130_DP_PLL_LOCK               0x7034
#define T8130_DP_BGR                    0x2218
#define T8130_DP_CLK_POWER              0x0200
#define T8130_DP_TX_RAILS               0x010c
#define T8130_DP_RX_CLOCK               0x000c

#define USB2PHY_USBCTL                  0x00
#define ACIOPHY_CFG0_COMMON_BIG         BIT(0)
#define ACIOPHY_CFG0_COMMON_BIG_OV      BIT(1)
#define ACIOPHY_CFG0_COMMON_SMALL       BIT(2)
#define ACIOPHY_CFG0_COMMON_SMALL_OV    BIT(3)
#define ACIOPHY_CFG0_COMMON_CLAMP       BIT(4)
#define ACIOPHY_CFG0_COMMON_CLAMP_OV    BIT(5)
#define AUS_COMMON_SHIM_BLK_BIAS        0x0a00
#define AUS_COMMON_SHIM_BGBIAS_OV       BIT(1)
#define AUS_COMMON_DIG_RCAL1            0x804
#define AUS_COMMON_DIG_RCAL1_DONE       BIT(0)
#define ACIOPHY_PLL_COMMON_CTRL         0x1028
#define ACIOPHY_PLL_WAIT_CMN_READY      BIT(24)
#define LPDPTX_AUX_CFG_BLK_AUX_CTRL     0x0000
#define LPDPTX_BLK_AUX_CTRL_PWRDN       BIT(4)
#define LPDPTX_BLK_AUX_RXOFFSET         GENMASK(25, 22)
#define LPDPTX_AUX_CFG_BLK_AUX_LDO_CTRL 0x0008
#define LPDPTX_AUX_CFG_BLK_AUX_MARGIN   0x000c
#define LPDPTX_MARGIN_RCAL_RXOFFSET_EN  BIT(5)
#define LPDPTX_AUX_MARGIN_RCAL_TXSWING  GENMASK(10, 6)
#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG0 0x0204
#define LPDPTX_CFG_PMA_AUX_SEL_LF_DATA  BIT(15)
#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1 0x0208
#define LPDPTX_CFG_PMA_PHYS_ADJ         GENMASK(22, 20)
#define LPDPTX_CFG_PMA_PHYS_ADJ_OV      BIT(19)
#define LPDPTX_AUX_CONTROL              0x4000
#define LPDPTX_AUX_PWN_DOWN             0x10
#define LPDPTX_AUX_CLAMP_EN             0x04
#define LPDPTX_SLEEP_B_BIG_IN           0x02
#define LPDPTX_SLEEP_B_SML_IN           0x01
#define LPDPTX_TXTERM_CODEMSB           0x400
#define LPDPTX_TXTERM_CODE              GENMASK(9, 5)

#define USB2PHY_USBCTL_USB_MODE         0x7
#define USB2PHY_USBCTL_RUN              2
#define USB2PHY_CTL                     0x04
#define USB2PHY_CTL_RESET               BIT(0)
#define USB2PHY_CTL_PORT_RESET          BIT(1)
#define USB2PHY_CTL_APB_RESET_N         BIT(2)
#define USB2PHY_CTL_SIDDQ               BIT(3)
#define USB2PHY_SIG                     0x08
#define USB2PHY_SIG_VBUSDET_FORCE_VAL   BIT(0)
#define USB2PHY_SIG_VBUSDET_FORCE_EN    BIT(1)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL BIT(2)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_EN BIT(3)
#define USB2PHY_MISCTUNE                0x1c
#define USB2PHY_MISCTUNE_APBCLK_GATE_OFF BIT(29)
#define USB2PHY_MISCTUNE_REFCLK_GATE_OFF BIT(30)

#define PIPEHANDLER_OVERRIDE            0x00
#define PIPEHANDLER_OVERRIDE_RXVALID    BIT(0)
#define PIPEHANDLER_OVERRIDE_RXDETECT   BIT(2)
#define PIPEHANDLER_OVERRIDE_VALUES     0x04
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 BIT(1)
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT1 BIT(2)
#define PIPEHANDLER_MUX_CTRL            0x0c
#define PIPEHANDLER_MUX_CTRL_CLK        GENMASK(5, 3)
#define PIPEHANDLER_MUX_CTRL_DATA       GENMASK(2, 0)
#define PIPEHANDLER_MUX_CTRL_CLK_OFF    0
#define PIPEHANDLER_MUX_CTRL_CLK_USB4   2
#define PIPEHANDLER_MUX_CTRL_CLK_DUMMY  4
#define PIPEHANDLER_MUX_CTRL_DATA_USB4  1
#define PIPEHANDLER_MUX_CTRL_DATA_DUMMY 2
#define PIPEHANDLER_LOCK_REQ            0x10
#define PIPEHANDLER_LOCK_ACK            0x14
#define PIPEHANDLER_LOCK_EN             BIT(0)
#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20
#define PIPEHANDLER_NATIVE_RESET        BIT(12)
#define PIPEHANDLER_NATIVE_POWER_DOWN   GENMASK(3, 0)

/* T8122 DP registers (from Linux drivers/phy/apple/atc-t8122.c). */
#define ATCPHY_EVT_USB2_CTL             0x0000
#define ATCPHY_EVT_USB2_CTL_EVT_EN      BIT(0)
#define ATCPHY_EVT_USB2_CTL_LOAD_CNT    BIT(3)

#define LN_AUSPMA_TX_TOP_EQ1            0x0050
#define LN_AUSPMA_TX_TOP_EQ17           0x00d0
#define LN_AUSPMA_TX_TOP_EQ18           0x00d4
#define LN_AUSPMA_RX_TOP_EQ1            0x0210
#define LN_AUSPMA_RX_TOP_EQ17           0x0244
#define LN_AUSPMA_RX_TOP_EQ18           0x0248
#define LN_EQ_SWING                     GENMASK(3, 0)
#define LN_EQ_SWING_LSB                 GENMASK(15, 14)
#define LN_EQ_SWING_OV                  BIT(28)
#define LN_EQ_AUTO_CTRL_DP              BIT(20)
#define LN_EQ_DEEMPH_FIELDS             GENMASK(18, 0)

#define LN_AUSPMA_TX_SHM_MAIN2          0x0004
#define LN_MAIN2_BYTECLK_SYNC_SEL       BIT(24)
#define LN_MAIN2_BYTECLK_SYNC_SEL_OV    BIT(25)
#define LN_MAIN2_BYTECLK_SYNC_EN        BIT(28)
#define LN_MAIN2_BYTECLK_SYNC_EN_OV     BIT(29)

#define LN_AUSPMA_TX_SHM_MAIN4          0x000c
#define LN_MAIN4_DIV2_4_EN              GENMASK(25, 24)
#define LN_MAIN4_DIV2_4_EN_OV           BIT(26)

#define LN_AUSPMA_TX_SHM_MAIN5          0x0010
#define LN_MAIN5_CLK_EN                 BIT(9)
#define LN_MAIN5_CLK_EN_OV              BIT(10)

#define LN_AUSPMA_TX_SHM_CLKMON1        0x001c
#define LN_CLKMON1_HIZ                  BIT(22)
#define LN_CLKMON1_HIZ_OV               BIT(23)

#define LN_AUSPMA_RX_TOP_TXMODE         0x0160
#define LN_AUSPMA_RX_TOP_AFE1           0x01d4
#define LN_AFE1_DIV20_RESET_N_OV        BIT(0)
#define LN_AFE1_DIV20_RESET_N           BIT(1)
#define LN_AUSPMA_RX_TOP_DCO1           0x01dc
#define LN_DCO1_LPBKIN_RECOVERED_DATA   GENMASK(16, 15)

#define LN_AUSPMA_RX_SHM_CTLE2          0x0030
#define LN_CTLE2_TX_CLK_EN              BIT(10)
#define LN_CTLE2_TX_CLK_EN_OV           BIT(11)

#define LN_AUSPMA_RX_SHM_DFE101         0x0064
#define LN_DFE101_DFEH1FB_EN            BIT(2)
#define LN_DFE101_DFEH1FB_EN_OV         BIT(3)
#define LN_DFE101_DTVREG_ADJUST_FIELDS  GENMASK(15, 10)

#define LN_AUSPMA_RX_SHM_DFE111         0x0068
#define LN_DFE111_DTVREG_BIG_EN         BIT(5)
#define LN_DFE111_DTVREG_BIG_EN_OV      BIT(6)
#define LN_DFE111_DTVREG_SMALL_EN       BIT(7)
#define LN_DFE111_DTVREG_SMALL_EN_OV    BIT(8)

#define LN_AUSPMA_RX_SHM_DFE121         0x006c
#define LN_DFE121_TX_BYTECLK_SYNC_CLR   BIT(9)
#define LN_DFE121_TX_BYTECLK_SYNC_CLR_OV BIT(10)
#define LN_DFE121_TX_BYTECLK_SYNC_EN    BIT(11)
#define LN_DFE121_TX_HRCLK_SEL          BIT(13)
#define LN_DFE121_TX_HRCLK_SEL_OV       BIT(14)
#define LN_DFE121_TX_PBIAS_EN           BIT(15)
#define LN_DFE121_TX_PBIAS_EN_OV        BIT(16)

#define LN_AUSPMA_RX_SHM_SAVOS161       0x00a4
#define LN_SAVOS161_RXTERM_EN           BIT(0)
#define LN_SAVOS161_RXTERM_EN_OV        BIT(1)

#define LN_AUSPMA_RX_SHM_TERM191        0x00a8
#define LN_TERM191_TX_TEST_EN           BIT(15)
#define LN_TERM191_TX_TEST_EN_OV        BIT(16)
#define LN_TERM191_TX_EN                BIT(17)
#define LN_TERM191_TX_EN_OV             BIT(18)
#define LN_TERM191_TX_DIV2_EN           GENMASK(20, 19)
#define LN_TERM191_TX_DIV2_EN_OV        BIT(21)
#define LN_TERM191_TX_DIV2_RST          BIT(22)
#define LN_TERM191_TX_DIV2_RST_OV       BIT(23)

#define LN_AUSPMA_RX_SHM_VREF221        0x00d4
#define LN_VREF221_INIT_FIELDS          (GENMASK(20, 16) | GENMASK(12, 7))
#define LN_VREF221_BIAS_FIELDS          GENMASK(15, 13)
#define LN_VREF221_EN                   BIT(16)
#define LN_VREF221_FILTER_ADJUST        GENMASK(19, 18)

#define LN_AUSPMA_RX_SHM_VREF231        0x00d8
#define LN_VREF231_BOOST_CTRL           GENMASK(1, 0)
#define LN_VREF231_BOOST_CTRL_OV        BIT(2)

#define LN_AUSPMA_RX_SHM_VREG1          0x00dc
#define LN_VREG1_DTVREG_POWER_MODE      GENMASK(4, 3)

#define LN_AUSPMA_TX_SHM_LDOCLK1        0x0044
#define LN_LDOCLK1_VREG_ADJ             GENMASK(10, 6)
#define LN_LDOCLK1_VREF_EN              BIT(12)
#define LN_LDOCLK1_VREF_FILTER_BOOST    (GENMASK(18, 17) | GENMASK(15, 14))
#define LN_LDOCLK1_BYPASS_SMALL         BIT(20)
#define LN_LDOCLK1_BYPASS_BIG           BIT(22)
#define LN_LDOCLK1_EN_SMALL             BIT(24)
#define LN_LDOCLK1_EN_BIG               BIT(26)

#define LN0_AUSPMA_RX_SHM               0xB000
#define LN0_AUSPMA_TX_SHM               0xD000

#define ACIOPHY_CFG1                    0x000c
#define ACIOPHY_SLEEP_CTRL_T8122        0x010c
#define ACIOPHY_TX_SLEEP_BIG(lane)      BIT(lane)
#define ACIOPHY_TX_SLEEP_BIG_OV(lane)   BIT(2 + (lane))
#define ACIOPHY_TX_SLEEP_SMALL(lane)    BIT(4 + (lane))
#define ACIOPHY_TX_SLEEP_SMALL_OV(lane) BIT(6 + (lane))
#define ACIOPHY_TX_CLAMP(lane)          BIT(8 + (lane))
#define ACIOPHY_TX_CLAMP_OV(lane)       BIT(10 + (lane))
#define ACIOPHY_RXTX_SLEEP_BIG(lane)    BIT(lane)
#define ACIOPHY_RXTX_SLEEP_BIG_OV(lane) BIT(2 + (lane))
#define ACIOPHY_RXTX_SLEEP_SMALL(lane)  BIT(4 + (lane))
#define ACIOPHY_RXTX_SLEEP_SMALL_OV(lane) BIT(6 + (lane))
#define ACIOPHY_RX_SLEEP_BIG(lane)      BIT(6 + (lane))
#define ACIOPHY_RX_SLEEP_BIG_OV(lane)   BIT(8 + (lane))
#define ACIOPHY_RX_SLEEP_SMALL(lane)    BIT(10 + (lane))
#define ACIOPHY_RX_SLEEP_SMALL_OV(lane) BIT(12 + (lane))
#define ACIOPHY_RX_CLAMP(lane)          BIT(14 + (lane))
#define ACIOPHY_RX_CLAMP_OV(lane)       BIT(16 + (lane))

#define AUSPLL_BGR_T8122                0x2218
#define AUSPLL_FREQ_CFG_T8122           0x2234
#define AUSPLL_FREQ_REFCLK              GENMASK(1, 0)
#define ACIOPHY_DP_PCLK_STAT_T8122      0x7034

#define AUX_TOP_CTRL                    0x16000
#define AUX_TOP_PWRDN                   BIT(0)
#define AUX_SHM_PWR                     0x16400
#define AUX_SLEEP_SML_OV                BIT(0)
#define AUX_SLEEP_SML                   BIT(1)
#define AUX_SLEEP_BIG_OV                BIT(2)
#define AUX_SLEEP_BIG                   BIT(3)
#define AUX_CLAMP_OV                    BIT(8)
#define AUX_CLAMP                       BIT(9)

struct atc_state {
    uintptr_t core;
    uintptr_t lpdptx;
    uintptr_t axi2af;
    uintptr_t usb2phy;
    uintptr_t pipehandler;
    int current_rate;
    int initialized;
    int mode; /* 0=DP, 1=TBT, 2=USB4 */
    int usb2_up;
};

static struct atc_state atc_states[4];
static struct atc_state* atc_active = &atc_states[3];
#define atc (*atc_active)
static int atc_dp_idx = -1;
static int atc_cur_idx = -1;

static inline void cset(u32 off, u32 set) {
    set32(atc.core + off, set);
}
static inline void cclear(u32 off, u32 clear) {
    clear32(atc.core + off, clear);
}
static inline void cmask(u32 off, u32 mask, u32 set) {
    mask32(atc.core + off, mask, set);
}

static void apply_tunables(uintptr_t base, const struct atc_tunable* t, unsigned int n) {
    for (unsigned int i = 0; i < n; i++)
        mask32(base + t[i].offset, t[i].mask, t[i].value);
}

static int board_is_j604(void) {
    return adt && (adt_is_compatible(adt, 0, "J604AP") ||
            adt_is_compatible(adt, 0, "J604") ||
            adt_is_compatible(adt, 0, "apple,j604"));
}

static void apply_cio_tunables(int atc_idx) {
    if (board_is_j604()) {
        if (atc_idx == 0)
            apply_tunables(atc.core, atc_j604_cio_0,
                    sizeof(atc_j604_cio_0) / sizeof(atc_j604_cio_0[0]));
        else if (atc_idx == 1)
            apply_tunables(atc.core, atc_j604_cio_1,
                    sizeof(atc_j604_cio_1) / sizeof(atc_j604_cio_1[0]));
        else if (atc_idx == 3)
            apply_tunables(atc.core, atc_j604_cio_3,
                    sizeof(atc_j604_cio_3) / sizeof(atc_j604_cio_3[0]));
        return;
    }
    apply_tunables(atc.core, atc_tun_lane0_cio,
                   sizeof(atc_tun_lane0_cio) / sizeof(atc_tun_lane0_cio[0]));
    apply_tunables(atc.core, atc_tun_lane1_cio,
                   sizeof(atc_tun_lane1_cio) / sizeof(atc_tun_lane1_cio[0]));
}

static void usb2_power_on(void) {
    if (atc.usb2_up)
        return;
    atc.usb2_up = 1;
    set32(atc.usb2phy + USB2PHY_SIG,
          USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
          USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
    udelay(10);
    clear32(atc.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    udelay(10);
    clear32(atc.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
    udelay(10);
    clear32(atc.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    udelay(10);
    cset(ATCPHY_EVT_USB2_CTL,
         ATCPHY_EVT_USB2_CTL_LOAD_CNT | ATCPHY_EVT_USB2_CTL_EVT_EN);
    udelay(10);
    set32(atc.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    udelay(10);
    clear32(atc.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
    clear32(atc.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
    write32(atc.usb2phy + USB2PHY_USBCTL, USB2PHY_USBCTL_RUN);
}

static u32 rx_top(unsigned int pma) {
    return pma ? LN1_AUSPMA_RX_TOP : LN0_AUSPMA_RX_TOP;
}
static u32 tx_top(unsigned int pma) {
    return pma ? LN1_AUSPMA_TX_TOP : LN0_AUSPMA_TX_TOP;
}

static int atc_dp_poll(u32 reg, u32 mask, u32 expected) {
    return poll32(atc.core + reg, mask, expected, 10000);
}

static int atc_auspll_set_command(u32 command, int request) {
    cmask(AUSPLL_APB_CMD_OVERRIDE,
          AUSPLL_APB_CMD_OVERRIDE_REQ | AUSPLL_APB_CMD_OVERRIDE_CMD |
          AUSPLL_APB_CMD_OVERRIDE_UNK28,
          FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, command) |
          AUSPLL_APB_CMD_OVERRIDE_UNK28 |
          (request ? AUSPLL_APB_CMD_OVERRIDE_REQ : 0));
    if (atc_dp_poll(AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_ACK,
                    request ? AUSPLL_APB_CMD_OVERRIDE_ACK : 0)) {
        printf("ATC: DP APB %s cmd=%#x timeout\n",
                request ? "request" : "release", command);
        return -1;
    }
    return 0;
}

struct dp_rate_cfg {
    u16 freqinit_count_target;
    u16 fbdivn_frac_den;
    u16 fbdivn_frac_num;
    u16 pclk_div_sel;
    u8 lfclk_ctrl;
    u8 vclk_op_divn;
    bool vclk_pre_divn;
    bool txa_ldoclk_bypass;
    bool txa_div2_en;
};

static const struct dp_rate_cfg dp_rate_cfg[] = {
    [0] = { /* RBR 1620 */
        .freqinit_count_target = 0x21c,
        .fbdivn_frac_den = 0x0,
        .fbdivn_frac_num = 0x0,
        .pclk_div_sel = 0x13,
        .lfclk_ctrl = 0x5,
        .vclk_op_divn = 1,
        .vclk_pre_divn = false,
        .txa_ldoclk_bypass = true,
        .txa_div2_en = true,
    },
    [1] = { /* HBR 2700 */
        .freqinit_count_target = 0x1c2,
        .fbdivn_frac_den = 0x3ffe,
        .fbdivn_frac_num = 0x1fff,
        .pclk_div_sel = 0x9,
        .lfclk_ctrl = 0x5,
        .vclk_op_divn = 1,
        .vclk_pre_divn = false,
        .txa_ldoclk_bypass = true,
        .txa_div2_en = false,
    },
    [2] = { /* HBR2 5400 */
        .freqinit_count_target = 0x1c2,
        .fbdivn_frac_den = 0x3ffe,
        .fbdivn_frac_num = 0x1fff,
        .pclk_div_sel = 0x4,
        .lfclk_ctrl = 0x5,
        .vclk_op_divn = 1,
        .vclk_pre_divn = true,
        .txa_ldoclk_bypass = true,
        .txa_div2_en = false,
    },
    [3] = { /* HBR3 8100 */
        .freqinit_count_target = 0x2a3,
        .fbdivn_frac_den = 0x3ffc,
        .fbdivn_frac_num = 0x2ffd,
        .pclk_div_sel = 0x4,
        .lfclk_ctrl = 0x6,
        .vclk_op_divn = 1,
        .vclk_pre_divn = true,
        .txa_ldoclk_bypass = false,
        .txa_div2_en = false,
    },
};

static u32 rx_shm(unsigned int lane) {
    return (lane ? LN1_AUSPMA_RX_TOP : LN0_AUSPMA_RX_TOP) + 0x2000;
}

static u32 tx_shm(unsigned int lane) {
    return (lane ? LN1_AUSPMA_TX_TOP : LN0_AUSPMA_TX_TOP) + 0x1000;
}

static int atc_dp_start_pll(const struct dp_rate_cfg* cfg) {
    cclear(AUSPLL_FREQ_CFG_T8122, AUSPLL_FREQ_REFCLK);
    cmask(ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
          DPTX_PCLK1_SELECT | DPTX_PCLK2_SELECT | DPRX_PCLK_SELECT,
          FIELD_PREP(DPTX_PCLK1_SELECT, 1) |
          FIELD_PREP(DPTX_PCLK2_SELECT, 1) |
          FIELD_PREP(DPRX_PCLK_SELECT, 1));
    write32(atc.core + AUSPLL_FREQ_DESC_A,
            FIELD_PREP(AUSPLL_FD_FREQ_COUNT_TARGET, cfg->freqinit_count_target) |
            FIELD_PREP(AUSPLL_FD_KI_MAN, 8) | FIELD_PREP(AUSPLL_FD_KI_EXP, 3) |
            FIELD_PREP(AUSPLL_FD_KP_MAN, 8) | FIELD_PREP(AUSPLL_FD_KP_EXP, 7));
    write32(atc.core + AUSPLL_FREQ_DESC_B,
            FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_DEN, cfg->fbdivn_frac_den) |
            FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_NUM, cfg->fbdivn_frac_num));
    write32(atc.core + AUSPLL_FREQ_DESC_C,
            FIELD_PREP(AUSPLL_FD_PCLK_DIV_SEL, cfg->pclk_div_sel) |
            FIELD_PREP(AUSPLL_FD_LFSDM_DIV, 1) |
            FIELD_PREP(AUSPLL_FD_LFCLK_CTRL, cfg->lfclk_ctrl) |
            FIELD_PREP(AUSPLL_FD_VCLK_OP_DIVN, cfg->vclk_op_divn) |
            (cfg->vclk_pre_divn ? AUSPLL_FD_VCLK_PRE_DIVN : 0));
    cmask(AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
          FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 7));
    cset(AUSPLL_BGR_T8122, BIT(0));
    cset(AUSPLL_CLKOUT_MASTER, BIT(3));
    if (atc_auspll_set_command(0, 1))
        return -1;
    if (atc_dp_poll(ACIOPHY_DP_PCLK_STAT_T8122, BIT(3), BIT(3))) {
        printf("ATC: T8130 DP PLL did not lock\n");
        return -1;
    }
    return atc_auspll_set_command(0x2800, 0);
}

static void atc_dp_power_on_tx_lane(unsigned int lane) {
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_SMALL(lane));
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_SMALL_OV(lane));
    udelay(1);
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_BIG(lane));
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_BIG_OV(lane));
    udelay(1);
    cclear(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_CLAMP(lane));
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_CLAMP_OV(lane));
    udelay(1);
}

static void atc_dp_power_on_rxtx_lane(unsigned int lane) {
    cset(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_SMALL(lane));
    cset(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_SMALL_OV(lane));
    udelay(1);
    cset(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_BIG(lane));
    cset(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_BIG_OV(lane));
    udelay(1);
    cset(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_SMALL(lane));
    cset(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_SMALL_OV(lane));
    udelay(1);
    cset(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_BIG(lane));
    cset(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_BIG_OV(lane));
    udelay(1);
    cclear(ACIOPHY_CFG0, ACIOPHY_RX_CLAMP(lane));
    cset(ACIOPHY_CFG0, ACIOPHY_RX_CLAMP_OV(lane));
    udelay(1);
}

static void atc_dp_configure_tx_lane(unsigned int lane, const struct dp_rate_cfg* cfg) {
    u32 shm = tx_shm(lane), top = tx_top(lane);

    atc_dp_power_on_tx_lane(lane);
    write32(atc.core + shm + LN_AUSPMA_TX_SHM_LDOCLK1, 0x0aafb800);
    udelay(1);
    cset(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_EN_SMALL);
    udelay(1);
    cset(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_EN_BIG);
    udelay(1);
    cmask(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_VREG_ADJ,
          FIELD_PREP(LN_LDOCLK1_VREG_ADJ, 12));
    udelay(1);
    cclear(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_VREF_FILTER_BOOST);
    udelay(1);
    cset(top + LN_AUSPMA_TX_TOP_EQ17, LN_EQ_AUTO_CTRL_DP);
    cclear(top + LN_AUSPMA_TX_TOP_EQ1, LN_EQ_SWING | LN_EQ_SWING_LSB);
    cset(top + LN_AUSPMA_TX_TOP_EQ18, LN_EQ_SWING_OV);
    cmask(top + LN_AUSPMA_TX_TOP_EQ17, LN_EQ_DEEMPH_FIELDS, 1);
    if (cfg->txa_ldoclk_bypass) {
        cset(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_BYPASS_SMALL);
        udelay(1);
        cset(shm + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_BYPASS_BIG);
        udelay(1);
    }
    cmask(shm + LN_AUSPMA_TX_SHM_MAIN2,
          LN_MAIN2_BYTECLK_SYNC_SEL | LN_MAIN2_BYTECLK_SYNC_SEL_OV,
          LN_MAIN2_BYTECLK_SYNC_SEL_OV);
    cset(shm + LN_AUSPMA_TX_SHM_MAIN2,
         LN_MAIN2_BYTECLK_SYNC_EN | LN_MAIN2_BYTECLK_SYNC_EN_OV);
    cmask(shm + LN_AUSPMA_TX_SHM_MAIN4,
          LN_MAIN4_DIV2_4_EN | LN_MAIN4_DIV2_4_EN_OV,
          FIELD_PREP(LN_MAIN4_DIV2_4_EN, cfg->txa_div2_en) |
          LN_MAIN4_DIV2_4_EN_OV);
    cset(shm + LN_AUSPMA_TX_SHM_MAIN5, LN_MAIN5_CLK_EN | LN_MAIN5_CLK_EN_OV);
    cmask(shm + LN_AUSPMA_TX_SHM_CLKMON1,
          LN_CLKMON1_HIZ | LN_CLKMON1_HIZ_OV, LN_CLKMON1_HIZ_OV);
}

static void atc_dp_configure_rxtx_lane(unsigned int lane, const struct dp_rate_cfg* cfg) {
    u32 shm = rx_shm(lane), top = rx_top(lane);

    cset(top + LN_AUSPMA_RX_TOP_TXMODE, BIT(0));
    cset(top + LN_AUSPMA_RX_TOP_DCO1, LN_DCO1_LPBKIN_RECOVERED_DATA);
    cmask(shm + LN_AUSPMA_RX_SHM_SAVOS161,
          LN_SAVOS161_RXTERM_EN | LN_SAVOS161_RXTERM_EN_OV,
          LN_SAVOS161_RXTERM_EN_OV);
    cmask(shm + LN_AUSPMA_RX_SHM_TERM191,
          LN_TERM191_TX_TEST_EN | LN_TERM191_TX_TEST_EN_OV,
          LN_TERM191_TX_TEST_EN_OV);
    cmask(shm + LN_AUSPMA_RX_SHM_DFE121,
          LN_DFE121_TX_PBIAS_EN | LN_DFE121_TX_PBIAS_EN_OV,
          LN_DFE121_TX_PBIAS_EN_OV);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF221, LN_VREF221_INIT_FIELDS, 0x121180);
    cmask(shm + LN_AUSPMA_RX_SHM_DFE101, LN_DFE101_DTVREG_ADJUST_FIELDS, 0xb800);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF231,
          LN_VREF231_BOOST_CTRL | LN_VREF231_BOOST_CTRL_OV,
          LN_VREF231_BOOST_CTRL_OV);
    cclear(shm + LN_AUSPMA_RX_SHM_VREG1, LN_VREG1_DTVREG_POWER_MODE);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF221, LN_VREF221_BIAS_FIELDS, 0xc000);
    udelay(1);
    atc_dp_power_on_rxtx_lane(lane);
    cset(shm + LN_AUSPMA_RX_SHM_DFE121, LN_DFE121_TX_BYTECLK_SYNC_EN);
    cmask(top + LN_AUSPMA_RX_TOP_AFE1,
          LN_AFE1_DIV20_RESET_N | LN_AFE1_DIV20_RESET_N_OV,
          LN_AFE1_DIV20_RESET_N_OV);
    udelay(1);
    cset(top + LN_AUSPMA_RX_TOP_AFE1, LN_AFE1_DIV20_RESET_N);
    cmask(shm + LN_AUSPMA_RX_SHM_DFE121,
          LN_DFE121_TX_BYTECLK_SYNC_CLR | LN_DFE121_TX_BYTECLK_SYNC_CLR_OV,
          LN_DFE121_TX_BYTECLK_SYNC_CLR_OV);
    udelay(1);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF221,
          LN_VREF221_EN | LN_VREF221_FILTER_ADJUST,
          LN_VREF221_EN | FIELD_PREP(LN_VREF221_FILTER_ADJUST, 1));
    cmask(shm + LN_AUSPMA_RX_SHM_VREF231, LN_VREF231_BOOST_CTRL,
          FIELD_PREP(LN_VREF231_BOOST_CTRL, 1));
    udelay(1);
    cclear(shm + LN_AUSPMA_RX_SHM_VREF221, LN_VREF221_FILTER_ADJUST);
    udelay(1);
    cset(shm + LN_AUSPMA_RX_SHM_DFE111,
         LN_DFE111_DTVREG_SMALL_EN | LN_DFE111_DTVREG_SMALL_EN_OV);
    udelay(1);
    cset(shm + LN_AUSPMA_RX_SHM_DFE111,
         LN_DFE111_DTVREG_BIG_EN | LN_DFE111_DTVREG_BIG_EN_OV);
    udelay(1);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF231, LN_VREF231_BOOST_CTRL,
          FIELD_PREP(LN_VREF231_BOOST_CTRL, 3));
    udelay(1);
    cmask(shm + LN_AUSPMA_RX_SHM_VREF231, LN_VREF231_BOOST_CTRL,
          FIELD_PREP(LN_VREF231_BOOST_CTRL, 2));
    udelay(1);
    cclear(shm + LN_AUSPMA_RX_SHM_VREF231, LN_VREF231_BOOST_CTRL);
    udelay(1);
    cset(shm + LN_AUSPMA_RX_SHM_TERM191, LN_TERM191_TX_EN | LN_TERM191_TX_EN_OV);
    udelay(1);
    cmask(shm + LN_AUSPMA_RX_SHM_DFE121,
          LN_DFE121_TX_HRCLK_SEL | LN_DFE121_TX_HRCLK_SEL_OV,
          LN_DFE121_TX_HRCLK_SEL_OV);
    cclear(top + LN_AUSPMA_RX_TOP_EQ1, LN_EQ_SWING | LN_EQ_SWING_LSB);
    cset(top + LN_AUSPMA_RX_TOP_EQ18, LN_EQ_SWING_OV);
    cmask(top + LN_AUSPMA_RX_TOP_EQ17, LN_EQ_DEEMPH_FIELDS, 0x1f81);
    cmask(shm + LN_AUSPMA_RX_SHM_TERM191,
          LN_TERM191_TX_DIV2_EN | LN_TERM191_TX_DIV2_EN_OV,
          FIELD_PREP(LN_TERM191_TX_DIV2_EN, cfg->txa_div2_en) |
          LN_TERM191_TX_DIV2_EN_OV);
    cmask(shm + LN_AUSPMA_RX_SHM_TERM191,
          LN_TERM191_TX_DIV2_RST | LN_TERM191_TX_DIV2_RST_OV,
          LN_TERM191_TX_DIV2_RST_OV);
    udelay(1);
    cset(shm + LN_AUSPMA_RX_SHM_CTLE2,
         LN_CTLE2_TX_CLK_EN | LN_CTLE2_TX_CLK_EN_OV);
    udelay(1);
}

static void atc_dp_stop_lane(unsigned int lane) {
    u32 tx = tx_shm(lane), rx = rx_shm(lane), top = rx_top(lane);

    cset(tx + LN_AUSPMA_TX_SHM_CLKMON1,
         LN_CLKMON1_HIZ | LN_CLKMON1_HIZ_OV);
    cmask(tx + LN_AUSPMA_TX_SHM_MAIN5,
          LN_MAIN5_CLK_EN | LN_MAIN5_CLK_EN_OV, LN_MAIN5_CLK_EN_OV);
    cmask(tx + LN_AUSPMA_TX_SHM_MAIN2,
          LN_MAIN2_BYTECLK_SYNC_EN | LN_MAIN2_BYTECLK_SYNC_EN_OV,
          LN_MAIN2_BYTECLK_SYNC_EN_OV);
    udelay(1);
    cclear(tx + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_BYPASS_SMALL);
    udelay(1);
    cclear(tx + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_BYPASS_BIG);
    udelay(1);
    cclear(tx + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_EN_BIG);
    udelay(1);
    cclear(tx + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_EN_SMALL);
    udelay(1);
    cclear(tx + LN_AUSPMA_TX_SHM_LDOCLK1, LN_LDOCLK1_VREF_EN);
    cset(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_CLAMP(lane));
    udelay(1);
    cclear(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_BIG(lane));
    udelay(1);
    cclear(ACIOPHY_SLEEP_CTRL_T8122, ACIOPHY_TX_SLEEP_SMALL(lane));
    udelay(1);

    cmask(rx + LN_AUSPMA_RX_SHM_CTLE2,
          LN_CTLE2_TX_CLK_EN | LN_CTLE2_TX_CLK_EN_OV, LN_CTLE2_TX_CLK_EN_OV);
    udelay(1);
    cset(rx + LN_AUSPMA_RX_SHM_TERM191,
         LN_TERM191_TX_DIV2_RST | LN_TERM191_TX_DIV2_RST_OV);
    udelay(1);
    cmask(rx + LN_AUSPMA_RX_SHM_TERM191,
          LN_TERM191_TX_EN | LN_TERM191_TX_EN_OV, LN_TERM191_TX_EN_OV);
    cmask(rx + LN_AUSPMA_RX_SHM_DFE111,
          LN_DFE111_DTVREG_BIG_EN | LN_DFE111_DTVREG_BIG_EN_OV,
          LN_DFE111_DTVREG_BIG_EN_OV);
    udelay(1);
    cmask(rx + LN_AUSPMA_RX_SHM_DFE111,
          LN_DFE111_DTVREG_SMALL_EN | LN_DFE111_DTVREG_SMALL_EN_OV,
          LN_DFE111_DTVREG_SMALL_EN_OV);
    udelay(1);
    cclear(rx + LN_AUSPMA_RX_SHM_VREF221, LN_VREF221_EN);
    udelay(1);
    cset(rx + LN_AUSPMA_RX_SHM_DFE121,
         LN_DFE121_TX_BYTECLK_SYNC_CLR | LN_DFE121_TX_BYTECLK_SYNC_CLR_OV);
    cmask(top + LN_AUSPMA_RX_TOP_AFE1,
          LN_AFE1_DIV20_RESET_N | LN_AFE1_DIV20_RESET_N_OV,
          LN_AFE1_DIV20_RESET_N_OV);
    cclear(rx + LN_AUSPMA_RX_SHM_DFE121, LN_DFE121_TX_BYTECLK_SYNC_EN);
    cset(ACIOPHY_CFG0, ACIOPHY_RX_CLAMP(lane));
    udelay(1);
    cclear(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_BIG(lane));
    udelay(1);
    cclear(ACIOPHY_CFG0, ACIOPHY_RX_SLEEP_SMALL(lane));
    udelay(1);
    cclear(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_BIG(lane));
    udelay(1);
    cclear(ACIOPHY_CFG1, ACIOPHY_RXTX_SLEEP_SMALL(lane));
    udelay(1);
}

static int atc_dp_start_link(const struct dp_rate_cfg* cfg) {
    unsigned int pmas = 3;

    if (atc_dp_start_pll(cfg))
        return -1;
    for (unsigned int lane = 0; lane < 2; lane++) {
        if (pmas & BIT(lane))
            cmask(rx_shm(lane) + LN_AUSPMA_RX_SHM_DFE101,
                  LN_DFE101_DFEH1FB_EN | LN_DFE101_DFEH1FB_EN_OV,
                  LN_DFE101_DFEH1FB_EN_OV);
    }
    cset(ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
         DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV);
    udelay(1);
    for (unsigned int lane = 0; lane < 2; lane++) {
        if (!(pmas & BIT(lane)))
            continue;
        atc_dp_configure_tx_lane(lane, cfg);
        atc_dp_configure_rxtx_lane(lane, cfg);
    }
    cclear(ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
    return 0;
}

static int atc_dp_stop_link(void) {
    if (atc.current_rate == -1)
        return 0;
    atc.current_rate = -2;
    cset(ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
    for (unsigned int lane = 0; lane < 2; lane++)
        atc_dp_stop_lane(lane);
    cmask(ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
          DPTXPHY_PMA_LANE_RESET_N | DPTXPHY_PMA_LANE_RESET_N_OV,
          DPTXPHY_PMA_LANE_RESET_N_OV);
    if (atc_auspll_set_command(0, 1))
        return -1;
    if (atc_auspll_set_command(3, 0))
        return -1;
    if (atc_dp_poll(ACIOPHY_DP_PCLK_STAT_T8122, BIT(3), 0))
        return -1;
    cclear(AUSPLL_CLKOUT_MASTER, BIT(3));
    atc.current_rate = -1;
    return 0;
}

int atc_dp_set_rate(u32 mbps) {
    int lr;
    if (atc_dp_idx >= 0)
        atc_active = &atc_states[atc_dp_idx];
    if (!atc.initialized)
        return -1;
    if (!mbps)
        return atc_dp_stop_link();
    if (mbps == 1620)
        lr = 0;
    else if (mbps == 2700)
        lr = 1;
    else if (mbps == 5400)
        lr = 2;
    else if (mbps == 8100)
        lr = 3;
    else
        return -1;
    if (atc.current_rate == (int)mbps)
        return 0;
    if (atc_dp_stop_link())
        return -1;
    atc.current_rate = -2;
    if (atc_dp_start_link(&dp_rate_cfg[lr])) {
        atc_dp_stop_link();
        return -1;
    }
    atc.current_rate = (int)mbps;
    printf("ATC: T8130 DP PLL locked at %u Mb/s\n", (unsigned)mbps);
    return 0;
}

int atc_dp_init_idx(int atc_idx) {
    if (atc_idx < 0 || atc_idx >= 4)
        return -1;
    atc_active = &atc_states[atc_idx];
    if (atc.initialized && atc.mode == 0)
        return 0;
    atc.initialized = 0;
    atc.mode = 0;
    atc.usb2_up = 0;
    atc_cur_idx = atc_idx;
    atc_dp_idx = atc_idx;
    static const u64 atc_core_phys[4] = {
        0x403000000ULL, 0x40b000000ULL, 0x413000000ULL, 0x41b000000ULL
    };
    static const u64 atc_axi2af_phys[4] = {
        0x400000000ULL, 0x408000000ULL, 0x410000000ULL, 0x418000000ULL
    };
    static const u64 atc_usb2phy_phys[4] = {
        0x402a90000ULL, 0x40aa90000ULL, 0x412a90000ULL, 0x41aa90000ULL
    };
    u64 core = atc_core_phys[atc_idx];
    u64 axi2af = atc_axi2af_phys[atc_idx];
    u64 usb2phy = atc_usb2phy_phys[atc_idx];
    if (!atc.core)
        atc.core = (uintptr_t)m4_map_mmio(core, 0x4c000);
    if (!atc.lpdptx)
        atc.lpdptx = (uintptr_t)m4_map_mmio(core + 0x50000ULL, 0x8000);
    if (!atc.axi2af)
        atc.axi2af = (uintptr_t)m4_map_mmio(axi2af, 0x8000);
    if (!atc.usb2phy)
        atc.usb2phy = (uintptr_t)m4_map_mmio(usb2phy, 0x4000);
    if (!atc.core || !atc.lpdptx || !atc.axi2af || !atc.usb2phy) {
        printf("ATC: register mapping failed\n");
        return -1;
    }
    atc.current_rate = -1;

    usb2_power_on();
    cset(ATCPHY_MISC, ATCPHY_MISC_RESET_N);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
    if (poll32(atc.core + ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_SMALL,
               ATCPHY_POWER_SLEEP_SMALL, 100000)) {
        printf("ATC: wakeup small timed out\n");
        return -1;
    }
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
    if (poll32(atc.core + ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_BIG,
               ATCPHY_POWER_SLEEP_BIG, 100000)) {
        printf("ATC: wakeup big timed out\n");
        return -1;
    }
    cclear(ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);

    apply_tunables(atc.axi2af, atc_tun_axi2af, atc_tun_axi2af_count);
    apply_tunables(atc.core, atc_tun_common_b, atc_tun_common_b_count);

    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
    udelay(10);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
    udelay(10);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
    udelay(10);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
    udelay(10);
    cclear(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
    udelay(10);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
    udelay(10);
    cset(AUS_COMMON_SHIM_BLK_BIAS, AUS_COMMON_SHIM_BGBIAS_OV);
    udelay(10);
    /* T8122-generation DP AUX (Linux atc-t8122.c). */
    cset(AUX_SHM_PWR, AUX_SLEEP_SML_OV | AUX_SLEEP_SML);
    udelay(1);
    cset(AUX_SHM_PWR, AUX_SLEEP_BIG_OV | AUX_SLEEP_BIG);
    udelay(1);
    cmask(AUX_SHM_PWR, AUX_CLAMP_OV | AUX_CLAMP, AUX_CLAMP_OV);
    udelay(1);
    cclear(AUX_TOP_CTRL, AUX_TOP_PWRDN);
    udelay(1);
    cmask(ACIOPHY_LANE_MODE_T8122,
          ACIOPHY_LANE_MODE_RX0 | ACIOPHY_LANE_MODE_TX0 |
          ACIOPHY_LANE_MODE_RX1 | ACIOPHY_LANE_MODE_TX1,
          FIELD_PREP(ACIOPHY_LANE_MODE_RX0, ACIOPHY_LANE_MODE_DP) |
          FIELD_PREP(ACIOPHY_LANE_MODE_TX0, ACIOPHY_LANE_MODE_DP) |
          FIELD_PREP(ACIOPHY_LANE_MODE_RX1, ACIOPHY_LANE_MODE_DP) |
          FIELD_PREP(ACIOPHY_LANE_MODE_TX1, ACIOPHY_LANE_MODE_DP));
    cmask(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_PROTOCOL,
          FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL, ACIOPHY_CROSSBAR_PROTOCOL_DP));
    cclear(ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
    int flip = 0;
    int pd_idx = atc_idx == 0 ? 0 : (atc_idx == 1 ? 1 : 2);
    /* ATC2 is the J604 fixed HDMI route through ATC2 + DP2HDMI, with no PD. */
    int have_orient = atc_idx == 2 ? 0 : (bsp_usbpd_orientation(pd_idx, &flip) == 0);
    if (have_orient && flip) {
        cmask(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
              FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
                         ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008));
        cclear(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_BOTH_PMA);
        printf("ATC%u: DP swapped orientation crossbar\n", (unsigned)atc_idx);
    } else {
        cmask(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
              FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
                         ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100));
        cset(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_BOTH_PMA);
    }
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    atc.current_rate = -1;
    atc.mode = 0;
    atc.initialized = 1;
    printf("ATC%u: T8130 DP PHY initialized\n", (unsigned)atc_idx);
    return 0;
}

static void atc_ph_set_mux(uint32_t data, uint32_t clk) {
    mask32(atc.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
           FIELD_PREP(PIPEHANDLER_MUX_CTRL_CLK, PIPEHANDLER_MUX_CTRL_CLK_OFF));
    udelay(10);
    mask32(atc.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DATA,
           FIELD_PREP(PIPEHANDLER_MUX_CTRL_DATA, data));
    udelay(10);
    mask32(atc.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
           FIELD_PREP(PIPEHANDLER_MUX_CTRL_CLK, clk));
    udelay(10);
}

static int atc_ph_check_unlock(void) {
    if (read32(atc.pipehandler + PIPEHANDLER_LOCK_ACK) & PIPEHANDLER_LOCK_EN) {
        clear32(atc.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
        if (poll32(atc.pipehandler + PIPEHANDLER_LOCK_ACK, PIPEHANDLER_LOCK_EN, 0, 1000))
            return -1;
    }
    return 0;
}

static int atc_ph_lock(void) {
    set32(atc.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
    if (poll32(atc.pipehandler + PIPEHANDLER_LOCK_ACK, PIPEHANDLER_LOCK_EN,
               PIPEHANDLER_LOCK_EN, 1000)) {
        clear32(atc.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
        return -1;
    }
    return 0;
}

static int atc_ph_unlock(void) {
    clear32(atc.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
    return poll32(atc.pipehandler + PIPEHANDLER_LOCK_ACK, PIPEHANDLER_LOCK_EN,
                  0, 1000) ? -1 : 0;
}

static int atc_ph_usb4(void) {
    if (atc_ph_check_unlock() != 0)
        return -1;
    clear32(atc.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
            PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
    set32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
    set32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
    if (atc_ph_lock() != 0)
        return -1;
    atc_ph_set_mux(PIPEHANDLER_MUX_CTRL_DATA_USB4, PIPEHANDLER_MUX_CTRL_CLK_USB4);
    clear32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
    clear32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
    return atc_ph_unlock();
}

static int atc_ph_dummy(void) {
    if (atc_ph_check_unlock() != 0)
        return -1;
    clear32(atc.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
            PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
    set32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
    set32(atc.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
    if (atc_ph_lock() != 0)
        return -1;
    atc_ph_set_mux(PIPEHANDLER_MUX_CTRL_DATA_DUMMY, PIPEHANDLER_MUX_CTRL_CLK_DUMMY);
    if (atc_ph_unlock() != 0)
        return -1;
    mask32(atc.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
           PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 2));
    set32(atc.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_NATIVE_RESET);
    return 0;
}

/* Power up the shared ATCPHY common block and bring all four SS lanes into
 * USB4 (or Thunderbolt dummy-PHY) mode. The Type-C mux/PD path must call
 * this before ACIO is started; enabled only for a negotiated USB4/TB cable. */
int atc_usb4_init_idx(int atc_idx, int usb4) {
    if (atc_idx < 0 || atc_idx >= 4)
        return -1;
    atc_active = &atc_states[atc_idx];
    int target_mode = usb4 ? 2 : 1;
    if (atc.initialized && atc.mode == target_mode)
        return 0;
    atc.initialized = 0;
    atc.mode = 0;
    atc.usb2_up = 0;
    atc_cur_idx = atc_idx;
    static const u64 atc_core_phys[4] = {
        0x403000000ULL, 0x40b000000ULL, 0x413000000ULL, 0x41b000000ULL
    };
    static const u64 atc_axi2af_phys[4] = {
        0x400000000ULL, 0x408000000ULL, 0x410000000ULL, 0x418000000ULL
    };
    static const u64 atc_usb2phy_phys[4] = {
        0x402a90000ULL, 0x40aa90000ULL, 0x412a90000ULL, 0x41aa90000ULL
    };
    u64 core = atc_core_phys[atc_idx];
    u64 axi2af = atc_axi2af_phys[atc_idx];
    u64 usb2phy = atc_usb2phy_phys[atc_idx];
    static const u64 atc_pipehandler_phys[4] = {
        0x402a84000ULL, 0x40aa84000ULL, 0x412a84000ULL, 0x41aa84000ULL
    };
    u64 pipehandler = atc_pipehandler_phys[atc_idx];
    if (!atc.core)
        atc.core = (uintptr_t)m4_map_mmio(core, 0x4c000);
    if (!atc.lpdptx)
        atc.lpdptx = (uintptr_t)m4_map_mmio(core + 0x50000ULL, 0x8000);
    if (!atc.axi2af)
        atc.axi2af = (uintptr_t)m4_map_mmio(axi2af, 0x8000);
    if (!atc.usb2phy)
        atc.usb2phy = (uintptr_t)m4_map_mmio(usb2phy, 0x4000);
    if (!atc.pipehandler)
        atc.pipehandler = (uintptr_t)m4_map_mmio(pipehandler, 0x4000);
    if (!atc.core || !atc.lpdptx || !atc.axi2af || !atc.usb2phy || !atc.pipehandler)
        return -1;
    atc.current_rate = -1;
    usb2_power_on();
    cset(ATCPHY_MISC, ATCPHY_MISC_RESET_N);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
    if (poll32(atc.core + ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_SMALL,
               ATCPHY_POWER_SLEEP_SMALL, 100000))
        return -1;
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
    if (poll32(atc.core + ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_BIG,
               ATCPHY_POWER_SLEEP_BIG, 100000))
        return -1;
    cclear(ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
    cset(ATCPHY_MISC, ATCPHY_MISC_T8130_UNK3);
    apply_tunables(atc.axi2af, atc_tun_axi2af, atc_tun_axi2af_count);
    apply_tunables(atc.core, atc_tun_common_b, atc_tun_common_b_count);
    apply_cio_tunables(atc_idx);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    udelay(100);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
    udelay(1);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
    udelay(1);
    cclear(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
    cset(ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
    udelay(1);
    cset(AUS_COMMON_SHIM_BLK_BIAS, AUS_COMMON_SHIM_BGBIAS_OV);
    udelay(15);
    if (poll32(atc.core + AUS_COMMON_DIG_RCAL1, AUS_COMMON_DIG_RCAL1_DONE,
               AUS_COMMON_DIG_RCAL1_DONE, 100000))
        return -1;
    /* All lanes in USB4 mode (ACIOPHY_LANE_MODE_USB4 == 0). */
    cmask(ACIOPHY_LANE_MODE_T8122,
          ACIOPHY_LANE_MODE_RX0 | ACIOPHY_LANE_MODE_TX0 |
          ACIOPHY_LANE_MODE_RX1 | ACIOPHY_LANE_MODE_TX1, 0);
    int flip = 0;
    int pd_idx = atc_idx == 0 ? 0 : (atc_idx == 1 ? 1 : 2);
    int have_orient = atc_idx == 2 ? 0 : (bsp_usbpd_orientation(pd_idx, &flip) == 0);
    cmask(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_PROTOCOL,
          FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL,
                     (have_orient && flip) ? 1u : 0u));
    cclear(ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
    cmask(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_SINGLE_PMA, 0);
    cclear(ACIOPHY_CROSSBAR_T8122, ACIOPHY_CROSSBAR_DP_BOTH_PMA);
    cset(ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    int pr = usb4 ? atc_ph_usb4() : atc_ph_dummy();
    if (pr != 0) {
        printf("ATC%u: pipehandler USB4/TBT setup failed\n", (unsigned)atc_idx);
        return -1;
    }
    atc.mode = target_mode;
    atc.initialized = 1;
    printf("ATC%u: USB4/TB PHY initialized (pipehandler=%s)\n",
           (unsigned)atc_idx, usb4 ? "USB4" : "TBT-dummy");
    return 0;
}

int atc_dp_init(void) {
    return atc_dp_init_idx(3);
}

int atc_dp_ready(void) {
    return atc_dp_idx >= 0 && atc_states[atc_dp_idx].initialized;
}
