/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple M4 (T8132) DWC3 + ATC PHY host take-over for the fixed host-only
 * controller (dwc3_2 / atcphy2 at 0x412280000 / 0x413000000), whose root
 * port feeds Apple's on-board USB2/USB3 Gen2 hub pair.
 *
 * Sequence follows Linux dwc3-apple + phy-apple-atc for the fixed USB3
 * host controller: bring up the USB2 PHY in host mode, reset the DWC3 core,
 * apply Apple CIO timing, switch PRTCAP to host, configure the swapped
 * USB3 lanes and connect the USB3 pipehandler. xHCI then owns the ring
 * state machine in xhci.c.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/mmio.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <bsp/dwc3.h>
#include "atc_usb_tunables.h"
#include "atc_j604_cio_tunables.h"

/* DWC3 core registers */
#define DWC3_GCTL             0xc110u
#define DWC3_GSNPSID          0xc120u
#define DWC3_GUSB2PHYCFG(n)   (0xc200u + (n) * 4u)
#define DWC3_GUSB3PIPECTL(n)  (0xc2c0u + (n) * 4u)
#define DWC3_DCTL             0xc704u
#define DWC3_DSTS             0xc70cu

#define GCTL_CORESOFTRESET    (1u << 11)
#define GCTL_PRTCAP_MASK      (3u << 12)
#define GCTL_PRTCAP_HOST      (1u << 12)
#define GCTL_SCALEDOWN_MASK   (3u << 4)
#define GCTL_DISSCRAMBLE      (1u << 3)
#define GUSB2PHYCFG_SUSPHY    (1u << 6)
#define GUSB2PHYCFG_ENBLSLPM  (1u << 8)
#define GUSB2PHYCFG_PHYSOFTRST (1u << 31)
#define GUSB3PIPECTL_UX_EXIT_PX (1u << 27)
#define GUSB3PIPECTL_SUSPHY   (1u << 17)
#define GUSB3PIPECTL_PHYSOFTRST (1u << 31)
#define DCTL_CSFTRST          (1u << 30)
#define DCTL_RUN_STOP         (1u << 31)
#define DCTL_ULSTCHNGREQ_MASK (0xfu << 5)
#define DSTS_DEVCTRLHLT       (1u << 22)

/* Apple DWC3 vendor registers (0xcd00..) */
#define APPLE_DWC3_CIO_LFPS_OFFSET 0xcd38u
#define APPLE_DWC3_CIO_BW_NGT_OFFSET 0xcd3cu
#define APPLE_DWC3_CIO_LINK_TIMER 0xcd40u
#define APPLE_CIO_LFPS_VALUE  0x0f800f80u
#define APPLE_CIO_BW_VALUE    0x0fc00fc0u

/* DWC3 Apple vendor block (reg "dwc3-apple" at core + 0xcd00). */
#define APPLE_DWC3_BLOCK_OFF  0xcd00u

/* ADT usb-drd2 tunable_DRD_USB31_GBL_DEFAULT + tunable_DRD_USB31_GBL_HOST */
static const struct m4_atc_tunable m4_dwc3_apple_tun_host[] = {
    { 0x64, 0x2, 0x0 },
    { 0x4, 0x1ef00, 0x2f00 },
    { 0x1c, 0x100, 0x0 },
    { 0x2c, 0xa07ff, 0x800c8 },
    { 0x100, 0x2000100, 0x2000100 },
    { 0x504, 0x1000, 0x0 },
    { 0x528, 0xff0000ff, 0x6000006 },
    { 0x52c, 0xff0000ff, 0x8000008 },
    { 0x538, 0x800, 0x800 },
    { 0x580, 0xffffffff, 0x6f000006 },
};

/* PMGR power states for the front USB controller (atc2). T8132 splits the
 * PMGR register windows: atc2_common lives in power-management@380700000,
 * while atc2_usb_aon/atc2_usb live in power-management@388280000. */
#define PMGR0_PHYS            0x380700000ULL
#define PMGR0_SIZE            0x14000u
#define PMGR0_VA              0x53800000ULL
#define PMGR2_PHYS            0x388280000ULL
#define PMGR2_SIZE            0x4000u
#define PMGR2_VA              0x53d00000ULL
#define PMGR_PS_TARGET        0xfu
#define PMGR_PS_ACTUAL_SHIFT  4
#define PMGR_PS_ACTUAL_MASK   0xfu
#define PMGR_WAS_PWRGATED     (1u << 8)
#define PMGR_WAS_CLKGATED     (1u << 9)
#define PMGR_PS_AUTO          (0xfu << 24)
#define PMGR_AUTO_ENABLE      (1u << 28)
#define PMGR_ATC0_COMMON_OFF  0x378u
#define PMGR_ATC0_USB_AON_OFF 0xb0u
#define PMGR_ATC0_USB_OFF     0xc0u
#define PMGR_ATC1_COMMON_OFF  0x428u
#define PMGR_ATC1_USB_AON_OFF 0xb8u
#define PMGR_ATC1_USB_OFF     0xc8u
#define PMGR_ATC2_COMMON_OFF  0x450u
#define PMGR_ATC2_USB_AON_OFF 0xd0u
#define PMGR_ATC2_USB_OFF     0xe0u
#define PMGR_ATC3_COMMON_OFF  0x480u
#define PMGR_ATC3_USB_AON_OFF 0xd8u
#define PMGR_ATC3_USB_OFF     0xe8u

struct m4_atc_hw {
    uint64_t core_phys;
    uint64_t usb2phy_phys;
    uint64_t pipe_phys;
    uint64_t axi2af_phys;
    uint64_t va_base;
    uint16_t pmgr_common;
    uint16_t pmgr_usb_aon;
    uint16_t pmgr_usb;
};

static const struct m4_atc_hw m4_atc_hw[4] = {
    [0] = { 0x403000000ULL, 0x402a90000ULL, 0x402a84000ULL, 0x400000000ULL,
            0x56000000ULL, PMGR_ATC0_COMMON_OFF, PMGR_ATC0_USB_AON_OFF, PMGR_ATC0_USB_OFF },
    [1] = { 0x40b000000ULL, 0x40aa90000ULL, 0x40aa84000ULL, 0x408000000ULL,
            0x56400000ULL, PMGR_ATC1_COMMON_OFF, PMGR_ATC1_USB_AON_OFF, PMGR_ATC1_USB_OFF },
    [2] = { 0x413000000ULL, 0x412a90000ULL, 0x412a84000ULL, 0x410000000ULL,
            0x53200000ULL, PMGR_ATC2_COMMON_OFF, PMGR_ATC2_USB_AON_OFF, PMGR_ATC2_USB_OFF },
    [3] = { 0x41b000000ULL, 0x41aa90000ULL, 0x41aa84000ULL, 0x418000000ULL,
            0x56800000ULL, PMGR_ATC3_COMMON_OFF, PMGR_ATC3_USB_AON_OFF, PMGR_ATC3_USB_OFF },
};

#define ATC_CORE_SIZE         0x4c000u
#define ATC_USB2PHY_SIZE      0x4000u
#define ATC_PIPEHANDLER_SIZE  0x4000u
#define ATC_AXI2AF_SIZE       0x8000u

#define ACIOPHY_CFG0          0x08u
#define ACIOPHY_CFG0_COMMON_BIG      (1u << 0)
#define ACIOPHY_CFG0_COMMON_BIG_OV   (1u << 1)
#define ACIOPHY_CFG0_COMMON_SMALL    (1u << 2)
#define ACIOPHY_CFG0_COMMON_SMALL_OV (1u << 3)
#define ACIOPHY_CFG0_COMMON_CLAMP    (1u << 4)
#define ACIOPHY_CFG0_COMMON_CLAMP_OV (1u << 5)
#define AUS_COMMON_SHIM_BIAS  0x0a00u
#define AUS_COMMON_SHIM_BGBIAS_OV (1u << 1)

#define ACIOPHY_LANE_MODE     0x60u
#define LANE_RX0_MASK         (7u << 0)
#define LANE_TX0_MASK         (7u << 3)
#define LANE_RX1_MASK         (7u << 6)
#define LANE_TX1_MASK         (7u << 9)
#define LANE_USB3             1u
#define LANE_DP               2u

#define ACIOPHY_CROSSBAR      0x64u
#define CROSSBAR_PROTOCOL_MASK (0x1fu << 0)
#define CROSSBAR_PROTOCOL_USB3_DP      0x10u
#define CROSSBAR_PROTOCOL_USB3_DP_SWAP 0x11u
#define CROSSBAR_SINGLE_PMA_MASK (0xfffu << 5)
#define CROSSBAR_SINGLE_PMA_008  0x008u
#define CROSSBAR_BOTH_PMA       (1u << 17)

#define ACIOPHY_TOP_BIST_CIOPHY_CFG1 0x84u
#define BIST_CIOPHY_CFG1_CLK_EN  (1u << 27)
#define BIST_CIOPHY_CFG1_BIST_EN (1u << 28)
#define ACIOPHY_TOP_BIST_OV_CFG 0x8cu
#define BIST_OV_CFG_LN0_RESET_N_OV (1u << 13)
#define BIST_OV_CFG_LN0_PWR_DOWN_OV (1u << 25)
#define ACIOPHY_TOP_BIST_READ_CTRL 0x90u
#define BIST_READ_CTRL_LN0_PHY_STATUS_RE (1u << 2)
#define ACIOPHY_TOP_PHY_STAT 0x9cu
#define TOP_PHY_STAT_LN0_UNK0 (1u << 0)
#define TOP_PHY_STAT_LN0_UNK23 (1u << 23)
#define ACIOPHY_TOP_BIST_PHY_CFG0 0xa8u
#define BIST_PHY_CFG0_LN0_RESET_N (1u << 0)
#define ACIOPHY_TOP_BIST_PHY_CFG1 0xacu
#define BIST_PHY_CFG1_LN0_PWR_DOWN (0xfu << 10)

#define ATCPHY_POWER_CTRL     0x20000u
#define ATCPHY_POWER_STAT     0x20004u
#define ATCPHY_POWER_SLEEP_SMALL (1u << 0)
#define ATCPHY_POWER_SLEEP_BIG   (1u << 1)
#define ATCPHY_POWER_CLAMP_EN    (1u << 2)
#define ATCPHY_POWER_APB_RESET_N (1u << 3)
#define ATCPHY_POWER_PHY_RESET_N (1u << 4)
#define ATCPHY_MISC           0x20008u
#define ATCPHY_MISC_RESET_N   (1u << 0)
#define ATCPHY_MISC_LANE_SWAP (1u << 2)

#define USB2PHY_USBCTL        0x00u
#define USB2PHY_USBCTL_RUN    2u
#define USB2PHY_USBCTL_ISOLATION 4u
#define USB2PHY_CTL           0x04u
#define USB2PHY_CTL_RESET     (1u << 0)
#define USB2PHY_CTL_PORT_RESET (1u << 1)
#define USB2PHY_CTL_APB_RESET_N (1u << 2)
#define USB2PHY_CTL_SIDDQ     (1u << 3)
#define USB2PHY_SIG           0x08u
#define USB2PHY_SIG_VBUSDET_FORCE_VAL (1u << 0)
#define USB2PHY_SIG_VBUSDET_FORCE_EN  (1u << 1)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL (1u << 2)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_EN  (1u << 3)
#define USB2PHY_SIG_HOST      (7u << 12)
#define USB2PHY_SIG_FORCE     (USB2PHY_SIG_VBUSDET_FORCE_VAL | \
        USB2PHY_SIG_VBUSDET_FORCE_EN | USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | \
        USB2PHY_SIG_VBUSVLDEXT_FORCE_EN)
#define USB2PHY_MISCTUNE      0x1cu
#define USB2PHY_APBCLK_GATE_OFF (1u << 29)
#define USB2PHY_REFCLK_GATE_OFF (1u << 30)

#define PIPEHANDLER_OVERRIDE        0x00u
#define PIPEHANDLER_OVERRIDE_RXVALID  (1u << 0)
#define PIPEHANDLER_OVERRIDE_RXDETECT (1u << 2)
#define PIPEHANDLER_OVERRIDE_VALUES 0x04u
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 (1u << 1)
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT1 (1u << 2)
#define PIPEHANDLER_MUX_CTRL        0x0cu
#define PIPEHANDLER_MUX_CTRL_CLK    (7u << 3)
#define PIPEHANDLER_MUX_CTRL_DATA   (7u << 0)
#define PIPEHANDLER_MUX_CLK_OFF     0u
#define PIPEHANDLER_MUX_CLK_USB3    1u
#define PIPEHANDLER_MUX_CLK_DUMMY   4u
#define PIPEHANDLER_MUX_DATA_USB3   0u
#define PIPEHANDLER_MUX_DATA_DUMMY  2u
#define PIPEHANDLER_LOCK_REQ        0x10u
#define PIPEHANDLER_LOCK_ACK        0x14u
#define PIPEHANDLER_LOCK_EN         (1u << 0)
#define PIPEHANDLER_AON_GEN         0x1cu
#define PIPEHANDLER_AON_FORCE_CLAMP_EN (1u << 4)
#define PIPEHANDLER_AON_DWC3_RESET_N   (1u << 0)
#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20u
#define PIPEHANDLER_NATIVE_POWER_DOWN (0xfu << 0)
#define PIPEHANDLER_NATIVE_RESET      (1u << 12)
#define PIPEHANDLER_T8122_44          0x44u
#define PIPEHANDLER_T8122_44_BIT2     (1u << 2)

/* T8122 (version 1) USB3 pipe/PHY handshake block inside ATC core.
 * The 0x29000 block belongs to the version-2 (T6040) branch in Linux. */
#define ATC_T8122_PIPE_BASE           0x17000u
#define ATC_T8122_PIPE_STAT           (ATC_T8122_PIPE_BASE + 0x00u)
#define ATC_T8122_PIPE_CTRL           (ATC_T8122_PIPE_BASE + 0x04u)
#define ATC_T8122_PIPE_STAT2          (ATC_T8122_PIPE_BASE + 0x80u)
#define ATC_T8122_PIPE_IDX            (ATC_T8122_PIPE_BASE + 0x88u)
#define ATC_T8122_PIPE_DATA           (ATC_T8122_PIPE_BASE + 0x8cu)
#define ATC_T8122_PIPE_REQ            (1u << 2)
#define ATC_T8122_PIPE_CTRL_BIT      (1u << 2)
#define ATC_T8122_PIPE_DONE          (1u << 7)

static volatile uint8_t* _core;
static volatile uint8_t* _usb2phy;
static volatile uint8_t* _pipe;
static volatile uint8_t* _axi2af;

static inline uint32_t rd(volatile uint8_t* b, uint32_t off) {
    return *(volatile uint32_t*)(b + off);
}
static inline void wr(volatile uint8_t* b, uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(b + off) = v;
}
static inline void setb(volatile uint8_t* b, uint32_t off, uint32_t v) {
    wr(b, off, rd(b, off) | v);
}
static inline void clrb(volatile uint8_t* b, uint32_t off, uint32_t v) {
    wr(b, off, rd(b, off) & ~v);
}
static inline void maskb(volatile uint8_t* b, uint32_t off, uint32_t mask, uint32_t v) {
    wr(b, off, (rd(b, off) & ~mask) | (v & mask));
}

static int pmgr_domain_on(ewokos_addr_t va, uint32_t off, const char* name) {
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(va + off);
    uint32_t v = *r;
    v &= ~(PMGR_AUTO_ENABLE | PMGR_WAS_PWRGATED |
            PMGR_WAS_CLKGATED | PMGR_PS_TARGET);
    v |= PMGR_PS_TARGET;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t i = 0; i < 1000; i++) {
        if (((*r >> PMGR_PS_ACTUAL_SHIFT) & PMGR_PS_ACTUAL_MASK) == PMGR_PS_TARGET)
            return 0;
        usleep(100);
    }
    slog("pmgr: %s power-on timeout reg=%08x\n", name, *r);
    return -1;
}

static bool _pmgr_mapped;
static int _active_atc_idx = 2;

static int atc_power_enable_idx(int idx) {
    if (idx < 0 || idx >= 4)
        return -1;
    if (!_pmgr_mapped) {
        if (syscall3(SYS_MEM_MAP, PMGR0_VA, PMGR0_PHYS, PMGR0_SIZE) != PMGR0_VA ||
                syscall3(SYS_MEM_MAP, PMGR2_VA, PMGR2_PHYS, PMGR2_SIZE) != PMGR2_VA) {
            slog("pmgr: map failed\n");
            return -1;
        }
        _pmgr_mapped = true;
    }
    const struct m4_atc_hw* hw = &m4_atc_hw[idx];
    if (pmgr_domain_on(PMGR0_VA, hw->pmgr_common, "atc_common") != 0 ||
            pmgr_domain_on(PMGR2_VA, hw->pmgr_usb_aon, "atc_usb_aon") != 0 ||
            pmgr_domain_on(PMGR2_VA, hw->pmgr_usb, "atc_usb") != 0)
        return -1;
    _active_atc_idx = idx;
    return 0;
}

int dwc3_atc_power_enable(int idx) {
    return atc_power_enable_idx(idx);
}

int dwc3_m4_power_enable(void) {
    return atc_power_enable_idx(2);
}

static int pollb(volatile uint8_t* b, uint32_t off, uint32_t mask,
        uint32_t val, uint32_t timeout_ms) {
    for (uint32_t i = 0; i < timeout_ms * 100u; i++) {
        if ((rd(b, off) & mask) == val)
            return 0;
        usleep(10);
    }
    return -1;
}

static void apply_tunables(volatile uint8_t* base,
        const struct m4_atc_tunable* t, unsigned int n) {
    for (unsigned int i = 0; i < n; i++)
        maskb(base, t[i].offset, t[i].mask, t[i].value);
}

static void usb2_power_off(void) {
    wr(_usb2phy, USB2PHY_USBCTL, USB2PHY_USBCTL_ISOLATION);
    usleep(10);
    setb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    usleep(10);
    setb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    usleep(10);
    setb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_RESET);
    usleep(10);
    clrb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    usleep(10);
    setb(_usb2phy, USB2PHY_MISCTUNE,
            USB2PHY_APBCLK_GATE_OFF | USB2PHY_REFCLK_GATE_OFF);
}

static void usb2_set_host(void) {
    setb(_usb2phy, USB2PHY_SIG, USB2PHY_SIG_HOST);
}

static void usb2_power_on(void) {
    setb(_usb2phy, USB2PHY_SIG, USB2PHY_SIG_FORCE);
    usleep(10);
    clrb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
    usleep(10);
    clrb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_RESET);
    usleep(10);
    clrb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
    usleep(10);
    setb(_usb2phy, USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
    usleep(10);
    clrb(_usb2phy, USB2PHY_MISCTUNE,
            USB2PHY_APBCLK_GATE_OFF | USB2PHY_REFCLK_GATE_OFF);
    wr(_usb2phy, USB2PHY_USBCTL, USB2PHY_USBCTL_RUN);
}


static void atc_pipehandler_dummy(void) {
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
            PIPEHANDLER_MUX_CLK_OFF << 3);
    usleep(10);
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DATA,
            PIPEHANDLER_MUX_DATA_DUMMY);
    usleep(10);
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
            PIPEHANDLER_MUX_CLK_DUMMY << 3);
    usleep(10);
}

static int atc_power_on(void) {
    usb2_power_on();
    setb(_core, ATCPHY_MISC, ATCPHY_MISC_RESET_N);
    setb(_core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
    if (pollb(_core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_SMALL,
              ATCPHY_POWER_SLEEP_SMALL, 100) != 0) {
        slog("atc: wakeup small timeout\n");
        return -1;
    }
    setb(_core, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
    if (pollb(_core, ATCPHY_POWER_STAT, ATCPHY_POWER_SLEEP_BIG,
              ATCPHY_POWER_SLEEP_BIG, 100) != 0) {
        slog("atc: wakeup big timeout\n");
        return -1;
    }
    clrb(_core, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
    setb(_core, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);
    return 0;
}

static void atc_configure_lanes(bool swapped) {
    uint32_t lane0 = swapped ? LANE_DP : LANE_USB3;
    uint32_t lane1 = swapped ? LANE_USB3 : LANE_DP;
    maskb(_core, ACIOPHY_LANE_MODE,
            LANE_RX0_MASK | LANE_TX0_MASK | LANE_RX1_MASK | LANE_TX1_MASK,
            (lane0 << 0) | (lane0 << 3) | (lane1 << 6) | (lane1 << 9));
    if (swapped)
        setb(_core, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
    else
        clrb(_core, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
    maskb(_core, ACIOPHY_CROSSBAR,
            CROSSBAR_PROTOCOL_MASK | CROSSBAR_SINGLE_PMA_MASK | CROSSBAR_BOTH_PMA,
            (swapped ? CROSSBAR_PROTOCOL_USB3_DP_SWAP : CROSSBAR_PROTOCOL_USB3_DP) |
            (CROSSBAR_SINGLE_PMA_008 << 5));
}

static void atc_j604_apply_cio(int phase, int lane) {
    const struct m4_atc_tunable* t = 0;
    unsigned int n = 0;
    /* phase 0: cio-common, 1: cio-lane, 2: cio-post */
    if (_active_atc_idx == 0) {
        if (phase == 0) { t = m4_atc_j604_cio0_common; n = m4_atc_j604_cio0_common_count; }
        else if (phase == 1 && lane == 0) { t = m4_atc_j604_cio0_lane0; n = m4_atc_j604_cio0_lane0_count; }
        else if (phase == 1) { t = m4_atc_j604_cio0_lane1; n = m4_atc_j604_cio0_lane1_count; }
        else { t = m4_atc_j604_cio0_post; n = m4_atc_j604_cio0_post_count; }
    } else if (_active_atc_idx == 1) {
        if (phase == 0) { t = m4_atc_j604_cio1_common; n = m4_atc_j604_cio1_common_count; }
        else if (phase == 1 && lane == 0) { t = m4_atc_j604_cio1_lane0; n = m4_atc_j604_cio1_lane0_count; }
        else if (phase == 1) { t = m4_atc_j604_cio1_lane1; n = m4_atc_j604_cio1_lane1_count; }
        else { t = m4_atc_j604_cio1_post; n = m4_atc_j604_cio1_post_count; }
    } else if (_active_atc_idx == 3) {
        if (phase == 0) { t = m4_atc_j604_cio3_common; n = m4_atc_j604_cio3_common_count; }
        else if (phase == 1 && lane == 0) { t = m4_atc_j604_cio3_lane0; n = m4_atc_j604_cio3_lane0_count; }
        else if (phase == 1) { t = m4_atc_j604_cio3_lane1; n = m4_atc_j604_cio3_lane1_count; }
        else { t = m4_atc_j604_cio3_post; n = m4_atc_j604_cio3_post_count; }
    }
    if (t && n)
        apply_tunables(_core, t, n);
}

static int atc_usb3_power_on(int swap_override) {
    if (atc_power_on() != 0)
        return -1;
    bool swapped;
    if (swap_override < 0)
        swapped = (rd(_core, ATCPHY_MISC) & ATCPHY_MISC_LANE_SWAP) != 0;
    else
        swapped = swap_override != 0;

    int j604 = _active_atc_idx == 0 || _active_atc_idx == 1 ||
            _active_atc_idx == 3;
    apply_tunables(_axi2af, m4_atc_tun_axi2af, m4_atc_tun_axi2af_count);
    apply_tunables(_core, m4_atc_tun_common_b, m4_atc_tun_common_b_count);
    if (j604)
        atc_j604_apply_cio(0, 0);
    if (swapped) {
        apply_tunables(_core, m4_atc_tun_lane1_usb, m4_atc_tun_lane1_usb_count);
        if (j604)
            atc_j604_apply_cio(1, 0);
        else
            apply_tunables(_core, m4_atc_tun_lane0_cio, m4_atc_tun_lane0_cio_count);
    } else {
        apply_tunables(_core, m4_atc_tun_lane0_usb, m4_atc_tun_lane0_usb_count);
        if (j604)
            atc_j604_apply_cio(1, 1);
        else
            apply_tunables(_core, m4_atc_tun_lane1_cio, m4_atc_tun_lane1_cio_count);
    }
    if (j604)
        atc_j604_apply_cio(2, 0);

    setb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
    usleep(10);
    setb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
    usleep(10);
    setb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
    usleep(10);
    setb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
    usleep(10);
    clrb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
    usleep(10);
    setb(_core, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
    usleep(10);
    setb(_core, AUS_COMMON_SHIM_BIAS, AUS_COMMON_SHIM_BGBIAS_OV);
    usleep(10);

    atc_configure_lanes(swapped);
    setb(_core, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
    if (pollb(_core, 0x804, 1u, 1u, 100) != 0) {
        slog("atc: RCAL timeout\n");
        return -1;
    }
    slog("atc: powered lane_swap=%d\n", swapped ? 1 : 0);
    return 0;
}

static int pipe_lock(void) {
    if (rd(_pipe, PIPEHANDLER_LOCK_REQ) & PIPEHANDLER_LOCK_EN) {
        slog("atc: pipehandler already locked\n");
        return 0;
    }
    setb(_pipe, PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
    if (pollb(_pipe, PIPEHANDLER_LOCK_ACK, PIPEHANDLER_LOCK_EN,
              PIPEHANDLER_LOCK_EN, 10) != 0) {
        clrb(_pipe, PIPEHANDLER_LOCK_REQ, 1u);
        slog("atc: pipehandler lock timeout\n");
        return -1;
    }
    return 0;
}

static int pipe_unlock(void) {
    clrb(_pipe, PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
    if (pollb(_pipe, PIPEHANDLER_LOCK_ACK, PIPEHANDLER_LOCK_EN, 0, 10) != 0) {
        slog("atc: pipehandler unlock timeout\n");
        return -1;
    }
    return 0;
}

static int atc_t8122_pipe_wait_set(uint32_t off, uint32_t mask)
{
    return pollb(_core, off, mask, mask, 100);
}

static int atc_t8122_pipe_wait_clear(uint32_t off, uint32_t mask)
{
    return pollb(_core, off, mask, 0, 100);
}

static int atc_t8122_host_phy_seq(void)
{
    /* Linux atcphy_configure_pipehandler_usb3_host_t8122(): T8122 uses the
     * core 0x29000 handshake block instead of the T8103 0x17000/BIST path. */
    setb(_core, ATC_T8122_PIPE_STAT, 1u);
    wr(_core, ATC_T8122_PIPE_IDX, 0x04100000u);
    wr(_core, ATC_T8122_PIPE_DATA, 0x220u);
    setb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    usleep(10);
    if (atc_t8122_pipe_wait_set(ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ) != 0)
        return -1;
    clrb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    usleep(10);
    if (atc_t8122_pipe_wait_clear(ATC_T8122_PIPE_STAT2, ATC_T8122_PIPE_DONE) != 0)
        return -1;
    setb(_core, ATC_T8122_PIPE_CTRL, ATC_T8122_PIPE_CTRL_BIT);
    usleep(10);
    clrb(_core, ATC_T8122_PIPE_CTRL, ATC_T8122_PIPE_CTRL_BIT);
    usleep(10);
    setb(_core, ATC_T8122_PIPE_IDX, 0x06000000u);
    usleep(10);
    setb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    usleep(10);
    if (atc_t8122_pipe_wait_set(ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ) != 0)
        return -1;
    clrb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    usleep(10);
    if (atc_t8122_pipe_wait_clear(ATC_T8122_PIPE_STAT2, ATC_T8122_PIPE_DONE) != 0)
        return -1;
    setb(_core, ATC_T8122_PIPE_CTRL, ATC_T8122_PIPE_CTRL_BIT);
    usleep(10);
    clrb(_core, ATC_T8122_PIPE_CTRL, ATC_T8122_PIPE_CTRL_BIT);
    usleep(10);
    /* atcphy_clear_nonselected_phy_reset() */
    maskb(_pipe, PIPEHANDLER_NONSELECTED_OVERRIDE, 0xfu, 3u);
    clrb(_pipe, PIPEHANDLER_NONSELECTED_OVERRIDE, PIPEHANDLER_NATIVE_RESET);
    clrb(_core, ATC_T8122_PIPE_DATA, 0x220u);
    usleep(10);
    setb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    usleep(10);
    if (atc_t8122_pipe_wait_set(ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ) != 0)
        return -1;
    clrb(_core, ATC_T8122_PIPE_STAT, ATC_T8122_PIPE_REQ);
    clrb(_core, ATC_T8122_PIPE_STAT, 1u);
    return 0;
}

static int atc_pipehandler_usb3_host(void) {
    if (rd(_pipe, PIPEHANDLER_LOCK_ACK) & PIPEHANDLER_LOCK_EN) {
        if (pipe_unlock() != 0)
            return -1;
    }
    clrb(_pipe, PIPEHANDLER_OVERRIDE_VALUES,
            PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
    setb(_pipe, PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
    setb(_pipe, PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
    if (pipe_lock() != 0)
        return -1;
    if (atc_t8122_host_phy_seq() != 0) {
        slog("atc: T8122 pipe sequence timeout\n");
        (void)pipe_unlock();
        return -1;
    }
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
            PIPEHANDLER_MUX_CLK_OFF << 3);
    usleep(10);
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DATA,
            PIPEHANDLER_MUX_DATA_USB3);
    usleep(10);
    maskb(_pipe, PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
            PIPEHANDLER_MUX_CLK_USB3 << 3);
    usleep(10);
    clrb(_pipe, PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
    clrb(_pipe, PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);
    return pipe_unlock();
}

static int map_phy(void) {
    const struct m4_atc_hw* hw = &m4_atc_hw[_active_atc_idx];
    ewokos_addr_t core_va = hw->va_base;
    ewokos_addr_t usb2_va = hw->va_base + 0x100000u;
    ewokos_addr_t pipe_va = hw->va_base + 0x200000u;
    ewokos_addr_t axi2af_va = hw->va_base + 0x300000u;
    if (syscall3(SYS_MEM_MAP, core_va, hw->core_phys, ATC_CORE_SIZE) != core_va ||
            syscall3(SYS_MEM_MAP, usb2_va, hw->usb2phy_phys, ATC_USB2PHY_SIZE) != usb2_va ||
            syscall3(SYS_MEM_MAP, pipe_va, hw->pipe_phys,
                     ATC_PIPEHANDLER_SIZE) != pipe_va ||
            syscall3(SYS_MEM_MAP, axi2af_va, hw->axi2af_phys, ATC_AXI2AF_SIZE) != axi2af_va) {
        slog("dwc3: ATC%d register map failed\n", _active_atc_idx);
        return -1;
    }
    _core = (volatile uint8_t*)(uintptr_t)core_va;
    _usb2phy = (volatile uint8_t*)(uintptr_t)usb2_va;
    _pipe = (volatile uint8_t*)(uintptr_t)pipe_va;
    _axi2af = (volatile uint8_t*)(uintptr_t)axi2af_va;
    return 0;
}

static void dwc3_apple_setup_cio(ewokos_addr_t base) {
    put32(base + APPLE_DWC3_CIO_LFPS_OFFSET, APPLE_CIO_LFPS_VALUE);
    put32(base + APPLE_DWC3_CIO_BW_NGT_OFFSET, APPLE_CIO_BW_VALUE);
    uint32_t v = get32(base + APPLE_DWC3_CIO_LINK_TIMER);
    v &= ~((0xffu << 16) | (0xffu << 8) | 0xffu);
    v |= (0x14u << 16) | (0x0au << 8) | 0x10u;
    put32(base + APPLE_DWC3_CIO_LINK_TIMER, v);
}

static int dwc3_host_prepare_atc_mode(int atc_idx, int id, ewokos_addr_t base,
        int swap, bool usb2_only) {
    _active_atc_idx = atc_idx;
    if (atc_power_enable_idx(atc_idx) != 0) {
        slog("dwc3[%d]: ATC%d power enable failed\n", id, atc_idx);
        return -1;
    }
    uint32_t snpsid = get32(base + DWC3_GSNPSID);
    uint32_t ip = snpsid >> 16;
    if (ip != 0x5533u && ip != 0x3331u && ip != 0x3332u) {
        slog("dwc3[%d]: invalid core id=%08x base=%llx\n", id, snpsid,
                (unsigned long long)base);
        return -1;
    }
    slog("dwc3: base=%llx id=%08x\n", (unsigned long long)base, snpsid);

    if (map_phy() != 0)
        return -1;

    /* Mirror Linux dwc3-apple + atcphy reset_assert/deassert ordering:
     * assert DWC3 reset, configure dummy pipehandler and power USB2 off;
     * then power USB2 on in host mode and release DWC3 reset.  Keep the ATC
     * core powered (Linux only cycles USB2 here) so the pipe clock is alive
     * for DCTL.CSFTRST. */
    clrb(_pipe, PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_DWC3_RESET_N);
    setb(_pipe, PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_FORCE_CLAMP_EN);
    atc_pipehandler_dummy();
    usb2_power_off();
    usb2_power_on();
    usb2_set_host();
    clrb(_pipe, PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_FORCE_CLAMP_EN);
    setb(_pipe, PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_DWC3_RESET_N);
    usleep(10000);

    /* Stop any firmware gadget DMA and soft-reset the DWC3 core. */
    uint32_t dctl = get32(base + DWC3_DCTL);
    if (dctl & DCTL_RUN_STOP) {
        put32(base + DWC3_DCTL, dctl & ~DCTL_RUN_STOP);
        for (uint32_t i = 0; i < 5000; i++) {
            if (get32(base + DWC3_DSTS) & DSTS_DEVCTRLHLT)
                break;
            usleep(100);
        }
    }
    uint32_t ctl = get32(base + DWC3_DCTL);
    ctl &= ~(DCTL_RUN_STOP | DCTL_ULSTCHNGREQ_MASK);
    ctl |= DCTL_CSFTRST;
    put32(base + DWC3_DCTL, ctl);
    if (pollb((volatile uint8_t*)(uintptr_t)base, DWC3_DCTL,
              DCTL_CSFTRST, 0, 1000) != 0) {
        slog("dwc3: DCTL.CSFTRST timeout ctl=%08x now=%08x dsts=%08x\n",
                ctl, get32(base + DWC3_DCTL), get32(base + DWC3_DSTS));
        return -1;
    }
    put32(base + DWC3_GCTL, get32(base + DWC3_GCTL) | GCTL_CORESOFTRESET);
    put32(base + DWC3_GUSB3PIPECTL(0),
            get32(base + DWC3_GUSB3PIPECTL(0)) | GUSB3PIPECTL_PHYSOFTRST);
    put32(base + DWC3_GUSB2PHYCFG(0),
            get32(base + DWC3_GUSB2PHYCFG(0)) | GUSB2PHYCFG_PHYSOFTRST);
    usleep(100000);
    put32(base + DWC3_GUSB3PIPECTL(0),
            get32(base + DWC3_GUSB3PIPECTL(0)) & ~GUSB3PIPECTL_PHYSOFTRST);
    put32(base + DWC3_GUSB2PHYCFG(0),
            get32(base + DWC3_GUSB2PHYCFG(0)) & ~GUSB2PHYCFG_PHYSOFTRST);
    usleep(100000);
    put32(base + DWC3_GCTL, get32(base + DWC3_GCTL) & ~GCTL_CORESOFTRESET);
    usleep(100000);

    /* Core global config (Linux dwc3_core_setup_global_control/hs/ss setup) */
    uint32_t gctl = get32(base + DWC3_GCTL);
    gctl &= ~(GCTL_SCALEDOWN_MASK | GCTL_DISSCRAMBLE);
    put32(base + DWC3_GCTL, gctl);
    uint32_t phycfg = get32(base + DWC3_GUSB2PHYCFG(0));
    phycfg &= ~GUSB2PHYCFG_SUSPHY;
    phycfg |= GUSB2PHYCFG_ENBLSLPM;
    put32(base + DWC3_GUSB2PHYCFG(0), phycfg);
    uint32_t pipecfg = get32(base + DWC3_GUSB3PIPECTL(0));
    pipecfg &= ~(GUSB3PIPECTL_UX_EXIT_PX | GUSB3PIPECTL_SUSPHY);
    put32(base + DWC3_GUSB3PIPECTL(0), pipecfg);

    volatile uint8_t* apple = (volatile uint8_t*)(uintptr_t)(base + APPLE_DWC3_BLOCK_OFF);
    apply_tunables(apple, m4_dwc3_apple_tun_host,
            sizeof(m4_dwc3_apple_tun_host) / sizeof(m4_dwc3_apple_tun_host[0]));
    maskb(apple, 0x20u, 0xffu, 0x1bu); /* tunable_DRD_USB31_CFG_HOST */
    dwc3_apple_setup_cio(base);

    /* Switch PRTCAP to host, then enable SUSPHY as dwc3-apple requires. */
    gctl = get32(base + DWC3_GCTL);
    gctl &= ~GCTL_PRTCAP_MASK;
    gctl |= GCTL_PRTCAP_HOST;
    put32(base + DWC3_GCTL, gctl);
    setb((volatile uint8_t*)(uintptr_t)base, DWC3_GUSB2PHYCFG(0),
            GUSB2PHYCFG_SUSPHY);
    setb((volatile uint8_t*)(uintptr_t)base, DWC3_GUSB3PIPECTL(0),
            GUSB3PIPECTL_SUSPHY);

    if (usb2_only) {
        slog("dwc3: usb2-only host ready atc=%d gctl=%08x usb2=%08x\n",
                atc_idx, get32(base + DWC3_GCTL),
                get32(base + DWC3_GUSB2PHYCFG(0)));
        return 0;
    }

    /* atcphy2 is the fixed-lane-swap host-only PHY. */
    if (atc_usb3_power_on(swap) != 0) {
        slog("dwc3: ATC%d USB3 host power-on failed\n", atc_idx);
        return -1;
    }
    if (atc_pipehandler_usb3_host() != 0) {
        slog("dwc3: ATC%d pipehandler host connect failed\n", atc_idx);
        return -1;
    }

    slog("dwc3: host ready atc=%d gctl=%08x usb2=%08x usb3=%08x\n",
            atc_idx, get32(base + DWC3_GCTL), get32(base + DWC3_GUSB2PHYCFG(0)),
            get32(base + DWC3_GUSB3PIPECTL(0)));
    return 0;
}

int dwc3_host_prepare_atc(int atc_idx, int id, ewokos_addr_t base, int swap) {
    return dwc3_host_prepare_atc_mode(atc_idx, id, base, swap, false);
}

int dwc3_host_prepare_atc_usb2(int atc_idx, int id, ewokos_addr_t base) {
    return dwc3_host_prepare_atc_mode(atc_idx, id, base, 0, true);
}

int dwc3_host_prepare(int id, ewokos_addr_t base) {
    return dwc3_host_prepare_atc(2, id, base, -1);
}
