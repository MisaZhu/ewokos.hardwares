#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <bsp/bsp_pcie.h>
#include <bsp/bsp_bpmp.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <orin_net.h>

/*
 * Tegra234 PCIe root-complex bring-up + enumeration (C1 WiFi / C8 Ethernet).
 *
 * Cold-own mode: BPMP power/clock/reset + P2U PHY + appl/DBI config + LTSSM
 * link training, for when UEFI power-gated the controller after
 * ExitBootServices.  After the link is up, the DesignWare iATU is programmed
 * (core reset cleared UEFI's regions) so config space and BAR MMIO translate:
 *
 *  - outbound region 0: CFG0/CFG1, dynamically retargeted per BDF, maps the
 *    256KB config window (c->cfg, e.g. C8 0x2a000000) to config TLPs.  This is
 *    the non-ECAM path (dw_pcie_other_conf_map_bus): the config reg is NOT
 *    256MB-aligned so Linux does not use native ECAM here.
 *  - outbound region 1: MEM, maps the non-prefetchable MMIO window
 *    (CPU 0x3528000000 -> PCI 0x40000000 on C8) so BAR accesses reach the EP.
 *
 * Register layout from upstream pcie-designware.c / pcie-tegra194.c.
 */

static inline void barrier(void) {
    __asm__ volatile("dsb sy" ::: "memory");
}

static int map_window(uint64_t va, uint64_t phy, uint32_t size) {
    ewokos_addr_t ret = syscall3(SYS_MEM_MAP, (ewokos_addr_t)va,
            (ewokos_addr_t)phy, (ewokos_addr_t)size);
    return ret == (ewokos_addr_t)va ? 0 : -1;
}

typedef struct {
    uint64_t appl, cfg, atu, dbi, ecam;
    uint64_t p2u[4];
    uint32_t lanes;
    uint32_t clk_core, clk_aux;
    uint32_t reset_core, reset_apb;
    uint32_t pg;
    uint32_t ctl_num;   /* PCIe controller number for BPMP ctrl_state (C1=1,C4=4,C8=8) */
    uint32_t max_speed; /* LNKCTL2 target link speed cap, 0 = leave at hardware max */
    uint64_t mmio_pci, mmio_phy;
    uint32_t mmio_size;
} pcie_ctl_t;

static const pcie_ctl_t _ctl[ORIN_PCIE_CTL_COUNT] = {
    [ORIN_PCIE_CTL_C1] = {
        .appl = ORIN_PCIE_C1_APPL_PHY, .cfg = ORIN_PCIE_C1_CFG_PHY,
        .atu = ORIN_PCIE_C1_ATU_PHY, .dbi = ORIN_PCIE_C1_DBI_PHY,
        .ecam = ORIN_PCIE_C1_ECAM_PHY,
        .p2u = { ORIN_C1_P2U_PHY, 0 }, .lanes = 1,
        .clk_core = ORIN_C1_CLK_CORE, .clk_aux = ORIN_C1_CLK_MONITOR,
        .reset_core = ORIN_C1_RESET_CORE, .reset_apb = ORIN_C1_RESET_APB,
        .pg = ORIN_C1_PG, .ctl_num = 1,
        .mmio_pci = ORIN_PCIE_C1_MMIO_PCI, .mmio_phy = ORIN_PCIE_C1_MMIO_PHY,
        .mmio_size = ORIN_PCIE_C1_MMIO_SIZE,
    },
    [ORIN_PCIE_CTL_C4] = {
        .appl = ORIN_PCIE_C4_APPL_PHY, .cfg = ORIN_PCIE_C4_CFG_PHY,
        .atu = ORIN_PCIE_C4_ATU_PHY, .dbi = ORIN_PCIE_C4_DBI_PHY,
        .ecam = ORIN_PCIE_C4_ECAM_PHY,
        .p2u = { ORIN_C4_P2U0_PHY, ORIN_C4_P2U1_PHY,
                 ORIN_C4_P2U2_PHY, ORIN_C4_P2U3_PHY }, .lanes = 4,
        .clk_core = ORIN_C4_CLK_CORE, .clk_aux = ORIN_C4_CLK_MONITOR,
        .reset_core = ORIN_C4_RESET_CORE, .reset_apb = ORIN_C4_RESET_APB,
        .pg = ORIN_C4_PG, .ctl_num = 4,
        .max_speed = ORIN_C4_MAX_LINK_SPEED,
        .mmio_pci = ORIN_PCIE_C4_MMIO_PCI, .mmio_phy = ORIN_PCIE_C4_MMIO_PHY,
        .mmio_size = ORIN_PCIE_C4_MMIO_SIZE,
    },
    [ORIN_PCIE_CTL_C7] = {
        .appl = ORIN_PCIE_C7_APPL_PHY, .cfg = ORIN_PCIE_C7_CFG_PHY,
        .atu = ORIN_PCIE_C7_ATU_PHY, .dbi = ORIN_PCIE_C7_DBI_PHY,
        .ecam = ORIN_PCIE_C7_ECAM_PHY,
        .p2u = { ORIN_C7_P2U0_PHY, ORIN_C7_P2U1_PHY, 0, 0 }, .lanes = 2,
        .clk_core = ORIN_C7_CLK_CORE, .clk_aux = ORIN_C7_CLK_MONITOR,
        .reset_core = ORIN_C7_RESET_CORE, .reset_apb = ORIN_C7_RESET_APB,
        .pg = ORIN_C7_PG, .ctl_num = 7,
        .max_speed = ORIN_C7_MAX_LINK_SPEED,
        .mmio_pci = ORIN_PCIE_C7_MMIO_PCI, .mmio_phy = ORIN_PCIE_C7_MMIO_PHY,
        .mmio_size = ORIN_PCIE_C7_MMIO_SIZE,
    },
    [ORIN_PCIE_CTL_C8] = {
        .appl = ORIN_PCIE_C8_APPL_PHY, .cfg = ORIN_PCIE_C8_CFG_PHY,
        .atu = ORIN_PCIE_C8_ATU_PHY, .dbi = ORIN_PCIE_C8_DBI_PHY,
        .ecam = ORIN_PCIE_C8_ECAM_PHY,
        .p2u = { ORIN_C8_P2U0_PHY, ORIN_C8_P2U1_PHY, 0, 0 }, .lanes = 2,
        .clk_core = ORIN_C8_CLK_CORE, .clk_aux = ORIN_C8_CLK_M,
        .reset_core = ORIN_C8_RESET_CORE, .reset_apb = ORIN_C8_RESET_APB,
        .pg = ORIN_C8_PG, .ctl_num = 8,
        .mmio_pci = ORIN_PCIE_C8_MMIO_PCI, .mmio_phy = ORIN_PCIE_C8_MMIO_PHY,
        .mmio_size = ORIN_PCIE_C8_MMIO_SIZE,
    },
};

/* Translate a non-prefetchable PCI bus address to CPU physical through the
 * controller's MMIO range (tegra234.dtsi ranges).  C8: PCI 0x40000000 ->
 * CPU 0x3528000000; C1: PCI 0x40000000 -> CPU 0x20a8000000. */
static uint64_t bar_to_phys(int ctl, uint64_t bar_pci) {
    const pcie_ctl_t* c = &_ctl[ctl];
    if (bar_pci >= c->mmio_pci && bar_pci < c->mmio_pci + c->mmio_size)
        return bar_pci - c->mmio_pci + c->mmio_phy;
    return 0;
}

/* ================================================================== */
/* Cold-own root-complex bring-up (BPMP + P2U + appl/DBI + LTSSM).      */
/* Sequence from upstream pcie-tegra194.c / phy-tegra194-p2u.c.         */
/* ================================================================== */

#define APPL_VA   0x64000000ULL
#define DBI_VA    0x64100000ULL
#define ATU_VA    0x64200000ULL
#define CFG_VA    0x64300000ULL
#define P2U0_VA   0x64400000ULL
#define P2U1_VA   0x64410000ULL
#define P2U2_VA   0x64420000ULL
#define P2U3_VA   0x64430000ULL

/* Tegra PCIe appl registers */
#define APPL_PINMUX        0x000
#define APPL_CTRL          0x004
#define APPL_DEBUG         0x0d0
#define APPL_DM_TYPE       0x100
#define APPL_CFG_BASE_ADDR 0x104
#define APPL_IATU_DMA_BASE 0x108
#define APPL_CFG_MISC      0x110
#define APPL_SLCG_OVERRIDE 0x114
#define APPL_CTRL_LTSSM_EN (1u << 7)
#define APPL_PINMUX_PEX_RST (1u << 0)
#define APPL_PINMUX_CLKREQ_OVERRIDE_EN (1u << 2)
#define APPL_PINMUX_CLKREQ_OVERRIDE (1u << 3)
#define APPL_PINMUX_CLKREQ_DEFAULT_VALUE (1u << 13)
#define LTSSM_L0           0x11u
#define APPL_LINK_STATUS   0x0cc
#define APPL_RDLH_LINK_UP  (1u << 0)

/* DesignWare DBI registers */
#define DBI_PCI_COMMAND    0x004
#define DBI_BUS_NUM        0x018
#define DBI_BAR0_MASK      0x010
#define DBI_AMBA_ERR_RESP  0x8d0
#define DBI_IATU_VIEWPORT  0x900

/* Gen3/Gen4 equalisation (pcie-designware.h + pcie-tegra194.c). */
#define DBI_EXT_CAP_START            0x100
#define DBI_EXT_CAP_ID_PL_16GT       0x26
#define DBI_PL_16GT_LE_CTRL          0x20
#define DBI_CAP_SPCIE_CAP_OFF        0x154
#define DBI_SPCIE_DSP_TX_PRESET0     0x000f
#define DBI_SPCIE_USP_TX_PRESET0     0x0f00
#define DBI_SPCIE_USP_TX_PRESET0_SH  8
#define DBI_16GT_DSP_TX_PRESET       0x0f
#define DBI_16GT_USP_TX_PRESET       0xf0
#define DBI_16GT_USP_TX_PRESET_SH    4
#define DBI_GEN3_CTRL                0x890
#define DBI_GEN3_CTRL_RATE_SHADOW    0x03000000u
#define DBI_GEN3_EQ_CTRL             0x8a8
#define DBI_GEN3_EQ_CTRL_FB_MODE     0x0000000fu
#define DBI_GEN3_EQ_CTRL_PSET_VEC    0x00ffff00u
#define DBI_GEN3_EQ_CTRL_PSET_SH     8
#define DBI_EQ_PRESET_INIT           5u
/* Tegra234 gen4_preset_vec: presets 6, 8 and 9. */
#define DBI_GEN4_PRESET_VEC          0x340u

/* P2U registers */
#define P2U_RX_DEBOUNCE    0x0a4
#define P2U_CONTROL_CMN    0x074
#define P2U_EQ_GEN3        0x0c0
#define P2U_EQ_GEN4        0x0c4
#define P2U_DIR_SEARCH     0x0d4

/* DesignWare unrolled iATU registers (pcie-designware.h).  Outbound region i
 * lives at atu_base + (i << 9); inbound at atu_base + (i << 9) + 0x100.
 * Tegra234 DWC core >= 5.10A: write UPPER_LIMIT, set DMA_BYPASS, no ECRC TD. */
#define ATU_REGION_CTRL1   0x000
#define ATU_REGION_CTRL2   0x004
#define ATU_LOWER_BASE     0x008
#define ATU_UPPER_BASE     0x00c
#define ATU_LIMIT          0x010
#define ATU_LOWER_TARGET   0x014
#define ATU_UPPER_TARGET   0x018
#define ATU_UPPER_LIMIT    0x020
#define ATU_ENABLE         (1u << 31)
#define ATU_DMA_BYPASS     (1u << 27)
#define ATU_TYPE_MEM       0x0u
#define ATU_TYPE_CFG0      0x4u
#define ATU_TYPE_CFG1      0x5u
#define ATU_BUS(x)         ((uint32_t)(x) << 24)
#define ATU_DEV(x)         ((uint32_t)(x) << 19)
#define ATU_FUNC(x)        ((uint32_t)(x) << 16)
#define CFG_WIN_SIZE       0x40000u

static volatile uint8_t* _appl;
static volatile uint8_t* _dbi;
static volatile uint8_t* _atu;
static volatile uint8_t* _cfg;
static uint64_t _cfg_phys;
/* Cached BDF currently targeted by outbound iATU region 0 (config). */
static int _cfg_bus = -1, _cfg_dev = -1, _cfg_func = -1;

static inline uint32_t appl_rd(uint32_t off) {
    return *(volatile uint32_t*)(_appl + off);
}
static inline void appl_wr(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_appl + off) = v;
}
static inline void appl_set(uint32_t off, uint32_t set) {
    appl_wr(off, appl_rd(off) | set);
}
static inline void appl_clr(uint32_t off, uint32_t clr) {
    appl_wr(off, appl_rd(off) & ~clr);
}
static inline uint32_t dbi_rd(uint32_t off) {
    return *(volatile uint32_t*)(_dbi + off);
}
static inline void dbi_wr(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_dbi + off) = v;
}
static inline uint16_t dbi_rd16(uint32_t off) {
    return *(volatile uint16_t*)(_dbi + off);
}
static inline void dbi_wr16(uint32_t off, uint16_t v) {
    *(volatile uint16_t*)(_dbi + off) = v;
}
static inline uint8_t dbi_rd8(uint32_t off) {
    return *(volatile uint8_t*)(_dbi + off);
}
static inline void dbi_wr8(uint32_t off, uint8_t v) {
    *(volatile uint8_t*)(_dbi + off) = v;
}

/* Defined with the enumeration helpers further down. */
static int pcie_cap_of(uint8_t bus, uint8_t dev, uint8_t func);

/* Cap the root port's target link speed before training.
 *
 * LNKCTL2.TLS (cap+0x30, bits 3:0) is what the LTSSM actually trains to;
 * LNKCAP.SLS (cap+0x0c, bits 3:0) is what the port advertises.  Both are
 * written so the endpoint's speed negotiation agrees with the root port.
 * The root port's own config space is plain DBI memory, so a 32-bit aligned
 * write is safe here. */
static void pcie_cap_link_speed(const pcie_ctl_t* c) {
    int cap = pcie_cap_of(0, 0, 0);
    uint32_t lnkcap, lnkctl2;

    /* ORIN_NVME_MAX_GEN overrides the built-in cap so a Gen3/Gen4 A/B does
     * not need a rebuild; 0 leaves the link at whatever the silicon offers. */
    const char* env = getenv("ORIN_NVME_MAX_GEN");
    uint32_t max_speed = c->max_speed;
    if (env != NULL) {
        long v = strtol(env, NULL, 0);
        if (v >= 0 && v <= 4)
            max_speed = (uint32_t)v;
    }
    if (max_speed == 0)
        return;
    if (cap == 0) {
        klog("orin pcie: no root-port PCIe capability, speed cap skipped\n");
        return;
    }
    lnkcap = dbi_rd((uint32_t)cap + 0x0c);
    lnkctl2 = dbi_rd((uint32_t)cap + 0x30);
    klog("orin pcie: link speed cap: lnkcap=%08x (max gen%u) "
            "lnkctl2=%08x (target gen%u) -> gen%u%s\n",
            lnkcap, lnkcap & 0xfu, lnkctl2, lnkctl2 & 0xfu, max_speed,
            env != NULL ? " (ORIN_NVME_MAX_GEN)" : "");

    /* Never advertise more than the port can do. */
    if ((lnkcap & 0xfu) > max_speed)
        dbi_wr((uint32_t)cap + 0x0c,
                (lnkcap & ~0xfu) | max_speed);
    dbi_wr((uint32_t)cap + 0x30, (lnkctl2 & ~0xfu) | max_speed);
    barrier();
}

/* Walk the DesignWare DBI extended capability list (starts at 0x100; each
 * header is {next[31:20], version[19:16], id[15:0]}).  Returns the offset
 * of the requested capability, or 0 when absent. */
static uint32_t dbi_find_ext_cap(uint16_t cap_id) {
    uint32_t off = DBI_EXT_CAP_START;
    for (int i = 0; i < 64 && off >= DBI_EXT_CAP_START && off <= 0xffc; i++) {
        uint32_t hdr = dbi_rd(off);
        if (hdr == 0 || hdr == 0xffffffffu)
            return 0;
        if ((hdr & 0xffffu) == cap_id)
            return off;
        off = (hdr >> 20) & 0xffcu;
    }
    return 0;
}

/* Upstream config_gen3_gen4_eq_presets(): per-lane TX preset 5 on both the
 * 8 GT/s and the 16 GT/s lane-equalisation control registers, then the
 * Gen3 and Gen4 preset request vectors selected through RATE_SHADOW_SEL.
 * Without this a Tegra234 link will not reach Gen3/Gen4 reliably. */
static void config_gen3_gen4_eq_presets(const pcie_ctl_t* c) {
    uint32_t pl16gt = dbi_find_ext_cap(DBI_EXT_CAP_ID_PL_16GT);
    uint32_t v;

    for (uint32_t i = 0; i < c->lanes; i++) {
        uint32_t off = DBI_CAP_SPCIE_CAP_OFF + i * 2;
        uint16_t w = dbi_rd16(off);
        w &= (uint16_t)~DBI_SPCIE_DSP_TX_PRESET0;
        w |= (uint16_t)DBI_EQ_PRESET_INIT;
        w &= (uint16_t)~DBI_SPCIE_USP_TX_PRESET0;
        w |= (uint16_t)(DBI_EQ_PRESET_INIT << DBI_SPCIE_USP_TX_PRESET0_SH);
        dbi_wr16(off, w);

        if (pl16gt == 0)
            continue;
        uint32_t o16 = pl16gt + DBI_PL_16GT_LE_CTRL + i;
        uint8_t b = dbi_rd8(o16);
        b &= (uint8_t)~DBI_16GT_DSP_TX_PRESET;
        b |= (uint8_t)DBI_EQ_PRESET_INIT;
        b &= (uint8_t)~DBI_16GT_USP_TX_PRESET;
        b |= (uint8_t)(DBI_EQ_PRESET_INIT << DBI_16GT_USP_TX_PRESET_SH);
        dbi_wr8(o16, b);
    }

    /* Gen3 preset request vector (all ten presets). */
    v = dbi_rd(DBI_GEN3_CTRL);
    v &= ~DBI_GEN3_CTRL_RATE_SHADOW;
    dbi_wr(DBI_GEN3_CTRL, v);
    v = dbi_rd(DBI_GEN3_EQ_CTRL);
    v = (v & ~DBI_GEN3_EQ_CTRL_PSET_VEC) |
            (0x3ffu << DBI_GEN3_EQ_CTRL_PSET_SH);
    v &= ~DBI_GEN3_EQ_CTRL_FB_MODE;
    dbi_wr(DBI_GEN3_EQ_CTRL, v);

    /* Gen4 preset request vector, selected by RATE_SHADOW_SEL = 1. */
    v = dbi_rd(DBI_GEN3_CTRL);
    v = (v & ~DBI_GEN3_CTRL_RATE_SHADOW) | (1u << 24);
    dbi_wr(DBI_GEN3_CTRL, v);
    v = dbi_rd(DBI_GEN3_EQ_CTRL);
    v = (v & ~DBI_GEN3_EQ_CTRL_PSET_VEC) |
            (DBI_GEN4_PRESET_VEC << DBI_GEN3_EQ_CTRL_PSET_SH);
    v &= ~DBI_GEN3_EQ_CTRL_FB_MODE;
    dbi_wr(DBI_GEN3_EQ_CTRL, v);

    v = dbi_rd(DBI_GEN3_CTRL);
    v &= ~DBI_GEN3_CTRL_RATE_SHADOW;
    dbi_wr(DBI_GEN3_CTRL, v);
}

static inline void atu_ob_wr(uint32_t idx, uint32_t reg, uint32_t v) {
    *(volatile uint32_t*)(_atu + (idx << 9) + reg) = v;
}
static inline uint32_t atu_ob_rd(uint32_t idx, uint32_t reg) {
    return *(volatile uint32_t*)(_atu + (idx << 9) + reg);
}

/* Program an outbound iATU region (unrolled), from dw_pcie_prog_outbound_atu:
 * CPU [cpu_addr, cpu_addr+size) -> PCI TLPs of `type` targeting pci_addr.
 * For CFG, pci_addr is the BDF (ATU_BUS|DEV|FUNC); for MEM it is the PCI bus
 * address.  limit_addr is on the CPU side. */
static int atu_prog_ob(uint32_t idx, uint32_t type, uint64_t cpu_addr,
        uint64_t pci_addr, uint32_t size) {
    uint64_t limit = cpu_addr + size - 1;
    atu_ob_wr(idx, ATU_LOWER_BASE, (uint32_t)cpu_addr);
    atu_ob_wr(idx, ATU_UPPER_BASE, (uint32_t)(cpu_addr >> 32));
    atu_ob_wr(idx, ATU_LIMIT, (uint32_t)limit);
    atu_ob_wr(idx, ATU_UPPER_LIMIT, (uint32_t)(limit >> 32));
    atu_ob_wr(idx, ATU_LOWER_TARGET, (uint32_t)pci_addr);
    atu_ob_wr(idx, ATU_UPPER_TARGET, (uint32_t)(pci_addr >> 32));
    atu_ob_wr(idx, ATU_REGION_CTRL1, type);
    barrier();
    atu_ob_wr(idx, ATU_REGION_CTRL2, ATU_ENABLE | ATU_DMA_BYPASS);
    barrier();
    for (uint32_t i = 0; i < 1000u; i++) {
        if (atu_ob_rd(idx, ATU_REGION_CTRL2) & ATU_ENABLE)
            return 0;
    }
    klog("orin pcie: iATU ob%u enable timeout ctrl2=%08x\n",
            idx, atu_ob_rd(idx, ATU_REGION_CTRL2));
    return -1;
}

/* MEM outbound region 1: non-prefetchable MMIO window so BAR accesses reach
 * the endpoint (dw_pcie_iatu_setup MEM range, index 1 in non-ECAM mode). */
static int pcie_setup_mem_atu(int ctl) {
    const pcie_ctl_t* c = &_ctl[ctl];
    return atu_prog_ob(1, ATU_TYPE_MEM, c->mmio_phy, c->mmio_pci,
            c->mmio_size);
}

/* Retarget config region 0 to a BDF (dw_pcie_other_conf_map_bus).  bus 1 is
 * CFG0 (immediate child of root bus 0); deeper buses are CFG1. */
static int cfg_select(uint8_t bus, uint8_t dev, uint8_t func) {
    if (bus == _cfg_bus && dev == _cfg_dev && func == _cfg_func)
        return 0;
    uint32_t type = (bus == 1) ? ATU_TYPE_CFG0 : ATU_TYPE_CFG1;
    uint64_t bdf = ATU_BUS(bus) | ATU_DEV(dev) | ATU_FUNC(func);
    if (atu_prog_ob(0, type, _cfg_phys, bdf, CFG_WIN_SIZE) != 0)
        return -1;
    _cfg_bus = bus; _cfg_dev = dev; _cfg_func = func;
    return 0;
}

static uint32_t cfg_read32(uint8_t bus, uint8_t dev, uint8_t func, uint32_t reg) {
    if (bus == 0)
        return (dev == 0) ? dbi_rd(reg & 0xfff) : 0xffffffffu;
    if (cfg_select(bus, dev, func) != 0)
        return 0xffffffffu;
    return *(volatile uint32_t*)(_cfg + (reg & 0xfff));
}

static void cfg_write32(uint8_t bus, uint8_t dev, uint8_t func, uint32_t reg,
        uint32_t val) {
    if (bus == 0) {
        if (dev == 0)
            dbi_wr(reg & 0xfff, val);
        return;
    }
    if (cfg_select(bus, dev, func) != 0)
        return;
    *(volatile uint32_t*)(_cfg + (reg & 0xfff)) = val;
}

/* Probe a BAR: write all-ones, read back the size mask, restore the original.
 * Returns the mask readback (0 = BAR not implemented). */
static uint32_t bar_probe(uint8_t bus, uint8_t dev, uint8_t func, uint32_t reg) {
    uint32_t orig = cfg_read32(bus, dev, func, reg);
    cfg_write32(bus, dev, func, reg, 0xffffffffu);
    uint32_t mask = cfg_read32(bus, dev, func, reg);
    cfg_write32(bus, dev, func, reg, orig);
    return mask;
}

/* Find the first memory BAR (r8169 "use first MMIO region"), probing its size.
 * Skips IO BARs; a 64-bit MEM BAR consumes the next slot.  Returns 0 and fills
 * the BAR register offset, size (>= 4KB) and 64-bit flag. */
static int find_mem_bar(uint8_t bus, uint8_t dev, uint8_t func,
        uint32_t* reg_out, uint64_t* size_out, int* is64_out) {
    for (uint32_t slot = 0; slot < 6; slot++) {
        uint32_t reg = 0x10 + slot * 4;
        uint32_t mask = bar_probe(bus, dev, func, reg);
        if (mask == 0 || (mask & 1u))
            continue;                 /* unimplemented or IO */
        int is64 = ((mask & 0x06) == 0x04);
        uint64_t m = (uint64_t)(mask & ~0xfu);
        if (is64) {
            m |= (uint64_t)bar_probe(bus, dev, func, reg + 4) << 32;
            slot++;                   /* consumed the upper half */
        }
        uint64_t size = (~m) + 1;
        if (size < 0x1000)
            size = 0x1000;
        *reg_out = reg;
        *size_out = size;
        *is64_out = is64;
        return 0;
    }
    return -1;
}

static void p2u_init(uint64_t va) {
    volatile uint8_t* p = (volatile uint8_t*)(uintptr_t)va;
    *(volatile uint32_t*)(p + P2U_RX_DEBOUNCE) = 160;
    uint32_t cmn = *(volatile uint32_t*)(p + P2U_CONTROL_CMN);
    *(volatile uint32_t*)(p + P2U_CONTROL_CMN) = cmn | (1u << 20);
    uint32_t g3 = *(volatile uint32_t*)(p + P2U_EQ_GEN3);
    *(volatile uint32_t*)(p + P2U_EQ_GEN3) = (g3 & ~1u) | (1u << 1);
    uint32_t g4 = *(volatile uint32_t*)(p + P2U_EQ_GEN4);
    *(volatile uint32_t*)(p + P2U_EQ_GEN4) = g4 | (1u << 1);
    uint32_t ds = *(volatile uint32_t*)(p + P2U_DIR_SEARCH);
    *(volatile uint32_t*)(p + P2U_DIR_SEARCH) = ds & ~(1u << 18);
    barrier();
}

static const uint64_t _p2u_va[4] = {
    P2U0_VA, P2U1_VA, P2U2_VA, P2U3_VA
};

static int rc_map_windows(const pcie_ctl_t* c) {
    if (map_window(APPL_VA, c->appl, 0x20000) != 0 ||
            map_window(DBI_VA, c->dbi, 0x40000) != 0 ||
            map_window(ATU_VA, c->atu, 0x40000) != 0 ||
            map_window(CFG_VA, c->cfg, 0x40000) != 0)
        return -1;
    for (uint32_t i = 0; i < c->lanes && i < 4; i++) {
        if (map_window(_p2u_va[i], c->p2u[i], 0x10000) != 0)
            return -1;
    }
    _appl = (volatile uint8_t*)(uintptr_t)APPL_VA;
    _dbi = (volatile uint8_t*)(uintptr_t)DBI_VA;
    _atu = (volatile uint8_t*)(uintptr_t)ATU_VA;
    _cfg = (volatile uint8_t*)(uintptr_t)CFG_VA;
    _cfg_phys = c->cfg;
    return 0;
}

/* True when this controller is already powered and its link is trained.
 *
 * Cold-owning an already-up controller is destructive: power-gating it while
 * the endpoint is live latches an AXI FillWrite error on the DBI and takes
 * the core down (observed on C7 as ADDR=0x800000003e080004, the DBI PCI
 * command register).  A second driver process in the same boot -- nvprobe
 * runs each mode as its own process -- therefore has to detect the existing
 * link and reuse it instead of re-bringing the controller up.
 *
 * Only called once the power domain is known to be on, so the appl reads
 * cannot fault. */
static int pcie_already_up(const pcie_ctl_t* c) {
    uint32_t ltssm, dl;

    if (rc_map_windows(c) != 0)
        return 0;
    ltssm = (appl_rd(APPL_DEBUG) >> 3) & 0x3f;
    dl = appl_rd(APPL_LINK_STATUS);
    if (ltssm == LTSSM_L0 && (dl & APPL_RDLH_LINK_UP)) {
        klog("orin pcie: already powered and linked (LTSSM=%u "
                "link_status=%x), reusing it\n", ltssm, dl);
        return 1;
    }
    return 0;
}

int bsp_pcie_cold_own(int ctl) {
    if (ctl < 0 || ctl >= ORIN_PCIE_CTL_COUNT)
        return -1;
    const pcie_ctl_t* c = &_ctl[ctl];

    if (bsp_bpmp_init() != 0)
        return -1;

    {
        uint32_t state = 0;
        if (bsp_bpmp_pg_get_state(c->pg, &state) == 0 &&
                state == ORIN_PG_STATE_ON && pcie_already_up(c))
            return 0;
    }

    /* 1. Powergate on, then BPMP controller-state enable.  ctrl_state is THE
     * gate that un-gates the controller (incl. the DBI/core clock domain)
     * inside BPMP firmware; without it clk_enable returns 0 but the first DBI
     * access RAS-faults.  Fatal on failure to avoid that hang. */
    int r;
    r = bsp_bpmp_pg_on(c->pg);
    if (r != 0) {
        klog("orin pcie: ctl%d powergate(%u) on failed err=%d\n", ctl, c->pg, r);
        return -1;
    }
    r = bsp_bpmp_uphy_ctrl_state(c->ctl_num, 1);
    klog("orin pcie: ctl%d ctrl_state(%u)=%d\n", ctl, c->ctl_num, r);
    if (r != 0) {
        klog("orin pcie: ctl%d ctrl_state err=%d (fatal; DBI would RAS)\n", ctl, r);
        return -1;
    }
    r = bsp_bpmp_clk_enable(c->clk_core);
    klog("orin pcie: ctl%d clk_core(%u)=%d\n", ctl, c->clk_core, r);
    /* Tegra234 runs the PEX core clock at 500 MHz (GEN4_CORE_CLK_FREQ);
     * enabling it without setting the rate leaves whatever firmware chose,
     * which is not enough for Gen3/Gen4 link training. */
    {
        uint64_t got = 0;
        r = bsp_bpmp_clk_set_rate(c->clk_core, 500000000ULL);
        bsp_bpmp_clk_get_rate(c->clk_core, &got);
        klog("orin pcie: ctl%d clk_core rate set=%d now=%llu Hz\n",
                ctl, r, (unsigned long long)got);
    }
    if (c->clk_aux) {
        r = bsp_bpmp_clk_enable(c->clk_aux);
        klog("orin pcie: ctl%d clk_aux(%u)=%d\n", ctl, c->clk_aux, r);
    }
    r = bsp_bpmp_reset_deassert(c->reset_apb);
    klog("orin pcie: ctl%d reset_apb(%u)=%d\n", ctl, c->reset_apb, r);
    klog("orin pcie: ctl%d BPMP power/clock/reset done\n", ctl);

    if (rc_map_windows(c) != 0) {
        klog("orin pcie: ctl%d register map failed\n", ctl);
        return -1;
    }
    klog("orin pcie: ctl%d windows mapped\n", ctl);

    /* 2. P2U PHY init per lane (upstream tegra_pcie_enable_phy: phy_init +
     * phy_power_on before appl config).  The pll_init MRQ is EP-controller-
     * only (invalid for a root port), so skip PLL and rely on firmware NVHS
     * setup, but re-tune the P2U lanes after the power-gate cycle. */
    for (uint32_t i = 0; i < c->lanes && i < 4; i++)
        p2u_init(_p2u_va[i]);
    klog("orin pcie: ctl%d p2u phy init done (%u lanes)\n", ctl, c->lanes);

    /* 3. appl config (apb domain): RP mode, DBI/iATU base, cache attrs.
     * Done BEFORE deasserting core reset, per upstream config_controller. */
    appl_wr(APPL_DM_TYPE, 4);                 /* root port */
    appl_wr(APPL_CFG_BASE_ADDR, (uint32_t)c->dbi);
    appl_wr(APPL_IATU_DMA_BASE, (uint32_t)c->atu);
    appl_wr(APPL_SLCG_OVERRIDE, 0);
    appl_wr(APPL_CFG_MISC, (appl_rd(APPL_CFG_MISC) & ~(3u << 10)) | (3u << 10));
    appl_set(APPL_CTRL, 1u << 6);
    /* C8 has no supports-clkreq: force CLKREQ# active so the RP supplies
     * REFCLK to the endpoint (upstream config_controller !supports_clkreq).
     * Without this the EP gets no refclk and LTSSM stalls in Polling. */
    appl_wr(APPL_PINMUX, (appl_rd(APPL_PINMUX) |
                APPL_PINMUX_CLKREQ_OVERRIDE_EN) &
                ~(APPL_PINMUX_CLKREQ_OVERRIDE | APPL_PINMUX_CLKREQ_DEFAULT_VALUE));
    barrier();
    klog("orin pcie: ctl%d appl configured (pinmux=%x)\n", ctl, appl_rd(APPL_PINMUX));

    /* 4. Deassert core reset LAST: brings the DesignWare DBI domain out of
     * reset so DBI registers become accessible. */
    r = bsp_bpmp_reset_deassert(c->reset_core);
    klog("orin pcie: ctl%d reset_core(%u)=%d\n", ctl, c->reset_core, r);
    barrier();
    usleep(1000);
    klog("orin pcie: ctl%d dbi begin (appl_ctrl=%x)\n", ctl, appl_rd(APPL_CTRL));
    klog("orin pcie: ctl%d dbi[0]=%08x (RP vendor/device)\n", ctl, dbi_rd(0));
    dbi_wr(DBI_BAR0_MASK, 0);
    dbi_wr(DBI_BUS_NUM, 0x00010100);          /* pri 0, sec 1, sub 1 */
    dbi_wr(DBI_AMBA_ERR_RESP, 0xffff0001);    /* RRS for config reads */
    dbi_wr(DBI_PCI_COMMAND, dbi_rd(DBI_PCI_COMMAND) | 0x06);
    config_gen3_gen4_eq_presets(c);
    pcie_cap_link_speed(c);
    barrier();
    klog("orin pcie: ctl%d appl/DBI configured (dm_type=%u, eq pl16gt=%s)\n",
            ctl, appl_rd(APPL_DM_TYPE),
            dbi_find_ext_cap(DBI_EXT_CAP_ID_PL_16GT) ? "yes" : "no");

    /* 4b. Program the MEM outbound iATU (region 1) for BAR MMIO.  Core reset
     * cleared UEFI's iATU; without this, BAR reads/writes never reach the EP.
     * Config region 0 is programmed on demand during enumeration. */
    r = pcie_setup_mem_atu(ctl);
    klog("orin pcie: ctl%d mem iATU=%d viewport=%08x ob1.ctrl2=%08x\n",
            ctl, r, dbi_rd(DBI_IATU_VIEWPORT), atu_ob_rd(1, ATU_REGION_CTRL2));

    /* 5. Link training (upstream tegra_pcie_dw_start_link): assert PEX_RST,
     * enable LTSSM, then DEASSERT PEX_RST so the endpoint leaves reset and
     * trains.  PEX_RST bit0: 0=asserted, 1=deasserted. */
    appl_clr(APPL_PINMUX, APPL_PINMUX_PEX_RST);
    usleep(100);
    appl_set(APPL_CTRL, APPL_CTRL_LTSSM_EN);
    appl_set(APPL_PINMUX, APPL_PINMUX_PEX_RST);
    barrier();

    /* Upstream waits for LTSSM L0 and the data link layer reporting up.
     * L0 alone can be reached while the DLL is still training, and a config
     * request issued then is silently dropped.
     *
     * The DLL check is deliberately a warning rather than a hard failure:
     * this sequence also brings up C8, whose Ethernet path is known to work
     * with the LTSSM check alone, and an unverified register read must not
     * be able to break a working controller.  C4 still gets the wait, so it
     * is not rushed into config requests. */
    int link_up = 0;
    for (uint32_t i = 0; i < 1000u; i++) {     /* ~1s, matches upstream */
        uint32_t ltssm = (appl_rd(APPL_DEBUG) >> 3) & 0x3f;
        if (ltssm == LTSSM_L0) {
            link_up = 1;
            break;
        }
        usleep(1000);
    }
    if (!link_up) {
        klog("orin pcie: ctl%d link training timeout LTSSM=%u link_status=%x\n",
                ctl, (appl_rd(APPL_DEBUG) >> 3) & 0x3f,
                appl_rd(APPL_LINK_STATUS));
        return -1;
    }
    {
        uint32_t dl = 0;
        for (uint32_t i = 0; i < 200u; i++) {
            dl = appl_rd(APPL_LINK_STATUS);
            if (dl & APPL_RDLH_LINK_UP)
                break;
            usleep(1000);
        }
        if (dl & APPL_RDLH_LINK_UP)
            klog("orin pcie: ctl%d link up (L0, data link layer up)\n", ctl);
        else
            klog("orin pcie: ctl%d link up (L0) but data link layer not "
                    "reporting up after 200 ms (link_status=%x); continuing\n",
                    ctl, dl);
    }

    /* PCIe r5.0 6.6.1: a downstream port that supports more than 5 GT/s
     * must wait at least 100 ms after training completes before sending a
     * configuration request.  At Gen3 and above the endpoint can drop those
     * early requests. */
    {
        int cap = pcie_cap_of(0, 0, 0);
        uint32_t speed = cap ? (dbi_rd((uint32_t)cap + 0x10) >> 16) & 0xfu : 0;
        if (speed > 2u) {
            klog("orin pcie: ctl%d link up gen%u, waiting 100 ms before "
                    "config requests\n", ctl, speed);
            usleep(100000);
        } else {
            klog("orin pcie: ctl%d link up gen%u\n", ctl, speed);
        }
    }
    return 0;
}

/*
 * Report the root port's negotiated link speed/width.
 *
 * Read through the DBI aperture (cfg_read32 with bus 0 / dev 0 is a plain
 * memory-mapped read of the root port's own config space), never through the
 * ECAM viewport: walking an endpoint's capability list there hit a register
 * hole and took the driver down with a data abort.
 */
void bsp_pcie_link_info(void) {
    /*
     * Every access is a 32-bit read at a 4-byte aligned offset. Status (0x06)
     * and Link Status (cap+0x12) are 16-bit fields in the upper half of an
     * aligned word; reading them at their own offset is an unaligned access to
     * Device memory and aborts.
     */
    static const struct { uint8_t bus, dev; const char *tag; } ports[] = {
        {0, 0, "rp"}, {1, 0, "ep"},
    };
    for (int k = 0; k < 2; k++) {
        uint8_t bus = ports[k].bus, dev = ports[k].dev;
        uint32_t status = cfg_read32(bus, dev, 0, 0x04) >> 16;
        if (!(status & (1u << 4)))          /* Capabilities List */
            continue;
        uint32_t ptr = cfg_read32(bus, dev, 0, 0x34) & 0xfc;
        for (int i = 0; i < 24 && ptr >= 0x40 && ptr <= 0xfc; i++) {
            uint32_t cap = cfg_read32(bus, dev, 0, ptr);
            if ((cap & 0xff) == 0x10) {      /* PCI Express capability */
                uint32_t lnkcap = cfg_read32(bus, dev, 0, ptr + 0x0c);
                uint32_t lnksta = cfg_read32(bus, dev, 0, ptr + 0x10) >> 16;
                uint32_t lnkctl2 = cfg_read32(bus, dev, 0, ptr + 0x30) & 0xffff;
                klog("orin pcie: %s lnkcap=%08x (max gen%u x%u) "
                        "lnksta=%04x (now gen%u x%u) lnkctl2=%04x (target gen%u)\n",
                        ports[k].tag, lnkcap,
                        (unsigned)(lnkcap & 0xf), (unsigned)((lnkcap >> 4) & 0x3f),
                        lnksta,
                        (unsigned)(lnksta & 0xf), (unsigned)((lnksta >> 4) & 0x3f),
                        lnkctl2, (unsigned)(lnkctl2 & 0xf));
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
    }
}

/* Read the negotiated link speed/width of one function's PCIe capability.
 * Returns 0 and fills speed/width, or -1 when there is no PCIe capability.
 * Every access is a 32-bit read at a 4-byte aligned offset: the 16-bit
 * Status and Link Status fields live in the upper half of an aligned word,
 * and reading them at their own offset is an unaligned Device access that
 * aborts. */
static int pcie_cap_of(uint8_t bus, uint8_t dev, uint8_t func) {
    uint32_t status = cfg_read32(bus, dev, func, 0x04) >> 16;
    if (!(status & (1u << 4)))          /* Capabilities List */
        return 0;
    uint32_t ptr = cfg_read32(bus, dev, func, 0x34) & 0xfc;
    for (int i = 0; i < 24 && ptr >= 0x40 && ptr <= 0xfc; i++) {
        uint32_t cap = cfg_read32(bus, dev, func, ptr);
        if ((cap & 0xff) == 0x10)       /* PCI Express capability */
            return (int)ptr;
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

static int link_status_of(uint8_t bus, uint8_t dev, uint8_t func,
        uint32_t* speed, uint32_t* width) {
    int ptr = pcie_cap_of(bus, dev, func);
    if (ptr == 0)
        return -1;
    uint32_t lnksta = cfg_read32(bus, dev, func, (uint32_t)ptr + 0x10) >> 16;
    *speed = lnksta & 0xf;
    *width = (lnksta >> 4) & 0x3f;
    return 0;
}

/* Program Max Payload Size and Max Read Request Size on both the root port
 * and the endpoint.
 *
 * The payload size is negotiated as the minimum of every device on the path,
 * so both ends have to be raised together.  A root complex left at 128 B caps
 * a Gen3 x4 link at roughly 3.2 GB/s no matter what the drive can do; 256 B
 * removes that ceiling (the Tegra234 root port's DevCap stops there).  MRRS
 * bounds one read request: the drive fetches write data with Memory Read
 * TLPs of this size, so 4096 B cuts the request count 8x versus 512 B and
 * lifts sustained writes toward the link ceiling.
 *
 * DevCap (cap+0x04) advertises the largest payload the function supports in
 * bits 2:0 (1 = 256 B, 2 = 512 B); DevCtl (cap+0x08) holds the active MPS in
 * bits 7:5 and MRRS in bits 14:12, both encoded as log2(bytes) - 7.  DevCtl is
 * the low half of an aligned word, so it is written as a 32-bit value. */
static void pcie_set_payload(int ctl, uint8_t bus, uint8_t dev, uint8_t func) {
    int ep_cap = pcie_cap_of(bus, dev, func);
    int rp_cap = pcie_cap_of(0, 0, 0);
    uint32_t ep_devcap, rp_devcap, ep_ctl, rp_ctl, mps, mrrs = 5u;

    if (ep_cap == 0 || rp_cap == 0) {
        klog("orin pcie: ctl%d no PCIe capability (ep=%d rp=%d), "
                "payload left at firmware default\n", ctl, ep_cap, rp_cap);
        return;
    }
    ep_devcap = cfg_read32(bus, dev, func, (uint32_t)ep_cap + 0x04);
    rp_devcap = cfg_read32(0, 0, 0, (uint32_t)rp_cap + 0x04);

    /* Never ask for more than either end supports; cap at 256 B, which is
     * the widest payload a Tegra234 root port is known to drive reliably. */
    mps = ep_devcap & 0x7u;
    if ((rp_devcap & 0x7u) < mps)
        mps = rp_devcap & 0x7u;
    if (mps > 1u)
        mps = 1u;

    ep_ctl = cfg_read32(bus, dev, func, (uint32_t)ep_cap + 0x08);
    rp_ctl = cfg_read32(0, 0, 0, (uint32_t)rp_cap + 0x08);
    klog("orin pcie: ctl%d payload before: rp mps=%u mrrs=%u, "
            "ep mps=%u mrrs=%u (devcap rp=%u ep=%u)\n", ctl,
            (rp_ctl >> 5) & 0x7u, (rp_ctl >> 12) & 0x7u,
            (ep_ctl >> 5) & 0x7u, (ep_ctl >> 12) & 0x7u,
            rp_devcap & 0x7u, ep_devcap & 0x7u);

    rp_ctl = (rp_ctl & ~0x000070e0u) | (mps << 5) | (mrrs << 12);
    ep_ctl = (ep_ctl & ~0x000070e0u) | (mps << 5) | (mrrs << 12);
    /* DevCtl is the low half of the word at cap+0x08; the high half is
     * Device Status, which is write-1-to-clear.  Writing zeros there leaves
     * any latched error bits alone, so mask the write to 16 bits rather than
     * echoing back the status we just read. */
    cfg_write32(0, 0, 0, (uint32_t)rp_cap + 0x08, rp_ctl & 0xffffu);
    cfg_write32(bus, dev, func, (uint32_t)ep_cap + 0x08, ep_ctl & 0xffffu);
    barrier();

    klog("orin pcie: ctl%d payload after: rp mps=%u mrrs=%u, "
            "ep mps=%u mrrs=%u (%u B payload, %u B read request)\n", ctl,
            (cfg_read32(0, 0, 0, (uint32_t)rp_cap + 0x08) >> 5) & 0x7u,
            (cfg_read32(0, 0, 0, (uint32_t)rp_cap + 0x08) >> 12) & 0x7u,
            (cfg_read32(bus, dev, func, (uint32_t)ep_cap + 0x08) >> 5) & 0x7u,
            (cfg_read32(bus, dev, func, (uint32_t)ep_cap + 0x08) >> 12) & 0x7u,
            128u << mps, 128u << mrrs);
}

/* Next free PCI address inside each controller's non-prefetchable MMIO
 * window.  BARs have to be handed out sequentially: deriving every
 * function's address from the window base alone puts two functions on the
 * same BAR, and the second one then answers at the first one's registers. */
static uint64_t _bar_next[ORIN_PCIE_CTL_COUNT];

/* Assign the first MEM BAR of one function inside the controller's MMIO
 * window and enable memory space + bus master.  Cold-own hot-resets the
 * endpoint, so UEFI's BAR assignment is gone and has to be redone.  Returns
 * 0 on success and fills *out. */
static int setup_function(int ctl, uint8_t bus, uint8_t dev, uint8_t func,
        orin_pcie_dev_t* out) {
    const pcie_ctl_t* c = &_ctl[ctl];
    uint32_t id = cfg_read32(bus, dev, func, 0x00);
    uint32_t bar_reg; uint64_t bar_size; int bar64;

    if (id == 0xffffffffu || (id & 0xffff) == 0xffff)
        return -1;
    if (find_mem_bar(bus, dev, func, &bar_reg, &bar_size, &bar64) != 0) {
        klog("orin pcie: ctl%d %02x:%02x.%x no MEM BAR\n", ctl, bus, dev, func);
        return -1;
    }
    /* Align to this BAR's own size, then claim it, so the next function
     * lands after it instead of on top of it. */
    uint64_t bar_pci = (_bar_next[ctl] + bar_size - 1) & ~(bar_size - 1);
    if (bar_pci + bar_size > c->mmio_pci + c->mmio_size) {
        klog("orin pcie: ctl%d MMIO window exhausted at %llx (need %llx)\n",
                ctl, (unsigned long long)_bar_next[ctl],
                (unsigned long long)bar_size);
        return -1;
    }
    _bar_next[ctl] = bar_pci + bar_size;
    cfg_write32(bus, dev, func, bar_reg, (uint32_t)bar_pci);
    if (bar64)
        cfg_write32(bus, dev, func, bar_reg + 4, (uint32_t)(bar_pci >> 32));
    uint32_t cmd = cfg_read32(bus, dev, func, 0x04);
    cfg_write32(bus, dev, func, 0x04, cmd | 0x06);
    uint64_t phys = bar_to_phys(ctl, bar_pci);
    if (phys == 0) {
        klog("orin pcie: ctl%d BAR pci=%llx outside MMIO window\n",
                ctl, (unsigned long long)bar_pci);
        return -1;
    }

    memset(out, 0, sizeof(*out));
    out->vendor_id = (uint16_t)(id & 0xffff);
    out->device_id = (uint16_t)(id >> 16);
    out->bus = bus;
    out->dev = dev;
    out->func = func;
    out->class_code = cfg_read32(bus, dev, func, 0x08) >> 8;
    out->bar0_pci = bar_pci;
    out->bar0_phys = phys;
    out->bar0_size = (uint32_t)bar_size;
    out->bar0_64bit = bar64;
    out->command = (uint16_t)(cfg_read32(bus, dev, func, 0x04) & 0xffff);
    if (link_status_of(bus, dev, func, &out->link_speed, &out->link_width) != 0)
        out->link_speed = out->link_width = 0;
    /* Only worth doing once the endpoint answers config reads. */
    pcie_set_payload(ctl, bus, dev, func);
    klog("orin pcie: ctl%d %04x:%04x class=%06x @%02x:%02x.%x BAR%u(%s) "
            "size=%llx pci=%llx phys=%llx cmd=%04x link=gen%u x%u\n",
            ctl, out->vendor_id, out->device_id, out->class_code,
            bus, dev, func, (bar_reg - 0x10) / 4, bar64 ? "64" : "32",
            (unsigned long long)bar_size, (unsigned long long)bar_pci,
            (unsigned long long)phys, out->command,
            out->link_speed, out->link_width);
    return 0;
}

/* Prepare the shared config/iATU/DBI windows for one controller. */
static int prepare_scan(int ctl) {
    const pcie_ctl_t* c = &_ctl[ctl];
    if (_cfg == NULL || _atu == NULL || _dbi == NULL) {
        if (rc_map_windows(c) != 0) {
            klog("orin pcie: ctl%d register map failed\n", ctl);
            return -1;
        }
    }
    _cfg_phys = c->cfg;
    _cfg_bus = _cfg_dev = _cfg_func = -1;
    _bar_next[ctl] = c->mmio_pci;
    return 0;
}

int bsp_pcie_find_class(int ctl, uint32_t class_code, orin_pcie_dev_t* out,
        int max) {
    if (ctl < 0 || ctl >= ORIN_PCIE_CTL_COUNT || out == NULL || max <= 0)
        return -1;
    if (prepare_scan(ctl) != 0)
        return -1;

    int found = 0;
    /* A root port's link is point-to-point, so bus 1 holds exactly one
     * device at dev 0.  Probing dev 1 there returns the dev 0 alias rather
     * than an absent-function value, and assigning the alias its own BAR
     * silently overwrites the real device's -- which showed up as an NVMe
     * CAP read of all-ones.  Buses behind a switch (bus 2 and up) can hold
     * several devices, so they keep the wider scan. */
    for (uint8_t bus = 1; bus <= 2 && found < max; bus++) {
        uint8_t dev_max = (bus == 1) ? 0 : 1;
        for (uint8_t dev = 0; dev <= dev_max && found < max; dev++) {
            uint32_t id = cfg_read32(bus, dev, 0, 0x00);
            if (id == 0xffffffffu || (id & 0xffff) == 0xffff)
                continue;
            uint32_t cls = cfg_read32(bus, dev, 0, 0x08) >> 8;
            if (cls != class_code)
                continue;
            if (setup_function(ctl, bus, dev, 0, &out[found]) == 0)
                found++;
        }
    }
    if (found == 0)
        klog("orin pcie: ctl%d class %06x not found (bus1dev0 id=%08x)\n",
                ctl, class_code, cfg_read32(1, 0, 0, 0x00));
    return found;
}

int bsp_pcie_find_device(int ctl, uint16_t vendor, uint16_t device,
        orin_pcie_dev_t* out) {
    if (ctl < 0 || ctl >= ORIN_PCIE_CTL_COUNT || out == NULL)
        return -1;
    if (prepare_scan(ctl) != 0)
        return -1;

    /* Root port is bus 0 (DBI); the endpoint is normally bus 1 dev 0.  Scan a
     * small range to tolerate firmware bus-numbering differences. */
    for (uint8_t bus = 0; bus <= 2; bus++) {
        for (uint8_t dev = 0; dev <= 1; dev++) {
            uint32_t id = cfg_read32(bus, dev, 0, 0x00);
            if ((uint16_t)(id & 0xffff) != vendor)
                continue;
            if ((uint16_t)(id >> 16) != device)
                continue;
            if (setup_function(ctl, bus, dev, 0, out) == 0)
                return 0;
        }
    }
    klog("orin pcie: ctl%d %04x:%04x not found (bus1dev0 id=%08x)\n",
            ctl, vendor, device, cfg_read32(1, 0, 0, 0x00));
    return -1;
}