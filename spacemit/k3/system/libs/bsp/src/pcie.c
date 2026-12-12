/* K3 (SpacemiT) PCIe root complex bring-up, user-space owned by pcied.
 *
 * Register layout cross-checked against the vendor Linux 6.18 drivers
 * (pcie-spacemit-k1.c with CONFIG_SOC_SPACEMIT_K3, phy-k3-pcie.c,
 * ccu-k3.c / reset-spacemit.c APMU definitions) and the Com260 IFX dtb.
 * The controller is a DesignWare core: DBI + unrolled iATU + ECAM window;
 * U-Boot does not initialize PCIe, so every boot is a cold bring-up.
 *
 * Sequence per port:
 *   pinctrl (PERST#/CLKREQ# pads) -> APMU clocks/resets -> lane mux ->
 *   PHY (PU calibration + lane init + PLL lock) -> PERST# timing ->
 *   DBI RC setup -> iATU CFG0/MEM -> LTSSM enable -> link wait.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/mmio.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <ewoksys/sys.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <bsp/pcie.h>

#define BIT(n) (1u << (n))

/* ---- SoC physical bases (Com260 IFX dtb) ---- */
#define K3_APMU_PA        0xd4282800ULL   /* page offset 0x800! */
#define K3_APB_PLL_PA     0xd4090000ULL   /* k3-pll, APB spare PU cal */
#define K3_MPMU_PA        0xd4050000ULL   /* PLL lock status */
#define K3_PINCTRL_PA     0xd401e000ULL
#define K3_PHY_COMBO_PA   0x81d00000ULL   /* phy0; phyN at +N*0x100000 */

/* PLL2 (3GHz) in the APB pll syscon; its d6 output is the parent of the
 * PCIe port "slv" clock (the AXI slave interface that receives CPU config
 * and BAR accesses).  Linux clk_prepare_enable() walks this parent chain;
 * without it the slv gate opens onto a dead clock and config reads stall. */
#define PLL2_SWCR1        0x118
#define PLL2_SWCR2        0x11c
#define PLL2_SWCR3        0x120
#define PLLA_SWCR2_EN     BIT(16)
#define PLL2_D6_GATE      BIT(5)
#define MPMU_POSR         0x10
#define POSR_PLL2_LOCK    BIT(25)

#define APMU_PCIE_SUBSYS_MGMT 0x1d8
#define PCIE_CLK_RESET_CONTROL 0x00
#define PCIE_CONTROL_LOGIC     0x04
#define CLK_BUS_EN        BIT(0)
#define CLK_SLV_EN        BIT(1)
#define CLK_MSTR_EN       BIT(2)
#define RST_DBI           BIT(3)   /* active low: write 1 to deassert */
#define RST_SLV           BIT(4)
#define RST_MSTR          BIT(5)
#define LTSSM_EN          BIT(6)
#define AUX_PWR_DET       BIT(9)
#define APP_HOLD_PHY_RST  BIT(30)
#define LOGIC_SOFT_RESET  BIT(0)
#define LOGIC_PERSTN_OE   BIT(24)
#define LOGIC_PERSTN_OUT  BIT(25)
#define LOGIC_IGNORE_PERSTN BIT(31)
#define MGMT_PORTA_MODE_MASK (BIT(4) | BIT(3))
#define MGMT_PORTA_MODE_X4   BIT(4)
#define MGMT_PORTD_MODE_PCIE 0u
#define MGMT_PORTD_LANE_MASK (BIT(4) | BIT(0))
#define MGMT_IOMMU_BYPASS(port) BIT(5 + (port))

/* link (phy_ahb) registers */
#define LINK_IRQ_EN       0x00
#define LINK_STS          0x04
#define LINK_SMLH_UP      BIT(1)
#define LINK_RDLH_UP      BIT(12)
#define LINK_LTSSM_MASK   0x00000fc0u
#define LINK_INTR_STATUS  0x10
#define LINK_INTR_ENABLE  0x14

/* APB spare PU calibration */
#define APB_SPARE_PU_CAL    0x178
#define APB_PU_CAL          BIT(17)
#define APB_SPARE_PU_STATUS 0x17c
#define APB_PU_CAL_DONE     BIT(8)

/* PHY registers (per 2-lane combo PHY; lane1 block at +0x400) */
#define PHY_LANE_OFFSET     0x400
#define PHY_CLK_CFG         0x08
#define PHY_PLL_READY       BIT(0)
#define PHY_INIT_DONE       BIT(11)
#define PHY_PLL_REG1        0x58
#define PHY_PLL_REG2        0x5c
#define PHY_RX_REG1         0x50

/* DWC DBI */
#define DBI_RO_WR_EN        0x8bc
#define DBI_PORT_LINK_CTRL  0x710
#define DBI_LINK_WIDTH_SPEED 0x80c
#define DBI_GEN3_EQ_CONTROL 0x8a8
#define DBI_COHERENCY_CTRL3 0x8e8
#define DBI_DEBUG0          0x728
#define PCI_VENDOR_ID       0x00u
#define PCI_COMMAND         0x04u
#define PCI_CLASS_REVISION  0x08u
#define PCI_HEADER_TYPE     0x0cu
#define PCI_PRIMARY_BUS     0x18u
#define PCI_CAP_PTR         0x34u
#define PCI_BAR0            0x10u
#define PCI_CAP_ID_EXP      0x10u
#define PCI_COMMAND_MEMORY  0x0002u
#define PCI_COMMAND_MASTER  0x0004u
#define LINK_DLL_ACTIVE     BIT(13)

/* iATU unrolled region layout (stride 0x200) */
#define ATU_REGION_CTRL1    0x00
#define ATU_REGION_CTRL2    0x04
#define ATU_LBA_LO          0x08
#define ATU_LBA_HI          0x0c
#define ATU_LIMIT_LO        0x10
#define ATU_TARGET_LO       0x14
#define ATU_TARGET_HI       0x18
#define ATU_LIMIT_HI        0x20
#define ATU_ENABLE          BIT(31)
#define ATU_TYPE_MEM        0u
#define ATU_TYPE_CFG0       4u

#define PCIE_LINK_TIMEOUT_MS 2000u

/* ---- user VA layout (pcied process; clients only map BARs) ---- */
#define APMU_VA      0x54100000ULL
#define APB_PLL_VA   0x54102000ULL
#define PINCTRL_VA   0x54103000ULL
#define MPMU_VA      0x54106000ULL
#define PHY_VA(n)    (0x54300000ULL + (uintptr_t)(n) * 0x1000u)
#define DBI_VA(p)    (0x54200000ULL + (uintptr_t)(p) * 0x40000u)
#define ATU_VA(p)    (0x54201000ULL + (uintptr_t)(p) * 0x40000u)
#define LINK_VA(p)   (0x54205000ULL + (uintptr_t)(p) * 0x40000u)
#define ECAM_VA(p)   (0x54400000ULL + (uintptr_t)(p) * 0x200000u)

typedef struct {
	uint64_t dbi;
	uint64_t atu;
	uint64_t link;
	uint64_t ecam;
	uint32_t apmu_off;
	uint8_t  phy_id[2];
	unsigned phy_count;
	unsigned lanes;
	unsigned soc_port;      /* lane-mux port id (0=A, 3=D) */
	uint64_t mem_bus;       /* PCI bus address of the MEM window */
	uint64_t mem_phys;      /* CPU physical address of the MEM window */
	uint64_t mem_size;
	unsigned perst_pin, perst_func;
	unsigned clkreq_pin, clkreq_func;
} k3_pcie_port_desc_t;

static const k3_pcie_port_desc_t _ports[K3_PCIE_PORT_COUNT] = {
	[K3_PCIE_PORT0] = {
		.dbi = 0x80000000ULL, .atu = 0x80300000ULL,
		.link = 0x82900000ULL, .ecam = 0x1100000000ULL,
		.apmu_off = 0x1f0,
		.phy_id = {0, 1}, .phy_count = 2, .lanes = 4, .soc_port = 0,
		.mem_bus = 0x00110000ULL, .mem_phys = 0x1100110000ULL,
		.mem_size = 0x7fef0000ULL,
		.perst_pin = 79, .perst_func = 5,
		.clkreq_pin = 81, .clkreq_func = 5,
	},
	[K3_PCIE_PORT3] = {
		.dbi = 0x80c00000ULL, .atu = 0x80f00000ULL,
		.link = 0x82a00000ULL, .ecam = 0x1280000000ULL,
		.apmu_off = 0x1e0,
		.phy_id = {4, 0}, .phy_count = 1, .lanes = 1, .soc_port = 3,
		.mem_bus = 0x80110000ULL, .mem_phys = 0x1280110000ULL,
		.mem_size = 0x3fef0000ULL,
		.perst_pin = 3, .perst_func = 4,
		.clkreq_pin = 5, .clkreq_func = 4,
	},
};

static bool _up[K3_PCIE_PORT_COUNT];
static bool _maps_ready;
static uintptr_t _apmu;   /* register base with page offset restored */

static inline uint32_t rd(uintptr_t addr) {
	return get32((ewokos_addr_t)addr);
}
static inline void wr(uintptr_t addr, uint32_t v) {
	put32((ewokos_addr_t)addr, v);
}
static inline void update(uintptr_t addr, uint32_t mask, uint32_t set) {
	wr(addr, (rd(addr) & ~mask) | set);
}

static int map_window(uintptr_t va, uint64_t pa, uint32_t size) {
	ewokos_addr_t ret = syscall3(SYS_MEM_MAP, (ewokos_addr_t)va,
			(ewokos_addr_t)pa, (ewokos_addr_t)size);
	if (ret != (ewokos_addr_t)va) {
		klog("k3 pcie: map failed va=0x%llx pa=0x%llx size=0x%x ret=0x%llx\n",
				(unsigned long long)va, (unsigned long long)pa, size,
				(unsigned long long)ret);
		return -1;
	}
	return 0;
}

static int map_registers(void) {
	if (_maps_ready)
		return 0;
	/* APMU base 0xd4282800 is not page aligned: SYS_MEM_MAP aligns both
	 * sides down, so restore the 0x800 page offset on the returned VA. */
	if (map_window(APMU_VA, K3_APMU_PA & ~0xfffULL, 0x2000))
		return -1;
	_apmu = APMU_VA + (K3_APMU_PA & 0xfffULL);
	if (map_window(APB_PLL_VA, K3_APB_PLL_PA, 0x1000) ||
			map_window(MPMU_VA, K3_MPMU_PA, 0x1000) ||
			map_window(PINCTRL_VA, K3_PINCTRL_PA, 0x1000))
		return -1;
	for (unsigned p = 0; p < K3_PCIE_PORT_COUNT; p++) {
		const k3_pcie_port_desc_t *d = &_ports[p];
		if (map_window(DBI_VA(p), d->dbi, 0x1000) ||
				map_window(ATU_VA(p), d->atu, 0x4000))
			return -1;
		for (unsigned i = 0; i < d->phy_count; i++) {
			unsigned n = d->phy_id[i];
			if (map_window(PHY_VA(n), K3_PHY_COMBO_PA +
					(uint64_t)n * 0x100000ULL, 0x1000))
				return -1;
		}
	}
	_maps_ready = true;
	return 0;
}

static int wait_bits(uintptr_t addr, uint32_t mask, uint32_t want,
		uint32_t timeout_ms) {
	uint64_t deadline = kernel_tic_ms(0) + timeout_ms;
	for (;;) {
		if ((rd(addr) & mask) == want)
			return 0;
		if (kernel_tic_ms(0) >= deadline)
			return -1;
		usleep(1000);
	}
}

/* Enable PLL2 (3GHz, ccu-k3.c pll2_rate_tbl) if it is off, then open the
 * pll2_d6 gate that feeds the PCIe slv clock. */
static int pll2_d6_enable(void) {
	uint32_t swcr2 = rd(APB_PLL_VA + PLL2_SWCR2);
	if (!(swcr2 & PLLA_SWCR2_EN) ||
			!(rd(MPMU_VA + MPMU_POSR) & POSR_PLL2_LOCK)) {
		wr(APB_PLL_VA + PLL2_SWCR1, 0x0b3e2000u);
		wr(APB_PLL_VA + PLL2_SWCR2, swcr2 & ~0xff00u);
		wr(APB_PLL_VA + PLL2_SWCR3,
				(rd(APB_PLL_VA + PLL2_SWCR3) & ~0x7fffffffu) | 0xa0558c8cu);
		update(APB_PLL_VA + PLL2_SWCR2, PLLA_SWCR2_EN, PLLA_SWCR2_EN);
		if (wait_bits(MPMU_VA + MPMU_POSR, POSR_PLL2_LOCK, POSR_PLL2_LOCK,
				1000)) {
			klog("k3 pcie: pll2 lock timeout posr=%08x\n",
					rd(MPMU_VA + MPMU_POSR));
			return -1;
		}
	}
	update(APB_PLL_VA + PLL2_SWCR2, PLL2_D6_GATE, PLL2_D6_GATE);
	return 0;
}

/* two-step read-modify-write used by the vendor PHY init */
static void phy_rmw_seq(uintptr_t base, uint32_t off, uint32_t mask,
		uint32_t bits) {
	uint32_t v = rd(base + off);
	wr(base + off, v & ~mask);
	v = rd(base + off);
	wr(base + off, v | (bits & mask));
}

static void phy_mod_bit(uintptr_t base, uint32_t off, uint32_t mask,
		bool set) {
	update(base + off, mask, set ? mask : 0);
}

static int phy_pu_cal(void) {
	update(APB_PLL_VA + APB_SPARE_PU_CAL, APB_PU_CAL, APB_PU_CAL);
	if (wait_bits(APB_PLL_VA + APB_SPARE_PU_STATUS, APB_PU_CAL_DONE,
			APB_PU_CAL_DONE, 1000) == 0)
		return 0;
	/* calibration timeout: fixed trim override (phy-k3-pcie.c) */
	klog("k3 pcie: PHY RCAL timeout, trim override\n");
	uint32_t v = rd(APB_PLL_VA + APB_SPARE_PU_STATUS);
	v &= ~0x7ff00000u;   /* RCAL_TRIM0/1/2 only */
	v |= (0xaU << 20) | (0x6U << 24) | (0x7U << 28);
	wr(APB_PLL_VA + APB_SPARE_PU_STATUS, v);
	v = rd(APB_PLL_VA + APB_SPARE_PU_STATUS);
	wr(APB_PLL_VA + APB_SPARE_PU_STATUS, v | BIT(31));
	return 0;
}

static int phy_init(unsigned phy_id, unsigned lanes) {
	uintptr_t base = PHY_VA(phy_id);

	/* 24MHz refclock input, PLL reg2[7:4]=2 */
	update(base + PHY_PLL_REG1, 0xf000u, 0x2000u);
	phy_mod_bit(base, PHY_PLL_REG2, BIT(21), false);
	for (unsigned i = 0; i < lanes; i++)
		phy_mod_bit(base + i * PHY_LANE_OFFSET, PHY_RX_REG1, 0x3, false);
	/* refclock output to the slot */
	phy_mod_bit(base, PHY_PLL_REG2, BIT(20), true);
	wr(base + PHY_RX_REG1, 0x00006505);
	/* SSC off */
	update(base + PHY_PLL_REG1, 0x0f000000u, 0);

	for (unsigned i = 0; i < lanes; i++) {
		uintptr_t lane = base + i * PHY_LANE_OFFSET;
		phy_mod_bit(lane, 0x40, BIT(13), true);  /* tx dummy data */
		phy_mod_bit(lane, 0x04, BIT(6), false);  /* !sample after cdr */
		phy_mod_bit(lane, 0x0c, BIT(2), true);   /* dynamic lock */
	}
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x60, 0x000000ffu, 0x10);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x60, 0x0000ff00u, 0x7800);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x60, 0x00ff0000u, 0x980000);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x60, 0xff000000u, 0xdf000000);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x64, 0x000000ffu, 0xb4);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x64, 0x0000ff00u, 0x8800);
	for (unsigned i = 0; i < lanes; i++)
		phy_rmw_seq(base + i * PHY_LANE_OFFSET, 0x64, 0x00ff0000u, 0x280000);
	for (unsigned i = 0; i < lanes; i++)
		phy_mod_bit(base + i * PHY_LANE_OFFSET, PHY_CLK_CFG,
				PHY_INIT_DONE, true);

	if (wait_bits(base + PHY_CLK_CFG, PHY_PLL_READY, PHY_PLL_READY, 500)) {
		klog("k3 pcie: phy%u PLL lock timeout clk_cfg=%08x\n",
				phy_id, rd(base + PHY_CLK_CFG));
		return -1;
	}
	return 0;
}

static void pinctrl_pcie(const k3_pcie_port_desc_t *d) {
	/* MFPR = pin*4, PAD_MUX[2:0]; PCIe pads are in externally powered
	 * IO domains, no io_pd programming needed (vendor pin groups carry
	 * pinmux only). */
	update(PINCTRL_VA + d->perst_pin * 4, 0x7u, d->perst_func);
	update(PINCTRL_VA + d->clkreq_pin * 4, 0x7u, d->clkreq_func);
}

static void lane_mux(const k3_pcie_port_desc_t *d) {
	if (d->soc_port == 0) {
		update(_apmu + APMU_PCIE_SUBSYS_MGMT, MGMT_PORTA_MODE_MASK,
				MGMT_PORTA_MODE_X4);
		/* IOMMU is disabled in the board dtb: bypass for port A */
		update(_apmu + APMU_PCIE_SUBSYS_MGMT, MGMT_IOMMU_BYPASS(0),
				MGMT_IOMMU_BYPASS(0));
	} else {
		update(_apmu + APMU_PCIE_SUBSYS_MGMT, MGMT_PORTD_LANE_MASK,
				MGMT_PORTD_MODE_PCIE | MGMT_PORTA_MODE_X4);
	}
}

static uint8_t find_pcie_cap(uintptr_t cfg) {
	uint8_t cap = (uint8_t)(rd(cfg + PCI_CAP_PTR) & 0xfcu);
	for (unsigned n = 0; n < 48 && cap >= 0x40; n++) {
		uint32_t v = rd(cfg + cap);
		if ((v & 0xffu) == PCI_CAP_ID_EXP)
			return cap;
		cap = (uint8_t)((v >> 8) & 0xfcu);
	}
	return 0;
}

static void perst_assert(uintptr_t apmu_off) {
	update(_apmu + apmu_off + PCIE_CONTROL_LOGIC,
			LOGIC_IGNORE_PERSTN | LOGIC_PERSTN_OE | LOGIC_PERSTN_OUT,
			LOGIC_IGNORE_PERSTN | LOGIC_PERSTN_OE);
}

static void perst_deassert(uintptr_t apmu_off) {
	update(_apmu + apmu_off + PCIE_CONTROL_LOGIC,
			LOGIC_PERSTN_OUT | LOGIC_PERSTN_OE,
			LOGIC_PERSTN_OUT | LOGIC_PERSTN_OE);
}

/* DWC RC DBI setup: dw_pcie_setup() + dw_pcie_setup_rc() + K3 vendor bits */
static int dbi_setup_rc(uintptr_t dbi, unsigned lanes, unsigned gen) {
	uint8_t cap = find_pcie_cap(dbi);
	if (!cap) {
		klog("k3 pcie: DBI has no PCIe capability (id=%08x)\n",
				rd(dbi + PCI_VENDOR_ID));
		return -1;
	}
	update(dbi + DBI_RO_WR_EN, 1, 1);

	/* vendor/device id (K3 RC) */
	*(volatile uint16_t *)(dbi + PCI_VENDOR_ID) = 0x201f;
	*(volatile uint16_t *)(dbi + 0x02) = 0x0002;

	/* LNKCAP: max speed/width, ASPM L0s+L1 off (NVMe workaround) */
	update(dbi + cap + 0x0c, 0xfu | (0x3fu << 4) | (3u << 10),
			(gen & 0xfu) | ((lanes & 0x3fu) << 4));
	/* LNKCTL2: target link speed */
	update(dbi + cap + 0x30, 0xfu, gen & 0xfu);
	/* LNKCTL: ASPM off */
	update(dbi + cap + 0x10, 3u, 0);
	/* RTCTL: CRS software visibility.  Without it the DWC hardware-retries
	 * CRS completions while holding the AXI bus: an SSD still initializing
	 * after PERST# stalls the whole SoC on the first config read. */
	update(dbi + cap + 0x1c, 1u, 1u);

	/* PORT_LINK_CONTROL: DLL link enable, fast link off, lane mode
	 * (x1=0x1, x2=0x3, x4=0x7, x8=0xf) */
	uint32_t mode = (1u << lanes) - 1u;
	update(dbi + DBI_PORT_LINK_CTRL, BIT(7) | (0x3fu << 16),
			BIT(5) | (mode << 16));
	/* LINK_WIDTH_SPEED_CONTROL: directed width 1 lane (Linux default) */
	update(dbi + DBI_LINK_WIDTH_SPEED, 0x1f00u, BIT(8));

	/* RC BARs, interrupt pin, bus numbers, command */
	wr(dbi + PCI_BAR0, 0x00000004);
	wr(dbi + PCI_BAR0 + 4, 0);
	update(dbi + 0x3c, 0x0000ff00u, 0x00000100u);
	update(dbi + PCI_PRIMARY_BUS, 0x00ffffffu, 0x00ff0100u);
	update(dbi + PCI_COMMAND, 0xffffu, 0x0107u);
	wr(dbi + PCI_BAR0, 0);
	/* class code: PCI bridge */
	*(volatile uint16_t *)(dbi + 0x0a) = 0x0604;

	/* K3 coherency control (vendor msi_host_init) */
	update(dbi + DBI_COHERENCY_CTRL3, 0xfu << 11, 0xfu << 11);
	/* Gen3 EQ preset request vector: preset 7 */
	update(dbi + DBI_GEN3_EQ_CONTROL, 0x00ffff00u, 0x00008000u);
	/* trigger speed change */
	update(dbi + DBI_LINK_WIDTH_SPEED, BIT(17), BIT(17));

	update(dbi + DBI_RO_WR_EN, 1, 0);
	return 0;
}

static int atu_program(uintptr_t atu, unsigned index, uint64_t cpu,
		uint64_t pci, uint64_t size, uint32_t type) {
	uintptr_t r = atu + index * 0x200u;
	uint64_t limit = cpu + size - 1;
	wr(r + ATU_LBA_LO, (uint32_t)cpu);
	wr(r + ATU_LBA_HI, (uint32_t)(cpu >> 32));
	wr(r + ATU_LIMIT_LO, (uint32_t)limit);
	wr(r + ATU_TARGET_LO, (uint32_t)pci);
	wr(r + ATU_TARGET_HI, (uint32_t)(pci >> 32));
	/* K3 DWC is pre-4.60a: no UPPER_LIMIT register (Linux: "limit 4G"),
	 * regions must stay inside one 4G block. */
	wr(r + ATU_REGION_CTRL1, type);
	wr(r + ATU_REGION_CTRL2, ATU_ENABLE);
	return wait_bits(r + ATU_REGION_CTRL2, ATU_ENABLE, ATU_ENABLE, 100);
}

/* Link state is read from the DBI PCIe capability (LNKSTA DLL-active).
 * The separate phy_ahb "link" block stalls the bus on port D when its
 * AHB clock is gated, so it is never touched. */
static int link_is_up(unsigned p) {
	uint8_t cap = find_pcie_cap(DBI_VA(p));
	if (!cap)
		return 0;
	return !!(rd(DBI_VA(p) + cap + 0x10) & (LINK_DLL_ACTIVE << 16));
}

static int start_link(unsigned p) {
	const k3_pcie_port_desc_t *d = &_ports[p];
	uint8_t cap = find_pcie_cap(DBI_VA(p));
	if (!cap)
		return -1;
	/* release PHY reset and enable LTSSM; interrupts stay off (polling) */
	update(_apmu + d->apmu_off + PCIE_CLK_RESET_CONTROL,
			APP_HOLD_PHY_RST | LTSSM_EN, LTSSM_EN);
	return wait_bits(DBI_VA(p) + cap + 0x10, LINK_DLL_ACTIVE << 16,
			LINK_DLL_ACTIVE << 16, PCIE_LINK_TIMEOUT_MS);
}

int k3_pcie_power_on(enum k3_pcie_port port, unsigned max_generation) {
	if (port >= K3_PCIE_PORT_COUNT || max_generation < 1 || max_generation > 3)
		return -1;
	if (_up[port])
		return 0;
	if (map_registers())
		return -1;
	const k3_pcie_port_desc_t *d = &_ports[port];
	uintptr_t rst = _apmu + d->apmu_off + PCIE_CLK_RESET_CONTROL;
	uintptr_t logic = _apmu + d->apmu_off + PCIE_CONTROL_LOGIC;

	if (pll2_d6_enable())
		return -1;
	pinctrl_pcie(d);

	/* hold PHY in reset, stop LTSSM, toggle the core soft reset */
	update(rst, APP_HOLD_PHY_RST, APP_HOLD_PHY_RST);
	update(rst, LTSSM_EN, 0);
	update(logic, LOGIC_SOFT_RESET, LOGIC_SOFT_RESET);
	(void)rd(logic);
	usleep(2000);
	update(logic, LOGIC_SOFT_RESET, 0);

	perst_assert(d->apmu_off);

	/* bus/slv/mstr clocks on, dbi/slv/mstr resets deasserted (active low) */
	update(rst, CLK_BUS_EN | CLK_SLV_EN | CLK_MSTR_EN |
			RST_DBI | RST_SLV | RST_MSTR,
			CLK_BUS_EN | CLK_SLV_EN | CLK_MSTR_EN |
			RST_DBI | RST_SLV | RST_MSTR);
	usleep(1000);
	update(rst, AUX_PWR_DET | APP_HOLD_PHY_RST, AUX_PWR_DET);

	lane_mux(d);
	if (phy_pu_cal())
		return -1;
	for (unsigned i = 0; i < d->phy_count; i++) {
		unsigned lanes = (d->lanes >= 2) ? 2 : 1;
		if (phy_init(d->phy_id[i], lanes))
			return -1;
	}

	/* PCI CEM: PERST# asserted >=100ms after power stable */
	usleep(100000);
	perst_deassert(d->apmu_off);

	if (dbi_setup_rc(DBI_VA(port), d->lanes, max_generation))
		return -1;

	/* iATU: region 0 = CFG0 (non-shift).  The K3 "config" resource is only
	 * 64KB, so Linux uses dw_pcie_other_conf_map_bus(): the target BDF is
	 * reprogrammed per access (bus<<24|dev<<19|fn<<16) and the CPU window
	 * offset carries just the register.  Region 2 = MEM.  Bus 0 uses DBI. */
	uintptr_t atu = ATU_VA(port);
	for (unsigned i = 0; i < 4; i++)
		wr(atu + i * 0x200u + ATU_REGION_CTRL2, 0);
	if (atu_program(atu, 0, d->ecam, 0, 0x00010000ULL, ATU_TYPE_CFG0) ||
			atu_program(atu, 2, d->mem_phys, d->mem_bus, d->mem_size,
			ATU_TYPE_MEM)) {
		klog("k3 pcie: port%u iATU program failed\n", port);
		return -1;
	}

	/* Inbound: device DMA window [0,2G) -> CPU physical [4G,6G).
	 * K3 DRAM starts at 0x102000000; the NVMe driver hands the device
	 * 32-bit addresses (cpu_phys - 4G) and this window restores them.
	 * IB unrolled region 0 lives at atu+0x100; base/limit are the
	 * PCI-side (device) addresses, target is the CPU side. */
	uintptr_t ib = atu + 0x100u;
	wr(ib + ATU_LBA_LO, 0x00000000u);
	wr(ib + ATU_LBA_HI, 0x0u);
	wr(ib + ATU_LIMIT_LO, 0x7fffffffu);
	wr(ib + ATU_TARGET_LO, 0x00000000u);
	wr(ib + ATU_TARGET_HI, 0x1u);
	wr(ib + ATU_REGION_CTRL1, ATU_TYPE_MEM);
	wr(ib + ATU_REGION_CTRL2, ATU_ENABLE);

	usleep(100000);
	if (start_link(port) == 0) {
		_up[port] = true;
		uint8_t cap = find_pcie_cap(DBI_VA(port));
		klog("k3 pcie: port%u link up lnksta=%08x ltssm=%02x\n", port,
				cap ? rd(DBI_VA(port) + cap + 0x10) : 0,
				rd(DBI_VA(port) + DBI_DEBUG0) & 0x3fu);
		usleep(100000);   /* config-ready wait after link up */
		return 0;
	}

	/* one retry with a full PERST# cycle (k1_pcie_start_link_retry_setup) */
	klog("k3 pcie: port%u link training failed (ltssm=%02x), retry\n",
			port, rd(DBI_VA(port) + DBI_DEBUG0) & 0x3fu);
	update(rst, LTSSM_EN, 0);
	perst_assert(d->apmu_off);
	usleep(100000);
	perst_deassert(d->apmu_off);
	usleep(150000);
	if (start_link(port) == 0) {
		_up[port] = true;
		klog("k3 pcie: port%u link up after retry\n", port);
		usleep(100000);
		return 0;
	}
	klog("k3 pcie: port%u link down (no device?) ltssm=%02x\n",
			port, rd(DBI_VA(port) + DBI_DEBUG0) & 0x3fu);
	return -1;
}

/* ---- config space access (bus owner only) ---- */

static int ecam_map(enum k3_pcie_port port) {
	return map_window(ECAM_VA(port), _ports[port].ecam, 0x00010000u);
}

static uint32_t _cfg_bdf[K3_PCIE_PORT_COUNT] = {0xffffffffu, 0xffffffffu};

static uintptr_t cfg_addr(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, unsigned reg) {
	if (bus == 0)
		return DBI_VA(port) + (reg & ~3u);
	uint32_t bdf = (bus << 24) | (dev << 19) | (fn << 16);
	if (_cfg_bdf[port] != bdf) {
		/* full reprogram + re-enable, like U-Boot set_cfg_address() and
		 * Linux dw_pcie_other_conf_map_bus(): the DWC latches the region
		 * on the CTRL2 enable write. */
		const k3_pcie_port_desc_t *d = &_ports[port];
		uintptr_t r = ATU_VA(port);
		uint64_t limit = d->ecam + 0x00010000ULL - 1;
		wr(r + ATU_LBA_LO, (uint32_t)d->ecam);
		wr(r + ATU_LBA_HI, (uint32_t)(d->ecam >> 32));
		wr(r + ATU_LIMIT_LO, (uint32_t)limit);
		wr(r + ATU_TARGET_LO, bdf);
		wr(r + ATU_TARGET_HI, 0);
		wr(r + ATU_REGION_CTRL1, ATU_TYPE_CFG0);
		wr(r + ATU_REGION_CTRL2, ATU_ENABLE);
		(void)rd(r + ATU_REGION_CTRL2);
		_cfg_bdf[port] = bdf;
	}
	return ECAM_VA(port) + (reg & ~3u);
}

static uint32_t cfg32(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, unsigned reg) {
	return rd(cfg_addr(port, bus, dev, fn, reg));
}

static uint16_t cfg16(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, unsigned reg) {
	return (uint16_t)(cfg32(port, bus, dev, fn, reg) >> ((reg & 2u) * 8u));
}

static void cfg_write16(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, unsigned reg, uint16_t v) {
	*(volatile uint16_t *)(cfg_addr(port, bus, dev, fn, reg) + (reg & 2u)) = v;
	__asm__ volatile("fence iorw, iorw" ::: "memory");
}

static void cfg_write32(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, unsigned reg, uint32_t v) {
	wr(cfg_addr(port, bus, dev, fn, reg), v);
}

static uint64_t bar_to_phys(enum k3_pcie_port port, uint64_t bar) {
	const k3_pcie_port_desc_t *d = &_ports[port];
	if (bar >= d->mem_bus && bar < d->mem_bus + d->mem_size)
		return d->mem_phys + (bar - d->mem_bus);
	return 0;
}

static bool id_present(uint32_t id) {
	return id != 0xffffffffu && (uint16_t)id != 0;
}

/* With CRSSVE the RC returns vendor id 0x0001 while the endpoint is still
 * initializing; poll until a real id appears (PCIe allows ~1s after reset). */
static uint32_t cfg32_id_wait(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn) {
	uint64_t deadline = kernel_tic_ms(0) + 3000;
	for (;;) {
		uint32_t v = cfg32(port, bus, dev, fn, PCI_VENDOR_ID);
		if ((v & 0xffffu) != 0x0001u)
			return v;
		if (kernel_tic_ms(0) >= deadline)
			return v;
		usleep(20000);
	}
}

static void fill_device(enum k3_pcie_port port, unsigned bus, unsigned dev,
		unsigned fn, k3_pcie_device_t *out) {
	memset(out, 0, sizeof(*out));
	out->port = (uint8_t)port;
	out->bus = (uint8_t)bus;
	out->device = (uint8_t)dev;
	out->function = (uint8_t)fn;
	uint32_t id = cfg32(port, bus, dev, fn, PCI_VENDOR_ID);
	uint32_t class_rev = cfg32(port, bus, dev, fn, PCI_CLASS_REVISION);
	uint32_t hdr = cfg32(port, bus, dev, fn, PCI_HEADER_TYPE);
	out->vendor_id = (uint16_t)id;
	out->device_id = (uint16_t)(id >> 16);
	out->class_code = class_rev >> 8;
	out->revision = (uint8_t)class_rev;
	out->header_type = (uint8_t)(hdr >> 16);
	out->subsystem_vendor = cfg16(port, bus, dev, fn, 0x2c);
	out->subsystem_device = cfg16(port, bus, dev, fn, 0x2e);
	out->command = cfg16(port, bus, dev, fn, PCI_COMMAND);
	uint8_t cap = find_pcie_cap(cfg_addr(port, bus, dev, fn, 0));
	out->pcie_cap = cap;
	if (cap) {
		uint32_t link = cfg32(port, bus, dev, fn, cap + 0x10) >> 16;
		out->link_speed = (uint8_t)(link & 0xfu);
		out->link_width = (uint8_t)((link >> 4) & 0x3fu);
	}
}

/* BAR sizing: write all-ones, read back the mask, restore. */
static int size_bars(k3_pcie_device_t *d, uint32_t attr[6]) {
	enum k3_pcie_port port = (enum k3_pcie_port)d->port;
	unsigned bars = (d->header_type & 0x7fu) == 1 ? 2 : 6;
	memset(d->bar, 0, sizeof(d->bar));
	memset(d->bar_phys, 0, sizeof(d->bar_phys));
	memset(d->bar_size, 0, sizeof(d->bar_size));
	for (unsigned i = 0; i < bars; i++) {
		unsigned reg = PCI_BAR0 + i * 4;
		uint32_t low = cfg32(port, d->bus, d->device, d->function, reg);
		bool wide = !(low & 1) && (low & 6) == 4;
		uint32_t high = 0, mask_high = 0;
		if (wide && i + 1 >= bars)
			return -1;
		if (wide)
			high = cfg32(port, d->bus, d->device, d->function, reg + 4);
		cfg_write32(port, d->bus, d->device, d->function, reg, 0xffffffffu);
		if (wide)
			cfg_write32(port, d->bus, d->device, d->function, reg + 4,
					0xffffffffu);
		uint32_t mask = cfg32(port, d->bus, d->device, d->function, reg);
		if (wide)
			mask_high = cfg32(port, d->bus, d->device, d->function, reg + 4);
		cfg_write32(port, d->bus, d->device, d->function, reg, low);
		if (wide)
			cfg_write32(port, d->bus, d->device, d->function, reg + 4, high);
		if (low & 1)
			continue;   /* no IO aperture on these hosts */
		uint64_t size;
		if (wide) {
			uint64_t bits = ((uint64_t)mask_high << 32) | (mask & ~0xfULL);
			size = bits ? ~bits + 1 : 0;
		} else {
			uint32_t bits = mask & ~0xfu;
			size = bits ? (uint32_t)(~bits + 1) : 0;
		}
		if (size) {
			if (size > _ports[port].mem_size || (size & (size - 1)))
				return -1;
			d->bar_size[i] = (uint32_t)size;
			attr[i] = low & 0xf;
			klog("k3 pcie: port%u %02x:%02x.%u BAR%u size=%08x flags=%x\n",
					port, d->bus, d->device, d->function, i,
					d->bar_size[i], attr[i]);
		}
		if (wide)
			i++;
	}
	return 0;
}

static uint64_t align_up(uint64_t v, uint64_t a) {
	return (v + a - 1) & ~(a - 1);
}

/* Cold resource assignment for the direct endpoint on bus 1: allocate BARs
 * from the MEM window, program the root port bridge window, enable decode. */
static int assign_resources(enum k3_pcie_port port, k3_pcie_device_t *devices,
		int count, unsigned flags) {
	const k3_pcie_port_desc_t *d = &_ports[port];
	uint32_t attr[8][6] = {{0}};
	uint64_t next = d->mem_bus;
	if (count > 8)
		return -1;
	for (int i = 0; i < count; i++) {
		k3_pcie_device_t *dev = &devices[i];
		if (dev->bus == 0)
			continue;
		dev->command &= ~7u;
		cfg_write16(port, dev->bus, dev->device, dev->function,
				PCI_COMMAND, dev->command);
		if (size_bars(dev, attr[i]))
			return -1;
		for (unsigned bar = 0; bar < 6; bar++) {
			uint64_t size = dev->bar_size[bar];
			if (!size)
				continue;
			uint64_t addr = align_up(next, size);
			if (addr + size > d->mem_bus + d->mem_size)
				return -1;
			dev->bar[bar] = addr;
			dev->bar_phys[bar] = bar_to_phys(port, addr);
			next = addr + size;
		}
	}
	/* endpoint BARs */
	for (int i = 0; i < count; i++) {
		k3_pcie_device_t *dev = &devices[i];
		if (dev->bus == 0)
			continue;
		for (unsigned bar = 0; bar < 6; bar++) {
			if (!dev->bar_size[bar])
				continue;
			unsigned reg = PCI_BAR0 + bar * 4;
			uint32_t v = (uint32_t)dev->bar[bar] | attr[i][bar];
			cfg_write32(port, dev->bus, dev->device, dev->function, reg, v);
			if ((attr[i][bar] & 6) == 4)
				cfg_write32(port, dev->bus, dev->device, dev->function,
						reg + 4, (uint32_t)(dev->bar[bar] >> 32));
			if (cfg32(port, dev->bus, dev->device, dev->function, reg) != v)
				return -1;
			klog("k3 pcie: port%u %02x:%02x.%u BAR%u=%08x cpu=%llx\n",
					port, dev->bus, dev->device, dev->function, bar, v,
					(unsigned long long)dev->bar_phys[bar]);
		}
		if (flags & K3_PCIE_DISABLE_ASPM && dev->pcie_cap)
			cfg_write16(port, dev->bus, dev->device, dev->function,
					dev->pcie_cap + 0x10,
					(uint16_t)(cfg16(port, dev->bus, dev->device,
					dev->function, dev->pcie_cap + 0x10) & ~3u));
	}
	/* root port bridge memory window (DBI is the real bus 0) */
	uintptr_t dbi = DBI_VA(port);
	uint32_t window = next > d->mem_bus ?
			(((uint32_t)(d->mem_bus >> 16) & 0xfff0u) |
			 ((uint32_t)(next - 1) & 0xfff00000u)) : 0x0000fff0u;
	wr(dbi + 0x20, window);
	wr(dbi + 0x24, 0x0000fff0u);   /* pref base > limit: unused */
	wr(dbi + 0x28, 0);
	wr(dbi + 0x2c, 0);
	*(volatile uint16_t *)(dbi + PCI_COMMAND) =
			(uint16_t)((rd(dbi + PCI_COMMAND) & ~7u) |
			PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
	__asm__ volatile("fence iorw, iorw" ::: "memory");
	for (int i = 0; i < count; i++) {
		k3_pcie_device_t *dev = &devices[i];
		if (dev->bus == 0)
			continue;
		if (flags & K3_PCIE_ENABLE_MEMORY)
			dev->command |= PCI_COMMAND_MEMORY;
		if (flags & K3_PCIE_ENABLE_MASTER)
			dev->command |= PCI_COMMAND_MASTER;
		cfg_write16(port, dev->bus, dev->device, dev->function,
				PCI_COMMAND, dev->command);
		dev->command = cfg16(port, dev->bus, dev->device, dev->function,
				PCI_COMMAND);
	}
	klog("k3 pcie: port%u resources ready bus=%llx..%llx\n", port,
			(unsigned long long)d->mem_bus, (unsigned long long)next);
	return 0;
}

int k3_pcie_probe(enum k3_pcie_port port, k3_pcie_device_t *out, size_t max,
		unsigned flags) {
	if (port >= K3_PCIE_PORT_COUNT || !out || !max)
		return -1;
	if ((flags & K3_PCIE_POWER_ON) && k3_pcie_power_on(port, 3))
		return -1;
	if (!_up[port])
		return -2;
	if (ecam_map(port))
		return -1;
	if (!link_is_up(port))
		return -2;
	int found = 0;
	/* bus 0: the DesignWare root port itself (via DBI) */
	uint32_t id = cfg32(port, 0, 0, 0, PCI_VENDOR_ID);
	if (id_present(id) && (size_t)found < max)
		fill_device(port, 0, 0, 0, &out[found++]);
	/* bus 1: direct endpoint.  Unused device selects can alias the live
	 * endpoint on this RC, so only device 0 is walked. */
	for (unsigned fn = 0; fn < 8 && (size_t)found < max; fn++) {
		id = cfg32_id_wait(port, 1, 0, fn);
		klog("k3 pcie: port%u bus1 fn%u id=%08x\n", port, fn, id);
		if (!id_present(id))
			continue;
		fill_device(port, 1, 0, fn, &out[found++]);
		if (fn == 0 && !(out[found - 1].header_type & 0x80u))
			break;
	}
	if (flags & K3_PCIE_ASSIGN_RESOURCES) {
		if (assign_resources(port, out, found, flags))
			return -3;
	}
	return found;
}

int k3_pcie_map_bar(const k3_pcie_device_t *device, unsigned bar,
		uintptr_t virtual_address, uint32_t size) {
	if (!device || bar >= 6 || !size || !device->bar_phys[bar] ||
			device->port >= K3_PCIE_PORT_COUNT)
		return -1;
	const k3_pcie_port_desc_t *d = &_ports[device->port];
	if (device->bar[bar] < d->mem_bus ||
			device->bar[bar] >= d->mem_bus + d->mem_size)
		return -1;
	uint64_t aperture = d->mem_size - (device->bar[bar] - d->mem_bus);
	if ((device->bar_size[bar] && size > device->bar_size[bar]) ||
			(uint64_t)size > aperture)
		return -1;
	return map_window(virtual_address, device->bar_phys[bar], size);
}

/* ---- read-only client helpers ---- */

static int service_pid_wait(void) {
	/* pcied publishes the node only after both ports finish probing; with
	 * no device present each port spends ~4.5s in link timeout + retry. */
	for (unsigned i = 0; i < 300; i++) {
		int pid = dev_get_pid(K3_PCIE_SERVICE_NODE);
		if (pid >= 0)
			return pid;
		usleep(50000);
	}
	return -1;
}

int k3_pcie_service_get_count(void) {
	int pid = service_pid_wait();
	if (pid < 0)
		return -1;
	proto_t out;
	PF->init(&out);
	int ret = dev_cntl_by_pid(pid, K3_PCIE_CMD_GET_COUNT, NULL, &out);
	if (ret == 0)
		ret = proto_read_int(&out);
	PF->clear(&out);
	return ret;
}

int k3_pcie_service_get_device(unsigned index, k3_pcie_device_t *out_device) {
	if (!out_device)
		return -1;
	int pid = service_pid_wait();
	if (pid < 0)
		return -1;
	proto_t in, out;
	PF->init(&in)->addi(&in, (int32_t)index);
	PF->init(&out);
	int ret = dev_cntl_by_pid(pid, K3_PCIE_CMD_GET_DEVICE, &in, &out);
	if (ret == 0) {
		int32_t size;
		void *data = proto_read(&out, &size);
		if (!data || size != (int32_t)sizeof(*out_device))
			ret = -1;
		else
			memcpy(out_device, data, sizeof(*out_device));
	}
	PF->clear(&in);
	PF->clear(&out);
	return ret;
}