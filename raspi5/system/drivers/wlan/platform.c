/*
 * Raspberry Pi 5 (BCM2712) WiFi platform glue.
 *
 * Same CYW43455 radio as Pi4; only the SDIO bus wiring differs. All facts
 * below come from the official device tree (arch/arm64/boot/dts/broadcom/
 * bcm2712.dtsi + bcm2712-rpi-5-b.dts) and the matching linux drivers
 * (pinctrl-bcm2712.c, gpio-brcmstb.c, sdhci-brcmstb.c).
 */
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <unistd.h>
#include <string.h>
#include <arch/bcm2712/mmio.h>
#include <bcm2712_platform.h>
#include <utils/log.h>

#include <types.h>
#include "platform.h"

/*
 * BCM2712 SoC pinctrl. One 4-bit fsel field per pin: fsel 0 = GPIO and
 * fsel N = the N-th entry of that pin's function list (1-based). The
 * register layout and the fsel value of "sd2" both differ by SoC stepping
 * (upstream pinctrl-bcm2712.c: bcm2712_c0_gpio_pin_regs/funcs vs
 * bcm2712_d0_...): the firmware picks the dtb per stepping, and the
 * "brcm,bcm2712-pinctrl" compatible maps to the C0 tables. Both layouts
 * are kept here and selected at runtime (see pi5_platform_set_d0).
 *
 * Register/bit positions decoded from the upstream tables:
 *   mux_bit  = mr*32 + mb*4  -> reg = mr*4, shift = mb*4
 *   pull_bit = pr*32 + pb*2  -> reg = pr*4, shift = pb*2
 *   pull field: 0 none, 1 down, 2 up
 */
#define PI5_PINCTRL_BASE    (_mmio_base + PI5_PINCTRL_OFF)
#define PI5_FSEL_MASK       0xf
#define PI5_PULL_NONE       0
#define PI5_PULL_UP         2
#define PI5_PULL_MASK       0x3

#define PI5_GIO_BASE        (_mmio_base + PI5_GIO_OFF)
#define GIO_ODEN            0x00
#define GIO_DATA            0x04
#define GIO_IODIR           0x08
#define GIO_BANK_SIZE       0x20
#define WL_REG_ON_BIT       (1u << 28)

static void pinctrl_field_set(uint32_t reg, uint32_t shift, uint32_t mask,
        uint32_t val)
{
    uint32_t v = readl(PI5_PINCTRL_BASE + reg);
    v &= ~(mask << shift);
    v |= val << shift;
    writel(v, PI5_PINCTRL_BASE + reg);
}


/*
 * Two layouts, decoded from the upstream pinctrl tables (pinctrl-bcm2712.c):
 *   mux_bit  = mr*32 + mb*4  -> reg = mr*4, shift = mb*4
 *   pull_bit = pr*32 + pb*2  -> reg = pr*4, shift = pb*2
 * and fsel = index of the function in that pin's function list (1-based,
 * fsel 0 is plain gpio).
 */
typedef struct {
    uint8_t fsel_reg, fsel_shift, fsel_val;
    uint8_t pull_reg, pull_shift, pull_val;
} pi5_pin_cfg_t;

/* C0 / generic "brcm,bcm2712-pinctrl" (bcm2712_c0_gpio_pin_funcs):
   sd2 is the 4th function on gpio30/31/32/34 and the 3rd on 33/35;
   all six pulls live in reg 0x24. */
static const pi5_pin_cfg_t _sd2_c0[6] = {
    { 0x0c, 24, 4, 0x24, 14, PI5_PULL_NONE },   /* gpio30 clk  */
    { 0x0c, 28, 4, 0x24, 16, PI5_PULL_UP   },   /* gpio31 cmd  */
    { 0x10,  0, 4, 0x24, 18, PI5_PULL_UP   },   /* gpio32 dat0 */
    { 0x10,  4, 3, 0x24, 20, PI5_PULL_UP   },   /* gpio33 dat1 */
    { 0x10,  8, 4, 0x24, 22, PI5_PULL_UP   },   /* gpio34 dat2 */
    { 0x10, 12, 3, 0x24, 24, PI5_PULL_UP   },   /* gpio35 dat3 */
};

/* D0 "brcm,bcm2712d0-pinctrl": sd2 is the first function on all six pins. */
static const pi5_pin_cfg_t _sd2_d0[6] = {
    { 0x08, 24, 1, 0x14, 24, PI5_PULL_NONE },
    { 0x08, 28, 1, 0x14, 26, PI5_PULL_UP   },
    { 0x0c,  0, 1, 0x14, 28, PI5_PULL_UP   },
    { 0x0c,  4, 1, 0x18,  0, PI5_PULL_UP   },
    { 0x0c,  8, 1, 0x18,  2, PI5_PULL_UP   },
    { 0x0c, 12, 1, 0x18,  4, PI5_PULL_UP   },
};

/* WL_REG_ON (gpio28) must be plain gpio before it is toggled: fsel 0 on both
   steppings, but the field sits in a different register. */
static const struct { uint8_t reg, shift; } _wl_on_fsel[2] = {
    { 0x0c, 16 },   /* C0: GPIO_REGS(28, 3, 4, ...) */
    { 0x08, 16 },   /* D0: GPIO_REGS(28, 2, 4, ...) */
};

static bool _d0;

void pi5_platform_set_d0(bool d0) { _d0 = d0; }
bool pi5_platform_is_d0(void) { return _d0; }







void pi5_platform_pins(void)
{
    const pi5_pin_cfg_t* cfg = _d0 ? _sd2_d0 : _sd2_c0;
    unsigned int i;

    /* radio enable first: it has to be muxed to gpio before it is driven */
    pinctrl_field_set(_wl_on_fsel[_d0 ? 1 : 0].reg,
            _wl_on_fsel[_d0 ? 1 : 0].shift, PI5_FSEL_MASK, 0);

    for (i = 0; i < 6; i++) {
        pinctrl_field_set(cfg[i].fsel_reg, cfg[i].fsel_shift,
                PI5_FSEL_MASK, cfg[i].fsel_val);
        pinctrl_field_set(cfg[i].pull_reg, cfg[i].pull_shift,
                PI5_PULL_MASK, cfg[i].pull_val);
    }

}

/*
 * "gio" brcmstb-gpio bank 0 @ 0x7d508500 (main window offset 0x01508500).
 * Per-bank registers at stride 0x20: ODEN 0x00, DATA 0x04, IODIR 0x08;
 * IODIR bit 1 = input. WL_REG_ON is gio GPIO28, active high, and feeds a
 * fixed 3.3V regulator with a 150ms startup delay (wl_on_reg in the dts).
 */

void pi5_platform_reg_on(bool on)
{
    /* push-pull output: open-drain off, direction out */
    writel(readl(PI5_GIO_BASE + GIO_ODEN) & ~WL_REG_ON_BIT,
            PI5_GIO_BASE + GIO_ODEN);
    writel(readl(PI5_GIO_BASE + GIO_IODIR) & ~WL_REG_ON_BIT,
            PI5_GIO_BASE + GIO_IODIR);

    if (on)
        writel(readl(PI5_GIO_BASE + GIO_DATA) | WL_REG_ON_BIT,
                PI5_GIO_BASE + GIO_DATA);
    else
        writel(readl(PI5_GIO_BASE + GIO_DATA) & ~WL_REG_ON_BIT,
                PI5_GIO_BASE + GIO_DATA);

}

/*
 * Map the SDHCI window (both hosts) into this process at the same virtual
 * offset the kernel uses, mirroring the proven i2c/uartd RP1 mapping
 * pattern.
 */
int pi5_platform_map(void)
{
    sys_info_t sysinfo;
    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo);
    _mmio_base = sysinfo.mmio.v_base;
    /* kernel-published SoC stepping (sys_info.platform_data); absent on an
       old kernel (magic mismatch) -> keep the default layout and let
       brcm_init()'s retry handle it */
    {
        bcm2712_platform_data_t pd;
        memcpy(&pd, sysinfo.platform_data, sizeof(pd));
        if(pd.magic == BCM2712_PLATFORM_DATA_MAGIC &&
                pd.version >= BCM2712_PLATFORM_DATA_VERSION) {
            if(pd.stepping == BCM2712_STEP_D0) {
                _d0 = true;
                brcm_log("wlan: kernel stepping=D0\n");
            } else if(pd.stepping == BCM2712_STEP_C) {
                _d0 = false;
                brcm_log("wlan: kernel stepping=C\n");
            } else {
                brcm_log("wlan: kernel stepping=unknown, using default C with retry\n");
            }
        } else {
            brcm_log("wlan: no stepping from kernel, using default C with retry\n");
        }
    }

    ewokos_addr_t want = (ewokos_addr_t)_mmio_base + PI5_EMMC_WIN_OFF;
    ewokos_addr_t mapped = syscall3(SYS_MEM_MAP, want,
            (ewokos_addr_t)PI5_EMMC_PHY_WIN,
            (ewokos_addr_t)PI5_EMMC_WIN_SIZE);
    if (mapped != want) {
        brcm_log("wlan: SDIO window map failed got=0x%lx want=0x%lx\n",
                (unsigned long)mapped, (unsigned long)want);
        return -1;
    }
    return 0;
}

/*
 * sdio2 vendor cfg registers, second reg range of the sdhci node (+0x400).
 * The WiFi chip is non-removable; force card presence exactly like
 * sdhci_brcmstb_cfginit_2712() does for MMC_CAP_NONREMOVABLE, otherwise
 * SDHCI_PRESENT_STATE never reports a card and the host stays gated.
 */
#define PI5_SDIO_CFG_BASE   (_mmio_base + PI5_EMMC_WIN_OFF + PI5_WLAN_SDIO_CFG_OFF)
#define SDIO_CFG_CTRL               0x00
#define  SDIO_CFG_CTRL_SDCD_N_TEST_EN  (1u << 31)
#define  SDIO_CFG_CTRL_SDCD_N_TEST_LEV (1u << 30)

void pi5_platform_power_cycle(void)
{
    /* dts wl_on_reg: enable-active-high, 150ms startup delay after release */
    pi5_platform_reg_on(false);
    usleep(10000);
    pi5_platform_reg_on(true);
    usleep(250000);
}

void pi5_platform_force_card_present(void)
{
    uint32_t v = readl(PI5_SDIO_CFG_BASE + SDIO_CFG_CTRL);
    v &= ~SDIO_CFG_CTRL_SDCD_N_TEST_LEV;
    v |= SDIO_CFG_CTRL_SDCD_N_TEST_EN;
    writel(v, PI5_SDIO_CFG_BASE + SDIO_CFG_CTRL);
}
