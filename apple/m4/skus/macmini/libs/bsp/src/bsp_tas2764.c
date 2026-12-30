/*
 * bsp_tas2764.c - Apple SN012776 (TI TAS2764 family) speaker amp on M4 i2c3.
 *
 * The amp is multi-page (8-bit register + 8-bit value, page in reg 0x00).
 * Ported from the Linux tas2764 driver with the Apple SN012776 init quirks.
 */
#include <bsp/bsp_tas2764.h>
#include <bsp/bsp_i2c.h>
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <string.h>

#define TAS_ADDR 0x38
#define TAS_SPEAKER_ENABLE_GPIO 122

#define TAS_REG(page, reg) ((uint16_t)((page) * 128u + (reg)))

#define REG_PAGE          TAS_REG(0, 0x00)
#define REG_SW_RST        TAS_REG(0, 0x01)
#define REG_PWR_CTRL      TAS_REG(0, 0x02)
#define REG_CHNL_0        TAS_REG(0, 0x03)
#define REG_DC_BLK0       TAS_REG(0, 0x04)
#define REG_DC_BLK1       TAS_REG(0, 0x05)
#define REG_INT_LTCH0     TAS_REG(0, 0x49)
#define REG_INT_LTCH1     TAS_REG(0, 0x4a)
#define REG_INT_LTCH1_0   TAS_REG(0, 0x4b)
#define REG_INT_LTCH2     TAS_REG(0, 0x4f)
#define REG_INT_LTCH3     TAS_REG(0, 0x50)
#define REG_INT_LTCH4     TAS_REG(0, 0x51)
#define REG_INT_CLK_CFG   TAS_REG(0, 0x5c)
#define INT_CLK_CFG_IRQZ_CLR 0x04u
#define REG_MISC_CFG2     TAS_REG(0, 0x07)
#define REG_TDM_CFG0      TAS_REG(0, 0x08)
#define REG_TDM_CFG1      TAS_REG(0, 0x09)
#define REG_TDM_CFG2      TAS_REG(0, 0x0a)
#define REG_TDM_CFG4      TAS_REG(0, 0x0d)
#define REG_TDM_CFG5      TAS_REG(0, 0x0e)
#define REG_TDM_CFG6      TAS_REG(0, 0x0f)
#define REG_DVC           TAS_REG(0, 0x1a)
#define REG_TEMP          TAS_REG(0, 0x56)
#define REG_CLK_CFG       TAS_REG(0, 0x60)

#define PWR_MASK          0x07u
#define PWR_ACTIVE        0x00u
#define PWR_MUTE          0x01u
#define PWR_SHUTDOWN      0x02u
#define PWR_BOP_SRC       0x80u

static bsp_i2c_t _bus;
static int _ready;
static uint8_t _page;
static uint8_t _last_pwr, _last_temp;

static inline uint64_t now_ns(void) {
    uint64_t t = 0;
    kernel_tic_nsec(&t);
    return t;
}

static void delay_us(uint32_t us) {
    uint64_t end = now_ns() + (uint64_t)us * 1000ULL;
    while ((int64_t)(now_ns() - end) < 0)
        __asm__ volatile("yield" ::: "memory");
}

static int select_page(uint8_t page) {
    if (_page == page)
        return 0;
    int ret = bsp_i2c_reg8_write8(&_bus, TAS_ADDR, REG_PAGE, page);
    if (ret == 0)
        _page = page;
    return ret;
}

int bsp_tas2764_read(uint16_t reg, uint8_t* val) {
    if (!_ready)
        return -1;
    uint8_t page = (uint8_t)(reg >> 7);
    uint8_t addr = (uint8_t)(reg & 0x7f);
    if (select_page(page))
        return -1;
    return bsp_i2c_reg8_read8(&_bus, TAS_ADDR, addr, val);
}

int bsp_tas2764_write(uint16_t reg, uint8_t val) {
    if (!_ready)
        return -1;
    uint8_t page = (uint8_t)(reg >> 7);
    uint8_t addr = (uint8_t)(reg & 0x7f);
    if (select_page(page))
        return -1;
    return bsp_i2c_reg8_write8(&_bus, TAS_ADDR, addr, val);
}

int bsp_tas2764_update_bits(uint16_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int ret = bsp_tas2764_read(reg, &cur);
    if (ret)
        return ret;
    cur = (uint8_t)((cur & ~mask) | (val & mask));
    return bsp_tas2764_write(reg, cur);
}

static int init_quirks(void) {
    static const struct { uint16_t reg; uint8_t val; } seq[] = {
        { TAS_REG(0x00, 0x35), 0xb0 },
        { TAS_REG(0x00, 0x6b), 0x41 },
        { TAS_REG(0x00, 0x76), 0x00 },
        { TAS_REG(0x01, 0x33), 0x80 },
        { TAS_REG(0x01, 0x37), 0x3a },
        { TAS_REG(0x06, 0x14), 0x00 },
        { TAS_REG(0x06, 0x15), 0x13 },
        { TAS_REG(0x06, 0x16), 0x52 },
        { TAS_REG(0x06, 0x17), 0x00 },
        { TAS_REG(0x06, 0x18), 0xe4 },
        { TAS_REG(0x06, 0x19), 0x0c },
        { TAS_REG(0x06, 0x16), 0xaa },
        { TAS_REG(0x06, 0x1b), 0x00 },
        { TAS_REG(0x06, 0x1c), 0x12 },
        { TAS_REG(0x06, 0x1d), 0xa0 },
        { TAS_REG(0x06, 0x1e), 0xd8 },
        { TAS_REG(0x06, 0x1f), 0x00 },
        { TAS_REG(0xfd, 0x0d), 0x0d },
        { TAS_REG(0xfd, 0x6c), 0x02 },
        { TAS_REG(0xfd, 0x6d), 0x0f },
        { TAS_REG(0xfd, 0x0d), 0x00 },
    };
    for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        if (bsp_tas2764_write(seq[i].reg, seq[i].val) != 0) {
            klog("tas2764: quirk write %04x failed\n", seq[i].reg);
            return -1;
        }
    }
    return 0;
}

int bsp_tas2764_init(bsp_tas2764_info_t* info) {
    if (info)
        memset(info, 0, sizeof(*info));
    if (_ready) {
        if (info) {
            info->pwr_ctrl = _last_pwr;
            info->rev = _last_temp;
            info->ready = 1;
        }
        return 0;
    }
    if (bsp_i2c_init(&_bus, 1) != 0) {
        klog("tas2764: i2c init failed\n");
        return -1;
    }
    bsp_gpio_config(TAS_SPEAKER_ENABLE_GPIO, GPIO_OUTPUT);
    bsp_gpio_write(TAS_SPEAKER_ENABLE_GPIO, 1);
    delay_us(2000);

    /* SW reset needs the page cache invalidated. */
    _page = 0xff;
    uint8_t dummy = 0;
    int sr = bsp_i2c_reg8_read8(&_bus, TAS_ADDR, REG_SW_RST, &dummy);
    if (sr != 0) {
        klog("tas2764: no I2C ack (%d)\n", sr);
        return -2;
    }
    _ready = 1;
    bsp_tas2764_write(REG_SW_RST, 1);
    delay_us(2000);
    _page = 0xff;

    uint8_t pwr = 0, temp = 0;
    int r1 = bsp_tas2764_read(REG_PWR_CTRL, &pwr);
    int r2 = bsp_tas2764_read(REG_TEMP, &temp);
    klog("tas2764: pwr=%02x (r=%d) temp=%02x (r=%d)\n", pwr, r1, temp, r2);
    if (r1 != 0) {
        _ready = 0;
        return -3;
    }

    /* SN012776 uses PVDD as its brownout source; speaker stays in shutdown. */
    if (bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_BOP_SRC, PWR_BOP_SRC))
        return -4;
    if (init_quirks() != 0)
        return -5;
    /* J773g ADT audio-speaker: brownout-prevention block + DC blockers. */
    static const uint8_t bop_cfg[24] = {
        0x01, 0x32, 0x02, 0x22, 0x83, 0x2d, 0x80, 0x02,
        0x06, 0x32, 0x46, 0x30, 0x02, 0x06, 0x38, 0x40,
        0x30, 0x02, 0x06, 0x3e, 0x37, 0x30, 0xff, 0xe6,
    };
    for (unsigned i = 0; i < sizeof(bop_cfg); i++) {
        if (bsp_tas2764_write(TAS_REG(0, 0x1d + i), bop_cfg[i]) != 0) {
            klog("tas2764: BOP write %u failed\n", i);
            return -5;
        }
    }
    if (bsp_tas2764_write(REG_DC_BLK0, 0x01) ||
        bsp_tas2764_write(REG_DC_BLK1, 0x41))
        return -5;
    /* J773g speaker-config.amp_gain = 15, CHNL_0 gain field bits 5:1. */
    if (bsp_tas2764_update_bits(REG_CHNL_0, 0x3e, 15u << 1))
        return -5;
    if (bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_MASK, PWR_SHUTDOWN))
        return -6;
    if (bsp_tas2764_update_bits(REG_TDM_CFG0, 0x40, 0x40))
        return -7; /* fixed 250-BCLK ratio */
    bsp_tas2764_write(REG_CLK_CFG, 0x30);
    if (bsp_tas2764_read(REG_PWR_CTRL, &pwr) != 0)
        return -8;
    _last_pwr = pwr;
    _last_temp = temp;
    if (info) {
        info->pwr_ctrl = pwr;
        info->rev = temp;
        info->ready = 1;
    }
    return 0;
}

int bsp_tas2764_read_faults(uint8_t latched[6]) {
    if (!_ready || !latched)
        return -1;
    static const uint16_t regs[6] = {
        REG_INT_LTCH0, REG_INT_LTCH1, REG_INT_LTCH1_0,
        REG_INT_LTCH2, REG_INT_LTCH3, REG_INT_LTCH4,
    };
    for (int i = 0; i < 6; i++) {
        if (bsp_tas2764_read(regs[i], &latched[i]) != 0)
            return -1;
    }
    return 0;
}

int bsp_tas2764_clear_faults(void) {
    if (!_ready)
        return -1;
    /* Linux tas2764_irq: pulse IRQZ_CLR to release the latched INT_LTCH*. */
    if (bsp_tas2764_update_bits(REG_INT_CLK_CFG, INT_CLK_CFG_IRQZ_CLR, 0))
        return -1;
    delay_us(1000);
    if (bsp_tas2764_update_bits(REG_INT_CLK_CFG, INT_CLK_CFG_IRQZ_CLR,
            INT_CLK_CFG_IRQZ_CLR))
        return -1;
    return 0;
}

int bsp_tas2764_set_unmuted(int unmuted) {
    if (!_ready)
        return -1;
    if (unmuted) {
        /* Linux tas2764_mute(): stage through MUTE before ACTIVE. */
        if (bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_MASK, PWR_MUTE))
            return -1;
        return bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_MASK, PWR_ACTIVE);
    }
    /* Mute, allow ramp-down, then software shutdown and let it settle. */
    if (bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_MASK, PWR_MUTE))
        return -1;
    delay_us(6500);
    if (bsp_tas2764_update_bits(REG_PWR_CTRL, PWR_MASK, PWR_SHUTDOWN))
        return -1;
    delay_us(2500);
    return 0;
}

int bsp_tas2764_set_volume(uint8_t dvc) {
    if (!_ready)
        return -1;
    return bsp_tas2764_write(REG_DVC, dvc);
}

int bsp_tas2764_configure_48k(void) {
    if (!_ready)
        return -1;
    /* I2S IB_IF 48 kHz (AOP link is I2S IB_IF / clock provider), 32-bit
     * slots, 250-BCLK fixed ratio.  Matches Linux tas2764_set_fmt(0x1401):
     * FRAME_START=0, RX falling (TDM_CFG1 bit0=1), TX rising (CFG4 bit0=0),
     * start slot 1 (TDM_CFG1[5:1]=1). */
    int r = 0;
    r |= bsp_tas2764_update_bits(REG_TDM_CFG0, 0x2fu | 0x40u, 0x08u | 0x40u);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG0, 0x01, 0);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG1, 0x3f, 0x03);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG2, 0x0f, 0x0e);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG4, 0x01, 0x00);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG5, 0x40, 0x00);
    r |= bsp_tas2764_update_bits(REG_TDM_CFG6, 0x40, 0x00);
    r |= bsp_tas2764_write(REG_CLK_CFG, 0x30);
    return r ? -1 : 0;
}
