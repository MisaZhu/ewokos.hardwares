/*
 * bsp_tas2764.c - Apple SN012776 (TI TAS2764 family) speaker amps on M4 i2c3.
 *
 * MacBook Pro J604 has six amps at 0x38..0x3d on i2c3 (LW1, LW2, LT, RW1,
 * RW2, RT in address order).  Each amp is multi-page (8-bit register + 8-bit
 * value, page in reg 0x00).  Ported from the Linux tas2764 driver with the
 * Apple SN012776 init quirks; high-level operations apply to all present amps.
 */
#include <bsp/bsp_tas2764.h>
#include <bsp/bsp_i2c.h>
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <string.h>

#define TAS_AMPS 6
/* J604 speaker_sdz: shared active-high shutdown line, AP GPIO15 (flattened
 * index 122 across nub+smc+aop banks).  All six amps stay in shutdown until
 * this line is driven high. */
#define TAS_SPEAKER_SDZ_GPIO 122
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
#define REG_TDM_CFG3      TAS_REG(0, 0x0c)
#define REG_TDM_CFG4      TAS_REG(0, 0x0d)
#define REG_TDM_CFG5      TAS_REG(0, 0x0e)
#define REG_TDM_CFG6      TAS_REG(0, 0x0f)
#define REG_DVC           TAS_REG(0, 0x1a)
#define REG_TEMP          TAS_REG(0, 0x56)
#define REG_CLK_CFG       TAS_REG(0, 0x60)
#define REG_SDOUT_HIZ_1   TAS_REG(1, 0x3d)
#define REG_SDOUT_HIZ_9   TAS_REG(1, 0x45)
#define SDOUT_HIZ_FORCE0  0x80u

#define PWR_MASK          0x07u
#define PWR_ACTIVE        0x00u
#define PWR_MUTE          0x01u
#define PWR_SHUTDOWN      0x02u
#define PWR_BOP_SRC       0x80u

static const uint8_t TAS_ADDRS[TAS_AMPS] = {
    0x38, 0x39, 0x3a, 0x3b, 0x3c, 0x3d,
};

/* J604 AOP speaker playback slots in ADT provider order:
 * LW1 0, RW1 1, LW2 2, RW2 3, LT 4, RT 5.  Indexed by I2C address:
 * 0x38 LW1, 0x39 LW2, 0x3a LT, 0x3b RW1, 0x3c RW2, 0x3d RT. */
static const uint8_t TAS_SLOTS[TAS_AMPS] = {
    0, 2, 4, 1, 3, 5,
};

/* J604 ADT speaker-config tie,imon-slot-no / ti,vmon-slot-no, indexed by
 * I2C address: 0x38..0x3d.  Each amp transmits its current/voltage sense
 * streams back to AOP on these TX slots. */
static const uint8_t TAS_VSLOTS[TAS_AMPS] = {
    2, 10, 18, 6, 14, 22,
};
static const uint8_t TAS_ISLOTS[TAS_AMPS] = {
    0, 8, 16, 4, 12, 20,
};

/* J604 ADT amp-tx-zd-config rows 0/1 (provider order LW1, RW1): SDOUT idle
 * slots driven to zero, one byte per eight slots from slot 0.  Row 0 (LW1)
 * zeroes the right amps' sense slots, row 1 (RW1) the left amps' slots. */
static const uint32_t TAS_ZD_MASKS[TAS_AMPS] = {
    0x00f0f0f0u, 0, 0, 0x000f0f0fu, 0, 0,
};

struct tas_amp {
    uint8_t addr;
    uint8_t page;
    uint8_t slot;
    uint8_t vslot;
    uint8_t islot;
    uint32_t zd_mask;
    int ready;
};

static bsp_i2c_t _bus;
static int _bus_ready;
static struct tas_amp _amps[TAS_AMPS];
static int _amp_count;
static int _group_failed;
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

static int tas_select_page(int idx, uint8_t page) {
    if (_amps[idx].page == page)
        return 0;
    int ret = bsp_i2c_reg8_write8(&_bus, _amps[idx].addr, REG_PAGE, page);
    if (ret == 0)
        _amps[idx].page = page;
    return ret;
}

static int tas_read_idx(int idx, uint16_t reg, uint8_t* val) {
    if (idx < 0 || idx >= TAS_AMPS || !_amps[idx].ready)
        return -1;
    uint8_t page = (uint8_t)(reg >> 7);
    uint8_t addr = (uint8_t)(reg & 0x7f);
    if (tas_select_page(idx, page))
        return -1;
    return bsp_i2c_reg8_read8(&_bus, _amps[idx].addr, addr, val);
}

static int tas_write_idx(int idx, uint16_t reg, uint8_t val) {
    if (idx < 0 || idx >= TAS_AMPS || !_amps[idx].ready)
        return -1;
    uint8_t page = (uint8_t)(reg >> 7);
    uint8_t addr = (uint8_t)(reg & 0x7f);
    if (tas_select_page(idx, page))
        return -1;
    return bsp_i2c_reg8_write8(&_bus, _amps[idx].addr, addr, val);
}

static int tas_update_idx(int idx, uint16_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int ret = tas_read_idx(idx, reg, &cur);
    if (ret)
        return ret;
    cur = (uint8_t)((cur & ~mask) | (val & mask));
    return tas_write_idx(idx, reg, cur);
}

static int init_quirks(int idx) {
    static const struct { uint16_t reg; uint8_t val; } seq[] = {
        { TAS_REG(0x00, 0x35), 0xb0 },
        { TAS_REG(0x00, 0x76), 0x00 },
        { TAS_REG(0x00, 0x6b), 0x41 },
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
        { TAS_REG(0x01, 0x47), 0x02 }, /* disable thermal threshold 1 */
    };
    for (unsigned i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        if (tas_write_idx(idx, seq[i].reg, seq[i].val) != 0) {
            klog("tas2764: amp %02x quirk write %04x failed\n",
                    _amps[idx].addr, seq[i].reg);
            return -1;
        }
    }
    /* Apple shutdown dance: SDZ_MODE=01 (immediate) in MISC_CFG2 bits 7:6. */
    if (tas_update_idx(idx, REG_MISC_CFG2, 0xc0, 0x40) != 0)
        return -1;
    return 0;
}

static int tas_write_sdout_idle_mask(int idx, uint32_t mask) {
    for (int i = 0; i < 4; i++) {
        if (tas_write_idx(idx, (uint16_t)(REG_SDOUT_HIZ_1 + i),
                (uint8_t)(mask >> (i * 8))) != 0)
            return -1;
    }
    return tas_update_idx(idx, REG_SDOUT_HIZ_9,
            SDOUT_HIZ_FORCE0, SDOUT_HIZ_FORCE0);
}

static int init_amp(int idx, uint8_t* pwr, uint8_t* temp) {
    struct tas_amp* a = &_amps[idx];
    a->page = 0xff;
    uint8_t dummy = 0;
    int sr = bsp_i2c_reg8_read8(&_bus, a->addr, REG_SW_RST, &dummy);
    if (sr != 0)
        return -1;
    a->ready = 1;
    if (tas_write_idx(idx, REG_SW_RST, 1))
        return -2;
    delay_us(2000);
    a->page = 0xff;

    uint8_t p = 0, t = 0;
    int r1 = tas_read_idx(idx, REG_PWR_CTRL, &p);
    int r2 = tas_read_idx(idx, REG_TEMP, &t);
    klog("tas2764: amp %02x pwr=%02x (r=%d) temp=%02x (r=%d)\n",
            a->addr, p, r1, t, r2);
    if (r1 != 0)
        return -3;

    /* SN012776 uses PVDD as its brownout source; speaker stays in shutdown. */
    if (tas_update_idx(idx, REG_PWR_CTRL, PWR_BOP_SRC, PWR_BOP_SRC))
        return -4;
    /* J604 ADT audio-speaker: brownout-prevention block + DC blockers. */
    static const uint8_t bop_cfg[24] = {
        0x01, 0x32, 0x02, 0x22, 0x83, 0x2d, 0x80, 0x02,
        0x06, 0x32, 0x46, 0x30, 0x02, 0x06, 0x38, 0x40,
        0x30, 0x02, 0x06, 0x3e, 0x37, 0x30, 0xff, 0xe6,
    };
    for (unsigned i = 0; i < sizeof(bop_cfg); i++) {
        if (tas_write_idx(idx, TAS_REG(0, 0x1d + i), bop_cfg[i]) != 0) {
            klog("tas2764: amp %02x BOP write %u failed\n", a->addr, i);
            return -5;
        }
    }
    if (tas_write_idx(idx, REG_DC_BLK0, 0x01) ||
        tas_write_idx(idx, REG_DC_BLK1, 0x41))
        return -5;
    if (a->zd_mask && tas_write_sdout_idle_mask(idx, a->zd_mask) != 0)
        return -5;
    if (init_quirks(idx) != 0)
        return -5;
    /* J604 speaker-config.amp_gain = 15, CHNL_0 gain field bits 5:1. */
    if (tas_update_idx(idx, REG_CHNL_0, 0x3e, 15u << 1))
        return -5;
    if (tas_update_idx(idx, REG_PWR_CTRL, PWR_MASK, PWR_SHUTDOWN))
        return -6;
    if (tas_write_idx(idx, REG_CLK_CFG, 0x30))
        return -7; /* fixed 250-BCLK ratio */
    if (tas_update_idx(idx, REG_TDM_CFG0, 0x40, 0x40))
        return -7;
    if (tas_read_idx(idx, REG_PWR_CTRL, &p) != 0)
        return -8;
    *pwr = p;
    *temp = t;
    return 0;
}

int bsp_tas2764_init(bsp_tas2764_info_t* info) {
    if (info)
        memset(info, 0, sizeof(*info));
    if (_group_failed)
        return -1;
    if (_amp_count > 0) {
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
    _bus_ready = 1;
    bsp_gpio_config(TAS_SPEAKER_SDZ_GPIO, GPIO_OUTPUT);
    bsp_gpio_write(TAS_SPEAKER_SDZ_GPIO, 1);
    delay_us(2000);

    int found = 0;
    uint8_t first_pwr = 0, first_temp = 0;
    for (int i = 0; i < TAS_AMPS; i++) {
        memset(&_amps[_amp_count], 0, sizeof(_amps[_amp_count]));
        _amps[_amp_count].addr = TAS_ADDRS[i];
        _amps[_amp_count].slot = TAS_SLOTS[i];
        _amps[_amp_count].vslot = TAS_VSLOTS[i];
        _amps[_amp_count].islot = TAS_ISLOTS[i];
        _amps[_amp_count].zd_mask = TAS_ZD_MASKS[i];
        uint8_t pwr = 0, temp = 0;
        int r = init_amp(_amp_count, &pwr, &temp);
        if (r == 0) {
            if (found == 0) {
                first_pwr = pwr;
                first_temp = temp;
            }
            found++;
            _amp_count++;
        } else {
            klog("tas2764: amp %02x unavailable (%d)\n", TAS_ADDRS[i], r);
            memset(&_amps[_amp_count], 0, sizeof(_amps[_amp_count]));
        }
    }
    if (found == 0) {
        klog("tas2764: no amplifiers found\n");
        return -2;
    }
    _last_pwr = first_pwr;
    _last_temp = first_temp;
    klog("tas2764: %d speaker amps ready\n", found);
    if (info) {
        info->pwr_ctrl = first_pwr;
        info->rev = first_temp;
        info->ready = 1;
    }
    return 0;
}

int bsp_tas2764_read(uint16_t reg, uint8_t* val) {
    return tas_read_idx(0, reg, val);
}

int bsp_tas2764_write(uint16_t reg, uint8_t val) {
    int ret = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (!_amps[i].ready)
            continue;
        if (tas_write_idx(i, reg, val) != 0)
            ret = -1;
    }
    return ret;
}

int bsp_tas2764_update_bits(uint16_t reg, uint8_t mask, uint8_t val) {
    int ret = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (!_amps[i].ready)
            continue;
        if (tas_update_idx(i, reg, mask, val) != 0)
            ret = -1;
    }
    return ret;
}

int bsp_tas2764_read_faults(uint8_t latched[6]) {
    if (!_amp_count || !latched)
        return -1;
    static const uint16_t regs[6] = {
        REG_INT_LTCH0, REG_INT_LTCH1, REG_INT_LTCH1_0,
        REG_INT_LTCH2, REG_INT_LTCH3, REG_INT_LTCH4,
    };
    memset(latched, 0, 6);
    int any = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (!_amps[i].ready)
            continue;
        any = 1;
        for (int r = 0; r < 6; r++) {
            uint8_t v = 0;
            if (tas_read_idx(i, regs[r], &v) != 0)
                return -1;
            latched[r] |= v;
        }
    }
    return any ? 0 : -1;
}

int bsp_tas2764_clear_faults(void) {
    if (!_amp_count)
        return -1;
    int ret = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (!_amps[i].ready)
            continue;
        /* Linux tas2764_irq: pulse IRQZ_CLR to release latched INT_LTCH*. */
        if (tas_update_idx(i, REG_INT_CLK_CFG, INT_CLK_CFG_IRQZ_CLR, 0)) {
            ret = -1;
            continue;
        }
        delay_us(1000);
        if (tas_update_idx(i, REG_INT_CLK_CFG, INT_CLK_CFG_IRQZ_CLR,
                INT_CLK_CFG_IRQZ_CLR))
            ret = -1;
    }
    return ret;
}

/* J604 apple,sdz-group-fail-closed: a group fault forces the shared active-
 * high SDZ line low until the driver is reinitialized. */
int bsp_tas2764_group_fail(void) {
    _group_failed = 1;
    for (int i = 0; i < _amp_count; i++)
        _amps[i].ready = 0;
    bsp_gpio_write(TAS_SPEAKER_SDZ_GPIO, 0);
    return 0;
}

int bsp_tas2764_group_failed(void) {
    return _group_failed;
}

int bsp_tas2764_set_unmuted(int unmuted) {
    if (!_amp_count || _group_failed)
        return -1;
    int ret = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (_amps[i].ready &&
                tas_update_idx(i, REG_PWR_CTRL, PWR_MASK, PWR_MUTE))
            ret = -1;
    }
    if (unmuted) {
        for (int i = 0; i < _amp_count; i++) {
            if (_amps[i].ready &&
                    tas_update_idx(i, REG_PWR_CTRL, PWR_MASK, PWR_ACTIVE))
                ret = -1;
        }
    } else {
        /* J604 apple,deferred-shutdown: the AOP speaker bus keeps clocking
         * for up to ~73 ms after stream end, so wait 150 ms before software
         * shutdown, then run the Apple hidden-page shutdown dance. */
        delay_us(150000);
        for (int i = 0; i < _amp_count; i++) {
            if (!_amps[i].ready)
                continue;
            int err = 0;
            if (tas_write_idx(i, TAS_REG(0xfd, 0x0d), 0x0d))
                err = 1;
            if (tas_write_idx(i, TAS_REG(0xfd, 0x64), 0x04))
                err = 1;
            if (tas_write_idx(i, TAS_REG(0xfd, 0x0d), 0x00))
                err = 1;
            if (tas_update_idx(i, REG_PWR_CTRL, PWR_MASK, PWR_SHUTDOWN))
                err = 1;
            /* Always run the post sequence so 0xfd:0x64 is restored and the
             * hidden page is deselected even if an earlier write failed. */
            if (tas_write_idx(i, TAS_REG(0xfd, 0x0d), 0x0d))
                err = 1;
            if (tas_write_idx(i, TAS_REG(0xfd, 0x64), 0x00))
                err = 1;
            if (tas_write_idx(i, TAS_REG(0xfd, 0x0d), 0x00))
                err = 1;
            if (err)
                ret = -1;
        }
        delay_us(2500);
    }
    return ret;
}

int bsp_tas2764_set_volume(uint8_t dvc) {
    return bsp_tas2764_write(REG_DVC, dvc);
}

int bsp_tas2764_configure_48k(void) {
    if (!_amp_count || _group_failed)
        return -1;
    /* I2S IB_IF 48 kHz (AOP link is I2S IB_IF / clock provider), 32-bit
     * slots, 250-BCLK fixed ratio.  Matches Linux tas2764_set_fmt(0x1401):
     * FRAME_START=0, RX falling (TDM_CFG1 bit0=1), TX rising (CFG4 bit0=0),
     * RX start-of-frame offset 1 (TDM_CFG1[5:1]=1).  RX_SCFG=01b selects
     * mono left and TDM_CFG3 RX_SLOT_L picks the amp's J604 playback slot
     * instead of the default I2C-address-offset slot. */
    int r = 0;
    for (int i = 0; i < _amp_count; i++) {
        if (!_amps[i].ready)
            continue;
        r |= tas_update_idx(i, REG_TDM_CFG0, 0x2fu | 0x40u, 0x08u | 0x40u);
        r |= tas_update_idx(i, REG_TDM_CFG0, 0x01, 0);
        r |= tas_update_idx(i, REG_TDM_CFG1, 0x3f, 0x03);
        r |= tas_update_idx(i, REG_TDM_CFG2, 0x3f, 0x1e);
        r |= tas_write_idx(i, REG_TDM_CFG3,
                (uint8_t)(((_amps[i].slot & 0x0fu) << 4) |
                          (_amps[i].slot & 0x0fu)));
        r |= tas_update_idx(i, REG_TDM_CFG4, 0x01, 0x00);
        /* J604 ADT ti,vmon-slot-no / ti,imon-slot-no: enable VSNS/ISNS TX
         * on each amp's assigned AOP sense slots. */
        r |= tas_update_idx(i, REG_TDM_CFG5, 0x7f,
                0x40 | (_amps[i].vslot & 0x3fu));
        r |= tas_update_idx(i, REG_TDM_CFG6, 0x7f,
                0x40 | (_amps[i].islot & 0x3fu));
        r |= tas_write_idx(i, REG_CLK_CFG, 0x30);
    }
    return r ? -1 : 0;
}
