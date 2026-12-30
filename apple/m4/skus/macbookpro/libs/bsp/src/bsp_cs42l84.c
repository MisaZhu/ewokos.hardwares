/*
 * bsp_cs42l84.c - Cirrus CS42L84 headphone codec on M4 i2c1.
 *
 * Minimal EwokOS port of the Linux cs42l84 driver: reset/probe, plug sense,
 * 48 kHz I2S IB_IF playback bring-up over ASP RX and DAC volume/mute control.
 */
#include <bsp/bsp_cs42l84.h>
#include <bsp/bsp_i2c.h>
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <stdio.h>
#include <string.h>

#define CS42L84_ADDR 0x4b
#define CS42L84_RESET_GPIO 17

#define REG_DEVID 0x0000
#define REG_REVID 0x73fe
#define REG_FRZ_CTL 0x0006
#define REG_PLL_LOCK_STATUS 0x040e
#define REG_MSM_BLOCK_EN2 0x1801
#define REG_MSM_BLOCK_EN3 0x1802
#define REG_HS_DET_CTL2 0x1811
#define REG_HS_SWITCH_CTL 0x1812
#define REG_HS_CLAMP_DISABLE 0x1813
#define REG_MISC_DET_CTL 0x1474
#define REG_WAKE_CTL 0x1471
#define REG_DET_CFG_1478 0x1478
#define REG_HS_DET_STATUS2 0x147d
#define REG_DET_INT1_MASK 0x1480
#define REG_REMOTE_BUTTON_STATUS1 0x1484
#define REMOTE_VOLUME_DOWN 0x01
#define REMOTE_VOLUME_UP   0x02
#define REMOTE_HOLD_MS     250
#define REMOTE_HELD_MAX    16
#define REG_TSRS_PLUG_INT_STATUS 0x0400
#define REG_TIP_SENSE_CTL2 0x1473
#define REG_MIC_DET_CTL1 0x1475
#define REG_MIC_DET_CTL4 0x1477
#define REG_RING_SENSE_CTL 0x1282
#define REG_TIP_SENSE_CTL 0x1283
#define REG_TSRS_PLUG_STATUS 0x1288
#define REG_DAC_CTL1 0x3000
#define REG_DAC_CHA_VOL_LSB 0x3004
#define REG_DAC_CHA_VOL_MSB 0x3005
#define REG_DAC_CHB_VOL_LSB 0x3006
#define REG_DAC_CHB_VOL_MSB 0x3007
#define REG_HP_VOL_CTL 0x3020
#define REG_BUS_ASP_TX_SRC 0x4000
#define REG_BUS_DAC_SRC 0x4001
#define REG_ADC_CTL1 0x2000
#define REG_ASP_CTL 0x5000
#define REG_ASP_FSYNC_CTL2 0x5010
#define REG_ASP_FSYNC_CTL3 0x5011
#define REG_ASP_RX_EN 0x5020
#define REG_ASP_TX_EN 0x5024
#define REG_ASP_RX_CH1_CTL1 0x5028
#define REG_ASP_RX_CH1_CTL2 0x5029
#define REG_ASP_RX_CH1_WIDTH 0x502a
#define REG_ASP_RX_CH2_CTL1 0x502c
#define REG_ASP_RX_CH2_CTL2 0x502d
#define REG_ASP_RX_CH2_WIDTH 0x502e
#define REG_ASP_TX_CH1_CTL1 0x5068
#define REG_ASP_TX_CH1_CTL2 0x5069
#define REG_ASP_TX_CH1_WIDTH 0x506a
#define REG_ASP_TX_CH2_CTL1 0x506c
#define REG_ASP_TX_CH2_CTL2 0x506d
#define REG_ASP_TX_CH2_WIDTH 0x506e
#define REG_CCM_CTL1 0x0600
#define REG_CCM_SAMP_RATE 0x0601
#define REG_CCM_CTL3 0x0602
#define REG_CCM_CTL4 0x0603
#define REG_PLL_CTL1 0x0800
#define REG_PLL_DIV_FRAC0 0x0804
#define REG_PLL_DIV_INT 0x0807
#define REG_PLL_DIVOUT 0x0808

#define CHIP_ID 0x42a84u

static bsp_i2c_t _bus;
static int _ready;
static int _hs_type; /* 0 unplugged, 1 headphone, 2 headset mic */
static int _plugged;
static uint32_t _devid;
static uint8_t _revid;

struct remote_edge {
    uint8_t button;
    uint64_t since_ms;
};

static int _remote_active;
static uint8_t _remote_btn1_prev;
static uint8_t _remote_short_prev;
static struct remote_edge _remote_held[REMOTE_HELD_MAX];
static int _remote_held_count;

static const uint8_t pll_src_halves[2] = { 0x0b };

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

static uint32_t read_devid(void) {
    uint8_t b[3] = { 0, 0, 0 };
    if (bsp_i2c_reg16_read(&_bus, CS42L84_ADDR, REG_DEVID, b, 3) == 0) {
        uint32_t id = ((uint32_t)(b[0] & 0xff) << 12) |
                      ((uint32_t)(b[1] & 0xff) << 4) |
                      ((uint32_t)(b[2] & 0xf0) >> 4);
        if (id == CHIP_ID)
            return id;
    }
    /* Some Cirrus parts only decode single-byte register reads. */
    for (int i = 0; i < 3; i++)
        (void)bsp_i2c_reg16_read8(&_bus, CS42L84_ADDR,
                (uint16_t)(REG_DEVID + i), &b[i]);
    return ((uint32_t)(b[0] & 0xff) << 12) |
           ((uint32_t)(b[1] & 0xff) << 4) |
           ((uint32_t)(b[2] & 0xf0) >> 4);
}

static int detect_mic_leg(uint8_t sw) {
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x18, 0); /* DETECT_MODE=0 */
    bsp_cs42l84_write8(REG_HS_SWITCH_CTL, sw);
    bsp_cs42l84_update_bits(REG_HS_DET_CTL2, 0x30, 0); /* SET=0 */
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x18, 0x18); /* DETECT_MODE=3 */
    delay_us(50000);
    uint8_t st = 0;
    if (bsp_cs42l84_read8(REG_HS_DET_STATUS2, &st) != 0)
        return -1;
    return st & 0x3;
}

static void cs42l84_remote_stop(void) {
    _remote_active = 0;
    _remote_held_count = 0;
}

static void cs42l84_remote_start(void) {
    _remote_active = 1;
    /* Treat every input as already asserted so the first poll only takes a
     * baseline; a line shorted at detection is not a key press. */
    _remote_btn1_prev = REMOTE_VOLUME_DOWN | REMOTE_VOLUME_UP;
    _remote_short_prev = 1;
    _remote_held_count = 0;
}

static void cs42l84_detect_hs(void) {
    /* HSBIAS 2.7 V (HSBIAS_CTL=3), level detect powered */
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x1e, 0x06);
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x01, 0);
    delay_us(50000);
    int st = detect_mic_leg(0xa6); /* GND_HS3, bias HS4 (CTIA) */
    uint8_t sw = (st == 2) ? 0xa6 : 0;
    if (st != 2) {
        st = detect_mic_leg(0x59); /* GND_HS4, bias HS3 (OMTP) */
        if (st == 2)
            sw = 0x59;
    }
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x01, 1); /* PDN level detect */
    if (st == 2) {
        bsp_cs42l84_write8(REG_HS_SWITCH_CTL, sw);
        _hs_type = 2;
        _plugged = 1;
        cs42l84_remote_start();
        klog("cs42l84: headset with mic (%s), sw=%02x\n",
                sw == 0xa6 ? "CTIA" : "OMTP", sw);
    } else {
        /* Linux cs42l84_detect_hs(): no microphone grounds both pins
         * (GND_BOTH = 0xf3) after dropping HSBIAS to 0 V. */
        bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x06, 0x02); /* HSBIAS 0V */
        bsp_cs42l84_write8(REG_HS_SWITCH_CTL, 0xf3);
        _hs_type = 1;
        _plugged = 1;
        cs42l84_remote_stop();
        klog("cs42l84: headphone (no mic), sw=f3\n");
    }
}

static void cs42l84_revert_hs(void) {
    if (!_ready)
        return;
    /* Linux cs42l84_revert_hs(): HSBIAS 0.0 V, detect mode off, disconnect. */
    bsp_cs42l84_update_bits(REG_MISC_DET_CTL, 0x1e, 0x02);
    bsp_cs42l84_write8(REG_HS_SWITCH_CTL, 0xf3);
    bsp_cs42l84_update_bits(REG_HS_DET_CTL2, 0x30, 0x20);
    _hs_type = 0;
    _plugged = 0;
    cs42l84_remote_stop();
}

static void cs42l84_update_plug(void) {
    if (!_ready)
        return;
    int raw = bsp_cs42l84_plugged();
    if (raw < 0)
        return; /* keep last known state on I2C read failure */
    int plugged = raw ? 1 : 0;
    if (plugged == _plugged)
        return;
    if (plugged) {
        cs42l84_detect_hs();
        int chk = bsp_cs42l84_plugged();
        if (chk == 0) {
            /* Linux wobbly-connection check: plug left during detection. */
            cs42l84_revert_hs();
        }
    } else {
        cs42l84_revert_hs();
    }
}

int bsp_cs42l84_hs_type(void) {
    return _hs_type;
}

/* Poll Apple remote button pulses on a mic-equipped headset.  CS42L84 has no
 * interrupt for them (the only plug IRQ is TSRS), so callers poll at about
 * 30 ms.  Edges are held for 250 ms and dropped if ring-sense says the plug
 * left, since an unplugging plug shorts the mic ring into a false short key. */
int bsp_cs42l84_remote_poll(void) {
    if (!_ready || !_remote_active)
        return 0;
    uint8_t btn1 = 0, det = 0;
    if (bsp_cs42l84_read8(REG_REMOTE_BUTTON_STATUS1, &btn1) != 0)
        return 0;
    if (bsp_cs42l84_read8(REG_HS_DET_STATUS2, &det) != 0)
        return 0;
    uint8_t short_bit = det & 0x01u;
    int edges = 0;
    if ((btn1 & REMOTE_VOLUME_DOWN) &&
            !(_remote_btn1_prev & REMOTE_VOLUME_DOWN))
        edges |= BSP_CS42L84_BTN_VOL_DOWN;
    if ((btn1 & REMOTE_VOLUME_UP) &&
            !(_remote_btn1_prev & REMOTE_VOLUME_UP))
        edges |= BSP_CS42L84_BTN_VOL_UP;
    if (short_bit && !_remote_short_prev)
        edges |= BSP_CS42L84_BTN_PLAYPAUSE;
    _remote_btn1_prev = btn1;
    _remote_short_prev = short_bit;

    uint64_t now = now_ns() / 1000000ULL;
    if (edges) {
        int plugged = bsp_cs42l84_plugged() > 0;
        if (!plugged) {
            _remote_held_count = 0;
            return 0;
        }
        for (int b = 1; b <= 4; b <<= 1) {
            if (!(edges & b))
                continue;
            if (_remote_held_count >= REMOTE_HELD_MAX)
                break;
            _remote_held[_remote_held_count].button = (uint8_t)b;
            _remote_held[_remote_held_count].since_ms = now;
            _remote_held_count++;
        }
    }
    if (!_remote_held_count)
        return 0;
    if (now < _remote_held[0].since_ms + REMOTE_HOLD_MS)
        return 0;
    if (bsp_cs42l84_plugged() <= 0) {
        _remote_held_count = 0;
        return 0;
    }
    int b = _remote_held[0].button;
    _remote_held_count--;
    memmove(&_remote_held[0], &_remote_held[1],
            (size_t)_remote_held_count * sizeof(_remote_held[0]));
    return b;
}

static void cs42l84_setup_plug_detect(void) {
    /* J604 cirrus,ring-sense-detect: macOS probe sequence captured on the
     * J604 (Linux cs42l84_ring_detect_init()). */
    bsp_cs42l84_write8(REG_TIP_SENSE_CTL2, 0xc0);
    bsp_cs42l84_update_bits(REG_WAKE_CTL, 0x20, 0x20);
    bsp_cs42l84_write8(REG_DET_CFG_1478, 0x8f);
    bsp_cs42l84_write8(REG_DET_INT1_MASK, 0x80);
    uint8_t remote_st = 0;
    (void)bsp_cs42l84_read8(REG_REMOTE_BUTTON_STATUS1, &remote_st);

    /* Linux cs42l84_setup_plug_detect(). */
    bsp_cs42l84_update_bits(REG_MIC_DET_CTL4, 0x02, 0x02);
    bsp_cs42l84_update_bits(REG_TIP_SENSE_CTL2, 0xc0, 0xc0);
    bsp_cs42l84_write8(REG_RING_SENSE_CTL, 0xc9);
    bsp_cs42l84_update_bits(REG_TIP_SENSE_CTL, 0xbf, 0x8b);
    bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN3, 0x08, 0x08);
    uint8_t dummy = 0;
    (void)bsp_cs42l84_read8(REG_TSRS_PLUG_STATUS, &dummy);
    bsp_cs42l84_update_bits(REG_MIC_DET_CTL1, 0x3f, 0x2c);
    bsp_cs42l84_write8(REG_HS_SWITCH_CTL, 0xf3);
    bsp_cs42l84_update_bits(REG_HS_DET_CTL2, 0xf0, 0x20);
    bsp_cs42l84_update_bits(REG_HS_CLAMP_DISABLE, 0x01, 0x01);
    (void)bsp_cs42l84_read8(REG_TSRS_PLUG_INT_STATUS, &dummy);
    (void)bsp_cs42l84_read8(REG_TSRS_PLUG_STATUS, &dummy);
}

int bsp_cs42l84_init(bsp_cs42l84_info_t* info) {
    if (info)
        memset(info, 0, sizeof(*info));
    if (_ready) {
        cs42l84_update_plug();
        if (info) {
            info->devid = _devid;
            info->revid = _revid;
            info->plugged = _plugged ? 1 : 0;
            info->ready = 1;
        }
        return 0;
    }
    if (bsp_i2c_init(&_bus, 0) != 0) {
        klog("cs42l84: i2c init failed\n");
        return -1;
    }
    bsp_gpio_config(CS42L84_RESET_GPIO, GPIO_OUTPUT);
    bsp_gpio_write(CS42L84_RESET_GPIO, 0);
    delay_us(1000);
    bsp_gpio_write(CS42L84_RESET_GPIO, 1);
    delay_us(4000);

    uint32_t id = read_devid();
    uint8_t rev = 0;
    int rr = bsp_i2c_reg16_read8(&_bus, CS42L84_ADDR, REG_REVID, &rev);
    klog("cs42l84: devid=%05x (want %05x) rev=%02x rr=%d\n",
            id, CHIP_ID, rev, rr);
    if (id != CHIP_ID)
        return -2;
    _ready = 1;
    _devid = id;
    _revid = rev;
    cs42l84_setup_plug_detect();
    delay_us(550000);
    _hs_type = 0;
    int raw_plug = bsp_cs42l84_plugged();
    _plugged = raw_plug > 0 ? 1 : 0;
    if (_plugged) {
        cs42l84_detect_hs();
        if (bsp_cs42l84_plugged() == 0)
            cs42l84_revert_hs();
    }
    if (info) {
        info->devid = id;
        info->revid = rev;
        info->plugged = _plugged ? 1 : 0;
        info->ready = 1;
    }
    return 0;
}

int bsp_cs42l84_read8(uint16_t reg, uint8_t* val) {
    if (!_ready)
        return -1;
    return bsp_i2c_reg16_read8(&_bus, CS42L84_ADDR, reg, val);
}

int bsp_cs42l84_write8(uint16_t reg, uint8_t val) {
    if (!_ready)
        return -1;
    return bsp_i2c_reg16_write8(&_bus, CS42L84_ADDR, reg, val);
}

int bsp_cs42l84_update_bits(uint16_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int ret = bsp_cs42l84_read8(reg, &cur);
    if (ret)
        return ret;
    cur = (uint8_t)((cur & ~mask) | (val & mask));
    return bsp_cs42l84_write8(reg, cur);
}

int bsp_cs42l84_plugged(void) {
    uint8_t st = 0;
    int ret = -1;
    for (int i = 0; i < 3; i++) {
        ret = bsp_cs42l84_read8(REG_TSRS_PLUG_STATUS, &st);
        if (ret == 0)
            break;
        delay_us(1000);
    }
    if (ret != 0)
        return -1;
    /* J604 sets cirrus,ring-sense-detect: plug state is ring sense bits 0..1
     * (tip sense re-asserts with an empty jack on this board). */
    return (st & 0x3u) == 0x3u ? 1 : 0;
}

int bsp_cs42l84_set_dac_volume(uint16_t code) {
    if (!_ready)
        return -1;
    if (bsp_cs42l84_update_bits(REG_FRZ_CTL, 1, 1))
        return -1;
    uint8_t lo = (uint8_t)(code & 0xff);
    uint8_t hi = (uint8_t)((code >> 8) & 1);
    int ret = 0;
    if (bsp_cs42l84_write8(REG_DAC_CHA_VOL_LSB, lo) ||
        bsp_cs42l84_write8(REG_DAC_CHA_VOL_MSB, hi) ||
        bsp_cs42l84_write8(REG_DAC_CHB_VOL_LSB, lo) ||
        bsp_cs42l84_write8(REG_DAC_CHB_VOL_MSB, hi))
        ret = -1;
    if (bsp_cs42l84_update_bits(REG_FRZ_CTL, 1, 0))
        ret = -1;
    return ret;
}

int bsp_cs42l84_unmute_rate(uint32_t rate) {
    if (!_ready)
        return -1;
    if (rate != 48000 && rate != 96000)
        return -1;
    /* Jack link: 3.072 MHz BCLK, 64-bit I2S frame, 2 x 32-bit slots. */
    int r = 0;
    /* Linux cs42l84 probe enables soft ramp + zero-cross volume control. */
    r |= bsp_cs42l84_update_bits(REG_HP_VOL_CTL, 0x03, 0x03);
    r |= bsp_cs42l84_update_bits(REG_ASP_CTL, 0x04, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_RX_CH1_CTL1, 0xff, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_RX_CH1_CTL2, 0x07, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_RX_CH2_CTL1, 0xff, 0x01);
    r |= bsp_cs42l84_update_bits(REG_ASP_RX_CH2_CTL2, 0x07, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH1_CTL1, 0xff, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH1_CTL2, 0x07, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH2_CTL1, 0xff, 0x01);
    r |= bsp_cs42l84_update_bits(REG_ASP_FSYNC_CTL2, 0xfe, 0x80);
    r |= bsp_cs42l84_update_bits(REG_ASP_FSYNC_CTL3, 0x1f, 0);
    r |= bsp_cs42l84_write8(REG_CCM_SAMP_RATE, rate == 96000 ? 5 : 4);
    r |= bsp_cs42l84_write8(REG_ASP_RX_CH1_WIDTH, 31);
    r |= bsp_cs42l84_write8(REG_ASP_RX_CH2_WIDTH, 31);
    r |= bsp_cs42l84_write8(REG_BUS_DAC_SRC, 0xed);
    r |= bsp_cs42l84_write8(REG_BUS_ASP_TX_SRC, 0x07);
    if (r)
        return -1;

    /* DAPM powers DAC/BUS/ASP/BCLK before stream unmute starts the PLL; the
     * FILT+ supply needs DAC or ADC on while the PLL comes up. */
    r |= bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x70, 0x70);
    r |= bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0x02);
    r |= bsp_cs42l84_update_bits(REG_ASP_RX_EN, 0x03, 0x03);
    if (r)
        return -1;
    delay_us(20000);

    /* PLL entry for 3.072 MHz reference: int=0x40, mode=3, divout=0x10. */
    r |= bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 0);
    r |= bsp_cs42l84_update_bits(REG_CCM_CTL3, 0x06, rate == 96000 ? 0x02 : 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_INT, 0x40);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0, 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0 + 1, 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0 + 2, 0);
    r |= bsp_cs42l84_update_bits(REG_PLL_CTL1, 0x06, 0x06);
    r |= bsp_cs42l84_write8(REG_PLL_DIVOUT, 0x10);
    r |= bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 1);
    r |= bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 1);
    if (r)
        return -1;
    uint64_t end = now_ns() + 20000000ULL;
    int locked = 0, lock_err = 0;
    while ((int64_t)(now_ns() - end) < 0) {
        uint8_t st = 0;
        if (bsp_cs42l84_read8(REG_PLL_LOCK_STATUS, &st) == 0) {
            if (st & 0x20)
                lock_err = 1;
            if (st & 0x10) {
                locked = 1;
                break;
            }
        }
        delay_us(250);
    }
    if (!locked) {
        klog("cs42l84: PLL lock timeout, staying on RCO\n");
        printf("cs42l84: PLL lock timeout\n");
        bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 0);
        bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 0);
        bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x70, 0);
        bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0);
        bsp_cs42l84_update_bits(REG_ASP_RX_EN, 0x03, 0);
        return -2;
    }
    if (lock_err)
        klog("cs42l84: PLL lock error bit set\n");
    if (bsp_cs42l84_update_bits(REG_CCM_CTL1, 0x0f, pll_src_halves[0]))
        return -1;
    delay_us(200);
    /* DAC volume is a signed 9-bit code: 0 = 0 dB, -40 = 0x1d8 -> -20 dB. */
    if (bsp_cs42l84_set_dac_volume(0x1d8) != 0)
        return -1;
    if (bsp_cs42l84_update_bits(REG_DAC_CTL1, 1, 1))
        return -1;
    return 0;
}


int bsp_cs42l84_unmute_48k(void) {
    return bsp_cs42l84_unmute_rate(48000);
}

int bsp_cs42l84_capture_on(void) {
    if (!_ready)
        return -1;
    cs42l84_update_plug();
    /* I2S capture: 32-bit slots, ADC routed to SDOUT1. */
    int r = 0;
    r |= bsp_cs42l84_update_bits(REG_ASP_CTL, 0x04, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH1_CTL1, 0xff, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH1_CTL2, 0x07, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH2_CTL1, 0xff, 0x01);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_CH2_CTL2, 0x07, 0);
    r |= bsp_cs42l84_update_bits(REG_ASP_FSYNC_CTL2, 0xfe, 0x80);
    r |= bsp_cs42l84_update_bits(REG_ASP_FSYNC_CTL3, 0x1f, 0);
    r |= bsp_cs42l84_write8(REG_CCM_SAMP_RATE, 4);
    r |= bsp_cs42l84_write8(REG_ASP_TX_CH1_WIDTH, 31);
    r |= bsp_cs42l84_write8(REG_ASP_TX_CH2_WIDTH, 31);
    r |= bsp_cs42l84_write8(REG_BUS_ASP_TX_SRC, 0x07);
    r |= bsp_cs42l84_write8(REG_ADC_CTL1, 0x18); /* PGA +24 dB, preamp 0 dB */
    if (r)
        return -1;
    r |= bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x68, 0x68); /* ADC|BUS|ASP */
    r |= bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0x02);
    r |= bsp_cs42l84_update_bits(REG_ASP_TX_EN, 0x01, 0x01);
    if (r) {
        bsp_cs42l84_capture_off();
        return -1;
    }
    delay_us(20000);

    r |= bsp_cs42l84_write8(REG_PLL_CTL1, 0);
    r |= bsp_cs42l84_update_bits(REG_CCM_CTL3, 0x06, 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_INT, 0x40);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0, 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0 + 1, 0);
    r |= bsp_cs42l84_write8(REG_PLL_DIV_FRAC0 + 2, 0);
    r |= bsp_cs42l84_update_bits(REG_PLL_CTL1, 0x06, 0x06);
    r |= bsp_cs42l84_write8(REG_PLL_DIVOUT, 0x10);
    r |= bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 1);
    r |= bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 1);
    if (r) {
        bsp_cs42l84_capture_off();
        return -1;
    }
    uint64_t end = now_ns() + 20000000ULL;
    int locked = 0, lock_err = 0;
    while ((int64_t)(now_ns() - end) < 0) {
        uint8_t st = 0;
        if (bsp_cs42l84_read8(REG_PLL_LOCK_STATUS, &st) == 0) {
            if (st & 0x20)
                lock_err = 1;
            if (st & 0x10) {
                locked = 1;
                break;
            }
        }
        delay_us(250);
    }
    if (!locked) {
        klog("cs42l84: capture PLL lock timeout\n");
        printf("cs42l84: capture PLL lock timeout\n");
        bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 0);
        bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 0);
        bsp_cs42l84_update_bits(REG_ASP_TX_EN, 0x01, 0);
        bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x68, 0);
        bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0);
        return -2;
    }
    if (lock_err)
        klog("cs42l84: capture PLL lock error bit set\n");
    if (bsp_cs42l84_update_bits(REG_CCM_CTL1, 0x0f, pll_src_halves[0])) {
        bsp_cs42l84_capture_off();
        return -1;
    }
    delay_us(200);
    return 0;
}

void bsp_cs42l84_capture_off(void) {
    if (!_ready)
        return;
    bsp_cs42l84_update_bits(REG_ASP_TX_EN, 0x01, 0);
    bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x08, 0);
    bsp_cs42l84_write8(REG_CCM_CTL1, 0);
    delay_us(200);
    bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 0);
    bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 0);
    bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0);
    bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x60, 0);
}

int bsp_cs42l84_mute(void) {
    if (!_ready)
        return -1;
    bsp_cs42l84_update_bits(REG_DAC_CTL1, 1, 0);
    delay_us(20000);
    bsp_cs42l84_write8(REG_CCM_CTL1, 0);
    delay_us(200);
    bsp_cs42l84_update_bits(REG_PLL_CTL1, 1, 0);
    bsp_cs42l84_update_bits(REG_CCM_CTL4, 1, 0);
    bsp_cs42l84_update_bits(REG_ASP_RX_EN, 0x03, 0);
    bsp_cs42l84_update_bits(REG_ASP_CTL, 0x02, 0);
    bsp_cs42l84_update_bits(REG_MSM_BLOCK_EN2, 0x70, 0);
    return 0;
}
