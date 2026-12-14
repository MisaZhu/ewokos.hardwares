/*
 * RP1 I2C master driver for BCM2712 (Raspberry Pi 5).
 *
 * The seven controllers are Synopsys DW_apb_i2c instances inside the RP1
 * southbridge (rp1.dtsi i2c@70000 .. i2c@88000, "snps,designware-i2c"),
 * fed by RP1_CLK_SYS at 200 MHz. This is a complete break from the BCM283x
 * driver, which bit-banged the bus over two GPIOs: here the controller
 * runs the wire protocol and we only feed the TX/RX FIFOs, polled.
 *
 * Register names, the SCL timing formulas and the FIFO batching follow the
 * linux driver (drivers/i2c/busses/i2c-designware-*). No interrupts are
 * used: INTR_MASK stays zero and completion/NAK are read back from
 * IC_STATUS and the raw TX_ABRT bit.
 */
#include <arch/bcm2712/i2c.h>
#include <arch/bcm2712/gpio.h>
#include <arch/bcm2712/mmio.h>
#include <arch/bcm2712/rp1.h>
#include <ewoksys/mmio.h>
#include <ewoksys/klog.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <unistd.h>

#define RP1_I2C_NUM         7
#define RP1_I2C_OFF(bus)    (PI5_RP1_WIN_OFF + 0x70000 + (bus) * 0x4000)

/* DW_apb_i2c register file */
#define IC_CON              0x00
#define IC_TAR              0x04
#define IC_DATA_CMD         0x10
#define IC_SS_SCL_HCNT      0x14
#define IC_SS_SCL_LCNT      0x18
#define IC_FS_SCL_HCNT      0x1c
#define IC_FS_SCL_LCNT      0x20
#define IC_INTR_MASK        0x30
#define IC_RAW_INTR_STAT    0x34
#define IC_RX_TL            0x38
#define IC_TX_TL            0x3c
#define IC_CLR_INTR         0x40
#define IC_CLR_TX_ABRT      0x54
#define IC_ENABLE           0x6c
#define IC_STATUS           0x70
#define IC_SDA_HOLD         0x7c
#define IC_TX_ABRT_SOURCE   0x80
#define IC_ENABLE_STATUS    0x9c
#define IC_COMP_PARAM_1     0xf4
#define IC_COMP_TYPE        0xfc
#define IC_COMP_TYPE_VALUE  0x44570140

#define IC_CON_MASTER           (1 << 0)
#define IC_CON_SPEED_STD        (1 << 1)
#define IC_CON_SPEED_FAST       (2 << 1)
#define IC_CON_SPEED_MASK       (3 << 1)
#define IC_CON_RESTART_EN       (1 << 5)
#define IC_CON_SLAVE_DISABLE    (1 << 6)
/* hold the bus instead of overflowing when the RX FIFO fills up; reads back
 * as 0 if the instance was synthesized without it, which is harmless */
#define IC_CON_RX_FULL_HLD      (1 << 9)

#define IC_DATA_CMD_READ        (1 << 8)
#define IC_DATA_CMD_STOP        (1 << 9)

#define IC_RAW_TX_ABRT          (1 << 6)
#define IC_RAW_MST_ON_HOLD      (1 << 13)

#define IC_ENABLE_EN            (1 << 0)
#define IC_ENABLE_ABORT         (1 << 1)

#define IC_STATUS_ACTIVITY      (1 << 0)
#define IC_STATUS_TFNF          (1 << 1)
#define IC_STATUS_TFE           (1 << 2)
#define IC_STATUS_RFNE          (1 << 3)

#define IC_ENABLE_STATUS_EN     (1 << 0)

/*
 * SCL counts in clk_sys cycles, from linux i2c_dw_scl_hcnt()/_lcnt() with
 * ic_clk = 200000 kHz. rp1.dtsi declares i2c-scl-falling-time-ns = 100 and
 * leaves i2c-sda-falling-time-ns unset, so the designware driver uses
 * tf = 300ns for HCNT and tf = 100ns for LCNT, giving
 *   standard (tHD;STA/tHIGH 4.0us, tLOW 4.7us): 857 / 959
 *   fast     (tHIGH 0.6us, tLOW 1.3us):         177 / 279
 * which is what mainline programs for this controller. The counts follow
 * the DW default (-3) strategy that keeps tHD;STA legal rather than the
 * "ideal" (-8) one, so the resulting SCL lands near, and never far below,
 * the nominal 100/400 kHz.
 */
#define I2C_CLK_KHZ         200000
#define I2C_SDA_FALL_NS     300
#define I2C_SCL_FALL_NS     100
#define SCL_CNT(ns, tf)     ((I2C_CLK_KHZ * ((ns) + (tf)) + 500000) / 1000000)
#define SCL_HCNT(thigh_ns)  (SCL_CNT(thigh_ns, I2C_SDA_FALL_NS) - 3)
#define SCL_LCNT(tlow_ns)   (SCL_CNT(tlow_ns, I2C_SCL_FALL_NS) - 1)
#define SDA_HOLD_CNT        (I2C_CLK_KHZ * 300 / 1000000)   /* 300ns */

/*
 * No-progress poll budget. One iteration is a handful of device-memory
 * reads (~0.5us) plus the periodic backoff sleep; 10000 iterations cap a
 * stalled phase at ~35ms wall time. The longest legitimate transaction
 * on these buses is well under 2ms (a 40-byte GT911 burst read), so a
 * stalled phase is always a wedged bus and must be failed fast: with a
 * 100000 budget every stalled transaction cost ~0.4s, and a probe that
 * touches three buses crawled for half a minute per round.
 */
#define I2C_POLL_MAX        10000
/*
 * Idle backoff for the transfer spin: while the wire is busy every idle
 * iteration issues several non-posted MMIO reads over the PCIe link that
 * RP1 shares with the display scan-out DMA, and a tight spin (tens of
 * thousands of reads per transaction) starves the display fetch. After a
 * short burst of no progress yield ~20us instead; the FIFOs cover several
 * wire byte-times, so refilling on a 20us cadence costs no throughput.
 */
#define I2C_IDLE_SPIN_MAX   32u
#define I2C_IDLE_SLEEP_US   20u
/*
 * Drain-tail cadence: the transaction only ends once TFE/!ACTIVITY is
 * observed, so this tail adds up to one poll cycle to every transfer.
 * Tighter than the in-transfer backoff — the drain lasts just a few
 * byte-times, so the read burst is tiny and never starves the display
 * fetch, while every transaction returns tens of us sooner. (usleep()
 * below 200us is a kernel_tic busy-wait, so the cadence is exact.)
 */
#define I2C_DRAIN_SPIN_MAX  8u
#define I2C_DRAIN_SLEEP_US  5u
/* IC_ENABLE_STATUS follows IC_ENABLE within a few clk_sys cycles */
#define I2C_ENABLE_POLL_MAX 100

static uint8_t  _i2c_ready[RP1_I2C_NUM];
/* IC_CON template per bus, holds the selected speed bits */
static uint32_t _i2c_con[RP1_I2C_NUM];
/* RX FIFO depth from IC_COMP_PARAM_1; 1 if the instance does not report it */
static uint16_t _i2c_rx_depth[RP1_I2C_NUM];

/*
 * Default header pinmux. The Pi5 alt-function table puts i2c on a3 for the
 * first eight header pins: SDA0/SCL0 on GPIO0/1, SDA1/SCL1 on GPIO2/3
 * (the header default, with the board's 1.8k pull-ups), SDA2/SCL2 on
 * GPIO4/5, SDA3/SCL3 on GPIO6/7.
 */
static const uint8_t _i2c_pins[4][2] = {
    {0, 1}, {2, 3}, {4, 5}, {6, 7}
};

static inline ewokos_addr_t i2c_base(int bus) {
    return _mmio_base + RP1_I2C_OFF(bus);
}

static inline int i2c_comp_type_ok(ewokos_addr_t base) {
    return get32(base + IC_COMP_TYPE) == IC_COMP_TYPE_VALUE;
}

static int i2c_set_enable(ewokos_addr_t base, uint32_t en) {
    put32(base + IC_ENABLE, en);
    for (uint32_t n = 0; n < I2C_ENABLE_POLL_MAX; n++) {
        if ((get32(base + IC_ENABLE_STATUS) & IC_ENABLE_STATUS_EN) == en)
            return 0;
        usleep(25);
    }
    return -1;
}

/*
 * Clear a pending abort and park the controller; disabling flushes the FIFOs.
 *
 * A poll timeout typically means the TX FIFO ran dry mid transaction, and
 * with EMPTYFIFO_HOLD_MASTER_EN the master is then holding SCL low. In that
 * state the hardware ignores a write clearing IC_ENABLE, so ask for an abort
 * first and let the controller emit a STOP and release the bus, the way
 * linux __i2c_dw_disable() does. Without this the bus would stay wedged for
 * every later transfer.
 */
static void i2c_recover(ewokos_addr_t base) {
    if (get32(base + IC_RAW_INTR_STAT) & IC_RAW_MST_ON_HOLD) {
        put32(base + IC_ENABLE, IC_ENABLE_EN | IC_ENABLE_ABORT);
        for (uint32_t n = 0; n < I2C_POLL_MAX; n++) {
            if ((get32(base + IC_ENABLE) & IC_ENABLE_ABORT) == 0)
                break;
        }
    }
    (void)get32(base + IC_CLR_TX_ABRT);
    (void)get32(base + IC_CLR_INTR);
    i2c_set_enable(base, 0);
}

int bcm2712_i2c_init_pins(int bus, uint32_t sda, uint32_t scl);

/*
 * Common init; pins == NULL skips pinmux (bus 4-6 default), otherwise the
 * two GPIOs are pulled up and muxed to i2c (funcsel a3 on all RP1 pins).
 */
static int i2c_init_impl(int bus, const uint8_t *pins) {
    if (bus < 0 || bus >= RP1_I2C_NUM)
        return BCM2712_I2C_ERR_INVALID;

    /* same window setup as the other RP1 users (uartd, bsp_sd, spi) */
    sys_info_t sysinfo;
    syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo);
    _mmio_base = sysinfo.mmio.v_base;
    ewokos_addr_t main_mapped = syscall3(SYS_MEM_MAP,
            (ewokos_addr_t)sysinfo.mmio.v_base,
            (ewokos_addr_t)sysinfo.mmio.phy_base,
            (ewokos_addr_t)sysinfo.mmio.size);
    if (main_mapped != sysinfo.mmio.v_base) {
        slog("i2c-rp1: main map failed got=%p expected=%p\n",
            (void *)main_mapped, (void *)sysinfo.mmio.v_base);
        return BCM2712_I2C_ERR_MAIN_MAP;
    }
    ewokos_addr_t rp1_vbase = _mmio_base + PI5_RP1_WIN_OFF;
    ewokos_addr_t rp1_mapped = syscall3(SYS_MEM_MAP,
            _mmio_base + PI5_RP1_WIN_OFF,
            PI5_RP1_PHY,
            PI5_RP1_WIN_SIZE);
    if (rp1_mapped != rp1_vbase) {
        slog("i2c-rp1: RP1 map failed got=%p expected=%p\n",
            (void *)rp1_mapped, (void *)rp1_vbase);
        return BCM2712_I2C_ERR_RP1_MAP;
    }

    ewokos_addr_t base = i2c_base(bus);
    if (!i2c_comp_type_ok(base)) {
        int rp1_ret = bcm2712_rp1_init();
        if (rp1_ret != 0)
            return rp1_ret - 10;
    }

    if (pins != NULL) {
        bcm2712_gpio_init();
        for (int i = 0; i < 2; i++) {
            uint32_t pin = pins[i];
            /* funcsel is per-pin on RP1 (pinctrl-rp1.c PIN table):
             * i2c4 sits on ALT2 of GPIO40/41, while every other pair
             * used here (i2c0-3 defaults, i2c1@GPIO10/11, i2c6@GPIO38/39)
             * is ALT3 */
            uint32_t fsel = (pin == 40 || pin == 41) ?
                GPIO_FUNC_ALTF2 : GPIO_FUNC_ALTF3;
            bcm2712_gpio_pull(pin, GPIO_PULL_UP);
            bcm2712_gpio_config(pin, fsel);
        }
    }

    uint32_t comp_type = get32(base + IC_COMP_TYPE);
    if (comp_type != IC_COMP_TYPE_VALUE) {
        slog("i2c-rp1: bus=%d base=%p bad COMP_TYPE=%08x expected=%08x\n",
            bus, (void *)base, comp_type, IC_COMP_TYPE_VALUE);
        return BCM2712_I2C_ERR_COMP_TYPE;
    }
    if (i2c_set_enable(base, 0) != 0) {
        slog("i2c-rp1: bus=%d disable timeout enable=%08x enable_status=%08x status=%08x\n",
            bus, get32(base + IC_ENABLE), get32(base + IC_ENABLE_STATUS),
            get32(base + IC_STATUS));
        return BCM2712_I2C_ERR_DISABLE;
    }

    put32(base + IC_INTR_MASK, 0);
    put32(base + IC_SS_SCL_HCNT, SCL_HCNT(4000));
    put32(base + IC_SS_SCL_LCNT, SCL_LCNT(4700));
    put32(base + IC_FS_SCL_HCNT, SCL_HCNT(600));
    put32(base + IC_FS_SCL_LCNT, SCL_LCNT(1300));
    put32(base + IC_SDA_HOLD, SDA_HOLD_CNT);
    /* polled, so the FIFO thresholds only need to be harmless */
    put32(base + IC_RX_TL, 0);
    put32(base + IC_TX_TL, 0);

    /*
     * Encoded FIFO depths, same fields linux reads. A controller
     * synthesized without ADD_ENCODED_PARAMS reads 0 here, which yields
     * depth 1 and degrades the transfer loop to one byte in flight
     * instead of overflowing anything.
     */
    uint32_t param = get32(base + IC_COMP_PARAM_1);
    _i2c_rx_depth[bus] = ((param >> 8) & 0xff) + 1;

    _i2c_con[bus] = IC_CON_MASTER | IC_CON_SLAVE_DISABLE |
            IC_CON_RESTART_EN | IC_CON_RX_FULL_HLD |
            IC_CON_SPEED_STD;
    put32(base + IC_CON, _i2c_con[bus]);

    _i2c_ready[bus] = 1;
    return 0;
}

int bcm2712_i2c_init(int bus) {
    return i2c_init_impl(bus, (bus >= 0 && bus < 4) ? _i2c_pins[bus] : NULL);
}

/*
 * Init with an explicit sda/scl pin pair instead of the header default —
 * e.g. bus 4 on GPIO40/41 (display connector control i2c, i2c_csi_dsi) or
 * bus 1 on GPIO2/3 when its default pair is used by something else.
 */
int bcm2712_i2c_init_pins(int bus, uint32_t sda, uint32_t scl) {
    if (sda > 53 || scl > 53)
        return BCM2712_I2C_ERR_INVALID;
    uint8_t pins[2] = {(uint8_t)sda, (uint8_t)scl};
    return i2c_init_impl(bus, pins);
}

int bcm2712_i2c_set_speed(int bus, uint32_t hz) {
    if (bus < 0 || bus >= RP1_I2C_NUM)
        return -1;
    if (!_i2c_ready[bus] && bcm2712_i2c_init(bus) != 0)
        return -1;

    ewokos_addr_t base = i2c_base(bus);
    if (i2c_set_enable(base, 0) != 0) {
        /* a dead transaction can leave the master holding SCL (on-hold),
         * in which state a plain disable write is ignored; abort-recover
         * the way i2c_xfer does instead of failing the speed change */
        i2c_recover(base);
        if (i2c_set_enable(base, 0) != 0)
            return -1;
    }

    _i2c_con[bus] &= ~IC_CON_SPEED_MASK;
    _i2c_con[bus] |= (hz <= 100000) ? IC_CON_SPEED_STD : IC_CON_SPEED_FAST;
    put32(base + IC_CON, _i2c_con[bus]);
    return 0;
}

/*
 * One bus transaction: write wlen bytes, then (if rlen > 0) read rlen bytes.
 * With IC_RESTART_EN the controller inserts the repeated start by itself
 * when the direction flips; the explicit STOP flag on the last command ends
 * the transfer.
 *
 * Commands are batched up to the FIFO depths (linux i2c_dw_xfer_msg does the
 * same) rather than one byte at a time, so a transfer that fits in the FIFO
 * never lets the TX FIFO run dry mid-transaction. Read commands are only
 * queued once every write byte is queued, otherwise the direction would
 * flip in the wrong place; outstanding read commands are capped by the RX
 * depth so the RX FIFO cannot overflow.
 */
static int i2c_xfer(int bus, uint8_t addr, const uint8_t *wbuf, int wlen,
        uint8_t *rbuf, int rlen) {
    if (bus < 0 || bus >= RP1_I2C_NUM)
        return -1;
    if (!_i2c_ready[bus] && bcm2712_i2c_init(bus) != 0)
        return -1;
    if (addr > 0x7f)
        return -1;
    if (wlen < 0 || rlen < 0 || (wlen + rlen) == 0)
        return -1;
    if ((wlen > 0 && wbuf == (const uint8_t*)0) ||
            (rlen > 0 && rbuf == (uint8_t*)0))
        return -1;

    ewokos_addr_t base = i2c_base(bus);
    /* a previous caller may have been killed mid transaction, so try to
     * free the bus once before giving up on it */
    if (i2c_set_enable(base, 0) != 0) {
        i2c_recover(base);
        if (i2c_set_enable(base, 0) != 0)
            return -1;
    }
    put32(base + IC_CON, _i2c_con[bus]);
    put32(base + IC_TAR, addr);
    (void)get32(base + IC_CLR_INTR);
    if (i2c_set_enable(base, 1) != 0)
        return -1;

    int w = 0;         /* write bytes queued */
    int rq = 0;        /* read commands queued */
    int r = 0;         /* read bytes taken out of the RX FIFO */
    uint32_t idle = 0;

    while (w < wlen || r < rlen) {
        int progress = 0;

        while (w < wlen &&
                (get32(base + IC_STATUS) & IC_STATUS_TFNF) != 0) {
            uint32_t cmd = wbuf[w];
            if (w == wlen - 1 && rlen == 0)
                cmd |= IC_DATA_CMD_STOP;
            put32(base + IC_DATA_CMD, cmd);
            w++;
            progress = 1;
        }

        if (w == wlen) {
            while (rq < rlen && (rq - r) < _i2c_rx_depth[bus] &&
                    (get32(base + IC_STATUS) & IC_STATUS_TFNF) != 0) {
                uint32_t cmd = IC_DATA_CMD_READ;
                if (rq == rlen - 1)
                    cmd |= IC_DATA_CMD_STOP;
                put32(base + IC_DATA_CMD, cmd);
                rq++;
                progress = 1;
            }
        }

        while (r < rq &&
                (get32(base + IC_STATUS) & IC_STATUS_RFNE) != 0) {
            rbuf[r] = get32(base + IC_DATA_CMD) & 0xff;
            r++;
            progress = 1;
        }

        if (get32(base + IC_RAW_INTR_STAT) & IC_RAW_TX_ABRT)
            goto abort;

        if (progress)
            idle = 0;
        else if (++idle > I2C_POLL_MAX)
            goto abort;
        else if ((idle % I2C_IDLE_SPIN_MAX) == 0)
            usleep(I2C_IDLE_SLEEP_US);
    }

    /*
     * Drain the TX FIFO and wait for the stop to reach the wire; a NAK on
     * the last written byte only shows up as TX_ABRT here.
     */
    for (idle = 0; ; idle++) {
        if (get32(base + IC_RAW_INTR_STAT) & IC_RAW_TX_ABRT)
            goto abort;
        uint32_t st = get32(base + IC_STATUS);
        if ((st & IC_STATUS_TFE) != 0 && (st & IC_STATUS_ACTIVITY) == 0)
            break;
        if (idle > I2C_POLL_MAX)
            goto abort;
        if (idle != 0 && (idle % I2C_DRAIN_SPIN_MAX) == 0)
            usleep(I2C_DRAIN_SLEEP_US);
    }

    i2c_set_enable(base, 0);
    return 0;

abort:
    {
        /* bounded visibility: first abort per bus, then every 256th.
         * Read the abort source BEFORE recover() clears it. */
        static uint32_t abrt_n[RP1_I2C_NUM];
        uint32_t src = get32(base + IC_TX_ABRT_SOURCE);
        uint32_t st = get32(base + IC_STATUS);
        if (abrt_n[bus] == 0 || (abrt_n[bus] % 256) == 0)
            slog("i2c-rp1: bus=%d addr=0x%02x abort src=0x%08x status=0x%08x n=%u\n",
                    bus, addr, src, st, abrt_n[bus] + 1);
        abrt_n[bus]++;
    }
    i2c_recover(base);
    return -1;
}

int bcm2712_i2c_write(int bus, uint8_t addr, const uint8_t *buf, int len) {
    return i2c_xfer(bus, addr, buf, len, (uint8_t*)0, 0);
}

int bcm2712_i2c_read(int bus, uint8_t addr, uint8_t *buf, int len) {
    return i2c_xfer(bus, addr, (const uint8_t*)0, 0, buf, len);
}

int bcm2712_i2c_write_read(int bus, uint8_t addr,
        const uint8_t *wbuf, int wlen, uint8_t *rbuf, int rlen) {
    return i2c_xfer(bus, addr, wbuf, wlen, rbuf, rlen);
}

int bcm2712_i2c_putb(int bus, uint8_t addr, uint8_t reg, uint8_t data) {
    uint8_t buf[2] = { reg, data };
    return i2c_xfer(bus, addr, buf, 2, (uint8_t*)0, 0);
}

int bcm2712_i2c_getb(int bus, uint8_t addr, uint8_t reg) {
    uint8_t data = 0;
    if (i2c_xfer(bus, addr, &reg, 1, &data, 1) != 0)
        return -1;
    return data;
}
