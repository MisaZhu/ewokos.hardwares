/*
 * bsp_i2c.c - Apple M4 (T8132) PASemi SMBus/I2C controller driver.
 *
 * Ported from Linux drivers/i2c/busses/i2c-pasemi-core.c and the Apple
 * platform glue (i2c-pasemi-platform.c).  Polled only: the EwokOS side has
 * no IRQ dispatch for these buses.
 */
#include <bsp/bsp_i2c.h>
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>
#include <string.h>

#define I2C0_PHYS   0x3ad010000ULL
#define I2C1_PHYS   0x3ad014000ULL
#define I2C3_PHYS   0x3ad01c000ULL
#define I2C4_PHYS   0x3ad020000ULL
#define I2C_SIZE    0x4000u
#define I2C1_VA     0x5e000000ULL
#define I2C3_VA     0x5e004000ULL
#define I2C0_VA     0x5e00c000ULL
#define I2C4_VA     0x5e010000ULL

#define PMGR0_PHYS  0x380700000ULL
#define PMGR0_SIZE  0x14000u
#define PMGR0_VA    0x5e008000ULL
#define PMGR_I2C0   0x288u
#define PMGR_I2C1   0x290u
#define PMGR_I2C3   0x2a0u
#define PMGR_I2C4   0x2a8u

#define REG_MTXFIFO 0x00u
#define REG_MRXFIFO 0x04u
#define REG_XFSTA   0x0cu
#define REG_SMSTA   0x14u
#define REG_IMASK   0x18u
#define REG_CTL     0x1cu
#define REG_REV     0x28u

#define MTXFIFO_READ   (1u << 10)
#define MTXFIFO_STOP   (1u << 9)
#define MTXFIFO_START  (1u << 8)

#define MRXFIFO_EMPTY  (1u << 8)

#define SMSTA_XIP      (1u << 28)
#define SMSTA_XEN      (1u << 27)
#define SMSTA_JMD      (1u << 25)
#define SMSTA_JAM      (1u << 24)
#define SMSTA_MTO      (1u << 23)
#define SMSTA_MTA      (1u << 22)
#define SMSTA_MTN      (1u << 21)
#define SMSTA_MRNE     (1u << 19)
#define SMSTA_MTE      (1u << 16)
#define SMSTA_TOM      (1u << 6)

#define CTL_EN         (1u << 11)
#define CTL_MRR        (1u << 10)
#define CTL_MTR        (1u << 9)
#define CTL_UJM        (1u << 8)
#define CTL_CLK_M      0xffu

#define I2C_REF_HZ     24000000u
#define I2C_BUS_HZ     100000u
#define I2C_TIMEOUT_NS 100000000ULL
#define I2C_POLL_NS    10000ULL

/* Pinmux for i2c0 (104/103), i2c1 (0x6a/0x69=106/105), i2c3 (0x2a/0x29=42/41),
 * i2c4 (108/107) on AP bank 3. */
#define PIN_BASE_BANK3 107
#define PIN_I2C0_SDA   (PIN_BASE_BANK3 + 104)
#define PIN_I2C0_SCL   (PIN_BASE_BANK3 + 103)
#define PIN_I2C1_SDA   (PIN_BASE_BANK3 + 0x6a)
#define PIN_I2C1_SCL   (PIN_BASE_BANK3 + 0x69)
#define PIN_I2C3_SDA   (PIN_BASE_BANK3 + 0x2a)
#define PIN_I2C3_SCL   (PIN_BASE_BANK3 + 0x29)
#define PIN_I2C4_SDA   (PIN_BASE_BANK3 + 108)
#define PIN_I2C4_SCL   (PIN_BASE_BANK3 + 107)

static volatile uint8_t* g_pmgr;
static int g_pmgr_mapped;
static int g_i2c_inited[4];

struct i2c_bus_desc {
    uint64_t phys;
    uint64_t va;
    uint32_t pmoff;
    uint8_t sda;
    uint8_t scl;
};
static const struct i2c_bus_desc g_i2c_buses[4] = {
    { I2C1_PHYS, I2C1_VA, PMGR_I2C1, PIN_I2C1_SDA, PIN_I2C1_SCL },
    { I2C3_PHYS, I2C3_VA, PMGR_I2C3, PIN_I2C3_SDA, PIN_I2C3_SCL },
    { I2C0_PHYS, I2C0_VA, PMGR_I2C0, PIN_I2C0_SDA, PIN_I2C0_SCL },
    { I2C4_PHYS, I2C4_VA, PMGR_I2C4, PIN_I2C4_SDA, PIN_I2C4_SCL },
};

static inline uint64_t now_ns(void) {
    uint64_t t = 0;
    kernel_tic_nsec(&t);
    return t;
}

static inline void delay_us(uint32_t us) {
    uint64_t end = now_ns() + (uint64_t)us * 1000ULL;
    while ((int64_t)(now_ns() - end) < 0)
        __asm__ volatile("yield" ::: "memory");
}

static int pmgr_on(uint32_t off) {
    if (!g_pmgr_mapped) {
        if (syscall3(SYS_MEM_MAP, PMGR0_VA, PMGR0_PHYS, PMGR0_SIZE) != PMGR0_VA)
            return -1;
        g_pmgr = (volatile uint8_t*)PMGR0_VA;
        g_pmgr_mapped = 1;
    }
    volatile uint32_t* r = (volatile uint32_t*)(g_pmgr + off);
    uint32_t v = *r;
    if (((v >> 4) & 0xfu) == 0xfu)
        return 0;
    v &= ~((1u << 28) | (1u << 9) | (1u << 8) | 0xfu);
    v |= 0xfu;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    uint64_t end = now_ns() + 100000000ULL;
    while ((int64_t)(now_ns() - end) < 0) {
        if (((*r >> 4) & 0xfu) == 0xfu)
            return 0;
        delay_us(10);
    }
    return -1;
}

static inline uint32_t rd32(bsp_i2c_t* b, uint32_t off) {
    uint32_t v = *(volatile uint32_t*)(b->regs + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

static inline void wr32(bsp_i2c_t* b, uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(b->regs + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void pasemi_reset(bsp_i2c_t* b) {
    uint32_t ctl = CTL_MTR | CTL_MRR | CTL_UJM | (b->clk_div & CTL_CLK_M);
    if (b->rev >= 6)
        ctl |= CTL_EN;
    wr32(b, REG_CTL, ctl);
}

static int pasemi_clear(bsp_i2c_t* b) {
    uint64_t end = now_ns() + I2C_TIMEOUT_NS;
    uint32_t st = 0;
    for (;;) {
        st = rd32(b, REG_SMSTA);
        if (!(st & (SMSTA_XIP | SMSTA_JAM)))
            break;
        if ((int64_t)(now_ns() - end) >= 0) {
            klog("i2c: bus stuck st=%08x\n", st);
            return -1;
        }
        delay_us(10);
    }
    if ((st & (SMSTA_MRNE | SMSTA_JMD | SMSTA_MTO | SMSTA_TOM |
               SMSTA_MTN | SMSTA_MTA)) || !(st & SMSTA_MTE))
        pasemi_reset(b);
    wr32(b, REG_SMSTA, st);
    return 0;
}

static int pasemi_waitready(bsp_i2c_t* b) {
    uint64_t end = now_ns() + I2C_TIMEOUT_NS;
    uint32_t st;
    for (;;) {
        st = rd32(b, REG_SMSTA);
        if (st & SMSTA_XEN)
            break;
        if ((int64_t)(now_ns() - end) >= 0) {
            klog("i2c: timeout st=%08x xf=%08x\n", st, rd32(b, REG_XFSTA));
            return -1;
        }
        delay_us(10);
    }
    if (st & SMSTA_TOM) return -2;
    if (st & SMSTA_MTO) return -3;
    if (st & SMSTA_XIP) return -4;
    if (st & SMSTA_MTA) return -5;
    if (st & SMSTA_MTN) return -6;
    wr32(b, REG_SMSTA, SMSTA_XEN);
    return 0;
}

static inline void txfifo(bsp_i2c_t* b, uint32_t v) {
    wr32(b, REG_MTXFIFO, v);
}

static inline uint32_t rxfifo(bsp_i2c_t* b) {
    return rd32(b, REG_MRXFIFO);
}

int bsp_i2c_transfer(bsp_i2c_t* bus, uint8_t addr7,
        const uint8_t* wbuf, uint32_t wlen,
        uint8_t* rbuf, uint32_t rlen) {
    if (!bus || !bus->ready || (wlen && !wbuf) || (rlen && !rbuf))
        return -1;
    if (!wlen && !rlen)
        return 0;
    if (rlen > 0xff || wlen > 0xff)
        return -2;
    int ret = pasemi_clear(bus);
    if (ret)
        return ret;

    if (wlen) {
        txfifo(bus, MTXFIFO_START | (uint32_t)(addr7 << 1));
        for (uint32_t i = 0; i < wlen; i++) {
            uint32_t v = wbuf[i];
            if (i == wlen - 1 && !rlen)
                v |= MTXFIFO_STOP;
            txfifo(bus, v);
        }
    }
    if (rlen) {
        txfifo(bus, MTXFIFO_START | (uint32_t)(addr7 << 1) | 1u);
        txfifo(bus, MTXFIFO_READ | MTXFIFO_STOP | rlen);
    }
    ret = pasemi_waitready(bus);
    if (ret) {
        pasemi_reset(bus);
        return ret;
    }
    if (rlen) {
        for (uint32_t i = 0; i < rlen; i++) {
            uint32_t v = rxfifo(bus);
            if (v & MRXFIFO_EMPTY) {
                pasemi_reset(bus);
                return -7;
            }
            rbuf[i] = (uint8_t)(v & 0xffu);
        }
    }
    return 0;
}

int bsp_i2c_init(bsp_i2c_t* bus, int index) {
    if (!bus || index < 0 || index >= 4)
        return -1;
    memset(bus, 0, sizeof(*bus));
    const struct i2c_bus_desc* d = &g_i2c_buses[index];

    bsp_gpio_init();
    bsp_gpio_set_func(d->sda, 1);
    bsp_gpio_set_func(d->scl, 1);
    if (pmgr_on(d->pmoff) != 0) {
        klog("i2c: pmgr power-on failed idx=%d\n", index);
        return -2;
    }
    if (syscall3(SYS_MEM_MAP, d->va, d->phys, I2C_SIZE) != d->va) {
        klog("i2c: mmio map failed idx=%d\n", index);
        return -3;
    }
    bus->regs = (volatile uint8_t*)d->va;
    bus->clk_div = (I2C_REF_HZ + 16u * I2C_BUS_HZ - 1u) / (16u * I2C_BUS_HZ);
    if (bus->clk_div < 4)
        bus->clk_div = 4;
    bus->rev = rd32(bus, REG_REV);
    wr32(bus, REG_IMASK, 0);
    pasemi_reset(bus);
    bus->ready = 1;
    g_i2c_inited[index] = 1;
    return 0;
}

int bsp_i2c_reg8_read8(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg, uint8_t* val) {
    uint8_t r = 0;
    int ret = bsp_i2c_transfer(bus, addr7, &reg, 1, &r, 1);
    if (ret == 0 && val)
        *val = r;
    return ret;
}

int bsp_i2c_reg8_write8(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return bsp_i2c_transfer(bus, addr7, buf, 2, NULL, 0);
}

int bsp_i2c_reg8_read(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg,
        uint8_t* buf, uint32_t len) {
    if (!buf || !len)
        return -1;
    return bsp_i2c_transfer(bus, addr7, &reg, 1, buf, len);
}

int bsp_i2c_reg8_write(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg,
        const uint8_t* buf, uint32_t len) {
    uint8_t tmp[64];
    if (!buf || !len || len > sizeof(tmp) - 1)
        return -1;
    tmp[0] = reg;
    memcpy(&tmp[1], buf, len);
    return bsp_i2c_transfer(bus, addr7, tmp, len + 1, NULL, 0);
}

int bsp_i2c_reg16_read8(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg, uint8_t* val) {
    uint8_t r = 0;
    uint8_t w[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    int ret = bsp_i2c_transfer(bus, addr7, w, 2, &r, 1);
    if (ret == 0 && val)
        *val = r;
    return ret;
}

int bsp_i2c_reg16_write8(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg, uint8_t val) {
    uint8_t w[3] = { (uint8_t)(reg >> 8), (uint8_t)reg, val };
    return bsp_i2c_transfer(bus, addr7, w, 3, NULL, 0);
}

int bsp_i2c_reg16_read(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg,
        uint8_t* buf, uint32_t len) {
    if (!buf || !len)
        return -1;
    uint8_t w[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    return bsp_i2c_transfer(bus, addr7, w, 2, buf, len);
}

int bsp_i2c_reg16_write(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg,
        const uint8_t* buf, uint32_t len) {
    uint8_t tmp[64];
    if (!buf || !len || len > sizeof(tmp) - 2)
        return -1;
    tmp[0] = (uint8_t)(reg >> 8);
    tmp[1] = (uint8_t)reg;
    memcpy(&tmp[2], buf, len);
    return bsp_i2c_transfer(bus, addr7, tmp, len + 2, NULL, 0);
}
