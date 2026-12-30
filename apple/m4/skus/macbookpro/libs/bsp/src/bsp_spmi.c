/*
 * bsp_spmi.c - Apple M4 (T8132) SPMI master controller (gen1 layout).
 *
 * Polled port of drivers/spmi/spmi-apple-controller.c; used by the USB-C
 * Power Delivery controllers on spmi@388908000.
 */
#include <bsp/bsp_spmi.h>
#include <ewoksys/klog.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>

#define SPMI_BUSES  2
#define SPMI_A0_PHYS 0x388908000ULL
#define SPMI_A1_PHYS 0x388a08000ULL
#define SPMI_SIZE    0x4000u
#define SPMI_A0_VA   0x5e020000ULL
#define SPMI_A1_VA   0x5e028000ULL
#define PMGR2_PHYS  0x388280000ULL
#define PMGR2_SIZE  0x4000u
#define PMGR2_VA    0x5e024000ULL
#define PMGR_SPMI_A0_OFF 0x68u

#define SPMI_STATUS 0x00u
#define SPMI_CMD    0x04u
#define SPMI_RSP    0x08u
#define SPMI_ACT    0xa4u

#define SPMI_RX_EMPTY  (1u << 24)
#define SPMI_ACT_FLUSH (1u << 0)

#define SPMI_CMD_EXT_WRITE 0x00u
#define SPMI_CMD_SLEEP     0x11u
#define SPMI_CMD_WAKEUP    0x13u
#define SPMI_CMD_EXT_READ  0x20u
#define SPMI_CMD_EXT_WRITEL 0x30u
#define SPMI_CMD_EXT_READL 0x38u
#define SPMI_CMD_WRITE     0x40u
#define SPMI_CMD_READ      0x60u
#define SPMI_CMD_ZERO_WRITE 0x80u

#define SPMI_TIMEOUT_NS 50000000ULL

static volatile uint8_t* _regs[SPMI_BUSES];
static int _ready[SPMI_BUSES];

static inline uint64_t now_ns(void) {
    uint64_t t = 0;
    kernel_tic_nsec(&t);
    return t;
}

static inline void delay_ns(uint32_t ns) {
    uint64_t end = now_ns() + ns;
    while ((int64_t)(now_ns() - end) < 0)
        __asm__ volatile("yield" ::: "memory");
}

static inline int spmi_bus_valid(int bus) {
    return bus >= 0 && bus < SPMI_BUSES && _ready[bus] && _regs[bus];
}

static inline uint32_t spmi_rd(int bus, uint32_t off) {
    uint32_t v = *(volatile uint32_t*)(_regs[bus] + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}

static inline void spmi_wr(int bus, uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_regs[bus] + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int pmgr2_on(uint32_t off) {
    if (syscall3(SYS_MEM_MAP, PMGR2_VA, PMGR2_PHYS, PMGR2_SIZE) != PMGR2_VA)
        return -1;
    volatile uint32_t* r = (volatile uint32_t*)(PMGR2_VA + off);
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
        delay_ns(10000);
    }
    return -1;
}

int bsp_spmi_init_bus(int bus) {
    if (bus < 0 || bus >= SPMI_BUSES)
        return -1;
    if (_ready[bus])
        return 0;
    uint64_t phys = bus == 0 ? SPMI_A0_PHYS : SPMI_A1_PHYS;
    uint64_t va = bus == 0 ? SPMI_A0_VA : SPMI_A1_VA;
    /* ADT marks NUB_SPMI_A1 power-state-less; A0 has a PMGR2 domain. */
    if (bus == 0 && pmgr2_on(PMGR_SPMI_A0_OFF) != 0) {
        klog("spmi: pmgr power-on failed\n");
        return -1;
    }
    if (syscall3(SYS_MEM_MAP, va, phys, SPMI_SIZE) != va) {
        klog("spmi: mmap failed bus=%d\n", bus);
        return -2;
    }
    _regs[bus] = (volatile uint8_t*)va;
    spmi_wr(bus, SPMI_ACT, SPMI_ACT_FLUSH);
    delay_ns(1000);
    uint64_t end = now_ns() + SPMI_TIMEOUT_NS;
    while (!(spmi_rd(bus, SPMI_STATUS) & SPMI_RX_EMPTY)) {
        if ((int64_t)(now_ns() - end) >= 0) {
            klog("spmi: init flush timeout bus=%d\n", bus);
            return -3;
        }
        (void)spmi_rd(bus, SPMI_RSP);
    }
    _ready[bus] = 1;
    return 0;
}

int bsp_spmi_init(void) {
    return bsp_spmi_init_bus(0);
}

static int spmi_wait_rx(int bus) {
    uint64_t end = now_ns() + SPMI_TIMEOUT_NS;
    do {
        if (!(spmi_rd(bus, SPMI_STATUS) & SPMI_RX_EMPTY))
            return 0;
        delay_ns(1000);
    } while ((int64_t)(now_ns() - end) < 0);
    return -1;
}

static void spmi_recover(int bus) {
    spmi_wr(bus, SPMI_ACT, SPMI_ACT_FLUSH);
    delay_ns(10000);
    for (int i = 0; i < 64; i++) {
        if (spmi_rd(bus, SPMI_STATUS) & SPMI_RX_EMPTY)
            break;
        (void)spmi_rd(bus, SPMI_RSP);
    }
}

static int spmi_raw(int bus, uint8_t opc, uint8_t usid, uint16_t param,
        const uint8_t* wr, uint32_t wrlen, uint8_t* rd, uint32_t rdlen) {
    if (!spmi_bus_valid(bus) || wrlen > 16 || rdlen > 16)
        return -1;
    uint64_t drain_end = now_ns() + SPMI_TIMEOUT_NS;
    while (!(spmi_rd(bus, SPMI_STATUS) & SPMI_RX_EMPTY)) {
        if ((int64_t)(now_ns() - drain_end) >= 0) {
            klog("spmi: pre-drain timeout\n");
            spmi_recover(bus);
            return -7;
        }
        (void)spmi_rd(bus, SPMI_RSP);
        delay_ns(1000);
    }

    spmi_wr(bus, SPMI_CMD, (uint32_t)opc | ((uint32_t)usid << 8) |
            ((uint32_t)param << 16) | (1u << 15));
    uint32_t i = 0;
    while (i < wrlen) {
        uint32_t w = 0;
        for (uint32_t j = 0; j < 4 && i < wrlen; j++, i++)
            w |= (uint32_t)wr[i] << (8 * j);
        spmi_wr(bus, SPMI_CMD, w);
    }
    if (spmi_wait_rx(bus) != 0) {
        klog("spmi: rx timeout opc=%02x sid=%02x\n", opc, usid);
        spmi_recover(bus);
        return -2;
    }
    uint32_t reply = spmi_rd(bus, SPMI_RSP);
    if ((reply & 0xffu) != opc || ((reply >> 8) & 0x7fu) != (usid & 0x7fu)) {
        klog("spmi: bad reply %08x opc=%02x sid=%02x\n", reply, opc, usid);
        spmi_recover(bus);
        return -3;
    }
    if (rdlen) {
        uint32_t parity = (reply >> 16) & 0xffffu;
        uint32_t mask = (1u << rdlen) - 1u;
        if ((~parity) & mask) {
            klog("spmi: parity fail %08x len=%u\n", reply, (unsigned)rdlen);
            spmi_recover(bus);
            return -4;
        }
        i = 0;
        while (i < rdlen) {
            if (spmi_rd(bus, SPMI_STATUS) & SPMI_RX_EMPTY) {
                klog("spmi: missing reply data\n");
                spmi_recover(bus);
                return -5;
            }
            uint32_t d = spmi_rd(bus, SPMI_RSP);
            for (uint32_t j = 0; j < 4 && i < rdlen; j++, i++)
                rd[i] = (uint8_t)((d >> (8 * j)) & 0xffu);
        }
    } else if (!(reply & (1u << 15))) {
        klog("spmi: no ack reply=%08x\n", reply);
        spmi_recover(bus);
        return -6;
    }
    return 0;
}

int bsp_spmi_cmd_bus(int bus, uint8_t usid, uint8_t opc) {
    return spmi_raw(bus, opc, usid, 0, NULL, 0, NULL, 0);
}

int bsp_spmi_reg_read_bus(int bus, uint8_t usid, uint8_t addr5, uint8_t* val) {
    if (!val || addr5 > 0x1f)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_READ | addr5), usid, addr5,
            NULL, 0, val, 1);
}

int bsp_spmi_reg_write_bus(int bus, uint8_t usid, uint8_t addr5, uint8_t val) {
    if (addr5 > 0x1f)
        return -1;
    uint16_t param = (uint16_t)(((uint16_t)val << 8) | addr5);
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_WRITE | addr5), usid, param,
            NULL, 0, NULL, 0);
}

int bsp_spmi_reg_zero_write_bus(int bus, uint8_t usid, uint8_t data) {
    if (data > 0x7f)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_ZERO_WRITE | data), usid,
            (uint16_t)(data << 8), NULL, 0, NULL, 0);
}

int bsp_spmi_ext_read_bus(int bus, uint8_t usid, uint8_t addr8, uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 16)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_EXT_READ | (len - 1)), usid, addr8,
            NULL, 0, buf, len);
}

int bsp_spmi_ext_write_bus(int bus, uint8_t usid, uint8_t addr8, const uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 16)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_EXT_WRITE | (len - 1)), usid, addr8,
            buf, len, NULL, 0);
}

int bsp_spmi_ext_readl_bus(int bus, uint8_t usid, uint16_t addr16, uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 8)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_EXT_READL | (len - 1)), usid, addr16,
            NULL, 0, buf, len);
}

int bsp_spmi_ext_writel_bus(int bus, uint8_t usid, uint16_t addr16, const uint8_t* buf, uint32_t len) {
    if (!buf || !len || len > 8)
        return -1;
    return spmi_raw(bus, (uint8_t)(SPMI_CMD_EXT_WRITEL | (len - 1)), usid, addr16,
            buf, len, NULL, 0);
}

int bsp_spmi_cmd(uint8_t usid, uint8_t opc) {
    return bsp_spmi_cmd_bus(0, usid, opc);
}
int bsp_spmi_reg_read(uint8_t usid, uint8_t addr5, uint8_t* val) {
    return bsp_spmi_reg_read_bus(0, usid, addr5, val);
}
int bsp_spmi_reg_write(uint8_t usid, uint8_t addr5, uint8_t val) {
    return bsp_spmi_reg_write_bus(0, usid, addr5, val);
}
int bsp_spmi_reg_zero_write(uint8_t usid, uint8_t data) {
    return bsp_spmi_reg_zero_write_bus(0, usid, data);
}
int bsp_spmi_ext_read(uint8_t usid, uint8_t addr8, uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_read_bus(0, usid, addr8, buf, len);
}
int bsp_spmi_ext_write(uint8_t usid, uint8_t addr8, const uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_write_bus(0, usid, addr8, buf, len);
}
int bsp_spmi_ext_readl(uint8_t usid, uint16_t addr16, uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_readl_bus(0, usid, addr16, buf, len);
}
int bsp_spmi_ext_writel(uint8_t usid, uint16_t addr16, const uint8_t* buf, uint32_t len) {
    return bsp_spmi_ext_writel_bus(0, usid, addr16, buf, len);
}
