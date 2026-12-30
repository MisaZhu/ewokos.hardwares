/* SPDX-License-Identifier: MIT */
/* Minimal T8132 PMGR power-state control for the MacBook Pro display driver. */
#include "pmgr.h"
#include "m4_plat.h"
#include "utils.h"

#define PMGR_BASE 0x380700000ULL
/* J604 extends PMGR to 0x26000 so ps_disp_cpu retention registers at
 * 0x2504c/0x25070 are mapped. */
#define PMGR_SIZE 0x26000u
#define PMGR2_BASE 0x388280000ULL
#define PMGR2_SIZE 0x4000u
#define PS_PROT_BASE 0x38079c000ULL
#define PS_PROT_SIZE 0x4000u
#define PS_PROT_ENABLE 0x20u
#define PS_PROT_LOCK 0x24u
#define PS_PROT_SLICE(n) (0x100u + 0x40u * (u32)(n))
#define PS_PROT_SLICE_ON (1u << 4)
#define PMC_RAILS_BASE 0x3828aa000ULL
#define PMC_RAILS_SIZE 0x3000u
#define PMC_BWR_ENABLE 0x2020u
#define PMC_BOOST_ENABLE 0x2028u

#define PMGR_PS_TARGET GENMASK(3, 0)
#define PMGR_PS_ACTUAL GENMASK(7, 4)
#define PMGR_WAS_PWRGATED BIT(8)
#define PMGR_WAS_CLKGATED BIT(9)
#define PMGR_DEV_DISABLE BIT(10)
#define PMGR_PS_AUTO GENMASK(27, 24)
#define PMGR_AUTO_ENABLE BIT(28)
#define PMGR_RESET BIT(31)

#define PMGR_PS_ACTIVE 0xf
#define PMGR_PS_PWRGATE 0x0
#define PMGR_POLL_TIMEOUT_US 10000
#define PMGR_BUSY (1u << 11)
#define PMGR_PS_RESET (1u << 12)
#define PMGR_FLAGS ((1u << 8) | (1u << 9))
#define PMGR_PS_ALL_ON 0xffu

struct pmgr_retention {
    u32 offset;
    u32 mask;
    u32 value;
    u32 saved;
    int valid;
};

static struct pmgr_retention disp_cpu_retention[] = {
    { 0x2504c, 0x3, 0x3, 0, 0 },
    { 0x25070, 0x1, 0x0, 0, 0 },
};
static struct pmgr_retention dcpext0_cpu_retention[] = {
    { 0x256cc, 0x3, 0x3, 0, 0 },
    { 0x256f0, 0x3, 0x0, 0, 0 },
};
static struct pmgr_retention dcpext1_cpu_retention[] = {
    { 0x25b4c, 0x3, 0x3, 0, 0 },
    { 0x25b70, 0x3, 0x0, 0, 0 },
};

struct retention_ctx {
    const char* name;
    struct pmgr_retention* regs;
    size_t count;
    int active;
    u32 reg_off;
    u32 saved_reg;
};

static struct retention_ctx retention_disp = {
    "disp_cpu", disp_cpu_retention, ARRAY_SIZE(disp_cpu_retention), 0, 0, 0 };
static struct retention_ctx retention_ext0 = {
    "dispext0_cpu", dcpext0_cpu_retention,
    ARRAY_SIZE(dcpext0_cpu_retention), 0, 0, 0 };
static struct retention_ctx retention_ext1 = {
    "dispext1_cpu", dcpext1_cpu_retention,
    ARRAY_SIZE(dcpext1_cpu_retention), 0, 0, 0 };

static volatile u8* pmgr_regs(void);

static inline u32 pmgr_read_at(u32 off) {
    return read32((uintptr_t)(pmgr_regs() + off));
}

static inline void pmgr_write_at(u32 off, u32 val) {
    *(volatile u32*)(uintptr_t)(pmgr_regs() + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void retention_apply(struct retention_ctx* ctx) {
    for (size_t i = 0; i < ctx->count; i++) {
        struct pmgr_retention* r = &ctx->regs[i];
        r->saved = pmgr_read_at(r->offset);
        r->valid = 1;
        u32 want = (r->saved & ~r->mask) | (r->value & r->mask);
        pmgr_write_at(r->offset, want);
        u32 now = pmgr_read_at(r->offset);
        if (now != want)
            printf("pmgr: %s retention 0x%x write 0x%x read 0x%x\n",
                    ctx->name, r->offset, want, now);
    }
}

static void retention_restore(struct retention_ctx* ctx) {
    if (!ctx->active)
        return;
    for (size_t i = 0; i < ctx->count; i++) {
        struct pmgr_retention* r = &ctx->regs[i];
        if (!r->valid)
            continue;
        u32 now = pmgr_read_at(r->offset);
        u32 want = (now & ~r->mask) | (r->saved & r->mask);
        pmgr_write_at(r->offset, want);
        r->valid = 0;
    }
    ctx->active = 0;
    pmgr_write_at(ctx->reg_off,
            (pmgr_read_at(ctx->reg_off) & ~PMGR_AUTO_ENABLE) |
            (ctx->saved_reg & PMGR_AUTO_ENABLE));
}

static void retention_prepare_power_off(struct retention_ctx* ctx,
        u32 reg_off, u32 reg) {
    uintptr_t addr = (uintptr_t)(pmgr_regs() + reg_off);
    if ((reg & (PMGR_RESET | PMGR_PS_RESET | PMGR_BUSY | PMGR_DEV_DISABLE)) ||
            (reg & (PMGR_PS_TARGET | PMGR_PS_ACTUAL)) != PMGR_PS_ALL_ON)
        return;
    ctx->reg_off = reg_off;
    ctx->saved_reg = reg;
    if (reg & PMGR_AUTO_ENABLE) {
        u32 off = reg & ~(PMGR_AUTO_ENABLE | PMGR_FLAGS);
        *(volatile u32*)addr = off;
        __asm__ volatile("dsb sy" ::: "memory");
        if (poll32(addr, PMGR_AUTO_ENABLE | PMGR_PS_TARGET | PMGR_PS_ACTUAL,
                FIELD_PREP(PMGR_PS_TARGET, PMGR_PS_ACTIVE) |
                FIELD_PREP(PMGR_PS_ACTUAL, PMGR_PS_ACTIVE), PMGR_POLL_TIMEOUT_US))
            printf("pmgr: %s auto-disable wait timeout\n", ctx->name);
    }
    retention_apply(ctx);
    ctx->active = 1;
}

static struct retention_ctx* retention_for_domain(const char* name) {
    if (!name)
        return NULL;
    if (!strcmp(name, "disp_cpu"))
        return &retention_disp;
    if (!strcmp(name, "dispext0_cpu"))
        return &retention_ext0;
    if (!strcmp(name, "dispext1_cpu"))
        return &retention_ext1;
    return NULL;
}

struct pmgr_domain {
    u32 offset;
    const char* name;
    u8 window; /* 0: PMGR0 (common/disp), 1: PMGR2 (ATC usb aon/usb) */
};

/* Parent domains precede their children. */
static const struct pmgr_domain dcp_domains[] = {
    { 0x240, "disp_sys" },
    { 0x248, "disp_fe" },
    { 0x10000, "disp_cpu" },
};

static const struct pmgr_domain dptx_phy_domains[] = {
    { 0x3c8, "dptx_phy" },
};

static const struct pmgr_domain dcpext0_domains[] = {
    { 0x1d8, "dispext0_sys" },
    { 0x1e0, "dispext0_fe" },
    { 0x1e8, "dispext0_cpu" },
};

static const struct pmgr_domain atc0_domains[] = {
    { 0x378, "atc0_common", 0 },
    { 0xb0, "atc0_usb_aon", 1 },
    { 0xc0, "atc0_usb", 1 },
};

static const struct pmgr_domain atc1_domains[] = {
    { 0x428, "atc1_common", 0 },
    { 0xb8, "atc1_usb_aon", 1 },
    { 0xc8, "atc1_usb", 1 },
};

static const struct pmgr_domain atc2_domains[] = {
    { 0x450, "atc2_common", 0 },
    { 0xd0, "atc2_usb_aon", 1 },
    { 0xe0, "atc2_usb", 1 },
};

static const struct pmgr_domain atc3_domains[] = {
    { 0x480, "atc3_common", 0 },
    { 0xd8, "atc3_usb_aon", 1 },
    { 0xe8, "atc3_usb", 1 },
};

static const struct pmgr_domain dcpext1_domains[] = {
    { 0x4e0, "dispext1_sys" },
    { 0x4e8, "dispext1_fe" },
    { 0x4f0, "dispext1_cpu" },
};

static const struct pmgr_domain sio_domains[] = {
    { 0x268, "sio_cpu" },
};

static const struct pmgr_domain dpa1_domains[] = {
    { 0x418, "dpa1" },
};

static volatile u8* pmgr_regs(void) {
    static void* regs;
    if (!regs)
        regs = m4_map_mmio(PMGR_BASE, PMGR_SIZE);
    return (volatile u8*)regs;
}

static volatile u8* pmgr_regs2(void) {
    static void* regs;
    if (!regs)
        regs = m4_map_mmio(PMGR2_BASE, PMGR2_SIZE);
    return (volatile u8*)regs;
}

static volatile u8* ps_prot_regs(void) {
    static void* regs;
    if (!regs)
        regs = m4_map_mmio(PS_PROT_BASE, PS_PROT_SIZE);
    return (volatile u8*)regs;
}

static volatile u8* pmc_rails_regs(void) {
    static void* regs;
    if (!regs)
        regs = m4_map_mmio(PMC_RAILS_BASE, PMC_RAILS_SIZE);
    return (volatile u8*)regs;
}

static int pmc_bit_update(u32 off, u32 bit, int on) {
    volatile u8* base = pmc_rails_regs();
    if (!base || bit >= 32)
        return -1;
    u32 old = read32((uintptr_t)(base + off));
    u32 val = on ? (old | (1u << bit)) : (old & ~(1u << bit));
    if (val == old)
        return 0;
    *(volatile u32*)(uintptr_t)(base + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
    u32 now = read32((uintptr_t)(base + off));
    if ((now ^ val) & (1u << bit)) {
        printf("pmgr: pmc enable 0x%x bit %u did not turn %d\n",
                off, bit, on ? 1 : 0);
        return -1;
    }
    return 0;
}

int pmgr_pmc_interface_set(u32 bwr_bit, u32 boost_bit, int on) {
    volatile u8* base = pmc_rails_regs();
    if (!base || bwr_bit >= 32 || boost_bit >= 32)
        return -1;
    int prev_boost = !!(read32((uintptr_t)(base + PMC_BOOST_ENABLE)) &
            (1u << boost_bit));
    int r1 = pmc_bit_update(PMC_BOOST_ENABLE, boost_bit, on);
    if (r1 != 0)
        return r1;
    int r2 = pmc_bit_update(PMC_BWR_ENABLE, bwr_bit, on);
    if (r2 != 0)
        (void)pmc_bit_update(PMC_BOOST_ENABLE, boost_bit, prev_boost);
    return r2;
}

int pmgr_pmc_disp0_init(void) {
    volatile u8* base = pmc_rails_regs();
    if (!base)
        return -1;
    u32 boost = read32((uintptr_t)(base + PMC_BOOST_ENABLE));
    if (!(boost & 1u)) {
        printf("pmgr: PMC disp0 boost bit0 clear (0x%x), BWR unchanged\n", boost);
        return 0;
    }
    u32 bwr = read32((uintptr_t)(base + PMC_BWR_ENABLE));
    if (!(bwr & 1u)) {
        printf("pmgr: PMC disp0 boost=0x%x bwr=0x%x, enabling BWR bit0\n",
                boost, bwr);
        return pmc_bit_update(PMC_BWR_ENABLE, 0, 1);
    }
    printf("pmgr: PMC disp0 interface boost=0x%x bwr=0x%x\n", boost, bwr);
    return 0;
}

int pmgr_pmc_disp0_off(u32* saved_bits) {
    volatile u8* base = pmc_rails_regs();
    if (!base || !saved_bits)
        return -1;
    u32 boost = read32((uintptr_t)(base + PMC_BOOST_ENABLE));
    u32 bwr = read32((uintptr_t)(base + PMC_BWR_ENABLE));
    *saved_bits = ((boost & 1u) ? 1u : 0u) | ((bwr & 1u) ? 2u : 0u);
    int rb = 0, rc = 0;
    if (boost & 1u)
        rb = pmc_bit_update(PMC_BOOST_ENABLE, 0, 0);
    if (bwr & 1u) {
        rc = pmc_bit_update(PMC_BWR_ENABLE, 0, 0);
        if (rc != 0 && (boost & 1u))
            (void)pmc_bit_update(PMC_BOOST_ENABLE, 0, 1);
    }
    return rb ? rb : rc;
}

void pmgr_pmc_disp0_on(u32 saved_bits) {
    if (saved_bits & 1u)
        (void)pmc_bit_update(PMC_BOOST_ENABLE, 0, 1);
    if (saved_bits & 2u)
        (void)pmc_bit_update(PMC_BWR_ENABLE, 0, 1);
}

int pmgr_ps_prot_clear(u32 slice, u32* saved) {
    volatile u8* base = ps_prot_regs();
    if (!base || !saved || slice >= 64)
        return -1;
    u32 enable = read32((uintptr_t)(base + PS_PROT_ENABLE));
    u32 lock = read32((uintptr_t)(base + PS_PROT_LOCK));
    if (!(enable & 1u) || (lock & 1u)) {
        printf("pmgr: ps_prot slice %u unusable enable=0x%x lock=0x%x\n",
                slice, enable, lock);
        return -1;
    }
    u32 off = PS_PROT_SLICE(slice);
    u32 value = read32((uintptr_t)(base + off));
    *saved = value;
    if (value & PS_PROT_SLICE_ON) {
        u32 want = value & ~PS_PROT_SLICE_ON;
        *(volatile u32*)(uintptr_t)(base + off) = want;
        __asm__ volatile("dsb sy" ::: "memory");
        u32 now = read32((uintptr_t)(base + off));
        if (now != want)
            printf("pmgr: ps_prot slice %u clear write 0x%x read 0x%x\n",
                    slice, want, now);
    }
    return 0;
}

int pmgr_ps_prot_restore(u32 slice, u32 saved) {
    volatile u8* base = ps_prot_regs();
    if (!base || slice >= 64 || saved == 0)
        return -1;
    u32 off = PS_PROT_SLICE(slice);
    *(volatile u32*)(uintptr_t)(base + off) = saved;
    __asm__ volatile("dsb sy" ::: "memory");
    u32 now = read32((uintptr_t)(base + off));
    if (now != saved)
        printf("pmgr: ps_prot slice %u restore write 0x%x read 0x%x\n",
                slice, saved, now);
    return 0;
}

static volatile u8* pmgr_base_for(const struct pmgr_domain* d) {
    return d->window ? pmgr_regs2() : pmgr_regs();
}

static int pmgr_set_mode(volatile u8* base, const struct pmgr_domain* domain, u8 mode) {
    uintptr_t addr = (uintptr_t)(base + domain->offset);
    u32 before = read32(addr);
    mask32(addr, PMGR_AUTO_ENABLE | PMGR_WAS_CLKGATED | PMGR_WAS_PWRGATED | PMGR_PS_TARGET,
           FIELD_PREP(PMGR_PS_TARGET, mode));
    if (poll32(addr, PMGR_PS_ACTUAL, FIELD_PREP(PMGR_PS_ACTUAL, mode),
               PMGR_POLL_TIMEOUT_US)) {
        printf("pmgr: timeout setting %s mode %x (before=0x%08x now=0x%08x)\n",
                domain->name, mode, before, read32(addr));
        return -1;
    }
    u32 after = read32(addr);
    if (before != after)
        printf("pmgr: %s mode %x 0x%08x -> 0x%08x\n",
                domain->name, mode, before, after);
    return 0;
}

static int pmgr_path_domains(const char* path, const struct pmgr_domain** out, size_t* count) {
    if (!path)
        return -1;
    if (!strcmp(path, "sio_cpu")) {
        *out = sio_domains;
        *count = ARRAY_SIZE(sio_domains);
        return 0;
    }
    if (!strcmp(path, "dpa1")) {
        *out = dpa1_domains;
        *count = ARRAY_SIZE(dpa1_domains);
        return 0;
    }
    if (strstr(path, "dptx-phy")) {
        *out = dptx_phy_domains;
        *count = ARRAY_SIZE(dptx_phy_domains);
        return 0;
    }
    if (strstr(path, "atc-phy0") || strstr(path, "atcphy0")) {
        *out = atc0_domains;
        *count = ARRAY_SIZE(atc0_domains);
        return 0;
    }
    if (strstr(path, "atc-phy1") || strstr(path, "atcphy1")) {
        *out = atc1_domains;
        *count = ARRAY_SIZE(atc1_domains);
        return 0;
    }
    if (strstr(path, "atc-phy2") || strstr(path, "atcphy2")) {
        *out = atc2_domains;
        *count = ARRAY_SIZE(atc2_domains);
        return 0;
    }
    if (strstr(path, "atc-phy3") || strstr(path, "atcphy3")) {
        *out = atc3_domains;
        *count = ARRAY_SIZE(atc3_domains);
        return 0;
    }
    if (strstr(path, "dcpext1")) {
        *out = dcpext1_domains;
        *count = ARRAY_SIZE(dcpext1_domains);
        return 0;
    }
    if (strstr(path, "dcpext0")) {
        *out = dcpext0_domains;
        *count = ARRAY_SIZE(dcpext0_domains);
        return 0;
    }
    if (strstr(path, "dcp")) {
        *out = dcp_domains;
        *count = ARRAY_SIZE(dcp_domains);
        return 0;
    }
    return -1;
}

int pmgr_init(void) {
    return pmgr_regs() ? 0 : -1;
}

int pmgr_adt_power_enable(const char* path) {
    const struct pmgr_domain* domains;
    size_t count;
    if (!pmgr_regs() || !pmgr_regs2() ||
            pmgr_path_domains(path, &domains, &count) < 0) {
        printf("pmgr: unknown domain path %s\n", path ? path : "?");
        return -1;
    }
    for (size_t i = 0; i < count; i++) {
        volatile u8* base = pmgr_base_for(&domains[i]);
        if (!base || pmgr_set_mode(base, &domains[i], PMGR_PS_ACTIVE) < 0)
            return -1;
        if (!strcmp(domains[i].name, "dispext0_sys"))
            (void)pmgr_pmc_interface_set(3, 1, 1);
        else if (!strcmp(domains[i].name, "dispext1_sys"))
            (void)pmgr_pmc_interface_set(4, 2, 1);
        struct retention_ctx* rctx = retention_for_domain(domains[i].name);
        if (rctx)
            retention_restore(rctx);
    }
    return 0;
}

int pmgr_adt_power_disable(const char* path) {
    const struct pmgr_domain* domains;
    size_t count;
    if (!pmgr_regs() || !pmgr_regs2() ||
            pmgr_path_domains(path, &domains, &count) < 0)
        return -1;
    for (size_t i = count; i-- > 0;) {
        volatile u8* base = pmgr_base_for(&domains[i]);
        struct retention_ctx* rctx = retention_for_domain(domains[i].name);
        int pmc_bwr = 0, pmc_boost = 0;
        int is_pmc_ext0 = !strcmp(domains[i].name, "dispext0_sys");
        int is_pmc_ext1 = !strcmp(domains[i].name, "dispext1_sys");
        if (is_pmc_ext0)
            pmc_bwr = 3, pmc_boost = 1;
        else if (is_pmc_ext1)
            pmc_bwr = 4, pmc_boost = 2;
        if (rctx && base)
            retention_prepare_power_off(rctx, domains[i].offset,
                    read32((uintptr_t)(base + domains[i].offset)));
        if (pmc_bwr)
            (void)pmgr_pmc_interface_set((u32)pmc_bwr, (u32)pmc_boost, 0);
        if (!base || pmgr_set_mode(base, &domains[i], PMGR_PS_PWRGATE) < 0) {
            if (pmc_bwr)
                (void)pmgr_pmc_interface_set((u32)pmc_bwr, (u32)pmc_boost, 1);
            if (rctx)
                retention_restore(rctx);
            return -1;
        }
    }
    return 0;
}

int pmgr_adt_power_is_active(const char* path) {
    const struct pmgr_domain* domains;
    size_t count;
    if (!pmgr_regs() || !pmgr_regs2() ||
            pmgr_path_domains(path, &domains, &count) < 0)
        return -1;
    for (size_t i = 0; i < count; i++) {
        volatile u8* base = pmgr_base_for(&domains[i]);
        if (!base)
            return 0;
        u32 reg = read32((uintptr_t)(base + domains[i].offset));
        if (FIELD_GET(PMGR_PS_ACTUAL, reg) != PMGR_PS_ACTIVE)
            return 0;
    }
    return 1;
}

int pmgr_reset(int die, const char* name) {
    (void)die;
    volatile u8* base = pmgr_regs();
    if (!base || !name)
        return -1;
    const struct pmgr_domain* target = NULL;
    if (strstr(name, "DISPEXT1"))
        target = &dcpext1_domains[2];
    else if (strstr(name, "DISPEXT"))
        target = &dcpext0_domains[2];
    else if (strstr(name, "DISP0") || strstr(name, "DISP_CPU") ||
             strstr(name, "disp_cpu"))
        target = &dcp_domains[2];
    else if (strstr(name, "CPU"))
        target = &dcp_domains[2];
    if (!target) {
        printf("pmgr: reset unknown device %s\n", name);
        return -1;
    }
    uintptr_t addr = (uintptr_t)(base + target->offset);
    u32 reg = read32(addr);
    if (FIELD_GET(PMGR_PS_ACTUAL, reg) != PMGR_PS_ACTIVE) {
        printf("pmgr: reset refused for inactive %s (reg=0x%08x)\n", target->name, reg);
        return -1;
    }
    set32(addr, PMGR_DEV_DISABLE);
    set32(addr, PMGR_RESET);
    udelay(10);
    clear32(addr, PMGR_RESET);
    clear32(addr, PMGR_DEV_DISABLE);
    printf("pmgr: reset %s done (reg=0x%08x)\n", target->name, read32(addr));
    return 0;
}

int pmgr_power_on(int die, const char* name) {
    (void)die; (void)name;
    return 0;
}
