/* SPDX-License-Identifier: MIT */
/* Minimal J773g PMGR power-state control for the user-space display driver. */
#include "pmgr.h"
#include "m4_plat.h"
#include "utils.h"

#define PMGR_BASE 0x380700000ULL
#define PMGR_SIZE 0x14000u
#define PMGR2_BASE 0x388280000ULL
#define PMGR2_SIZE 0x4000u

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

static const struct pmgr_domain atc3_domains[] = {
    { 0x480, "atc3_common", 0 },
    { 0xd8, "atc3_usb_aon", 1 },
    { 0xe8, "atc3_usb", 1 },
};

static const struct pmgr_domain atc1_domains[] = {
    { 0x428, "atc1_common", 0 },
    { 0xb8, "atc1_usb_aon", 1 },
    { 0xc8, "atc1_usb", 1 },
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
    if (strstr(path, "atc-phy1") || strstr(path, "atcphy1")) {
        *out = atc1_domains;
        *count = ARRAY_SIZE(atc1_domains);
        return 0;
    }
    if (strstr(path, "atc-phy") || strstr(path, "atcphy")) {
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
        if (!base || pmgr_set_mode(base, &domains[i], PMGR_PS_PWRGATE) < 0)
            return -1;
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
