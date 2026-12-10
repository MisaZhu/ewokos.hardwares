#include <csr.h>
#include <kprintf.h>
#include <kstring.h>
#include <mm/mmu.h>
#include <stdbool.h>

#include "aia.h"
#include "fdt.h"

#define CSR_SISELECT 0x150
#define CSR_SIREG 0x151
#define CSR_STOPEI 0x15c

#define IMSIC_EIDELIVERY 0x70
#define IMSIC_EITHRESHOLD 0x72
#define IMSIC_EIE0 0xc0
#define IMSIC_TOPEI_ID_SHIFT 16

#define APLIC_DOMAINCFG 0x0000
#define APLIC_DOMAINCFG_IE (1U << 8)
#define APLIC_SOURCECFG 0x0004
#define APLIC_SOURCECFG_LEVEL_HIGH 6
#define APLIC_SETIENUM 0x1edc
#define APLIC_CLRIENUM 0x1fdc
#define APLIC_TARGET 0x3004
#define APLIC_TARGET_HART_SHIFT 18

static uint32_t g_enabled[(K3_AIA_MAX_SOURCE + 31) / 32];

static inline void aplic_write(uint32_t offset, uint32_t value) {
    put32(k3_aplic_base + offset, value);
}

static inline void imsic_write(uint32_t selector, uint64_t value) {
    csr_write(CSR_SISELECT, selector);
    csr_write(CSR_SIREG, value);
}

static void imsic_enable(uint32_t source, bool enable) {
    uint32_t index = source / 64;
    uint32_t bit = source % 64;
    uint64_t mask = 1ULL << bit;
    uint64_t value;

    csr_write(CSR_SISELECT, IMSIC_EIE0 + index);
    value = csr_read(CSR_SIREG);
    value = enable ? (value | mask) : (value & ~mask);
    csr_write(CSR_SIREG, value);
}

static bool external_enabled(void) {
    for(uint32_t i = 0; i < sizeof(g_enabled) / sizeof(g_enabled[0]); i++) {
        if(g_enabled[i] != 0)
            return true;
    }
    return false;
}

void k3_aia_core_init(uint32_t hart) {
    (void)hart;
    imsic_write(IMSIC_EITHRESHOLD, 0);
    imsic_write(IMSIC_EIDELIVERY, 1);
}

int32_t k3_aia_init(void) {
    if(k3_aplic_base == 0 || k3_imsic_base == 0)
        return -1;

    memset(g_enabled, 0, sizeof(g_enabled));
    k3_aia_core_init((uint32_t)k3_boot_hartid);
    aplic_write(APLIC_DOMAINCFG, APLIC_DOMAINCFG_IE);
    csr_clear(CSR_SIE, SIE_SEIE | SIE_SSIE);
    printf("[K3] AIA ready aplic=0x%llx imsic=0x%llx\n",
           (unsigned long long)k3_aplic_base,
           (unsigned long long)k3_imsic_base);
    return 0;
}

int32_t k3_aia_enable(uint32_t source, uint32_t hart) {
    if(source == 0 || source >= K3_AIA_MAX_SOURCE ||
       k3_aplic_base == 0 || k3_imsic_base == 0)
        return -1;

    aplic_write(APLIC_SOURCECFG + (source - 1) * 4,
                APLIC_SOURCECFG_LEVEL_HIGH);
    aplic_write(APLIC_TARGET + (source - 1) * 4,
                ((hart & 0x3fffU) << APLIC_TARGET_HART_SHIFT) | source);
    imsic_enable(source, true);
    aplic_write(APLIC_SETIENUM, source);
    g_enabled[source / 32] |= 1U << (source % 32);
    csr_set(CSR_SIE, SIE_SEIE);
    return 0;
}

void k3_aia_disable(uint32_t source) {
    if(source == 0 || source >= K3_AIA_MAX_SOURCE)
        return;

    aplic_write(APLIC_CLRIENUM, source);
    imsic_enable(source, false);
    g_enabled[source / 32] &= ~(1U << (source % 32));
    if(!external_enabled())
        csr_clear(CSR_SIE, SIE_SEIE);
}

uint32_t k3_aia_claim(void) {
    uint64_t top = csr_swap(CSR_STOPEI, 0);
    uint32_t source = (uint32_t)(top >> IMSIC_TOPEI_ID_SHIFT) & 0x7ffU;
    if(source == 0 || source >= K3_AIA_MAX_SOURCE)
        return 0;
    return source;
}
