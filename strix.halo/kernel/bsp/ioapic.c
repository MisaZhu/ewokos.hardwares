/* IOAPIC redirection for the legacy ISA IRQs.
 *
 * Real Strix Halo firmware routes timer/PS2/RTC through the IOAPIC (MADT
 * "Using IOAPIC for interrupt routing"), so the 8259-only path the x86 port
 * started with cannot receive them on hardware.  QEMU q35 also exposes an
 * IOAPIC, which makes this verifiable in the emulator before bare metal.
 *
 * Only the first IOAPIC instance and GSI 0-31 are handled: the legacy IRQs
 * all live there (the board's second instance starts at GSI 24 on real
 * hardware but nothing we drive is wired above GSI 15). */
#include <kernel/system.h>
#include <mm/mmu.h>
#include "arch.h"
#include "ioapic.h"
#include "x86_machine_smp.h"

int x86_ioapic_active = 0;
static uint32_t _gsi_used;
uint64_t x86_ioapic_phys = 0;
uint32_t x86_ioapic_gsi_base = 0;
/* ISA IRQ -> GSI / polarity+trigger, from MADT interrupt source overrides.
 * Default is the identity mapping; PC firmware remaps IRQ0 to GSI2. */
uint8_t x86_isa_gsi[16] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15};
uint16_t x86_isa_flags[16];
static uint32_t _max_rte;

#define IOAPIC_REG_SEL   0x00
#define IOAPIC_REG_WIN   0x10
#define IOAPIC_REG_VER   0x01
#define IOAPIC_RTE_BASE  0x10

static void ioapic_write(uint8_t reg, uint32_t val) {
    *(volatile uint32_t *)(uintptr_t)(X86_IOAPIC_VA + IOAPIC_REG_SEL) = reg;
    *(volatile uint32_t *)(uintptr_t)(X86_IOAPIC_VA + IOAPIC_REG_WIN) = val;
}

static uint32_t ioapic_read(uint8_t reg) {
    *(volatile uint32_t *)(uintptr_t)(X86_IOAPIC_VA + IOAPIC_REG_SEL) = reg;
    return *(volatile uint32_t *)(uintptr_t)(X86_IOAPIC_VA + IOAPIC_REG_WIN);
}

int x86_ioapic_init(void) {
    uint32_t ver;
    uint32_t i;

    if (x86_ioapic_phys == 0) {
        return -1;
    }
    ver = ioapic_read(IOAPIC_REG_VER);
    _max_rte = (ver >> 16) & 0xFF;
    if (_max_rte == 0 || _max_rte > 120) {
        return -1;
    }
    for (i = 0; i <= _max_rte; i++) {
        uint32_t lo = ioapic_read(IOAPIC_RTE_BASE + 2 * i);
        ioapic_write(IOAPIC_RTE_BASE + 2 * i, lo | (1u << 16));
        ioapic_write(IOAPIC_RTE_BASE + 2 * i + 1, 0);
    }
    x86_ioapic_active = 1;
    return 0;
}

void x86_ioapic_route_isa(uint32_t irq, uint8_t vector, uint8_t dest_apic) {
    uint32_t idx;
    uint32_t lo;
    uint16_t fl;

    if (!x86_ioapic_active || irq >= 16) {
        return;
    }
    idx = x86_isa_gsi[irq] - x86_ioapic_gsi_base;
    if (idx > _max_rte) {
        return;
    }
    /* Firmware remaps IRQ0 onto GSI2, which the identity map also assigns to
     * the (unused, PIC-only) cascade IRQ2.  First claim wins so the timer
     * keeps its vector instead of being overwritten by the cascade route. */
    if (_gsi_used & (1u << idx)) {
        return;
    }
    _gsi_used |= (1u << idx);
    fl = x86_isa_flags[irq];
    /* MADT flags: bits0-1 polarity (3=active low), bits2-3 trigger (3=level) */
    lo = vector;
    if ((fl & 0x3) == 0x3) {
        lo |= (1u << 13);
    }
    if ((fl & 0xC) == 0xC) {
        lo |= (1u << 15);
    }
    lo |= (1u << 16);            /* stay masked until irq_enable_arch */
    ioapic_write(IOAPIC_RTE_BASE + 2 * idx + 1, (uint32_t)dest_apic << 24);
    ioapic_write(IOAPIC_RTE_BASE + 2 * idx, lo);
}

void x86_ioapic_mask_isa(uint32_t irq, int mask) {
    uint32_t idx;
    uint32_t lo;

    if (!x86_ioapic_active || irq >= 16) {
        return;
    }
    idx = x86_isa_gsi[irq] - x86_ioapic_gsi_base;
    if (idx > _max_rte) {
        return;
    }
    lo = ioapic_read(IOAPIC_RTE_BASE + 2 * idx);
    if (mask) {
        lo |= (1u << 16);
    } else {
        lo &= ~(1u << 16);
    }
    ioapic_write(IOAPIC_RTE_BASE + 2 * idx, lo);
}