#ifndef BSP_X86_IOAPIC_H
#define BSP_X86_IOAPIC_H

#include <stdint.h>

/* Spare PD entry 257 of the boot/kernel page tables (see hw_info_arch.c). */
#define X86_IOAPIC_VA     0x803E200000ULL

extern uint64_t x86_ioapic_phys;
extern uint32_t x86_ioapic_gsi_base;
extern uint8_t x86_isa_gsi[16];
extern uint16_t x86_isa_flags[16];
extern int x86_ioapic_active;

/* Returns 0 when an IOAPIC was found in the MADT and initialised (all RTEs
 * masked); -1 when the platform has none and the 8259 path must be used. */
int x86_ioapic_init(void);
void x86_ioapic_route_isa(uint32_t irq, uint8_t vector, uint8_t dest_apic);
void x86_ioapic_mask_isa(uint32_t irq, int mask);

#endif