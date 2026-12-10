/*
 * QEMU virt rv64 IPIs via the legacy SBI v0.1 calls: OpenSBI routes them
 * through the MSWI software-interrupt line, which surfaces as the S-mode
 * software trap (scause IRQ_S_SOFT, mapped to IRQ_IPI in arch_irq_raw).
 */
#include <kernel/smp/ipi.h>
#include <kernel/hw_info.h>
#include <mm/mmu.h>
#include <sbi.h>

/* bsp/core.c: logical core -> physical hartid (the boot hart is not
   necessarily hart 0). */
extern uint32_t core_hartid(uint32_t core);

void ipi_send(uint32_t core_id) {
    /* Legacy hart_mask is a *physical* pointer read by M-mode; the kernel
       stack is identity-mapped RAM, so V2P of the on-stack mask is valid. */
    unsigned long mask = 1UL << core_hartid(core_id);
    sbi_send_ipi((const unsigned long*)V2P((ewokos_addr_t)&mask));
}

void ipi_clear(uint32_t core_id) {
    (void)core_id;
    sbi_clear_ipi();
}

void ipi_enable(uint32_t core_id) {
    /* SIE_SSIE is unmasked per hart in irq_init_arch() (boot core) and
       cpu_core_ready() (secondaries); nothing controller-side to enable. */
    (void)core_id;
}