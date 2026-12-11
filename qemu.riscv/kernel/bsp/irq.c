#include <kernel/irq.h>
#include <kernel/hw_info.h>
#include <mm/mmu.h>
#include <csr.h>
#include <arch_context.h>

void irq_init_arch(void) {
#ifdef KERNEL_SMP
       /* Unmask the S-mode software line (SBI IPIs) on the boot hart;
          secondaries do the same in cpu_core_ready(). */
       csr_set(CSR_SIE, SIE_SSIE);
#endif
}

void irq_enable_arch(uint32_t irq) {
       switch(irq){
              case IRQ_TIMER0:
                    csr_set((CSR_SIE), SIE_STIE);
                    break;
              case IRQ_IPI:
                    csr_set((CSR_SIE), SIE_SSIE);
                    break;
              default:
                     break; 
       }
}

void irq_disable_arch(uint32_t irq) {

}

void irq_enable_core_arch(uint32_t core, uint32_t irq) {
       /* Called on the target hart itself (boot core: irq_init; APs:
          _slave_kernel_entry_c), so the local CSR write is per-core. */
       (void)core;
       irq_enable_arch(irq);
}

inline uint32_t irq_get_arch(void) {
    return IRQ_TIMER0;
}

inline uint32_t irq_get_unified_arch(uint32_t irqno) {
    return irqno;
}

inline void irq_eoi_arch(uint32_t irq_raw) {
       (void)irq_raw;
}
