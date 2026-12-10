#include <kernel/irq.h>
#include <kernel/hw_info.h>
#include <mm/mmu.h>
#include <csr.h>
#include <arch_context.h>

#include "aia.h"
#include "fdt.h"

extern void k3_uart_irq_enable(void);
extern void k3_uart_irq_disable(void);
extern void k3_uart_irq(void);

void irq_init_arch(void) {
    if(k3_aia_init() != 0) {
        printf("[K3] AIA init failed\n");
        return;
    }
    k3_aia_enable(K3_AIA_UART0_IRQ, (uint32_t)k3_boot_hartid);
    k3_uart_irq_enable();
}

void irq_enable_arch(uint32_t irq) {
    if(irq == IRQ_TIMER0)
        csr_set(sie, SIE_STIE);
    else if(irq == IRQ_IPI || irq == IRQ_SOFT)
        csr_set(sie, SIE_SSIE);
    else if(irq < K3_AIA_MAX_SOURCE)
        k3_aia_enable(irq, (uint32_t)k3_boot_hartid);
}

void irq_disable_arch(uint32_t irq) {
    if(irq == IRQ_TIMER0)
        csr_clear(sie, SIE_STIE);
    else if(irq == IRQ_IPI || irq == IRQ_SOFT)
        csr_clear(sie, SIE_SSIE);
    else if(irq < K3_AIA_MAX_SOURCE) {
        k3_aia_disable(irq);
        if(irq == K3_AIA_UART0_IRQ)
            k3_uart_irq_disable();
    }
}

void irq_enable_core_arch(uint32_t core, uint32_t irq) {
    (void)core;
    irq_enable_arch(irq);
}

inline uint32_t irq_get_arch(void) {
    uint32_t irq = k3_aia_claim();
    if(irq == K3_AIA_UART0_IRQ)
        k3_uart_irq();
    return irq;
}

inline uint32_t irq_get_unified_arch(uint32_t irqno) {
    return irqno;
}

inline void irq_eoi_arch(uint32_t irq_raw) {
    (void)irq_raw;
}
