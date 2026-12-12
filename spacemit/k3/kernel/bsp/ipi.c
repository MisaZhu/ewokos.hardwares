#include <csr.h>
#include <kernel/core.h>
#include <kernel/smp/ipi.h>
#include <sbi.h>

#include "k3_hart.h"

extern uint32_t __core_id(void);
extern void k3_early_puts(const char *s);

extern volatile uint32_t k3_ipi_counts[K3_HART_MAX];

void ipi_enable(uint32_t core_id) {
    (void)core_id;
    csr_set(CSR_SIE, SIE_SSIE);
    sbi_clear_ipi();
}

void ipi_send(uint32_t core_id) {
    if(core_id == __core_id()) {
        csr_set(CSR_SIP, 1U << IRQ_S_SOFT);
        return;
    }
    unsigned long mask = 1UL << core_id;
    sbi_send_ipi(&mask);
}

void ipi_clear(uint32_t core_id) {
    (void)core_id;
    uint32_t core = __core_id();
    if(core < K3_HART_MAX) {
        if(core == 0 && k3_ipi_counts[core] == 0) {
            k3_ipi_counts[core]++;
            k3_early_puts("[K3] IPI core 0 received\n");
        } else {
            k3_ipi_counts[core]++;
        }
    }
    sbi_clear_ipi();
}
