#include <csr.h>
#include <kernel/core.h>
#include <kernel/hw_info.h>
#include <kernel/smp/ipi.h>
#include <kernel/system.h>
#include <kprintf.h>
#include <mm/kalloc.h>
#include <mm/mmu.h>
#include <sbi.h>

#include "aia.h"
#include "k3_hart.h"

extern void _secondary_entry(void);

extern uint8_t k3_secondary_stacks[K3_HART_MAX][K3_HART_STACK_SIZE];
extern uint8_t k3_irq_stacks[K3_HART_MAX][K3_HART_STACK_SIZE];

volatile uint32_t k3_core_ready_flags[8];
volatile uint32_t k3_ipi_counts[8];

uint32_t __core_id(void) {
    unsigned long sp;
    __asm__ volatile("mv %0, sp" : "=r"(sp));
    for(uint32_t i = 1; i < K3_HART_MAX; i++) {
        unsigned long base = (unsigned long)k3_secondary_stacks[i];
        if(sp >= base && sp < base + K3_HART_STACK_SIZE)
            return i;
        base = (unsigned long)k3_irq_stacks[i];
        if(sp >= base && sp < base + K3_HART_STACK_SIZE)
            return i;
    }
    return 0;
}

uint32_t core_hartid(uint32_t core) {
    return core;
}

uint32_t get_cpu_cores(void) {
    return _sys_info.cores;
}

void arch_proc_idle_init(proc_t* proc) {
    static const uint32_t idle_code[] = {0x0000006fU};
    ewokos_addr_t idle_va = SHM_BASE - PAGE_SIZE;
    char* page = kalloc_page();
    if(page == NULL)
        return;
    memcpy(page, idle_code, sizeof(idle_code));
    __asm__ volatile("fence.i" ::: "memory");
    if(map_page_ref(proc->space->vm, idle_va, V2P(page), AP_RW_R,
                    PTE_ATTR_WRBACK) != 0) {
        kfree_page(page);
        return;
    }
    proc->ctx.pc = idle_va;
    proc->ctx.lr = idle_va;
    flush_tlb();
}

void cpu_core_ready(uint32_t core_id) {
    k3_aia_core_init(core_id);
    csr_set(CSR_SIE, SIE_SSIE);
    k3_core_ready_flags[core_id] = 1;
    ipi_send(0);
}

void start_core(uint32_t core_id) {
    long err = sbi_hart_start(core_id, (unsigned long)&_secondary_entry, core_id);
    if(err != 0)
        printf("[K3] start core %u failed: %ld\n", core_id, err);
    else if(core_id > 1)
        ipi_send(core_id - 1);
}

void arch_smp_report(void) {
    for(uint32_t core = 1; core < 8; core++) {
        if(k3_core_ready_flags[core] != 0)
            printf("[K3] secondary core %u ready\n", core);
    }
    for(uint32_t core = 1; core < 8; core++) {
        if(k3_ipi_counts[core] != 0)
            printf("[K3] IPI core %u received\n", core);
    }
}
