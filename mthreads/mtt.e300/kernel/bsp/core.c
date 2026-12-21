#include <kernel/core.h>
#include <kernel/system.h>
#include <kernel/smp/ipi.h>
#include "hw_arch.h"

#ifndef KERNEL_SMP
/* UP builds keep the common locking call sites; no second core exists yet. */
void mcore_lock(int32_t* v) {
    if (v) *v = 1;
}

void mcore_unlock(int32_t* v) {
    if (v) *v = 0;
}
#else

extern char __entry[];

void cpu_core_ready(uint32_t core_id) {
    /* Do not inherit an armed, expired virtual timer: EwokOS drives each
     * AP's tick from timer_set_interval() in the kernel entry path. */
    timer_disable_local();
    gic_v3_core_init(core_id);
    set_vector_table((ewokos_addr_t)&interrupt_table_start);
    timer_enable_el0_cnt_access();
    ipi_enable(core_id);
    __irq_enable();
}

inline uint32_t get_cpu_cores(void) {
    return MTT_E300_CORES;
}

/* PSCI CPU_ON (SMCCC SMC, arm64 calling convention). */
#define PSCI_CPU_ON_AARCH64 0xC4000003UL

typedef struct {
    uint64_t a0;
    uint64_t a1;
    uint64_t a2;
    uint64_t a3;
} arm_smccc_res_t;

extern void arm_smccc_smc(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
        uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
        arm_smccc_res_t* res);

void start_core(uint32_t core_id) {
    if (core_id >= MTT_E300_CORES)
        return;

    /* M1000 MPIDR: Aff0=0, Aff1=core 0..3, Aff2=cluster 0..1
     * (DT regs 0x000..0x300, 0x10000..0x10300). */
    uint64_t target_mpidr = (uint64_t)((core_id & 3) << 8) |
            ((uint64_t)(core_id >> 2) << 16);
    arm_smccc_res_t res;

    flush_dcache();
    arm_smccc_smc(PSCI_CPU_ON_AARCH64, target_mpidr,
            (uint64_t)__entry, 0, 0, 0, 0, 0, &res);
    if (res.a0 != 0) {
        mtt_e300_dbg_puts("mtt-e300: PSCI CPU_ON core ");
        mtt_e300_dbg_dec(core_id);
        mtt_e300_dbg_puts(" failed: ");
        mtt_e300_dbg_hex(res.a0);
        mtt_e300_dbg_puts("\n");
    }
}

#endif
