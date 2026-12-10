/*
 * QEMU virt rv64 SMP bring-up over SBI HSM.
 *
 * OpenSBI parks every hart except the boot hart in HSM STOPPED state;
 * start_core() releases one through sbi_hart_start() at _secondary_entry
 * (bsp/core_entry.S), which sets up the per-hart CSRs/stacks and calls the
 * common _slave_kernel_entry_c().
 *
 * Core identity: the trap entry (interrupt.S) swaps sp with sscratch, so all
 * kernel C after trap entry runs on the per-hart IRQ stack; early boot and
 * AP bring-up run on the boot stacks. tp is saved/restored as a generic
 * register across traps and is not reliable, so __core_id() derives the
 * logical core from the stack window the caller's sp lives in. Core 0 keeps
 * the linker-script stacks (_irq_stack / _svc_stack / _svc_start_stack).
 */
#include <kernel/core.h>
#include <kernel/kernel.h>
#include <kernel/hw_info.h>
#include <kernel/system.h>
#include <mm/mmu.h>
#include <csr.h>
#include <sbi.h>
#include <stdint.h>

#define CORE_STACK_SIZE 0x4000

/* Global (not static): core_entry.S loads their bases with `la`. They live
   in the image BSS, which set_kernel_vm() maps write-back up to
   KERNEL_IMAGE_END, so no extra mapping is needed. */
char _core_irq_stacks[MAX_CORE_NUM][CORE_STACK_SIZE] __attribute__((aligned(16)));
char _core_boot_stacks[MAX_CORE_NUM][CORE_STACK_SIZE] __attribute__((aligned(16)));

/* satp value (Sv39 | ASID 0xFFFF | kernel root ppn) prepared by start_core()
   and loaded by _secondary_entry before it calls into C. */
unsigned long _smp_satp_val;

/* Physical id of the boot hart, found by the HSM probe in __cpu_cores().
   OpenSBI does not guarantee hart 0 boots (it picked hart 2 on a 4-hart
   virt), so logical core 0 binds to whatever hart booted and the rest map
   in order onto the remaining harts. */
unsigned long _boot_hartid;

extern void _secondary_entry(void);

/* Logical core -> physical hartid, for HSM start and IPI masks. */
uint32_t core_hartid(uint32_t core) {
    if(core == 0)
        return (uint32_t)_boot_hartid;
    uint32_t n = get_cpu_cores();
    uint32_t idx = 0;
    for(uint32_t h = 0; h < n; h++) {
        if(h == (uint32_t)_boot_hartid)
            continue;
        idx++;
        if(idx == core)
            return h;
    }
    return (uint32_t)_boot_hartid;
}

uint32_t __core_id(void) {
    unsigned long sp;
    __asm__ volatile("mv %0, sp" : "=r"(sp));
    for(uint32_t i = 1; i < MAX_CORE_NUM; i++) {
        unsigned long base = (unsigned long)_core_irq_stacks[i];
        if(sp >= base && sp < base + CORE_STACK_SIZE)
            return i;
        base = (unsigned long)_core_boot_stacks[i];
        if(sp >= base && sp < base + CORE_STACK_SIZE)
            return i;
    }
    return 0;
}

uint32_t __cpu_cores(void) {
    static uint32_t cores = 0;
    if(cores != 0)
        return cores;
    /* virt hart ids are contiguous 0..N-1; the first invalid hartid ends
       the probe. Cached: sys_info_init_arch() and kernel_config both ask. */
    uint32_t n = 0;
    for(uint32_t i = 0; i < MAX_CORE_NUM; i++) {
        long status;
        if(sbi_hart_status(i, &status) != 0)
            break;
        /* QEMU's default -bios is fw_jump, which does NOT hand the boot
           hartid in a0; the one hart already STARTED at probe time is the
           boot hart (all others sit in HSM STOPPED). */
        if(status == SBI_HSM_HART_STATUS_STARTED)
            _boot_hartid = i;
        n++;
    }
    cores = (n == 0) ? 1 : n;
    return cores;
}

uint32_t get_cpu_cores(void) {
    return __cpu_cores();
}

void start_core(uint32_t core) {
    _smp_satp_val = 0x8FFFF00000000000UL |
            (V2P((ewokos_addr_t)_kernel_info.kernel_vm) >> 12);
    flush_dcache();
    /* HSM start_addr is physical; the kernel image is identity-mapped
       (KERNEL_BASE == phy_offset), so V2P keeps the link address. The
       logical core id rides in the opaque parameter (a1 at entry). */
    sbi_hart_start(core_hartid(core), V2P((ewokos_addr_t)_secondary_entry), core);
}

void cpu_core_ready(uint32_t core) {
    (void)core;
    /* Runs on the target hart itself, out of _slave_kernel_entry_c, after
       the trampoline set sscratch and the full kernel VM is active. */
    csr_write(CSR_STVEC, (unsigned long)&interrupt_table_start);
    csr_set(CSR_SSTATUS, SR_SUM);
    csr_clear(CSR_SSTATUS, SR_FS);
    /* Drop any IPI latched while this hart was stopped before unmasking. */
    sbi_clear_ipi();
    csr_set(CSR_SIE, SIE_SSIE);
    /* A freshly HSM-started hart can carry a pending STIP (stimecmp left
       expired): sip.STIP is read-only, so disarm it through SBI. Otherwise
       the first SIE=1 below traps instantly, before _slave_kernel_entry_c
       has set actived / attached the idle task, and schedule() abandons the
       bring-up frame (current proc is still NULL on this core). */
    sbi_set_timer(-1UL);
    /* Safe to take interrupts now: the timer is disarmed and the boot core
       queues nothing to this core during the start loop, so no IPI either.
       The real tick is armed by timer_set_interval() a few instructions
       later, 4ms ahead - long after actived and the idle attach. */
    csr_set(CSR_SSTATUS, SR_SIE);
}