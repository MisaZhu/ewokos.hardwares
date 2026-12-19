#include <kernel/smp/ipi.h>
#include <kernel/core.h>
#include <kernel/system.h>
#include "x86_machine_smp.h"

void ipi_enable(uint32_t core_id) {
    (void)core_id;
}

void x86_lapic_init(void) {
    x86_lapic_mode_fixup();                  /* x2APIC 交接降级 (真机固件) */
    uint64_t apic_base = x86_rdmsr(IA32_APIC_BASE_MSR);

    if ((apic_base & IA32_APIC_BASE_ENABLE) == 0) {
        x86_wrmsr(IA32_APIC_BASE_MSR, apic_base | IA32_APIC_BASE_ENABLE);
    }
    x86_lapic_write(LAPIC_SVR_REG, LAPIC_SVR_ENABLE | X86_VECTOR_SPURIOUS);
    x86_lapic_write(LAPIC_EOI_REG, 0);
}

void x86_start_ap(uint32_t apic_id) {
    uint32_t vector = X86_AP_TRAMPOLINE_PADDR >> 12;

    x86_lapic_send_ipi_raw(apic_id, LAPIC_ICR_INIT | LAPIC_ICR_LEVEL |
            LAPIC_ICR_ASSERT | LAPIC_ICR_TRIGGER);
    _delay(10000000);
    x86_lapic_send_ipi_raw(apic_id, LAPIC_ICR_INIT | LAPIC_ICR_LEVEL);
    _delay(1000000);

    x86_lapic_send_ipi_raw(apic_id, LAPIC_ICR_STARTUP | vector);
    _delay(1000000);
    x86_lapic_send_ipi_raw(apic_id, LAPIC_ICR_STARTUP | vector);
    _delay(1000000);
}

void ipi_send(uint32_t core_id) {
    uint32_t apic_id;

    if (core_id == get_core_id()) {
        return;
    }
    apic_id = x86_core_id_to_apic_id(core_id);
    x86_lapic_send_ipi_raw(apic_id, X86_VECTOR_IPI);
}

void ipi_clear(uint32_t core_id) {
    (void)core_id;
}

/* ---- cross-core TLB invalidation (G12) ----
 * A CR3 reload / INVLPG only affects the executing core.  Without this, a
 * page that is downgraded to read-only, un-shared by COW, or freed and
 * reallocated stays writable in another core's TLB, and that core's stores
 * land in whatever now owns the page - which showed up as a corrupted
 * _task_table entry and as #UD inside a user text page once enough cores
 * were running to hit the window.
 *
 * Fire-and-forget, deliberately: EwokOS runs syscalls and fault handling
 * with IRQs masked (svc.c / irq.c __irq_disable), so a busy core cannot ack
 * an IPI until it leaves that section.  Waiting for it stalled every
 * page-table change (fontd -> sdfsd IPC timeouts) and could deadlock two
 * initiators.  Instead the IPI flushes idle cores immediately, and a busy
 * core reloads CR3 at its next context switch, which bounds the window.
 * The ack handler takes no lock and publishes nothing. */
static void x86_tlb_reload_local(void) {
    /* Must flush global entries too: kernel direct-map PTEs are global, so a
     * bare CR3 reload here would leave a stale global alias on this core. */
    extern void __flush_tlb(void);
    __flush_tlb();
}

/* x86_lapic_send_ipi_raw() silently drops the IPI when the ICR stays busy.
 * Retry the delivery-status wait so a transient busy ICR does not lose the
 * invalidation; a send that still fails is covered by the target's next
 * context-switch CR3 reload. */
static void x86_tlb_ipi_send(uint32_t apic_id) {
    uint32_t tries;
    for (tries = 0; tries < 16; tries++) {
        if (x86_lapic_wait_icr() == 0) {
            x86_lapic_write(LAPIC_ICR_HIGH_REG, apic_id << 24);
            x86_lapic_write(LAPIC_ICR_LOW_REG, X86_VECTOR_TLB);
            return;
        }
    }
}

static volatile uint32_t _tlb_ack[CPU_MAX_CORES];

void x86_tlb_shootdown_ack(void) {
    x86_tlb_reload_local();
    _tlb_ack[get_core_id()]++;
    x86_lapic_write(LAPIC_EOI_REG, 0);
}

void x86_tlb_shootdown(void) {
    uint32_t cores = get_cpu_cores();
    uint32_t self = get_core_id();
    uint32_t i;

#ifndef STRIX_TLB_SHOOTDOWN
#define STRIX_TLB_SHOOTDOWN 1
#endif
    if (!STRIX_TLB_SHOOTDOWN || cores <= 1 || cores > CPU_MAX_CORES) {
        return;
    }

    /* Fire-and-forget: prompt active cores to flush global entries. No
     * synchronous wait here - waiting under IRQ-off spinlocks during bring-up
     * can stall the boot core.
     *
     * Reuse safety is NOT covered anywhere yet: kfree_page() links a freed
     * page straight back onto _free_list_page, so a core that still holds a
     * stale writable alias can corrupt whatever owns the page next (that is
     * the 16-core page-table corruption). The only mitigation today is the
     * core cap in system/etc/basic/kernel/kernel.conf; the deferred-reuse
     * (quarantine) fix is still open, so do not read this as "safe". */
    for (i = 0; i < cores; i++) {
        if (i == self || !_cpu_cores[i].actived) {
            continue;
        }
        x86_tlb_ipi_send(x86_core_id_to_apic_id(i));
    }
}
