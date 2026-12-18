/* SC8280XP secondary-core PSCI CPU_SUSPEND: C side.
 *
 * See cpu_sleep.h for the contract and the save-area layout.  The suspend
 * SMC is issued with the MMU still on: the firmware owns the power-down
 * transition.  The kernel .text has no identity alias, so disabling the MMU
 * here before the SMC would fault the very next fetch; leaving it on is both
 * safe and the standard PSCI calling model.  On resume the firmware returns
 * with the MMU off at the resume trampoline PA, which rebuilds the
 * translation from the saved context (cpu_sleep_a.S).
 *
 * Concurrency.  The kernel has no atomics, so every per-core field has a
 * single writer: the controlling core (the QCOM8GEN3_NPU_CPU_SLEEP caller, under
 * the kernel lock) owns on/epoch, the core itself owns everything else.
 */
#include <kernel/core.h>
#include <kernel/kernel.h>
#include <kernel/proc.h>
#include <kernel/system.h>
#include <kernel/smp/ipi.h>
#include <dev/timer.h>
#include <mm/mmu.h>
#include <stdint.h>
#include <qcom8gen3_npu.h>

#include "hw_arch.h"
#include "cpu_sleep.h"

#ifdef KERNEL_SMP

extern void timer_disable_local(void);
extern void __flush_tlb_local(void);

typedef struct {
    uint64_t a0;
    uint64_t a1;
    uint64_t a2;
    uint64_t a3;
} arm_smccc_res_t;

extern void arm_smccc_smc(uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3,
        uint64_t a4, uint64_t a5, uint64_t a6, uint64_t a7,
        arm_smccc_res_t* res);

#define PSCI_FEATURES            0x8400000AUL
#define PSCI_SET_SUSPEND_MODE    0x8400000FUL
#define PSCI_CPU_SUSPEND_AARCH64 0xC4000001UL
#define PSCI_FEAT_OSI            (1u << 0)  /* CPU_SUSPEND feature flags */
#define PSCI_SUSPEND_MODE_OSI    1

/* A core that keeps getting PSCI errors stops trying until the next enable
 * request, and idles in WFI like before. */
#define CS_MAX_FAILS    8u
/* Period of the core-0 sweep that pushes idle-loop idlers into the hook.
 * A secondary that returns to idle via schedule() (a blocking syscall, not an
 * IRQ) sits in the idle loop until the next sweep IPI, so this period bounds
 * the warm window.  Since the idle-WFI fix the per-core idle proc waits in
 * clock-gated WFI (SYS_IDLE_WFI), not a full-speed spin, so the sweep's job is
 * to convert that WFI into a deeper PSCI power-down: a SHORTER period raises
 * the parked duty cycle.  20ms is the verified-safe floor: once every core is
 * parked the sweep skips them all and costs nothing.  Do NOT shorten below
 * 20ms - at 5ms/2ms idle cores suspend/resume so often that the GIC
 * redistributor re-init on resume perturbs HID interrupt/report handling and
 * injects phantom pointer frames (idle cursor drift, even with the
 * keyboard/touchpad detached).  Do NOT lengthen it either: a longer period
 * leaves idlers in shallow WFI longer before parking, lowering the parked
 * duty cycle and raising sleep power.  20ms is the optimum, not a compromise. */
#define CS_SWEEP_USEC   20000u

typedef struct {
    /* written by the controlling core */
    volatile uint32_t on;           /* gate: suspend instead of WFI */
    volatile uint32_t epoch;        /* bumped by every enable request */
    /* written by the owning core */
    volatile uint32_t giveup_epoch; /* epoch that hit CS_MAX_FAILS */
    volatile uint32_t parked;       /* inside the suspend call */
    volatile uint32_t fail_streak;
    volatile uint32_t resumed;      /* powered down and came back, ever */
    volatile int32_t last_ret;      /* last PSCI CPU_SUSPEND result (diag) */
    volatile uint32_t n_ipi;        /* IPI IRQs taken on this core (diag) */
    volatile uint32_t n_hook;       /* idle-hook entries on this core (diag) */
    volatile uint32_t n_try;        /* CPU_SUSPEND attempts (diag) */
    volatile uint32_t n_ret0;       /* PSCI returned 0: woke without power-down */
    volatile uint32_t n_resumed;    /* PSCI powered down and resumed */
    volatile uint32_t n_err;        /* PSCI returned a negative error */
} __attribute__((aligned(64))) cs_core_t;

/* Sized by the CPU_MAX_CORES ceiling, not the physical QCOM8GEN3_CORES;
 * the topology loops below still walk only the physical cores. */
static cs_core_t _cs[CPU_MAX_CORES];

/* One cache-line-aligned save block per core (CS_WORDS * 8 bytes). */
static uint64_t _save[CPU_MAX_CORES][CS_WORDS] __attribute__((aligned(64)));

/* Set while any core may suspend; gates the tick sweep. */
static volatile uint32_t _cs_active;

/* One-time firmware/mapping check, run by the first enable request. */
#define CS_PREP_NONE     0u
#define CS_PREP_OK       1u
#define CS_PREP_NO_IDMAP 2u
static uint32_t _prep;

#define RD_SYSREG(name) (__extension__ ({ uint64_t _v; \
    __asm__ volatile("mrs %0, " #name : "=r"(_v)); _v; }))
#define WR_SYSREG(name, v) do { uint64_t _v = (v); \
    __asm__ volatile("msr " #name ", %0" : : "r"(_v)); } while (0)

static int32_t psci_call(uint64_t fn, uint64_t a1) {
    arm_smccc_res_t res;
    arm_smccc_smc(fn, a1, 0, 0, 0, 0, 0, 0, &res);
    return (int32_t)res.a0;
}

/* The host Linux on this board reports "failed to set PC mode: -3" and then
 * runs its cpuidle states in OS-initiated mode, so platform-coordinated
 * CPU_SUSPEND is not a mode this firmware is exercised in.  Select OSI the
 * same way; only the core-level state is ever requested, which needs no
 * cluster bookkeeping from the OS.  A refusal is not fatal. */
static int cs_prepare(void) {
    if (_prep != CS_PREP_NONE)
        return _prep == CS_PREP_OK ? 0 : -1;

    ewokos_addr_t tramp_pa = V2P((ewokos_addr_t)qcom8gen3_cpu_resume_asm);
    if (resolve_phy_address(_kernel_info.kernel_vm, tramp_pa) != tramp_pa) {
        _prep = CS_PREP_NO_IDMAP;
        return -1;
    }

    int32_t feat = psci_call(PSCI_FEATURES, PSCI_CPU_SUSPEND_AARCH64);
    if (feat >= 0 && (feat & PSCI_FEAT_OSI) != 0)
        (void)psci_call(PSCI_SET_SUSPEND_MODE, PSCI_SUSPEND_MODE_OSI);
    _prep = CS_PREP_OK;
    return 0;
}

/* Would the idle hook of this core suspend right now?  Read-only. */
static int cs_core_pending(uint32_t core, uint32_t* epoch_out) {
    cs_core_t* c = &_cs[core];
    uint32_t on = c->on;
    uint32_t epoch = c->epoch;

    if (epoch_out != NULL)
        *epoch_out = epoch;
    return on && c->giveup_epoch != epoch;
}

int qcom8gen3_cpu_sleep_ctl(uint32_t arg) {
    uint32_t self = get_core_id();

    if (arg == 0) {
        _cs_active = 0;
        for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++)
            _cs[c].on = 0;
        /* Pull every parked core back now instead of letting the first wake
         * IPC to each one pay the resume latency.  Cores that are merely in
         * WFI take the SGI and re-idle. */
        for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++) {
            if (c != self && _cpu_cores[c].actived)
                ipi_send(c);
        }
        return 0;
    }

    if (cs_prepare() != 0)
        return -1;

    for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++) {
        _cs[c].epoch++;
        _cs[c].on = 1;
    }
    _cs_active = 1;
    /* The idle hook only runs at the tail of an interrupt: a core already
     * sitting in WFI would otherwise stay there until something else woke
     * it.  Cores busy running a task ignore the kick. */
    for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++) {
        if (c != self && _cpu_cores[c].actived)
            ipi_send(c);
    }
    return 0;
}

uint64_t qcom8gen3_cpu_sleep_stat(uint32_t arg) {
    uint32_t mask = 0;

    /* Per-core last PSCI return code: arg = 0x10 | core.  Sign-extended so a
     * negative PSCI error reads back as a negative int64. */
    if ((arg & 0xfffffff0u) == 0x10u) {
        uint32_t c = arg & 0xfu;
        if (c == 0 || c >= CPU_MAX_CORES)
            return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
        return (uint64_t)(int64_t)_cs[c].last_ret;
    }

    /* Per-core current proc: arg = 0x20 | core.  Returns (pid << 1) | idle,
     * so a probe can see which task keeps a core from parking (idle=1 means
     * the sweep may suspend it; idle=0 means a runnable task pins it awake). */
    if ((arg & 0xfffffff0u) == 0x20u) {
        uint32_t c = arg & 0xfu;
        if (c >= CPU_MAX_CORES)
            return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
        proc_t* p = get_current_core_proc(c);
        if (p == NULL)
            return 0;
        return ((uint64_t)(uint32_t)p->info.pid << 1) |
                (p->is_core_idle_proc ? 1u : 0u);
    }

    /* Per-core path counters: arg = 0x40 | core.  Returns
     * (n_try << 32) | (n_hook << 16) | n_ipi, each 16-bit saturating.
     * Tells apart: IPI never arrives (n_ipi stuck) vs hook never entered
     * (n_hook stuck) vs suspend never attempted (n_try stuck). */
    if ((arg & 0xfffffff0u) == 0x40u) {
        uint32_t c = arg & 0xfu;
        if (c == 0 || c >= CPU_MAX_CORES)
            return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
        cs_core_t* cc = &_cs[c];
        uint32_t ipi = cc->n_ipi > 0xffffu ? 0xffffu : cc->n_ipi;
        uint32_t hook = cc->n_hook > 0xffffu ? 0xffffu : cc->n_hook;
        uint32_t try = cc->n_try > 0xffffu ? 0xffffu : cc->n_try;
        return ((uint64_t)try << 32) | ((uint64_t)hook << 16) | ipi;
    }

    /* Per-core PSCI result mix: arg = 0x50 | core.  Returns
     * (n_err << 32) | (n_resumed << 16) | n_ret0, 16-bit saturating.
     * n_ret0 >> n_resumed means suspend keeps returning immediately
     * (pending wake IRQ) instead of powering the core down. */
    if ((arg & 0xfffffff0u) == 0x50u) {
        uint32_t c = arg & 0xfu;
        if (c == 0 || c >= CPU_MAX_CORES)
            return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
        cs_core_t* cc = &_cs[c];
        uint32_t r0 = cc->n_ret0 > 0xffffu ? 0xffffu : cc->n_ret0;
        uint32_t rs = cc->n_resumed > 0xffffu ? 0xffffu : cc->n_resumed;
        uint32_t er = cc->n_err > 0xffffu ? 0xffffu : cc->n_err;
        return ((uint64_t)er << 32) | ((uint64_t)rs << 16) | r0;
    }

    /* Per-core sweep-control state: arg = 0x30 | core.  bit0=on, bit1=pending
     * (cs_core_pending), bit2=gave-up this epoch, bit3=actived, bit4=parked.
     * Lets a probe see why the sweep skips a core that looks idle. */
    if ((arg & 0xfffffff0u) == 0x30u) {
        uint32_t c = arg & 0xfu;
        if (c == 0 || c >= CPU_MAX_CORES)
            return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
        cs_core_t* cc = &_cs[c];
        uint32_t st = (cc->on ? 1u : 0u) |
                (cs_core_pending(c, NULL) ? 2u : 0u) |
                ((cc->on && cc->giveup_epoch == cc->epoch) ? 4u : 0u) |
                (_cpu_cores[c].actived ? 8u : 0u) |
                (cc->parked ? 16u : 0u);
        return st;
    }

    if (arg != QCOM8GEN3_CPU_SLEEP_STATS_RESUMED &&
            arg != QCOM8GEN3_CPU_SLEEP_STATS_PARKED &&
            arg != QCOM8GEN3_CPU_SLEEP_STATS_GIVEUP)
        return (uint64_t)QCOM8GEN3_NPU_PAS_INVALID;
    for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++) {
        int hit;
        if (arg == QCOM8GEN3_CPU_SLEEP_STATS_PARKED)
            hit = _cs[c].parked;
        else if (arg == QCOM8GEN3_CPU_SLEEP_STATS_GIVEUP)
            hit = _cs[c].on && _cs[c].giveup_epoch == _cs[c].epoch;
        else
            hit = _cs[c].resumed;
        if (hit)
            mask |= 1u << c;
    }
    return mask;
}

/* Diag: count an IPI IRQ taken on this core (called from ipi_clear). */
void qcom8gen3_cpu_sleep_note_ipi(uint32_t core) {
    if (core > 0 && core < CPU_MAX_CORES)
        _cs[core].n_ipi++;
}

void qcom8gen3_cpu_sleep_tick(void) {
    static uint64_t last;

    if (!_cs_active)
        return;
    uint64_t now = timer_read_sys_usec();
    if (now - last < CS_SWEEP_USEC)
        return;
    last = now;
    for (uint32_t c = 1; c < QCOM8GEN3_CORES; c++) {
        if (!cs_core_pending(c, NULL) || _cs[c].parked ||
                !_cpu_cores[c].actived)
            continue;
        proc_t* p = get_current_core_proc(c);
        if (p != NULL && p->is_core_idle_proc)
            ipi_send(c);
    }
}

/* Asm helper (cpu_sleep_a.S): saves x19-x30/d8-d15/SP, flushes the save
 * block, issues CPU_SUSPEND64 with the MMU on.  Returns CS_RESUMED after a
 * power-down/resume cycle, else the PSCI result. */
extern int64_t qcom8gen3_cpu_do_suspend(uint64_t save_va, uint64_t save_pa,
        uint64_t resume_pa, uint64_t core);

static int32_t qcom8gen3_cpu_suspend(uint32_t core) {
    uint64_t* s = _save[core];
    uint64_t daif = RD_SYSREG(daif);
    /* The trampoline must come up on the kernel VM: that is the only VM
     * holding its identity mapping.  Keep the live pair here instead. */
    uint64_t ttbr0 = RD_SYSREG(ttbr0_el1);
    uint64_t ttbr1 = RD_SYSREG(ttbr1_el1);
    uint64_t kvm = (uint64_t)V2P((ewokos_addr_t)_kernel_info.kernel_vm);

    __asm__ volatile("msr daifset, #0xf");
    s[CS_SCTLR]   = RD_SYSREG(sctlr_el1);
    s[CS_TTBR0]   = kvm;
    s[CS_TTBR1]   = kvm;
    s[CS_TCR]     = RD_SYSREG(tcr_el1);
    s[CS_MAIR]    = RD_SYSREG(mair_el1);
    s[CS_VBAR]    = RD_SYSREG(vbar_el1);
    s[CS_CPACR]   = RD_SYSREG(cpacr_el1);
    s[CS_ACTLR]   = RD_SYSREG(actlr_el1);
    s[CS_TPIDR]   = RD_SYSREG(tpidr_el0);
    s[CS_CNTV]    = RD_SYSREG(cntv_ctl_el0);
    s[CS_CTXID]   = RD_SYSREG(contextidr_el1);
    s[CS_CNTKCTL] = RD_SYSREG(cntkctl_el1);
    s[CS_MDSCR]   = RD_SYSREG(mdscr_el1);

    uint64_t save_va = (uint64_t)s;
    uint64_t save_pa = (uint64_t)V2P((ewokos_addr_t)s);
    uint64_t resume_pa = (uint64_t)V2P((ewokos_addr_t)qcom8gen3_cpu_resume_asm);
    int32_t ret = (int32_t)qcom8gen3_cpu_do_suspend(save_va, save_pa, resume_pa, core);

    if (ret == CS_RESUMED) {
        /* Running on the kernel VM (ASID 0).  Go back to the VM this core
         * was idling on, and drop the trampoline's global identity entry so
         * it can never translate a user address of a later task. */
        WR_SYSREG(ttbr1_el1, ttbr1);
        WR_SYSREG(ttbr0_el1, ttbr0);
        __asm__ volatile("isb");
        __flush_tlb_local();
    }
    WR_SYSREG(daif, daif);
    return ret;
}

/* Called from the resume trampoline once the MMU is back on.  Re-run the
 * per-core GIC CPU interface + redistributor init (idempotent, mirrors
 * cpu_core_ready) and keep the local virtual timer stopped: EwokOS drives
 * the system tick on core 0 only.  Nothing here may block or print: the
 * core is still on the kernel VM with every exception masked. */
void qcom8gen3_cpu_resume_core(uint32_t core) {
    timer_disable_local();
    gic_v3_core_init(core);
}

void qcom8gen3_arch_irq_idle(void) {
    uint32_t core = get_core_id();
    uint32_t epoch = 0;

    if (core > 0 && core < CPU_MAX_CORES)
        _cs[core].n_hook++;

    /* Core 0 carries the tick and the polled wake sources: never suspend. */
    if (core == 0 || core >= CPU_MAX_CORES || !cs_core_pending(core, &epoch)) {
        wfi();
        return;
    }

    cs_core_t* c = &_cs[core];
    c->parked = 1;
    c->n_try++;
    int32_t ret = qcom8gen3_cpu_suspend(core);
    c->parked = 0;
    c->last_ret = ret;

    if (ret == CS_RESUMED) {
        c->resumed = 1;
        c->fail_streak = 0;
        c->n_resumed++;
        return;
    }
    if (ret == 0) {
        c->fail_streak = 0;
        c->n_ret0++;
    } else if (++c->fail_streak >= CS_MAX_FAILS) {
        c->fail_streak = 0;
        c->giveup_epoch = epoch;
        c->n_err++;
    } else {
        c->n_err++;
    }
    /* The core never powered down and its registers are intact: idle the
     * old way.  A wake interrupt that is already pending falls through. */
    wfi();
}

#else
void qcom8gen3_arch_irq_idle(void) {
    wfi();
}
#endif /* KERNEL_SMP */
