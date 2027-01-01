#ifndef APPLE_M4_HW_ARCH_H
#define APPLE_M4_HW_ARCH_H

#include <stdint.h>
#include <mm/mmu.h>
#include "apple_m4_platform.h"

/*
 * Apple M4 (T8132) hardware map, shared by the Mac mini (Mac16,10 / J773g)
 * and the MacBook Pro (Mac16,1 / J604AP).
 *
 * Boot chain: m1n1 -> U-Boot EFI -> \EFI\BOOT\BOOTAA64.EFI ->
 * \EFI\EWOKOS\KERNEL.BIN copied to APPLE_M4_KERNEL_PHYS.
 */

/* Virtual offset of the early identity window's high-half alias. */
#define APPLE_M4_EARLY_WIN_VOFF   (APPLE_M4_EARLY_WIN_BASE - APPLE_M4_RAM_BASE)

/* Dedicated windows inside the 128MB MMIO slot (MMIO_BASE + offset). */
#define APPLE_M4_AIC_OFF          (APPLE_M4_MMIO_PHY == APPLE_M4_AIC_PHYS ? 0 : 0)
#define APPLE_M4_MMIO_END_OFF     ((uint64_t)APPLE_M4_MMIO_SIZE)

/* Physical core count reported when SMP is enabled. M4: 4 P + 6 E. */
#define APPLE_M4_CORES            10

/*
 * Logical core numbering matches Linux: CPU0 = P0 (boot core, MPIDR 0x10100),
 * CPU1..6 = E0..E5 (MPIDR 0..5), CPU7..9 = P1..P3 (MPIDR 0x10101..3).
 * MPIDR Aff2/Aff1 are both 1 on the P cluster, 0 on the E cluster.
 */
#define APPLE_M4_PERF_CORE_MASK   ((1u << 0) | (1u << 7) | (1u << 8) | (1u << 9))

static inline uint32_t apple_m4_mpidr_to_core(uint64_t mpidr) {
    uint32_t aff0 = (uint32_t)(mpidr & 0xffu);
    uint32_t aff1 = (uint32_t)((mpidr >> 8) & 0xffu);
    uint32_t aff2 = (uint32_t)((mpidr >> 16) & 0xffu);
    if (aff1 == 0u && aff2 == 0u && aff0 <= 5u)
        return aff0 + 1u;
    if (aff1 == 1u && aff2 == 1u && aff0 <= 3u)
        return aff0 == 0u ? 0u : aff0 + 6u;
    return 0xffffffffu;
}

static inline uint64_t apple_m4_core_to_mpidr(uint32_t core_id) {
    if (core_id == 0u)
        return 0x10100ULL;
    if (core_id <= 6u)
        return (uint64_t)(core_id - 1u);
    if (core_id <= 9u)
        return 0x10100ULL + (uint64_t)(core_id - 6u);
    return ~0ULL;
}

extern uint64_t apple_m4_cpu_release_addr(uint32_t core_id);
extern volatile apple_m4_scratch_t* apple_m4_scratch(void);

/* Apple fast IPI sysregs (arch timer + IPI arrive as FIQ on M4). */
static inline uint64_t apple_m4_ipi_sr_read(void) {
    uint64_t v;
    __asm__ volatile("mrs %0, S3_5_C15_C1_1" : "=r"(v) :: "memory");
    return v;
}
static inline void apple_m4_ipi_sr_clear(void) {
    uint64_t v = 1;
    __asm__ volatile("msr S3_5_C15_C1_1, %0\n isb" :: "r"(v) : "memory");
}
static inline void apple_m4_ipi_rr_global(uint64_t v) {
    __asm__ volatile("msr S3_5_C15_C0_1, %0\n isb" :: "r"(v) : "memory");
}

/* ---- AICv3 (bsp/aic.c) ------------------------------------------------ */
extern int apple_m4_aic_init(void);
extern uint32_t apple_m4_aic_get_event(void);
extern void apple_m4_aic_irq_mask(uint32_t hwirq);
extern void apple_m4_aic_irq_unmask(uint32_t hwirq);
extern void apple_m4_aic_irq_enable(uint32_t hwirq, int enable);

/* Raw IRQ values returned by irq_get_arch() */
#define APPLE_M4_IRQ_TIMER_RAW   0xFFFF0001u
#define APPLE_M4_IRQ_IPI_RAW     0xFFFF0002u
#define APPLE_M4_IRQ_FAULT_RAW   0xFFFF0003u

/* AIC event bitfields (Linux irq-apple-aic reference). */
#define APPLE_M4_AIC_EVENT_TYPE_SHIFT 16
#define APPLE_M4_AIC_EVENT_NUM_MASK   0xFFFFu
#define APPLE_M4_AIC_EVENT_IRQ        1u
#define APPLE_M4_AIC_EVENT_IPI        4u

/* ---- Timer (bsp/timer.c) ---------------------------------------------- */
extern void timer_enable_el0_cnt_access(void);
extern void timer_disable_local(void);
extern void timer_clear_interrupt(uint32_t id);

/* ---- early/board debug (bsp/uart.c) ----------------------------------- */
extern void apple_m4_console_init(void);

/* ---- FIQ wiring (bsp/irq.c) ------------------------------------------- */
extern void apple_m4_fiq_dispatch_ctx(void* ctx);
extern void apple_m4_add_identity_tables(page_dir_entry_t* vm);

#endif
