#include <dev/timer.h>
#include <kernel/irq.h>
#include <kernel/kernel.h>
#include <mm/mmu.h>
#include <stdint.h>
#include "hw_arch.h"

/*
 * ARM generic virtual timer (CNTV) as the EwokOS system tick.
 * Apple AIC routes the arch timer as a per-CPU FIQ source (not an AIC IRQ
 * event), so bsp/irq.c handles it from the FIQ vector via arch_fiq_handler.
 */

static uint32_t _cntv_step;
static uint32_t _cntv_hz;

static inline void write_cntv_tval(uint32_t tval) {
    __asm__ volatile("msr CNTV_TVAL_EL0, %0\n isb" : : "r"(tval) : "memory");
}

#define APPLE_M4_CNTFRQ_FALLBACK 24000000u
static inline uint32_t read_cntfrq(void) {
    uint64_t val;
    __asm__ volatile("mrs %0, CNTFRQ_EL0" : "=r"(val) : : "memory");
    uint32_t hz = (uint32_t)val;
    if (hz < 1000000u || hz > 1000000000u)
        hz = APPLE_M4_CNTFRQ_FALLBACK;
    return hz;
}

static inline void enable_cntv(void) {
    uint64_t val = 1; /* ENABLE, IMASK=0 */
    __asm__ volatile("msr CNTV_CTL_EL0, %0\n isb" :: "r"(val) : "memory");
}

static inline void disable_cntv(void) {
    uint64_t val = 2; /* IMASK */
    __asm__ volatile("msr CNTV_CTL_EL0, %0\n isb" :: "r"(val) : "memory");
}

static inline uint64_t read_cntvct(void) {
    uint64_t val;
    __asm__ volatile("mrs %0, CNTVCT_EL0" : "=r"(val) : : "memory");
    return val;
}

static inline void unmask_fiq(void) {
#ifndef APPLE_M4_QEMU_TEST
    __asm__ volatile("msr daifclr, #1\n isb" ::: "memory");
#endif
}

void timer_disable_local(void) {
    disable_cntv();
    __asm__ volatile("msr daifset, #1" ::: "memory");
}

void timer_enable_el0_cnt_access(void) {
    uint64_t val;
    __asm__ volatile("mrs %0, CNTKCTL_EL1" : "=r"(val) : : "memory");
    val |= 0x3; /* EL0PCTEN | EL0VCTEN */
    __asm__ volatile("msr CNTKCTL_EL1, %0" :: "r"(val) : "memory");
    __asm__ volatile("isb" ::: "memory");
}

void timer_init(void) {
    timer_enable_el0_cnt_access();
    disable_cntv();
    _cntv_hz = read_cntfrq();
}

void timer_clear_interrupt(uint32_t id) {
    (void)id;
    write_cntv_tval(_cntv_step ? _cntv_step : 1000000);
}

void timer_set_interval(uint32_t id, uint32_t times_per_sec) {
    (void)id;
    timer_init();
    if (times_per_sec == 0)
        times_per_sec = 100;
    uint32_t hz = read_cntfrq();
    _cntv_step = hz / times_per_sec;
    if (_cntv_step == 0)
        _cntv_step = 1;
    timer_clear_interrupt(id);
    enable_cntv();
    /* Wider window once scheduling works: user-space display bring-up and
     * observation must fit before the WD1 guard resets the SoC and the next
     * boot enters the default EwokOS path. */
    unmask_fiq();
}

static uint64_t counter_usec(uint64_t counter, uint32_t frequency) {
    if (!frequency) return 0;
    return (counter / frequency) * 1000000u +
            ((counter % frequency) * 1000000u) / frequency;
}

uint64_t timer_read_sys_usec(void) {
    if (_cntv_hz == 0)
        _cntv_hz = read_cntfrq();
    return counter_usec(read_cntvct(), _cntv_hz);
}

uint32_t timer_fine_cnt(uint64_t* cnt) {
    uint64_t frq = read_cntfrq();
    if (frq == 0)
        return 0;
    if (cnt != NULL)
        *cnt = read_cntvct();
    return (uint32_t)frq;
}
