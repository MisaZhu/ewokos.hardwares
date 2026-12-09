/* SPDX-License-Identifier: Apache-2.0 */

#include <csr.h>
#include <dev/timer.h>
#include <kernel/irq.h>
#include <kprintf.h>
#include <sbi.h>
#include "bootinfo.h"

static uint64_t timer_interval;

static void set_timer_deadline(uint64_t deadline)
{
    struct sbiret result = sbi_ecall(SBI_EXT_TIME, SBI_EXT_TIME_SET_TIMER,
                                    deadline, 0, 0, 0, 0, 0);
    if (result.error == SBI_ERR_NOT_SUPPORTED)
        sbi_set_timer(deadline);
    else if (result.error != SBI_SUCCESS)
        a210_boot_fail("ewokos a210: SBI timer failed\r\n");
}

void irq_init_arch(void)
{
    /* A210 serial input is polled. Arm only the supervisor timer. */
    const struct a210_vipcore *vipcore = &a210_boot.vipcore;
    if (vipcore->size != 0) {
        printf("a210: VIPLite DT resources base=0x%llx size=0x%llx irq=%u\n",
               (unsigned long long)vipcore->base, (unsigned long long)vipcore->size,
               vipcore->irq);
    }
}

void irq_enable_arch(uint32_t irq)
{
    if (irq == IRQ_TIMER0)
        csr_set(CSR_SIE, SIE_STIE);
}

void irq_enable_core_arch(uint32_t core, uint32_t irq)
{
    if (core == 0)
        irq_enable_arch(irq);
}

void irq_disable_arch(uint32_t irq)
{
    if (irq == IRQ_TIMER0)
        csr_clear(CSR_SIE, SIE_STIE);
}

uint32_t irq_get_arch(void)
{
    return IRQ_TIMER0;
}

uint32_t irq_get_unified_arch(uint32_t irq)
{
    return irq;
}

void irq_eoi_arch(uint32_t irq)
{
    (void)irq;
}

void timer_set_interval(uint32_t id, uint32_t times_per_sec)
{
    (void)id;
    if (times_per_sec == 0) {
        irq_disable_arch(IRQ_TIMER0);
        set_timer_deadline(UINT64_MAX);
        return;
    }
    const uint64_t frequency = a210_boot.timebase_frequency;
    timer_interval = (frequency + times_per_sec - 1) / times_per_sec;
    timer_clear_interrupt(id);
    irq_enable_arch(IRQ_TIMER0);
}

void timer_clear_interrupt(uint32_t id)
{
    (void)id;
    set_timer_deadline(csr_read(CSR_TIME) + timer_interval);
}

uint64_t timer_read_sys_usec(void)
{
    const uint64_t frequency = a210_boot.timebase_frequency;
    const uint64_t counter = csr_read(CSR_TIME);
    return (counter / frequency) * 1000000ULL +
           (counter % frequency) * 1000000ULL / frequency;
}

uint32_t timer_fine_cnt(uint64_t *counter)
{
    *counter = csr_read(CSR_TIME);
    return a210_boot.timebase_frequency;
}
