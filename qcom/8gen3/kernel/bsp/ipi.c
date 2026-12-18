#include <kernel/smp/ipi.h>
#include <kernel/hw_info.h>
#include <kernel/core.h>
#include "hw_arch.h"
#include "cpu_sleep.h"

/* GICv3 SGIs for cross-core scheduling kicks. */

/* Sized by the CPU_MAX_CORES ceiling, not the physical QCOM8GEN3_CORES,
 * so the array covers every core the scheduler can bind. */
static uint8_t _ipi_seen[CPU_MAX_CORES];

void ipi_enable(uint32_t core_id) {
    gic_v3_irq_enable((int)core_id, QCOM8GEN3_GIC_IPI_IRQ);
}

void ipi_send(uint32_t core_id) {
    gic_v3_send_sgi((int)core_id, QCOM8GEN3_GIC_IPI_IRQ);
}

void ipi_clear(uint32_t core_id) {
    qcom8gen3_cpu_sleep_note_ipi(core_id);
    if (core_id < CPU_MAX_CORES && !_ipi_seen[core_id]) {
        _ipi_seen[core_id] = 1;
    }
}
