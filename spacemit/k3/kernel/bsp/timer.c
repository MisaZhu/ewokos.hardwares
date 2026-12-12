#include <mm/mmu.h>
#include <kernel/hw_info.h>
#include <kernel/kernel.h>
#include <dev/timer.h>
#include <sbi.h>
#include <csr.h>

#include "fdt.h"

#define K3_TIMEBASE_HZ 24000000U

static uint32_t timebase_hz(void) {
    return k3_platform_timebase_hz ? k3_platform_timebase_hz : K3_TIMEBASE_HZ;
}

void timer_set_interval(uint32_t id, uint32_t times_per_sec) {
    (void)id;
    uint32_t hz = timebase_hz();
    uint64_t delta = times_per_sec ? hz / times_per_sec : hz / 100;
    uint64_t now = csr_read(CSR_TIME);
    static int logged;
    if(!logged) {
        printf("[K3] timer now=%llu hz=%u delta=%llu\n",
               (unsigned long long)now, hz, (unsigned long long)delta);
        logged = 1;
    }
    csr_set(sie, SIE_STIE);
    csr_write(0x14d, now + delta);
}

void timer_clear_interrupt(uint32_t id) {
    (void)id;
    uint32_t freq = _kernel_config.timer_freq ? _kernel_config.timer_freq : 100;
    uint64_t delta = timebase_hz() / freq;
    csr_write(0x14d, csr_read(CSR_TIME) + delta);
}

uint64_t timer_read_sys_usec(void) {
    return (csr_read(CSR_TIME) * 1000000ULL) / timebase_hz();
}

uint32_t timer_fine_cnt(uint64_t *cnt) {
    if(cnt != NULL)
        *cnt = csr_read(CSR_TIME);
    return timebase_hz();
}
