/* SPDX-License-Identifier: GPL-2.0-only */
#include <stddef.h>
#include <stdint.h>
#include <unistd.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>

#include "gaokun_rtc.h"
#include "gaokun_rtc_hw.h"

/* Cap for one spin: a counter that stops must not hang the caller. */
#define RTC_SPIN_MAX_ITERS 100000U

static uint64_t clock_sec;  /* wall-clock second that matched clock_usec */
static uint64_t clock_usec; /* kernel uptime (us) at that instant */
static uint8_t clock_set;

static uint64_t uptime_usec(void)
{
    uint64_t usec = 0U;

    (void)kernel_tic(NULL, &usec);
    return usec;
}

uint64_t rtc_clock_seconds(void)
{
    if (clock_set == 0U) {
        return 0U;
    }
    return clock_sec + (uptime_usec() - clock_usec) / 1000000ULL;
}

static void publish_clock(uint64_t seconds)
{
    clock_usec = uptime_usec();
    clock_sec = seconds;
    clock_set = 1U;
}

static int hw_map(void *ctx, uintptr_t va, uint64_t pa, uint32_t size)
{
    (void)ctx;
    return syscall3(SYS_MEM_MAP, (ewokos_addr_t)va, (ewokos_addr_t)pa,
                    (ewokos_addr_t)size) == (ewokos_addr_t)va ? 0 : -1;
}

static int hw_read32(void *ctx, uintptr_t address, uint32_t *value)
{
    (void)ctx;
    __asm__ volatile("dmb sy" ::: "memory");
    *value = *(volatile uint32_t *)address;
    __asm__ volatile("dmb sy" ::: "memory");
    return 0;
}

static void hw_write32(void *ctx, uintptr_t address, uint32_t value)
{
    (void)ctx;
    __asm__ volatile("dmb sy" ::: "memory");
    *(volatile uint32_t *)address = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void hw_delay_us(void *ctx, unsigned us)
{
    uint64_t start = 0U;

    (void)ctx;
    if (us > 200U) {
        usleep((useconds_t)us);
        return;
    }
    /* Sub-tick waits spin on the free-running counter: a scheduler sleep
     * would stretch 10 us to a whole tick. Without a counter, or past the
     * cap, sleep - late rather than short. */
    if (kernel_tic_fine_cnt(&start) != 0 ||
        kernel_tic_spin_until(start, (uint64_t)us * 1000ULL,
                              RTC_SPIN_MAX_ITERS) != 0) {
        usleep((useconds_t)us);
    }
}

static uint64_t hw_clock_seconds(void *ctx)
{
    (void)ctx;
    return rtc_clock_seconds();
}

static void hw_set_clock_seconds(void *ctx, uint64_t seconds)
{
    (void)ctx;
    publish_clock(seconds);
}

int gaokun_rtc_hw_open(gaokun_rtc_ops_s *ops)
{
    if (ops == NULL) {
        return -1;
    }
    ops->ctx = NULL;
    ops->map = hw_map;
    ops->read32 = hw_read32;
    ops->write32 = hw_write32;
    ops->delay_us = hw_delay_us;
    ops->get_clock_seconds = hw_clock_seconds;
    ops->set_clock_seconds = hw_set_clock_seconds;
    return 0;
}
