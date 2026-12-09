/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_RTC_H
#define GAOKUN_RTC_H

#include <stddef.h>
#include <stdint.h>

/* gaokun_rtc_set_time() results. */
#define GAOKUN_RTC_SET_REFUSED 0
#define GAOKUN_RTC_SET_OK 1
/* Clock moved; the offset is not persisted yet, the poller retries. */
#define GAOKUN_RTC_SET_CLOCK 2

#define GAOKUN_RTC_PPID 0x061U
#define GAOKUN_RTC_SDAM_PPID 0x085U
#define GAOKUN_RTC_READ 0x48U
#define GAOKUN_RTC_CTRL 0x46U
#define GAOKUN_RTC_CTRL_ENABLE 0x80U
#define GAOKUN_RTC_OFFSET 0xbcU

/* Host services, called from the daemon's single thread only. */
typedef struct gaokun_rtc_ops {
    void *ctx;
    int (*map)(void *ctx, uintptr_t va, uint64_t pa, uint32_t size);
    int (*read32)(void *ctx, uintptr_t address, uint32_t *value);
    void (*write32)(void *ctx, uintptr_t address, uint32_t value);
    void (*delay_us)(void *ctx, unsigned us);
    /* The clock this daemon publishes; 0 while it has never been set. */
    uint64_t (*get_clock_seconds)(void *ctx);
    void (*set_clock_seconds)(void *ctx, uint64_t seconds);
} gaokun_rtc_ops_s;

int gaokun_rtc_hw_open(gaokun_rtc_ops_s *ops);
int gaokun_rtc_init(void);
void gaokun_rtc_poll(void);
int gaokun_rtc_set_time(uint64_t unix_seconds);

/* Bring-up report as NUL-terminated text in buf, one line per call:
 * 0 = arbiter/discovery, 1 = hardware/counters. */
void gaokun_rtc_report(unsigned line, char *buf, unsigned size);
/* Report a bound core to the log (two lines). */
void gaokun_rtc_dump(void);

#endif
