/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_RTC_HW_H
#define GAOKUN_RTC_HW_H

#include <stdint.h>

/* Wall clock this daemon publishes on /dev/time; 0 while never set. */
uint64_t rtc_clock_seconds(void);

#endif
