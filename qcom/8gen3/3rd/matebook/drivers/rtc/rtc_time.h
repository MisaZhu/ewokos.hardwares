/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RTC_TIME_H
#define RTC_TIME_H

#include <stdint.h>

/* "YYYY-MM-DD HH:MM:SS" + NUL. */
#define RTC_TIME_TEXT_MAX 20U

/* Parse "YYYY-MM-DD" [HH:MM[:SS]] into *seconds as if UTC (the caller
 * applies the zone); 1 on success, 0 and *seconds untouched if malformed. */
int rtc_time_parse_wall(const char *date, const char *clock, uint64_t *seconds);

/* Parse a plain non-negative decimal count of seconds. */
int rtc_time_parse_seconds(const char *text, uint64_t *seconds);

/* Format seconds since the epoch as UTC "YYYY-MM-DD HH:MM:SS". */
void rtc_time_format(uint64_t seconds, char *buf, uint32_t size);

/* Fits the 32-bit second count of the /dev/time reply (libc
 * proto_read_int). */
int rtc_time_publishable(uint64_t seconds);

#endif
