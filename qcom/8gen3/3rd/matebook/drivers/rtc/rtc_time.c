/* SPDX-License-Identifier: GPL-2.0-only */
#include <stdio.h>

#include "rtc_time.h"

/* 9999-12-31 23:59:59 UTC: the latest date rtc_time_format() prints. */
#define RTC_TIME_MAX_TEXT_SEC 253402300799ULL

/* Days since 1970-01-01 and its inverse: Hinnant's civil-calendar
 * algorithms (public domain). */
static int64_t days_from_civil(int64_t year, unsigned month, unsigned day)
{
    unsigned mp = month > 2U ? month - 3U : month + 9U; /* March = 0 */
    int64_t era;
    unsigned yoe;
    unsigned doy;

    year -= month <= 2U;
    era = (year >= 0 ? year : year - 399) / 400;
    yoe = (unsigned)(year - era * 400);
    doy = (153U * mp + 2U) / 5U + day - 1U;
    return era * 146097 + (int64_t)(yoe * 365U + yoe / 4U - yoe / 100U + doy) -
           719468;
}

static void civil_from_days(int64_t days, int *year, unsigned *month,
                            unsigned *day)
{
    int64_t era;
    unsigned yoe;
    unsigned doy;
    unsigned mp;

    days += 719468;
    era = (days >= 0 ? days : days - 146096) / 146097;
    days -= era * 146097;  /* [0, 146096] */
    yoe = (unsigned)((days - days / 1460 + days / 36524 - days / 146096) / 365);
    doy = (unsigned)(days - (yoe * 365U + yoe / 4U - yoe / 100U));
    mp = (5U * doy + 2U) / 153U;
    *day = doy - (153U * mp + 2U) / 5U + 1U;
    *month = mp < 10U ? mp + 3U : mp - 9U;
    *year = (int)((int64_t)yoe + era * 400 + (*month <= 2U));
}

/* Read exactly `digits` decimal digits into *value; NULL on a short or
 * non-numeric text. */
static const char *parse_fixed(const char *p, unsigned digits, unsigned *value)
{
    unsigned v = 0U;

    if (p == NULL) {
        return NULL;
    }
    for (unsigned i = 0U; i < digits; i++) {
        if (p[i] < '0' || p[i] > '9') {
            return NULL;
        }
        v = v * 10U + (unsigned)(p[i] - '0');
    }
    *value = v;
    return p + digits;
}

static unsigned month_days(int year, unsigned month)
{
    static const unsigned days[12] = {
        31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U
    };

    if (month == 2U && ((year % 4 == 0 && year % 100 != 0) || year % 400 == 0)) {
        return 29U;
    }
    return days[month - 1U];
}

int rtc_time_parse_wall(const char *date, const char *clock, uint64_t *seconds)
{
    unsigned year, month, day;
    unsigned hour = 0U, minute = 0U, second = 0U;
    const char *p;
    int64_t days;

    if (date == NULL || seconds == NULL) {
        return 0;
    }
    p = parse_fixed(date, 4U, &year);
    if (p == NULL || *p != '-') {
        return 0;
    }
    p = parse_fixed(p + 1, 2U, &month);
    if (p == NULL || *p != '-') {
        return 0;
    }
    p = parse_fixed(p + 1, 2U, &day);
    if (p == NULL || *p != '\0') {
        return 0;
    }
    if (month < 1U || month > 12U || day < 1U ||
        day > month_days((int)year, month)) {
        return 0;
    }

    if (clock != NULL) {
        p = parse_fixed(clock, 2U, &hour);
        if (p == NULL || *p != ':') {
            return 0;
        }
        p = parse_fixed(p + 1, 2U, &minute);
        if (p == NULL) {
            return 0;
        }
        if (*p == ':') {
            p = parse_fixed(p + 1, 2U, &second);
            if (p == NULL) {
                return 0;
            }
        }
        if (*p != '\0' || hour > 23U || minute > 59U || second > 59U) {
            return 0;
        }
    }

    days = days_from_civil((int64_t)year, month, day);
    if (days < 0) {
        return 0; /* before the epoch: never a valid clock here */
    }
    *seconds = (uint64_t)days * 86400ULL + hour * 3600ULL + minute * 60ULL +
               second;
    return 1;
}

int rtc_time_parse_seconds(const char *text, uint64_t *seconds)
{
    uint64_t value = 0U;

    if (text == NULL || seconds == NULL || text[0] == '\0') {
        return 0;
    }
    for (const char *p = text; *p != '\0'; p++) {
        if (*p < '0' || *p > '9') {
            return 0;
        }
        if (value > (UINT64_MAX - (uint64_t)(*p - '0')) / 10U) {
            return 0;
        }
        value = value * 10U + (uint64_t)(*p - '0');
    }
    *seconds = value;
    return 1;
}

/* INT32_MAX: the widest second count a /dev/time reply can carry. */
#define RTC_TIME_PUBLISH_MAX 2147483647ULL

int rtc_time_publishable(uint64_t seconds)
{
    return seconds <= RTC_TIME_PUBLISH_MAX;
}

void rtc_time_format(uint64_t seconds, char *buf, uint32_t size)
{
    int year;
    unsigned month, day;
    uint32_t time_of_day;

    if (buf == NULL || size == 0U) {
        return;
    }
    if (seconds > RTC_TIME_MAX_TEXT_SEC) {
        seconds = RTC_TIME_MAX_TEXT_SEC;
    }
    civil_from_days((int64_t)(seconds / 86400ULL), &year, &month, &day);
    time_of_day = (uint32_t)(seconds % 86400ULL);
    snprintf(buf, size, "%04d-%02u-%02u %02u:%02u:%02u", year, month, day,
             time_of_day / 3600U, (time_of_day % 3600U) / 60U,
             time_of_day % 60U);
}
