/* Host test for the rtc daemon's calendar helpers: the strict wall-clock
 * parser, the plain seconds parser and the UTC formatter. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../rtc_time.h"

static unsigned checks;
static unsigned failures;

#define CHECK(cond) do { \
    checks++; \
    if (!(cond)) { \
        failures++; \
        printf("  FAIL %u: %s\n", __LINE__, #cond); \
    } \
} while (0)

#define CHECK_U64(got, want) do { \
    uint64_t check_got = (uint64_t)(got); \
    uint64_t check_want = (uint64_t)(want); \
    checks++; \
    if (check_got != check_want) { \
        failures++; \
        printf("  FAIL %u: %s: got %llu want %llu\n", __LINE__, #got, \
               (unsigned long long)check_got, (unsigned long long)check_want); \
    } \
} while (0)

static void format_is(uint64_t seconds, const char *text)
{
    char buf[RTC_TIME_TEXT_MAX];

    memset(buf, 'x', sizeof(buf));
    rtc_time_format(seconds, buf, sizeof(buf));
    checks++;
    if (strcmp(buf, text) != 0) {
        failures++;
        printf("  FAIL %u: format(%llu): got \"%s\" want \"%s\"\n", __LINE__,
               (unsigned long long)seconds, buf, text);
    }
}

static void wall_is(const char *date, const char *clock, uint64_t want)
{
    uint64_t seconds = 0xdeadbeefU;

    CHECK(rtc_time_parse_wall(date, clock, &seconds) == 1);
    CHECK_U64(seconds, want);
}

static void wall_rejected(const char *date, const char *clock)
{
    uint64_t seconds = 0xdeadbeefU;

    CHECK(rtc_time_parse_wall(date, clock, &seconds) == 0);
    CHECK_U64(seconds, 0xdeadbeefU); /* untouched */
}

static void case_format(void)
{
    format_is(0U, "1970-01-01 00:00:00");
    format_is(1700000000U, "2023-11-14 22:13:20");
    format_is(951782400U, "2000-02-29 00:00:00");  /* 2000 is a leap year */
    format_is(1709164800U, "2024-02-29 00:00:00");
    format_is(4102444799U, "2099-12-31 23:59:59"); /* 2100 is not */
    format_is(253402300799U, "9999-12-31 23:59:59");
    /* Beyond the printable range the date clamps instead of overflowing. */
    format_is(253402300800U, "9999-12-31 23:59:59");
    format_is(UINT64_MAX, "9999-12-31 23:59:59");
}

static void case_wall_parse(void)
{
    wall_is("2024-12-09", NULL, 1733702400U);
    wall_is("2024-12-09", "12:34:56", 1733747696U);
    wall_is("2024-12-09", "12:34", 1733747640U);
    wall_is("2024-02-29", "12:00:00", 1709208000U);
    wall_is("2000-02-29", NULL, 951782400U); /* divisible by 400: a leap year */
    wall_is("1970-01-01", "00:00:00", 0U);
    wall_is("2020-01-01", NULL, 1577836800U);
}

static void case_wall_rejects_malformed(void)
{
    wall_rejected(NULL, NULL);
    wall_rejected("", NULL);
    wall_rejected("2024-1-01", NULL);
    wall_rejected("24-01-01", NULL);
    wall_rejected("2024/01/01", NULL);
    wall_rejected("2024-01-01x", NULL);
    wall_rejected("2024-01-0", NULL);
    wall_rejected("202X-01-01", NULL);
    wall_rejected("2024-13-01", NULL);
    wall_rejected("2024-00-10", NULL);
    wall_rejected("2024-01-00", NULL);
    wall_rejected("2024-01-32", NULL);
    wall_rejected("2024-04-31", NULL);
    wall_rejected("2023-02-29", NULL); /* not a leap year */
    wall_rejected("1900-02-29", NULL); /* divisible by 100, not by 400 */
    wall_rejected("2000-02-30", NULL);
    wall_rejected("1969-12-31", NULL); /* before the epoch */

    wall_rejected("2024-12-09", "");
    wall_rejected("2024-12-09", "1:00");
    wall_rejected("2024-12-09", "12");
    wall_rejected("2024-12-09", "12:00:00:00");
    wall_rejected("2024-12-09", "12-00");
    wall_rejected("2024-12-09", "24:00");
    wall_rejected("2024-12-09", "12:60");
    wall_rejected("2024-12-09", "12:00:60");
    wall_rejected("2024-12-09", "12:00:0");
    wall_rejected("2024-12-09", "12:00 PM");
    wall_rejected("2024-12-09", "1:2:3");
}

/* The two helpers are inverses on the whole range a clock may be set to. */
static void case_round_trip(void)
{
    static const uint64_t stamps[] = {
        1577836800U, 1577836801U, 1583020799U, 1583020800U, /* 2020-02-29 */
        1609459199U, 1609459200U, 1700000000U, 1709164799U,
        1709164800U, 1733702400U, 1735689599U, 1735689600U,
        2147483647U, 2147483648U, 4102444799U, 253402300799U,
    };

    for (unsigned i = 0U; i < sizeof(stamps) / sizeof(stamps[0]); i++) {
        char text[RTC_TIME_TEXT_MAX];
        char date[11];
        uint64_t seconds = 0U;

        rtc_time_format(stamps[i], text, sizeof(text));
        memcpy(date, text, 10U);
        date[10] = '\0';
        CHECK(rtc_time_parse_wall(date, text + 11U, &seconds) == 1);
        CHECK_U64(seconds, stamps[i]);
    }
}

static void case_seconds_parse(void)
{
    uint64_t seconds = 0xdeadbeefU;

    CHECK(rtc_time_parse_seconds("0", &seconds) == 1);
    CHECK_U64(seconds, 0U);
    CHECK(rtc_time_parse_seconds("1733747696", &seconds) == 1);
    CHECK_U64(seconds, 1733747696U);
    CHECK(rtc_time_parse_seconds("18446744073709551615", &seconds) == 1);
    CHECK_U64(seconds, UINT64_MAX);

    CHECK(rtc_time_parse_seconds("", &seconds) == 0);
    CHECK(rtc_time_parse_seconds(NULL, &seconds) == 0);
    CHECK(rtc_time_parse_seconds("1733747696", NULL) == 0);
    CHECK(rtc_time_parse_seconds("-1", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("+1", &seconds) == 0);
    CHECK(rtc_time_parse_seconds(" 1", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("1 ", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("12a", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("0x10", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("18446744073709551616", &seconds) == 0);
    CHECK(rtc_time_parse_seconds("99999999999999999999999", &seconds) == 0);
    CHECK_U64(seconds, UINT64_MAX); /* unchanged by every rejected text */
}

static void case_format_guards(void)
{
    char buf[4];

    memset(buf, 'x', sizeof(buf));
    rtc_time_format(1700000000U, NULL, sizeof(buf));
    rtc_time_format(1700000000U, buf, 0U);
    CHECK(buf[0] == 'x');
    rtc_time_format(1700000000U, buf, 4U);
    CHECK(memcmp(buf, "202\0", 4U) == 0);
}

static void case_publishable(void)
{
    format_is(2147483647U, "2038-01-19 03:14:07"); /* the last date */
    CHECK(rtc_time_publishable(0U) == 1);
    CHECK(rtc_time_publishable(2147483647U) == 1);
    CHECK(rtc_time_publishable(2147483648U) == 0);
    CHECK(rtc_time_publishable(253402300799U) == 0);
    CHECK(rtc_time_publishable(UINT64_MAX) == 0);
}

int main(void)
{
    printf("running suite: rtc_time\n");
    case_format();
    case_wall_parse();
    case_wall_rejects_malformed();
    case_round_trip();
    case_seconds_parse();
    case_format_guards();
    case_publishable();
    printf("rtc_time: %u checks, %u failures\n", checks, failures);
    if (failures != 0U) {
        printf("suite rtc_time: FAILED\n");
        return 1;
    }
    printf("suite rtc_time: all cases passed\n");
    return 0;
}
