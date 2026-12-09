/* SPDX-License-Identifier: GPL-2.0-only */
/* rtc - gaokun3 /dev/time daemon (Huawei MateBook E Go). It answers timed's
 * dev_cntl command 0 from the PMK8350 RTC, so the clock is right at boot
 * with no network. It replaces timed, not joins it: both publish /dev/time. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <ewoksys/klog.h>
#include <ewoksys/proc.h>
#include <ewoksys/vdevice.h>

#include "gaokun_rtc.h"
#include "gaokun_rtc_hw.h"
#include "rtc_time.h"

/* timed's command 0; libc caches the reply for ten minutes. */
#define RTC_TIME_GET 0
#define RTC_POLL_US 2000000U
#define RTC_REPORT_BYTES 384U
#define RTC_STATUS_BYTES 1024U

static bool _probed; /* the first loop_step probes, the later ones poll */

static char *dup_text(const char *text) {
    char *ret = (char*)malloc(strlen(text) + 1);
    if (ret != NULL)
        strcpy(ret, text);
    return ret;
}

/* Append text at off; returns the new offset, clamped to size - 1. */
static unsigned append_text(char* buf, unsigned size, unsigned off, const char* text) {
    unsigned len = (unsigned)strlen(text);
    if (off + 1U >= size)
        return off;
    unsigned room = size - off - 1U;
    unsigned n = len < room ? len : room;
    memcpy(buf + off, text, n);
    buf[off + n] = '\0';
    return off + n;
}

static bool rtc_caller_is_system(int from_pid) {
    procinfo_t pinfo;
    if (proc_info(from_pid, &pinfo) != 0)
        return false;
    /* Root and sys only, as in the 8gen3 powerd. */
    return pinfo.uid <= 1;
}

/* Offset of the daemon's TZ (the one init.rd exports), taken from libc so a
 * date given to `set` is the instant `date` shows. */
static long local_to_utc(void) {
    struct tm local, utc;
    time_t probe = 1700000000L;

    gmtime_r(&probe, &local);
    utc = local;
    return (long)mktime(&local) - (long)timegm(&utc);
}

static const char *zone_name(void) {
    const char* tz = getenv("TZ");
    return tz != NULL ? tz : "UTC";
}

/* timed's contract: -1 until the clock is set, then (0, unix seconds).
 * Reads the published clock only. */
static int rtc_dcntl(vdevice_t* dev, int from_pid, int cmd, proto_t* in, proto_t* ret, void* p) {
    (void)dev;
    (void)from_pid;
    (void)in;
    (void)p;

    uint64_t now = rtc_clock_seconds();
    /* Unset, or beyond what the 32-bit reply can carry. */
    if (cmd != RTC_TIME_GET || now == 0U || !rtc_time_publishable(now)) {
        PF->addi(ret, -1);
        return -1;
    }
    PF->addi(ret, 0)->addi(ret, (int32_t)now);
    return 0;
}

static char* rtc_help(void) {
    return dup_text(
        "usage: devcmd /dev/time <cmd>\n"
        "  help      show this help\n"
        "  status    show the clock and the RTC state\n"
        "  set <unix-seconds>              set the clock and persist it to the RTC (root only)\n"
        "  set <YYYY-MM-DD> [HH:MM[:SS]]   same, given as local time (the TZ exported in init.rd)\n");
}

static char* rtc_status(void) {
    char text[192];
    char line[RTC_REPORT_BYTES];
    char buf[RTC_STATUS_BYTES];
    unsigned off;
    uint64_t now = rtc_clock_seconds();

    if (now != 0U) {
        char utc[RTC_TIME_TEXT_MAX];
        char local[RTC_TIME_TEXT_MAX];
        rtc_time_format(now, utc, sizeof(utc));
        rtc_time_format((uint64_t)((int64_t)now - local_to_utc()), local,
                        sizeof(local));
        snprintf(text, sizeof(text), "unix=%llu utc=%s local=%s TZ=%s\n",
                 (unsigned long long)now, utc, local, zone_name());
    }
    else {
        snprintf(text, sizeof(text), "time=unset TZ=%s\n", zone_name());
    }
    off = append_text(buf, sizeof(buf), 0U, text);
    for (unsigned i = 0U; i < 2U; i++) {
        (void)gaokun_rtc_report(i, line, sizeof(line));
        off = append_text(buf, sizeof(buf), off, line);
        off = append_text(buf, sizeof(buf), off, "\n");
    }
    return dup_text(buf);
}

static char* rtc_set(int from_pid, int argc, char** argv) {
    uint64_t unix_seconds;
    uint64_t wall;
    char utc[RTC_TIME_TEXT_MAX];
    char buf[192];
    int result;

    if (!rtc_caller_is_system(from_pid))
        return dup_text("set: permission denied\n");
    /* Unix seconds are absolute; a date is local time in the daemon's zone. */
    if (!(argc == 2 && rtc_time_parse_seconds(argv[1], &unix_seconds) == 1)) {
        if (!((argc == 2 || argc == 3) &&
              rtc_time_parse_wall(argv[1], argc == 3 ? argv[2] : NULL, &wall) == 1))
            return dup_text("usage: set <unix-seconds> | set <YYYY-MM-DD> [HH:MM[:SS]]\n");
        unix_seconds = (uint64_t)((int64_t)wall + local_to_utc());
    }
    if (!rtc_time_publishable(unix_seconds))
        return dup_text("set: refused (later than 2038-01-19; the /dev/time "
                        "reply carries a 32-bit second count)\n");

    result = gaokun_rtc_set_time(unix_seconds);
    if (result == GAOKUN_RTC_SET_REFUSED)
        return dup_text("set: refused (outside 2020-01-01 .. 2100-01-01)\n");
    rtc_time_format(unix_seconds, utc, sizeof(utc));
    slog("matebook-rtc: set unix=%llu utc=%s persisted=%d\n",
         (unsigned long long)unix_seconds, utc, result == GAOKUN_RTC_SET_OK);
    if (result == GAOKUN_RTC_SET_OK)
        snprintf(buf, sizeof(buf), "set: ok unix=%llu utc=%s (persisted to SDAM6)\n",
                 (unsigned long long)unix_seconds, utc);
    else
        snprintf(buf, sizeof(buf), "set: clock updated unix=%llu utc=%s; "
                 "RTC not persisted yet, retrying (see status)\n",
                 (unsigned long long)unix_seconds, utc);
    return dup_text(buf);
}

static char* rtc_dev_cmd(vdevice_t* dev, int from_pid, int argc, char** argv, void* p) {
    (void)dev;
    (void)p;

    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (strcmp(argv[0], "help") == 0)
        return rtc_help();
    if (strcmp(argv[0], "status") == 0)
        return rtc_status();
    if (strcmp(argv[0], "set") == 0)
        return rtc_set(from_pid, argc, argv);
    return NULL;
}

/* All SPMI traffic lives here: the first step probes the hardware, the
 * later ones poll. */
static int rtc_loop_step(vdevice_t* dev, void* p) {
    (void)dev;
    (void)p;

    if (!_probed) {
        _probed = true;
        /* Not fatal: the node is up, poll() retries and `set` can still
         * seed the clock. */
        (void)gaokun_rtc_init();
    }
    else {
        gaokun_rtc_poll();
    }
    usleep(RTC_POLL_US);
    return 0;
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/time";
    vdevice_t dev;

    slog("matebook-rtc: wall clock on %s (PMK8350 RTC, poll 2s)\n", mnt_point);
    /* Mount before touching the hardware: ipcserv waits for the service,
     * and a hang here would stall init.rd. */

    memset(&dev, 0, sizeof(vdevice_t));
    strcpy(dev.desc, "time");
    dev.dev_cntl = rtc_dcntl;
    dev.loop_step = rtc_loop_step;
    dev.cmd = rtc_dev_cmd;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
}
