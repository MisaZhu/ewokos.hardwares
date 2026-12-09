/* SPDX-License-Identifier: GPL-2.0-only */
/* PMK8350 RTC through the SPMI arbiter. The PMIC counts seconds since
 * power-on; the Unix offset in SDAM6 register 0xbc (where Linux
 * rtc-pm8xxx.c keeps it) turns the count into a date. The counter is never
 * written: setting the time rewrites the offset. */
#include <stdio.h>

#include <ewoksys/klog.h>

#include "gaokun_rtc.h"

/* The daemon polls every two seconds. */
#define GAOKUN_RTC_SYNC_POLLS 60U /* 2 min: re-read the hardware */
#define GAOKUN_RTC_RETRY_POLLS 5U /* 10 s: retry while unavailable */
#define GAOKUN_RTC_DRIFT_SEC 30U
#define GAOKUN_RTC_MIN_VALID_SEC 1577836800ULL
#define GAOKUN_RTC_MAX_VALID_SEC 4102444800ULL

#define SPMI_CORE_PA 0x0c440000ULL
#define SPMI_CFG_PA 0x0c40a000ULL
#define SPMI_OBS_PA 0x0e600000ULL
#define SPMI_RW_PA 0x0c600000ULL
#define SPMI_CORE_VA 0x5a080000U
#define SPMI_CFG_VA 0x5a0c0000U
#define SPMI_OBS_VA 0x5a100000U
#define SPMI_RW_VA 0x5a140000U
#define SPMI_CORE_SIZE 0x4000U
#define SPMI_CFG_SIZE 0x4000U
#define SPMI_OBS_SIZE 0x10000U
#define SPMI_RW_SIZE 0x4000U
#define SPMI_RW_STRIDE 0x10000ULL
#define SPMI_CHANNEL_SIZE 0x80U
#define SPMI_CHANNEL_STATUS 0x08U
#define SPMI_CHANNEL_DATA 0x10U
#define SPMI_CHANNEL_RDATA 0x18U
#define SPMI_STATUS_DONE 0x01U
#define SPMI_STATUS_ERRORS 0x0eU
#define SPMI_OBSERVER_READ 0x08000000U
#define SPMI_POLL_LIMIT 1000U
#define SPMI_POLL_DELAY_US 10U

#define SPMI_APID_MAP 0x900U
#define SPMI_APID_OWNER 0x700U
#define SPMI_APID_COUNT_MASK 0x7ffU
#define SPMI_APID_MAX 512U
#define SPMI_PPID_MASK 0xfffU
#define SPMI_VERSION_V5 0x50000000U
#define SPMI_VERSION_V7 0x70000000U

#define RTC_MAP_CORE_FAILED 0x01U
#define RTC_MAP_CFG_FAILED 0x02U
#define RTC_MAP_OBS_FAILED 0x04U
#define RTC_MAP_RW_FAILED 0x08U

#define RTC_REPORT_LINES 2U

static gaokun_rtc_ops_s g_ops;
static uint8_t g_mapped;
static uint8_t g_rw_mapped;
static uint32_t g_rw_apid;
static int g_rtc_apid = -1;
static int g_sdam_apid = -1;
static int g_rtc_seen_apid = -1;
static int g_sdam_seen_apid = -1;
static uint32_t g_rtc_owner;
static uint32_t g_sdam_owner;
static uint32_t g_version;
static uint32_t g_features;
static uint32_t g_apid_count;
static uint32_t g_scan_index;
static uint32_t g_map_failures;
static const char *g_failure = "not-initialized";
static uint32_t g_last_spmi_status;
static int g_last_spmi_apid = -1;
static uint32_t g_last_spmi_address;
static uint8_t g_last_spmi_write;

static uint8_t g_hw_valid;
static uint8_t g_offset_valid;
static uint8_t g_running_checked;
static uint8_t g_trusted;
static uint32_t g_raw_sec;
static uint32_t g_offset;
static uint64_t g_hw_sec;
static uint8_t g_force_sync;
static uint32_t g_retry_at;
static uint32_t g_polls;

static uint32_t g_reads;
static uint32_t g_read_errors;
static uint32_t g_write_attempts;
static uint32_t g_writes;
static uint32_t g_write_errors;
static uint32_t g_discovery_errors;
static uint32_t g_clock_seeds;
static uint8_t g_warned_disabled;
static uint8_t g_warned_stopped;
static uint8_t g_warned_unset;

static int gaokun_rtc_time_valid(uint64_t seconds)
{
    return seconds >= GAOKUN_RTC_MIN_VALID_SEC &&
           seconds < GAOKUN_RTC_MAX_VALID_SEC;
}

static int gaokun_rtc_ops_valid(const gaokun_rtc_ops_s *ops)
{
    return ops != NULL && ops->map != NULL && ops->read32 != NULL &&
           ops->write32 != NULL && ops->delay_us != NULL &&
           ops->get_clock_seconds != NULL && ops->set_clock_seconds != NULL;
}

/* gaokun_rtc_init() binds the host services. */
static int gaokun_rtc_bound(void)
{
    return gaokun_rtc_ops_valid(&g_ops);
}

static int gaokun_rtc_mmio_read(uintptr_t address, uint32_t *value)
{
    return g_ops.read32(g_ops.ctx, address, value) == 0;
}

static void gaokun_rtc_mmio_write(uintptr_t address, uint32_t value)
{
    g_ops.write32(g_ops.ctx, address, value);
}

static int gaokun_rtc_map(void)
{
    if (g_mapped) {
        return 1;
    }
    if (g_ops.map(g_ops.ctx, SPMI_CORE_VA, SPMI_CORE_PA, SPMI_CORE_SIZE) != 0) {
        g_map_failures |= RTC_MAP_CORE_FAILED;
        g_failure = "map-core";
        g_hw_valid = 0U;
        return 0;
    }
    if (g_ops.map(g_ops.ctx, SPMI_CFG_VA, SPMI_CFG_PA, SPMI_CFG_SIZE) != 0) {
        g_map_failures |= RTC_MAP_CFG_FAILED;
        g_failure = "map-config";
        g_hw_valid = 0U;
        return 0;
    }
    if (g_ops.map(g_ops.ctx, SPMI_OBS_VA, SPMI_OBS_PA, SPMI_OBS_SIZE) != 0) {
        g_map_failures |= RTC_MAP_OBS_FAILED;
        g_failure = "map-observer";
        g_hw_valid = 0U;
        return 0;
    }
    g_mapped = 1U;
    return 1;
}

static int gaokun_rtc_discover(void)
{
    uint32_t count;
    uint32_t version = 0U;
    uint32_t features = 0U;

    g_failure = "discovery";
    g_version = 0U;
    g_features = 0U;
    g_apid_count = 0U;
    g_scan_index = 0U;
    g_rtc_apid = -1;
    g_sdam_apid = -1;
    g_rtc_seen_apid = -1;
    g_sdam_seen_apid = -1;
    g_rtc_owner = 0U;
    g_sdam_owner = 0U;

    if (!gaokun_rtc_map()) {
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }
    if (!gaokun_rtc_mmio_read(SPMI_CORE_VA, &version)) {
        g_failure = "core-version-read";
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }
    g_version = version;
    if (!gaokun_rtc_mmio_read(SPMI_CORE_VA + 4U, &features)) {
        g_failure = "core-features-read";
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }
    g_features = features;
    if (version < SPMI_VERSION_V5 || version >= SPMI_VERSION_V7) {
        g_failure = "arbiter-version";
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }

    count = features & SPMI_APID_COUNT_MASK;
    if (count == 0U) {
        count = SPMI_APID_MAX;
    }
    g_apid_count = count;
    if (count > SPMI_APID_MAX) {
        g_failure = "apid-count";
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }

    for (uint32_t i = 0U; i < count; i++) {
        uint32_t entry = 0U;
        uint32_t owner = 0U;
        uint32_t ppid;

        g_scan_index = i;
        if (!gaokun_rtc_mmio_read(SPMI_CORE_VA + SPMI_APID_MAP + 4U * i,
                                  &entry)) {
            g_failure = "apid-map-read";
            g_discovery_errors++;
            g_hw_valid = 0U;
            return 0;
        }
        if (!gaokun_rtc_mmio_read(SPMI_CFG_VA + SPMI_APID_OWNER + 4U * i,
                                  &owner)) {
            g_failure = "apid-owner-read";
            g_discovery_errors++;
            g_hw_valid = 0U;
            return 0;
        }
        ppid = (entry >> 8U) & SPMI_PPID_MASK;
        if (ppid == GAOKUN_RTC_PPID && g_rtc_seen_apid < 0) {
            g_rtc_seen_apid = (int)i;
            g_rtc_owner = owner;
        }
        if (ppid == GAOKUN_RTC_SDAM_PPID && g_sdam_seen_apid < 0) {
            g_sdam_seen_apid = (int)i;
            g_sdam_owner = owner;
        }
        if (entry != 0U && (owner & 7U) == 0U) {
            if (ppid == GAOKUN_RTC_PPID && g_rtc_apid < 0) {
                g_rtc_apid = (int)i;
            } else if (ppid == GAOKUN_RTC_SDAM_PPID && g_sdam_apid < 0) {
                g_sdam_apid = (int)i;
            }
        }
    }
    /* Observer reads do not require EE0 ownership; SDAM writes do. */
    if (g_rtc_apid < 0) {
        g_rtc_apid = g_rtc_seen_apid;
    }
    if (g_rtc_apid < 0 || g_sdam_apid < 0) {
        g_failure = "apid-missing";
        g_discovery_errors++;
        g_hw_valid = 0U;
        return 0;
    }

    if (!g_rw_mapped || g_rw_apid != (uint32_t)g_sdam_apid) {
        if (g_ops.map(g_ops.ctx, SPMI_RW_VA,
                      SPMI_RW_PA + (uint64_t)(uint32_t)g_sdam_apid * SPMI_RW_STRIDE,
                      SPMI_RW_SIZE) != 0) {
            g_map_failures |= RTC_MAP_RW_FAILED;
            g_failure = "map-rw";
            g_discovery_errors++;
            g_hw_valid = 0U;
            return 0;
        }
        g_rw_apid = (uint32_t)g_sdam_apid;
        g_rw_mapped = 1U;
    }
    return 1;
}

static int gaokun_rtc_spmi_wait(uintptr_t channel)
{
    for (uint32_t i = 0U; i < SPMI_POLL_LIMIT; i++) {
        uint32_t status = 0U;

        if (!gaokun_rtc_mmio_read(channel + SPMI_CHANNEL_STATUS, &status)) {
            g_failure = "spmi-status-read";
            return 0;
        }
        g_last_spmi_status = status;
        if ((status & SPMI_STATUS_DONE) != 0U) {
            if ((status & SPMI_STATUS_ERRORS) != 0U) {
                g_failure = "spmi-error";
                return 0;
            }
            return 1;
        }
        g_ops.delay_us(g_ops.ctx, SPMI_POLL_DELAY_US);
    }
    g_failure = "spmi-timeout";
    return 0;
}

static int gaokun_rtc_spmi_read_byte(int apid, uint32_t address, uint32_t *value)
{
    uintptr_t channel = SPMI_OBS_VA + (uint32_t)apid * SPMI_CHANNEL_SIZE;
    uint32_t data = 0U;

    g_reads++;
    g_last_spmi_apid = apid;
    g_last_spmi_address = address;
    g_last_spmi_write = 0U;
    gaokun_rtc_mmio_write(channel, SPMI_OBSERVER_READ | (address << 4U));
    if (!gaokun_rtc_spmi_wait(channel)) {
        g_read_errors++;
        return 0;
    }
    if (!gaokun_rtc_mmio_read(channel + SPMI_CHANNEL_RDATA, &data)) {
        g_failure = "spmi-data-read";
        g_read_errors++;
        return 0;
    }
    *value = data & 0xffU;
    return 1;
}

static int gaokun_rtc_spmi_read_u32(int apid, uint32_t address, uint32_t *value)
{
    uintptr_t channel = SPMI_OBS_VA + (uint32_t)apid * SPMI_CHANNEL_SIZE;
    uint32_t data = 0U;

    g_reads++;
    g_last_spmi_apid = apid;
    g_last_spmi_address = address;
    g_last_spmi_write = 0U;
    gaokun_rtc_mmio_write(channel,
                          SPMI_OBSERVER_READ | (address << 4U) | 3U);
    if (!gaokun_rtc_spmi_wait(channel)) {
        g_read_errors++;
        return 0;
    }
    if (!gaokun_rtc_mmio_read(channel + SPMI_CHANNEL_RDATA, &data)) {
        g_failure = "spmi-data-read";
        g_read_errors++;
        return 0;
    }
    *value = data;
    return 1;
}

static int gaokun_rtc_spmi_write_u32(uint32_t address, uint32_t value)
{
    g_write_attempts++;
    g_last_spmi_apid = (int)g_rw_apid;
    g_last_spmi_address = address;
    g_last_spmi_write = 1U;
    gaokun_rtc_mmio_write(SPMI_RW_VA + SPMI_CHANNEL_DATA, value);
    gaokun_rtc_mmio_write(SPMI_RW_VA, (address << 4U) | 3U);
    return gaokun_rtc_spmi_wait(SPMI_RW_VA);
}

static int gaokun_rtc_read_raw(uint32_t *raw)
{
    for (uint32_t attempt = 0U; attempt < 3U; attempt++) {
        uint32_t value = 0U;
        uint32_t lsb = 0U;

        if (!gaokun_rtc_spmi_read_u32(g_rtc_apid, GAOKUN_RTC_READ, &value) ||
            !gaokun_rtc_spmi_read_byte(g_rtc_apid, GAOKUN_RTC_READ, &lsb)) {
            return 0;
        }
        if (lsb == (value & 0xffU)) {
            *raw = value;
            return 1;
        }
    }
    g_failure = "rtc-rollover";
    g_read_errors++;
    return 0;
}

static int gaokun_rtc_probe_running(void)
{
    uint32_t before = 0U;
    uint32_t after = 0U;

    if (g_running_checked) {
        return 1;
    }
    if (!gaokun_rtc_read_raw(&before)) {
        return 0;
    }
    g_ops.delay_us(g_ops.ctx, 1000000U);
    if (!gaokun_rtc_read_raw(&after)) {
        return 0;
    }
    if (before == after) {
        if (g_warned_stopped == 0U) {
            g_warned_stopped = 1U;
            slog("matebook-rtc: PMK8350 counter is not advancing\n");
        }
        g_failure = "rtc-stopped";
        g_hw_valid = 0U;
        return 0;
    }
    g_running_checked = 1U;
    return 1;
}

static int gaokun_rtc_read_hardware(void)
{
    uint32_t ctrl = 0U;
    uint32_t raw = 0U;
    uint32_t offset = 0U;
    uint64_t seconds;

    if (!gaokun_rtc_discover() ||
        !gaokun_rtc_spmi_read_byte(g_rtc_apid, GAOKUN_RTC_CTRL, &ctrl)) {
        g_hw_valid = 0U;
        return 0;
    }
    if ((ctrl & GAOKUN_RTC_CTRL_ENABLE) == 0U) {
        if (g_warned_disabled == 0U) {
            g_warned_disabled = 1U;
            slog("matebook-rtc: PMK8350 RTC is disabled by firmware\n");
        }
        g_failure = "rtc-disabled";
        g_hw_valid = 0U;
        return 0;
    }
    if (!gaokun_rtc_read_raw(&raw) ||
        !gaokun_rtc_spmi_read_u32(g_sdam_apid, GAOKUN_RTC_OFFSET, &offset)) {
        g_hw_valid = 0U;
        g_offset_valid = 0U;
        return 0;
    }

    g_raw_sec = raw;
    g_offset = offset;
    g_offset_valid = 1U;
    seconds = (uint32_t)(raw + offset);
    g_hw_sec = seconds;
    g_hw_valid = gaokun_rtc_time_valid(seconds);
    if (!g_hw_valid) {
        g_failure = "sdam-unset";
        if (g_warned_unset == 0U) {
            g_warned_unset = 1U;
            slog("matebook-rtc: SDAM6 offset does not describe a valid date; "
                 "set the time once with 'devcmd /dev/time set ...'\n");
        }
    }
    return 1;
}

static int gaokun_rtc_refresh(void)
{
    if (!gaokun_rtc_discover() ||
        !gaokun_rtc_probe_running() ||
        !gaokun_rtc_read_hardware()) {
        g_hw_valid = 0U;
        return 0;
    }
    if (g_hw_valid) g_failure = "ready";
    return 1;
}

static int gaokun_rtc_write_offset(uint32_t offset)
{
    uint32_t actual = 0U;

    if (!gaokun_rtc_spmi_write_u32(GAOKUN_RTC_OFFSET, offset)) {
        g_write_errors++;
        g_hw_valid = 0U;
        g_offset_valid = 0U;
        return 0;
    }
    if (!gaokun_rtc_spmi_read_u32(g_sdam_apid, GAOKUN_RTC_OFFSET, &actual)) {
        g_write_errors++;
        g_hw_valid = 0U;
        g_offset_valid = 0U;
        return 0;
    }
    if (actual != offset) {
        g_failure = "sdam-readback";
        g_write_errors++;
        g_hw_valid = 0U;
        g_offset_valid = 0U;
        return 0;
    }
    g_offset = offset;
    g_offset_valid = 1U;
    g_writes++;
    return 1;
}

/* The published clock is the authority: on drift past the window, move the
 * SDAM6 offset, never the counter. */
static int gaokun_rtc_sync(int force)
{
    uint64_t clock_sec;
    uint64_t delta;
    uint32_t offset;

    if (!gaokun_rtc_refresh()) {
        return 0;
    }
    clock_sec = g_ops.get_clock_seconds(g_ops.ctx);
    if (!gaokun_rtc_time_valid(clock_sec)) {
        return 0;
    }
    delta = g_hw_sec > clock_sec ? g_hw_sec - clock_sec : clock_sec - g_hw_sec;
    if (!force && delta < GAOKUN_RTC_DRIFT_SEC) {
        return 1;
    }

    offset = (uint32_t)(clock_sec - g_raw_sec);
    if (!gaokun_rtc_write_offset(offset)) {
        g_force_sync = 1U;
        g_retry_at = g_polls + GAOKUN_RTC_RETRY_POLLS;
        return 0;
    }
    g_hw_sec = (uint32_t)(g_raw_sec + offset);
    g_hw_valid = gaokun_rtc_time_valid(g_hw_sec);
    g_force_sync = 0U;
    return 1;
}

/* Seed the published clock from the RTC; nothing is written. */
static int gaokun_rtc_seed(void)
{
    if (!gaokun_rtc_refresh()) {
        return 0;
    }
    if (!g_hw_valid) return 0;
    g_ops.set_clock_seconds(g_ops.ctx, g_hw_sec);
    g_clock_seeds++;
    g_trusted = 1U;
    return 1;
}

/* Bring-up report as NUL-terminated text in buf. */
void gaokun_rtc_report(unsigned line, char *buf, unsigned size)
{
    if (buf == NULL || size == 0U) {
        return;
    }
    buf[0] = '\0';
    if (line == 0U) {
        (void)snprintf(buf, size,
                       "stage=%s mapfail=0x%x mapped=%u/%u version=0x%x features=0x%x "
                       "slots=%u scan=%u rtc=%d sdam=%d seen=%d/%d owners=0x%x/0x%x",
                       g_failure, (unsigned)g_map_failures, (unsigned)g_mapped,
                       (unsigned)g_rw_mapped, (unsigned)g_version,
                       (unsigned)g_features, (unsigned)g_apid_count,
                       (unsigned)g_scan_index, g_rtc_apid, g_sdam_apid,
                       g_rtc_seen_apid, g_sdam_seen_apid,
                       (unsigned)g_rtc_owner, (unsigned)g_sdam_owner);
    } else if (line == 1U) {
        (void)snprintf(buf, size,
                       "hw=%u raw=%u offset=0x%x unix=%llu reads=%u rerr=%u writes=%u "
                       "attempts=%u werr=%u last=%s apid=%d reg=0x%x status=0x%x "
                       "derr=%u seeds=%u polls=%u",
                       (unsigned)g_hw_valid, (unsigned)g_raw_sec,
                       (unsigned)g_offset, (unsigned long long)g_hw_sec,
                       (unsigned)g_reads, (unsigned)g_read_errors,
                       (unsigned)g_writes, (unsigned)g_write_attempts,
                       (unsigned)g_write_errors,
                       g_last_spmi_write != 0U ? "write" : "read",
                       g_last_spmi_apid, (unsigned)g_last_spmi_address,
                       (unsigned)g_last_spmi_status,
                       (unsigned)g_discovery_errors, (unsigned)g_clock_seeds,
                       (unsigned)g_polls);
    }
}

void gaokun_rtc_dump(void)
{
    char buf[512];

    if (!gaokun_rtc_bound()) {
        slog("matebook-rtc: not initialized\n");
        return;
    }
    /* One line per call: slog() keeps 512 bytes per message. */
    for (unsigned line = 0U; line < RTC_REPORT_LINES; line++) {
        (void)gaokun_rtc_report(line, buf, sizeof(buf));
        slog("matebook-rtc: %s\n", buf);
    }
}

int gaokun_rtc_init(void)
{
    gaokun_rtc_ops_s ops;

    if (gaokun_rtc_hw_open(&ops) != 0 || !gaokun_rtc_ops_valid(&ops)) {
        return 0;
    }
    g_ops = ops;
    g_mapped = 0U;
    g_rw_mapped = 0U;
    g_rw_apid = 0U;
    g_rtc_apid = -1;
    g_sdam_apid = -1;
    g_rtc_seen_apid = -1;
    g_sdam_seen_apid = -1;
    g_rtc_owner = 0U;
    g_sdam_owner = 0U;
    g_version = 0U;
    g_features = 0U;
    g_apid_count = 0U;
    g_scan_index = 0U;
    g_map_failures = 0U;
    g_failure = "initializing";
    g_last_spmi_status = 0U;
    g_last_spmi_apid = -1;
    g_last_spmi_address = 0U;
    g_last_spmi_write = 0U;
    g_hw_valid = 0U;
    g_offset_valid = 0U;
    g_running_checked = 0U;
    g_raw_sec = 0U;
    g_offset = 0U;
    g_hw_sec = 0U;
    g_force_sync = 0U;
    g_retry_at = 0U;
    g_polls = 0U;
    g_reads = 0U;
    g_read_errors = 0U;
    g_write_attempts = 0U;
    g_writes = 0U;
    g_write_errors = 0U;
    g_discovery_errors = 0U;
    g_clock_seeds = 0U;
    g_warned_disabled = 0U;
    g_warned_stopped = 0U;
    g_warned_unset = 0U;
    g_trusted = 0U;

    /* Not fatal: the node is up, poll() retries and `set` can still seed
     * the clock. */
    if (gaokun_rtc_seed()) {
        g_failure = "ready";
        slog("matebook-rtc: PMK8350 ready rtc_apid=%d sdam_apid=%d offset=0x%x unix=%llu\n",
             g_rtc_apid, g_sdam_apid, (unsigned)g_offset,
             (unsigned long long)g_hw_sec);
        return 1;
    }
    slog("matebook-rtc: hardware unavailable stage=%s; clock stays unset, retries continue\n",
         g_failure);
    gaokun_rtc_dump();
    return 0;
}

void gaokun_rtc_poll(void)
{
    uint64_t clock_sec;

    if (!gaokun_rtc_bound()) {
        return;
    }
    g_polls++;
    clock_sec = g_ops.get_clock_seconds(g_ops.ctx);

    if (!gaokun_rtc_time_valid(clock_sec)) {
        g_trusted = 0U;
        g_force_sync = 0U;
        if ((g_polls % GAOKUN_RTC_RETRY_POLLS) == 0U) {
            (void)gaokun_rtc_seed();
        }
        return;
    }

    if (!g_trusted) {
        g_trusted = 1U;
        g_force_sync = 1U;
        g_retry_at = g_polls;
    }
    if (g_force_sync) {
        if (g_polls >= g_retry_at && !gaokun_rtc_sync(1)) {
            g_force_sync = 1U;
            g_retry_at = g_polls + GAOKUN_RTC_RETRY_POLLS;
        }
        return;
    }
    if ((g_polls % GAOKUN_RTC_SYNC_POLLS) == 0U ||
        (!g_hw_valid && (g_polls % GAOKUN_RTC_RETRY_POLLS) == 0U)) {
        if (!gaokun_rtc_sync(0)) {
            g_force_sync = 1U;
            g_retry_at = g_polls + GAOKUN_RTC_RETRY_POLLS;
        }
    }
}

int gaokun_rtc_set_time(uint64_t unix_seconds)
{
    int result;

    if (!gaokun_rtc_time_valid(unix_seconds)) {
        return GAOKUN_RTC_SET_REFUSED;
    }
    if (!gaokun_rtc_bound()) {
        return GAOKUN_RTC_SET_REFUSED;
    }
    g_ops.set_clock_seconds(g_ops.ctx, unix_seconds);
    g_trusted = 1U;
    g_force_sync = 0U;
    g_retry_at = 0U;
    result = gaokun_rtc_sync(1) ? GAOKUN_RTC_SET_OK : GAOKUN_RTC_SET_CLOCK;
    if (result == GAOKUN_RTC_SET_CLOCK) {
        g_force_sync = 1U;
        g_retry_at = g_polls + 1U;
    }
    return result;
}
