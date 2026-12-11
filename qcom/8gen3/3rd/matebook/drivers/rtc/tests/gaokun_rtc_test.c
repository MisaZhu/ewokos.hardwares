/* Host test of the RTC core against a register-level model of the SPMI
 * arbiter, the RTC and SDAM6. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../gaokun_rtc.c"

#define TEST_BASE_SEC 1700000000ULL
#define TEST_APIDS 16U

static uint8_t mock_regs[TEST_APIDS][256];
static uint32_t mock_entries[TEST_APIDS];
static uint32_t mock_owners[TEST_APIDS];
static uint32_t mock_version;
static uint32_t mock_features;
static uint32_t mock_raw;
static uint64_t mock_clock;      /* the daemon's published clock */
static uint8_t mock_clock_set;   /* 0: never set, the core sees 0 */
static uint32_t mock_clock_sets;
static uint32_t mock_map_calls;
static uint32_t mock_rw_expected_apid;
static uint32_t mock_rtc_expected_apid;
static uint32_t mock_map_fail_at;
static uint32_t mock_read_fault;
static uint32_t mock_fail_write_at;
static uint32_t mock_write_commands;
static uint32_t mock_partial_bytes;
static uint32_t mock_forbidden_writes;
static uint32_t mock_delay_calls;
static uint8_t mock_counter_stopped;
static uint8_t mock_corrupt_offset_reads;
static uint8_t mock_rollover_read;
static uint8_t mock_rolled;
static uint8_t mock_obs_pending;
static uint8_t mock_rw_pending;
static uint32_t mock_obs_apid;
static uint32_t mock_obs_address;
static uint32_t mock_obs_count;
static uint32_t mock_obs_status;
static uint32_t mock_obs_data;
static uint32_t mock_rw_data;
static uint32_t mock_rw_status;

static unsigned mock_checks;
static unsigned mock_failures;

#define CHECK(cond) do { \
    mock_checks++; \
    if (!(cond)) { \
        mock_failures++; \
        printf("  FAIL %u: %s\n", __LINE__, #cond); \
    } \
} while (0)

#define CHECK_U64(got, want) do { \
    uint64_t check_got = (uint64_t)(got); \
    uint64_t check_want = (uint64_t)(want); \
    mock_checks++; \
    if (check_got != check_want) { \
        mock_failures++; \
        printf("  FAIL %u: %s: got %llu want %llu\n", __LINE__, #got, \
               (unsigned long long)check_got, (unsigned long long)check_want); \
    } \
} while (0)

/* Stub of <ewoksys/klog.h>: the log text is not under test here. */
void slog(const char *format, ...)
{
    (void)format;
}

static void mock_put_u32(uint32_t apid, uint32_t address, uint32_t value)
{
    for (uint32_t i = 0U; i < 4U; i++) {
        mock_regs[apid][address + i] = (uint8_t)(value >> (8U * i));
    }
}

static uint32_t mock_get_u32(uint32_t apid, uint32_t address)
{
    uint32_t value = 0;

    for (uint32_t i = 0U; i < 4U; i++) {
        value |= (uint32_t)mock_regs[apid][address + i] << (8U * i);
    }
    return value;
}

static uint64_t mock_get_clock_seconds(void *ctx)
{
    (void)ctx;
    return mock_clock_set != 0U ? mock_clock : 0U;
}

static void mock_set_clock_seconds(void *ctx, uint64_t seconds)
{
    (void)ctx;
    mock_clock = seconds;
    mock_clock_set = 1U;
    mock_clock_sets++;
}

static void mock_delay_us(void *ctx, unsigned us)
{
    (void)ctx;
    mock_delay_calls++;
    if (us >= 1000000U) {
        if (!mock_counter_stopped) {
            mock_raw++;
        }
        /* A set clock is uptime-based, so the probe second passes on it. */
        if (mock_clock_set) {
            mock_clock++;
        }
    }
}

static int mock_map(void *ctx, uintptr_t va, uint64_t pa, uint32_t size)
{
    int valid = 0;

    (void)ctx;
    mock_map_calls++;
    if (va == SPMI_CORE_VA && pa == SPMI_CORE_PA && size == SPMI_CORE_SIZE) {
        valid = 1;
    } else if (va == SPMI_CFG_VA && pa == SPMI_CFG_PA && size == SPMI_CFG_SIZE) {
        valid = 1;
    } else if (va == SPMI_OBS_VA && pa == SPMI_OBS_PA && size == SPMI_OBS_SIZE) {
        valid = 1;
    } else if (va == SPMI_RW_VA && size == SPMI_RW_SIZE &&
               pa == SPMI_RW_PA + (uint64_t)mock_rw_expected_apid * SPMI_RW_STRIDE) {
        valid = 1;
    }
    if (!valid || mock_map_calls == mock_map_fail_at) {
        return -1;
    }
    return 0;
}

static void mock_observer_command(uint32_t apid, uint32_t command)
{
    mock_obs_pending = 1U;
    mock_obs_apid = apid;
    mock_obs_address = (command >> 4U) & 0xffU;
    mock_obs_count = command & 3U;
    mock_obs_status = mock_read_fault == 2U ? 0U : 1U;
    if (mock_read_fault == 1U) {
        mock_obs_status |= 2U;
    } else if (mock_read_fault == 3U) {
        mock_obs_status |= 4U;
    }

    if (apid == mock_rtc_expected_apid && mock_obs_address == GAOKUN_RTC_READ) {
        mock_obs_data = mock_obs_count == 3U ? mock_raw : mock_raw & 0xffU;
        if (mock_obs_count == 3U && mock_rollover_read && !mock_rolled) {
            mock_rolled = 1U;
            mock_raw++;
        }
    } else if (apid == mock_rtc_expected_apid &&
               mock_obs_address == GAOKUN_RTC_CTRL) {
        mock_obs_data = mock_regs[mock_rtc_expected_apid][GAOKUN_RTC_CTRL];
    } else if (apid == mock_rw_expected_apid &&
               mock_obs_address == GAOKUN_RTC_OFFSET) {
        mock_obs_data = mock_get_u32(apid, GAOKUN_RTC_OFFSET);
        if (mock_corrupt_offset_reads) {
            mock_obs_data ^= 0x100U;
        }
    } else {
        mock_obs_data = 0U;
    }
}

static void mock_write32(void *ctx, uintptr_t address, uint32_t value)
{
    (void)ctx;
    if (address >= SPMI_RW_VA && address < SPMI_RW_VA + SPMI_CHANNEL_SIZE) {
        uint32_t offset = (uint32_t)(address - SPMI_RW_VA);
        if (offset == SPMI_CHANNEL_DATA) {
            mock_rw_data = value;
        } else if (offset == 0U) {
            uint32_t reg = (value >> 4U) & 0xffU;
            uint32_t count = value & 3U;
            uint32_t bytes = count + 1U;

            mock_write_commands++;
            mock_rw_pending = 1U;
            mock_rw_status = mock_write_commands == mock_fail_write_at ? 3U : 1U;
            if (reg != GAOKUN_RTC_OFFSET) {
                mock_forbidden_writes++;
            }
            if (mock_rw_status == 1U || mock_partial_bytes != 0U) {
                uint32_t applied = mock_rw_status == 1U ? bytes : mock_partial_bytes;
                if (applied > 4U) {
                    applied = 4U;
                }
                for (uint32_t i = 0U; i < applied; i++) {
                    mock_regs[mock_rw_expected_apid][reg + i] =
                        (uint8_t)(mock_rw_data >> (8U * i));
                }
            }
        }
        return;
    }
    if (address >= SPMI_OBS_VA && address < SPMI_OBS_VA + SPMI_OBS_SIZE) {
        uint32_t offset = (uint32_t)(address - SPMI_OBS_VA);
        if (offset < SPMI_CHANNEL_SIZE) {
            return;
        }
        if ((offset % SPMI_CHANNEL_SIZE) == 0U) {
            mock_observer_command(offset / SPMI_CHANNEL_SIZE, value);
        }
    }
}

static int mock_read32(void *ctx, uintptr_t address, uint32_t *value)
{
    (void)ctx;
    if (address >= SPMI_CORE_VA && address < SPMI_CORE_VA + SPMI_CORE_SIZE) {
        uint32_t offset = (uint32_t)(address - SPMI_CORE_VA);
        if (offset == 0U) {
            *value = mock_version;
        } else if (offset == 4U) {
            *value = mock_features;
        } else if (offset >= SPMI_APID_MAP &&
                   offset < SPMI_APID_MAP + 4U * TEST_APIDS) {
            *value = mock_entries[(offset - SPMI_APID_MAP) / 4U];
        } else {
            return -1;
        }
        return 0;
    }
    if (address >= SPMI_CFG_VA && address < SPMI_CFG_VA + SPMI_CFG_SIZE) {
        uint32_t offset = (uint32_t)(address - SPMI_CFG_VA);
        if (offset >= SPMI_APID_OWNER && offset < SPMI_APID_OWNER + 4U * TEST_APIDS) {
            *value = mock_owners[(offset - SPMI_APID_OWNER) / 4U];
        } else {
            return -1;
        }
        return 0;
    }
    if (address >= SPMI_RW_VA && address < SPMI_RW_VA + SPMI_CHANNEL_SIZE &&
        address == SPMI_RW_VA + SPMI_CHANNEL_STATUS) {
        *value = mock_rw_pending ? mock_rw_status : 0U;
        return 0;
    }
    if (address >= SPMI_OBS_VA && address < SPMI_OBS_VA + SPMI_OBS_SIZE) {
        uint32_t offset = (uint32_t)(address - SPMI_OBS_VA);
        uint32_t channel = offset / SPMI_CHANNEL_SIZE;
        uint32_t reg = offset % SPMI_CHANNEL_SIZE;
        if (reg == SPMI_CHANNEL_STATUS) {
            *value = mock_obs_pending && channel == mock_obs_apid ?
                     mock_obs_status : 0U;
        } else if (reg == SPMI_CHANNEL_RDATA && mock_obs_pending &&
                   channel == mock_obs_apid) {
            *value = mock_obs_data;
            mock_obs_pending = 0U;
        } else {
            return -1;
        }
        return 0;
    }
    return -1;
}

int gaokun_rtc_hw_open(gaokun_rtc_ops_s *ops)
{
    ops->ctx = NULL;
    ops->map = mock_map;
    ops->read32 = mock_read32;
    ops->write32 = mock_write32;
    ops->delay_us = mock_delay_us;
    ops->get_clock_seconds = mock_get_clock_seconds;
    ops->set_clock_seconds = mock_set_clock_seconds;
    return 0;
}

/* A fresh boot: RTC counting, SDAM6 valid, published clock unset. */
static void setup(void)
{
    memset(mock_regs, 0, sizeof(mock_regs));
    memset(mock_entries, 0, sizeof(mock_entries));
    memset(mock_owners, 0, sizeof(mock_owners));
    mock_version = 0x50000000U;
    mock_features = TEST_APIDS;
    mock_entries[2U] = GAOKUN_RTC_PPID << 8U;
    mock_entries[5U] = GAOKUN_RTC_SDAM_PPID << 8U;
    mock_regs[2U][GAOKUN_RTC_CTRL] = GAOKUN_RTC_CTRL_ENABLE;
    mock_raw = 100000U;
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, (uint32_t)(TEST_BASE_SEC - mock_raw));
    mock_clock = 0U;
    mock_clock_set = 0U;
    mock_clock_sets = 0U;
    mock_map_calls = 0U;
    mock_rw_expected_apid = 5U;
    mock_rtc_expected_apid = 2U;
    mock_map_fail_at = 0U;
    mock_read_fault = 0U;
    mock_fail_write_at = 0U;
    mock_write_commands = 0U;
    mock_partial_bytes = 0U;
    mock_forbidden_writes = 0U;
    mock_delay_calls = 0U;
    mock_counter_stopped = 0U;
    mock_corrupt_offset_reads = 0U;
    mock_rollover_read = 0U;
    mock_rolled = 0U;
    mock_obs_pending = 0U;
    mock_rw_pending = 0U;
    mock_obs_status = 0U;
    mock_rw_status = 0U;
}

static void clock_advance(uint64_t seconds)
{
    mock_clock += seconds;
    mock_raw += (uint32_t)seconds;
}

static void kernel_advance(uint64_t seconds)
{
    mock_clock += seconds;
}

static void case_unbound_core_is_inert(void)
{
    setup();
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC) == GAOKUN_RTC_SET_REFUSED);
    gaokun_rtc_poll();
    gaokun_rtc_dump();
    CHECK_U64(mock_map_calls, 0U);
    CHECK_U64(mock_write_commands, 0U);
}

static void case_seed(void)
{
    setup();
    CHECK(gaokun_rtc_init() == 1);
    CHECK(g_hw_valid && g_trusted);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 1U);
    CHECK_U64(g_hw_sec, TEST_BASE_SEC + 1U);
    CHECK_U64(g_clock_seeds, 1U);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(mock_clock_sets, 1U);
    CHECK_U64(mock_forbidden_writes, 0U);
    /* Only the one-second "is the counter advancing" probe waits. */
    CHECK_U64(mock_delay_calls, 1U);
    CHECK(g_rtc_apid == 2 && g_sdam_apid == 5);
    CHECK(strcmp(g_failure, "ready") == 0);
}

/* Unset SDAM6: the core must not invent a date; one `set` initializes the
 * offset. */
static void case_set_initializes_unset_offset(void)
{
    uint32_t offset = (uint32_t)(TEST_BASE_SEC + 60U - 100001U);

    setup();
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, 0U);
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "sdam-unset") == 0);
    CHECK_U64(g_warned_unset, 1U);
    CHECK_U64(mock_clock_sets, 0U);
    CHECK_U64(g_writes, 0U);

    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 60U) == GAOKUN_RTC_SET_OK);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 60U);
    CHECK_U64(g_raw_sec, 100001U); /* the boot probe advanced it once */
    CHECK_U64(mock_get_u32(5U, GAOKUN_RTC_OFFSET), offset);
    CHECK_U64(g_writes, 1U);
    CHECK_U64(g_offset, offset);

    /* Next boot: the stored date takes over and nothing is written. */
    mock_clock_set = 0U;
    CHECK(gaokun_rtc_init() == 1);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 61U);
    CHECK(strcmp(g_failure, "ready") == 0);

    /* A failed first write leaves the retry pending until it goes through. */
    setup();
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, 0U);
    CHECK(gaokun_rtc_init() == 0);
    mock_fail_write_at = 1U;
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 60U) == GAOKUN_RTC_SET_CLOCK);
    CHECK(g_force_sync);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 60U);
    mock_fail_write_at = 0U;
    for (uint32_t i = 0U; i < GAOKUN_RTC_RETRY_POLLS; i++) {
        gaokun_rtc_poll();
    }
    CHECK(!g_force_sync);
    CHECK_U64(g_writes, 1U);
    CHECK_U64(mock_get_u32(5U, GAOKUN_RTC_OFFSET), offset);
}

static void case_explicit_set(void)
{
    setup();
    CHECK(gaokun_rtc_init() == 1);
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_OK);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 100U);
    CHECK_U64(g_hw_sec, TEST_BASE_SEC + 100U);
    CHECK_U64(g_writes, 1U);
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 101U) == GAOKUN_RTC_SET_OK);
    CHECK_U64(g_writes, 2U);
    gaokun_rtc_poll();
    CHECK_U64(g_writes, 2U);
    CHECK_U64(mock_forbidden_writes, 0U);
}

static void case_invalid_set(void)
{
    setup();
    CHECK(gaokun_rtc_init() == 1);
    CHECK_U64(mock_clock_sets, 1U);
    CHECK(gaokun_rtc_set_time(0U) == GAOKUN_RTC_SET_REFUSED);
    CHECK(gaokun_rtc_set_time(1577836799ULL) == GAOKUN_RTC_SET_REFUSED);
    CHECK(gaokun_rtc_set_time(4102444800ULL) == GAOKUN_RTC_SET_REFUSED);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 1U);
    CHECK_U64(mock_clock_sets, 1U);
    CHECK_U64(g_writes, 0U);
}

static void case_disabled_or_stopped(void)
{
    setup();
    mock_regs[2U][GAOKUN_RTC_CTRL] = 0U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "rtc-disabled") == 0);
    CHECK_U64(mock_clock_sets, 0U);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(g_warned_disabled, 1U);

    setup();
    mock_counter_stopped = 1U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "rtc-stopped") == 0);
    CHECK_U64(mock_clock_sets, 0U);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(g_warned_stopped, 1U);
}

static void case_discovery_rejects_bad_maps(void)
{
    for (uint32_t variant = 0U; variant < 7U; variant++) {
        setup();
        if (variant == 0U) mock_entries[5U] = 0U;
        if (variant == 1U) mock_owners[5U] = 1U;
        if (variant == 2U) mock_version = 0x40000000U;
        if (variant == 3U) mock_version = 0x70000000U;
        if (variant == 4U) mock_features = 513U;
        if (variant == 5U) mock_map_fail_at = 2U;
        if (variant == 6U) mock_map_fail_at = 4U;
        CHECK(gaokun_rtc_init() == 0);
        CHECK_U64(g_writes, 0U);
        CHECK_U64(mock_clock_sets, 0U);
    }

    /* The APID map is reprogrammed per boot; the write window follows the
     * SDAM channel. */
    setup();
    mock_entries[2U] = 0U;
    mock_entries[5U] = 0U;
    mock_entries[7U] = GAOKUN_RTC_PPID << 8U;
    mock_entries[9U] = GAOKUN_RTC_SDAM_PPID << 8U;
    mock_put_u32(9U, GAOKUN_RTC_OFFSET, (uint32_t)(TEST_BASE_SEC - mock_raw));
    mock_rw_expected_apid = 9U;
    mock_rtc_expected_apid = 7U;
    mock_regs[7U][GAOKUN_RTC_CTRL] = GAOKUN_RTC_CTRL_ENABLE;
    CHECK(gaokun_rtc_init() == 1);
    CHECK(g_rtc_apid == 7 && g_sdam_apid == 9);
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_OK);
    CHECK_U64(mock_get_u32(9U, GAOKUN_RTC_OFFSET),
              TEST_BASE_SEC + 100U - 100001U);
}

static void case_rtc_foreign_owner_read(void)
{
    setup();
    mock_owners[2U] = 1U;
    CHECK(gaokun_rtc_init() == 1);
    CHECK(g_rtc_apid == 2 && g_sdam_apid == 5);
    CHECK(g_rtc_seen_apid == 2);
    CHECK_U64(g_rtc_owner, 1U);
    CHECK(g_reads != 0U);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(mock_clock_sets, 1U);
    CHECK_U64(mock_forbidden_writes, 0U);
    CHECK(strcmp(g_failure, "ready") == 0);

    /* An EE0-owned RTC channel is preferred over the foreign one. */
    setup();
    mock_owners[2U] = 1U;
    mock_entries[7U] = GAOKUN_RTC_PPID << 8U;
    mock_regs[7U][GAOKUN_RTC_CTRL] = GAOKUN_RTC_CTRL_ENABLE;
    mock_rtc_expected_apid = 7U;
    CHECK(gaokun_rtc_init() == 1);
    CHECK(g_rtc_apid == 7 && g_rtc_seen_apid == 2);
    CHECK_U64(g_rtc_owner, 1U);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(mock_clock_sets, 1U);
}

static void case_failure_diagnostics(void)
{
    setup();
    mock_map_fail_at = 1U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "map-core") == 0);
    CHECK_U64(g_map_failures, RTC_MAP_CORE_FAILED);

    setup();
    mock_map_fail_at = 2U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "map-config") == 0);
    CHECK_U64(g_map_failures, RTC_MAP_CFG_FAILED);

    setup();
    mock_map_fail_at = 3U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "map-observer") == 0);
    CHECK_U64(g_map_failures, RTC_MAP_OBS_FAILED);

    setup();
    mock_map_fail_at = 4U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "map-rw") == 0);
    CHECK_U64(g_map_failures, RTC_MAP_RW_FAILED);
    CHECK_U64(g_mapped, 1U);
    CHECK_U64(g_rw_mapped, 0U);
    CHECK(g_rtc_apid == 2 && g_sdam_apid == 5);

    setup();
    mock_version = 0x40000000U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "arbiter-version") == 0);
    CHECK_U64(g_version, 0x40000000U);
    CHECK_U64(g_features, TEST_APIDS);

    setup();
    mock_entries[5U] = 0U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "apid-missing") == 0);
    CHECK(g_rtc_apid == 2 && g_rtc_seen_apid == 2);
    CHECK(g_sdam_apid == -1 && g_sdam_seen_apid == -1);

    setup();
    mock_owners[5U] = 1U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(strcmp(g_failure, "apid-missing") == 0);
    CHECK(g_rtc_apid == 2);
    CHECK(g_sdam_apid == -1 && g_sdam_seen_apid == 5);
    CHECK_U64(g_sdam_owner, 1U);

    for (uint32_t fault = 1U; fault <= 3U; fault++) {
        setup();
        mock_read_fault = fault;
        CHECK(gaokun_rtc_init() == 0);
        CHECK(strcmp(g_failure, fault == 2U ? "spmi-timeout" : "spmi-error") == 0);
        CHECK_U64(g_last_spmi_status, fault == 2U ? 0U : (fault == 1U ? 3U : 5U));
        CHECK_U64(g_last_spmi_apid, 2);
        CHECK_U64(g_last_spmi_address, GAOKUN_RTC_READ);
        CHECK_U64(g_last_spmi_write, 0U);
    }

    /* A readback that disagrees with the write must not count as stored. */
    setup();
    CHECK(gaokun_rtc_init() == 1);
    mock_corrupt_offset_reads = 1U;
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_CLOCK);
    CHECK(strcmp(g_failure, "sdam-readback") == 0);
    CHECK_U64(g_write_errors, 1U);
    CHECK_U64(g_writes, 0U);
}

static void case_read_failures_and_unset_offset(void)
{
    for (uint32_t fault = 1U; fault <= 3U; fault++) {
        setup();
        mock_read_fault = fault;
        CHECK(gaokun_rtc_init() == 0);
        CHECK_U64(g_writes, 0U);
        CHECK_U64(mock_clock_sets, 0U);
        CHECK(g_read_errors != 0U);
    }

    setup();
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, 0U);
    CHECK(gaokun_rtc_init() == 0);
    CHECK_U64(g_writes, 0U);
    CHECK_U64(mock_clock_sets, 0U);
    CHECK_U64(g_warned_unset, 1U);
}

static void case_rollover_safe_read(void)
{
    setup();
    mock_raw = 0xffffffffU;
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, (uint32_t)(TEST_BASE_SEC - mock_raw));
    CHECK(gaokun_rtc_init() == 1);
    CHECK_U64(g_raw_sec, 0U);
    CHECK_U64(g_hw_sec, TEST_BASE_SEC + 1U);

    mock_raw = 0xfffffffeU;
    mock_put_u32(5U, GAOKUN_RTC_OFFSET, (uint32_t)(TEST_BASE_SEC - mock_raw));
    mock_rollover_read = 1U;
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 10U) == GAOKUN_RTC_SET_OK);
    CHECK_U64(g_raw_sec, 0xffffffffU);
    CHECK_U64(mock_rolled, 1U);
    CHECK_U64(g_read_errors, 0U);
}

static void case_write_failure(void)
{
    setup();
    CHECK(gaokun_rtc_init() == 1);
    mock_fail_write_at = 1U;
    mock_partial_bytes = 2U;
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_CLOCK);
    CHECK_U64(g_write_attempts, 1U);
    CHECK_U64(g_write_errors, 1U);
    CHECK_U64(g_writes, 0U);
    /* The clock moved even though the RTC did not: the retry persists it. */
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 100U);
    CHECK_U64(mock_forbidden_writes, 0U);
}

/* Hardware gone: `set` still moves the clock; the poller persists it later. */
static void case_clock_only_and_retry(void)
{
    setup();
    mock_read_fault = 2U;
    CHECK(gaokun_rtc_init() == 0);
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_CLOCK);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 100U);
    CHECK_U64(g_writes, 0U);

    setup();
    CHECK(gaokun_rtc_init() == 1);
    mock_fail_write_at = 1U;
    CHECK(gaokun_rtc_set_time(TEST_BASE_SEC + 100U) == GAOKUN_RTC_SET_CLOCK);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 100U);
    CHECK_U64(g_writes, 0U);
    mock_fail_write_at = 0U;
    gaokun_rtc_poll();
    CHECK_U64(g_writes, 1U);
    CHECK_U64(g_hw_sec, TEST_BASE_SEC + 100U);
}

static void case_seed_retries(void)
{
    setup();
    mock_read_fault = 2U;
    CHECK(gaokun_rtc_init() == 0);
    mock_read_fault = 0U;
    for (uint32_t i = 0U; i < 4U; i++) {
        gaokun_rtc_poll();
    }
    CHECK_U64(g_trusted, 0U);
    CHECK_U64(g_clock_seeds, 0U);
    gaokun_rtc_poll();
    CHECK_U64(g_trusted, 1U);
    CHECK_U64(g_clock_seeds, 1U);
    CHECK_U64(mock_get_clock_seconds(NULL), TEST_BASE_SEC + 1U);
}

static void case_periodic_sync(void)
{
    uint32_t reads;

    /* Both keeping time: the two-minute re-read writes nothing. */
    setup();
    CHECK(gaokun_rtc_init() == 1);
    reads = g_reads;
    for (uint32_t i = 0U; i < 59U; i++) {
        clock_advance(2U);
        gaokun_rtc_poll();
    }
    CHECK_U64(g_reads, reads);
    CHECK_U64(g_writes, 0U);
    clock_advance(2U);
    gaokun_rtc_poll();
    CHECK(g_reads > reads);
    CHECK_U64(g_writes, 0U);
    CHECK(strcmp(g_failure, "ready") == 0);

    /* A small disagreement stays inside the drift window. */
    setup();
    CHECK(gaokun_rtc_init() == 1);
    kernel_advance(GAOKUN_RTC_DRIFT_SEC - 1U);
    for (uint32_t i = 0U; i < GAOKUN_RTC_SYNC_POLLS; i++) {
        gaokun_rtc_poll();
    }
    CHECK_U64(g_writes, 0U);

    /* Beyond it the stored offset follows the published clock. */
    setup();
    CHECK(gaokun_rtc_init() == 1);
    for (uint32_t i = 0U; i < 59U; i++) {
        kernel_advance(2U);
        gaokun_rtc_poll();
    }
    CHECK_U64(g_writes, 0U);
    kernel_advance(2U);
    gaokun_rtc_poll();
    CHECK_U64(g_writes, 1U);
    CHECK_U64(g_hw_sec, TEST_BASE_SEC + 121U);
}

static void case_transient_read_failure(void)
{
    setup();
    CHECK(gaokun_rtc_init() == 1);
    mock_read_fault = 2U;
    gaokun_rtc_poll();
    CHECK(!g_force_sync);
    for (uint32_t i = 1U; i < GAOKUN_RTC_SYNC_POLLS; i++) {
        gaokun_rtc_poll();
    }
    CHECK(g_force_sync); /* the periodic sync at poll 60 failed */
    mock_read_fault = 0U;
    for (uint32_t i = 0U; i < GAOKUN_RTC_RETRY_POLLS; i++) {
        gaokun_rtc_poll();
    }
    CHECK(!g_force_sync);
    CHECK(strcmp(g_failure, "ready") == 0);
    /* Retried as a forced sync: the unchanged offset is rewritten as is. */
    CHECK_U64(g_writes, 1U);
    CHECK_U64(g_offset, TEST_BASE_SEC - 100000U);
}

static void case_report_is_safe(void)
{
    char buf[512];

    setup();
    CHECK(gaokun_rtc_init() == 1);
    gaokun_rtc_dump();
    for (unsigned line = 0U; line < 2U; line++) {
        memset(buf, 'x', sizeof(buf));
        gaokun_rtc_report(line, buf, sizeof(buf));
        CHECK(buf[0] != '\0' && buf[0] != 'x');
        CHECK(strchr(buf, '\n') == NULL);
        CHECK(strlen(buf) < sizeof(buf));
    }
    CHECK(strstr(buf, "unix=1700000001") != NULL);
    gaokun_rtc_report(0U, buf, sizeof(buf));
    CHECK(strstr(buf, "stage=ready") != NULL);
    /* An unknown line, a zero-size buffer and NULL are all no-ops. */
    gaokun_rtc_report(2U, buf, sizeof(buf));
    CHECK(buf[0] == '\0');
    gaokun_rtc_report(0U, buf, 0U);
    gaokun_rtc_report(1U, NULL, sizeof(buf));
    /* A short buffer is still NUL-terminated. */
    gaokun_rtc_report(1U, buf, 10U);
    CHECK(strlen(buf) == 9U);
    mock_read_fault = 2U;
    gaokun_rtc_dump();
}

int main(void)
{
    printf("running suite: gaokun_rtc\n");
    case_unbound_core_is_inert();
    case_seed();
    case_set_initializes_unset_offset();
    case_explicit_set();
    case_invalid_set();
    case_disabled_or_stopped();
    case_discovery_rejects_bad_maps();
    case_rtc_foreign_owner_read();
    case_failure_diagnostics();
    case_read_failures_and_unset_offset();
    case_rollover_safe_read();
    case_write_failure();
    case_clock_only_and_retry();
    case_seed_retries();
    case_periodic_sync();
    case_transient_read_failure();
    case_report_is_safe();
    printf("gaokun_rtc: %u checks, %u failures\n", mock_checks, mock_failures);
    if (mock_failures != 0U) {
        printf("suite gaokun_rtc: FAILED\n");
        return 1;
    }
    printf("suite gaokun_rtc: all cases passed\n");
    return 0;
}
