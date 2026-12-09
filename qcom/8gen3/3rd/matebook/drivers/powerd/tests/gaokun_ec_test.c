/* Host test for the EC battery protocol, the sampler cache and the
 * /dev/power0 bytes. */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../gaokun_ec.h"
#include "../gaokun_power.h"

static unsigned errors, calls, delays, fail_at, status_error_at, init_calls, logs;
static uint8_t regs[256];
static int change_adapter, change_state, prepare_fail, open_fail, fail_all;
static uint64_t clock_ns;
static char last_log[512];
#define NSEC_PER_SEC 1000000000ULL
#define CHECK(x) do { if (!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); errors++; } } while (0)

/* Stub of <ewoksys/kernel_tic.h>: a monotonic clock the test moves. */
int32_t kernel_tic_nsec(uint64_t *nsec)
{
	*nsec = clock_ns;
	return 0;
}

/* Stub of <ewoksys/klog.h>: keeps the last line for the checks. */
void slog(const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	(void)vsnprintf(last_log, sizeof(last_log), format, ap);
	va_end(ap);
	logs++;
}

static int exchange(void *ctx, const uint8_t *tx, size_t n, uint8_t *rx, size_t r)
{
	(void)ctx; calls++;
	CHECK(n == 4 && tx[0] == 2 && tx[2] == 1);
	/* fail_at fails the n-th transfer, fail_all every one (calls spans
	 * polls). */
	if (fail_all || calls == fail_at) return -1;
	memset(rx, 0, r);
	rx[0] = calls == status_error_at ? 0x81 : 0;
	rx[1] = 0xff; /* Unreliable length must not be trusted. */
	if (tx[1] == 0xb2) {
		CHECK(tx[3] == 0x90 && r == 2); init_calls++;
	} else {
		CHECK(tx[1] == 0x80 && r == 3);
		rx[2] = regs[tx[3]];
		if (calls == 17 && change_adapter) rx[2] ^= 1;
		if (calls == 18 && change_state) rx[2] ^= 1;
	}
	return 0;
}
static void pause_us(void *ctx, unsigned us)
{
	(void)ctx; CHECK(us == 2500U); delays++; clock_ns += us * 1000ULL;
}
/* Board transport mocks: gaokun_ec_hw.c is not linked into this test. */
int gaokun_ec_hw_open(gaokun_ec_s *e)
{
	if (open_fail) return -1;
	e->transfer = exchange; e->delay_us = pause_us; return 0;
}
int gaokun_ec_hw_prepare_battery(gaokun_ec_s *e) { (void)e; return prepare_fail ? -1 : 0; }
static void word(unsigned reg, uint16_t v) { regs[reg] = (uint8_t)v; regs[reg + 1] = (uint8_t)(v >> 8); }
static void reset(void)
{
	memset(regs, 0, sizeof(regs));
	regs[0x81] = 2; regs[0x82] = 1;
	word(0x90, 63); word(0x92, 7700); word(0x9a, (uint16_t)-420);
	calls = delays = fail_at = status_error_at = init_calls = logs = 0;
	change_adapter = change_state = prepare_fail = open_fail = fail_all = 0;
	clock_ns = NSEC_PER_SEC;
	last_log[0] = '\0';
}

static void case_protocol(void)
{
	gaokun_ec_s e = { .transfer = exchange, .delay_us = pause_us };
	power_status_s s;

	reset(); CHECK(gaokun_ec_sample(&e, &s) == 0);
	CHECK(s.ready == 1 && s.battery_present && !s.ac_online && !s.charging);
	CHECK(s.charge_state == POWER_CHARGE_STATE_DISCHARGING);
	CHECK(s.capacity_percent == 63 && s.voltage_mv == 7700 && s.current_ma == -420);
	CHECK(s.chrg_sts == 1 && s.sys_sts == 2);
	CHECK(calls == 18 && delays == calls);
	regs[0x81] = 3; regs[0x82] = 2; word(0x9a, 1234);
	CHECK(gaokun_ec_sample(&e, &s) == 0 && s.charging && s.ac_online && s.current_ma == 1234);
	regs[0x82] = 8; word(0x90, 100);
	CHECK(gaokun_ec_sample(&e, &s) == 0 && !s.charging && s.charge_state == POWER_CHARGE_STATE_FULL);
	regs[0x82] = 0;
	CHECK(gaokun_ec_sample(&e, &s) == 0 && s.charge_state == POWER_CHARGE_STATE_NOT_CHARGING);
	regs[0x82] = 3;
	CHECK(gaokun_ec_sample(&e, &s) == 0 && s.charge_state == POWER_CHARGE_STATE_UNKNOWN && !s.charging);
	regs[0x81] = 2; regs[0x82] = 5; word(0x90, 0); word(0x9a, 0x8000);
	CHECK(gaokun_ec_sample(&e, &s) == 0 && s.capacity_percent == 0 && s.current_ma == -32768);
	CHECK(s.charge_state == POWER_CHARGE_STATE_DISCHARGING && s.chrg_sts == 5);
	regs[0x82] = 2;
	CHECK(gaokun_ec_sample(&e, &s) == 0 && !s.charging && s.charge_state == POWER_CHARGE_STATE_UNKNOWN);
	reset(); regs[0x81] = 1;
	CHECK(gaokun_ec_sample(&e, &s) == 0 && s.ready && !s.battery_present && s.ac_online);
	CHECK(calls == 1 && s.capacity_percent == 0);
	/* Any partial transport failure or EC error invalidates the whole sample. */
	for (unsigned i = 1; i <= 18; i++) {
		reset(); fail_at = i; memset(&s, 0xa5, sizeof(s));
		CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready && s.capacity_percent == 0);
		CHECK(calls == i && delays == calls);
		reset(); status_error_at = i;
		CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	}
	reset(); change_adapter = 1; CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); change_state = 1; CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); word(0x90, 101); CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	/* Plausibility bounds are inclusive at both ends: 2500..20000 mV. */
	reset(); word(0x92, 2499); CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); word(0x92, 2500); CHECK(gaokun_ec_sample(&e, &s) == 0 && s.voltage_mv == 2500);
	reset(); word(0x92, 20000); CHECK(gaokun_ec_sample(&e, &s) == 0 && s.voltage_mv == 20000);
	reset(); word(0x92, 20001); CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); word(0x92, 0); CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); word(0x92, 65535); CHECK(gaokun_ec_sample(&e, &s) != 0 && !s.ready);
	reset(); word(0x90, 100); word(0x92, 20000); CHECK(gaokun_ec_sample(&e, &s) == 0 && s.ready);
	reset(); CHECK(gaokun_ec_battery_init(&e) == 0 && init_calls == 1 && delays == 1);
	CHECK(gaokun_ec_sample(NULL, &s) != 0 && !s.ready);
	CHECK(gaokun_ec_sample(&e, NULL) != 0);
	/* The failing request stays in the EC handle for the rate-limited log. */
	reset(); fail_at = 4;
	CHECK(gaokun_ec_sample(&e, &s) != 0);
	CHECK(e.transport_error == -1 && e.command == 0x80 && e.reg == 0x91 && e.status == 0xff);
	reset(); status_error_at = 5;
	CHECK(gaokun_ec_sample(&e, &s) != 0);
	CHECK(e.transport_error == 0 && e.command == 0x80 && e.reg == 0x92 && e.status == 0x81);
	CHECK(strcmp(power_charge_state_name(POWER_CHARGE_STATE_CHARGING), "charging") == 0);
	CHECK(strcmp(power_charge_state_name(POWER_CHARGE_STATE_FULL), "full") == 0);
	CHECK(strcmp(power_charge_state_name(9), "unknown") == 0);
}

/* Readers see the cache only: no transfer, no stale percentage. */
static void case_cache_and_reads(void)
{
	power_status_s s;
	uint8_t bytes[4];
	unsigned before;

	reset();
	memset(bytes, 0xa5, sizeof(bytes));
	CHECK(gaokun_power_battery_bytes(bytes, sizeof(bytes)) == 3 && calls == 0);
	CHECK(bytes[0] == 0 && bytes[1] == 0 && bytes[2] == 0 && bytes[3] == 0xa5);
	gaokun_power_status_copy(&s);
	CHECK(!s.ready && calls == 0);

	gaokun_power_poll(); before = calls;
	CHECK(logs == 1 && strstr(last_log, "cap=63%") != NULL);
	gaokun_power_status_copy(&s);
	CHECK(s.ready && s.capacity_percent == 63 && s.current_ma == -420 && calls == before);
	CHECK(gaokun_power_battery_bytes(bytes, sizeof(bytes)) == 3);
	CHECK(bytes[0] == 1 && bytes[1] == 0 && bytes[2] == 63 && bytes[3] == 0xa5);
	/* A short buffer is honoured, never overrun. */
	memset(bytes, 0xa5, sizeof(bytes));
	CHECK(gaokun_power_battery_bytes(bytes, 1) == 1 && bytes[0] == 1 && bytes[1] == 0xa5);
	CHECK(gaokun_power_battery_bytes(bytes, 2) == 2 && bytes[1] == 0 && bytes[2] == 0xa5);
	CHECK(gaokun_power_battery_bytes(bytes, 0) == 0 && bytes[0] == 1);
	CHECK(gaokun_power_battery_bytes(NULL, 3) == 0);
	CHECK(calls == before);

	/* An unchanged sample is silent; an adapter or charge transition is logged. */
	gaokun_power_poll(); CHECK(logs == 1);
	regs[0x81] = 3; regs[0x82] = 2; word(0x9a, 1234);
	gaokun_power_poll();
	CHECK(logs == 2 && strstr(last_log, "ac=1 state=charging") != NULL);
	gaokun_power_status_copy(&s);
	CHECK(s.ready && s.charging && s.ac_online && s.current_ma == 1234);
	CHECK(gaokun_power_battery_bytes(bytes, sizeof(bytes)) == 3);
	CHECK(bytes[0] == 1 && bytes[1] == 1 && bytes[2] == 63);
	before = calls;

	/* Past six seconds the sample is unavailable, protocol bytes
	 * included. */
	clock_ns += 6ULL * NSEC_PER_SEC + 1ULL;
	gaokun_power_status_copy(&s);
	CHECK(!s.ready && calls == before);
	CHECK(gaokun_power_battery_bytes(bytes, sizeof(bytes)) == 3);
	CHECK(bytes[0] == 0 && bytes[1] == 0 && bytes[2] == 0);
	clock_ns -= 2ULL; /* back inside the window: the sample is itself again */
	gaokun_power_status_copy(&s);
	CHECK(s.ready && s.charging && s.capacity_percent == 63);

	prepare_fail = 1; gaokun_power_poll();
	gaokun_power_status_copy(&s);
	CHECK(!s.ready && s.capacity_percent == 0 && !s.charging && !s.battery_present);
	prepare_fail = 0; gaokun_power_poll();
	gaokun_power_status_copy(&s);
	CHECK(s.ready && s.charging && s.capacity_percent == 63);
}

/* Failures log the first three times, then on powers of two; recovery and
 * state changes once. */
static void case_failure_logging(void)
{
	/* Lines logged per consecutive failure: 1, 2, 3, 4, then only at 8
	 * and 16. */
	static const unsigned want_logs[16] = {
		1U, 2U, 3U, 4U, 4U, 4U, 4U, 5U, 5U, 5U, 5U, 5U, 5U, 5U, 5U, 6U
	};

	reset(); fail_all = 1; logs = 0;
	gaokun_power_poll();
	CHECK(strstr(last_log, "EC sample unavailable (1) cmd=80 reg=81 io=-1 status=ff") != NULL);
	for (unsigned i = 1U; i < 16U; i++) {
		gaokun_power_poll();
		CHECK(logs == want_logs[i]);
	}
	fail_all = 0;
	gaokun_power_poll();
	CHECK(logs == 7U && strstr(last_log, "cap=63%") != NULL);
	gaokun_power_poll(); CHECK(logs == 7U);
	/* The failure counter restarted, so the next outage logs from 1 again. */
	fail_all = 1;
	gaokun_power_poll();
	CHECK(logs == 8U && strstr(last_log, "unavailable (1) ") != NULL);
	gaokun_power_poll();
	CHECK(logs == 9U && strstr(last_log, "unavailable (2) ") != NULL);

	/* A transport that cannot be opened has its own line and no wire fields. */
	reset(); open_fail = 1; logs = 0;
	gaokun_power_poll();
	CHECK(logs == 1 && strstr(last_log, "TLMM not mapped") != NULL && calls == 0);
	power_status_s s;
	gaokun_power_status_copy(&s);
	CHECK(!s.ready && !s.battery_present && s.capacity_percent == 0);
}

static void case_report(void)
{
	char text[384];

	reset(); gaokun_power_poll();
	gaokun_power_report(text, sizeof(text));
	CHECK(strstr(text, "battery=yes ac=no charging=no capacity=63% state=discharging") != NULL);
	CHECK(strstr(text, "voltage=7.700V current=-420mA") != NULL);
	CHECK(strstr(text, "ec: polls=") != NULL);
	CHECK(strstr(text, " failures=0 last cmd=80 reg=82 io=0 status=00") != NULL);

	reset(); regs[0x81] = 1; gaokun_power_poll();
	gaokun_power_report(text, sizeof(text));
	CHECK(strstr(text, "battery=no ac=yes") != NULL);

	reset(); fail_all = 1; gaokun_power_poll();
	gaokun_power_report(text, sizeof(text));
	CHECK(strstr(text, "battery=unknown (no EC sample; read=[0,0,0])") != NULL);
	CHECK(strstr(text, "io=-1 status=ff") != NULL);

	reset(); gaokun_power_poll(); clock_ns += 7ULL * NSEC_PER_SEC;
	gaokun_power_report(text, sizeof(text));
	CHECK(strstr(text, "battery=unknown (last sample older than 6 s)") != NULL);

	/* Guards and truncation keep the buffer a string. */
	gaokun_power_report(text, 0U);
	gaokun_power_report(NULL, sizeof(text));
	memset(text, 'x', sizeof(text));
	gaokun_power_report(text, 8U);
	CHECK(strlen(text) == 7U);
}

int main(void)
{
	case_protocol();
	case_cache_and_reads();
	case_failure_logging();
	case_report();
	printf("Gaokun EC protocol/cache/reads: %s\n", errors ? "FAILED" : "passed");
	return errors ? 1 : 0;
}
