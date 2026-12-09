/* SPDX-License-Identifier: GPL-2.0-only */
#include <stdio.h>
#include <string.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>

#include "gaokun_ec.h"
#include "gaokun_power.h"

static gaokun_ec_s ec;
static power_status_s cached;
static uint64_t sampled_at;
static uint32_t failures;
static uint32_t polls;

static uint64_t mono_ns(void)
{
	uint64_t ns = 0U;

	(void)kernel_tic_nsec(&ns);
	return ns;
}

void gaokun_power_poll(void)
{
	power_status_s sample = {0};
	int wired = gaokun_ec_hw_open(&ec) == 0;
	int ok = wired;

	if (ok) ok = gaokun_ec_hw_prepare_battery(&ec) == 0;
	if (ok) ok = gaokun_ec_sample(&ec, &sample) == 0;
	polls++;
	if (!ok) {
		/* Never leave a previous percentage looking like a fresh reading. */
		sample = (power_status_s){0};
		if (failures != 0xffffffffU) failures++;
		if (failures <= 3U || (failures & (failures - 1U)) == 0U) {
			if (wired)
				slog("matebook-powerd: EC sample unavailable (%u) cmd=%02x reg=%02x io=%d status=%02x\n",
				     (unsigned)failures, (unsigned)ec.command,
				     (unsigned)ec.reg, ec.transport_error,
				     (unsigned)ec.status);
			else
				slog("matebook-powerd: EC transport unavailable (%u): TLMM not mapped\n",
				     (unsigned)failures);
		}
	} else {
		if (!cached.ready || failures || cached.ac_online != sample.ac_online ||
		    cached.charge_state != sample.charge_state)
			slog("matebook-powerd: present=%u ac=%u state=%s cap=%u%% mv=%u ma=%d\n",
			     (unsigned)sample.battery_present, (unsigned)sample.ac_online,
			     power_charge_state_name(sample.charge_state),
			     (unsigned)sample.capacity_percent,
			     (unsigned)sample.voltage_mv, (int)sample.current_ma);
		failures = 0;
	}
	cached = sample;
	sampled_at = mono_ns();
}

void gaokun_power_status_copy(power_status_s *out)
{
	if (!out) return;
	*out = cached;
	/* Also covers a stopped poller. */
	if (mono_ns() - sampled_at > GAOKUN_POWER_STALE_NS) out->ready = 0U;
}

/* byte0 = present, byte1 = charging, byte2 = capacity percent; an
 * unavailable sample reads [0,0,0]. */
unsigned gaokun_power_battery_bytes(uint8_t *buf, unsigned size)
{
	power_status_s s;
	uint8_t data[3];
	unsigned n;

	if (buf == NULL || size == 0U) {
		return 0U;
	}
	gaokun_power_status_copy(&s);
	data[0] = s.ready && s.battery_present ? 1U : 0U;
	data[1] = s.ready && s.charging ? 1U : 0U;
	data[2] = s.ready ? (uint8_t)s.capacity_percent : 0U;
	n = size < 3U ? size : 3U;
	memcpy(buf, data, n);
	return n;
}

/* Battery line plus the EC diagnostics, into a NUL-terminated buf. */
void gaokun_power_report(char *buf, unsigned size)
{
	power_status_s s;
	int off;

	if (buf == NULL || size == 0U) {
		return;
	}
	buf[0] = '\0';
	gaokun_power_status_copy(&s);
	if (s.ready && s.battery_present) {
		off = snprintf(buf, size,
			       "battery=yes ac=%s charging=%s capacity=%u%% state=%s "
			       "voltage=%u.%03uV current=%dmA\n",
			       s.ac_online ? "yes" : "no", s.charging ? "yes" : "no",
			       (unsigned)s.capacity_percent,
			       power_charge_state_name(s.charge_state),
			       (unsigned)(s.voltage_mv / 1000U),
			       (unsigned)(s.voltage_mv % 1000U), (int)s.current_ma);
	} else if (s.ready) {
		/* No pack: only the adapter byte was read. */
		off = snprintf(buf, size, "battery=no ac=%s\n",
			       s.ac_online ? "yes" : "no");
	} else if (cached.ready) {
		off = snprintf(buf, size,
			       "battery=unknown (last sample older than %u s)\n",
			       (unsigned)(GAOKUN_POWER_STALE_NS / 1000000000ULL));
	} else {
		off = snprintf(buf, size,
			       "battery=unknown (no EC sample; read=[0,0,0])\n");
	}
	if (off > 0 && (unsigned)off < size) {
		(void)snprintf(buf + off, size - (unsigned)off,
			       "ec: polls=%u failures=%u last cmd=%02x reg=%02x io=%d status=%02x\n",
			       (unsigned)polls, (unsigned)failures,
			       (unsigned)ec.command, (unsigned)ec.reg,
			       ec.transport_error, (unsigned)ec.status);
	}
}
