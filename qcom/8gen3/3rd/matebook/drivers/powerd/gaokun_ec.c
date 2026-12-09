/* SPDX-License-Identifier: GPL-2.0-only */
/* Register and protocol definitions from Linux huawei-gaokun-{ec,battery},
 * (C) 2024-2025 Pengyu Luo. */
#include <string.h>

#include "gaokun_ec.h"

static int request(gaokun_ec_s *ec, const uint8_t *tx, size_t tx_len,
	uint8_t *rx, size_t rx_len)
{
	if (!ec || !ec->transfer || !ec->delay_us) return -1;
	int rc = ec->transfer(ec->ctx, tx, tx_len, rx, rx_len);
	ec->transport_error = rc;
	ec->command = tx[1];
	ec->reg = tx[3];
	ec->status = rc ? 0xffU : rx[0];
	/* The response length is unreliable; each command fixes its RX
	 * size. Keep the ACPI/Linux 2 ms break after a failure too. */
	ec->delay_us(ec->ctx, 2500U);
	return rc || rx[0] ? -1 : 0;
}
static int read_byte(gaokun_ec_s *ec, uint8_t reg, uint8_t *value)
{
	const uint8_t tx[] = { 0x02, 0x80, 0x01, reg };
	uint8_t rx[3] = {0};
	if (request(ec, tx, sizeof(tx), rx, sizeof(rx))) return -1;
	*value = rx[2];
	return 0;
}
static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
int gaokun_ec_battery_init(gaokun_ec_s *ec)
{
	const uint8_t tx[] = { 0x02, 0xb2, 0x01, 0x90 };
	uint8_t rx[2] = {0};
	return request(ec, tx, sizeof(tx), rx, sizeof(rx));
}
int gaokun_ec_sample(gaokun_ec_s *ec, power_status_s *out)
{
	uint8_t adapter, state, final_adapter, final_state, raw[14];
	power_status_s s = {0};
	if (!out) return -1;
	/* Fail closed: no partial reading or previous percentage is returned. */
	memset(out, 0, sizeof(*out));
	if (read_byte(ec, 0x81, &adapter)) return -1;
	s.battery_present = !!(adapter & 2U);
	s.ac_online = !!(adapter & 1U);
	s.sys_sts = adapter;
	if (!s.battery_present) {
		s.ready = 1U;
		s.charge_state = POWER_CHARGE_STATE_UNKNOWN;
		*out = s;
		return 0;
	}
	if (read_byte(ec, 0x82, &state)) return -1;
	for (unsigned i = 0; i < sizeof(raw); i++)
		if (read_byte(ec, (uint8_t)(0x90U + i), &raw[i])) return -1;
	/* A transition during the byte-wise read must not publish a mixed
	 * state. */
	if (read_byte(ec, 0x81, &final_adapter) || read_byte(ec, 0x82, &final_state) ||
	    adapter != final_adapter || state != final_state) return -1;
	s.capacity_percent = le16(raw);
	s.voltage_mv = le16(raw + 2);
	if (s.capacity_percent > 100U || s.voltage_mv < 2500U ||
	    s.voltage_mv > 20000U) return -1;
	uint16_t current = le16(raw + 10);
	s.current_ma = current < 0x8000U ? (int32_t)current : (int32_t)current - 65536;
	s.chrg_sts = state;
	/* Critical is a battery-level flag, not a charger fault. */
	switch (state & 0x0bU) {
	case 1: s.charge_state = POWER_CHARGE_STATE_DISCHARGING; break;
	case 2:
		if (s.ac_online) {
			s.charge_state = POWER_CHARGE_STATE_CHARGING;
			s.charging = 1U;
		}
		break;
	case 8: s.charge_state = POWER_CHARGE_STATE_FULL; break;
	case 0:
		if (s.ac_online) s.charge_state = POWER_CHARGE_STATE_NOT_CHARGING;
		break;
	default: break;
	}
	s.ready = 1U;
	*out = s;
	return 0;
}
