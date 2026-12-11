/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_EC_H
#define GAOKUN_EC_H

#include <stddef.h>
#include <stdint.h>

/* Charge state decoded from EC register 0x82. */
#define POWER_CHARGE_STATE_UNKNOWN 0U
#define POWER_CHARGE_STATE_DISCHARGING 1U
#define POWER_CHARGE_STATE_CHARGING 2U
#define POWER_CHARGE_STATE_FULL 3U
#define POWER_CHARGE_STATE_NOT_CHARGING 4U

typedef struct power_status {
	uint32_t ready;              /* 0 = no live sample, 1 = read from the EC */
	uint32_t battery_present;    /* 0 = no pack (or unknown) */
	uint32_t ac_online;          /* external power */
	uint32_t charging;           /* 1 = charge is actually flowing */
	uint32_t charge_state;       /* POWER_CHARGE_STATE_* */
	uint32_t capacity_percent;   /* 0..100, meaningful only when ready */
	uint32_t voltage_mv;         /* battery voltage */
	int32_t current_ma;          /* + into the battery, - out of it */
	/* Diagnostics, for the `status` reply: the raw EC bytes. */
	uint32_t chrg_sts;           /* EC register 0x82 */
	uint32_t sys_sts;            /* EC register 0x81 */
} power_status_s;

typedef struct gaokun_ec {
	void *ctx;
	int (*transfer)(void *, const uint8_t *, size_t, uint8_t *, size_t);
	void (*delay_us)(void *, unsigned);
	/* Last request, for rate-limited bring-up diagnostics. */
	int transport_error;
	uint8_t command, reg, status;
} gaokun_ec_s;

int gaokun_ec_battery_init(gaokun_ec_s *ec);
int gaokun_ec_sample(gaokun_ec_s *ec, power_status_s *out);
/* Board transport; init is idempotent and never resets an enabled EC. */
int gaokun_ec_hw_open(gaokun_ec_s *ec);
int gaokun_ec_hw_prepare_battery(gaokun_ec_s *ec);

static inline const char *power_charge_state_name(uint32_t state)
{
	switch (state) {
	case POWER_CHARGE_STATE_DISCHARGING: return "discharging";
	case POWER_CHARGE_STATE_CHARGING: return "charging";
	case POWER_CHARGE_STATE_FULL: return "full";
	case POWER_CHARGE_STATE_NOT_CHARGING: return "not-charging";
	default: return "unknown";
	}
}
#endif
