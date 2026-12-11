/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_POWER_H
#define GAOKUN_POWER_H

#include "gaokun_ec.h"

/* Older than this reads as unavailable, never as a fresh percentage. */
#define GAOKUN_POWER_STALE_NS 6000000000ULL

/* One EC sample into the cache; all I2C of the daemon lives here. */
void gaokun_power_poll(void);

/* Last sample, ready cleared when stale or failed; never touches the EC. */
void gaokun_power_status_copy(power_status_s *out);

/* /dev/power0 bytes: present, charging, capacity percent. Returns their
 * count. */
unsigned gaokun_power_battery_bytes(uint8_t *buf, unsigned size);

/* Battery line + EC diagnostics as a NUL-terminated report in buf. */
void gaokun_power_report(char *buf, unsigned size);

#endif
