/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_I2C_H
#define GAOKUN_I2C_H
#include <stdint.h>
#include <stddef.h>

enum { GAOKUN_SDA, GAOKUN_SCL };
enum { GAOKUN_I2C_TIMEOUT = -1, GAOKUN_I2C_NACK = -2,
	GAOKUN_I2C_BUSY = -3, GAOKUN_I2C_INVALID = -4 };
typedef struct gaokun_i2c {
	void *ctx;
	/* released=1 means input/high impedance, never actively drive high. */
	void (*release)(void *ctx, unsigned line, int released);
	int (*level)(void *ctx, unsigned line);
	uint64_t (*now_ns)(void *ctx);
	void (*delay_us)(void *ctx, unsigned us);
} gaokun_i2c_s;

/* One write + repeated START + read, to a seven-bit address. */
int gaokun_i2c_transfer(gaokun_i2c_s *bus, uint8_t addr,
	const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len);
#endif
