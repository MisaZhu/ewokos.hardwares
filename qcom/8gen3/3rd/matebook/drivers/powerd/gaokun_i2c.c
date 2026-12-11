/* SPDX-License-Identifier: GPL-2.0-only */
/* Open-drain I2C on the EC pads; no GENI engine is used. */
#include "gaokun_i2c.h"

#define XFER_NS 100000000ULL
#define STRETCH_NS 25000000ULL
#define HALF_US 3U

static void delay(gaokun_i2c_s *b) { b->delay_us(b->ctx, HALF_US); }
static void line(gaokun_i2c_s *b, unsigned pin, int released)
{
	b->release(b->ctx, pin, released);
}
static int clock_high(gaokun_i2c_s *b, uint64_t deadline)
{
	uint64_t start = b->now_ns(b->ctx);
	line(b, GAOKUN_SCL, 1);
	/* The iteration limit also bounds a broken/non-advancing time source. */
	for (unsigned i = 0; i < 10000U; i++) {
		uint64_t now = b->now_ns(b->ctx);
		if (now >= deadline || now - start >= STRETCH_NS) return -1;
		if (b->level(b->ctx, GAOKUN_SCL)) return 0;
		delay(b);
	}
	return -1;
}
static int start(gaokun_i2c_s *b, uint64_t deadline, int repeated)
{
	line(b, GAOKUN_SDA, 1); delay(b);
	if (clock_high(b, deadline)) return -1;
	delay(b);
	if (!repeated && !b->level(b->ctx, GAOKUN_SDA)) return GAOKUN_I2C_BUSY;
	line(b, GAOKUN_SDA, 0); delay(b);
	line(b, GAOKUN_SCL, 0);
	return 0;
}
static int stop(gaokun_i2c_s *b)
{
	line(b, GAOKUN_SCL, 0);
	line(b, GAOKUN_SDA, 0); delay(b);
	/* Cleanup gets its own short budget after an expired transaction. */
	int rc = clock_high(b, b->now_ns(b->ctx) + STRETCH_NS);
	delay(b); line(b, GAOKUN_SDA, 1); delay(b);
	line(b, GAOKUN_SCL, 1);
	return rc;
}
static int put_bit(gaokun_i2c_s *b, int value, uint64_t deadline)
{
	line(b, GAOKUN_SDA, value); delay(b);
	if (clock_high(b, deadline)) return -1;
	delay(b); line(b, GAOKUN_SCL, 0);
	return 0;
}
static int get_bit(gaokun_i2c_s *b, uint64_t deadline)
{
	line(b, GAOKUN_SDA, 1); delay(b);
	if (clock_high(b, deadline)) return -1;
	delay(b);
	int value = b->level(b->ctx, GAOKUN_SDA);
	line(b, GAOKUN_SCL, 0);
	return value;
}
static int put_byte(gaokun_i2c_s *b, uint8_t v, uint64_t deadline)
{
	for (unsigned i = 0; i < 8; i++)
		if (put_bit(b, !!(v & (0x80U >> i)), deadline)) return -1;
	int ack = get_bit(b, deadline);
	return ack < 0 ? ack : (ack == 0 ? 0 : GAOKUN_I2C_NACK);
}
static int get_byte(gaokun_i2c_s *b, uint8_t *v, int last, uint64_t deadline)
{
	uint8_t value = 0;
	for (unsigned i = 0; i < 8; i++) {
		int bit = get_bit(b, deadline);
		if (bit < 0) return -1;
		value = (uint8_t)((value << 1) | bit);
	}
	if (put_bit(b, last, deadline)) return -1; /* ACK except final NACK */
	*v = value;
	return 0;
}
int gaokun_i2c_transfer(gaokun_i2c_s *b, uint8_t addr,
	const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len)
{
	if (!b || !b->release || !b->level || !b->now_ns || !b->delay_us ||
	    addr > 0x7fU || !tx || !rx || !tx_len || !rx_len ||
	    tx_len > 8U || rx_len > 32U) return GAOKUN_I2C_INVALID;
	uint64_t deadline = b->now_ns(b->ctx) + XFER_NS;
	int rc = start(b, deadline, 0);
	if (rc) {
		/* Another master or a stuck slave: release, never force
		 * clocks onto a low bus. */
		line(b, GAOKUN_SDA, 1); line(b, GAOKUN_SCL, 1);
		return rc;
	}
	rc = put_byte(b, (uint8_t)(addr << 1), deadline);
	if (rc) goto out;
	for (size_t i = 0; i < tx_len; i++)
		if ((rc = put_byte(b, tx[i], deadline)) != 0) goto out;
	rc = start(b, deadline, 1);
	if (rc) goto out;
	rc = put_byte(b, (uint8_t)((addr << 1) | 1U), deadline);
	if (rc) goto out;
	for (size_t i = 0; i < rx_len; i++)
		if ((rc = get_byte(b, &rx[i], i + 1U == rx_len, deadline)) != 0) goto out;
	rc = 0;
out:
	if (stop(b)) rc = -1;
	return rc;
}
