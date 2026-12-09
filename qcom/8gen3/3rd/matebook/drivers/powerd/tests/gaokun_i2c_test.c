/* Host test for the open-drain I2C master at the wire level. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../gaokun_i2c.h"

static unsigned errors;
#define CHECK(x) do { if (!(x)) { printf("FAIL %d: %s\n", __LINE__, #x); errors++; } } while (0)
typedef struct fake {
	int lines[2], input[128], rising[256];
	unsigned input_count, consumed, rises, starts, stops, stretches, slow_us;
	int stuck, frozen_clock;
	uint64_t clock;
} fake_s;
static void release(void *ctx, unsigned pin, int v)
{
	fake_s *f = ctx; CHECK(pin < 2 && (v == 0 || v == 1));
	if (pin == GAOKUN_SDA && f->lines[GAOKUN_SCL] && v != f->lines[pin]) {
		if (v) f->stops++; else f->starts++;
	}
	if (pin == GAOKUN_SCL && !f->lines[pin] && v) {
		CHECK(f->rises < 256); f->rising[f->rises++] = f->lines[GAOKUN_SDA];
	}
	f->lines[pin] = v;
}
static int level(void *ctx, unsigned pin)
{
	fake_s *f = ctx;
	if (pin == GAOKUN_SCL) {
		if (f->stuck) return 0;
		if (f->stretches) { f->stretches--; return 0; }
		return 1;
	}
	CHECK(f->consumed < f->input_count);
	return f->consumed < f->input_count ? f->input[f->consumed++] : 1;
}
static uint64_t now(void *ctx) { return ((fake_s *)ctx)->clock; }
static void delay(void *ctx, unsigned us)
{
	fake_s *f = ctx;
	if (!f->frozen_clock) f->clock += (us + f->slow_us) * 1000ULL;
}
static void setup(fake_s *f)
{
	memset(f, 0, sizeof(*f)); f->lines[0] = f->lines[1] = 1;
	f->input[f->input_count++] = 1; /* bus free */
	for (unsigned i = 0; i < 6; i++) f->input[f->input_count++] = 0; /* ACK */
	const uint8_t response[] = {0, 0xff, 63};
	for (unsigned i = 0; i < 3; i++)
		for (unsigned bit = 0; bit < 8; bit++)
			f->input[f->input_count++] = !!(response[i] & (0x80U >> bit));
}
static uint8_t sent(fake_s *f, unsigned at)
{
	uint8_t v = 0;
	for (unsigned i = 0; i < 8; i++) v = (uint8_t)((v << 1) | f->rising[at + i]);
	return v;
}
int main(void)
{
	fake_s f; setup(&f);
	gaokun_i2c_s bus = { .ctx = &f, .release = release, .level = level,
		.now_ns = now, .delay_us = delay };
	const uint8_t tx[] = {2, 0x80, 1, 0x90}; uint8_t rx[3];
	f.stretches = 10; /* A bounded stretch must still complete correctly. */
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) == 0);
	CHECK(rx[0] == 0 && rx[1] == 0xff && rx[2] == 63);
	CHECK(f.starts == 2 && f.stops == 1 && f.consumed == f.input_count);
	CHECK(f.rises == 83 && sent(&f, 0) == 0x70 && sent(&f, 46) == 0x71);
	for (unsigned i = 0; i < 4; i++) CHECK(sent(&f, (i + 1) * 9) == tx[i]);
	CHECK(f.rising[63] == 0 && f.rising[72] == 0 && f.rising[81] == 1);
	CHECK(f.lines[0] && f.lines[1] && f.clock < 50000000ULL);
	/* NACK at each address/data phase must stop immediately and release pads. */
	for (unsigned i = 1; i <= 6; i++) {
		setup(&f); f.input[i] = 1;
		CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) == GAOKUN_I2C_NACK);
		CHECK(f.stops == 1 && f.lines[0] && f.lines[1] && f.consumed == i + 1);
	}
	setup(&f); f.input[0] = 0; /* busy SDA: don't generate a STOP */
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) == GAOKUN_I2C_BUSY && f.starts == 0 && f.stops == 0);
	setup(&f); f.stuck = 1;
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) == GAOKUN_I2C_TIMEOUT);
	CHECK(f.clock <= 25010000ULL && f.lines[0] && f.lines[1]);
	setup(&f); f.stuck = f.frozen_clock = 1;
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) != 0); /* iteration cap */
	setup(&f); f.slow_us = 1000; /* scheduling delays exhaust whole-transfer budget */
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 3) != 0);
	CHECK(f.clock < 110000000ULL && f.lines[0] && f.lines[1]);
	setup(&f);
	CHECK(gaokun_i2c_transfer(&bus, 0x80, tx, 4, rx, 3) != 0 && !f.rises);
	/* Argument checks never touch the wires. */
	CHECK(gaokun_i2c_transfer(&bus, 0x38, NULL, 4, rx, 3) == GAOKUN_I2C_INVALID);
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 9, rx, 3) == GAOKUN_I2C_INVALID);
	CHECK(gaokun_i2c_transfer(&bus, 0x38, tx, 4, rx, 33) == GAOKUN_I2C_INVALID);
	CHECK(gaokun_i2c_transfer(NULL, 0x38, tx, 4, rx, 3) == GAOKUN_I2C_INVALID);
	CHECK(!f.rises);
	printf("Gaokun GPIO I2C wire/timeout: %s\n", errors ? "FAILED" : "passed");
	return errors ? 1 : 0;
}
