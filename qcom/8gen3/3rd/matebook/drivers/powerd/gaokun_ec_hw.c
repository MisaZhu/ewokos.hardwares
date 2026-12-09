/* SPDX-License-Identifier: GPL-2.0-only */
/* Board transport for the Huawei EC: open-drain GPIO I2C on the I2C15 pads. */
#include <stddef.h>
#include <stdint.h>
#include <unistd.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>

#include "gaokun_ec.h"
#include "gaokun_i2c.h"

#define TLMM_PA 0x0f100000ULL
/* TLMM slot; nothing else of the low MMIO window is mapped here. */
#define TLMM_VA 0x58200000ULL
#define TLMM_SIZE 0x00300000U
#define OE (1U << 9)
#define OUT (1U << 1)
/* Cap for one spin: a counter that stops must not hang the caller. */
#define EC_SPIN_MAX_ITERS 100000U
/* I2C15 = QUP1 SE7 in the board DTS. */
static const unsigned pins[] = { 36U, 37U }; /* SDA, SCL */
static int opened, battery_pending;

static uint32_t rd(unsigned pin, unsigned offset)
{
	return *(volatile uint32_t *)(uintptr_t)(TLMM_VA + pin * 0x1000U + offset);
}
static void wr(unsigned pin, unsigned offset, uint32_t value)
{
	*(volatile uint32_t *)(uintptr_t)(TLMM_VA + pin * 0x1000U + offset) = value;
	/* Complete device writes before the next pad transition/sample. */
	__asm__ volatile("dsb sy" ::: "memory");
}
static void release(void *ctx, unsigned line, int released)
{
	(void)ctx;
	unsigned pin = pins[line];
	if (released) wr(pin, 0, rd(pin, 0) & ~OE);
	else {
		wr(pin, 4, rd(pin, 4) & ~OUT);
		wr(pin, 0, rd(pin, 0) | OE);
	}
}
static int level(void *ctx, unsigned line)
{
	(void)ctx;
	return !!(rd(pins[line], 4) & 1U);
}
static uint64_t now_ns(void *ctx)
{
	uint64_t ns = 0U;
	(void)ctx;
	(void)kernel_tic_nsec(&ns);
	return ns;
}
static void delay_us(void *ctx, unsigned us)
{
	uint64_t start = 0U;
	(void)ctx;
	if (us >= 1000U) {
		usleep((useconds_t)us);
		return;
	}
	/* Sub-tick waits spin on the free-running counter. Without a
	 * readable one, or past the cap, sleep - late rather than short. */
	if (kernel_tic_fine_cnt(&start) != 0 ||
	    kernel_tic_spin_until(start, (uint64_t)us * 1000ULL, EC_SPIN_MAX_ITERS) != 0)
		usleep((useconds_t)us);
}
static gaokun_i2c_s bus = {
	.release = release, .level = level, .now_ns = now_ns, .delay_us = delay_us,
};
static int transfer(void *ctx, const uint8_t *tx, size_t tx_len,
	uint8_t *rx, size_t rx_len)
{
	(void)ctx;
	return gaokun_i2c_transfer(&bus, 0x38U, tx, tx_len, rx, rx_len);
}
static void gpio_output(unsigned pin, int high)
{
	uint32_t ctl = rd(pin, 0);
	wr(pin, 4, high ? rd(pin, 4) | OUT : rd(pin, 4) & ~OUT);
	ctl &= ~(0x0fU << 2);
	wr(pin, 0, ctl | OE);
}
static int map_tlmm(void)
{
	return syscall3(SYS_MEM_MAP, (ewokos_addr_t)TLMM_VA, (ewokos_addr_t)TLMM_PA,
	                (ewokos_addr_t)TLMM_SIZE) == (ewokos_addr_t)TLMM_VA ? 0 : -1;
}
int gaokun_ec_hw_open(gaokun_ec_s *ec)
{
	if (!ec) return -1;
	if (!opened) {
		if (map_tlmm() != 0) return -1;
		/* Never pulse the EC enable low while polling. */
		gpio_output(173U, 1);
		for (unsigned i = 0; i < 2; i++) {
			uint32_t ctl = rd(pins[i], 0);
			ctl &= ~((0x0fU << 2) | OE | 3U | (7U << 6));
			wr(pins[i], 0, ctl | 3U); /* GPIO, released, pull-up, 2 mA */
			wr(pins[i], 4, rd(pins[i], 4) & ~OUT);
		}
		battery_pending = !(rd(41U, 4) & 1U);
		/* The _STA sequence, only when initialization is due. */
		if (battery_pending) gpio_output(41U, 1);
		opened = 1;
		delay_us(NULL, 2500U);
	}
	ec->ctx = NULL;
	ec->transfer = transfer;
	ec->delay_us = delay_us;
	return 0;
}
int gaokun_ec_hw_prepare_battery(gaokun_ec_s *ec)
{
	if (!opened) return -1;
	/* Firmware/EC can lower the battery handshake again after an event. */
	if (!(rd(41U, 4) & 1U)) {
		gpio_output(41U, 1);
		battery_pending = 1;
	}
	if (!battery_pending) return 0;
	if (gaokun_ec_battery_init(ec)) return -1;
	battery_pending = 0;
	return 0;
}
