/*
 * bsp_admac.c - Apple M4 (T8132) ADMAC TX channel driver (minimal polling).
 *
 * T8132 uses the "evolved" per-channel block layout with split TX/RX banks:
 * TX even channels at 0x8000 + (ch / 2) * 0x200.  Only the register setup
 * and cyclic TX descriptors needed for AOP-fed playback are implemented.
 */
#include <bsp/bsp_admac.h>
#include "m4_plat.h"
#include <ewoksys/kernel_tic.h>
#include <stdio.h>

#define ADMAC_PHYS 0x393800000ULL
#define ADMAC0_PHYS 0x393300000ULL
#define ADMAC_SIZE 0x34000u

#define REG_TX_START   0x0000u
#define REG_TX_STOP    0x0004u
#define REG_RX_START   0x0008u
#define REG_RX_STOP    0x000cu
#define REG_CTL        0x0010u
#define REG_TX_SRAM_SIZE 0x0094u
#define REG_RX_SRAM_SIZE 0x0098u
#define REG_DESC_WRITE(ch) (0x10000u + ((ch) / 2) * 4u + ((ch) & 1) * 0x4000u)

#define REG_CHAN_CTL(b)          1u
#define REG_CHAN_CTL_RST_RINGS   (1u << 0)
#define REG_CHAN_CONFIG_OFF      0x04u
#define REG_CHAN_BURST_OFF       0x30u
#define REG_CHAN_SRAM_CARVE_OFF  0x50u
#define REG_CHAN_FIFOCTL_OFF     0x54u
#define REG_CHAN_BUS_WIDTH_OFF   0x40u
#define REG_CHAN_ENABLE_OFF      0xa0u
#define REG_DESC_RING_OFF        0x70u
#define REG_REPORT_RING_OFF      0x74u
#define REG_DESC_RING_FULL       (1u << 9)
#define REG_RING_EMPTY           (1u << 8)
#define REG_REPORT_READ(ch) (0x10100u + ((ch) / 2) * 4u + ((ch) & 1) * 0x4000u)

#define T8132_CTL_VAL          0x18080001u
#define T8132_CHAN_CONFIG_VAL  0x029b0000u
#define T8132_CHAN_BURST_VAL   0x0302u
#define FLAG_DESC_NOTIFY       (1u << 16)

static volatile uint8_t* _admac;
static int _ready;
static volatile uint8_t* _admac0;
static int _ready0;

struct admac_tx_state {
    bool active;
    uint64_t buf_dva;
    uint32_t buf_len;
    uint32_t period_len;
    uint32_t submitted;
    int outstanding;
};
static struct admac_tx_state _tx[26];
static struct admac_tx_state _tx0[26];

static inline uint32_t rd(uint32_t off) {
    uint32_t v = *(volatile uint32_t*)(_admac + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}
static inline void wr(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_admac + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static uint32_t chan_base(int ch) {
    return (ch & 1 ? 0xc000u : 0x8000u) + (uint32_t)(ch / 2) * 0x200u;
}

int bsp_admac_init(void) {
    if (_ready)
        return 0;
    _admac = (volatile uint8_t*)m4_map_mmio(ADMAC_PHYS, ADMAC_SIZE);
    if (!_admac)
        return -1;
    _ready = 1;
    return 0;
}

static void write_desc(int ch, uint64_t addr, uint32_t len) {
    uint32_t r = REG_DESC_WRITE(ch);
    wr(r, (uint32_t)addr);
    wr(r, (uint32_t)(addr >> 32));
    wr(r, len);
    wr(r, FLAG_DESC_NOTIFY);
}

static int admac_start(int ch, int is_rx, uint64_t buf_dva, uint32_t buf_len,
        uint32_t period_len) {
    if (!_ready || ch < 0 || ch >= 26 || (((ch & 1) != 0) != (is_rx != 0)))
        return -1;
    if (!buf_len || !period_len || period_len > buf_len ||
        (buf_len % period_len) || (period_len % 16u))
        return -2;

    uint32_t b = chan_base(ch);
    printf("admac: %s ch%d sram size=%x base=%x buf_dva=%llx len=%x period=%x\n",
            is_rx ? "rx" : "tx", ch,
            rd(is_rx ? REG_RX_SRAM_SIZE : REG_TX_SRAM_SIZE), b,
            (unsigned long long)buf_dva, buf_len, period_len);

    wr(REG_CTL, T8132_CTL_VAL);

    /* Allocate one 2 KiB SRAM carving block per channel. */
    uint32_t block = is_rx ? 1u : (1u + (uint32_t)(ch / 2));
    uint32_t carveout = (0x800u << 16) | (block * 0x800u);
    wr(b + REG_CHAN_SRAM_CARVE_OFF, carveout);

    wr(b + 0x00, REG_CHAN_CTL_RST_RINGS);
    wr(b + 0x00, 0);
    wr(b + REG_CHAN_CONFIG_OFF, T8132_CHAN_CONFIG_VAL);
    wr(b + REG_CHAN_BURST_OFF, T8132_CHAN_BURST_VAL);
    wr(b + REG_CHAN_ENABLE_OFF, 3u);

    uint32_t bw = rd(b + REG_CHAN_BUS_WIDTH_OFF);
    bw = (bw & ~0xffu) | 0x22u; /* 32-bit words, 4 words per burst */
    wr(b + REG_CHAN_BUS_WIDTH_OFF, bw);
    wr(b + REG_CHAN_FIFOCTL_OFF, (0xC0u << 16) | 0x60u);

    wr(b + 0x10, 0x41u); /* clear descriptor-done and error */
    wr(b + 0x20, 0x00u); /* leave channel interrupts masked (polled) */

    uint32_t periods = buf_len / period_len;
    if (periods > 4)
        periods = 4;
    write_desc(ch, buf_dva, period_len);
    wr(is_rx ? REG_RX_START : REG_TX_START, 1u << (ch / 2));
    for (uint32_t i = 1; i < periods; i++)
        write_desc(ch, buf_dva + (uint64_t)i * period_len, period_len);

    struct admac_tx_state* st = &_tx[ch];
    st->active = true;
    st->buf_dva = buf_dva;
    st->buf_len = buf_len;
    st->period_len = period_len;
    st->submitted = periods * period_len;
    st->outstanding = (int)periods;
    return 0;
}

int bsp_admac_tx_start(int ch, uint64_t buf_dva, uint32_t buf_len, uint32_t period_len) {
    return admac_start(ch, 0, buf_dva, buf_len, period_len);
}

int bsp_admac_rx_start(int ch, uint64_t buf_dva, uint32_t buf_len, uint32_t period_len) {
    return admac_start(ch, 1, buf_dva, buf_len, period_len);
}

int bsp_admac_tx_service(int ch) {
    if (!_ready || ch < 0 || ch >= 26)
        return -1;
    struct admac_tx_state* st = &_tx[ch];
    if (!st->active)
        return 0;
    uint32_t b = chan_base(ch);
    int reports = 0;
    for (int i = 0; i < 4; i++) {
        uint32_t ring = rd(b + REG_REPORT_RING_OFF);
        if (ring & REG_RING_EMPTY)
            break;
        if (ring & (1u << 10)) {
            wr(b + REG_REPORT_RING_OFF, 1u << 10);
            if (ch & 1)
                bsp_admac_rx_stop(ch);
            else
                bsp_admac_tx_stop(ch);
            return -1;
        }
        uint32_t rr = REG_REPORT_READ(ch);
        (void)rd(rr);
        (void)rd(rr);
        (void)rd(rr);
        (void)rd(rr);
        reports++;
    }
    if (reports) {
        wr(b + 0x10, 0x41u);
        st->outstanding -= reports;
        if (st->outstanding < 0)
            st->outstanding = 0;
        while (st->outstanding < 4) {
            if (rd(b + REG_DESC_RING_OFF) & REG_DESC_RING_FULL)
                break;
            uint32_t off = st->submitted % st->buf_len;
            write_desc(ch, st->buf_dva + off, st->period_len);
            st->submitted += st->period_len;
            st->submitted %= 2 * st->buf_len;
            st->outstanding++;
        }
    } else {
        /* Refill if a prior service could not push all four descriptors. */
        while (st->outstanding < 4) {
            if (rd(b + REG_DESC_RING_OFF) & REG_DESC_RING_FULL)
                break;
            uint32_t off = st->submitted % st->buf_len;
            write_desc(ch, st->buf_dva + off, st->period_len);
            st->submitted += st->period_len;
            st->submitted %= 2 * st->buf_len;
            st->outstanding++;
        }
    }
    return reports;
}

static void admac_stop(int ch, int is_rx) {
    if (!_ready || ch < 0 || ch >= 26)
        return;
    _tx[ch].active = false;
    wr(is_rx ? REG_RX_STOP : REG_TX_STOP, 1u << (ch / 2));
    uint32_t bit = 1u << (ch / 2);
    uint32_t start_reg = is_rx ? REG_RX_START : REG_TX_START;
    uint64_t start = 0, now = 0;
    kernel_tic_nsec(&start);
    while (rd(start_reg) & bit) {
        kernel_tic_nsec(&now);
        if (now - start > 100000000ULL)
            break;
    }
}

void bsp_admac_tx_stop(int ch) {
    if ((ch & 1) == 0)
        admac_stop(ch, 0);
}

void bsp_admac_rx_stop(int ch) {
    if ((ch & 1) != 0)
        admac_stop(ch, 1);
}

uint32_t bsp_admac_tx_started_bits(void) {
    return _ready ? rd(REG_TX_START) : 0;
}

uint32_t bsp_admac_rx_started_bits(void) {
    return _ready ? rd(REG_RX_START) : 0;
}

uint32_t bsp_admac_chan_residue(int ch) {
    if (!_ready || ch < 0 || ch >= 26)
        return 0;
    return rd(chan_base(ch) + 0x64u);
}

/* ADMAC0 (base 0x393300000) is the LEAP/PDM microphone controller on
 * J604; the existing AOP speaker/jack path uses ADMAC1. */
static inline uint32_t rd0(uint32_t off) {
    uint32_t v = *(volatile uint32_t*)(_admac0 + off);
    __asm__ volatile("dsb sy" ::: "memory");
    return v;
}
static inline void wr0(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(_admac0 + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static void write_desc0(int ch, uint64_t addr, uint32_t len) {
    uint32_t r = REG_DESC_WRITE(ch);
    wr0(r, (uint32_t)addr);
    wr0(r, (uint32_t)(addr >> 32));
    wr0(r, len);
    wr0(r, FLAG_DESC_NOTIFY);
}
int bsp_admac0_init(void) {
    if (_ready0)
        return 0;
    _admac0 = (volatile uint8_t*)m4_map_mmio(ADMAC0_PHYS, ADMAC_SIZE);
    if (!_admac0)
        return -1;
    _ready0 = 1;
    return 0;
}
int bsp_admac0_rx_start(int ch, uint64_t buf_dva, uint32_t buf_len,
        uint32_t period_len) {
    if (!_ready0 && bsp_admac0_init() != 0)
        return -1;
    if (ch < 0 || ch >= 26 || (ch & 1) == 0)
        return -1;
    if (!buf_len || !period_len || period_len > buf_len ||
            (buf_len % period_len) || (period_len % 16u))
        return -2;
    uint32_t b = chan_base(ch);
    printf("admac0: rx ch%d base=%x buf_dva=%llx len=%x period=%x\n",
            ch, b, (unsigned long long)buf_dva, buf_len, period_len);
    wr0(REG_CTL, T8132_CTL_VAL);
    uint32_t block = 1u;
    uint32_t carveout = (0x800u << 16) | (block * 0x800u);
    wr0(b + REG_CHAN_SRAM_CARVE_OFF, carveout);
    wr0(b + 0x00, REG_CHAN_CTL_RST_RINGS);
    wr0(b + 0x00, 0);
    wr0(b + REG_CHAN_CONFIG_OFF, T8132_CHAN_CONFIG_VAL);
    wr0(b + REG_CHAN_BURST_OFF, T8132_CHAN_BURST_VAL);
    wr0(b + REG_CHAN_ENABLE_OFF, 3u);
    uint32_t bw = rd0(b + REG_CHAN_BUS_WIDTH_OFF);
    bw = (bw & ~0xffu) | 0x22u;
    wr0(b + REG_CHAN_BUS_WIDTH_OFF, bw);
    wr0(b + REG_CHAN_FIFOCTL_OFF, (0xC0u << 16) | 0x60u);
    wr0(b + 0x10, 0x41u);
    wr0(b + 0x20, 0x00u);
    uint32_t periods = buf_len / period_len;
    if (periods > 4)
        periods = 4;
    write_desc0(ch, buf_dva, period_len);
    wr0(REG_RX_START, 1u << (ch / 2));
    for (uint32_t i = 1; i < periods; i++)
        write_desc0(ch, buf_dva + (uint64_t)i * period_len, period_len);
    struct admac_tx_state* st = &_tx0[ch];
    st->active = true;
    st->buf_dva = buf_dva;
    st->buf_len = buf_len;
    st->period_len = period_len;
    st->submitted = periods * period_len;
    st->outstanding = (int)periods;
    return 0;
}
int bsp_admac0_rx_service(int ch) {
    if (!_ready0 || ch < 0 || ch >= 26)
        return -1;
    struct admac_tx_state* st = &_tx0[ch];
    if (!st->active)
        return 0;
    uint32_t b = chan_base(ch);
    int reports = 0;
    for (int i = 0; i < 4; i++) {
        uint32_t ring = rd0(b + REG_REPORT_RING_OFF);
        if (ring & REG_RING_EMPTY)
            break;
        if (ring & (1u << 10)) {
            wr0(b + REG_REPORT_RING_OFF, 1u << 10);
            bsp_admac0_rx_stop(ch);
            return -1;
        }
        uint32_t rr = REG_REPORT_READ(ch);
        (void)rd0(rr); (void)rd0(rr); (void)rd0(rr); (void)rd0(rr);
        reports++;
    }
    if (reports) {
        wr0(b + 0x10, 0x41u);
        st->outstanding -= reports;
        if (st->outstanding < 0)
            st->outstanding = 0;
    }
    while (st->outstanding < 4) {
        if (rd0(b + REG_DESC_RING_OFF) & REG_DESC_RING_FULL)
            break;
        uint32_t off = st->submitted % st->buf_len;
        write_desc0(ch, st->buf_dva + off, st->period_len);
        st->submitted += st->period_len;
        st->submitted %= 2 * st->buf_len;
        st->outstanding++;
    }
    return reports;
}
void bsp_admac0_rx_stop(int ch) {
    if (!_ready0 || ch < 0 || ch >= 26)
        return;
    _tx0[ch].active = false;
    wr0(REG_RX_STOP, 1u << (ch / 2));
    uint32_t bit = 1u << (ch / 2);
    uint64_t start = 0, now = 0;
    kernel_tic_nsec(&start);
    while (rd0(REG_RX_START) & bit) {
        kernel_tic_nsec(&now);
        if (now - start > 100000000ULL)
            break;
    }
}
