#include <bsp/bsp_qspi.h>
#include <ewoksys/mmio.h>
#include <stddef.h>
#include <string.h>

/* M1000 QSPI NOR controller @ 0xc16000 (U-Boot control DTB: mt-qspi,
 * qspi-hclk 200MHz, spi-max-frequency 25MHz; py25q256hb 32MB).
 * Register sequence mirrors the U-Boot mt_qspi driver: FIFO data at
 * +0x00, timing at +0x04/+0x08, control +0x10/+0x18, CS mask +0x14,
 * transfer length +0x20, FIFO count +0x28/+0x2c, lane mode +0x30,
 * status +0x1c. Read-only backend (erase/write are not exposed).
 */
#define QSPI_OFF        0xc16000u
#define QSPI_FIFO       0x00
#define QSPI_CLKDIV     0x04
#define QSPI_CFG        0x08
#define QSPI_INITCTL    0x0c
#define QSPI_CTL        0x10
#define QSPI_CS         0x14
#define QSPI_CMD        0x18
#define QSPI_STATUS     0x1c
#define QSPI_LEN        0x20
#define QSPI_COUNT1     0x28
#define QSPI_COUNT2     0x2c
#define QSPI_LANE       0x30

#define QSPI_CMD_READ   0x10u
#define QSPI_CMD_TX     0x08u
#define QSPI_CFG_RX     0x80u
#define QSPI_CFG_BURST  0x02u

#define QSPI_MAX_SPAN   0x8000u

static volatile uint8_t* _q;

static inline uint32_t rd(uint32_t off) {
    return get32((ewokos_addr_t)(_q + off));
}
static inline void wr(uint32_t off, uint32_t v) {
    put32((ewokos_addr_t)(_q + off), v);
}

int32_t bsp_qspi_init(void) {
    if (_mmio_base == 0)
        (void)mmio_map();
    if (_mmio_base == 0)
        return -1;
    _q = (volatile uint8_t*)(uintptr_t)(_mmio_base + QSPI_OFF);
    /* Leave the controller in the same baseline U-Boot's mt_qspi probe
     * establishes: 25MHz (200MHz/(3+1)/2), single-line default, 8-byte
     * FIFO chunk count, chip deselected. */
    wr(QSPI_CLKDIV, 3);
    wr(QSPI_CFG, 4);
    wr(QSPI_INITCTL, 0);
    wr(QSPI_CTL, 0x10);
    wr(QSPI_CS, 0);
    wr(QSPI_COUNT1, 8);
    wr(QSPI_COUNT2, 8);
    wr(QSPI_LANE, rd(QSPI_LANE) & ~3u);
    return 0;
}

static int qspi_tx(const uint8_t* data, uint32_t len) {
    wr(QSPI_CFG, rd(QSPI_CFG) | QSPI_CMD_TX);
    for (uint32_t i = 0; i < len; i++)
        wr(QSPI_FIFO, data[i]);
    for (uint32_t i = 0; i < 200000; i++) {
        if (rd(QSPI_STATUS) & 2u) {
            wr(QSPI_CFG, rd(QSPI_CFG) & ~QSPI_CMD_TX);
            return 0;
        }
    }
    wr(QSPI_CFG, rd(QSPI_CFG) & ~QSPI_CMD_TX);
    return -1;
}

static int qspi_rx(uint8_t* buf, uint32_t len) {
    if (len == 0 || len > QSPI_MAX_SPAN || (len & 7u) != 0)
        return -1;
    wr(QSPI_CFG, (rd(QSPI_CFG) & ~3u) | QSPI_CFG_BURST);
    wr(QSPI_CTL, rd(QSPI_CTL) & ~0x10u);
    wr(QSPI_CMD, QSPI_CMD_READ);
    uint32_t chunk = rd(QSPI_COUNT1);
    if (chunk == 0 || chunk > 64)
        chunk = 8;
    wr(QSPI_LEN, len);
    wr(QSPI_CFG, rd(QSPI_CFG) | QSPI_CFG_RX);
    uint32_t off = 0;
    int rc = 0;
    while (off < len) {
        uint32_t n = len - off;
        if (n > chunk)
            n = chunk;
        uint32_t spins = 0;
        while ((rd(QSPI_CMD) & 1u) == 0) {
            if (++spins > 500000) {
                rc = -1;
                goto out;
            }
        }
        for (uint32_t j = 0; j < n / 4; j++) {
            uint32_t v = rd(QSPI_FIFO);
            buf[off + j * 4] = (uint8_t)v;
            buf[off + j * 4 + 1] = (uint8_t)(v >> 8);
            buf[off + j * 4 + 2] = (uint8_t)(v >> 16);
            buf[off + j * 4 + 3] = (uint8_t)(v >> 24);
        }
        off += n;
    }
out:
    wr(QSPI_CFG, rd(QSPI_CFG) & ~QSPI_CFG_RX);
    wr(QSPI_CTL, rd(QSPI_CTL) | 0x10u);
    wr(QSPI_CFG, rd(QSPI_CFG) & ~3u);
    wr(QSPI_CS, 0);
    return rc;
}

static int qspi_read_span(uint32_t addr, uint8_t* out, uint32_t len) {
    if (len == 0 || len > QSPI_MAX_SPAN || (len & 7u) != 0)
        return -1;
    wr(QSPI_LANE, rd(QSPI_LANE) & ~3u);
    wr(QSPI_CS, 1);
    uint8_t cmd[4] = { 0x03, (uint8_t)(addr >> 16),
            (uint8_t)(addr >> 8), (uint8_t)addr };
    if (qspi_tx(cmd, 4) != 0) {
        wr(QSPI_CS, 0);
        return -1;
    }
    int rc = qspi_rx(out, len);
    wr(QSPI_CS, 0);
    return rc;
}

int32_t bsp_qspi_read_id(uint8_t id[3]) {
    uint8_t buf[8] = {0};
    if (_q == NULL || id == NULL)
        return -1;
    wr(QSPI_LANE, rd(QSPI_LANE) & ~3u);
    wr(QSPI_CS, 1);
    uint8_t cmd = 0x9f;
    if (qspi_tx(&cmd, 1) != 0) {
        wr(QSPI_CS, 0);
        return -1;
    }
    int rc = qspi_rx(buf, 8);
    wr(QSPI_CS, 0);
    if (rc != 0)
        return -1;
    id[0] = buf[0]; id[1] = buf[1]; id[2] = buf[2];
    return 0;
}

int32_t bsp_qspi_read(uint32_t addr, void* buf, uint32_t len) {
    if (_q == NULL || buf == NULL)
        return -1;
    if (len == 0)
        return 0;
    if ((uint64_t)addr + len > 0x2000000ULL)
        return -1;
    uint8_t* out = (uint8_t*)buf;
    while (len > 0) {
        if (len >= 8) {
            uint32_t n = len & ~7u;
            if (n > QSPI_MAX_SPAN)
                n = QSPI_MAX_SPAN;
            if (qspi_read_span(addr, out, n) != 0)
                return -1;
            addr += n; out += n; len -= n;
        } else {
            uint8_t tmp[8];
            if (qspi_read_span(addr, tmp, 8) != 0)
                return -1;
            memcpy(out, tmp, len);
            len = 0;
        }
    }
    return 0;
}
