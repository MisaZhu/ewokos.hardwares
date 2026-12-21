#include <bsp/e300_emmc.h>
#include <ewoksys/dma.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/mmio.h>
#include <ewoksys/sys.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

/*
 * MTT E300 eMMC driver: M1000 Cadence SD4HC (compatible "cdns,sd4hc").
 *
 *   HRS (vendor) base : 0x738000 (HRS06 mode at +0x18)
 *   SRS (SDHCI) base  : 0x738200 (SDHCI 6.00 compatible registers)
 *
 * The bootloader leaves the controller stopped (clock/mode cleared), so this
 * driver performs a full eMMC init: reset, 1.8V power, 400kHz card
 * identification (CMD0/CMD1/CMD2/CMD3/CMD9/CMD7/CMD16), EXT_CSD (CMD8) for
 * SEC_COUNT, then switches to 25MHz default speed and does single-block PIO
 * (CMD17/CMD24).  HS200/HS400 tuning can be added later; legacy 25MHz is
 * enough for bring-up and rootfs maintenance.
 */

#define HRS_BASE      0x738000u
#define SRS_BASE      0x738200u
#define HRS06         0x18u

#define SDHCI_BLOCK_SIZE       0x04
#define SDHCI_ADMA_ADDRESS     0x58
#define SDHCI_BLOCK_COUNT      0x06
#define SDHCI_ARGUMENT         0x08
#define SDHCI_TRANSFER_MODE    0x0c
#define SDHCI_COMMAND          0x0e
#define SDHCI_RESPONSE         0x10
#define SDHCI_BUFFER           0x20
#define SDHCI_PRESENT_STATE    0x24
#define SDHCI_HOST_CONTROL     0x28
#define SDHCI_POWER_CONTROL    0x29
#define SDHCI_CLOCK_CONTROL    0x2c
#define SDHCI_TIMEOUT_CONTROL  0x2e
#define SDHCI_SOFTWARE_RESET   0x2f
#define SDHCI_INT_STATUS       0x30
#define SDHCI_ERROR_STATUS     0x32
#define SDHCI_INT_ENABLE       0x34
#define SDHCI_HOST_CONTROL2    0x3e
#define SDHCI_CAPABILITIES     0x40

#define SDHCI_CMD_INHIBIT      0x00000001u
#define SDHCI_DATA_INHIBIT     0x00000002u
#define SDHCI_DAT_ACTIVE       0x00000004u
#define SDHCI_SPACE_AVAILABLE  0x00000400u
#define SDHCI_DATA_AVAILABLE   0x00000800u

#define SDHCI_RESET_ALL        0x01u
#define SDHCI_RESET_CMD        0x02u
#define SDHCI_RESET_DATA       0x04u
#define SDHCI_POWER_180        0x0Bu   /* 1.8V + bus power on */
#define SDHCI_CLOCK_INT_EN     0x0001u
#define SDHCI_CLOCK_INT_STABLE 0x0002u
#define SDHCI_CLOCK_CARD_EN    0x0004u

#define SDHCI_TRNS_DMA_EN      0x01u
#define SDHCI_TRNS_BLK_CNT_EN  0x02u
#define SDHCI_TRNS_AUTO_CMD12  0x04u
#define SDHCI_TRNS_READ        0x10u
#define SDHCI_TRNS_MULTI       0x20u
#define SDHCI_CMD_RESP_NONE    0x00u
#define SDHCI_CTRL_DMA_MASK    0x18u
#define SDHCI_CTRL_ADMA64      0x18u
#define SDHCI_CMD_RESP_LONG    0x01u
#define SDHCI_CMD_RESP_SHORT   0x02u
#define SDHCI_CMD_RESP_BUSY    0x03u
#define SDHCI_CMD_CRC          0x08u
#define SDHCI_CMD_INDEX        0x10u
#define SDHCI_CMD_DATA         0x20u

#define SDHCI_INT_RESPONSE     0x00000001u
#define SDHCI_INT_DATA_END     0x00000002u
#define SDHCI_INT_BUFFER_RRDY  0x00000020u
#define SDHCI_INT_ERROR        0x00008000u

#define EMMC_CMD_GO_IDLE       0
#define EMMC_CMD_SEND_OP_COND  1
#define EMMC_CMD_ALL_SEND_CID  2
#define EMMC_CMD_SET_RCA       3
#define EMMC_CMD_SELECT_CARD   7
#define EMMC_CMD_SWITCH        6
#define EMMC_CMD_SEND_EXT_CSD  8
#define EMMC_CMD_SEND_CSD      9
#define EMMC_CMD_STOP_TRANSMISSION 12
#define EMMC_CMD_SET_BLOCKLEN  16
#define EMMC_CMD_READ_SINGLE   17
#define EMMC_CMD_READ_MULTIPLE 18
#define EMMC_CMD_WRITE_SINGLE  24

#define SECTOR_BYTES 512u
#define ADMA_BOUNCE_BYTES (256u * 1024u)
#define ADMA_SEG_BYTES (32u * 1024u)
#define ADMA_DESC_STRIDE 12u
#define ADMA_ATTR_TRAN_VALID 0x21u
#define ADMA_ATTR_END 0x02u

static uint64_t _srs;
static uint64_t _hrs;
static uint32_t _rca;
static uint64_t _sectors;
static int _ready;
static int _stage;
static uint32_t _last_int;
static uint16_t _last_err;
static int _bus_width = 1;
static int _high_speed;
static uint8_t _hc1;
static uint8_t* _adma_desc;
static uint64_t _adma_desc_phys;
static uint8_t* _adma_buf;
static uint64_t _adma_buf_phys;
static int _adma_cached;
static int _adma_ready;

static inline uint32_t r32(uint32_t off) { return get32(_srs + off); }
static inline void w32(uint32_t off, uint32_t v) { put32(_srs + off, v); }
static inline uint16_t r16(uint32_t off) {
    return *(volatile uint16_t*)(uintptr_t)(_srs + off);
}
static inline void w16(uint32_t off, uint16_t v) {
    *(volatile uint16_t*)(uintptr_t)(_srs + off) = v;
}
static inline uint8_t r8(uint32_t off) {
    return *(volatile uint8_t*)(uintptr_t)(_srs + off);
}
static inline void w8(uint32_t off, uint8_t v) {
    *(volatile uint8_t*)(uintptr_t)(_srs + off) = v;
}

static void spin(uint32_t n) {
    for (volatile uint32_t i = 0; i < n; i++)
        ;
}

static int wait_clear(uint32_t mask, uint32_t loops) {
    for (uint32_t i = 0; i < loops; i++) {
        if ((r32(SDHCI_PRESENT_STATE) & mask) == 0)
            return 0;
        spin(100);
    }
    return -1;
}

static int sdhci_reset_cmd_data(void) {
    w8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD | SDHCI_RESET_DATA);
    for (uint32_t i = 0; i < 10000; i++) {
        if ((r8(SDHCI_SOFTWARE_RESET) &
                (SDHCI_RESET_CMD | SDHCI_RESET_DATA)) == 0)
            return 0;
        spin(10);
    }
    return -1;
}

static int sdhci_set_clock(uint32_t target_hz) {
    uint32_t caps = r32(SDHCI_CAPABILITIES);
    uint32_t base_mhz = (caps >> 8) & 0xffu;
    uint32_t base_hz = base_mhz ? base_mhz * 1000000u : 200000000u;
    uint32_t regdiv = 0;
    if (base_hz > target_hz) {
        uint32_t real_div = (base_hz + target_hz - 1u) / target_hz;
        if (real_div < 2)
            real_div = 2;
        if (real_div > 2046)
            real_div = 2046;
        if (real_div & 1u)
            real_div++;
        regdiv = real_div >> 1;
    }
    uint16_t clk = (uint16_t)(((regdiv & 0xffu) << 8) |
            (((regdiv >> 8) & 0x3u) << 6));
    w16(SDHCI_CLOCK_CONTROL, 0);
    w16(SDHCI_CLOCK_CONTROL, (uint16_t)(clk | SDHCI_CLOCK_INT_EN));
    for (uint32_t i = 0; i < 10000; i++) {
        if (r16(SDHCI_CLOCK_CONTROL) & SDHCI_CLOCK_INT_STABLE)
            break;
        spin(100);
        if (i == 9999)
            return -1;
    }
    w16(SDHCI_CLOCK_CONTROL,
            (uint16_t)(clk | SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN));
    return 0;
}

static int sdhci_cmd(uint32_t idx, uint32_t arg, uint32_t flags,
                     uint32_t resp[4]) {
    if (wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 10000) != 0)
        return -1;
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w32(SDHCI_ARGUMENT, arg);
    w16(SDHCI_COMMAND, (uint16_t)((idx << 8) | flags));
    for (uint32_t i = 0; i < 200000; i++) {
        uint32_t st = r32(SDHCI_INT_STATUS);
        if (st & SDHCI_INT_ERROR) {
            _last_int = st; _last_err = r16(SDHCI_ERROR_STATUS);
            w32(SDHCI_INT_STATUS, 0xffffffffu);
            sdhci_reset_cmd_data();
            return -1;
        }
        if (st & SDHCI_INT_RESPONSE) {
            w32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);
            if (resp != NULL) {
                uint32_t raw[4];
                raw[0] = r32(SDHCI_RESPONSE);
                raw[1] = r32(SDHCI_RESPONSE + 4);
                raw[2] = r32(SDHCI_RESPONSE + 8);
                raw[3] = r32(SDHCI_RESPONSE + 12);
                if ((flags & 0x03u) == SDHCI_CMD_RESP_LONG) {
                    for (uint32_t k = 0; k < 4; k++)
                        resp[k] = raw[3 - k];
                    for (uint32_t k = 0; k < 4; k++) {
                        resp[k] <<= 8;
                        if (k != 3)
                            resp[k] |= resp[k + 1] >> 24;
                    }
                } else {
                    for (uint32_t k = 0; k < 4; k++)
                        resp[k] = raw[k];
                }
            }
            return 0;
        }
        spin(50);
    }
    _last_int = r32(SDHCI_INT_STATUS); _last_err = r16(SDHCI_ERROR_STATUS);
    sdhci_reset_cmd_data();
    return -1;
}

static int emmc_read_data_cmd(uint32_t idx, uint32_t arg, void* buffer) {
    uint8_t* bytes = (uint8_t*)buffer;
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w16(SDHCI_BLOCK_SIZE, (7u << 12) | SECTOR_BYTES);
    w16(SDHCI_BLOCK_COUNT, 1);
    w16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN | SDHCI_TRNS_READ);
    if (sdhci_cmd(idx, arg, SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC |
                  SDHCI_CMD_INDEX | SDHCI_CMD_DATA, NULL) != 0)
        return -1;
    int got = 0;
    for (uint32_t i = 0; i < 300000; i++) {
        uint32_t st = r32(SDHCI_INT_STATUS);
        if (st & SDHCI_INT_ERROR) {
            _last_int = st; _last_err = r16(SDHCI_ERROR_STATUS);
            w32(SDHCI_INT_STATUS, 0xffffffffu);
            sdhci_reset_cmd_data();
            return -1;
        }
        if (!got && (st & SDHCI_INT_BUFFER_RRDY)) {
            if ((r32(SDHCI_PRESENT_STATE) & SDHCI_DATA_AVAILABLE) == 0) {
                spin(100);
                continue;
            }
            w32(SDHCI_INT_STATUS, SDHCI_INT_BUFFER_RRDY);
            spin(1000);
            for (uint32_t j = 0; j < SECTOR_BYTES / 4; j++) {
                uint32_t v = r32(SDHCI_BUFFER);
                bytes[j * 4] = (uint8_t)v;
                bytes[j * 4 + 1] = (uint8_t)(v >> 8);
                bytes[j * 4 + 2] = (uint8_t)(v >> 16);
                bytes[j * 4 + 3] = (uint8_t)(v >> 24);
            }
            got = 1;
        }
        if (st & SDHCI_INT_DATA_END) {
            w32(SDHCI_INT_STATUS, SDHCI_INT_DATA_END);
            if (wait_clear(SDHCI_DATA_INHIBIT, 10000) != 0)
                return -1;
            return got ? 0 : -1;
        }
        spin(50);
    }
    _last_int = r32(SDHCI_INT_STATUS); _last_err = r16(SDHCI_ERROR_STATUS);
    sdhci_reset_cmd_data();
    return -1;
}

static int emmc_write_data_cmd(uint32_t idx, uint32_t arg, const void* buffer) {
    const uint8_t* bytes = (const uint8_t*)buffer;
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w16(SDHCI_BLOCK_SIZE, (7u << 12) | SECTOR_BYTES);
    w16(SDHCI_BLOCK_COUNT, 1);
    w16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN);
    if (sdhci_cmd(idx, arg, SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC |
                  SDHCI_CMD_INDEX | SDHCI_CMD_DATA, NULL) != 0)
        return -1;
    for (uint32_t i = 0; i < 200000; i++) {
        if (r32(SDHCI_PRESENT_STATE) & SDHCI_SPACE_AVAILABLE)
            break;
        if (i == 199999) {
            sdhci_reset_cmd_data();
            return -1;
        }
        spin(50);
    }
    for (uint32_t j = 0; j < SECTOR_BYTES / 4; j++) {
        uint32_t v = (uint32_t)bytes[j * 4] |
                ((uint32_t)bytes[j * 4 + 1] << 8) |
                ((uint32_t)bytes[j * 4 + 2] << 16) |
                ((uint32_t)bytes[j * 4 + 3] << 24);
        w32(SDHCI_BUFFER, v);
    }
    for (uint32_t i = 0; i < 300000; i++) {
        uint32_t st = r32(SDHCI_INT_STATUS);
        if (st & SDHCI_INT_ERROR) {
            w32(SDHCI_INT_STATUS, 0xffffffffu);
            sdhci_reset_cmd_data();
            return -1;
        }
        if (st & SDHCI_INT_DATA_END) {
            w32(SDHCI_INT_STATUS, SDHCI_INT_DATA_END);
            return wait_clear(SDHCI_DATA_INHIBIT, 10000);
        }
        spin(50);
    }
    sdhci_reset_cmd_data();
    return -1;
}

static void emmc_controller_baseline(void) {
    put32(_hrs + 0x00, 0x00010000u);
    put32(_hrs + 0x04, 0x003d0900u);
    put32(_hrs + 0x08, 0x00030000u);
    put32(_hrs + 0x0c, 0x0000000fu);
    put32(_hrs + 0x24, 0xf1c00003u);
    put32(_hrs + 0x2c, 0x00000001u);
    put32(_hrs + 0x74, 0x00006061u);
    put32(_hrs + 0x78, 0x00000003u);
    put32(_hrs + 0x7c, 0x06020002u);
}

/* M1000 Cadence PHY timing sequence from the U-Boot sdhci-cdns mode
 * tables: legacy/SDR and emmc-highspeed share the PHY register values and
 * differ only in the HRS10 delay. Updates use the HRS04/HRS05 select/data
 * pair, then HRS07/09/10/16 are programmed. */
static int emmc_apply_phy_timing(int high_speed) {
    uint32_t v = get32(_hrs + 0x24);
    put32(_hrs + 0x24, v & ~1u);
    put32(_hrs + 0x10, 0x2004u);
    put32(_hrs + 0x14, 0x00180000u);
    put32(_hrs + 0x10, 0x2008u);
    put32(_hrs + 0x14, 0x81a40040u);
    put32(_hrs + 0x10, 0x200cu);
    put32(_hrs + 0x14, 0x00a00004u);
    put32(_hrs + 0x10, 0x2010u);
    put32(_hrs + 0x14, 0x00000000u);
    put32(_hrs + 0x10, 0x2080u);
    put32(_hrs + 0x14, 0x00000000u);
    v = get32(_hrs + 0x24);
    put32(_hrs + 0x24, v | 1u);
    int ok = 0;
    for (uint32_t i = 0; i < 30002; i++) {
        if (get32(_hrs + 0x24) & 2u) {
            ok = 1;
            break;
        }
        usleep(1);
    }
    if (!ok)
        return -1;
    put32(_hrs + 0x10, 0x2000u);
    put32(_hrs + 0x14, 0x38000001u);
    v = get32(_hrs + 0x24);
    v = (v & 0xfffe7ff3u) | 0x0001800cu;
    put32(_hrs + 0x24, v);
    put32(_hrs + 0x28, high_speed ? 0x00030000u : 0x00020000u);
    put32(_hrs + 0x40, 0x00000101u);
    put32(_hrs + 0x1c, 0x000e0001u);
    return 0;
}

static int emmc_try_card(uint32_t hrs5) {
    (void)hrs5;
    uint32_t resp[4] = {0};

    _stage = 1;
    emmc_controller_baseline();
    w8(SDHCI_POWER_CONTROL, SDHCI_POWER_180);
    usleep(5000);
    _stage = 2;

    uint16_t hc2 = r16(SDHCI_HOST_CONTROL2);
    hc2 |= 0x2008u;
    w16(SDHCI_HOST_CONTROL2, hc2);
    w8(SDHCI_TIMEOUT_CONTROL, 0x0e);
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w32(SDHCI_INT_ENABLE, 0x027f003bu);
    w8(SDHCI_HOST_CONTROL, 0x00);
    if (sdhci_set_clock(97751) != 0)
        return -1;
    usleep(5000);
    if (emmc_apply_phy_timing(0) != 0)
        return -1;

    _stage = 3;
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w32(SDHCI_INT_ENABLE, 0x027f003bu);

    _stage = 4;
    if (sdhci_cmd(EMMC_CMD_GO_IDLE, 0, SDHCI_CMD_RESP_NONE, NULL) != 0)
        return -1;
    _stage = 5;
    usleep(2000);
    int ready = 0;
    uint32_t arg = 0;
    for (uint32_t i = 0; i < 1000; i++) {
        if (sdhci_cmd(EMMC_CMD_SEND_OP_COND, arg,
                      SDHCI_CMD_RESP_SHORT, resp) != 0)
            return -1;
        if (i == 0)
            arg = 0x40000000u | (0x007fff80u & resp[0]) |
                    (resp[0] & 0x60000000u);
        if (resp[0] & 0x80000000u) {
            _last_int = resp[0];
            ready = 1;
            break;
        }
        usleep(1000);
    }
    return ready ? 0 : -1;
}


static int emmc_switch_byte(uint8_t index, uint8_t value, uint8_t hc1) {
    uint32_t resp[4] = {0};
    uint32_t arg = (3u << 24) | ((uint32_t)index << 16) |
            ((uint32_t)value << 8);
    if (sdhci_cmd(EMMC_CMD_SWITCH, arg,
            SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX,
            resp) != 0)
        return -1;
    usleep(20000);
    if (wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 10000) != 0)
        return -1;
    if (hc1 != 0xff)
        w8(SDHCI_HOST_CONTROL, hc1);
    return 0;
}

static int emmc_switch_bus_width(uint8_t width, uint8_t hc1) {
    return emmc_switch_byte(183, width, hc1);
}

static int emmc_verify_ext_csd(const uint8_t* ext) {
    uint8_t chk[512];
    memset(chk, 0, sizeof(chk));
    if (emmc_read_data_cmd(EMMC_CMD_SEND_EXT_CSD, 0, chk) != 0)
        return -1;
    for (int i = 0; i < 512; i++) {
        if (i == 183 || i == 185 || i == 191)
            continue;
        if (chk[i] != ext[i])
            return -1;
    }
    return 0;
}

static int emmc_try_high_speed(const uint8_t* ext, uint8_t hc1) {
    if (emmc_switch_byte(185, 1, 0xff) != 0)
        return -1;
    if (wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 10000) != 0)
        goto fail;
    if (emmc_apply_phy_timing(1) != 0)
        goto fail;
    if (sdhci_set_clock(50000000) != 0)
        goto fail;
    w8(SDHCI_HOST_CONTROL, (uint8_t)(hc1 | 0x04u));
    usleep(2000);
    if (emmc_verify_ext_csd(ext) == 0)
        return 0;
fail:
    sdhci_reset_cmd_data();
    (void)sdhci_set_clock(25000000);
    (void)emmc_apply_phy_timing(0);
    w8(SDHCI_HOST_CONTROL, hc1);
    (void)emmc_switch_byte(185, 0, 0xff);
    usleep(2000);
    return -1;
}

static inline void emmc_dma_barrier(void) {
    __asm__ volatile("dmb sy" ::: "memory");
}

static void emmc_adma_desc_write(uint8_t* p, uint64_t addr, uint32_t len,
        uint16_t attr) {
    *(volatile uint16_t*)(p + 0) = attr;
    *(volatile uint16_t*)(p + 2) = (uint16_t)len;
    *(volatile uint32_t*)(p + 4) = (uint32_t)addr;
    *(volatile uint32_t*)(p + 8) = (uint32_t)(addr >> 32);
}

static void emmc_adma_setup(void) {
    _adma_ready = 0;
    _adma_desc = (uint8_t*)(uintptr_t)dma_alloc(0x1000u);
    _adma_buf = (uint8_t*)(uintptr_t)dma_alloc_cached(ADMA_BOUNCE_BYTES);
    _adma_cached = _adma_buf != NULL;
    if (_adma_buf == NULL)
        _adma_buf = (uint8_t*)(uintptr_t)dma_alloc(ADMA_BOUNCE_BYTES);
    if (_adma_desc == NULL || _adma_buf == NULL)
        return;
    _adma_desc_phys = dma_phy_addr((ewokos_addr_t)_adma_desc);
    _adma_buf_phys = dma_phy_addr((ewokos_addr_t)_adma_buf);
    w8(SDHCI_HOST_CONTROL, (uint8_t)(_hc1 & ~SDHCI_CTRL_DMA_MASK) |
            SDHCI_CTRL_ADMA64);
    _adma_ready = 1;
}

static int emmc_adma_read_cmd(uint32_t cmd, uint32_t arg, uint8_t* out,
        uint32_t count) {
    uint32_t bytes = count * SECTOR_BYTES;
    if (!_adma_ready || bytes == 0 || bytes > ADMA_BOUNCE_BYTES)
        return -1;
    uint32_t nd = 0;
    uint32_t off = 0;
    while (off < bytes) {
        uint32_t seg = bytes - off;
        if (seg > ADMA_SEG_BYTES)
            seg = ADMA_SEG_BYTES;
        uint16_t attr = ADMA_ATTR_TRAN_VALID;
        if (off + seg >= bytes)
            attr |= ADMA_ATTR_END;
        emmc_adma_desc_write(_adma_desc + nd * ADMA_DESC_STRIDE,
                _adma_buf_phys + off, seg, attr);
        nd++;
        off += seg;
    }
    emmc_dma_barrier();
    if (_adma_cached)
        sys_cache_op(_adma_buf, bytes, SYS_CACHE_OP_INVAL);
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w32(SDHCI_ADMA_ADDRESS, (uint32_t)_adma_desc_phys);
    w32(SDHCI_ADMA_ADDRESS + 4, (uint32_t)(_adma_desc_phys >> 32));
    w16(SDHCI_BLOCK_SIZE, (7u << 12) | SECTOR_BYTES);
    w16(SDHCI_BLOCK_COUNT, (uint16_t)count);
    uint16_t mode = SDHCI_TRNS_DMA_EN | SDHCI_TRNS_BLK_CNT_EN |
            SDHCI_TRNS_READ;
    if (count > 1)
        mode |= SDHCI_TRNS_MULTI | SDHCI_TRNS_AUTO_CMD12;
    w16(SDHCI_TRANSFER_MODE, mode);
    emmc_dma_barrier();
    if (sdhci_cmd(cmd, arg, SDHCI_CMD_RESP_SHORT |
            SDHCI_CMD_CRC | SDHCI_CMD_INDEX | SDHCI_CMD_DATA, NULL) != 0)
        return -1;
    uint64_t t0 = kernel_tic_ms(0);
    uint32_t spins = 0;
    int done = 0;
    for (;;) {
        uint32_t st = r32(SDHCI_INT_STATUS);
        if (st & SDHCI_INT_ERROR) {
            _last_int = st;
            _last_err = r16(SDHCI_ERROR_STATUS);
            w32(SDHCI_INT_STATUS, 0xffffffffu);
            sdhci_reset_cmd_data();
            return -1;
        }
        if (st & SDHCI_INT_DATA_END) {
            done = 1;
            break;
        }
        if ((++spins & 0xfffffu) == 0 &&
                kernel_tic_ms(0) - t0 > 2000) {
            _last_int = st;
            sdhci_reset_cmd_data();
            return -1;
        }
        spin(50);
    }
    if (!done)
        return -1;
    if (wait_clear(SDHCI_DATA_INHIBIT, 10000) != 0) {
        sdhci_reset_cmd_data();
        return -1;
    }
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    emmc_dma_barrier();
    if (_adma_cached)
        sys_cache_op(_adma_buf, bytes, SYS_CACHE_OP_INVAL);
    memcpy(out, _adma_buf, bytes);
    return 0;
}

static int emmc_adma_read_block(int32_t sector, uint8_t* out,
        uint32_t count) {
    return emmc_adma_read_cmd(count > 1 ? EMMC_CMD_READ_MULTIPLE :
            EMMC_CMD_READ_SINGLE, (uint32_t)sector, out, count);
}

static int emmc_read_multi_direct(int32_t sector, uint8_t* out,
        uint32_t count) {
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    w16(SDHCI_BLOCK_SIZE, (7u << 12) | SECTOR_BYTES);
    w16(SDHCI_BLOCK_COUNT, (uint16_t)count);
    w16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN | SDHCI_TRNS_READ |
            SDHCI_TRNS_MULTI | SDHCI_TRNS_AUTO_CMD12);
    if (sdhci_cmd(EMMC_CMD_READ_MULTIPLE, (uint32_t)sector,
            SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX |
            SDHCI_CMD_DATA, NULL) != 0)
        return -1;
    for (uint32_t b = 0; b < count; b++) {
        int ready = 0;
        for (uint32_t i = 0; i < 300000; i++) {
            uint32_t st = r32(SDHCI_INT_STATUS);
            if (st & SDHCI_INT_ERROR) {
                _last_int = st;
                _last_err = r16(SDHCI_ERROR_STATUS);
                w32(SDHCI_INT_STATUS, 0xffffffffu);
                sdhci_reset_cmd_data();
                return -1;
            }
            if (st & SDHCI_INT_BUFFER_RRDY) {
                ready = 1;
                break;
            }
            spin(50);
        }
        if (!ready) {
            _last_int = r32(SDHCI_INT_STATUS);
            _last_err = r16(SDHCI_ERROR_STATUS);
            sdhci_reset_cmd_data();
            return -1;
        }
        w32(SDHCI_INT_STATUS, SDHCI_INT_BUFFER_RRDY);
        int davail = 0;
        for (uint32_t i = 0; i < 300000; i++) {
            uint32_t st = r32(SDHCI_INT_STATUS);
            if (st & SDHCI_INT_ERROR) {
                _last_int = st;
                _last_err = r16(SDHCI_ERROR_STATUS);
                w32(SDHCI_INT_STATUS, 0xffffffffu);
                sdhci_reset_cmd_data();
                return -1;
            }
            if (r32(SDHCI_PRESENT_STATE) & SDHCI_DATA_AVAILABLE) {
                davail = 1;
                break;
            }
            spin(50);
        }
        if (!davail) {
            sdhci_reset_cmd_data();
            return -1;
        }
        uint8_t* p = out + (uint64_t)b * SECTOR_BYTES;
        for (uint32_t j = 0; j < SECTOR_BYTES / 4; j++) {
            uint32_t v = r32(SDHCI_BUFFER);
            p[j * 4] = (uint8_t)v;
            p[j * 4 + 1] = (uint8_t)(v >> 8);
            p[j * 4 + 2] = (uint8_t)(v >> 16);
            p[j * 4 + 3] = (uint8_t)(v >> 24);
        }
    }
    int ended = 0;
    for (uint32_t i = 0; i < 300000; i++) {
        uint32_t st = r32(SDHCI_INT_STATUS);
        if (st & SDHCI_INT_ERROR) {
            _last_int = st;
            _last_err = r16(SDHCI_ERROR_STATUS);
            w32(SDHCI_INT_STATUS, 0xffffffffu);
            sdhci_reset_cmd_data();
            return -1;
        }
        if (st & SDHCI_INT_DATA_END) {
            w32(SDHCI_INT_STATUS, SDHCI_INT_DATA_END);
            ended = 1;
            break;
        }
        spin(50);
    }
    if (!ended) {
        sdhci_reset_cmd_data();
        return -1;
    }
    if (wait_clear(SDHCI_DATA_INHIBIT, 10000) != 0)
        return -1;
    w32(SDHCI_INT_STATUS, 0xffffffffu);
    return 0;
}

static int emmc_init_card(void) {
    uint32_t resp[4] = {0};
    if (emmc_try_card(0x38000001u) != 0)
        return -1;

    _stage = 6;
    if (sdhci_cmd(EMMC_CMD_ALL_SEND_CID, 0, SDHCI_CMD_RESP_LONG |
                  SDHCI_CMD_CRC, resp) != 0)
        return -1;
    /* MMC hosts assign RCA (1) and pass it in CMD3; the card does not
     * return an RCA like SD CMD3 does. */
    _rca = 1;
    _stage = 7;
    if (sdhci_cmd(EMMC_CMD_SET_RCA, _rca << 16, SDHCI_CMD_RESP_SHORT |
                  SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp) != 0)
        return -1;
    _stage = 8;
    if (sdhci_cmd(EMMC_CMD_SEND_CSD, _rca << 16, SDHCI_CMD_RESP_LONG |
                  SDHCI_CMD_CRC, resp) != 0)
        return -1;
    _stage = 9;
    if (sdhci_cmd(EMMC_CMD_SELECT_CARD, _rca << 16,
                  SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC |
                  SDHCI_CMD_INDEX, resp) != 0)
        return -1;
    _stage = 10;
    if (sdhci_cmd(EMMC_CMD_SET_BLOCKLEN, SECTOR_BYTES,
                  SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC |
                  SDHCI_CMD_INDEX, resp) != 0)
        return -1;

    uint8_t ext[512];
    memset(ext, 0, sizeof(ext));
    _stage = 11;
    if (emmc_read_data_cmd(EMMC_CMD_SEND_EXT_CSD, 0, ext) != 0)
        return -1;
    _stage = 12;
    _sectors = (uint64_t)ext[212] | ((uint64_t)ext[213] << 8) |
            ((uint64_t)ext[214] << 16) | ((uint64_t)ext[215] << 24);

    if (wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 10000) != 0)
        return -1;
    if (sdhci_set_clock(25000000) != 0)
        return -1;
    usleep(2000);
    if (emmc_apply_phy_timing(0) != 0)
        return -1;

    int sw = emmc_switch_bus_width(2, 0x20);
    int vr = sw == 0 ? emmc_verify_ext_csd(ext) : -1;
    if (sw == 0 && vr == 0) {
        _bus_width = 8;
    } else {
        sdhci_reset_cmd_data();
        w8(SDHCI_HOST_CONTROL, 0x00);
        (void)emmc_switch_bus_width(0, 0x00);
        usleep(2000);
        sw = emmc_switch_bus_width(1, 0x02);
        vr = sw == 0 ? emmc_verify_ext_csd(ext) : -1;
        if (sw == 0 && vr == 0) {
            _bus_width = 4;
        } else {
            sdhci_reset_cmd_data();
            w8(SDHCI_HOST_CONTROL, 0x00);
            (void)emmc_switch_bus_width(0, 0x00);
            usleep(2000);
            _bus_width = 1;
        }
    }

    uint8_t hc1 = _bus_width == 8 ? 0x20u : (_bus_width == 4 ? 0x02u : 0x00u);
    _high_speed = 0;
    if (emmc_try_high_speed(ext, hc1) == 0)
        _high_speed = 1;
    _hc1 = (uint8_t)(hc1 | (_high_speed ? 0x04u : 0x00u));
    emmc_adma_setup();
    if (_adma_ready) {
        uint8_t achk[512];
        memset(achk, 0, sizeof(achk));
        int aok = emmc_adma_read_cmd(EMMC_CMD_SEND_EXT_CSD, 0, achk, 1) == 0;
        if (aok) {
            for (int i = 0; i < 512; i++) {
                if (i == 183 || i == 185 || i == 191)
                    continue;
                if (achk[i] != ext[i]) {
                    aok = 0;
                    break;
                }
            }
        }
        if (!aok) {
            sdhci_reset_cmd_data();
            _adma_ready = 0;
            w8(SDHCI_HOST_CONTROL, _hc1);
        }
    }
    _ready = 1;
    return 0;
}

int32_t e300_emmc_init(void) {
    _ready = 0;
    _sectors = 0;
    _rca = 0;
    if (_mmio_base == 0)
        (void)mmio_map();
    _hrs = _mmio_base + HRS_BASE;
    _srs = _mmio_base + SRS_BASE;
    _ready = 0;
    _sectors = 0;
    _stage = 0;
    if (emmc_init_card() != 0)
        return -1;
    return 0;
}

uint64_t e300_emmc_sector_count(void) {
    return _sectors;
}

static int emmc_read_single_pio(int32_t sector, void* buf) {
    if (emmc_read_data_cmd(EMMC_CMD_READ_SINGLE, (uint32_t)sector, buf) != 0) {
        sdhci_reset_cmd_data();
        if (emmc_read_data_cmd(EMMC_CMD_READ_SINGLE, (uint32_t)sector,
                buf) != 0)
            return -1;
    }
    return 0;
}

int32_t e300_emmc_read_sector(int32_t sector, void* buf) {
    if (!_ready || sector < 0 || buf == NULL)
        return -1;
    if ((uint64_t)sector >= _sectors)
        return -1;
    if (_adma_ready) {
        if (emmc_adma_read_block(sector, (uint8_t*)buf, 1) != 0) {
            sdhci_reset_cmd_data();
            if (emmc_adma_read_block(sector, (uint8_t*)buf, 1) != 0) {
                _adma_ready = 0;
                w8(SDHCI_HOST_CONTROL, _hc1);
                sdhci_reset_cmd_data();
                return emmc_read_single_pio(sector, buf) == 0 ?
                        SECTOR_BYTES : -1;
            }
        }
    } else if (emmc_read_single_pio(sector, buf) != 0) {
        return -1;
    }
    return SECTOR_BYTES;
}

int32_t e300_emmc_read_sectors(int32_t sector, void* buf, uint32_t count) {
    if (!_ready || sector < 0 || buf == NULL)
        return -1;
    if ((uint64_t)sector > _sectors || (uint64_t)count > _sectors - sector)
        return -1;
    if (count == 0)
        return 0;
    uint8_t* out = (uint8_t*)buf;
    while (count > 0) {
        uint32_t chunk = count > 512u ? 512u : count;
        int done = 0;
        if (_adma_ready) {
            if (emmc_adma_read_block(sector, out, chunk) == 0) {
                done = 1;
            } else {
                sdhci_reset_cmd_data();
                if (emmc_adma_read_block(sector, out, chunk) == 0) {
                    done = 1;
                } else {
                    _adma_ready = 0;
                    w8(SDHCI_HOST_CONTROL, _hc1);
                    sdhci_reset_cmd_data();
                }
            }
        }
        if (!done && emmc_read_multi_direct(sector, out, chunk) != 0) {
            sdhci_reset_cmd_data();
            for (uint32_t i = 0; i < chunk; i++) {
                if (emmc_read_data_cmd(EMMC_CMD_READ_SINGLE,
                        (uint32_t)(sector + (int32_t)i),
                        out + (uint64_t)i * SECTOR_BYTES) != 0) {
                    sdhci_reset_cmd_data();
                    return -1;
                }
            }
        }
        sector += (int32_t)chunk;
        out += (uint64_t)chunk * SECTOR_BYTES;
        count -= chunk;
    }
    return 0;
}

int32_t e300_emmc_write_sector(int32_t sector, const void* buf) {
    if (!_ready || sector < 0 || buf == NULL)
        return -1;
    if ((uint64_t)sector >= _sectors)
        return -1;
    if (emmc_write_data_cmd(EMMC_CMD_WRITE_SINGLE, (uint32_t)sector,
            buf) != 0) {
        sdhci_reset_cmd_data();
        if (emmc_write_data_cmd(EMMC_CMD_WRITE_SINGLE, (uint32_t)sector,
                buf) != 0)
            return -1;
    }
    return SECTOR_BYTES;
}

int32_t e300_emmc_last_stage(void) { return _stage; }
int32_t e300_emmc_bus_width(void) { return _bus_width; }
int32_t e300_emmc_high_speed(void) { return _high_speed; }
int32_t e300_emmc_adma(void) { return _adma_ready; }
uint32_t e300_emmc_last_int(void) { return _last_int; }
uint32_t e300_emmc_last_err(void) { return _last_err; }
