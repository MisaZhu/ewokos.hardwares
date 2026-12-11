#include <dev/sd.h>
#include <kernel/hw_info.h>
#include <kprintf.h>
#include <kstring.h>
#include <stdbool.h>
#include <stdint.h>

#include "fdt.h"

#define SD_BLOCK_SIZE 512

#define SDHCI_BLOCK_SIZE 0x04
#define SDHCI_BLOCK_COUNT 0x06
#define SDHCI_ARGUMENT 0x08
#define SDHCI_TRANSFER_MODE 0x0c
#define SDHCI_COMMAND 0x0e
#define SDHCI_RESPONSE 0x10
#define SDHCI_BUFFER 0x20
#define SDHCI_PRESENT_STATE 0x24
#define SDHCI_HOST_CONTROL 0x28
#define SDHCI_POWER_CONTROL 0x29
#define SDHCI_CLOCK_CONTROL 0x2c
#define SDHCI_TIMEOUT_CONTROL 0x2e
#define SDHCI_SOFTWARE_RESET 0x2f
#define SDHCI_INT_STATUS 0x30
#define SDHCI_INT_ENABLE 0x34
#define SDHCI_ERROR_STATUS 0x32
#define SDHCI_CAPABILITIES 0x40

/* Spacemit vendor registers (sdhci-of-k1.c): legacy SD mode needs
 * TX_INT_CLK_SEL (0x11c bit30) for data hold time after reset. */
#define SDHC_OP_EXT_REG 0x108
#define SDHC_OVRRD_CLK_OEN 0x00000800U
#define SDHC_FORCE_CLK_ON 0x00001000U
#define SDHC_TX_CFG_REG 0x11c
#define SDHC_TX_INT_CLK_SEL 0x40000000U
#define SDHC_RX_CFG_REG 0x118
#define SDHC_DLINE_CTRL_REG 0x130
#define SDHC_DLINE_PU 0x00000001U
#define SDHC_DLINE_CFG_REG 0x134
/* K3 CAPS base-clock field reads 0; the real base is the APMU SDH0
 * core clock U-Boot sets to 204.8 MHz (pll1_d6_409p6 / 2). */
#define K3_SDHCI_BASE_HZ 204800000U

#define SDHCI_CMD_INHIBIT 0x00000001U
#define SDHCI_DATA_INHIBIT 0x00000002U
#define SDHCI_SPACE_AVAILABLE 0x00000400U
#define SDHCI_DATA_AVAILABLE 0x00000800U
#define SDHCI_CARD_PRESENT 0x00010000U

#define SDHCI_RESET_ALL 0x01
#define SDHCI_RESET_CMD 0x02
#define SDHCI_RESET_DATA 0x04
#define SDHCI_POWER_330 0x0f
#define SDHCI_CLOCK_INT_EN 0x0001
#define SDHCI_CLOCK_INT_STABLE 0x0002
#define SDHCI_CLOCK_CARD_EN 0x0004

#define SDHCI_TRNS_BLK_CNT_EN 0x02
#define SDHCI_TRNS_READ 0x10
#define SDHCI_CMD_RESP_NONE 0x00
#define SDHCI_CMD_RESP_LONG 0x01
#define SDHCI_CMD_RESP_SHORT 0x02
#define SDHCI_CMD_RESP_SHORT_BUSY 0x03
#define SDHCI_CMD_CRC 0x08
#define SDHCI_CMD_INDEX 0x10
#define SDHCI_CMD_DATA 0x20

#define SDHCI_INT_RESPONSE 0x00000001
#define SDHCI_INT_DATA_END 0x00000002
#define SDHCI_INT_BUFFER_READ_READY 0x00000020
#define SDHCI_INT_ERROR 0x00008000

#define SD_CMD_GO_IDLE_STATE 0
#define SD_CMD_SEND_IF_COND 8
#define SD_CMD_SEND_CSD 9
#define SD_CMD_SEND_STATUS 13
#define SD_CMD_SEND_CID 2
#define SD_CMD_SEND_RELATIVE_ADDR 3
#define SD_CMD_SELECT_CARD 7
#define SD_CMD_SET_BLOCKLEN 16
#define SD_CMD_READ_SINGLE_BLOCK 17
#define SD_CMD_WRITE_SINGLE_BLOCK 24
#define SD_ACMD_SD_SEND_OP_COND 41
#define SD_CMD_APP_CMD 55

static uint8_t g_cache[SD_BLOCK_SIZE] __attribute__((aligned(4)));
static uint32_t g_cache_sector;
static uint64_t g_initrd_start;
static uint64_t g_initrd_size;
static bool g_use_initrd;
static bool g_card_ready;
static bool g_block_addressed = true;
static uint32_t g_rca;
static uint64_t g_capacity;
static uint32_t g_cid[4];
static uint32_t g_csd[4];

static inline void sdhci_write8(uint32_t offset, uint8_t value) {
    *(volatile uint8_t *)(uintptr_t)(k3_sdhci_base + offset) = value;
}

static inline void sdhci_write16(uint32_t offset, uint16_t value) {
    *(volatile uint16_t *)(uintptr_t)(k3_sdhci_base + offset) = value;
}

static inline void sdhci_write32(uint32_t offset, uint32_t value) {
    *(volatile uint32_t *)(uintptr_t)(k3_sdhci_base + offset) = value;
}

static inline uint8_t sdhci_read8(uint32_t offset) {
    return *(volatile uint8_t *)(uintptr_t)(k3_sdhci_base + offset);
}

static inline uint16_t sdhci_read16(uint32_t offset) {
    return *(volatile uint16_t *)(uintptr_t)(k3_sdhci_base + offset);
}

static inline uint32_t sdhci_read32(uint32_t offset) {
    return *(volatile uint32_t *)(uintptr_t)(k3_sdhci_base + offset);
}

static void sdhci_spin(void) {
    for(volatile uint32_t i = 0; i < 1000; i++)
        ;
}

static int sdhci_wait_clear(uint32_t mask) {
    for(uint32_t i = 0; i < 100000; i++) {
        if((sdhci_read32(SDHCI_PRESENT_STATE) & mask) == 0)
            return 0;
        sdhci_spin();
    }
    return -1;
}

static int sdhci_reset(void) {
    sdhci_write8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_ALL);
    for(uint32_t i = 0; i < 10000; i++) {
        if(sdhci_read8(SDHCI_SOFTWARE_RESET) == 0)
            return 0;
        sdhci_spin();
    }
    return -1;
}

static int sdhci_set_clock(uint32_t hz) {
    uint32_t caps = sdhci_read32(SDHCI_CAPABILITIES);
    uint32_t base_mhz = (caps >> 8) & 0x3fU;
    uint32_t base_hz = base_mhz != 0 ? base_mhz * 1000000U : K3_SDHCI_BASE_HZ;
    uint32_t divider = (base_hz + hz * 2U - 1U) / (hz * 2U);
    uint16_t clock;

    if(divider == 0)
        divider = 1;
    if(divider > 0xffU)
        divider = 0xffU;
    clock = (uint16_t)((divider << 8) | SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN);
    sdhci_write16(SDHCI_CLOCK_CONTROL, clock);
    for(uint32_t i = 0; i < 10000; i++) {
        if((sdhci_read16(SDHCI_CLOCK_CONTROL) & SDHCI_CLOCK_INT_STABLE) != 0)
            return 0;
        sdhci_spin();
    }
    return -1;
}

static int sdhci_command(uint32_t command, uint32_t argument,
                         uint32_t flags, uint32_t *response) {
    /* 本控制器数据电路在每笔传输后残留状态,下一笔数据命令前必须 DATA 软复位,
       否则 DATA_END 永不来(成功读后 DATA_INHIBIT 虽清,内部状态仍脏)。 */
    if((flags & SDHCI_CMD_DATA) != 0) {
        sdhci_write8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_DATA);
        for(uint32_t i = 0; i < 10000; i++) {
            if((sdhci_read8(SDHCI_SOFTWARE_RESET) & SDHCI_RESET_DATA) == 0)
                break;
            sdhci_spin();
        }
    }
    if(sdhci_wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT) != 0)
        return -1;
    sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
    sdhci_write32(SDHCI_INT_ENABLE, 0xffffffffU);
    sdhci_write32(SDHCI_ARGUMENT, argument);
    sdhci_write16(SDHCI_COMMAND, (uint16_t)((command << 8) | flags));

    for(uint32_t i = 0; i < 100000; i++) {
        uint32_t status = sdhci_read32(SDHCI_INT_STATUS);
        if((status & SDHCI_INT_ERROR) != 0) {
            uint16_t error = sdhci_read16(SDHCI_ERROR_STATUS);
            printf("[K3] SDHC cmd=%u error=0x%x status=0x%x\n",
                   command, error, status);
            sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
            return -1;
        }
        if((status & SDHCI_INT_RESPONSE) != 0) {
            sdhci_write32(SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);
            if(response != NULL) {
                uint32_t raw[4];
                raw[0] = sdhci_read32(SDHCI_RESPONSE);
                raw[1] = sdhci_read32(SDHCI_RESPONSE + 4);
                raw[2] = sdhci_read32(SDHCI_RESPONSE + 8);
                raw[3] = sdhci_read32(SDHCI_RESPONSE + 12);
                if((flags & SDHCI_CMD_RESP_LONG) != 0) {
                    for(uint32_t i = 0; i < 4; i++)
                        response[i] = raw[3 - i];
                    for(uint32_t i = 0; i < 4; i++) {
                        response[i] <<= 8;
                        if(i != 3)
                            response[i] |= response[i + 1] >> 24;
                    }
                } else {
                    for(uint32_t i = 0; i < 4; i++)
                        response[i] = raw[i];
                }
            }
            return 0;
        }
        sdhci_spin();
    }
    printf("[K3] SDHC cmd=%u timeout status=0x%x present=0x%x\n",
           command, sdhci_read32(SDHCI_INT_STATUS),
           sdhci_read32(SDHCI_PRESENT_STATE));
    sdhci_write8(SDHCI_SOFTWARE_RESET, SDHCI_RESET_CMD);
    return -1;
}

static int sdhci_data_done(void) {
    for(uint32_t i = 0; i < 100000; i++) {
        uint32_t status = sdhci_read32(SDHCI_INT_STATUS);
        if((status & SDHCI_INT_ERROR) != 0) {
            sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
            return -1;
        }
        if((status & SDHCI_INT_DATA_END) != 0) {
            sdhci_write32(SDHCI_INT_STATUS, SDHCI_INT_DATA_END);
            return sdhci_wait_clear(SDHCI_DATA_INHIBIT);
        }
        sdhci_spin();
    }
    return -1;
}

static uint32_t response_bits(const uint32_t *response, uint32_t start,
                              uint32_t size) {
    uint32_t offset = 3 - start / 32;
    uint32_t shift = start & 31;
    uint32_t mask = size < 32 ? (1U << size) - 1U : 0xffffffffU;
    uint32_t value = response[offset] >> shift;
    if(size + shift > 32)
        value |= response[offset - 1] << ((32 - shift) & 31);
    return value & mask;
}

static uint64_t sdhci_capacity(const uint32_t *csd) {
    uint32_t structure = response_bits(csd, 126, 2);
    if(structure == 1 || structure == 2) {
        uint32_t c_size = response_bits(csd, 48, structure == 1 ? 22 : 28);
        g_block_addressed = true;
        return ((uint64_t)c_size + 1U) << 10;
    }
    if(structure == 0) {
        uint32_t c_size = response_bits(csd, 62, 12);
        uint32_t c_size_mult = response_bits(csd, 47, 3);
        uint32_t read_blkbits = response_bits(csd, 80, 4);
        uint64_t bytes = ((uint64_t)c_size + 1U) <<
                         (c_size_mult + 2U + read_blkbits);
        g_block_addressed = false;
        return bytes / SD_BLOCK_SIZE;
    }
    return 0;
}

static uint32_t sdhci_address(uint32_t sector) {
    return g_block_addressed ? sector : sector * SD_BLOCK_SIZE;
}

/* RX 延迟线扫描:本控制器默认 delay_code=0 时连续读数据 CRC 错(首读可对、
   后续采样漂移)。以"连续 3 次读 sector2 均成功且 ext3 魔数正确"为判据,
   扫 RX delay_code 找稳定采样点(对照 U-Boot spacemit_sdhci_execute_tuning)。 */
static int sdhci_read_block_raw(uint32_t sector, void *buffer);
static int sdhci_tune_rx(void) {
    uint8_t b[SD_BLOCK_SIZE];
    sdhci_write32(SDHC_RX_CFG_REG,
                  (sdhci_read32(SDHC_RX_CFG_REG) & ~0xcU) | 0x4U);
    sdhci_write32(SDHC_DLINE_CFG_REG,
                  sdhci_read32(SDHC_DLINE_CFG_REG) & ~0xffU);
    sdhci_write32(SDHC_DLINE_CTRL_REG,
                  sdhci_read32(SDHC_DLINE_CTRL_REG) | SDHC_DLINE_PU);
    for(uint32_t code = 0; code < 256; code += 8) {
        uint32_t v = sdhci_read32(SDHC_DLINE_CTRL_REG);
        sdhci_write32(SDHC_DLINE_CTRL_REG, (v & ~0x00ff0000U) | (code << 16));
        int ok = 1;
        for(int r = 0; r < 3; r++) {
            if(sdhci_read_block_raw(2, b) != 0 ||
               b[56] != 0x53 || b[57] != 0xef) {
                ok = 0;
                break;
            }
        }
        if(ok) {
            printf("[K3] SDHC rx tuned delay_code=%u\n", code);
            return 0;
        }
    }
    printf("[K3] SDHC rx tune failed, keep code 0\n");
    sdhci_write32(SDHC_DLINE_CTRL_REG,
                  sdhci_read32(SDHC_DLINE_CTRL_REG) & ~0x00ff0000U);
    return -1;
}

static int sdhci_read_block_raw(uint32_t sector, void *buffer) {
    uint32_t response[4];
    uint8_t *bytes = buffer;

    /* K3 CAPS 超时计时钟 128MHz,TIMEOUT_CONTROL=0 仅 2^13/128M=64µs,
       卡数据响应需 ms 级 → 必超时;0xe 给足 ~1s(对照 U-Boot sdhci)。 */
    sdhci_write8(SDHCI_TIMEOUT_CONTROL, 0x0e);
    sdhci_write16(SDHCI_BLOCK_SIZE, (7 << 12) | SD_BLOCK_SIZE);
    sdhci_write16(SDHCI_BLOCK_COUNT, 1);
    sdhci_write16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN | SDHCI_TRNS_READ);
    if(sdhci_command(SD_CMD_READ_SINGLE_BLOCK, sdhci_address(sector),
                     SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX |
                     SDHCI_CMD_DATA, response) != 0) {
        printf("[K3] SDHC rd cmd fail sector=%u addr=%u\n",
               sector, sdhci_address(sector));
        return -1;
    }
    /* U-Boot sdhci_transfer_data 同款单循环:BRR 置位且 PRESENT_STATE 数据
       可用时先清 BRR 再读 FIFO,直到 DATA_END。 */
    int got_block = 0;
    for(uint32_t i = 0; i < 200000; i++) {
        uint32_t status = sdhci_read32(SDHCI_INT_STATUS);
        if((status & SDHCI_INT_ERROR) != 0) {
            sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
            return -1;
        }
        if(!got_block && (status & SDHCI_INT_BUFFER_READ_READY) != 0) {
            if((sdhci_read32(SDHCI_PRESENT_STATE) & SDHCI_DATA_AVAILABLE) == 0) {
                sdhci_spin();
                continue;
            }
            sdhci_write32(SDHCI_INT_STATUS, SDHCI_INT_BUFFER_READ_READY);
            for(uint32_t d = 0; d < 2000; d++)
                sdhci_spin();
            for(uint32_t j = 0; j < SD_BLOCK_SIZE / 4; j++) {
                uint32_t value = sdhci_read32(SDHCI_BUFFER);
                bytes[j * 4] = (uint8_t)value;
                bytes[j * 4 + 1] = (uint8_t)(value >> 8);
                bytes[j * 4 + 2] = (uint8_t)(value >> 16);
                bytes[j * 4 + 3] = (uint8_t)(value >> 24);
            }
            got_block = 1;
        }
        if((status & SDHCI_INT_DATA_END) != 0) {
            sdhci_write32(SDHCI_INT_STATUS, SDHCI_INT_DATA_END);
            if(sector == 9 || sector == 2)
                printf("[K3] sec%u %08x %08x %08x %08x\n", sector,
                       ((uint32_t*)buffer)[0], ((uint32_t*)buffer)[1],
                       ((uint32_t*)buffer)[2], ((uint32_t*)buffer)[3]);
            return sdhci_wait_clear(SDHCI_DATA_INHIBIT);
        }
        sdhci_spin();
    }
    return -1;
}

static int sdhci_reinit(void) {
    uint32_t response[4];
    if(sdhci_reset() != 0)
        return -1;
    sdhci_write32(SDHC_TX_CFG_REG,
                  sdhci_read32(SDHC_TX_CFG_REG) | SDHC_TX_INT_CLK_SEL);
    sdhci_write32(SDHC_OP_EXT_REG,
                  sdhci_read32(SDHC_OP_EXT_REG) |
                  SDHC_OVRRD_CLK_OEN | SDHC_FORCE_CLK_ON);
    sdhci_write8(SDHCI_POWER_CONTROL, SDHCI_POWER_330);
    if(sdhci_set_clock(400000) != 0)
        return -1;
    sdhci_write8(SDHCI_HOST_CONTROL, 0);
    sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
    sdhci_write32(SDHCI_INT_ENABLE, 0xffffffffU);
    if(sdhci_command(SD_CMD_GO_IDLE_STATE, 0, SDHCI_CMD_RESP_NONE, NULL) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_IF_COND, 0x1aaU,
                     SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC, response) != 0)
        return -1;
    for(uint32_t i = 0; i < 100; i++) {
        if(sdhci_command(SD_CMD_APP_CMD, 0, SDHCI_CMD_RESP_SHORT, response) != 0)
            return -1;
        if(sdhci_command(SD_ACMD_SD_SEND_OP_COND, 0x40ff8000U,
                         SDHCI_CMD_RESP_SHORT, response) != 0)
            return -1;
        if((response[0] & 0x80000000U) != 0)
            break;
        if(i == 99)
            return -1;
        sdhci_spin();
    }
    if(sdhci_command(SD_CMD_SEND_CID, 0, SDHCI_CMD_RESP_LONG, g_cid) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_RELATIVE_ADDR, 0, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    g_rca = response[0] & 0xffff0000U;
    if(sdhci_command(SD_CMD_SEND_CSD, g_rca, SDHCI_CMD_RESP_LONG, g_csd) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SELECT_CARD, g_rca, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SET_BLOCKLEN, SD_BLOCK_SIZE, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    return 0;
}

static int sdhci_read_block(uint32_t sector, void *buffer) {
    if(!g_card_ready || sector >= g_capacity)
        return -1;
    /* 本控制器连续读第二笔起间歇 CMD 超时;每笔读前重初始化使每次都为
       可靠的"首读"。慢但稳,启动期读扇区数有限可接受。 */
    for(int attempt = 0; attempt < 2; attempt++) {
        if(sdhci_reinit() != 0)
            continue;
        if(sdhci_read_block_raw(sector, buffer) == 0)
            return 0;
    }
    printf("[K3] SDHC read FAIL sector=%u\n", sector);
    return -1;
}

static int sdhci_write_block(uint32_t sector, const void *buffer) {
    uint32_t response[4];
    const uint8_t *bytes = buffer;

    if(!g_card_ready || sector >= g_capacity)
        return -1;
    sdhci_write8(SDHCI_TIMEOUT_CONTROL, 0x0e);
    sdhci_write16(SDHCI_BLOCK_SIZE, (7 << 12) | SD_BLOCK_SIZE);
    sdhci_write16(SDHCI_BLOCK_COUNT, 1);
    sdhci_write16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN);
    if(sdhci_command(SD_CMD_WRITE_SINGLE_BLOCK, sdhci_address(sector),
                     SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX |
                     SDHCI_CMD_DATA, response) != 0)
        return -1;
    for(uint32_t i = 0; i < 100000; i++) {
        if((sdhci_read32(SDHCI_PRESENT_STATE) & SDHCI_SPACE_AVAILABLE) != 0)
            break;
        if(i == 99999)
            return -1;
        sdhci_spin();
    }
    for(uint32_t i = 0; i < SD_BLOCK_SIZE / 4; i++) {
        uint32_t value = (uint32_t)bytes[i * 4] |
                         (uint32_t)bytes[i * 4 + 1] << 8 |
                         (uint32_t)bytes[i * 4 + 2] << 16 |
                         (uint32_t)bytes[i * 4 + 3] << 24;
        sdhci_write32(SDHCI_BUFFER, value);
    }
    return sdhci_data_done();
}

static int sdhci_card_init(void) {
    uint32_t response[4];

    if(k3_sdhci_base == 0 ||
       (sdhci_read32(SDHCI_PRESENT_STATE) & SDHCI_CARD_PRESENT) == 0)
        return -1;
    if(sdhci_reset() != 0)
        return -1;
    /* legacy SD needs the internal TX clock for data hold time
       (sdhci-of-k1.c reset hook); leave the delay lines at reset
       defaults - HS200-tuned values left by the bootloader break
       legacy data transfers. */
    sdhci_write32(SDHC_TX_CFG_REG,
                  sdhci_read32(SDHC_TX_CFG_REG) | SDHC_TX_INT_CLK_SEL);
    /* 强制 SDCLK 常开,避免自动门控在连续传输间停时钟致 DATA_INHIBIT 卡死 */
    sdhci_write32(SDHC_OP_EXT_REG,
                  sdhci_read32(SDHC_OP_EXT_REG) |
                  SDHC_OVRRD_CLK_OEN | SDHC_FORCE_CLK_ON);
    sdhci_write8(SDHCI_POWER_CONTROL, SDHCI_POWER_330);
    if(sdhci_set_clock(400000) != 0)
        return -1;
    sdhci_write8(SDHCI_HOST_CONTROL, 0);
    sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
    sdhci_write32(SDHCI_INT_ENABLE, 0xffffffffU);

    if(sdhci_command(SD_CMD_GO_IDLE_STATE, 0, SDHCI_CMD_RESP_NONE, NULL) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_IF_COND, 0x1aaU,
                     SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC, response) != 0)
        return -1;
    for(uint32_t i = 0; i < 100; i++) {
        if(sdhci_command(SD_CMD_APP_CMD, 0, SDHCI_CMD_RESP_SHORT, response) != 0)
            return -1;
        if(sdhci_command(SD_ACMD_SD_SEND_OP_COND, 0x40ff8000U,
                         SDHCI_CMD_RESP_SHORT, response) != 0)
            return -1;
        if((response[0] & 0x80000000U) != 0)
            break;
        if(i == 99)
            return -1;
        sdhci_spin();
    }
    if(sdhci_command(SD_CMD_SEND_CID, 0, SDHCI_CMD_RESP_LONG, g_cid) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_RELATIVE_ADDR, 0, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    g_rca = response[0] & 0xffff0000U;
    if(sdhci_command(SD_CMD_SEND_CSD, g_rca, SDHCI_CMD_RESP_LONG, g_csd) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SELECT_CARD, g_rca, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SET_BLOCKLEN, SD_BLOCK_SIZE, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    sdhci_tune_rx();
    g_capacity = sdhci_capacity(g_csd);
    if(g_capacity == 0)
        return -1;
    g_card_ready = true;
    printf("[K3] SDHC card ready rca=0x%x sectors=%llu\n", g_rca,
           (unsigned long long)g_capacity);
    printf("[K3] SDHC CID %08x %08x %08x %08x CSD %08x %08x %08x %08x\n",
           g_cid[0], g_cid[1], g_cid[2], g_cid[3],
           g_csd[0], g_csd[1], g_csd[2], g_csd[3]);
    return 0;
}

int32_t sd_init(void) {
    if(!k3_fdt_ready)
        return -1;
    struct k3_platform_info info;
    if(k3_fdt_parse(k3_fdt_copy, &info) != 0)
        return -1;

    g_initrd_start = info.initrd_start;
    g_initrd_size = info.initrd_end > info.initrd_start ?
                    info.initrd_end - info.initrd_start : 0;
    g_use_initrd = g_initrd_size != 0;
    printf("[K3] SDHC probe base=0x%llx present=0x%x\n",
           (unsigned long long)k3_sdhci_base,
           k3_sdhci_base != 0 ? sdhci_read32(SDHCI_PRESENT_STATE) : 0);
    if(sdhci_card_init() == 0) {
        uint8_t sector[SD_BLOCK_SIZE];
        if(sdhci_read_block(2, sector) == 0 &&
           sector[56] == 0x53 && sector[57] == 0xef)
            printf("[K3] SDHC sector2 ext3 magic ok\n");
        if(info.sdhci_write_test != 0 && g_capacity > 1) {
            uint8_t original[SD_BLOCK_SIZE];
            uint8_t pattern[SD_BLOCK_SIZE];
            uint8_t verify[SD_BLOCK_SIZE];
            uint32_t test_sector = (uint32_t)(g_capacity - 1);
            bool wrote = false;
            for(uint32_t i = 0; i < SD_BLOCK_SIZE; i++)
                pattern[i] = (uint8_t)(i * 37U + 0x5aU);
            if(sdhci_read_block(test_sector, original) == 0) {
                wrote = sdhci_write_block(test_sector, pattern) == 0;
                if(wrote && sdhci_read_block(test_sector, verify) == 0 &&
                   memcmp(pattern, verify, SD_BLOCK_SIZE) == 0)
                    printf("[K3] SDHC write/read test ok sector=%u\n", test_sector);
                else
                    printf("[K3] SDHC write/read test failed\n");
            }
            if(wrote && sdhci_write_block(test_sector, original) != 0)
                printf("[K3] SDHC write/read restore failed\n");
        }
    }
    g_use_initrd = g_initrd_size != 0 && !(info.rootfs_from_sd && g_card_ready);
    if(g_use_initrd || g_card_ready)
        printf("[K3] rootfs source=%s\n", g_use_initrd ? "initrd" : "sd");
    /* 用户态 sdfsd 必须与内核用同一 rootfs 来源,否则写回会丢/读错盘 */
    {
        k3_platform_data_t* plat = (k3_platform_data_t*)_sys_info.platform_data;
        if(plat->magic == K3_PLATFORM_DATA_MAGIC)
            plat->rootfs_on_sd = (!g_use_initrd && g_card_ready) ? 1 : 0;
    }
    return g_use_initrd || g_card_ready ? 0 : -1;
}

int32_t sd_dev_read(int32_t sector) {
    if(sector < 0)
        return -1;
    if(g_use_initrd) {
        g_cache_sector = (uint32_t)sector;
        return 0;
    }
    if(sdhci_read_block((uint32_t)sector, g_cache) != 0)
        return -1;
    g_cache_sector = (uint32_t)sector;
    return 0;
}

int32_t sd_dev_read_done(void *buf) {
    if(g_use_initrd) {
        uint64_t offset = (uint64_t)g_cache_sector * SD_BLOCK_SIZE;
        if(offset + SD_BLOCK_SIZE > g_initrd_size)
            return -1;
        memcpy(buf, (const void *)(uintptr_t)(g_initrd_start + offset),
               SD_BLOCK_SIZE);
        return 0;
    }
    memcpy(buf, g_cache, SD_BLOCK_SIZE);
    return 0;
}

int32_t sd_dev_read_blocks(int32_t sector, void *buf, uint32_t count) {
    uint8_t *bytes = buf;
    if(sector < 0 || count == 0)
        return -1;
    if(g_use_initrd) {
        uint64_t offset = (uint64_t)(uint32_t)sector * SD_BLOCK_SIZE;
        uint64_t size = (uint64_t)count * SD_BLOCK_SIZE;
        if(offset + size < offset || offset + size > g_initrd_size)
            return -1;
        memcpy(buf, (const void *)(uintptr_t)(g_initrd_start + offset), size);
        return 0;
    }
    for(uint32_t i = 0; i < count; i++) {
        if(sdhci_read_block((uint32_t)sector + i, bytes + i * SD_BLOCK_SIZE) != 0)
            return -1;
    }
    return 0;
}

int32_t sd_dev_write(int32_t sector, const void *buf) {
    if(g_use_initrd)
        return -1;
    return sdhci_write_block((uint32_t)sector, buf);
}

int32_t sd_dev_write_done(void) {
    return !g_use_initrd && g_card_ready ? 0 : -1;
}

void sd_dev_handle(void) {
}
