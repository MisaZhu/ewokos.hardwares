#include <stdint.h>
#include <string.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/sys.h>
#include <ewoksys/klog.h>
#include <k3_platform.h>

/* K3 SDHCI (mmc@d4280000) PIO driver, ported from the kernel boot driver
 * (kernel/bsp/sd.c).  Two backends behind the same libsd callbacks:
 *  - physical SD card, when the kernel booted the rootfs from SD
 *    (platform_data.rootfs_on_sd, published by the kernel sd_init());
 *  - the boot initrd mapped as a RAM disk, otherwise (fastboot boot). */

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
#define SDHCI_POWER_330 0x0f
#define SDHCI_CLOCK_INT_EN 0x0001
#define SDHCI_CLOCK_INT_STABLE 0x0002
#define SDHCI_CLOCK_CARD_EN 0x0004

#define SDHCI_TRNS_BLK_CNT_EN 0x02
#define SDHCI_TRNS_READ 0x10
#define SDHCI_CMD_RESP_NONE 0x00
#define SDHCI_CMD_RESP_LONG 0x01
#define SDHCI_CMD_RESP_SHORT 0x02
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
#define SD_CMD_SEND_CID 2
#define SD_CMD_SEND_RELATIVE_ADDR 3
#define SD_CMD_SELECT_CARD 7
#define SD_CMD_SET_BLOCKLEN 16
#define SD_CMD_READ_SINGLE_BLOCK 17
#define SD_CMD_WRITE_SINGLE_BLOCK 24
#define SD_ACMD_SD_SEND_OP_COND 41
#define SD_CMD_APP_CMD 55

/* sdfsd process VA window (GMAC/APMU use 0x5400xxxx in the net process,
 * NVMe BARs 0x58xxxxxx; this driver only runs inside sdfsd). */
#define K3_SDHCI_VA 0x54200000ULL

static uint64_t _sdhci_base;
static uint64_t _initrd_paddr;
static uint64_t _initrd_size;
static int _physical;
static int _card_ready;
static int _block_addressed = 1;
static uint64_t _capacity;

static inline void sdhci_write8(uint32_t offset, uint8_t value) {
    *(volatile uint8_t *)(uintptr_t)(_sdhci_base + offset) = value;
}

static inline void sdhci_write16(uint32_t offset, uint16_t value) {
    *(volatile uint16_t *)(uintptr_t)(_sdhci_base + offset) = value;
}

static inline void sdhci_write32(uint32_t offset, uint32_t value) {
    *(volatile uint32_t *)(uintptr_t)(_sdhci_base + offset) = value;
}

static inline uint8_t sdhci_read8(uint32_t offset) {
    return *(volatile uint8_t *)(uintptr_t)(_sdhci_base + offset);
}

static inline uint16_t sdhci_read16(uint32_t offset) {
    return *(volatile uint16_t *)(uintptr_t)(_sdhci_base + offset);
}

static inline uint32_t sdhci_read32(uint32_t offset) {
    return *(volatile uint32_t *)(uintptr_t)(_sdhci_base + offset);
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
    /* 数据命令需 CMD 与 DATA inhibit 都清;清残留中断状态避免上一笔余位干扰 */
    if(sdhci_wait_clear(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT) != 0)
        return -1;
    sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
    sdhci_write32(SDHCI_ARGUMENT, argument);
    sdhci_write16(SDHCI_COMMAND, (uint16_t)((command << 8) | flags));

    for(uint32_t i = 0; i < 100000; i++) {
        uint32_t status = sdhci_read32(SDHCI_INT_STATUS);
        if((status & SDHCI_INT_ERROR) != 0) {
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
        _block_addressed = 1;
        return ((uint64_t)c_size + 1U) << 10;
    }
    if(structure == 0) {
        uint32_t c_size = response_bits(csd, 62, 12);
        uint32_t c_size_mult = response_bits(csd, 47, 3);
        uint32_t read_blkbits = response_bits(csd, 80, 4);
        uint64_t bytes = ((uint64_t)c_size + 1U) <<
                         (c_size_mult + 2U + read_blkbits);
        _block_addressed = 0;
        return bytes / SD_BLOCK_SIZE;
    }
    return 0;
}

static uint32_t sdhci_address(uint32_t sector) {
    return _block_addressed ? sector : sector * SD_BLOCK_SIZE;
}

static int sdhci_read_block_raw(uint32_t sector, void *buffer) {
    uint32_t response[4];
    uint8_t *bytes = buffer;

    sdhci_write8(SDHCI_TIMEOUT_CONTROL, 0x0e);
    sdhci_write16(SDHCI_BLOCK_SIZE, (7 << 12) | SD_BLOCK_SIZE);
    sdhci_write16(SDHCI_BLOCK_COUNT, 1);
    sdhci_write16(SDHCI_TRANSFER_MODE, SDHCI_TRNS_BLK_CNT_EN | SDHCI_TRNS_READ);
    if(sdhci_command(SD_CMD_READ_SINGLE_BLOCK, sdhci_address(sector),
                     SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX |
                     SDHCI_CMD_DATA, response) != 0)
        return -1;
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
            return sdhci_wait_clear(SDHCI_DATA_INHIBIT);
        }
        sdhci_spin();
    }
    return -1;
}

static int sdhci_reinit(void) {
    uint32_t response[4];
    uint32_t cid[4], csd[4];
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
    if(sdhci_command(SD_CMD_SEND_CID, 0, SDHCI_CMD_RESP_LONG, cid) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_RELATIVE_ADDR, 0, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    uint32_t rca = response[0] & 0xffff0000U;
    if(sdhci_command(SD_CMD_SEND_CSD, rca, SDHCI_CMD_RESP_LONG, csd) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SELECT_CARD, rca, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SET_BLOCKLEN, SD_BLOCK_SIZE, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    return 0;
}

static int sdhci_read_block(uint32_t sector, void *buffer) {
    if(!_card_ready || sector >= _capacity)
        return -1;
    for(int attempt = 0; attempt < 2; attempt++) {
        if(sdhci_reinit() != 0) {
            klog("k3_sd: reinit fail sec=%u att=%d\n", sector, attempt);
            continue;
        }
        if(sdhci_read_block_raw(sector, buffer) == 0)
            return 0;
        klog("k3_sd: rd fail sec=%u att=%d\n", sector, attempt);
    }
    return -1;
}

static int sdhci_write_block(uint32_t sector, const void *buffer) {
    uint32_t response[4];
    const uint8_t *bytes = buffer;

    if(!_card_ready || sector >= _capacity)
        return -1;
    sdhci_write8(SDHCI_TIMEOUT_CONTROL, 0x0e);
    sdhci_write16(SDHCI_BLOCK_SIZE, SD_BLOCK_SIZE);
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
    uint32_t cid[4], csd[4];

    if(_sdhci_base == 0 ||
       (sdhci_read32(SDHCI_PRESENT_STATE) & SDHCI_CARD_PRESENT) == 0)
        return -1;
    /* adopt the running controller/card state (bootloader or kernel left
       it tuned) but the clock is gated when idle: force it on and try the
       likely dividers (204.8 MHz base / 2N); a real read of the ext3
       superblock sector is the oracle.  Re-init in legacy mode breaks data. */
    sdhci_write32(SDHC_OP_EXT_REG,
                  sdhci_read32(SDHC_OP_EXT_REG) |
                  SDHC_OVRRD_CLK_OEN | SDHC_FORCE_CLK_ON);
    sdhci_write32(SDHCI_INT_ENABLE, 0xffffffffU);
    {
        static const uint16_t divs[] = { 1, 0, 2, 4 };
        uint8_t probe[SD_BLOCK_SIZE];
        for(uint32_t d = 0; d < 4; d++) {
            sdhci_write16(SDHCI_CLOCK_CONTROL,
                          (uint16_t)((divs[d] << 8) |
                          SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN));
            for(uint32_t i = 0; i < 10000; i++) {
                if((sdhci_read16(SDHCI_CLOCK_CONTROL) & SDHCI_CLOCK_INT_STABLE) != 0)
                    break;
                sdhci_spin();
            }
            sdhci_write32(SDHCI_INT_STATUS, 0xffffU);
            if(sdhci_read_block_raw(2, probe) == 0 &&
               probe[56] == 0x53 && probe[57] == 0xef) {
                _card_ready = 1;
                _block_addressed = 1;
                _capacity = 0xFFFFFFF0ULL;
                klog("k3_sd: adopted running SDHCI state div=%u\n", divs[d]);
                return 0;
            }
        }
    }
    if(sdhci_reset() != 0)
        return -1;
    /* legacy SD needs the internal TX clock for data hold time
       (sdhci-of-k1.c reset hook); leave the delay lines at reset
       defaults - HS200-tuned values left by the bootloader break
       legacy data transfers. */
    sdhci_write32(SDHC_TX_CFG_REG,
                  sdhci_read32(SDHC_TX_CFG_REG) | SDHC_TX_INT_CLK_SEL);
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
    if(sdhci_command(SD_CMD_SEND_CID, 0, SDHCI_CMD_RESP_LONG, cid) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SEND_RELATIVE_ADDR, 0, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    uint32_t rca = response[0] & 0xffff0000U;
    if(sdhci_command(SD_CMD_SEND_CSD, rca, SDHCI_CMD_RESP_LONG, csd) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SELECT_CARD, rca, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    if(sdhci_command(SD_CMD_SET_BLOCKLEN, SD_BLOCK_SIZE, SDHCI_CMD_RESP_SHORT,
                     response) != 0)
        return -1;
    _capacity = sdhci_capacity(csd);
    if(_capacity == 0)
        return -1;
    _card_ready = 1;
    /* default-speed cards run at 25 MHz; stay at 400 kHz if the divider
       fails to lock so the rootfs is still reachable */
    sdhci_set_clock(25000000);
    return 0;
}

static int physical_init(uint64_t paddr) {
    /* SYS_MEM_MAP aligns both sides down to the page boundary; add the
       page offset back (same convention as bsp_eth). */
    uint64_t va = K3_SDHCI_VA + (paddr & 0xfffU);
    ewokos_addr_t mr = syscall3(SYS_MEM_MAP, (ewokos_addr_t)K3_SDHCI_VA,
                (ewokos_addr_t)paddr, 0x2000);
    klog("k3_sd: phys map pa=%llx ret=%llx (want %llx)\n",
         (unsigned long long)paddr, (unsigned long long)mr,
         (unsigned long long)K3_SDHCI_VA);
    if(mr != (ewokos_addr_t)K3_SDHCI_VA)
        return -1;
    _sdhci_base = va;
    int cr = sdhci_card_init();
    klog("k3_sd: card_init=%d\n", cr);
    if(cr != 0) {
        _sdhci_base = 0;
        return -1;
    }
    return 0;
}

static int initrd_init(void) {
    if(_initrd_paddr == 0 || _initrd_size == 0)
        return -1;
    _mmio_base = mmio_map();
    return syscall3(SYS_MEM_MAP, (ewokos_addr_t)_mmio_base + 0x8000,
                    _initrd_paddr, _initrd_size) ==
                   (ewokos_addr_t)_mmio_base + 0x8000 ? 0 : -1;
}

int32_t k3_sd_init(void) {
    sys_info_t info;
    k3_platform_data_t plat;
    if(sys_get_sys_info(&info) != 0)
        return -1;
    memcpy(&plat, info.platform_data, sizeof(plat));
    klog("k3_sd: init magic=%x rootfs_on_sd=%d sdhci_pa=%llx initrd=%llx/%llu\n",
         plat.magic, plat.rootfs_on_sd, (unsigned long long)plat.sdhci_paddr,
         (unsigned long long)plat.initrd_start, (unsigned long long)plat.initrd_size);
    if(plat.magic != K3_PLATFORM_DATA_MAGIC)
        return -1;
    _initrd_paddr = plat.initrd_start;
    _initrd_size = plat.initrd_size;

    if(plat.rootfs_on_sd && plat.sdhci_paddr != 0 &&
       physical_init(plat.sdhci_paddr) == 0) {
        _physical = 1;
        klog("k3_sd: rootfs on physical SDHCI (%llu sectors)\n",
             (unsigned long long)_capacity);
        return 0;
    }
    /* no card / kernel used initrd: serve the boot ramdisk */
    if(initrd_init() != 0) {
        klog("k3_sd: initrd_init failed (pa=%llx size=%llu)\n",
             (unsigned long long)_initrd_paddr, (unsigned long long)_initrd_size);
        return -1;
    }
    _physical = 0;
    klog("k3_sd: rootfs on boot initrd\n");
    return 0;
}

int32_t k3_sd_read_sector(int32_t sector, void *buf) {
    if(sector < 0)
        return -1;
    if(_physical)
        return sdhci_read_block((uint32_t)sector, buf);
    if((uint64_t)(uint32_t)sector * 512 + 512 > _initrd_size)
        return -1;
    memcpy(buf, (const void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), 512);
    return 0;
}

int32_t k3_sd_write_sector(int32_t sector, const void *buf) {
    if(sector < 0)
        return -1;
    if(_physical)
        return sdhci_write_block((uint32_t)sector, buf);
    if((uint64_t)(uint32_t)sector * 512 + 512 > _initrd_size)
        return -1;
    memcpy((void *)(_mmio_base + 0x8000 + (uint64_t)sector * 512), buf, 512);
    return 0;
}