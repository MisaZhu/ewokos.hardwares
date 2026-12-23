/* CS35L41 HDA speaker amplifier initialization over ACPI DesignWare I2C. */
#include <bsp/bsp_cs35l41.h>
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <ewoksys/klog.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define I2C_BASE   0xfedc3000ULL
#define I2C_VA     0x8200D50000ULL
#define I2C_SIZE   0x1000u
#define GPIO_RESET_PIN 29u
#define GPIO_SPKID_PIN 139u
#define CS35_OTPID     0x00000010u
#define CS35_SFT_RESET 0x00000020u
#define CS35_TEST_KEY  0x00000040u
#define CS35_IRQ1_STS3 0x00010018u
#define CS35_IRQ1_STS4 0x0001001cu
#define CS35_SOFT_RESET 0x5a000000u
#define CS35_OTP_MEM0  0x00000400u
#define CS35_PWR_CTRL1 0x00002014u
#define CS35_PWR_CTRL2 0x00002018u
#define CS35_BST_PEAK  0x00003808u
#define CS35_BST_COEFF 0x00003810u
#define CS35_BST_SLOPE 0x00003814u
#define CS35_BST_DCM   0x0000381cu
#define CS35_VIMON_RST 0x00004100u
#define CS35_VPVBST_FS 0x00004400u
#define CS35_ASP_TX3   0x00004c28u
#define CS35_ASP_TX4   0x00004c2cu
#define CS35_AMP_GAIN  0x00006c04u
#define CS35_IRQ1_STS1 0x00010010u
#define CS35_YM_ACCEL  0x02bc20e0u
#define CS35_XM_ACCEL  0x02bc2020u
#define CS35_CCM_CORE  0x02bc1000u
#define CS35_PUP_DONE  0x01000000u
#define CS35_PLL_CLK   0x00002c04u
#define CS35_DSP_CLK   0x00002c08u
#define CS35_GCLK_CTRL 0x00002c0cu
#define CS35_SP_ENABLE 0x00004800u
#define CS35_SP_RATE   0x00004804u
#define CS35_SP_FMT    0x00004808u
#define CS35_SP_HIZ    0x0000480cu
#define CS35_SP_TX_WL  0x00004830u
#define CS35_SP_RX_WL  0x00004840u
#define CS35_DAC_SRC   0x00004c00u
#define CS35_ASP_TX1   0x00004c20u
#define CS35_ASP_TX2   0x00004c24u
#define CS35_DSP_RX1   0x00004c40u
#define CS35_DSP_RX2   0x00004c44u
#define CS35_DSP_RX3   0x00004c48u
#define CS35_DSP_RX4   0x00004c4cu
#define CS35_DSP_RX5   0x00004c50u
#define CS35_DSP_RX6   0x00004c54u
#define CS35_AMP_DVOL  0x00006000u
#define IC_CON     0x00u
#define IC_TAR     0x04u
#define IC_DATA_CMD 0x10u
#define IC_SS_SCL_HCNT 0x14u
#define IC_SS_SCL_LCNT 0x18u
#define IC_FS_SCL_HCNT 0x1cu
#define IC_FS_SCL_LCNT 0x20u
#define IC_INTR_MASK 0x30u
#define IC_RAW_INTR_STAT 0x34u
#define IC_RX_TL   0x38u
#define IC_TX_TL   0x3cu
#define IC_CLR_INTR 0x40u
#define IC_CLR_RX_UNDER 0x44u
#define IC_CLR_RX_OVER 0x48u
#define IC_CLR_TX_OVER 0x4cu
#define IC_CLR_RX_DONE 0x58u
#define IC_CLR_ACTIVITY 0x5cu
#define IC_CLR_STOP_DET 0x60u
#define IC_CLR_TX_ABRT 0x54u
#define IC_ENABLE  0x6cu
#define IC_STATUS  0x70u
#define IC_TXFLR   0x74u
#define IC_RXFLR   0x78u
#define IC_TX_ABRT_SOURCE 0x80u
#define IC_ENABLE_STATUS 0x9cu
#define IC_COMP_PARAM_1 0xf4u
#define IC_COMP_TYPE 0xfcu
#define IC_DATA_CMD_RD 0x100u
#define IC_DATA_CMD_STOP 0x200u
#define IC_DATA_CMD_RESTART 0x400u
#define IC_RAW_TX_ABRT 0x40u
#define IC_RAW_STOP_DET 0x200u
#define IC_ENABLE_EN 1u

static volatile uint8_t *_r;
static int _quiet;
static uint32_t rd(uint32_t off) {
    return *(volatile uint32_t *)(uintptr_t)(_r + off);
}
static void wr(uint32_t off, uint32_t v) {
    *(volatile uint32_t *)(uintptr_t)(_r + off) = v;
    __sync_synchronize();
}
static int wait_bits(uint32_t off, uint32_t mask, uint32_t want) {
    for(int i = 0; i < 1000; i++) {
        if((rd(off) & mask) == want)
            return 0;
        usleep(10);
    }
    return -1;
}
static void clear_irqs(void) {
    rd(IC_CLR_RX_UNDER); rd(IC_CLR_RX_OVER); rd(IC_CLR_TX_OVER);
    rd(IC_CLR_TX_ABRT); rd(IC_CLR_RX_DONE); rd(IC_CLR_ACTIVITY);
    rd(IC_CLR_STOP_DET);
}
static int i2c_init(void) {
    wr(IC_ENABLE, 0);
    for(int i = 0; i < 1000; i++) {
        if(!(rd(IC_ENABLE_STATUS) & 1u))
            break;
        usleep(10);
    }
    wr(IC_INTR_MASK, 0);
    wr(IC_SS_SCL_HCNT, 642);
    wr(IC_SS_SCL_LCNT, 749);
    wr(IC_FS_SCL_HCNT, 132);
    wr(IC_FS_SCL_LCNT, 240);
    wr(IC_TX_TL, 0);
    wr(IC_RX_TL, 0);
    /* Fast-mode (400kHz) master, restart enabled, slave disabled; the FS
       SCL counts above are already programmed for this rate. */
    wr(IC_CON, 0x65u);
    wr(IC_ENABLE, IC_ENABLE_EN);
    if(wait_bits(IC_ENABLE_STATUS, 1u, 1u) != 0)
        return -1;
    return 0;
}
static int i2c_read_reg(uint8_t addr, uint32_t reg, uint32_t *val) {
    uint8_t b[4] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16),
            (uint8_t)(reg >> 8), (uint8_t)reg };
    wr(IC_ENABLE, 0);
    for(int i = 0; i < 1000; i++) {
        if(!(rd(IC_ENABLE_STATUS) & 1u))
            break;
        usleep(10);
    }
    clear_irqs();
    wr(IC_TAR, addr & 0x7fu);
    wr(IC_ENABLE, IC_ENABLE_EN);
    if(wait_bits(IC_ENABLE_STATUS, 1u, 1u) != 0)
        return -1;
    for(int i = 0; i < 4; i++)
        wr(IC_DATA_CMD, b[i]);
    for(int i = 0; i < 4; i++) {
        uint32_t cmd = IC_DATA_CMD_RD;
        if(i == 0)
            cmd |= IC_DATA_CMD_RESTART;
        if(i == 3)
            cmd |= IC_DATA_CMD_STOP;
        wr(IC_DATA_CMD, cmd);
    }
    int done = 0;
    for(int i = 0; i < 1000; i++) {
        uint32_t st = rd(IC_RAW_INTR_STAT);
        if(st & IC_RAW_TX_ABRT) {
            uint32_t ab = rd(IC_TX_ABRT_SOURCE);
            if(!_quiet)
                slog("cs35l41: i2c addr=%02x reg=%08x abort=%08x\n",
                        addr, reg, (unsigned)ab);
            rd(IC_CLR_TX_ABRT);
            return -1;
        }
        if(st & IC_RAW_STOP_DET) {
            done = 1;
            break;
        }
        usleep(10);
    }
    if(!done) {
        slog("cs35l41: i2c addr=%02x reg=%08x timeout raw=%08x\n",
                addr, reg, (unsigned)rd(IC_RAW_INTR_STAT));
        return -1;
    }
    for(int i = 0; i < 500; i++) {
        if((rd(IC_RXFLR) & 0xffu) >= 4u)
            break;
        usleep(10);
    }
    uint32_t v = 0;
    for(int i = 0; i < 4; i++)
        v = (v << 8) | (rd(IC_DATA_CMD) & 0xffu);
    rd(IC_CLR_STOP_DET);
    *val = v;
    return 0;
}
static int i2c_write_reg_once(uint8_t addr, uint32_t reg, uint32_t val) {
    uint8_t b[8] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16),
            (uint8_t)(reg >> 8), (uint8_t)reg,
            (uint8_t)(val >> 24), (uint8_t)(val >> 16),
            (uint8_t)(val >> 8), (uint8_t)val };
    wr(IC_ENABLE, 0);
    for(int i = 0; i < 1000; i++) {
        if(!(rd(IC_ENABLE_STATUS) & 1u))
            break;
        usleep(10);
    }
    clear_irqs();
    wr(IC_TAR, addr & 0x7fu);
    wr(IC_ENABLE, IC_ENABLE_EN);
    if(wait_bits(IC_ENABLE_STATUS, 1u, 1u) != 0)
        return -1;
    for(int i = 0; i < 8; i++) {
        uint32_t cmd = b[i];
        if(i == 7)
            cmd |= IC_DATA_CMD_STOP;
        wr(IC_DATA_CMD, cmd);
    }
    for(int i = 0; i < 1000; i++) {
        uint32_t st = rd(IC_RAW_INTR_STAT);
        if(st & IC_RAW_TX_ABRT) {
            if(!_quiet)
                slog("cs35l41: i2c wr addr=%02x reg=%08x abort=%08x\n",
                        addr, reg, (unsigned)rd(IC_TX_ABRT_SOURCE));
            rd(IC_CLR_TX_ABRT);
            return -1;
        }
        if(st & IC_RAW_STOP_DET) {
            rd(IC_CLR_STOP_DET);
            return 0;
        }
        usleep(10);
    }
    if(!_quiet)
        slog("cs35l41: i2c wr addr=%02x reg=%08x timeout raw=%08x\n",
                addr, reg, (unsigned)rd(IC_RAW_INTR_STAT));
    return -1;
}
static int i2c_write_reg(uint8_t addr, uint32_t reg, uint32_t val) {
    int oldq = _quiet;
    int r = -1;
    for(int i = 0; i < 21; i++) {
        r = i2c_write_reg_once(addr, reg, val);
        if(r == 0) {
            _quiet = oldq;
            return 0;
        }
        if(i == 0)
            _quiet = 1;
        if(i < 20)
            usleep(1000);
    }
    _quiet = oldq;
    return r;
}
static int cs35_wait_boot(uint8_t addr, uint32_t *sts4, uint32_t *sts3) {
    uint32_t v = 0;
    _quiet = 1;
    for(int i = 0; i < 1000; i++) {
        if(i2c_read_reg(addr, CS35_IRQ1_STS4, &v) == 0 && (v & 2u))
            break;
        usleep(100);
    }
    _quiet = 0;
    *sts4 = v;
    uint32_t v3 = 0;
    i2c_read_reg(addr, CS35_IRQ1_STS3, &v3);
    *sts3 = v3;
    return (v & 2u) ? 0 : -1;
}
typedef struct { uint32_t reg; uint8_t shift; uint8_t size; } cs_otp_elem_t;
static const cs_otp_elem_t _otp_map_1[] = {
    {0x00002030,0,4},{0x00002030,7,1},{0x0000208c,24,6},{0x00002090,14,4},
    {0x00002090,10,4},{0x0000300c,11,4},{0x0000394c,23,2},{0x00003950,0,7},
    {0x00003950,8,7},{0x00003950,16,8},{0x00003950,24,8},{0x00003954,0,7},
    {0x00003954,8,7},{0x00003954,16,8},{0x00003954,24,8},{0x00003958,0,7},
    {0x00003958,8,7},{0x00003958,16,8},{0x00003958,24,8},{0x0000395c,0,7},
    {0x0000395c,8,7},{0x0000395c,16,8},{0x0000395c,24,8},{0x0000416c,0,8},
    {0x00004160,0,7},{0x0000416c,8,8},{0x00004160,16,10},{0x0000416c,16,12},
    {0x0000416c,28,1},{0x00004170,0,6},{0x00004170,6,1},{0x00004170,8,6},
    {0x00004170,14,1},{0x00004170,16,9},{0x00004360,0,5},{0x00004360,6,9},
    {0x00004448,0,8},{0x00004448,8,8},{0x00004448,16,8},{0x00004448,24,8},
    {0x0000444c,0,3},{0x00006e30,0,5},{0x00006e30,8,5},{0x00006e30,16,5},
    {0x00006e30,24,5},{0x00006e34,0,5},{0x00006e34,8,5},{0x00006e34,16,5},
    {0x00006e34,24,5},{0x00006e38,0,5},{0x00006e38,8,5},{0x00006e38,16,5},
    {0x00006e38,24,5},{0x00006e3c,0,5},{0x00006e3c,8,5},{0x00006e3c,16,5},
    {0x00006e3c,24,5},{0x00006e40,0,5},{0x00006e40,8,5},{0x00006e40,16,5},
    {0x00006e40,24,5},{0x00006e44,0,5},{0x00006e48,0,10},{0x00006e48,10,10},
    {0x00006e48,20,10},{0x00006e4c,0,10},{0x00006e4c,10,10},{0x00006e4c,20,10},
    {0x00006e50,0,10},{0x00006e50,10,10},{0x00006e50,20,10},{0x00006e54,0,10},
    {0x00006e54,10,10},{0x00006e54,20,10},{0x00006e58,0,10},{0x00006e58,10,10},
    {0x00006e58,20,10},{0x00006e5c,0,10},{0x00006e5c,10,10},{0x00006e5c,20,10},
    {0x00006e60,0,10},{0x00006e60,10,10},{0x00006e60,20,10},{0x00006e64,0,10},
    {0x00007418,7,5},{0x0000741c,0,5},{0x0000741c,11,4},{0x0000741c,19,4},
    {0x00007434,17,1},{0x00007434,18,7},{0x00007068,0,9},{0x0000410c,7,1},
    {0x0000400c,0,7},{0x00000000,0,1},{0x00017040,0,8},{0x00017040,8,8},
    {0x00017040,16,8},{0x00017040,24,8},{0x00017044,0,24},
};
static uint32_t mask_lo(uint32_t n) {
    return n >= 31u ? 0xffffffffu : ((1u << (n + 1u)) - 1u);
}
static uint32_t mask_range(uint32_t hi, uint32_t lo) {
    return mask_lo(hi) & (lo == 0u ? 0xffffffffu : ~mask_lo(lo - 1u));
}
static int cs35_read_retry(uint8_t addr, uint32_t reg, uint32_t *val) {
    int oldq = _quiet;
    int r = -1;
    for(int i = 0; i < 21; i++) {
        r = i2c_read_reg(addr, reg, val);
        if(r == 0) {
            _quiet = oldq;
            return 0;
        }
        if(i == 0)
            _quiet = 1;
        if(i < 20)
            usleep(1000);
    }
    _quiet = oldq;
    return r;
}
static int cs35_update_bits(uint8_t addr, uint32_t reg, uint32_t mask,
        uint32_t val) {
    uint32_t old = 0;
    if(cs35_read_retry(addr, reg, &old) != 0)
        return -1;
    if((old & mask) == (val & mask))
        return 0;
    uint32_t nv = (old & ~mask) | (val & mask);
    return i2c_write_reg(addr, reg, nv);
}
static int i2c_read_block(uint8_t addr, uint32_t reg, uint8_t *data, uint32_t len);
static int i2c_write_block(uint8_t addr, uint32_t reg, const uint8_t *data, uint32_t len);
static int cs35_errata_b2(uint8_t addr) {
    static const uint32_t r[10] = { CS35_VIMON_RST, 0x00004310u,
            CS35_VPVBST_FS, CS35_BST_DCM, CS35_YM_ACCEL, CS35_XM_ACCEL,
            CS35_PWR_CTRL2, CS35_AMP_GAIN, CS35_ASP_TX3, CS35_ASP_TX4 };
    static const uint32_t v[10] = { 0, 0, 0, 0x51u, 0, 0, 0, 0, 0, 0 };
    for(int i = 0; i < 8; i++) {
        if(i2c_write_reg(addr, r[i], v[i]) != 0)
            return -1;
    }
    uint8_t tail[8] = { 0 };
    if(i2c_write_block(addr, CS35_ASP_TX3, tail, sizeof(tail)) != 0)
        return -1;
    return i2c_write_reg(addr, CS35_CCM_CORE, 0);
}

static int cs35_otp_unpack(uint8_t addr) {
    uint32_t otp[32];
    int got = 0;
    {
        uint8_t b0[64], b1[64];
        if(i2c_read_block(addr, CS35_OTP_MEM0, b0, sizeof(b0)) == 0 &&
                i2c_read_block(addr, CS35_OTP_MEM0 + 64u, b1, sizeof(b1)) == 0) {
            for(int i = 0; i < 16; i++) {
                const uint8_t *p = b0 + i * 4;
                otp[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                        ((uint32_t)p[2] << 8) | (uint32_t)p[3];
            }
            for(int i = 0; i < 16; i++) {
                const uint8_t *p = b1 + i * 4;
                otp[16 + i] = ((uint32_t)p[0] << 24) |
                        ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) |
                        (uint32_t)p[3];
            }
            uint32_t chk0 = 0, chk1 = 0;
            if(cs35_read_retry(addr, CS35_OTP_MEM0, &chk0) == 0 &&
                    cs35_read_retry(addr, CS35_OTP_MEM0 + 4u, &chk1) == 0 &&
                    chk0 == otp[0] && chk1 == otp[1])
                got = 1;
        }
    }
    if(!got) {
        for(int i = 0; i < 32; i++) {
            if(cs35_read_retry(addr, CS35_OTP_MEM0 + (uint32_t)i * 4u,
                    &otp[i]) != 0)
                return -1;
        }
    }
    static uint32_t upd_reg[64], upd_mask[64], upd_val[64];
    int nupd = 0;
    int bit_offset = 16, word_offset = 2;
    for(uint32_t i = 0; i < sizeof(_otp_map_1) / sizeof(_otp_map_1[0]); i++) {
        uint32_t size = _otp_map_1[i].size;
        uint32_t otp_val = 0;
        if(bit_offset + (int)size - 1 >= 32) {
            otp_val = (otp[word_offset] &
                    mask_range(31u, (uint32_t)bit_offset)) >> bit_offset;
            otp_val |= (otp[++word_offset] &
                    mask_lo((uint32_t)(bit_offset + (int)size - 33))) <<
                    (32 - bit_offset);
            bit_offset += (int)size - 32;
        } else if(bit_offset + (int)size - 1 >= 0) {
            otp_val = (otp[word_offset] &
                    mask_range((uint32_t)(bit_offset + (int)size - 1),
                            (uint32_t)bit_offset)) >> bit_offset;
            bit_offset += (int)size;
        }
        if(bit_offset == 32) {
            bit_offset = 0;
            word_offset++;
        }
        uint32_t reg = _otp_map_1[i].reg;
        if(reg != 0) {
            uint32_t mask = mask_range(_otp_map_1[i].shift + size - 1u,
                    _otp_map_1[i].shift);
            uint32_t val = (otp_val << _otp_map_1[i].shift) & mask;
            int j;
            for(j = 0; j < nupd; j++) {
                if(upd_reg[j] == reg)
                    break;
            }
            if(j == nupd) {
                if(nupd >= 64)
                    return -1;
                upd_reg[nupd] = reg;
                upd_mask[nupd] = 0;
                upd_val[nupd] = 0;
                nupd++;
            }
            upd_mask[j] |= mask;
            upd_val[j] = (upd_val[j] & ~mask) | val;
        }
    }
    for(int a = 1; a < nupd; a++) {
        uint32_t r = upd_reg[a], m = upd_mask[a], v = upd_val[a];
        int b = a - 1;
        while(b >= 0 && upd_reg[b] > r) {
            upd_reg[b + 1] = upd_reg[b];
            upd_mask[b + 1] = upd_mask[b];
            upd_val[b + 1] = upd_val[b];
            b--;
        }
        upd_reg[b + 1] = r;
        upd_mask[b + 1] = m;
        upd_val[b + 1] = v;
    }
    for(int i = 0; i < nupd; ) {
        int j = i + 1;
        while(j < nupd && upd_reg[j] == upd_reg[j - 1] + 4u)
            j++;
        int len = j - i;
        int done = 0;
        if(len >= 2 && len <= 25) {
            uint8_t raw[100];
            if(i2c_read_block(addr, upd_reg[i], raw, (uint32_t)len * 4u) == 0) {
                int changed = 0;
                for(int k = 0; k < len; k++) {
                    uint8_t *p = raw + k * 4;
                    uint32_t old = ((uint32_t)p[0] << 24) |
                            ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) |
                            (uint32_t)p[3];
                    uint32_t nv = (old & ~upd_mask[i + k]) |
                            (upd_val[i + k] & upd_mask[i + k]);
                    if(nv != old)
                        changed = 1;
                    p[0] = (uint8_t)(nv >> 24);
                    p[1] = (uint8_t)(nv >> 16);
                    p[2] = (uint8_t)(nv >> 8);
                    p[3] = (uint8_t)nv;
                }
                if(!changed) {
                    done = 1;
                }
                else if(i2c_write_block(addr, upd_reg[i], raw,
                        (uint32_t)len * 4u) == 0) {
                    uint8_t chk[100];
                    if(i2c_read_block(addr, upd_reg[i], chk,
                            (uint32_t)len * 4u) == 0) {
                        int ok = 1;
                        for(int k = 0; k < len; k++) {
                            uint8_t *p = chk + k * 4;
                            uint32_t v = ((uint32_t)p[0] << 24) |
                                    ((uint32_t)p[1] << 16) |
                                    ((uint32_t)p[2] << 8) | (uint32_t)p[3];
                            if((v & upd_mask[i + k]) !=
                                    (upd_val[i + k] & upd_mask[i + k])) {
                                ok = 0;
                                break;
                            }
                        }
                        done = ok;
                    }
                }
            }
        }
        if(!done) {
            for(int k = i; k < j; k++) {
                if(cs35_update_bits(addr, upd_reg[k], upd_mask[k],
                        upd_val[k]) != 0)
                    return -1;
            }
        }
        i = j;
    }
    return 0;
}
static int cs35_boost_config(uint8_t addr) {
    uint8_t b[8];
    if(i2c_read_block(addr, CS35_BST_COEFF, b, sizeof(b)) != 0)
        return -1;
    uint32_t old0 = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
            ((uint32_t)b[2] << 8) | (uint32_t)b[3];
    uint32_t old1 = ((uint32_t)b[4] << 24) | ((uint32_t)b[5] << 16) |
            ((uint32_t)b[6] << 8) | (uint32_t)b[7];
    uint32_t nv0 = (old0 & ~0x0000ffffu) | 0x4932u;
    uint32_t nv1 = (old1 & ~0x0000ff03u) | 0x7500u;
    if(nv0 != old0 || nv1 != old1) {
        b[0] = (uint8_t)(nv0 >> 24);
        b[1] = (uint8_t)(nv0 >> 16);
        b[2] = (uint8_t)(nv0 >> 8);
        b[3] = (uint8_t)nv0;
        b[4] = (uint8_t)(nv1 >> 24);
        b[5] = (uint8_t)(nv1 >> 16);
        b[6] = (uint8_t)(nv1 >> 8);
        b[7] = (uint8_t)nv1;
        if(i2c_write_block(addr, CS35_BST_COEFF, b, sizeof(b)) != 0)
            return -1;
    }
    if(cs35_update_bits(addr, CS35_BST_PEAK, 0x7fu, 0x4au) != 0)
        return -1;
    if(cs35_update_bits(addr, CS35_PWR_CTRL2, 0x0030u, 0x0020u) != 0)
        return -1;
    return 0;
}
#define CS35_DSP_BASE   0x02b80000u
#define CS35_CCM_CORE_R 0x02bc1000u
#define CS35_DSP_MBOX2  0x00013004u
#define CS35_XM_PACK    0x02000000u
#define CS35_XM_UNPACK  0x02800000u
#define CS35_YM_PACK    0x02c00000u
#define CS35_YM_UNPACK  0x03400000u
#define CS35_PM_PACK    0x03800000u

typedef struct { uint32_t id, ver, xm_base, ym_base; } cs_alg_t;
static cs_alg_t _algs[8];
static int _alg_count;

static uint32_t be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
            ((uint32_t)p[2] << 8) | p[3];
}
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
            ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static uint8_t *read_file_all(const char *path, uint32_t *len) {
    int fd = open(path, O_RDONLY);
    if(fd < 0)
        return NULL;
    off_t n = lseek(fd, 0, SEEK_END);
    if(n <= 0 || n > 0x40000 || lseek(fd, 0, SEEK_SET) < 0) {
        close(fd);
        return NULL;
    }
    uint8_t *b = (uint8_t *)malloc((size_t)n);
    if(!b) {
        close(fd);
        return NULL;
    }
    int got = 0;
    while(got < (int)n) {
        int r = (int)read(fd, b + got, (size_t)((int)n - got));
        if(r <= 0)
            break;
        got += r;
    }
    close(fd);
    if(got != (int)n) {
        free(b);
        return NULL;
    }
    *len = (uint32_t)n;
    return b;
}
static int i2c_wait_stop(uint32_t timeout_us) {
    for(uint32_t i = 0; i < timeout_us / 50u + 1u; i++) {
        uint32_t st = rd(IC_RAW_INTR_STAT);
        if(st & IC_RAW_TX_ABRT) {
            uint32_t ab = rd(IC_TX_ABRT_SOURCE);
            rd(IC_CLR_TX_ABRT);
            if(!_quiet)
                slog("cs35l41: i2c burst abort=%08x\n", (unsigned)ab);
            return -1;
        }
        if(st & IC_RAW_STOP_DET) {
            rd(IC_CLR_STOP_DET);
            return 0;
        }
        usleep(10);
    }
    if(!_quiet)
        slog("cs35l41: i2c burst stop timeout raw=%08x\n",
                (unsigned)rd(IC_RAW_INTR_STAT));
    return -1;
}
static int i2c_write_block(uint8_t addr, uint32_t reg, const uint8_t *data, uint32_t len) {
    uint8_t hdr[4] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16),
            (uint8_t)(reg >> 8), (uint8_t)reg };
    if(len == 0) return 0;
    wr(IC_ENABLE, 0);
    for(int i = 0; i < 1000; i++) {
        if(!(rd(IC_ENABLE_STATUS) & 1u)) break;
        usleep(10);
    }
    clear_irqs();
    wr(IC_TAR, addr & 0x7fu);
    wr(IC_ENABLE, IC_ENABLE_EN);
    if(wait_bits(IC_ENABLE_STATUS, 1u, 1u) != 0) return -1;
    for(int i = 0; i < 4; i++) {
        while((rd(IC_TXFLR) & 0xffu) >= 120u) usleep(20);
        wr(IC_DATA_CMD, hdr[i]);
    }
    for(uint32_t i = 0; i < len; i++) {
        while((rd(IC_TXFLR) & 0xffu) >= 120u) usleep(20);
        uint32_t cmd = data[i];
        if(i + 1u == len) cmd |= IC_DATA_CMD_STOP;
        wr(IC_DATA_CMD, cmd);
    }
    return i2c_wait_stop(10000000u);
}
static int i2c_read_block(uint8_t addr, uint32_t reg, uint8_t *data, uint32_t len) {
    uint8_t hdr[4] = { (uint8_t)(reg >> 24), (uint8_t)(reg >> 16),
            (uint8_t)(reg >> 8), (uint8_t)reg };
    if(len == 0 || len > 100u) return -1;
    wr(IC_ENABLE, 0);
    for(int i = 0; i < 1000; i++) {
        if(!(rd(IC_ENABLE_STATUS) & 1u)) break;
        usleep(10);
    }
    clear_irqs();
    wr(IC_TAR, addr & 0x7fu);
    wr(IC_ENABLE, IC_ENABLE_EN);
    if(wait_bits(IC_ENABLE_STATUS, 1u, 1u) != 0) return -1;
    for(int i = 0; i < 4; i++) wr(IC_DATA_CMD, hdr[i]);
    for(uint32_t i = 0; i < len; i++) {
        uint32_t cmd = IC_DATA_CMD_RD;
        if(i == 0) cmd |= IC_DATA_CMD_RESTART;
        if(i + 1u == len) cmd |= IC_DATA_CMD_STOP;
        wr(IC_DATA_CMD, cmd);
    }
    if(i2c_wait_stop(1000000u) != 0) return -1;
    for(int i = 0; i < 500; i++) {
        if((rd(IC_RXFLR) & 0xffu) >= len) break;
        usleep(10);
    }
    for(uint32_t i = 0; i < len; i++) data[i] = (uint8_t)(rd(IC_DATA_CMD) & 0xffu);
    return 0;
}
static int cs35_dsp_write_mem(uint8_t addr, const uint8_t *file, uint32_t len,
        const char *tag) {
    if(len < 40 || memcmp(file, "WMFW", 4) != 0) {
        slog("cs35l41: dsp %s bad wmfw\n", tag);
        return -1;
    }
    uint32_t pos = le32(file + 4);
    while(pos + 8 <= len) {
        uint32_t type = be32(file + pos) & 0xffu;
        uint32_t off = le32(file + pos) & 0xffffffu;
        uint32_t blen = le32(file + pos + 4);
        if(blen > len - pos - 8) {
            slog("cs35l41: dsp %s block overflow type=%x\n", tag, type);
            return -1;
        }
        const uint8_t *data = file + pos + 8;
        uint32_t reg = 0;
        if(type == 0x10u) reg = CS35_PM_PACK + off * 5u;
        else if(type == 0x11u) reg = (CS35_XM_PACK + off * 3u) & ~3u;
        else if(type == 0x12u) reg = (CS35_YM_PACK + off * 3u) & ~3u;
        if(reg != 0) {
            if(i2c_write_block(addr, reg, data, blen) != 0) {
                slog("cs35l41: dsp %s write type=%x off=%x len=%u failed\n",
                        tag, type, off, blen);
                return -1;
            }
        }
        pos += 8u + blen;
    }
    return 0;
}
static int cs35_dsp_setup_algs(uint8_t addr, const char *tag) {
    uint8_t hdr[40];
    if(i2c_read_block(addr, CS35_XM_UNPACK, hdr, sizeof(hdr)) != 0) {
        slog("cs35l41: dsp %s read halo hdr failed\n", tag);
        return -1;
    }
    uint32_t n = be32(hdr + 36);
    slog("cs35l41: dsp %s halo xm_base=%x ym_base=%x n_algs=%u\n",
            tag, (unsigned)be32(hdr + 20), (unsigned)be32(hdr + 28), n);
    if(n == 0 || n > 8) return -1;
    uint8_t ah[8 * 24];
    uint32_t alen = n * 24u;
    if(i2c_read_block(addr, CS35_XM_UNPACK + 40u, ah, alen) != 0) {
        slog("cs35l41: dsp %s read alg hdrs failed len=%u\n", tag, alen);
        return -1;
    }
    _alg_count = (int)n;
    for(uint32_t i = 0; i < n; i++) {
        const uint8_t *p = ah + i * 24u;
        _algs[i].id = be32(p);
        _algs[i].ver = be32(p + 4);
        _algs[i].xm_base = be32(p + 8);
        _algs[i].ym_base = be32(p + 16);
    }
    return 0;
}
static int cs35_dsp_load_coeff(uint8_t addr, const uint8_t *file, uint32_t len,
        const char *tag) {
    if(len < 16 || memcmp(file, "WMDR", 4) != 0) {
        slog("cs35l41: dsp %s bad wmdr\n", tag);
        return -1;
    }
    uint32_t pos = 16;
    while(pos + 20 <= len) {
        uint32_t off = le16(file + pos);
        uint32_t type = le16(file + pos + 2);
        uint32_t id = le32(file + pos + 4);
        uint32_t blen = le32(file + pos + 16);
        if(blen > len - pos - 20) {
            slog("cs35l41: dsp %s coeff overflow type=%x\n", tag, type);
            return -1;
        }
        const uint8_t *data = file + pos + 20;
        if(type == 0x12u || type == 0x06u) {
            cs_alg_t *alg = NULL;
            for(int i = 0; i < _alg_count; i++)
                if(_algs[i].id == id) alg = &_algs[i];
            if(!alg) {
                slog("cs35l41: dsp %s coeff alg %x missing\n", tag, id);
                return -1;
            }
            uint32_t reg;
            if(type == 0x12u)
                reg = ((CS35_YM_PACK + alg->ym_base * 3u) & ~3u) + off;
            else
                reg = CS35_YM_UNPACK + alg->ym_base * 4u + off;
            if(i2c_write_block(addr, reg, data, blen) != 0) {
                slog("cs35l41: dsp %s coeff write type=%x failed\n", tag, type);
                return -1;
            }
        }
        pos += (blen + 20u + 3u) & ~3u;
    }
    return 0;
}
static int cs35_dsp_start(uint8_t addr, uint32_t *mbox2) {
    static const uint32_t mpu_regs[4] = {
        0x43000u, 0x43018u, 0x43030u, 0x43048u
    };
    if(i2c_write_reg(addr, CS35_DSP_BASE + 0x43140u, 0x5555u) != 0 ||
       i2c_write_reg(addr, CS35_DSP_BASE + 0x43140u, 0xaaaau) != 0)
        return -1;
    for(int b = 0; b < 4; b++) {
        uint32_t r = CS35_DSP_BASE + mpu_regs[b];
        i2c_write_reg(addr, r + 0x00u, 0xffffffffu);
        i2c_write_reg(addr, r + 0x04u, 0xffffffffu);
        i2c_write_reg(addr, r + 0x08u, 0xffffffffu);
        i2c_write_reg(addr, r + 0x0cu, 0xffffffffu);
        i2c_write_reg(addr, r + 0x14u, 0xffffffffu);
    }
    i2c_write_reg(addr, CS35_DSP_BASE + 0x43140u, 0);
    i2c_write_reg(addr, CS35_CCM_CORE_R, 0x201u);
    usleep(2000);
    i2c_write_reg(addr, CS35_CCM_CORE_R, 0x1u);
    usleep(10000);
    *mbox2 = 0;
    int r = cs35_read_retry(addr, CS35_DSP_MBOX2, mbox2);
    return r;
}
static int cs35_dsp_load(uint8_t addr) {
    uint32_t wlen = 0, clen = 0;
    uint8_t *wmfw = read_file_all(
            "/usr/lib/firmware/cirrus/cs35l41-dsp1-spk-prot.wmfw", &wlen);
    uint8_t *coeff = read_file_all(
            "/usr/lib/firmware/cirrus/cs35l41-dsp1-spk-prot.bin", &clen);
    char tag[16];
    snprintf(tag, sizeof(tag), "%02x", addr);
    if(!wmfw || !coeff) {
        slog("cs35l41: dsp %s firmware file missing\n", tag);
        free(wmfw); free(coeff);
        return -1;
    }
    int r = cs35_dsp_write_mem(addr, wmfw, wlen, tag);
    int a = r == 0 ? cs35_dsp_setup_algs(addr, tag) : -1;
    int c = a == 0 ? cs35_dsp_load_coeff(addr, coeff, clen, tag) : -1;
    uint32_t mbox = 0;
    int s = c == 0 ? cs35_dsp_start(addr, &mbox) : -1;
    int pause_sts = -1;
    if(s == 0) {
        i2c_write_reg(addr, 0x00013020u, 1u);
        for(int i = 0; i < 100; i++) {
            uint32_t st = 0;
            if(cs35_read_retry(addr, CS35_DSP_MBOX2, &st) == 0 && st == 1u) {
                pause_sts = 1;
                break;
            }
            usleep(1000);
        }
    }
    slog("cs35l41: dsp %s wmfw=%d algs=%d coeff=%d start=%d mbox2=%08x pause=%d\n",
            tag, r, _alg_count, c, s, (unsigned)mbox, pause_sts);
    free(wmfw); free(coeff);
    return (r == 0 && a == 0 && c == 0 && s == 0 && pause_sts == 1) ? 0 : -1;
}


static int cs35_dsp_mailbox(uint8_t addr, uint32_t cmd, uint32_t expect) {
    if(i2c_write_reg(addr, 0x00013020u, cmd) != 0)
        return -1;
    for(int i = 0; i < 200; i++) {
        uint32_t st = 0;
        if(cs35_read_retry(addr, CS35_DSP_MBOX2, &st) == 0 && st == expect)
            return 0;
        usleep(1000);
    }
    return -1;
}
static uint32_t cs35_play_val(uint32_t reg, uint32_t v, int use_dsp) {
    if(use_dsp) {
        if(reg == CS35_SP_HIZ) v = 3u;
        else if(reg == CS35_DAC_SRC) v = 0x32u;
        else if(reg == CS35_ASP_TX3) v = 0x28u;
        else if(reg == CS35_ASP_TX4) v = 0x29u;
        else if(reg == CS35_DSP_RX5) v = 0x28u;
        else if(reg == CS35_DSP_RX6) v = 0x29u;
        else if(reg == CS35_SP_ENABLE) v = 0x00010001u;
    }
    return v;
}
static int cs35_play_setup(uint8_t addr, int use_dsp) {
    static const uint32_t regs[] = { CS35_PLL_CLK, CS35_DSP_CLK,
            CS35_GCLK_CTRL, CS35_SP_RATE, CS35_SP_FMT, CS35_SP_TX_WL,
            CS35_SP_RX_WL, CS35_ASP_TX1, CS35_ASP_TX2, CS35_DSP_RX3,
            CS35_DSP_RX4, CS35_SP_HIZ, CS35_DAC_SRC, CS35_ASP_TX3,
            CS35_ASP_TX4, CS35_DSP_RX5, CS35_DSP_RX6, CS35_SP_ENABLE,
            CS35_DSP_RX1, CS35_DSP_RX2 };
    static const uint32_t vals[] = { 0x00000430u, 0x00000003u,
            0x00000003u, 0x00000021u, 0x20200200u, 0x00000018u,
            0x00000018u, 0x00000018u, 0x00000019u, 0x00000018u,
            0x00000019u, 0x00000002u, 0x00000008u, 0x00000000u,
            0x00000000u, 0x00000020u, 0x00000021u, 0x00010000u,
            0x00000008u, 0x00000008u };
    uint32_t n = sizeof(regs) / sizeof(regs[0]);
    for(uint32_t i = 0; i < n; ) {
        uint32_t j = i + 1;
        while(j < n && regs[j] == regs[j - 1] + 4u)
            j++;
        uint32_t run = j - i;
        if(run >= 2) {
            uint8_t raw[32];
            for(uint32_t k = 0; k < run; k++) {
                uint32_t v = cs35_play_val(regs[i + k], vals[i + k],
                        use_dsp);
                raw[k * 4u + 0] = (uint8_t)(v >> 24);
                raw[k * 4u + 1] = (uint8_t)(v >> 16);
                raw[k * 4u + 2] = (uint8_t)(v >> 8);
                raw[k * 4u + 3] = (uint8_t)v;
            }
            if(i2c_write_block(addr, regs[i], raw, run * 4u) != 0)
                return -1;
        }
        else if(i2c_write_reg(addr, regs[i],
                cs35_play_val(regs[i], vals[i], use_dsp)) != 0) {
            return -1;
        }
        i = j;
    }
    if(cs35_update_bits(addr, CS35_PWR_CTRL2, use_dsp ? 0x3001u : 1u,
            use_dsp ? 0x3001u : 1u) != 0)
        return -1;
    if(use_dsp && cs35_dsp_mailbox(addr, 2u, 0u) != 0) {
        slog("cs35l41: dsp %02x resume timeout\n", addr);
        return -1;
    }
    return 0;
}
static int cs35_global_enable(uint8_t addr, uint32_t *sts1_out) {
    if(cs35_update_bits(addr, CS35_PWR_CTRL1, 1u, 1u) != 0)
        return -1;
    uint32_t v = 0;
    int ok = -1;
    _quiet = 1;
    for(int i = 0; i < 1000; i++) {
        if(cs35_read_retry(addr, CS35_IRQ1_STS1, &v) == 0 &&
                (v & CS35_PUP_DONE)) {
            ok = 0;
            break;
        }
        usleep(100);
    }
    _quiet = 0;
    if(ok == 0)
        i2c_write_reg(addr, CS35_IRQ1_STS1, CS35_PUP_DONE);
    *sts1_out = v;
    return ok;
}

static int _dsp_count;
static int cs35_init_one(uint8_t addr) {
    uint32_t sts4 = 0, sts3 = 0;
    if(i2c_write_reg(addr, CS35_SFT_RESET, CS35_SOFT_RESET) != 0) {
        slog("cs35l41: %02x soft reset write failed\n", addr);
        return -1;
    }
    if(cs35_wait_boot(addr, &sts4, &sts3) != 0) {
        slog("cs35l41: %02x boot timeout sts4=%08x\n", addr, (unsigned)sts4);
        return -1;
    }
    if(i2c_write_reg(addr, CS35_TEST_KEY, 0x55u) != 0 ||
            i2c_write_reg(addr, CS35_TEST_KEY, 0xaau) != 0) {
        slog("cs35l41: %02x unlock failed\n", addr);
        return -1;
    }
    int er = cs35_errata_b2(addr);
    int otp = er == 0 ? cs35_otp_unpack(addr) : -1;
    if(i2c_write_reg(addr, CS35_TEST_KEY, 0xccu) != 0 ||
            i2c_write_reg(addr, CS35_TEST_KEY, 0x33u) != 0) {
        slog("cs35l41: %02x lock failed\n", addr);
        return -1;
    }
    if(er != 0 || otp != 0) {
        slog("cs35l41: %02x errata=%d otp=%d\n", addr, er, otp);
        return -1;
    }
    if(cs35_boost_config(addr) != 0) {
        slog("cs35l41: %02x boost config failed\n", addr);
        return -1;
    }
    int dsp = cs35_dsp_load(addr) == 0;
    if(dsp)
        _dsp_count++;
    if(cs35_play_setup(addr, dsp) != 0) {
        slog("cs35l41: %02x play setup failed\n", addr);
        return -1;
    }
    uint32_t sts1 = 0;
    if(cs35_global_enable(addr, &sts1) != 0) {
        slog("cs35l41: %02x global enable failed sts1=%08x\n", addr,
                (unsigned)sts1);
        return -1;
    }
    i2c_write_reg(addr, CS35_AMP_DVOL, 0x00008000u);
    i2c_write_reg(addr, CS35_AMP_GAIN, 0x00000084u);
    return 0;
}

static int _state;
static int _mute_state = -1;
int bsp_cs35l41_init(void) {
    if(_state > 0)
        return 0;
    if(syscall3(SYS_MEM_MAP_NOCACHE, I2C_VA, (ewokos_addr_t)I2C_BASE,
            I2C_SIZE) != I2C_VA) {
        slog("cs35l41: i2c map failed\n");
        return -1;
    }
    _r = (volatile uint8_t *)(uintptr_t)I2C_VA;
    bsp_gpio_init();
    bsp_gpio_config(GPIO_RESET_PIN, GPIO_OUTPUT);
    bsp_gpio_pull(GPIO_RESET_PIN, GPIO_PULL_UP);
    bsp_gpio_write(GPIO_RESET_PIN, 0);
    usleep(10000);
    uint8_t lo = bsp_gpio_read(GPIO_RESET_PIN);
    bsp_gpio_write(GPIO_RESET_PIN, 1);
    usleep(30000);
    uint8_t hi = bsp_gpio_read(GPIO_RESET_PIN);
    slog("cs35l41: gpio29 reset_low/high=%u/%u spkid139=%u\n",
            (unsigned)lo, (unsigned)hi, (unsigned)bsp_gpio_read(GPIO_SPKID_PIN));
    if(rd(IC_COMP_TYPE) != 0x44570140u) {
        slog("cs35l41: unexpected i2c controller type=%08x\n",
                (unsigned)rd(IC_COMP_TYPE));
        return -1;
    }
    if(i2c_init() != 0) {
        slog("cs35l41: i2c init failed\n");
        return -1;
    }
    static const uint8_t addrs[] = {0x40, 0x41};
    for(uint32_t i = 0; i < 2; i++) {
        uint32_t devid = 0, revid = 0;
        if(cs35_read_retry(addrs[i], 0x00000000u, &devid) != 0 ||
                cs35_read_retry(addrs[i], 0x00000004u, &revid) != 0 ||
                ((devid & 0xffffffu) != 0x35a40u &&
                 (devid & 0xffffffu) != 0x35b40u)) {
            slog("cs35l41: amp%u probe failed devid=%08x\n",
                    i, (unsigned)devid);
            return -1;
        }
    }
    for(uint32_t i = 0; i < 2; i++) {
        if(cs35_init_one(addrs[i]) != 0) {
            slog("cs35l41: amp%u init failed\n", i);
            return -1;
        }
    }
    _state = 1;
    _mute_state = 0;
    slog("cs35l41: initialized 2 amps at 0x40/0x41\n");
    return 0;
}

int bsp_cs35l41_set_mute(int mute) {
    if(_state <= 0)
        return -1;
    int want = mute ? 1 : 0;
    if(_mute_state == want)
        return 0;
    static const uint8_t addrs[] = {0x40, 0x41};
    if(mute) {
        for(uint32_t i = 0; i < 2; i++) {
            i2c_write_reg(addrs[i], CS35_AMP_GAIN, 0x00000000u);
            i2c_write_reg(addrs[i], CS35_AMP_DVOL, 0x0000a678u);
            if(_dsp_count > 0 && cs35_dsp_mailbox(addrs[i], 1u, 1u) != 0)
                slog("cs35l41: dsp %02x pause timeout\n", addrs[i]);
        }
    } else {
        for(uint32_t i = 0; i < 2; i++) {
            i2c_write_reg(addrs[i], CS35_AMP_DVOL, 0x00008000u);
            i2c_write_reg(addrs[i], CS35_AMP_GAIN, 0x00000084u);
            if(_dsp_count > 0 && cs35_dsp_mailbox(addrs[i], 2u, 0u) != 0)
                slog("cs35l41: dsp %02x resume timeout\n", addrs[i]);
        }
    }
    _mute_state = want;
    slog("cs35l41: %s\n", mute ? "muted" : "unmuted");
    return 0;
}

int bsp_cs35l41_ready(void) {
    return _state > 0 ? 1 : 0;
}
