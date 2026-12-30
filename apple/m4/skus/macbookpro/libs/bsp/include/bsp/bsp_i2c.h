#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    volatile uint8_t* regs;
    uint32_t clk_div;
    uint32_t rev;
    int ready;
} bsp_i2c_t;

/* index 0: i2c1 @ 0x3ad014000 (CS42L84); index 1: i2c3 @ 0x3ad01c000 (SN012776);
 * index 2: i2c0 @ 0x3ad010000 (HDMI pcon0); index 3: i2c4 @ 0x3ad020000 (display peripherals). */
int bsp_i2c_init(bsp_i2c_t* bus, int index);
int bsp_i2c_transfer(bsp_i2c_t* bus, uint8_t addr7,
        const uint8_t* wbuf, uint32_t wlen,
        uint8_t* rbuf, uint32_t rlen);

int bsp_i2c_reg8_read8(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg, uint8_t* val);
int bsp_i2c_reg8_write8(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg, uint8_t val);
int bsp_i2c_reg8_read(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg,
        uint8_t* buf, uint32_t len);
int bsp_i2c_reg8_write(bsp_i2c_t* bus, uint8_t addr7, uint8_t reg,
        const uint8_t* buf, uint32_t len);

int bsp_i2c_reg16_read8(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg, uint8_t* val);
int bsp_i2c_reg16_write8(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg, uint8_t val);
int bsp_i2c_reg16_read(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg,
        uint8_t* buf, uint32_t len);
int bsp_i2c_reg16_write(bsp_i2c_t* bus, uint8_t addr7, uint16_t reg,
        const uint8_t* buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif
