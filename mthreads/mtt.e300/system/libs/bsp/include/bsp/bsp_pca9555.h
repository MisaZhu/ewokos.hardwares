#ifndef MTT_E300_BSP_PCA9555_H
#define MTT_E300_BSP_PCA9555_H

#include <stdint.h>

#define PCA9555_I2C_BASE 0x70a000u
#define PCA9555_ADDR     0x24u

int32_t bsp_pca9555_init(void);
int32_t bsp_pca9555_read_reg(uint8_t reg, uint8_t* val);
int32_t bsp_pca9555_write_reg(uint8_t reg, uint8_t val);

#endif
