#ifndef MTT_E300_BSP_I2C_H
#define MTT_E300_BSP_I2C_H

#include <stdint.h>

int32_t bsp_i2c_init(uint32_t base_phys);
int32_t bsp_i2c_probe(uint8_t addr);
int32_t bsp_i2c_write(uint8_t addr, const uint8_t* data, uint32_t len);
int32_t bsp_i2c_read(uint8_t addr, uint8_t* data, uint32_t len);
int32_t bsp_i2c_write_read(uint8_t addr, const uint8_t* wdata,
        uint32_t wlen, uint8_t* rdata, uint32_t rlen);

#endif
