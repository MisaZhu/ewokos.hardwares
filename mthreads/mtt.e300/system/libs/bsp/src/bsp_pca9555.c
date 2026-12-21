#include <bsp/bsp_pca9555.h>
#include <bsp/bsp_i2c.h>
#include <stddef.h>

int32_t bsp_pca9555_init(void) {
    if (bsp_i2c_init(PCA9555_I2C_BASE) != 0)
        return -1;
    return bsp_i2c_probe(PCA9555_ADDR);
}

int32_t bsp_pca9555_read_reg(uint8_t reg, uint8_t* val) {
    if (val == NULL)
        return -1;
    return bsp_i2c_write_read(PCA9555_ADDR, &reg, 1, val, 1);
}

int32_t bsp_pca9555_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = { reg, val };
    return bsp_i2c_write(PCA9555_ADDR, buf, 2);
}
