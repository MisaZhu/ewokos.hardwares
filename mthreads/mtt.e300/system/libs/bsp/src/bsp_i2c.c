#include <bsp/bsp_i2c.h>
#include <ewoksys/mmio.h>
#include <stddef.h>
#include <unistd.h>

/* M1000 I2C host controller register offsets (from the U-Boot mt_i2c
 * driver): 16-byte FIFO, controller at a 4KB MMIO window. */
#define I2C_REG_CTRL     0x00
#define I2C_REG_ADDR     0x04
#define I2C_REG_LEN      0x08
#define I2C_REG_CMD      0x0c
#define I2C_REG_TXFIFO   0x10
#define I2C_REG_RXFIFO   0x14
#define I2C_REG_STATUS   0x20
#define I2C_REG_TIMEOUT  0x28
#define I2C_REG_FIFOCTL  0x34

#define I2C_CTRL_ENABLE  0x00000100u
#define I2C_CTRL_READ    0x00020000u
#define I2C_CMD_READ     0x34u
#define I2C_CMD_WRITE    0x38u
#define I2C_FIFO_DEPTH   16u

#define I2C_ST_ERR_MASK  0x000000e3u
#define I2C_ST_DONE      0x00000004u
#define I2C_ST_TXEMPTY   0x00000010u
#define I2C_ST_STOP      0x00000008u

static uint8_t* _base;

static inline uint32_t r32(uint32_t off) {
    return get32((ewokos_addr_t)(_base + off));
}
static inline void w32(uint32_t off, uint32_t v) {
    put32((ewokos_addr_t)(_base + off), v);
}

int32_t bsp_i2c_init(uint32_t base_phys) {
    if (_mmio_base == 0)
        (void)mmio_map();
    if (_mmio_base == 0)
        return -1;
    _base = (uint8_t*)(uintptr_t)(_mmio_base + base_phys);
    w32(I2C_REG_CTRL, 0);
    w32(I2C_REG_CTRL, 0x21eu);
    w32(I2C_REG_TIMEOUT, 0xfffu);
    return 0;
}

static void i2c_enable_toggle(void) {
    uint32_t ctrl = r32(I2C_REG_CTRL) & ~I2C_CTRL_ENABLE;
    w32(I2C_REG_CTRL, ctrl);
    usleep(10);
    w32(I2C_REG_CTRL, ctrl | I2C_CTRL_ENABLE);
}

static int i2c_wait_status(uint32_t* status) {
    for (uint32_t i = 0; i < 4000; i++) {
        uint32_t st = r32(I2C_REG_STATUS);
        if (st != 0) {
            w32(I2C_REG_STATUS, st);
            *status = st;
            return 0;
        }
        if (i < 300) {
            for (volatile uint32_t j = 0; j < 20; j++)
                ;
        } else {
            usleep(10);
        }
    }
    return -1;
}

static int i2c_msg(uint8_t addr, int read, uint8_t* buf, uint32_t len) {
    if (_base == NULL || len == 0 || len > I2C_FIFO_DEPTH)
        return -1;
    i2c_enable_toggle();
    if (read) {
        w32(I2C_REG_CTRL, r32(I2C_REG_CTRL) | I2C_CTRL_READ);
        w32(I2C_REG_ADDR, (uint32_t)addr << 1);
        w32(I2C_REG_LEN, len << 16);
        w32(I2C_REG_CMD, I2C_CMD_READ);
    } else {
        w32(I2C_REG_CTRL, r32(I2C_REG_CTRL) & ~I2C_CTRL_READ);
        w32(I2C_REG_ADDR, (uint32_t)addr << 1);
        w32(I2C_REG_LEN, len);
        for (uint32_t i = 0; i < len; i++)
            w32(I2C_REG_TXFIFO, buf[i]);
        w32(I2C_REG_CMD, I2C_CMD_WRITE);
    }
    uint32_t st = 0;
    if (i2c_wait_status(&st) != 0)
        return -1;
    if (st & I2C_ST_ERR_MASK)
        return -1;
    if (read) {
        if (!(st & (I2C_ST_DONE | I2C_ST_TXEMPTY)))
            return -1;
        if (st & I2C_ST_TXEMPTY)
            w32(I2C_REG_FIFOCTL, r32(I2C_REG_FIFOCTL) | 2u);
        for (uint32_t i = 0; i < len; i++)
            buf[i] = (uint8_t)r32(I2C_REG_RXFIFO);
        if (st & I2C_ST_TXEMPTY)
            w32(I2C_REG_FIFOCTL, r32(I2C_REG_FIFOCTL) & ~2u);
        return 0;
    }
    if (!(st & (I2C_ST_DONE | I2C_ST_STOP)))
        return -1;
    return 0;
}

int32_t bsp_i2c_probe(uint8_t addr) {
    uint8_t dummy = 0;
    return i2c_msg(addr, 1, &dummy, 1);
}

int32_t bsp_i2c_write(uint8_t addr, const uint8_t* data, uint32_t len) {
    if (data == NULL || len == 0 || len > I2C_FIFO_DEPTH)
        return -1;
    return i2c_msg(addr, 0, (uint8_t*)(uintptr_t)data, len);
}

int32_t bsp_i2c_read(uint8_t addr, uint8_t* data, uint32_t len) {
    if (data == NULL || len == 0 || len > I2C_FIFO_DEPTH)
        return -1;
    return i2c_msg(addr, 1, data, len);
}

int32_t bsp_i2c_write_read(uint8_t addr, const uint8_t* wdata,
        uint32_t wlen, uint8_t* rdata, uint32_t rlen) {
    if (wdata == NULL || rdata == NULL || wlen == 0 || rlen == 0 ||
            wlen > I2C_FIFO_DEPTH || rlen > I2C_FIFO_DEPTH)
        return -1;
    if (i2c_msg(addr, 0, (uint8_t*)(uintptr_t)wdata, wlen) != 0)
        return -1;
    return i2c_msg(addr, 1, rdata, rlen);
}
