/* AMD AMDI0030 GPIO/pinctrl driver (256 pins, 4-byte pin registers). */
#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/syscall.h>
#include <ewoksys/mmio.h>
#include <stdint.h>

#define GPIO_PAGE   0xfed81000ULL
#define GPIO_BASE   0xfed81500ULL
#define GPIO_OFFSET (GPIO_BASE - GPIO_PAGE)
#define GPIO_VA     0x8200D60000ULL
#define GPIO_SIZE   0x400u
#define GPIO_PINS   256u
#define REG_OUT_VAL (1u << 22)
#define REG_OUT_EN  (1u << 23)
#define REG_PULL_UP (1u << 20)
#define REG_PULL_DN (1u << 21)
#define REG_PIN_STS (1u << 16)

static volatile uint32_t *_gpio;

void bsp_gpio_init(void) {
    if(_gpio != NULL)
        return;
    if(syscall3(SYS_MEM_MAP_NOCACHE, GPIO_VA, (ewokos_addr_t)GPIO_PAGE,
            (uint32_t)(GPIO_OFFSET + GPIO_SIZE)) != GPIO_VA)
        return;
    _gpio = (volatile uint32_t *)(uintptr_t)(GPIO_VA + GPIO_OFFSET);
}

static int gpio_pin(int32_t no) {
    return _gpio != NULL && no >= 0 && (uint32_t)no < GPIO_PINS;
}

void bsp_gpio_config(int32_t bsp_gpio_no, int32_t bsp_gpio_sel) {
    if(!gpio_pin(bsp_gpio_no))
        return;
    uint32_t v = _gpio[bsp_gpio_no];
    if(bsp_gpio_sel == GPIO_OUTPUT)
        v |= REG_OUT_EN;
    else
        v &= ~REG_OUT_EN;
    _gpio[bsp_gpio_no] = v;
    __sync_synchronize();
}

void bsp_gpio_pull(int32_t bsp_gpio_no, int32_t pull_dir) {
    if(!gpio_pin(bsp_gpio_no))
        return;
    uint32_t v = _gpio[bsp_gpio_no];
    v &= ~(REG_PULL_UP | REG_PULL_DN);
    if(pull_dir == GPIO_PULL_UP)
        v |= REG_PULL_UP;
    else if(pull_dir == GPIO_PULL_DOWN)
        v |= REG_PULL_DN;
    _gpio[bsp_gpio_no] = v;
    __sync_synchronize();
}

void bsp_gpio_write(int32_t bsp_gpio_no, int32_t value) {
    if(!gpio_pin(bsp_gpio_no))
        return;
    uint32_t v = _gpio[bsp_gpio_no];
    if(value)
        v |= REG_OUT_VAL;
    else
        v &= ~REG_OUT_VAL;
    v |= REG_OUT_EN;
    _gpio[bsp_gpio_no] = v;
    __sync_synchronize();
}

uint8_t bsp_gpio_read(int32_t bsp_gpio_no) {
    if(!gpio_pin(bsp_gpio_no))
        return 0;
    return (_gpio[bsp_gpio_no] & REG_PIN_STS) ? 1 : 0;
}

