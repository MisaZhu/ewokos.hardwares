#include "gpio/gpio.h"
#include "bsp/bsp_gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* No verified sunxi GPIO implementation yet: safe no-op stubs for the
 * shared libgpio, same convention as miyoo/qemu.virt (and bsp_usb). */

void bsp_gpio_init(void) {
}

void bsp_gpio_config(int32_t gpio_no, int32_t gpio_sel) {
    (void)gpio_no; (void)gpio_sel;
}

void bsp_gpio_pull(int32_t gpio_no, int32_t pull_dir) {
    (void)gpio_no; (void)pull_dir;
}

void bsp_gpio_write(int32_t gpio_no, int32_t value) {
    (void)gpio_no; (void)value;
}

uint8_t bsp_gpio_read(int32_t gpio_no) {
    (void)gpio_no;
    return 0;
}

#ifdef __cplusplus
}
#endif