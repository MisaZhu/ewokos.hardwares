#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/mmio.h>

/* M1000 GPIO/pinctrl register blocks (from the U-Boot control DTB):
 *   pinctrl sm   0x41000 (regs 0x000..0xa20)
 *   pinctrl peri 0x702000
 *   gpio_sm      0x41500 (sm pinctrl + 0x500)
 *   gpio_peri    0x702500
 * Local pin n has a 32-bit pad config register at base + n*4, a 2-bit
 * function-value field at base + 0x400 + (n/16)*4 (shift (n%16)*2; 0=GPIO),
 * and bitmaps in the GPIO block: +0x00 output value, +0x40 direction
 * (1=input, 0=output), +0x60 input level (32 pins per word). */
#define PINCTRL_SM_OFF    0x41000u
#define PINCTRL_PERI_OFF  0x702000u
#define GPIO_OFF          0x500u
#define GPIO_OUT          0x00u
#define GPIO_DIR          0x40u
#define GPIO_IN           0x60u
#define MUX_OFF           0x400u
#define GPIO_SM_PINS      21
#define GPIO_TOTAL_PINS   (21 + 217)

static volatile uint8_t* _gpio_sm;
static volatile uint8_t* _gpio_peri;
static volatile uint8_t* _p_sm;
static volatile uint8_t* _p_peri;

static int pin_base(int32_t gpio_no, volatile uint8_t** p,
        volatile uint8_t** g, uint32_t* local) {
    if (_gpio_sm == NULL)
        return -1;
    if (gpio_no < 0 || gpio_no >= GPIO_TOTAL_PINS)
        return -1;
    if (gpio_no < GPIO_SM_PINS) {
        *p = _p_sm; *g = _gpio_sm; *local = (uint32_t)gpio_no;
    } else {
        *p = _p_peri; *g = _gpio_peri;
        *local = (uint32_t)(gpio_no - GPIO_SM_PINS);
    }
    return 0;
}

void bsp_gpio_init(void) {
    if (_mmio_base == 0)
        (void)mmio_map();
    if (_mmio_base == 0)
        return;
    _p_sm = (volatile uint8_t*)(uintptr_t)(_mmio_base + PINCTRL_SM_OFF);
    _p_peri = (volatile uint8_t*)(uintptr_t)(_mmio_base + PINCTRL_PERI_OFF);
    _gpio_sm = (volatile uint8_t*)(uintptr_t)(_mmio_base + PINCTRL_SM_OFF + GPIO_OFF);
    _gpio_peri = (volatile uint8_t*)(uintptr_t)(_mmio_base + PINCTRL_PERI_OFF + GPIO_OFF);
}

static uint32_t peek32(volatile uint8_t* base, uint32_t off) {
    return get32((ewokos_addr_t)(uintptr_t)(base + off));
}
static void poke32(volatile uint8_t* base, uint32_t off, uint32_t v) {
    put32((ewokos_addr_t)(uintptr_t)(base + off), v);
}
static void gpio_bit_write(volatile uint8_t* g, uint32_t roff,
        uint32_t local, int set) {
    uint32_t word = local >> 5;
    uint32_t bit = 1u << (local & 31u);
    uint32_t v = peek32(g, roff + word * 4u);
    if (set)
        v |= bit;
    else
        v &= ~bit;
    poke32(g, roff + word * 4u, v);
}
static void gpio_mux_set(volatile uint8_t* p, uint32_t local, uint32_t mux) {
    uint32_t off = MUX_OFF + (local >> 4) * 4u;
    uint32_t shift = (local & 15u) * 2u;
    uint32_t v = peek32(p, off);
    v = (v & ~(3u << shift)) | ((mux & 3u) << shift);
    poke32(p, off, v);
}

void bsp_gpio_config(int32_t gpio_no, int32_t gpio_sel) {
    volatile uint8_t *p, *g;
    uint32_t local;
    if (pin_base(gpio_no, &p, &g, &local) != 0)
        return;
    if (gpio_sel != GPIO_INPUT && gpio_sel != GPIO_OUTPUT)
        return;
    gpio_mux_set(p, local, 0); /* function 0 = GPIO */
    /* direction bitmap: 1 = input, 0 = output */
    gpio_bit_write(g, GPIO_DIR, local, gpio_sel == GPIO_INPUT);
}

void bsp_gpio_pull(int32_t gpio_no, int32_t pull_dir) {
    volatile uint8_t *p, *g;
    uint32_t local;
    if (pin_base(gpio_no, &p, &g, &local) != 0)
        return;
    uint32_t v = peek32(p, local * 4u);
    v = (v & ~3u) | ((uint32_t)pull_dir & 3u);
    /* bit5 enables the pad bias in the M1000 pad config */
    if ((pull_dir & 3) != 0)
        v |= (1u << 5);
    else
        v &= ~(1u << 5);
    v |= (1u << 6);
    poke32(p, local * 4u, v);
}

void bsp_gpio_write(int32_t gpio_no, int32_t value) {
    volatile uint8_t *p, *g;
    uint32_t local;
    if (pin_base(gpio_no, &p, &g, &local) != 0)
        return;
    gpio_bit_write(g, GPIO_OUT, local, value != 0);
}

uint8_t bsp_gpio_read(int32_t gpio_no) {
    volatile uint8_t *p, *g;
    uint32_t local;
    if (pin_base(gpio_no, &p, &g, &local) != 0)
        return 0;
    uint32_t word = local >> 5;
    uint32_t bit = 1u << (local & 31u);
    return (peek32(g, GPIO_IN + word * 4u) & bit) != 0 ? 1 : 0;
}
