#include <bsp/bsp_gpio.h>
#include <gpio/gpio.h>
#include <ewoksys/syscall.h>
#include <stdint.h>
#include <unistd.h>

/*
 * Apple M4 (T8132) pinctrl GPIO banks:
 *   bank 0: nub  @ 0x3881f0000, 32 pins
 *   bank 1: smc  @ 0x38c820000, 18 pins
 *   bank 2: aop  @ 0x390824000, 57 pins
 *   bank 3: ap   @ 0x39a000000, 224 pins
 * gpio_no is the flattened 0..330 pin index across these banks.  pinctrl_ap
 * pins therefore start at offset 107.
 */
#define GPIO_VA_BASE 0x53c00000ULL
#define GPIO_BANK_STRIDE 0x4000u
#define GPIO_BANK_MAX 4
#define PMGR0_VA     0x53c20000ULL
#define PMGR0_PHYS   0x380700000ULL
#define PMGR0_SIZE   0x14000u
#define PMGR2_VA     0x53d80000ULL
#define PMGR2_PHYS   0x388280000ULL
#define PMGR2_SIZE   0x4000u
#define PMGR_AP_GPIO_OFF   0x120u  /* pinctrl@39a000000 (ps_gpio), PMGR0 */
#define PMGR_NUB_GPIO_OFF  0x90u   /* pinctrl@3881f0000 (ps_nub_gpio), PMGR2 */

#define GPIO_DATA         (1u << 0)
#define GPIO_MODE_MASK    (7u << 1)
#define GPIO_MODE_OUT     (1u << 1)
#define GPIO_MODE_IN_OFF  (7u << 1)
#define GPIO_PERIPH_MASK  (3u << 5)
#define GPIO_INPUT_ENABLE (1u << 9)
#define GPIO_LOCK         (1u << 21)

static const uint64_t _phys[GPIO_BANK_MAX] = {
    0x3881f0000ULL, 0x38c820000ULL, 0x390824000ULL, 0x39a000000ULL
};
static const uint32_t _npins[GPIO_BANK_MAX] = { 32, 18, 57, 224 };
static volatile uint8_t* _regs[GPIO_BANK_MAX];
static int _inited;

static void gpio_pmgr_domain_on(ewokos_addr_t va, uint32_t off) {
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(va + off);
    uint32_t v = *r;
    if (((v >> 4) & 0xfu) == 0xfu)
        return;
    v &= ~((1u << 28) | (1u << 8) | (1u << 9) | 0xfu);
    v |= 0xfu; /* target ACTIVE */
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    for (int i = 0; i < 1000; i++) {
        if (((*r >> 4) & 0xfu) == 0xfu)
            return;
        usleep(100);
    }
}

static void gpio_pmgr_power_on(void) {
    if (syscall3(SYS_MEM_MAP, PMGR0_VA, PMGR0_PHYS, PMGR0_SIZE) == PMGR0_VA)
        gpio_pmgr_domain_on(PMGR0_VA, PMGR_AP_GPIO_OFF);
    if (syscall3(SYS_MEM_MAP, PMGR2_VA, PMGR2_PHYS, PMGR2_SIZE) == PMGR2_VA)
        gpio_pmgr_domain_on(PMGR2_VA, PMGR_NUB_GPIO_OFF);
}

void bsp_gpio_init(void) {
    if (_inited)
        return;
    _inited = 1;
    gpio_pmgr_power_on();
    for (int i = 0; i < GPIO_BANK_MAX; i++) {
        uint64_t va = GPIO_VA_BASE + (uint64_t)i * GPIO_BANK_STRIDE;
        if (syscall3(SYS_MEM_MAP, va, _phys[i], 0x4000) == va)
            _regs[i] = (volatile uint8_t*)(uintptr_t)va;
    }
}

static volatile uint32_t* gpio_reg(int32_t no, int* bank, uint32_t* pin) {
    if (!_inited)
        bsp_gpio_init();
    if (no < 0)
        return 0;
    uint32_t idx = (uint32_t)no;
    for (int i = 0; i < GPIO_BANK_MAX; i++) {
        if (idx < _npins[i]) {
            if (_regs[i] == 0)
                return 0;
            *bank = i;
            *pin = idx;
            return (volatile uint32_t*)(_regs[i] + idx * 4u);
        }
        idx -= _npins[i];
    }
    return 0;
}

void bsp_gpio_config(int32_t gpio_no, int32_t gpio_sel) {
    int bank; uint32_t pin;
    volatile uint32_t* r = gpio_reg(gpio_no, &bank, &pin);
    if (!r)
        return;
    uint32_t v = *r;
    if (v & GPIO_LOCK)
        return;
    v &= ~(GPIO_MODE_MASK | GPIO_PERIPH_MASK | GPIO_INPUT_ENABLE);
    if (gpio_sel == GPIO_OUTPUT)
        v |= GPIO_MODE_OUT;
    else
        v |= GPIO_MODE_IN_OFF | GPIO_INPUT_ENABLE;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void bsp_gpio_set_func(int32_t gpio_no, uint32_t func) {
    int bank; uint32_t pin;
    volatile uint32_t* r = gpio_reg(gpio_no, &bank, &pin);
    if (!r)
        return;
    uint32_t v = *r;
    if (v & GPIO_LOCK)
        return;
    v &= ~GPIO_PERIPH_MASK;
    v |= ((func & 3u) << 5) | GPIO_INPUT_ENABLE;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void bsp_gpio_pull(int32_t gpio_no, int32_t pull_dir) {
    int bank; uint32_t pin;
    volatile uint32_t* r = gpio_reg(gpio_no, &bank, &pin);
    if (!r)
        return;
    uint32_t v = *r;
    if (v & GPIO_LOCK)
        return;
    v &= ~(3u << 7);
    if (pull_dir == GPIO_PULL_DOWN)
        v |= (1u << 7);
    else if (pull_dir == GPIO_PULL_UP)
        v |= (3u << 7);
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

void bsp_gpio_write(int32_t gpio_no, int32_t value) {
    int bank; uint32_t pin;
    volatile uint32_t* r = gpio_reg(gpio_no, &bank, &pin);
    if (!r)
        return;
    uint32_t v = *r;
    if (v & GPIO_LOCK)
        return;
    if (value)
        v |= GPIO_DATA;
    else
        v &= ~GPIO_DATA;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint8_t bsp_gpio_read(int32_t gpio_no) {
    int bank; uint32_t pin;
    volatile uint32_t* r = gpio_reg(gpio_no, &bank, &pin);
    if (!r)
        return 0;
    __asm__ volatile("dsb sy" ::: "memory");
    return (*r & 1u) ? 1 : 0;
}
