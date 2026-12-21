#include <bsp/bsp_fan.h>
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <stdint.h>

/* M1000 PWM controller1 (0x701000), channel 2 = board fan.
 * Register map observed from the vendor U-Boot pwm driver (32-bit access):
 *   0x00 enable mask (bit n = channel n)
 *   0x08 period ch0(low16)/ch1(high16), period_ns / 10
 *   0x0c period ch2(low16)/ch3(high16)
 *   0x14 duty bytes: ch0 at bits7:0, ch1 at 15:8, ch2 at 23:16
 *        duty byte = round(duty_ns * 256 / period_ns)
 * The carrier inverts the PWM drive: logical fan speed = 100 - duty%.
 */

#define PWM1_OFF        0x701000u
#define PWM_ENABLE_OFF  0x00u
#define PWM_PERIOD23_OFF 0x0cu
#define PWM_DUTY_OFF    0x14u
#define FAN_CHANNEL     2u
#define FAN_PERIOD_NS   10000u
#define FAN_PERIOD_CNT  (FAN_PERIOD_NS / 10u)

static volatile uint8_t* _pwm;

static uint32_t pwm_rd32(uint32_t off) {
    return *(volatile uint32_t*)(uintptr_t)(_pwm + off);
}
static void pwm_wr32(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(_pwm + off) = v;
    __asm__ volatile("dmb sy" ::: "memory");
}

int bsp_fan_init(void) {
    ewokos_addr_t base = mmio_map();
    if (base == 0)
        return -1;
    _pwm = (volatile uint8_t*)(uintptr_t)(base + PWM1_OFF);

    uint32_t en = pwm_rd32(PWM_ENABLE_OFF);
    uint32_t per = pwm_rd32(PWM_PERIOD23_OFF) & 0xffffu;
    if (per < 2 || per > 4000) {
        uint32_t w = pwm_rd32(PWM_PERIOD23_OFF);
        pwm_wr32(PWM_PERIOD23_OFF,
                (w & 0xffff0000u) | FAN_PERIOD_CNT);
    }
    if ((en & (1u << FAN_CHANNEL)) == 0) {
        pwm_wr32(PWM_ENABLE_OFF, en | (1u << FAN_CHANNEL));
    }
    return 0;
}

int bsp_fan_set_percent(int percent) {
    if (_pwm == NULL)
        return -1;
    if (percent < 0)
        percent = 0;
    if (percent > 100)
        percent = 100;
    uint32_t raw = (uint32_t)(100 - percent) * 256u + 50u;
    raw /= 100u;
    if (raw > 255u)
        raw = 255u;
    uint32_t per = pwm_rd32(PWM_PERIOD23_OFF);
    pwm_wr32(PWM_PERIOD23_OFF, (per & 0xffff0000u) | FAN_PERIOD_CNT);
    uint32_t duty = pwm_rd32(PWM_DUTY_OFF);
    duty &= ~(0xffu << (FAN_CHANNEL * 8u));
    duty |= raw << (FAN_CHANNEL * 8u);
    pwm_wr32(PWM_DUTY_OFF, duty);
    uint32_t en = pwm_rd32(PWM_ENABLE_OFF);
    pwm_wr32(PWM_ENABLE_OFF, en | (1u << FAN_CHANNEL));
    return 0;
}

int bsp_fan_status(int *percent, uint32_t *period_ns, uint32_t *raw_duty,
        int *enabled) {
    if (_pwm == NULL)
        return -1;
    uint32_t en = pwm_rd32(PWM_ENABLE_OFF);
    uint32_t per = pwm_rd32(PWM_PERIOD23_OFF) & 0xffffu;
    uint32_t raw = (pwm_rd32(PWM_DUTY_OFF) >> (FAN_CHANNEL * 8u)) & 0xffu;
    int pct = 100 - (int)((raw * 100u + 128u) / 256u);
    if (pct < 0)
        pct = 0;
    if (pct > 100)
        pct = 100;
    if (percent != NULL)
        *percent = pct;
    if (period_ns != NULL)
        *period_ns = per * 10u;
    if (raw_duty != NULL)
        *raw_duty = raw;
    if (enabled != NULL)
        *enabled = (en & (1u << FAN_CHANNEL)) != 0;
    return 0;
}
