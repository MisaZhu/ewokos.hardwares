/*
 * MacBook Pro (J604) keyboard backlight on fpwm1 channel 0.
 *
 * Linux pwm-apple register layout:
 *   CTRL 0x00: ENABLE bit0, UPDATE bit5, OUTPUT_ENABLE bit14
 *   OFF_CYCLES 0x18, ON_CYCLES 0x1c
 * J604 DTS kbd_led: period 40000 ns, max-brightness 255,
 * min-duty-cycle-bp 542, max-duty-cycle-bp 3500; fpwm clock is 24 MHz.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <ewoksys/syscall.h>
#include <ewoksys/vdevice.h>

#define PMGR0_PHYS 0x380700000ULL
#define PMGR0_SIZE 0x14000u
#define PMGR0_VA   0x55200000ULL
#define PMGR_PMS_FPWM1_OFF 0x148u
#define PMGR_FPWM1_OFF     0x278u

#define FPWM1_PHYS 0x3ad044000ULL
#define FPWM1_SIZE 0x4000u
#define FPWM1_VA   0x55210000ULL

#define PWM_CTRL        0x00u
#define PWM_OFF_CYCLES  0x18u
#define PWM_ON_CYCLES   0x1cu
#define PWM_CTRL_ENABLE        (1u << 0)
#define PWM_CTRL_UPDATE        (1u << 5)
#define PWM_CTRL_OUTPUT_ENABLE (1u << 14)

#define PWM_CLK_HZ     24000000ULL
#define PWM_PERIOD_NS  40000ULL
#define KBD_MIN_DUTY_BP 542ULL
#define KBD_MAX_DUTY_BP 3500ULL

static volatile uint8_t* _pmgr;
static volatile uint8_t* _fpwm;
static int _brightness = -1;
static int _saved_brightness = -1;
static int _sleeping;
static int _ready;

static void delay_us(uint32_t us) {
    usleep(us);
}

static int pmgr_domain_on(uint32_t off) {
    volatile uint32_t* r = (volatile uint32_t*)(uintptr_t)(_pmgr + off);
    uint32_t v = *r;
    if (((v >> 4) & 0xfu) == 0xfu)
        return 0;
    v &= ~((1u << 28) | (1u << 8) | (1u << 9) | 0xfu);
    v |= 0xfu;
    *r = v;
    __asm__ volatile("dsb sy" ::: "memory");
    for (int i = 0; i < 1000; i++) {
        if (((*r >> 4) & 0xfu) == 0xfu)
            return 0;
        delay_us(100);
    }
    return -1;
}

static uint32_t pwm_rd(uint32_t off) {
    return *(volatile uint32_t*)(uintptr_t)(_fpwm + off);
}

static void pwm_wr(uint32_t off, uint32_t v) {
    *(volatile uint32_t*)(uintptr_t)(_fpwm + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static int kbdlight_init(void) {
    if (_ready)
        return 0;
    if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)PMGR0_VA,
            (ewokos_addr_t)PMGR0_PHYS, (ewokos_addr_t)PMGR0_SIZE) !=
            (ewokos_addr_t)PMGR0_VA)
        return -1;
    _pmgr = (volatile uint8_t*)(uintptr_t)PMGR0_VA;
    if (pmgr_domain_on(PMGR_PMS_FPWM1_OFF) != 0 ||
            pmgr_domain_on(PMGR_FPWM1_OFF) != 0)
        return -1;
    if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)FPWM1_VA,
            (ewokos_addr_t)FPWM1_PHYS, (ewokos_addr_t)FPWM1_SIZE) !=
            (ewokos_addr_t)FPWM1_VA)
        return -1;
    _fpwm = (volatile uint8_t*)(uintptr_t)FPWM1_VA;
    _ready = 1;
    return 0;
}

static void kbdlight_apply(int level) {
    if (kbdlight_init() != 0) {
        printf("kbdlightd: fpwm1 map failed\n");
        return;
    }
    if (level < 0)
        level = 0;
    if (level > 255)
        level = 255;
    if (level == 0) {
        pwm_wr(PWM_CTRL, 0);
    } else {
        uint64_t total = PWM_CLK_HZ * PWM_PERIOD_NS / 1000000000ULL;
        uint64_t bp = KBD_MIN_DUTY_BP +
                ((KBD_MAX_DUTY_BP - KBD_MIN_DUTY_BP) * (uint64_t)level + 127ULL) / 255ULL;
        uint64_t on = total * bp / 10000ULL;
        if (on <= 0)
            on = 1;
        if (on >= total)
            on = total - 1;
        uint32_t off = (uint32_t)(total - on);
        pwm_wr(PWM_OFF_CYCLES, off);
        pwm_wr(PWM_ON_CYCLES, (uint32_t)on);
        pwm_wr(PWM_CTRL, PWM_CTRL_ENABLE | PWM_CTRL_OUTPUT_ENABLE |
                PWM_CTRL_UPDATE);
    }
    _brightness = level;
    printf("kbdlightd: brightness=%d ctrl=%08x on=%u off=%u\n",
            level, pwm_rd(PWM_CTRL), pwm_rd(PWM_ON_CYCLES),
            pwm_rd(PWM_OFF_CYCLES));
}

static void kbdlight_save(int level) {
    if (level <= 0)
        return;
    int fd = open("/tmp/kbdlightd.brightness", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[16];
    int n = snprintf(b, sizeof(b), "%d\n", level);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static int kbdlight_load(void) {
    int fd = open("/tmp/kbdlightd.brightness", O_RDONLY);
    if (fd < 0)
        return 128;
    char b[16];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return 128;
    int v = atoi(b);
    if (v < 1)
        v = 1;
    if (v > 255)
        v = 255;
    return v;
}

static char* dup_text(const char* text) {
    char* ret = (char*)malloc(strlen(text) + 1);
    if (ret != NULL)
        strcpy(ret, text);
    return ret;
}

static char* kbdlight_cmd(vdevice_t* dev, int from_pid, int argc,
        char** argv, void* p) {
    (void)dev; (void)from_pid; (void)p;
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (!strcmp(argv[0], "help"))
        return dup_text("usage: devcmd /dev/kbdlight0 brightness [0-255|up|down [step]]|status|sleep|wake|help\n");
    if (!strcmp(argv[0], "sleep")) {
        if (!_sleeping) {
            _saved_brightness = _brightness;
            _sleeping = 1;
        }
        kbdlight_apply(0);
        return dup_text("sleeping\n");
    }
    if (!strcmp(argv[0], "wake")) {
        if (_sleeping) {
            _sleeping = 0;
            if (_saved_brightness > 0)
                kbdlight_apply(_saved_brightness);
        }
        return dup_text("awake\n");
    }
    if (!strcmp(argv[0], "status") || !strcmp(argv[0], "brightness")) {
        if (argc >= 2 && argv[1] != NULL) {
            int cur = _brightness < 0 ? 0 : _brightness;
            int level = cur;
            if (!strcmp(argv[1], "up") || !strcmp(argv[1], "down")) {
                int step = (argc >= 3 && argv[2] != NULL) ? atoi(argv[2]) : 16;
                if (step <= 0)
                    step = 16;
                level = cur + (!strcmp(argv[1], "up") ? step : -step);
            } else {
                level = atoi(argv[1]);
            }
            _sleeping = 0;
            kbdlight_apply(level);
            if (_brightness > 0)
                kbdlight_save(_brightness);
        }
        if (_brightness < 0)
            kbdlight_init();
        int cur = _brightness < 0 ? 0 : _brightness;
        int saved = _saved_brightness < 0 ? cur : _saved_brightness;
        char buf[128];
        snprintf(buf, sizeof(buf), "brightness=%d saved=%d\n", cur, saved);
        return dup_text(buf);
    }
    return NULL;
}

static int kbdlight_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;
    uint8_t d = (uint8_t)(_brightness < 0 ? 0 : _brightness);
    if (size <= 0)
        return 0;
    memcpy(buf, &d, 1);
    return 1;
}

int main(int argc, char** argv) {
    const char* mnt = argc > 1 ? argv[1] : "/dev/kbdlight0";
    vdevice_t dev;
    printf("kbdlightd: Apple M4 MacBook Pro keyboard backlight\n");
    (void)kbdlight_init();
    kbdlight_apply(kbdlight_load());
    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "kbdlightd");
    dev.read = kbdlight_read;
    dev.cmd = kbdlight_cmd;
    return device_run(&dev, mnt, FS_TYPE_CHAR, 0444, false);
}
