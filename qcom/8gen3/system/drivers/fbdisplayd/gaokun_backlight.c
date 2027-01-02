/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Gaokun3 internal-panel backlight (Huawei MateBook E Go).
 *
 * Ported from the TranquilOS q8b-display driver:
 *   platform/RadxaQ8B/vendor/drivers/q8b-display/gaokun_backlight.c
 *   (commit d28d2bf1 "q8b-display: add gaokun3 backlight control").
 *
 * The HX83121A panel takes its 12-bit brightness through DCS 0x51 over the
 * bonded DSI links.  The firmware leaves those video-mode links running; use
 * the controller's short-command TPG FIFO path instead of reinitialising the
 * DPU/DSI or allocating a DMA buffer.  GPIO0 is the board's backlight enable:
 * it gates the backlight for real screen-off, while DCS 0x51 alone only dims.
 *
 * ewokos adaptation: the reference's systemd MMIO mapper becomes SYS_MEM_MAP
 * at the same virtual addresses, OSSelfNanoSleep becomes usleep(), logging is
 * slog(), and the dev.cmd brightness contract is 0..255 (QuickPanel) instead
 * of the reference display class's 0..100 percentage.  Board selection is
 * runtime (sys_info.machine) because one fbdisplayd binary serves TW220 and
 * gaokun3.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/klog.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>

#include "gaokun_backlight.h"
#include "gaokun_backlight_proto.h"

#define GK_TLMM_PA 0x0f100000ULL
#define GK_DSI_PA 0x0ae94000ULL
#define GK_TLMM_VA 0x58200000ULL
#define GK_DSI_VA 0x58300000ULL
#define GK_DSI1_OFFSET 0x2000U

/* DSI6G register offsets already include the +4 DSI_6G_REG_SHIFT. */
#define DSI_CTRL 0x0004U
#define DSI_STATUS 0x0008U
#define DSI_CMD_DMA_CTRL 0x003cU
#define DSI_DMA_LENGTH 0x004cU
#define DSI_SW_TRIGGER 0x0090U
#define DSI_INTR_CTRL 0x0110U
#define DSI_TPG_CTRL 0x015cU
#define DSI_TPG_FIFO_DATA 0x017cU
#define DSI_TPG_FIFO_RESET 0x01ecU

#define DSI_CTRL_ENABLE (1U << 0)
#define DSI_CTRL_VID_MODE_EN (1U << 1)
#define DSI_CTRL_CMD_MODE_EN (1U << 2)
#define DSI_STATUS_CMD_DMA_BUSY (1U << 1)
#define DSI_CMD_DMA_FIFO_MODE (1U << 28)
#define DSI_CMD_DMA_BROADCAST_EN (1U << 31)
#define DSI_CMD_DMA_MASTER (1U << 30)
#define DSI_CMD_DMA_LOW_POWER (1U << 26)
#define DSI_INTR_CMD_DMA_DONE (1U << 0)
#define DSI_TPG_CMD_DMA_FIFO 0x00030006U

#define GPIO_OE (1U << 9)
#define GPIO_OUT (1U << 1)
#define GPIO_CTRL_BITS ((0x0fU << 2) | (7U << 6) | 3U)

/* 60% of 255: the reference driver's boot default, in ewokos' 0..255 units. */
#define GK_DEFAULT_LEVEL 153U

static volatile uint8_t* g_tlmm;
static volatile uint8_t* g_dsi[2];
static bool g_ready;
static bool g_booted;
static bool g_sleeping;
static uint32_t g_level = GK_DEFAULT_LEVEL;

static uint32_t mmio_read(volatile uint8_t* base, uint32_t offset) {
    uint32_t value = *(volatile uint32_t*)(base + offset);
    __asm__ volatile("dmb oshld" ::: "memory");
    return value;
}

static void mmio_write(volatile uint8_t* base, uint32_t offset, uint32_t value) {
    __asm__ volatile("dmb oshst" ::: "memory");
    *(volatile uint32_t*)(base + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void delay_us(uint32_t us) {
    usleep(us);
}

static bool map_mmio(uint64_t phys, uint64_t size, uint64_t virt, volatile uint8_t** out) {
    ewokos_addr_t got =
        syscall3(SYS_MEM_MAP, (ewokos_addr_t)virt, (ewokos_addr_t)phys, (ewokos_addr_t)size);
    if (got != (ewokos_addr_t)virt)
        return false;
    *out = (volatile uint8_t*)(uintptr_t)virt;
    return true;
}

static char lower_ascii(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

static bool contains_ci(const char* haystack, const char* needle) {
    size_t n = strlen(needle);

    if (n == 0)
        return true;
    for (; *haystack != '\0'; haystack++) {
        size_t i = 0;

        while (i < n && haystack[i] != '\0' &&
               lower_ascii(haystack[i]) == lower_ascii(needle[i]))
            i++;
        if (i == n)
            return true;
    }
    return false;
}

int gaokun_backlight_is_board(void) {
    static int cached = -1;
    sys_info_t info;

    if (cached >= 0)
        return cached;
    if (sys_get_sys_info(&info) != 0)
        return 0;
    cached = (contains_ci(info.machine, "gaokun") || contains_ci(info.machine, "matebook")) ? 1 : 0;
    return cached;
}

static void gaokun_gpio_init(void) {
    uint32_t ctl = mmio_read(g_tlmm, 0U);
    uint32_t io = mmio_read(g_tlmm, 4U);

    /* pin 0: function GPIO, 2 mA, bias disabled, push-pull output. */
    ctl &= ~GPIO_CTRL_BITS;
    io |= GPIO_OUT;
    mmio_write(g_tlmm, 4U, io);
    mmio_write(g_tlmm, 0U, ctl | GPIO_OE);
}

int gaokun_backlight_init(void) {
    uint32_t ctrl0;
    uint32_t ctrl1;

    if (g_ready)
        return 1;
    if (!map_mmio(GK_TLMM_PA, 0x1000ULL, GK_TLMM_VA, &g_tlmm) ||
        !map_mmio(GK_DSI_PA, 0x3000ULL, GK_DSI_VA, &g_dsi[0])) {
        slog("gaokun-backlight: MMIO map failed\n");
        return 0;
    }
    g_dsi[1] = (volatile uint8_t*)((uintptr_t)g_dsi[0] + GK_DSI1_OFFSET);

    ctrl0 = mmio_read(g_dsi[0], DSI_CTRL);
    ctrl1 = mmio_read(g_dsi[1], DSI_CTRL);
    if (!(ctrl0 & DSI_CTRL_ENABLE) || !(ctrl1 & DSI_CTRL_ENABLE)) {
        slog("gaokun-backlight: DSI link is not enabled (ctrl0=0x%x ctrl1=0x%x)\n",
             (unsigned)ctrl0, (unsigned)ctrl1);
        return 0;
    }

    gaokun_gpio_init();
    g_ready = true;
    slog("gaokun-backlight: ready dsi0 ctrl=0x%x status=0x%x dsi1 ctrl=0x%x status=0x%x\n",
         (unsigned)ctrl0, (unsigned)mmio_read(g_dsi[0], DSI_STATUS), (unsigned)ctrl1,
         (unsigned)mmio_read(g_dsi[1], DSI_STATUS));
    return 1;
}

static int dsi_wait_idle(volatile uint8_t* dsi, uint32_t timeout_us) {
    uint32_t waited = 0U;

    while (mmio_read(dsi, DSI_STATUS) & DSI_STATUS_CMD_DMA_BUSY) {
        if (waited >= timeout_us)
            return 0;
        delay_us(100U);
        waited += 100U;
    }
    return 1;
}

static int dsi_wait_done(volatile uint8_t* dsi, uint32_t timeout_us) {
    uint32_t waited = 0U;

    for (;;) {
        uint32_t intr = mmio_read(dsi, DSI_INTR_CTRL);

        if (intr & DSI_INTR_CMD_DMA_DONE) {
            /* INTR_CTRL status bits are write-one-to-clear. */
            mmio_write(dsi, DSI_INTR_CTRL, intr);
            return 1;
        }
        if (waited >= timeout_us)
            return 0;
        delay_us(100U);
        waited += 100U;
    }
}

static uint32_t dsi_prepare_fifo(volatile uint8_t* dsi, uint32_t orig_ctrl, uint32_t orig_dma,
                                 uint32_t word0, uint32_t word1) {
    uint32_t dma = orig_dma;
    uint32_t intr = mmio_read(dsi, DSI_INTR_CTRL);

    /* Clear a stale completion before arming this transfer. */
    mmio_write(dsi, DSI_INTR_CTRL, intr | DSI_INTR_CMD_DMA_DONE);
    mmio_write(dsi, DSI_CTRL, orig_ctrl | DSI_CTRL_ENABLE | DSI_CTRL_CMD_MODE_EN);

    dma &= ~(DSI_CMD_DMA_BROADCAST_EN | DSI_CMD_DMA_MASTER | DSI_CMD_DMA_LOW_POWER);
    dma |= DSI_CMD_DMA_FIFO_MODE;
    mmio_write(dsi, DSI_CMD_DMA_CTRL, dma);

    mmio_write(dsi, DSI_TPG_CTRL, DSI_TPG_CMD_DMA_FIFO);
    mmio_write(dsi, DSI_TPG_FIFO_DATA, word0);
    mmio_write(dsi, DSI_TPG_FIFO_DATA, word1);
    mmio_write(dsi, DSI_DMA_LENGTH, 8U);
    return dma;
}

static void dsi_finish_fifo(volatile uint8_t* dsi, uint32_t orig_ctrl, uint32_t orig_dma) {
    uint32_t intr;

    mmio_write(dsi, DSI_TPG_CTRL, 0U);
    mmio_write(dsi, DSI_TPG_FIFO_RESET, 1U);
    delay_us(1U);
    mmio_write(dsi, DSI_TPG_FIFO_RESET, 0U);
    mmio_write(dsi, DSI_CMD_DMA_CTRL, orig_dma);
    mmio_write(dsi, DSI_CTRL, orig_ctrl);
    intr = mmio_read(dsi, DSI_INTR_CTRL);
    if (intr & DSI_INTR_CMD_DMA_DONE)
        mmio_write(dsi, DSI_INTR_CTRL, intr);
}

static int dsi_send_brightness(volatile uint8_t* dsi, uint16_t raw) {
    uint32_t orig_ctrl = mmio_read(dsi, DSI_CTRL);
    uint32_t orig_dma = mmio_read(dsi, DSI_CMD_DMA_CTRL);
    uint32_t word0 = gaokun_backlight_fifo_word0();
    uint32_t word1 = gaokun_backlight_fifo_word1(raw);
    int ok;

    if (!dsi_wait_idle(dsi, 20000U)) {
        slog("gaokun-backlight: DSI command engine busy\n");
        return 0;
    }

    (void)dsi_prepare_fifo(dsi, orig_ctrl, orig_dma, word0, word1);
    mmio_write(dsi, DSI_SW_TRIGGER, 1U);
    ok = dsi_wait_done(dsi, 50000U);
    dsi_finish_fifo(dsi, orig_ctrl, orig_dma);
    return ok;
}

static int send_raw(uint16_t raw) {
    int ok0 = dsi_send_brightness(g_dsi[0], raw);
    int ok1 = dsi_send_brightness(g_dsi[1], raw);

    if (!ok0 || !ok1) {
        slog("gaokun-backlight: DCS 0x51 0x%x failed (dsi0=%s dsi1=%s)\n", (unsigned)raw,
             ok0 ? "ok" : "timeout", ok1 ? "ok" : "timeout");
        return 0;
    }
    return 1;
}

int gaokun_backlight_set_percent(uint32_t percent) {
    uint16_t raw;

    if (!g_ready || percent == 0U || percent > 100U)
        return 0;
    raw = gaokun_backlight_raw_from_percent(percent);
    if (!send_raw(raw))
        return 0;
    slog("gaokun-backlight: brightness %u%% (0x%x)\n", (unsigned)percent, (unsigned)raw);
    return 1;
}

int gaokun_backlight_set_level(uint32_t level) {
    uint16_t raw;

    if (!g_ready || level == 0U || level > 255U)
        return 0;
    raw = gaokun_backlight_raw_from_level(level);
    if (!send_raw(raw))
        return 0;
    slog("gaokun-backlight: brightness %u/255 (0x%x)\n", (unsigned)level, (unsigned)raw);
    return 1;
}

int gaokun_backlight_power(uint8_t on) {
    uint32_t io;

    if (!g_ready)
        return 0;
    io = mmio_read(g_tlmm, 4U);
    if (on)
        io |= GPIO_OUT;
    else
        io &= ~GPIO_OUT;
    mmio_write(g_tlmm, 4U, io);
    slog("gaokun-backlight: %s\n", on ? "on" : "off");
    return 1;
}

static bool ensure_ready(void) {
    return g_ready || gaokun_backlight_init() != 0;
}

int gaokun_backlight_boot(void) {
    if (!gaokun_backlight_is_board())
        return 0;
    if (g_booted)
        return 1;
    g_booted = true;
    if (!gaokun_backlight_init())
        return 0;
    if (!gaokun_backlight_set_level(g_level))
        slog("gaokun-backlight: initial brightness failed\n");
    (void)gaokun_backlight_power(1U);
    g_sleeping = false;
    return 1;
}

char* gaokun_backlight_dev_cmd(int from_pid, int argc, char** argv) {
    (void)from_pid;
    if (argc <= 0 || argv == NULL || argv[0] == NULL)
        return NULL;

    if (strcmp(argv[0], "help") == 0)
        return strdup("commands:\n"
                      "  brightness [N]    query, or set backlight level 0-255 (0 = off)\n"
                      "  sleep             gate the backlight off (BL_EN, GPIO0)\n"
                      "  wake              restore the saved brightness and enable BL_EN\n"
                      "  panel             panel/backlight/brightness status line\n"
                      "  help              this list\n");
    if (strcmp(argv[0], "sleep") == 0) {
        if (!ensure_ready() || !gaokun_backlight_power(0U))
            return strdup("sleep failed\n");
        g_sleeping = true;
        return strdup("sleeping\n");
    }
    if (strcmp(argv[0], "wake") == 0) {
        if (!ensure_ready())
            return strdup("wake failed\n");
        if (g_level > 0U) {
            if (!gaokun_backlight_set_level(g_level) || !gaokun_backlight_power(1U))
                return strdup("wake failed\n");
        } else {
            (void)gaokun_backlight_power(0U);
        }
        g_sleeping = false;
        return strdup("awake\n");
    }
    if (strcmp(argv[0], "brightness") == 0) {
        char buf[96];
        int level;

        if (argc < 2) {
            snprintf(buf, sizeof(buf), "brightness=%u\n", (unsigned)g_level);
            return strdup(buf);
        }
        level = atoi(argv[1]);
        if (level < 0 || level > 255)
            return strdup("brightness: level must be 0-255\n");
        if (!ensure_ready())
            return strdup("brightness failed\n");
        if (level == 0) {
            if (!gaokun_backlight_power(0U))
                return strdup("brightness failed\n");
            g_level = 0U;
        } else {
            if (!gaokun_backlight_set_level((uint32_t)level))
                return strdup("brightness failed\n");
            if (!g_sleeping && !gaokun_backlight_power(1U))
                return strdup("brightness failed\n");
            g_level = (uint32_t)level;
        }
        snprintf(buf, sizeof(buf), "brightness=%d\n", level);
        return strdup(buf);
    }
    if (strcmp(argv[0], "panel") == 0) {
        char buf[128];

        snprintf(buf, sizeof(buf), "panel=%s backlight=%s brightness=%u\n",
                 g_sleeping ? "sleeping" : "on", g_ready ? "ready" : "unavailable",
                 (unsigned)g_level);
        return strdup(buf);
    }
    return NULL;
}
