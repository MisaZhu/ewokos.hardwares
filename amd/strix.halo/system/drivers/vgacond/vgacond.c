/*
 * vgacond.c: 用户态控制台驱动 (/dev/vga0)。
 *
 * console_handoff 之后由 vgacond 接管屏幕, 双后端:
 *   1. GOP 帧缓冲 (UEFI 机器, sysinfo.fb): mem_map 帧缓冲后按 8x16 点阵
 *      字形绘制 —— GOP-only 机器 (GPD 等 UEFI-only 设备) 的 0xB8000 文本
 *      区不接显示, 帧缓冲是唯一可见输出; 从内核 fb 控制台的最后一行续写;
 *   2. VGA 文本 0xB8000/0xBE000000 (BIOS 机器): 内核为每个任务页表建立
 *      的用户可写恒等页, 从内核最后一屏续写。
 *
 * 无串口平台上系统输出 (登录提示、shell 回显) 经 /dev/vga0 可见;
 * 输入侧 (键盘) 待接, 当前 read 恒返回重试。
 */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>
#include <stdint.h>
#include <ewoksys/vfs.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/mmio.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <x86_platform.h>
#include "fb_font.h"

#define VGA_TEXT_VADDR  0x801C000000UL    /* 内核为所有任务映射的用户可写恒等页 */
#define VGA_COLS        80
#define VGA_ROWS        25
#define VGA_ATTR        0x07

/* GOP 帧缓冲后端 */
#define FB_BG           0xff101010      /* 与内核 vgacon 的背景一致 (续行扫描) */
#define FB_FG           0xffe8e8e8

static volatile char* _vga = NULL;      /* VGA 文本后端 */
static uint32_t _row = 0;
static uint32_t _col = 0;

static volatile uint8_t *_fb = NULL;    /* GOP 帧缓冲后端 */
static uint32_t _fb_w, _fb_h, _fb_pitch, _fb_bpp;
static uint32_t _fb_bytes;              /* bpp/8 */
static uint32_t _fb_scale, _fb_cols, _fb_rows;
static uint32_t _fb_cx, _fb_cy;

static inline volatile char* vga_cell(uint32_t row, uint32_t col) {
    return _vga + (row * VGA_COLS + col) * 2;
}

/* ---- VGA 文本后端 ---- */

/* 扫描内核遗留画面, 定位最后一个非空字符之后的续写位置 */
static void vga_locate(void) {
    _row = 0;
    _col = 0;
    for (uint32_t r = VGA_ROWS; r > 0; --r) {
        for (int32_t c = VGA_COLS - 1; c >= 0; --c) {
            if (vga_cell(r - 1, c)[0] != ' ') {
                _row = r - 1;
                _col = c + 1;
                if (_col >= VGA_COLS) {
                    _col = 0;
                    _row++;
                }
                return;
            }
        }
    }
}

static void vga_scroll(void) {
    volatile char* dst = vga_cell(0, 0);
    volatile char* src = vga_cell(1, 0);
    for (uint32_t i = 0; i < (VGA_ROWS - 1) * VGA_COLS * 2; ++i) {
        dst[i] = src[i];
    }
    for (uint32_t c = 0; c < VGA_COLS; ++c) {
        vga_cell(VGA_ROWS - 1, c)[0] = ' ';
        vga_cell(VGA_ROWS - 1, c)[1] = VGA_ATTR;
    }
}

static void vga_write(const char* s, uint32_t len) {
    for (uint32_t i = 0; i < len; ++i) {
        char c = s[i];
        if (c == '\n') {
            _col = 0;
            _row++;
        }
        else if (c == '\r') {
            _col = 0;
        }
        else {
            vga_cell(_row, _col)[0] = c;
            vga_cell(_row, _col)[1] = VGA_ATTR;
            if (++_col >= VGA_COLS) {
                _col = 0;
                _row++;
            }
        }
        if (_row >= VGA_ROWS) {
            vga_scroll();
            _row = VGA_ROWS - 1;
        }
    }
}

/* ---- GOP 帧缓冲后端 ---- */
static inline volatile uint8_t *fb_row(uint32_t y) {
    return _fb + (uint64_t)y * _fb_pitch;
}

static inline uint16_t fb_rgb565(uint32_t c) {
    return (uint16_t)(((c >> 8) & 0xf800) | ((c >> 5) & 0x07e0) | ((c >> 3) & 0x001f));
}

/* Whole-pixel stores: this mapping is uncached (SYS_MEM_MAP_NOCACHE), so the
 * byte-at-a-time path turned one 4K screenful into tens of seconds. */
static inline void fb_store(volatile uint8_t *p, uint32_t c) {
    if (_fb_bytes == 4) {
        *(volatile uint32_t *)p = c;
    } else if (_fb_bytes == 2) {
        *(volatile uint16_t *)p = fb_rgb565(c);
    } else {
        p[0] = (uint8_t)c;
        p[1] = (uint8_t)(c >> 8);
        p[2] = (uint8_t)(c >> 16);
    }
}

static void fb_fill_row(volatile uint8_t *p, uint32_t pixels, uint32_t c) {
    uint32_t i;
    if (_fb_bytes == 4) {
        i = 0;
        while (i < pixels && (((uintptr_t)p) & 15u) != 0) {
            *(volatile uint32_t *)p = c;
            p += 4;
            i++;
        }
        uint32_t groups = (pixels - i) / 4u;
        if (groups > 0) {
            uint64_t v = (uint64_t)c | ((uint64_t)c << 32);
            void *q = (void *)p;
            uint64_t n = groups;
            __asm__ __volatile__(
                "movq %0, %%xmm0\n\t"
                "punpcklqdq %%xmm0, %%xmm0\n\t"
                "1:\n\t"
                "movdqu %%xmm0, (%1)\n\t"
                "add $16, %1\n\t"
                "dec %2\n\t"
                "jnz 1b\n\t"
                : "+r"(v), "+r"(q), "+r"(n)
                :: "xmm0", "memory");
            p = (volatile uint8_t *)q;
            i += groups * 4u;
        }
        while (i < pixels) {
            *(volatile uint32_t *)p = c;
            p += 4;
            i++;
        }
    } else if (_fb_bytes == 2) {
        volatile uint16_t *q = (volatile uint16_t *)p;
        uint16_t v = fb_rgb565(c);
        for (i = 0; i < pixels; ++i) {
            q[i] = v;
        }
    } else {
        for (i = 0; i < pixels; ++i, p += 3) {
            p[0] = (uint8_t)c;
            p[1] = (uint8_t)(c >> 8);
            p[2] = (uint8_t)(c >> 16);
        }
    }
}

static void fb_rect(uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t c) {
    for (uint32_t yy = 0; yy < h; ++yy) {
        fb_fill_row(fb_row(y + yy) + (uint64_t)x * _fb_bytes, w, c);
    }
}

/* Pre-expanded glyph rows: one row is 16 pixels (64B) at 2x or 8 pixels
   (32B) at 1x, stored at a fixed 64B stride so one strided loop can copy a
   whole glyph to the scan-out instead of 32 small per-row copies. */
static uint8_t _glyph_buf[32][64] __attribute__((aligned(16)));
static uint32_t _glyph1[256][8] __attribute__((aligned(16)));
static uint32_t _glyph2[256][16] __attribute__((aligned(16)));
static int _glyph_ready;

static void glyph_init(void) {
    if (_glyph_ready) {
        return;
    }
    for (uint32_t b = 0; b < 256; ++b) {
        for (uint32_t fx = 0; fx < 8; ++fx) {
            uint32_t v = (b & (0x80u >> fx)) ? FB_FG : FB_BG;
            _glyph1[b][fx] = v;
            _glyph2[b][fx * 2] = v;
            _glyph2[b][fx * 2 + 1] = v;
        }
    }
    _glyph_ready = 1;
}

#if defined(__x86_64__)
static void fb_glyph_table(uint32_t x0, uint32_t y0, const uint8_t *g) {
    uint64_t stride = _fb_pitch;
    void *d = (void *)(fb_row(y0) + (uint64_t)x0 * 4u);
    if (_fb_scale == 2) {
        for (uint32_t fy = 0; fy < 16; ++fy) {
            const void *s = _glyph2[g[fy]];
            __asm__ __volatile__(
                "movdqu 0(%1), %%xmm0\n\t"
                "movdqu 16(%1), %%xmm1\n\t"
                "movdqu 32(%1), %%xmm2\n\t"
                "movdqu 48(%1), %%xmm3\n\t"
                "movdqu %%xmm0, 0(%0)\n\t"
                "movdqu %%xmm1, 16(%0)\n\t"
                "movdqu %%xmm2, 32(%0)\n\t"
                "movdqu %%xmm3, 48(%0)\n\t"
                "add %2, %0\n\t"
                "movdqu %%xmm0, 0(%0)\n\t"
                "movdqu %%xmm1, 16(%0)\n\t"
                "movdqu %%xmm2, 32(%0)\n\t"
                "movdqu %%xmm3, 48(%0)\n\t"
                "add %2, %0\n\t"
                : "+r"(d)
                : "r"(s), "r"(stride)
                : "xmm0", "xmm1", "xmm2", "xmm3", "memory");
        }
    } else {
        for (uint32_t fy = 0; fy < 16; ++fy) {
            const void *s = _glyph1[g[fy]];
            __asm__ __volatile__(
                "movdqu 0(%1), %%xmm0\n\t"
                "movdqu 16(%1), %%xmm1\n\t"
                "movdqu %%xmm0, 0(%0)\n\t"
                "movdqu %%xmm1, 16(%0)\n\t"
                "add %2, %0\n\t"
                : "+r"(d)
                : "r"(s), "r"(stride)
                : "xmm0", "xmm1", "memory");
        }
    }
}
#endif

static void fb_glyph_copy(uint8_t* dst, uint32_t rows) {
#if defined(__x86_64__)
    const void* s = _glyph_buf;
    void* d = dst;
    uint64_t n = rows;
    uint64_t stride = _fb_pitch;
    if (_fb_scale == 2) {
        __asm__ __volatile__(
            "1:\n\t"
            "movdqu (%0), %%xmm0\n\t"
            "movdqu 16(%0), %%xmm1\n\t"
            "movdqu 32(%0), %%xmm2\n\t"
            "movdqu 48(%0), %%xmm3\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "movdqu %%xmm1, 16(%1)\n\t"
            "movdqu %%xmm2, 32(%1)\n\t"
            "movdqu %%xmm3, 48(%1)\n\t"
            "add $64, %0\n\t"
            "add %3, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(s), "+r"(d), "+r"(n)
            : "r"(stride)
            : "xmm0", "xmm1", "xmm2", "xmm3", "memory");
    } else {
        __asm__ __volatile__(
            "1:\n\t"
            "movdqu (%0), %%xmm0\n\t"
            "movdqu 16(%0), %%xmm1\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "movdqu %%xmm1, 16(%1)\n\t"
            "add $64, %0\n\t"
            "add %3, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(s), "+r"(d), "+r"(n)
            : "r"(stride)
            : "xmm0", "xmm1", "memory");
    }
#else
    uint32_t row_bytes = _fb_scale == 2 ? 64u : 32u;
    for (uint32_t y = 0; y < rows; ++y)
        memcpy(dst + (uint64_t)y * _fb_pitch, _glyph_buf[y], row_bytes);
#endif
}

static void fb_glyph(uint32_t col, uint32_t row, char c, uint32_t color) {
    if (c < 0x20 || c > 0x7e) {
        c = '.';
    }
    const uint8_t *g = fb_font[c - 0x20];
    uint32_t x0 = col * 8 * _fb_scale;
    uint32_t y0 = row * 16 * _fb_scale;
    if (_fb_bytes == 4 && (_fb_scale == 1 || _fb_scale == 2)) {
#if defined(__x86_64__)
        if (_glyph_ready && color == FB_FG) {
            fb_glyph_table(x0, y0, g);
            return;
        }
#endif
        uint32_t scale = _fb_scale;
        for (uint32_t fy = 0; fy < 16; ++fy) {
            uint8_t bits = g[fy];
            uint32_t* out = (uint32_t*)_glyph_buf[fy * scale];
            for (uint32_t fx = 0; fx < 8; ++fx) {
                uint32_t v = (bits & (0x80 >> fx)) ? color : FB_BG;
                if (scale == 1) {
                    out[fx] = v;
                } else {
                    out[fx * 2] = v;
                    out[fx * 2 + 1] = v;
                }
            }
            if (scale == 2)
                memcpy(_glyph_buf[fy * 2 + 1], _glyph_buf[fy * 2], 64);
        }
        uint8_t* dst = (uint8_t*)(fb_row(y0) + (uint64_t)x0 * 4u);
        fb_glyph_copy(dst, 16u * scale);
        return;
    }
    for (uint32_t ry = 0; ry < 16; ++ry) {
        uint8_t bits = g[ry];
        for (uint32_t rx = 0; rx < 8; ++rx) {
            uint32_t v = (bits & (0x80 >> rx)) ? color : FB_BG;
            if (_fb_scale == 1) {
                fb_store(fb_row(y0 + ry) + (uint64_t)(x0 + rx) * _fb_bytes, v);
            } else {
                fb_rect(x0 + rx * 2, y0 + ry * 2, 2, 2, v);
            }
        }
    }
}

static void fb_cursor(int32_t show) {
    uint32_t c = show ? FB_FG : FB_BG;
    uint32_t x = _fb_cx * 8 * _fb_scale;
    uint32_t y = (_fb_cy * 16 + 14) * _fb_scale;
    fb_rect(x, y, 8 * _fb_scale, 2 * _fb_scale, c);
}

/* No scroll: one text-line scroll copies the whole framebuffer (33MB at 4K)
 * through an uncached mapping, i.e. seconds per line. Clear and restart. */
static void fb_wrap(void) {
    fb_rect(0, 0, _fb_w, _fb_h, FB_BG);
    _fb_cx = 0;
    _fb_cy = 0;
}

static void fb_write(const char* s, uint32_t len) {
    if (len == 0) {
        return;
    }
    fb_cursor(0);
    for (uint32_t i = 0; i < len; ++i) {
        char c = s[i];
        if (c == '\n') {
            _fb_cx = 0;
            _fb_cy++;
        } else if (c == '\r') {
            _fb_cx = 0;
        } else {
            /* The glyph repaints the whole cell, including any previous
               cursor pixels, so only one cursor erase/draw per burst is
               needed instead of two per character. */
            fb_glyph(_fb_cx, _fb_cy, c, FB_FG);
            if (++_fb_cx >= _fb_cols) {
                _fb_cx = 0;
                _fb_cy++;
            }
        }
        if (_fb_cy >= _fb_rows) {
            fb_wrap();
        }
    }
    fb_cursor(1);
}

static uint32_t fb_read24(uint32_t x, uint32_t y) {
    volatile uint8_t *p = fb_row(y) + (uint64_t)x * _fb_bytes;
    if (_fb_bytes == 2) {
        uint16_t v = *(volatile uint16_t *)p;
        uint32_t r = ((v >> 11) & 0x1f) << 3;
        uint32_t g = ((v >> 5) & 0x3f) << 2;
        uint32_t b = (v & 0x1f) << 3;
        return (r << 16) | (g << 8) | b;
    }
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

/* 内核 fb 控制台最后一屏的续写位置: 自底向上找第一个非背景行。
 * 每格只采样 12 点 —— 逐像素扫描 4K 帧缓冲要读 2500 万字节 (uncached),
 * 足以把控制台卡死到看上去像黑屏。 */
static void fb_locate(void) {
    _fb_cx = 0;
    _fb_cy = 0;
    static const uint8_t sx[4] = {1, 3, 5, 7};
    static const uint8_t sy[3] = {2, 8, 13};
    for (int32_t r = (int32_t)_fb_rows - 1; r >= 0; --r) {
        for (uint32_t c = 0; c < _fb_cols; ++c) {
            for (uint32_t iy = 0; iy < 3; ++iy) {
                for (uint32_t ix = 0; ix < 4; ++ix) {
                    uint32_t x = (c * 8 + sx[ix]) * _fb_scale;
                    uint32_t y = ((uint32_t)r * 16 + sy[iy]) * _fb_scale;
                    if (fb_read24(x, y) != (FB_BG & 0xffffff)) {
                        _fb_cy = (uint32_t)r + 1;
                        if (_fb_cy >= _fb_rows) {
                            _fb_cy = _fb_rows - 1;
                        }
                        return;
                    }
                }
            }
        }
    }
}

static int fb_init(void) {
    sys_info_t sysinfo;
    if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&sysinfo) != 0) {
        return -1;
    }
    const x86_platform_data_t *pd = x86_platform_data_of(sysinfo);
    if (pd->fb.phy_base == 0 || pd->fb.pitch == 0 ||
            pd->fb.height == 0 || pd->fb.width == 0 ||
            pd->fb.bpp < 16 || pd->fb.bpp > 32) {
        return -1;                           /* 无 GOP (BIOS 机器) */
    }
    _fb_w = pd->fb.width;
    _fb_h = pd->fb.height;
    _fb_pitch = pd->fb.pitch;
    _fb_bpp = pd->fb.bpp;
    _fb_bytes = _fb_bpp / 8;
    _fb_scale = (_fb_w >= 1600) ? 2 : 1;
    _fb_cols = _fb_w / (8 * _fb_scale);
    _fb_rows = _fb_h / (16 * _fb_scale);
    if (_fb_cols == 0 || _fb_rows == 0) {
        return -1;
    }
    void *va = (void *)0x40000000UL;
    uint32_t size = _fb_pitch * _fb_h;
    /* Linear framebuffer writes want write-combining: NOCACHE turns one
     * full-screen clear into millions of individual uncached stores (a
     * single text wrap took ~184ms on the 4K panel). Try WC first and keep
     * the old uncached map as fallback for older kernels. SYS_MEM_MAP_*
     * returns the mapped vaddr (0 only on failure). */
    if (syscall3(SYS_MEM_MAP_WC, (ewokos_addr_t)va,
            (ewokos_addr_t)pd->fb.phy_base, (ewokos_addr_t)size) != (ewokos_addr_t)va) {
        if (syscall3(SYS_MEM_MAP_NOCACHE, (ewokos_addr_t)va,
                (ewokos_addr_t)pd->fb.phy_base, (ewokos_addr_t)size) != (ewokos_addr_t)va) {
            return -1;
        }
    }
    _fb = (volatile uint8_t *)va;
    fb_locate();
    glyph_init();
    return 0;
}

/* ---- 设备 ---- */
static int vga0_write(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        const void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)offset;
    (void)p;
    if (size <= 0) {
        return 0;
    }
    if (_fb != NULL) {
        fb_write((const char*)buf, (uint32_t)size);
    } else if (_vga != NULL) {
        vga_write((const char*)buf, (uint32_t)size);
    }
    return size;
}

static int _keyb_fd = -1;               /* /dev/keyb0: USB/PS2 键盘 (ASCII 流) */

static int vga0_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info,
        void* buf, int size, off_t offset, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)offset;
    (void)p;
    /* 输入侧: 转发 /dev/keyb0 的 ASCII 键入 (hid_keybd getKeyChar 映射) */
    if (_keyb_fd >= 0) {
        int n = read(_keyb_fd, buf, (size_t)size);
        if (n > 0) {
            return n;
        }
    }
    return VFS_ERR_RETRY;
}

int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/vga0";

    _keyb_fd = open("/dev/keyb0", O_RDONLY);

    if (fb_init() == 0) {
        /* GOP: 内核 fb 控制台最后一屏仍在, 续写位置由 fb_locate 扫描 */
        fb_write("\n--- vgacond: GOP console attached ---\n",
                strlen("\n--- vgacond: GOP console attached ---\n"));
    } else {
        _vga = (volatile char*)VGA_TEXT_VADDR;
        vga_locate();
        vga_write("\n--- vgacond: userspace console attached ---\n",
                strlen("\n--- vgacond: userspace console attached ---\n"));
    }

    vdevice_t dev = {0};
    strcpy(dev.desc, "vgacon");
    dev.read = vga0_read;
    dev.write = vga0_write;
    return device_run(&dev, mnt_point, FS_TYPE_CHAR, 0666, false);
}
