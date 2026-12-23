#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <stdint.h>
#include <displayd/displayd.h>
#include <graph/graph.h>
#include <graph/graph_png.h>
#include <bsp/bsp_fb.h>
#include <ewoksys/klog.h>

static void blt16(uint32_t* src, uint16_t* dst, uint32_t w, uint32_t h) {
    uint32_t sz = w * h;

    for (uint32_t i = 0; i < sz; ++i) {
        uint32_t s = src[i];
        uint8_t r = (s >> 16) & 0xff;
        uint8_t g = (s >> 8) & 0xff;
        uint8_t b = s & 0xff;
        dst[i] = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
    }
}

/* Framebuffer writes are uncached on this board; libc memcpy uses rep movsb
   for large copies, which runs ~16x slower against the scan-out mapping than
   16-byte SSE stores (695ms vs 42ms for a 4K frame). Keep a local streaming
   copy for the scan-out. */
static void fb_copy32(uint8_t* dst, const uint8_t* src, size_t bytes) {
#if defined(__x86_64__)
    const void* s = src;
    void* d = dst;
    uint64_t n = bytes >> 4;
    if (n) {
        __asm__ __volatile__(
            "1:\n\t"
            "movdqu (%0), %%xmm0\n\t"
            "movdqu %%xmm0, (%1)\n\t"
            "add $16, %0\n\t"
            "add $16, %1\n\t"
            "dec %2\n\t"
            "jnz 1b\n\t"
            : "+r"(s), "+r"(d), "+r"(n)
            :: "xmm0", "memory");
    }
    size_t tail = bytes & 15u;
    const uint8_t* ss = (const uint8_t*)s;
    uint8_t* dd = (uint8_t*)d;
    while (tail--)
        *dd++ = *ss++;
#else
    memcpy(dst, src, bytes);
#endif
}

static uint32_t blt32(const disp_info_t* fbinfo, const graph_t* g) {
    uint32_t bytes_per_pixel = fbinfo->depth / 8;
    uint8_t* dst = (uint8_t*)(uintptr_t)(fbinfo->pointer +
            fbinfo->yoffset * fbinfo->pitch +
            fbinfo->xoffset * bytes_per_pixel);
    const uint32_t* src = g->buffer;
    uint32_t row_bytes = (uint32_t)g->w * bytes_per_pixel;
    uint32_t total_bytes = (uint32_t)g->h * row_bytes;

    if (fbinfo->pitch == row_bytes) {
        fb_copy32(dst, (const uint8_t*)src, total_bytes);
        return total_bytes;
    }

    for (int32_t y = 0; y < g->h; ++y) {
        uint8_t* dst_row = dst + y * fbinfo->pitch;
        const uint8_t* src_row = (const uint8_t*)(src + y * g->w);
        fb_copy32(dst_row, src_row, row_bytes);
    }
    return total_bytes;
}

static uint32_t blt16_pitch(const disp_info_t* fbinfo, const graph_t* g) {
    uint8_t* dst_base = (uint8_t*)(uintptr_t)fbinfo->pointer +
            fbinfo->yoffset * fbinfo->pitch +
            fbinfo->xoffset * 2;
    const uint32_t* src = g->buffer;

    for (int32_t y = 0; y < g->h; ++y) {
        blt16((uint32_t*)(src + y * g->w),
                (uint16_t*)(dst_base + y * fbinfo->pitch),
                g->w, 1);
    }
    return g->w * g->h * 2;
}

/* 24bpp (真机 GOP 常见): 源 32bpp ARGB 小端内存序 B,G,R,A —— 逐像素
 * 拷前 3 字节, 字节序与固件帧缓冲一致, 无需换算 */
static uint32_t blt24_pitch(const disp_info_t* fbinfo, const graph_t* g) {
    uint8_t* dst_base = (uint8_t*)(uintptr_t)fbinfo->pointer +
            fbinfo->yoffset * fbinfo->pitch +
            fbinfo->xoffset * 3;
    const uint32_t* src = g->buffer;

    for (int32_t y = 0; y < g->h; ++y) {
        uint8_t* dst = dst_base + y * fbinfo->pitch;
        const uint32_t* s = src + y * g->w;
        for (int32_t x = 0; x < g->w; ++x) {
            uint32_t c = s[x];
            dst[x * 3 + 0] = (uint8_t)c;
            dst[x * 3 + 1] = (uint8_t)(c >> 8);
            dst[x * 3 + 2] = (uint8_t)(c >> 16);
        }
    }
    return (uint32_t)g->w * g->h * 3;
}

static uint32_t flush(const disp_info_t* fbinfo, const graph_t* g) {
    if (fbinfo->depth != 32 && fbinfo->depth != 24 && fbinfo->depth != 16) {
        return 0;
    }

    if (fbinfo->depth == 24) {
        return blt24_pitch(fbinfo, g);
    }
    if (fbinfo->depth == 16) {
        return blt16_pitch(fbinfo, g);
    }
    if ((uintptr_t)fbinfo->pointer != (uintptr_t)g->buffer) {
        return blt32(fbinfo, g);
    }
    return g->w * g->h * 4;
}

static disp_info_t* get_info(void) {
    return bsp_get_fbinfo();
}

static int32_t init(uint32_t w, uint32_t h, uint32_t dep) {
    if(bsp_fb_init(w, h, dep) != 0)
        return -1;
    disp_info_t* fi = bsp_get_fbinfo();
    if(fi->depth == 32 && fi->phy_base != 0) {
        int rc = bsp_fb_dcn_handoff(fi->phy_base, fi->width,
                fi->height, fi->pitch, fi->depth);
        slog("fbdisplayd: display path ready dcn_handoff=%d\n", rc);
    }
    return 0;
}

static const char* _conf_file = "";
static int _display_index = 0;
static int doargs(int argc, char* argv[]) {
    int c = 0;

    while(c != -1) {
        c = getopt(argc, argv, "c:i:");
        if(c == -1)
            break;

        switch(c) {
        case 'c':
            _conf_file = optarg;
            break;
        case 'i':
            _display_index = atoi(optarg);
            break;
        default:
            c = -1;
            break;
        }
    }
    return optind;
}

int main(int argc, char** argv) {
    displayd_t fbdisplayd;
    int opti = doargs(argc, argv);
    const char* mnt_point = (opti < argc && opti >= 0) ? argv[opti] : "/dev/disp0";

    memset(&fbdisplayd, 0, sizeof(fbdisplayd));
    fbdisplayd.splash = NULL;
    fbdisplayd.flush = flush;
    fbdisplayd.init = init;
    fbdisplayd.get_info = get_info;
    /* No flush-rect hook on x86: partial dirty-rect pushes into the UC-
       mapped scan-out leave the bottom-anchored regions (statusbar, dock
       label strip) showing stale pixels. Always do a full-frame flush so
       the whole panel is rewritten every repaint. */

    return fbdisplayd_run(&fbdisplayd, mnt_point, 1024, 768, _conf_file, _display_index);
}
