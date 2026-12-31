#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <stdint.h>
#include <displayd/displayd.h>
#include <graph/graph.h>
#include <graph/graph_png.h>
#include <bsp/bsp_fb.h>
#include <sysinfo.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <ewoksys/klog.h>
#include <qcom8gen3_platform.h>
#include <pthread.h>

/* Reuse the board-verified DCE bring-up (4K probe + ADMIN/DISPRM bootstrap +
 * EVO channels + modeset) byte-for-byte from dceprobe.c.  The probe's main() is
 * renamed out of the way; every protocol function compiles unchanged so the fw
 * bootstrap/modeset sequence stays identical to the verified "admin query chan
 * mode hold" path.  fbdisplayd's own residency replaces the probe hold loop. */
#define main dceprobe_probe_main
#include "../dceprobe/dceprobe.c"
#undef main

/* UEFI GOP PixelFormat 0 = RGB, 1 = BGR, 2 = BitMask.  EwokOS graph
 * buffers are native ARGB (little-endian bytes B,G,R,A), so an RGB GOP
 * scan-out needs a red/blue swap. */
static int _swap_rb = 0;

static inline uint32_t swap_rb(uint32_t c) {
    return (c & 0xff00ff00u) | ((c & 0xffu) << 16) | ((c >> 16) & 0xffu);
}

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

static uint32_t blt32(const disp_info_t* fbinfo, const graph_t* g) {
    uint32_t bytes_per_pixel = fbinfo->depth / 8;
    uint8_t* dst = (uint8_t*)(uintptr_t)(fbinfo->pointer +
            fbinfo->yoffset * fbinfo->pitch +
            fbinfo->xoffset * bytes_per_pixel);
    const uint32_t* src = g->buffer;
    uint32_t row_bytes = (uint32_t)g->w * bytes_per_pixel;
    uint32_t total_bytes = (uint32_t)g->h * row_bytes;

    if (!_swap_rb && fbinfo->pitch == row_bytes) {
        memcpy(dst, src, total_bytes);
        return total_bytes;
    }

    for (int32_t y = 0; y < g->h; ++y) {
        uint8_t* dst_row = dst + y * fbinfo->pitch;
        const uint32_t* src_row = src + y * g->w;
        if (!_swap_rb) {
            memcpy(dst_row, src_row, row_bytes);
        } else {
            for (int32_t x = 0; x < g->w; ++x)
                ((uint32_t*)dst_row)[x] = swap_rb(src_row[x]);
        }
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
            uint32_t c = _swap_rb ? swap_rb(s[x]) : s[x];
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

    uint32_t written;
    if (fbinfo->depth == 24)
        written = blt24_pitch(fbinfo, g);
    else if (fbinfo->depth == 16)
        written = blt16_pitch(fbinfo, g);
    else if ((uintptr_t)fbinfo->pointer != (uintptr_t)g->buffer)
        written = blt32(fbinfo, g);
    else
        written = g->w * g->h * 4;

    return written;
}

static disp_info_t* get_info(void) {
    return bsp_get_fbinfo();
}

/* Replicates the probe hold loop's RM_NOTIFY drain so the 4-frame event ring
 * never fills while the fw runs.  Runs on its own thread; the main IPC/flush
 * path only memcpys into the scan-out FB and never touches DCE registers after
 * bring-up, so the two threads share no mutable DCE state. */
static void* dce_drain_thread(void* arg) {
    (void)arg;
    for (;;) {
        events_drain("hold");
        dce_hpd_poll();
        sleep(1);
    }
    return NULL;
}

/* Full verified bring-up: ADMIN IVC -> IPC_CREATE -> DISPRM/RM_NOTIFY establish
 * -> SET_LOGGING -> RM_BOOTSTRAP/2 -> DCE_RM_INIT -> ALLOC chain -> queries/EDID
 * -> internal controls + instance memory -> core/window EVO channels -> modeset.
 * opt_hold stays 0: do_modeset returns after the flip instead of looping forever,
 * and fbdisplayd's device_run residency keeps the DMA objects + FB alive. */
static int dce_bringup(void) {
    opt_ipc = opt_disprm = opt_boot = opt_boot2 = 1;
    opt_rminit = opt_alloc = opt_query = opt_chan = opt_mode = 1;
    opt_hold = 0;
    volatile uint8_t* dce = map(DCE_VA, DCE_PHY, DCE_SIZE);
    if (!dce) { klog("fbdisplayd: DCE map failed\n"); return -1; }
    int r = admin(dce, 0, 0);
    klog("fbdisplayd: DCE bring-up r=%d\n", r);
    if (r == 0) {
        pthread_t tid;
        if (pthread_create(&tid, NULL, dce_drain_thread, NULL) == 0)
            pthread_detach(tid);
    }
    return r;
}

static int32_t init(uint32_t w, uint32_t h, uint32_t dep) {
    sys_info_t sysinfo;
    if (sys_get_sys_info(&sysinfo) != 0)
        return -1;
    const qcom8gen3_platform_data_t* pd =
        (const qcom8gen3_platform_data_t*)sysinfo.platform_data;

    /* The loader hands over the scan-out UEFI is already driving on boards
     * that must not run a DCE modeset (Orin NX on HDMI carriers); every other
     * board gets the full bring-up onto the loader-reserved FB. */
    int scanout_adopted = (pd->fb._pad & ORIN_FB_PAD_SCANOUT_ADOPTED) != 0;

    if (scanout_adopted) {
        klog("fbdisplayd: firmware scan-out adopted, no DCE modeset\n");
    } else {
        /* Light up the panel end-to-end in-process (no separate dceprobe launch):
         * the bring-up programs the window onto the shared scan-out FB and clears
         * it, then bsp_fb_init maps the same buffer for desktop rendering. */
        if (dce_bringup() != 0) {
            klog("fbdisplayd: DCE bring-up failed\n");
            return -1;
        }
    }

    int32_t r = bsp_fb_init(w, h, dep);
    if (r != 0)
        return r;

    if (!scanout_adopted) {
        /* The reserved FB is sized for 4K, but the modeset adapts to what the
         * sink and the display clock allow, and window 0 then scans out only
         * the top-left mode-sized part (same pitch).  Report the size the
         * hardware armed so the desktop renders exactly the visible area. */
        disp_info_t* fbinfo = bsp_get_fbinfo();
        uint32_t armed = drd(WIN_ARMED(0) + 0x224U);
        uint32_t mw = armed & 0xffffU, mh = armed >> 16;
        if (mw != 0 && mh != 0 && mw <= fbinfo->width && mh <= fbinfo->height &&
                (mw != fbinfo->width || mh != fbinfo->height)) {
            klog("fbdisplayd: scan-out window %ux%u inside %ux%u fb (pitch %u)\n",
                    mw, mh, fbinfo->width, fbinfo->height, fbinfo->pitch);
            fbinfo->width = fbinfo->vwidth = mw;
            fbinfo->height = fbinfo->vheight = mh;
        }
    }

    _swap_rb = (pd->fb.format == 0);   /* PixelRedGreenBlue... */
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
    /* Cacheable display canvas: push only the dirty rects with a CPU copy into
       the NC scan-out. The generic rect hook first asks /dev/g2d; with VIC
       disabled it latches unsupported once and every later rect (including a
       cursor move) stays a small cached->NC copy instead of a full 4K flush. */
    fbdisplayd_set_flush_rect(fbdisplayd_flush_rect_to);

    int ret = fbdisplayd_run(&fbdisplayd, mnt_point, 1024, 768,
            _conf_file, _display_index);
    return ret;
}
