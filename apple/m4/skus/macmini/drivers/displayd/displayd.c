/* SPDX-License-Identifier: MIT */
/* Apple M4 (J773g) user-space display driver: DCP/RTKit HDMI bring-up. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <ewoksys/klog.h>
#include <ewoksys/ipc.h>
#include <ewoksys/kernel_tic.h>
#include <sysinfo.h>
#include <apple_m4_platform.h>
#include <displayd/displayd.h>
#include <graph/graph.h>
#include <pthread.h>

#include "types.h"
#include "utils.h"
#include "m4_plat.h"
#include "soc.h"
#include "firmware.h"
#include "adt.h"
#include "dcp.h"
#include "dcp_iboot.h"
#include "rtkit.h"
#include "kboot.h"
#include "dcp/dptx_phy.h"
#include "dcp/dcp_audio.h"
#include "sio.h"
#include "pmgr.h"
#include <bsp/bsp_usbpd.h>
#include <bsp/bsp_acio.h>
#include <ewoksys/dma.h>

static u64 fb_size;
static u64 fb_phys;
static u64 fb_fw_phys;
static u64 fb_fw_size;
static u64 fb_dma_size;
static ewokos_addr_t fb_dma_va;

/* second scan-out buffer for DCP atomic page-flip: the final push draws
   into the off-screen back buffer, then swap_begin/set_layer/end flips it
   in at vblank so the scan never sees a half-written frame. */
static u64 fb2_size;
static u64 fb2_phys;
static u64 fb2_dma_size;
static ewokos_addr_t fb2_dma_va;
static u64 g_fb2_dva;
static u64 g_fb2_map_pa;
static u64 g_fb2_map_size;
static int g_flip_enabled;
static int g_flip_failed;      /* sticky: a swap RPC failed, stay single-buffer */
static int g_front_idx;        /* buffer currently scanned (0/1) */
static int g_swap_pending;     /* swap committed, latch not yet waited out */
static u64 g_swap_commit_us;
static u32 g_flip_period_us;

static dcp_dev_t* g_dcp;
static dcp_iboot_if_t* g_iboot;
static disp_info_t _fb_info;
static pthread_t _dcp_tid;
static int _dcp_thread_started;
static u64 g_fb_dva;
static u64 g_fb_map_pa;
static u64 g_fb_map_size;
static u32 g_ext_pd_port;
static int g_ext_hpd_state = -1;
static int g_usb4_started[BSP_USBPD_PORTS];
static u32 g_cur_w, g_cur_h, g_cur_fps, g_cur_bpp, g_cur_enc, g_cur_col, g_cur_eotf;
static int g_cur_valid;
static int g_primary_hpd_state = -1;
static int g_mode_change_cnt;
static int g_hotplug_mode_ticks;
static int g_dp_audio_on;
static u32 g_color_max_bpp = 32;
static pthread_mutex_t g_dcp_io_lock = PTHREAD_MUTEX_INITIALIZER;

#define DP_AUDIO_CMD_OPEN   0x1001
#define DP_AUDIO_CMD_WRITE  0x1002
#define DP_AUDIO_CMD_STATUS 0x1003
#define DP_AUDIO_CMD_STOP   0x1004
#define DP_AUDIO_CMD_ACIO_FORCE 0x1005
#define DP_AUDIO_PERIOD_BYTES 8192

void m4_logf(const char* fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0)
        return;
    if (n >= (int)sizeof(buf))
        n = (int)sizeof(buf) - 1;
    (void)write(1, buf, (size_t)n);
    kout(buf, (uint32_t)n);
}

static void print_fps(u32 fps) {
    u32 sec = fps >> 16;
    u32 frac = ((fps & 0xffffu) * 100u + 0x8000u) >> 16;
    if (frac >= 100u) {
        sec += frac / 100u;
        frac %= 100u;
    }
    printf("%u.%02u", sec, frac);
}

static int timing_fits_link(const dcp_timing_mode_t* m) {
    if (g_ext_pd_port == 0 || !g_dcp || !g_dcp->phy)
        return 1;
    u32 rate = dptx_phy_get_link_rate_mbps(g_dcp->phy);
    u32 lanes = dptx_phy_get_active_lanes(g_dcp->phy);
    if (!rate || !lanes)
        return 1;
    u64 refresh = ((u64)m->fps + 0x8000ULL) >> 16;
    if (!refresh || !m->width || !m->height ||
        m->width > 8192 || m->height > 8192)
        return 0;
    u64 need = (u64)m->width * m->height * refresh * 24ULL * 112ULL / 100ULL;
    u64 have = (u64)rate * 1000000ULL * lanes * 8ULL / 10ULL;
    return need <= have;
}

static void choose_timing(dcp_timing_mode_t* modes, int cnt,
        dcp_timing_mode_t* best, int verbose) {
    if (verbose) {
        u32 rate = g_dcp && g_dcp->phy ?
                dptx_phy_get_link_rate_mbps(g_dcp->phy) : 0;
        u32 lanes = g_dcp && g_dcp->phy ?
                dptx_phy_get_active_lanes(g_dcp->phy) : 0;
        if (g_ext_pd_port > 0)
            printf("displayd: DP link rate=%u Mbps lanes=%u\n", rate, lanes);
        for (int i = 0; i < cnt; i++) {
            printf("displayd: timing[%d] %ux%u valid=%u fps=",
                    i, modes[i].width, modes[i].height, modes[i].valid);
            print_fps(modes[i].fps);
            printf(" flags=%02x fit=%d bytes=%llu\n",
                    modes[i].pad[0], timing_fits_link(&modes[i]),
                    (unsigned long long)modes[i].width * modes[i].height * 4ULL);
        }
    }
#define COMPARE(a, b) { \
        long _a = (long)(a), _b = (long)(b); \
        if (_a > _b) { *best = modes[i]; continue; } \
        else if (_a < _b) { continue; } \
    }
    *best = modes[0];
    for (int i = 1; i < cnt; i++) {
        COMPARE(modes[i].valid, best->valid);
        /* Exclude only firmware-synthetic standard modes (bit 6). Sink EDID
         * timings may carry other flag bits (e.g. ultrawide 5120x1440 with
         * 0x88/0xa0); keeping resolution ahead of the flags==0 preference
         * retains those while still preferring a natural timing at the same
         * resolution (e.g. 4K@60 over 4K@75 with flags=0x10). */
        COMPARE((modes[i].pad[0] & 0x40u) == 0, (best->pad[0] & 0x40u) == 0);
        if (g_ext_pd_port > 0)
            COMPARE(timing_fits_link(&modes[i]), timing_fits_link(best));
        COMPARE(modes[i].width, best->width);
        COMPARE(modes[i].height, best->height);
        COMPARE(modes[i].pad[0] == 0, best->pad[0] == 0);
        COMPARE(modes[i].fps, best->fps);
    }
#undef COMPARE
    if (verbose) {
        printf("displayd: timing %dx%d valid=%u fps=", best->width,
                best->height, best->valid);
        print_fps(best->fps);
        printf(" pad=%02x%02x%02x%02x%02x%02x%02x%02x\n",
                best->pad[0], best->pad[1], best->pad[2], best->pad[3],
                best->pad[4], best->pad[5], best->pad[6], best->pad[7]);
    }
}

static void choose_color(dcp_color_mode_t* modes, int cnt,
        dcp_color_mode_t* best, u32 max_bpp, int verbose) {
    if (verbose) {
        for (int i = 0; i < cnt; i++)
            printf("displayd: color[%d] valid=%u colorimetry=%u eotf=%u enc=%u bpp=%u\n",
                    i, modes[i].valid, modes[i].colorimetry, modes[i].eotf,
                    modes[i].encoding, modes[i].bpp);
    }
#define COMPARE(a, b) { \
        long _a = (long)(a), _b = (long)(b); \
        if (_a > _b) { *best = modes[i]; continue; } \
        else if (_a < _b) { continue; } \
    }
    *best = modes[0];
    for (int i = 1; i < cnt; i++) {
        COMPARE(modes[i].valid, best->valid);
        COMPARE(modes[i].bpp <= max_bpp, best->bpp <= max_bpp);
        COMPARE(modes[i].bpp, best->bpp);
        COMPARE(-(long)modes[i].colorimetry, -(long)best->colorimetry);
        COMPARE(-(long)modes[i].encoding, -(long)best->encoding);
        COMPARE(-(long)modes[i].eotf, -(long)best->eotf);
    }
#undef COMPARE
    if (verbose)
        printf("displayd: color valid=%u bpp=%u colorimetry=%u eotf=%u enc=%u\n",
                best->valid, best->bpp, best->colorimetry, best->eotf,
                best->encoding);
}

static u64 map_framebuffer_iova(dcp_dev_t* dcp, u64 pa, u64 size) {
    u64 iova_dcp = dart_find_iova(dcp->dart_dcp,
            (u64)dart_vm_base(dcp->dart_dcp) + SZ_16K, (size_t)size);
    if (DART_IS_ERR(iova_dcp)) {
        printf("displayd: no IOVA on dart-dcp\n");
        return 0;
    }
    u64 iova_disp = dart_find_iova(dcp->dart_disp, (s64)iova_dcp, (size_t)size);
    if (DART_IS_ERR(iova_disp)) {
        printf("displayd: no IOVA on dart-disp0\n");
        return 0;
    }
    if (iova_disp != iova_dcp) {
        iova_dcp = dart_find_iova(dcp->dart_dcp, (s64)iova_disp, (size_t)size);
        if (DART_IS_ERR(iova_dcp) || iova_dcp != iova_disp) {
            printf("displayd: IOVA mismatch disp=0x%lx dcp=0x%lx\n", iova_disp, iova_dcp);
            return 0;
        }
    }
    if (dart_map(dcp->dart_disp, (uintptr_t)iova_disp, (void*)pa, (size_t)size) < 0) {
        printf("displayd: dart-disp0 map failed\n");
        return 0;
    }
    if (dart_map(dcp->dart_dcp, (uintptr_t)iova_dcp, (void*)pa, (size_t)size) < 0) {
        printf("displayd: dart-dcp map failed\n");
        dart_unmap(dcp->dart_disp, (uintptr_t)iova_disp, (size_t)size);
        return 0;
    }
    u64 dva = iova_dcp | dart_dva_base(dcp->dart_dcp);
    printf("displayd: fb mapped iova=0x%lx dva=0x%lx pa=0x%lx size=0x%lx\n",
            iova_dcp, dva, pa, size);
    return dva;
}

static void publish_fb_geometry(u32 w, u32 h, u32 bpp, u32 fmt) {
    volatile apple_m4_scratch_t* s = (volatile apple_m4_scratch_t*)
        m4_map_ram_nc(APPLE_M4_SCRATCH_PHYS, APPLE_M4_SCRATCH_SIZE);
    if (!s) {
        printf("displayd: scratch map failed for fb geometry\n");
        return;
    }
    s->fb_w = w;
    s->fb_h = h;
    s->fb_pitch = (w * 4u + 63u) & ~63u;
    s->fb_bpp = bpp;
    s->fb_format = fmt;
    s->fb_owner = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    s->fb_magic = APPLE_M4_FB_GEOM_MAGIC;
    __asm__ volatile("dsb sy" ::: "memory");
    printf("displayd: published fb geometry %ux%u fmt=0x%x\n", w, h, fmt);
}

static u64 displayd_prepare_fb(u32 w, u32 h) {
    u64 stride = ((u64)w * 4ULL + 63ULL) & ~63ULL;
    u64 need = (stride * h + 0x3fffULL) & ~0x3fffULL;
    if (need == 0)
        return 0;
    u64 pa = 0;
    if (fb_dma_va && fb_dma_size >= need) {
        pa = fb_phys;
    }
    else {
        ewokos_addr_t va = dma_alloc((u32)need);
        if (!va) {
            printf("displayd: dynamic fb dma_alloc(%llu) failed\n",
                    (unsigned long long)need);
            return 0;
        }
        ewokos_addr_t npa = dma_phy_addr(va);
        if (!npa) {
            dma_free(va);
            printf("displayd: dynamic fb dma_phy_addr failed\n");
            return 0;
        }
        fb_dma_va = va;
        fb_dma_size = need;
        fb_phys = npa;
        fb_size = need;
        pa = npa;
        printf("displayd: dynamic fb va=%llx pa=%llx size=%llu\n",
                (unsigned long long)va, (unsigned long long)npa,
                (unsigned long long)need);
    }
    if (g_fb_dva && g_fb_map_pa == pa && g_fb_map_size >= need)
        return g_fb_dva;
    u64 dva = map_framebuffer_iova(g_dcp, pa, need);
    if (!dva) {
        printf("displayd: framebuffer DART mapping failed\n");
        return 0;
    }
    g_fb_dva = dva;
    g_fb_map_pa = pa;
    g_fb_map_size = need;
    return dva;
}

/* back buffer for page-flip: always a dynamic dma allocation (the firmware
   GOP fb stays buffer 0), mapped through both DARTs exactly like the front.
   0 on any failure - the caller then keeps the legacy single-buffer push. */
static u64 displayd_prepare_fb2(u32 w, u32 h) {
    u64 stride = ((u64)w * 4ULL + 63ULL) & ~63ULL;
    u64 need = (stride * h + 0x3fffULL) & ~0x3fffULL;
    if (need == 0)
        return 0;
    if (!(fb2_dma_va && fb2_dma_size >= need)) {
        ewokos_addr_t va = dma_alloc((u32)need);
        if (!va) {
            printf("displayd: back fb dma_alloc(%llu) failed\n",
                    (unsigned long long)need);
            return 0;
        }
        ewokos_addr_t npa = dma_phy_addr(va);
        if (!npa) {
            dma_free(va);
            printf("displayd: back fb dma_phy_addr failed\n");
            return 0;
        }
        fb2_dma_va = va;
        fb2_dma_size = need;
        fb2_phys = npa;
        fb2_size = need;
        printf("displayd: back fb va=%llx pa=%llx size=%llu\n",
                (unsigned long long)va, (unsigned long long)npa,
                (unsigned long long)need);
    }
    if (g_fb2_dva && g_fb2_map_pa == fb2_phys && g_fb2_map_size >= need)
        return g_fb2_dva;
    u64 dva = map_framebuffer_iova(g_dcp, fb2_phys, need);
    if (!dva) {
        printf("displayd: back framebuffer DART mapping failed\n");
        return 0;
    }
    g_fb2_dva = dva;
    g_fb2_map_pa = fb2_phys;
    g_fb2_map_size = need;
    return dva;
}

static void displayd_fill_layer(dcp_layer_t* layer, u64 fb_dva,
        const dcp_timing_mode_t* t) {
    memset(layer, 0, sizeof(*layer));
    layer->planes[0].addr = fb_dva;
    layer->planes[0].stride = (t->width * 4u + 63u) & ~63u;
    layer->planes[0].addr_format = ADDR_PLANAR;
    layer->plane_cnt = 1;
    layer->width = t->width;
    layer->height = t->height;
    layer->surface_fmt = FMT_BGRA;
    layer->colorspace = 2;
    layer->eotf = EOTF_GAMMA_SDR;
    layer->transform = XFRM_NONE;
}

static int displayd_program_mode(int timing_cnt, int color_cnt) {
    int ret;
    dcp_timing_mode_t* tmodes = NULL;
    ret = dcp_ib_get_timing_modes(g_iboot, &tmodes);
    if (ret < 0 || ret != timing_cnt) {
        printf("displayd: get_timing_modes ret=%d cnt=%d\n", ret, timing_cnt);
        return -1;
    }
    dcp_timing_mode_t tbest;
    choose_timing(tmodes, timing_cnt, &tbest, 1);
    if (!tbest.valid || !tbest.width || !tbest.height || tbest.width > 8192 ||
        tbest.height > 8192 || tbest.fps < (1u << 16)) {
        printf("displayd: invalid timing mode\n");
        return -1;
    }
    u64 fb_dva = displayd_prepare_fb(tbest.width, tbest.height);
    if (!fb_dva)
        return -1;

    dcp_color_mode_t* cmodes = NULL;
    ret = dcp_ib_get_color_modes(g_iboot, &cmodes);
    if (ret < 0 || ret != color_cnt) {
        printf("displayd: get_color_modes ret=%d cnt=%d\n", ret, color_cnt);
        return -1;
    }
    dcp_color_mode_t cbest;
    choose_color(cmodes, color_cnt, &cbest, g_color_max_bpp, 1);
    if (!cbest.valid || cbest.bpp < 24 || cbest.bpp > g_color_max_bpp) {
        printf("displayd: invalid color mode\n");
        return -1;
    }

    dcp_layer_t layer;
    displayd_fill_layer(&layer, fb_dva, &tbest);

    /* Bring-up mirrors the bootloader: give the pipe a surface before
     * powering it on, then refresh HPD/modes, set the mode and program the
     * surface again for the new geometry. */
    ret = dcp_ib_set_surface(g_iboot, &layer);
    if (ret < 0) {
        printf("displayd: pre-power set_surface failed %d\n", ret);
        return -1;
    }
    printf("displayd: pre-power surface set ret=%d\n", ret);

    if ((ret = dcp_ib_set_power(g_iboot, true)) < 0) {
        printf("displayd: set_power(true) failed %d\n", ret);
        return -1;
    }
    mdelay(100);

    int rt_cnt = 0, rc_cnt = 0;
    int rhpd = dcp_ib_get_hpd(g_iboot, &rt_cnt, &rc_cnt);
    printf("displayd: post-power hpd=%d timing=%d color=%d\n",
            rhpd, rt_cnt, rc_cnt);
    if (rhpd > 0 && rt_cnt > 0 && rc_cnt > 0) {
        dcp_timing_mode_t* rtm = NULL;
        ret = dcp_ib_get_timing_modes(g_iboot, &rtm);
        if (ret == rt_cnt) {
            dcp_timing_mode_t rbest;
            choose_timing(rtm, ret, &rbest, 1);
            if (rbest.valid && rbest.width && rbest.height) {
                tbest = rbest;
            }
        }
        dcp_color_mode_t* rcm = NULL;
        ret = dcp_ib_get_color_modes(g_iboot, &rcm);
        if (ret == rc_cnt) {
            dcp_color_mode_t rcb;
            choose_color(rcm, ret, &rcb, g_color_max_bpp, 1);
            if (rcb.valid && rcb.bpp >= 24 && rcb.bpp <= g_color_max_bpp) {
                cbest = rcb;
            }
        }
        if (tbest.valid && tbest.width <= 8192 && tbest.height <= 8192) {
            u64 refb = displayd_prepare_fb(tbest.width, tbest.height);
            if (refb) {
                fb_dva = refb;
                displayd_fill_layer(&layer, fb_dva, &tbest);
            }
        }
    }

    for (int i = 0; i < 5; i++) {
        ret = dcp_ib_set_mode(g_iboot, &tbest, &cbest);
        if (ret >= 0)
            break;
        printf("displayd: set_mode failed %d (try %d)\n", ret, i + 1);
        mdelay(200);
    }
    if (ret < 0) {
        printf("displayd: set_mode failed %d\n", ret);
        return -1;
    }
    printf("displayd: mode set %dx%d\n", tbest.width, tbest.height);

    ret = dcp_ib_set_surface(g_iboot, &layer);
    if (ret < 0) {
        printf("displayd: set_surface failed %d\n", ret);
        return -1;
    }
    printf("displayd: surface set ret=%d\n", ret);
    g_cur_w = tbest.width;
    g_cur_h = tbest.height;
    g_cur_fps = tbest.fps;
    g_cur_bpp = cbest.bpp;
    g_cur_enc = cbest.encoding;
    g_cur_col = cbest.colorimetry;
    g_cur_eotf = cbest.eotf;
    g_cur_valid = 1;
    g_mode_change_cnt = 0;
    u32 fb_stride = (tbest.width * 4u + 63u) & ~63u;
    publish_fb_geometry(tbest.width, tbest.height, cbest.bpp,
            APPLE_M4_FB_FMT_BGRA);
    /* timing fps is 16.16 fixed point: derive the final presentation
       period from the negotiated mode instead of a fixed constant */
    u64 period_us = ((1000000ULL << 16) + (u64)tbest.fps / 2ULL) /
            (u64)tbest.fps;
    if(period_us < 1000ULL)
        period_us = 1000ULL;
    if(period_us > 1000000ULL)
        period_us = 1000000ULL;
    fbdisplayd_set_frame_period_us((uint32_t)period_us);
    printf("displayd: present cap %llu us\n",
            (unsigned long long)period_us);
    mdelay(150);
    if (g_dcp)
        (void)dcp_audio_probe(g_dcp);

    void* fb_cpu = fb_dma_va ? (void*)fb_dma_va :
            m4_map_ram_nc(fb_phys, (u32)fb_size);
    if (!fb_cpu) {
        printf("displayd: framebuffer CPU map failed\n");
        return -1;
    }
    memset(&_fb_info, 0, sizeof(_fb_info));
    _fb_info.width = tbest.width;
    _fb_info.height = tbest.height;
    _fb_info.vwidth = tbest.width;
    _fb_info.vheight = tbest.height;
    _fb_info.pitch = fb_stride;
    _fb_info.depth = 32;
    _fb_info.pointer = (ewokos_addr_t)(uintptr_t)fb_cpu;
    _fb_info.size = (uint32_t)fb_size;
    _fb_info.size_max = (uint32_t)fb_size;
    _fb_info.dma_id = -1;
    _fb_info.phy_base = fb_phys;
    _fb_info.bus_base = fb_phys;

    /* arm atomic page-flip: the surface above scans buffer 0, so reset the
       flip bookkeeping to front=0 (also on hotplug reprogram) and try to
       map a back buffer. any failure keeps the legacy single-buffer push. */
    g_flip_enabled = 0;
    g_flip_failed = 0;
    g_front_idx = 0;
    g_swap_pending = 0;
    g_flip_period_us = (u32)period_us;
    if (displayd_prepare_fb2(tbest.width, tbest.height)) {
        g_flip_enabled = 1;
        printf("displayd: page-flip armed back dva=0x%llx period=%llu us\n",
                (unsigned long long)g_fb2_dva, (unsigned long long)period_us);
    }
    else {
        printf("displayd: page-flip unavailable, single-buffer push\n");
    }

    printf("displayd: done\n");
    return 0;
}

static int displayd_wait_pd_hpd(int pd_port, int timeout_ms) {
    for (int waited = 0; waited < timeout_ms; waited += 100) {
        bsp_usbpd_port_t ps;
        memset(&ps, 0, sizeof(ps));
        if (bsp_usbpd_probe(pd_port, &ps) == 0 && ps.ok &&
                ((ps.dp_status_rx & (1u << 7)) ||
                 (ps.data_status & BSP_USBPD_DATA_HPD_LEVEL)))
            return 1;
        usleep(100 * 1000);
    }
    return 0;
}

static int displayd_try_bringup(const display_config_t* cfg) {
    printf("displayd: try dcp=%s dptx=%s index=%u\n", cfg->dcp,
            cfg->dptx_phy, cfg->dcp_index);
    adt_init_runtime();
    chip_id = T8132;
    is_mac = 1;

    g_color_max_bpp = 32;
    g_dcp = dcp_init(cfg);
    if (!g_dcp) {
        printf("displayd: dcp_init failed\n");
        return -1;
    }
    printf("displayd: dcp_init ok\n");

    int ret;

    g_iboot = dcp_ib_init(g_dcp);
    if (!g_iboot) {
        printf("displayd: dcp_ib_init failed\n");
        return -1;
    }
    printf("displayd: iboot interface ok\n");
    /* firmware services need a short settle window after iboot EPIC start;
     * the old slow framebuffer console used to provide this accidentally. */
    mdelay(200);

    ret = dcp_connect_dptx(g_dcp);
    if (ret < 0) {
        printf("displayd: dcp_connect_dptx failed %d\n", ret);
        return -1;
    }
    printf("displayd: dptx connected\n");
    if (cfg->pd_port <= 0) {
        ret = dcp_set_hpd(g_dcp, true);
        printf("DPTXPort: set_hpd(1) ret=%d\n", ret);
        if (ret < 0)
            return -1;
    }

    int timing_cnt = 0, color_cnt = 0, hpd = 0;
    int pd_hpd_pulsed = cfg->pd_port <= 0;
    int pd_wait = cfg->pd_port > 0 ? 50 : 0;
    for (int i = 0; i < 100; i++) {
        if (dcp_work(g_dcp) < 0) {
            printf("displayd: dcp_work failed during HPD wait\n");
            return -1;
        }
        if (!pd_hpd_pulsed) {
            bsp_usbpd_port_t ps;
            memset(&ps, 0, sizeof(ps));
            if (bsp_usbpd_probe(cfg->pd_port, &ps) == 0 && ps.ok &&
                    ((ps.dp_status_rx & (1u << 7)) ||
                     (ps.data_status & BSP_USBPD_DATA_HPD_LEVEL))) {
                printf("displayd: PD HPD high observed\n");
                pd_hpd_pulsed = 1;
                mdelay(200);
                int hr = dcp_set_hpd(g_dcp, true);
                printf("DPTXPort: set_hpd(1) ret=%d\n", hr);
                if (hr < 0)
                    return -1;
            } else {
                if (--pd_wait <= 0) {
                    printf("displayd: PD HPD not high\n");
                    return -1;
                }
                usleep(100 * 1000);
                continue;
            }
        }
        hpd = dcp_ib_get_hpd(g_iboot, &timing_cnt, &color_cnt);
        if (hpd < 0) {
            printf("displayd: get_hpd failed %d\n", hpd);
            return -1;
        }
        if (hpd && timing_cnt > 0 && color_cnt > 0)
            break;
        usleep(100 * 1000);
    }
    printf("displayd: hpd=%d timing=%d color=%d\n", hpd, timing_cnt, color_cnt);
    if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
        printf("displayd: no connected display/modes\n");
        return -1;
    }

    g_ext_pd_port = cfg->pd_port > 0 ? (u32)cfg->pd_port : 0;
    g_ext_hpd_state = 1;
    if (cfg->pd_port <= 0)
        g_primary_hpd_state = 1;
    return displayd_program_mode(timing_cnt, color_cnt);
}

static void displayd_cleanup_failed(void) {
    g_fb_dva = 0;
    g_fb_map_pa = 0;
    g_fb_map_size = 0;
    g_fb2_dva = 0;
    g_fb2_map_pa = 0;
    g_fb2_map_size = 0;
    g_flip_enabled = 0;
    if (g_iboot) {
        (void)dcp_ib_shutdown(g_iboot);
        g_iboot = NULL;
    }
    if (g_dcp) {
        (void)dcp_shutdown(g_dcp, false);
        g_dcp = NULL;
    }
}

static void displayd_note_path(const char* name) {
    int fd = open("/tmp/displayd.path", O_WRONLY | O_CREAT | O_TRUNC);
    if (fd >= 0) {
        (void)write(fd, name, strlen(name));
        (void)write(fd, "\n", 1);
        close(fd);
    }
}

static int displayd_try_ext(const display_config_t* cfg, const char* path) {
    printf("displayd: trying %s\n", path);
    if (displayd_try_bringup(cfg) == 0) {
        displayd_note_path(path);
        return 0;
    }
    displayd_cleanup_failed();
    return -1;
}

static int displayd_bringup(void) {
    static const display_config_t cfg_primary = {
        .dcp = "/arm-io/dcp",
        .dcp_dart = "/arm-io/dart-dcp",
        .disp_dart = "/arm-io/dart-disp0",
        .dptx_phy = "/arm-io/dptx-phy",
        .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
        .pmgr_dev = "DISP0_CPU0",
        .dcp_alias = "dcp",
        .dcp_index = 0,
        .num_dptxports = 2,
        .die = 0,
        .dpxbar_base = 0,
        .dpxbar_state = -1,
        .pd_port = -1,
    };
    /* J773g: display-port-3 (ATC3) uses dcpext0 (dcp@286e00000) + selector 2;
     * display-port-1 (ATC1) uses dcpext1 (dcp@48ae00000) + selector 4. */
    static const display_config_t cfg_ext0 = {
        .dcp = "/arm-io/dcpext0",
        .dcp_dart = "/arm-io/dart-dcpext0",
        .disp_dart = "/arm-io/dart-dispext0",
        .dptx_phy = "/arm-io/atc-phy3",
        .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
        .pmgr_dev = "DISPEXT0_CPU0",
        .dcp_alias = "dcpext0",
        .dcp_index = 1,
        .num_dptxports = 2,
        .die = 0,
        .dpxbar_base = 0x41b04c000ULL,
        .dpxbar_state = 2,
        .pd_port = 2,
    };
    static const display_config_t cfg_ext1 = {
        .dcp = "/arm-io/dcpext1",
        .dcp_dart = "/arm-io/dart-dcpext1",
        .disp_dart = "/arm-io/dart-dispext1",
        .dptx_phy = "/arm-io/atc-phy1",
        .dp2hdmi_gpio = "/arm-io/dp2hdmi-gpio0",
        .pmgr_dev = "DISPEXT1_CPU0",
        .dcp_alias = "dcpext1",
        .dcp_index = 2,
        .num_dptxports = 2,
        .die = 0,
        .dpxbar_base = 0x40b04c000ULL,
        .dpxbar_state = 4,
        .pd_port = 1,
    };

    printf("displayd: start (user-space DCP HDMI/USB-C DP bring-up)\n");
    int right_flip = 0, right_pin = 0, right_hpd = 0, right_att = 0;
    int left_flip = 0, left_pin = 0, left_hpd = 0, left_att = 0;
    int have_right_dp = bsp_usbpd_dp_info(2, &right_flip, &right_pin,
            &right_hpd, &right_att) == 0;
    int have_left_dp = !have_right_dp && bsp_usbpd_dp_info(1, &left_flip, &left_pin,
            &left_hpd, &left_att) == 0;
    printf("displayd: USB-C DP right=%d(att=%d pin=%d flip=%d hpd=%d) "
            "left=%d(att=%d pin=%d flip=%d hpd=%d)\n",
            have_right_dp, right_att, right_pin, right_flip, right_hpd,
            have_left_dp, left_att, left_pin, left_flip, left_hpd);
    if ((have_right_dp && right_att && !right_hpd) ||
            (have_left_dp && left_att && !left_hpd)) {
        int pd_port = have_right_dp ? 2 : 1;
        if (displayd_wait_pd_hpd(pd_port, 3000)) {
            if (have_right_dp)
                right_hpd = 1;
            else
                left_hpd = 1;
        }
        printf("displayd: PD HPD wait right=%d left=%d\n", right_hpd, left_hpd);
    }

    if (have_right_dp && displayd_try_ext(&cfg_ext0, "dcpext0/ATC3") == 0)
        return 0;
    if (have_left_dp && displayd_try_ext(&cfg_ext1, "dcpext1/ATC1") == 0)
        return 0;

    if (displayd_try_bringup(&cfg_primary) == 0) {
        displayd_note_path("primary");
        return 0;
    }
    displayd_cleanup_failed();

    if ((right_att || left_att) && !have_right_dp && !have_left_dp) {
        if (right_att && displayd_try_ext(&cfg_ext0, "dcpext0/ATC3") == 0)
            return 0;
        if (left_att && displayd_try_ext(&cfg_ext1, "dcpext1/ATC1") == 0)
            return 0;
    }
    return -1;
}

static uint32_t fb_flush_rect(const disp_info_t* fbinfo, const graph_t* g,
        const grect_t* r) {
    if (!fbinfo || !g || !g->buffer || !r || fbinfo->pointer == 0)
        return 0;
    if (r->w <= 0 || r->h <= 0)
        return 0;
    int32_t x0 = r->x < 0 ? 0 : r->x;
    int32_t y0 = r->y < 0 ? 0 : r->y;
    int32_t x1 = r->x + r->w;
    int32_t y1 = r->y + r->h;
    if (x1 > (int32_t)g->w) x1 = g->w;
    if (y1 > (int32_t)g->h) y1 = g->h;
    if (x1 > (int32_t)fbinfo->width) x1 = (int32_t)fbinfo->width;
    if (y1 > (int32_t)fbinfo->height) y1 = (int32_t)fbinfo->height;
    if (x0 >= x1 || y0 >= y1)
        return 0;

    /* Copy each scanline with a sequential memcpy rather than a per-pixel
       volatile 32-bit store loop. The scan-out is Normal-Non-Cacheable: a
       volatile per-pixel store is one 4-byte transaction per pixel (no
       write-combining), which costs ~12ms for a full 3840x2160 frame and
       drops the panel to ~2fps under full-frame motion (scroll/video/shader).
       A contiguous per-row copy lets the wide stores merge into DRAM bursts. */
    uint8_t* dst = (uint8_t*)(uintptr_t)fbinfo->pointer;
    const uint8_t* src = (const uint8_t*)g->buffer;
    uint32_t row_bytes = (uint32_t)(x1 - x0) * 4u;
    uint32_t src_off = (uint32_t)x0 * 4u;
    uint32_t dst_off = (uint32_t)x0 * 4u;
    for (int32_t y = y0; y < y1; y++) {
        memcpy(dst + (uint64_t)y * fbinfo->pitch + dst_off,
               src + (uint64_t)y * (uint64_t)g->w * 4u + src_off,
               row_bytes);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return row_bytes * (uint32_t)(y1 - y0);
}

static uint32_t fb_flush(const disp_info_t* fbinfo, const graph_t* g) {
    if (!g)
        return 0;
    grect_t r = { 0, 0, g->w, g->h };
    return fb_flush_rect(fbinfo, g, &r);
}

static disp_info_t* fb_get_info(void) {
    return &_fb_info;
}

/* point the published fbinfo at buffer idx; everything but the base
   addresses/size is shared geometry set at mode-program time */
static void flip_fb_info(int idx) {
    if (idx == 1 && fb2_dma_va) {
        _fb_info.pointer = (ewokos_addr_t)(uintptr_t)fb2_dma_va;
        _fb_info.phy_base = fb2_phys;
        _fb_info.bus_base = fb2_phys;
        _fb_info.size = (uint32_t)fb2_size;
    }
    else {
        void* fb_cpu = fb_dma_va ? (void*)fb_dma_va :
                m4_map_ram_nc(fb_phys, (u32)fb_size);
        _fb_info.pointer = (ewokos_addr_t)(uintptr_t)fb_cpu;
        _fb_info.phy_base = fb_phys;
        _fb_info.bus_base = fb_phys;
        _fb_info.size = (uint32_t)fb_size;
    }
}

static int displayd_flip_begin(void) {
    if (!g_flip_enabled || g_flip_failed || !g_iboot)
        return -1;
    /* DCP latches a committed swap at the next vblank. this transport has
       no swap-completion callback wired (the iBoot endpoint runs without a
       recv handler), so wait out one full refresh period plus a margin
       from swap_end before drawing into the old front buffer. */
    if (g_swap_pending) {
        uint64_t now = 0;
        uint64_t wait = (uint64_t)g_flip_period_us + 1000ULL;
        if (g_swap_commit_us != 0 && kernel_tic(NULL, &now) == 0) {
            uint64_t due = g_swap_commit_us + wait;
            wait = now < due ? due - now : 0;
        }
        if (wait > 0)
            usleep((useconds_t)wait);
        g_swap_pending = 0;
    }
    flip_fb_info(g_front_idx ^ 1);
    return 0;
}

static void displayd_flip_commit(void) {
    int back = g_front_idx ^ 1;
    u64 dva = back == 1 ? g_fb2_dva : g_fb_dva;
    dcp_timing_mode_t t;
    memset(&t, 0, sizeof(t));
    t.width = g_cur_w;
    t.height = g_cur_h;
    dcp_layer_t layer;
    displayd_fill_layer(&layer, dva, &t);
    dcp_rect_t rect = { g_cur_w, g_cur_h, 0, 0 };

    pthread_mutex_lock(&g_dcp_io_lock);
    int swap_id = dcp_ib_swap_begin(g_iboot);
    int ret = -1;
    if (swap_id >= 0) {
        ret = dcp_ib_swap_set_layer(g_iboot, 0, &layer, &rect, &rect);
        /* close the transaction even when set_layer failed, so the
           firmware is never left with an open swap */
        int er = dcp_ib_swap_end(g_iboot);
        if (ret >= 0)
            ret = er;
    }
    pthread_mutex_unlock(&g_dcp_io_lock);

    if (ret < 0) {
        printf("displayd: swap failed begin=%d ret=%d, single-buffer fallback\n",
                swap_id, ret);
        g_flip_failed = 1;
        /* keep this frame visible: copy the back buffer into the scanned
           front (legacy tearing behaviour, but nothing is lost) */
        void* front_cpu = fb_dma_va ? (void*)fb_dma_va :
                m4_map_ram_nc(fb_phys, (u32)fb_size);
        if (front_cpu && fb2_dma_va) {
            u64 n = fb2_size < fb_size ? fb2_size : fb_size;
            memcpy(front_cpu, (void*)fb2_dma_va, (size_t)n);
            __asm__ volatile("dsb sy" ::: "memory");
        }
        flip_fb_info(g_front_idx);
        return;
    }
    g_front_idx = back;
    g_swap_pending = 1;
    uint64_t now = 0;
    if (kernel_tic(NULL, &now) != 0)
        now = 0; /* begin falls back to a full-period sleep */
    g_swap_commit_us = now;
}

static void displayd_ext_reconnect(void) {
    if (!g_dcp || !g_iboot)
        return;
    int timing_cnt = 0, color_cnt = 0, hpd = 0;
    for (int i = 0; i < 50; i++) {
        if (dcp_work(g_dcp) < 0)
            return;
        hpd = dcp_ib_get_hpd(g_iboot, &timing_cnt, &color_cnt);
        if (hpd < 0)
            return;
        if (hpd && timing_cnt > 0 && color_cnt > 0)
            break;
        usleep(100 * 1000);
    }
    if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
        printf("displayd: DP reconnect wait failed hpd=%d timing=%d color=%d\n",
                hpd, timing_cnt, color_cnt);
        return;
    }
    printf("displayd: DP reconnect programming mode\n");
    (void)displayd_program_mode(timing_cnt, color_cnt);
}

static int dp_audio_dev_cntl(int cmd, proto_t* in, proto_t* out) {
    switch (cmd) {
    case DP_AUDIO_CMD_OPEN: {
        if (g_dp_audio_on) {
            if (out)
                PF->addi(out, DP_AUDIO_PERIOD_BYTES);
            return 0;
        }
        if (!g_dcp || sio_probe() != 0)
            return -1;
        pthread_mutex_lock(&g_dcp_io_lock);
        int orc = 0;
        if (dcp_audio_probe(g_dcp) != 0) {
            orc = -1;
        } else if (dcp_audio_stream_open_prepare(g_dcp) != 0) {
            orc = -1;
        } else if (sio_dp_open(0x66) != 0) {
            dcp_audio_stream_stop(g_dcp);
            orc = -1;
        } else if (dcp_audio_stream_start(g_dcp) != 0) {
            sio_dp_stop();
            dcp_audio_stream_stop(g_dcp);
            orc = -1;
        }
        pthread_mutex_unlock(&g_dcp_io_lock);
        if (orc != 0)
            return -1;
        g_dp_audio_on = 1;
        printf("displayd: DP audio stream open period=%u\n", DP_AUDIO_PERIOD_BYTES);
        if (out)
            PF->addi(out, DP_AUDIO_PERIOD_BYTES);
        return 0;
    }
    case DP_AUDIO_CMD_WRITE: {
        if (!g_dp_audio_on || !in)
            return -1;
        static u8 scratch[16384];
        int len = (int)in->size;
        if (len <= 0)
            return 0;
        if (len > (int)sizeof(scratch))
            len = (int)sizeof(scratch);
        len -= len & 3;
        if (len <= 0)
            return 0;
        proto_read_to(in, scratch, len);
        int wr = sio_dp_write(scratch, (unsigned)len);
        if (out)
            PF->addi(out, wr);
        return 0;
    }
    case DP_AUDIO_CMD_STATUS:
        if (out)
            PF->addi(out, g_dp_audio_on ? sio_dp_pending() : -1);
        return 0;
    case DP_AUDIO_CMD_ACIO_FORCE: {
        if (!in)
            return -1;
        int port = proto_read_int(in);
        int usb4 = proto_read_int(in);
        if (port < 0 || port >= BSP_USBPD_PORTS)
            return -1;
        int atc_idx = port == 0 ? 0 : (port == 1 ? 1 : 3);
        int arc = atc_usb4_init_idx(atc_idx, usb4);
        int src = -1;
        int trc = -1;
        struct bsp_acio_topology topo;
        memset(&topo, 0, sizeof(topo));
        if (arc == 0) {
            src = bsp_acio_start_forced(port, 1, 1);
            printf("displayd: forced ACIO port=%d usb4=%d start rc=%d\n",
                    port, usb4, src);
            if (src == 0) {
                g_usb4_started[port] = 1;
                trc = bsp_acio_scan_topology(port, &topo);
                printf("displayd: forced ACIO port=%d topology rc=%d "
                        "vid=%04x did=%04x ports=%u routers=%u\n",
                        port, trc, topo.root.vendor_id, topo.root.device_id,
                        topo.port_count, topo.router_count);
            }
        } else {
            printf("displayd: atc_usb4_init_idx(%d,%d) rc=%d\n",
                    atc_idx, usb4, arc);
        }
        if (out) {
            PF->addi(out, arc);
            PF->addi(out, src);
            PF->addi(out, trc);
            PF->addi(out, topo.root.vendor_id);
            PF->addi(out, topo.root.device_id);
            PF->addi(out, topo.root.max_port);
            PF->addi(out, topo.root.upstream_port);
            PF->addi(out, topo.root.tb_version);
            PF->addi(out, (int32_t)topo.root.route);
            PF->addi(out, topo.port_count);
            PF->addi(out, topo.router_count);
        }
        return 0;
    }
    case DP_AUDIO_CMD_STOP:
        if (g_dp_audio_on) {
            pthread_mutex_lock(&g_dcp_io_lock);
            sio_dp_stop();
            dcp_audio_stream_stop(g_dcp);
            pthread_mutex_unlock(&g_dcp_io_lock);
            g_dp_audio_on = 0;
            printf("displayd: DP audio stream closed\n");
        }
        return 0;
    default:
        return -1;
    }
}

static int displayd_get_hpd_quiet(int* timing_cnt, int* color_cnt) {
    dcp_ib_set_quiet(1);
    pthread_mutex_lock(&g_dcp_io_lock);
    int hpd = dcp_ib_get_hpd(g_iboot, timing_cnt, color_cnt);
    pthread_mutex_unlock(&g_dcp_io_lock);
    dcp_ib_set_quiet(0);
    return hpd;
}

static int displayd_select_modes(int timing_cnt, int color_cnt,
        dcp_timing_mode_t* tbest, dcp_color_mode_t* cbest) {
    dcp_timing_mode_t* tmodes = NULL;
    dcp_color_mode_t* cmodes = NULL;
    dcp_ib_set_quiet(1);
    int r = dcp_ib_get_timing_modes(g_iboot, &tmodes);
    if (r < 0 || r != timing_cnt || !tmodes) {
        dcp_ib_set_quiet(0);
        return -1;
    }
    choose_timing(tmodes, timing_cnt, tbest, 0);
    r = dcp_ib_get_color_modes(g_iboot, &cmodes);
    if (r < 0 || r != color_cnt || !cmodes) {
        dcp_ib_set_quiet(0);
        return -1;
    }
    choose_color(cmodes, color_cnt, cbest, g_color_max_bpp, 0);
    dcp_ib_set_quiet(0);
    return 0;
}

static void displayd_hotplug_poll(void) {
    if (!g_dcp || !g_iboot)
        return;
    int timing_cnt = 0, color_cnt = 0;
    int hpd = displayd_get_hpd_quiet(&timing_cnt, &color_cnt);
    if (hpd < 0)
        return;

    if (g_ext_pd_port == 0) {
        if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
            if (g_primary_hpd_state != 0) {
                printf("displayd: primary HPD 1 -> 0\n");
                g_primary_hpd_state = 0;
                g_mode_change_cnt = 0;
            }
            return;
        }
        if (g_primary_hpd_state == 0) {
            printf("displayd: primary HPD 0 -> 1\n");
            for (int i = 0; i < 20; i++) {
                pthread_mutex_lock(&g_dcp_io_lock);
                (void)dcp_work(g_dcp);
                pthread_mutex_unlock(&g_dcp_io_lock);
                hpd = displayd_get_hpd_quiet(&timing_cnt, &color_cnt);
                if (hpd > 0 && timing_cnt > 0 && color_cnt > 0)
                    break;
                usleep(100000);
            }
            g_primary_hpd_state = 1;
            if (hpd > 0 && timing_cnt > 0 && color_cnt > 0) {
                printf("displayd: primary reconnect programming mode\n");
                pthread_mutex_lock(&g_dcp_io_lock);
                (void)displayd_program_mode(timing_cnt, color_cnt);
                pthread_mutex_unlock(&g_dcp_io_lock);
            }
            return;
        }
    } else if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
        return;
    }

    /* HPD may stay high while a monitor swaps EDID/resolution; compare the
     * selected mode periodically and reprogram after it is stable. */
    if ((++g_hotplug_mode_ticks % 2) != 0)
        return;
    dcp_timing_mode_t tb;
    dcp_color_mode_t cb;
    pthread_mutex_lock(&g_dcp_io_lock);
    int sr = displayd_select_modes(timing_cnt, color_cnt, &tb, &cb);
    pthread_mutex_unlock(&g_dcp_io_lock);
    if (sr < 0)
        return;
    int changed = !g_cur_valid || tb.width != g_cur_w || tb.height != g_cur_h ||
            tb.fps != g_cur_fps || cb.bpp != g_cur_bpp ||
            cb.encoding != g_cur_enc || cb.eotf != g_cur_eotf ||
            cb.colorimetry != g_cur_col;
    if (!changed) {
        g_mode_change_cnt = 0;
        return;
    }
    if (++g_mode_change_cnt < 2)
        return;
    printf("displayd: hotplug mode change %ux%u -> %ux%u\n",
            g_cur_w, g_cur_h, tb.width, tb.height);
    g_mode_change_cnt = 0;
    pthread_mutex_lock(&g_dcp_io_lock);
    (void)displayd_program_mode(timing_cnt, color_cnt);
    pthread_mutex_unlock(&g_dcp_io_lock);
}

static void* dcp_work_thread(void* arg) {
    (void)arg;
    int last_err = 0;
    int hpd_polls = 0;
    for (;;) {
        if (g_dcp && g_iboot) {
            pthread_mutex_lock(&g_dcp_io_lock);
            int wr = dcp_work(g_dcp);
            pthread_mutex_unlock(&g_dcp_io_lock);
            if (wr < 0 && last_err == 0)
                printf("displayd: dcp_work error %d\n", wr);
            last_err = wr;
        }
        if (++hpd_polls >= 50) {
            hpd_polls = 0;
            displayd_hotplug_poll();
            if (g_ext_pd_port > 0 && g_iboot) {
                bsp_usbpd_port_t ps;
                memset(&ps, 0, sizeof(ps));
                if (bsp_usbpd_probe((int)g_ext_pd_port, &ps) == 0 && ps.ok) {
                    int connected = (ps.status & BSP_USBPD_STATUS_PLUG) &&
                            (ps.data_status & BSP_USBPD_DATA_DP);
                    int hpd = (connected &&
                            ((ps.dp_status_rx & (1u << 7)) ||
                             (ps.data_status & BSP_USBPD_DATA_HPD_LEVEL))) ? 1 : 0;
                    if (g_ext_hpd_state < 0) {
                        g_ext_hpd_state = hpd;
                    } else if (hpd != g_ext_hpd_state) {
                        printf("displayd: PD HPD %d -> %d\n", g_ext_hpd_state, hpd);
                        g_ext_hpd_state = hpd;
                        if (hpd)
                            displayd_ext_reconnect();
                    }
                }
            }
            for (int p = 0; p < BSP_USBPD_PORTS; p++) {
                if ((u32)p == g_ext_pd_port)
                    continue;
                bsp_usbpd_port_t ps;
                memset(&ps, 0, sizeof(ps));
                if (bsp_usbpd_probe(p, &ps) != 0 || !ps.ok)
                    continue;
                int is_tbt = (ps.data_status & BSP_USBPD_DATA_TBT) != 0;
                int is_usb4 = !is_tbt &&
                        (ps.data_status & BSP_USBPD_DATA_USB4) != 0;
                if (g_usb4_started[p]) {
                    if (!is_usb4 && !is_tbt) {
                        printf("displayd: port %d USB4/TB detached\n", p);
                        (void)bsp_acio_stop(p);
                        g_usb4_started[p] = 0;
                    } else {
                        (void)bsp_acio_poll_hotplug(p);
                    }
                    continue;
                }
                if (is_usb4 || is_tbt) {
                    int atc_idx = p == 0 ? 0 : (p == 1 ? 1 : 3);
                    printf("displayd: port %d %s mode, init ATCPHY\n",
                            p, is_usb4 ? "USB4" : "TBT");
                    if (atc_usb4_init_idx(atc_idx, is_usb4) == 0) {
                        int rr = bsp_acio_start(p, 1);
                        printf("displayd: port %d ACIO start rc=%d\n", p, rr);
                        if (rr == 0)
                            g_usb4_started[p] = 1;
                    }
                }
            }
        }
        if (g_dp_audio_on)
            sio_dp_service();
        usleep(10000);
    }
    return NULL;
}

static int fb_hw_init(uint32_t w, uint32_t h, uint32_t dep) {
    (void)w; (void)h; (void)dep;
    if (_fb_info.width != 0)
        return 0;
    int r = displayd_bringup();
    if (r < 0) {
        printf("displayd: bringup failed %d\n", r);
        return -1;
    }
    rtkit_set_syslog_printing(0);
    kboot_set_quiet(1);
    if (!_dcp_thread_started) {
        if (pthread_create(&_dcp_tid, NULL, dcp_work_thread, NULL) == 0) {
            pthread_detach(_dcp_tid);
            _dcp_thread_started = 1;
        }
    }
    return 0;
}

static char* displayd_dev_cmd(int from_pid, int argc, char** argv) {
    (void)from_pid;
    static char buf[720];
    uint32_t n=0; uint64_t gate=0,fb=0,fl=0,cm=0;
    fbdisplayd_flush_debug(&n,&gate,&fb,&fl,&cm);
    uint32_t sc[6] = {0};
    fbdisplayd_scanout_debug(sc);
    int gpu=0,cpu=0,hasg=0,bltl=0,rotl=0,scen=0;
    fbdisplayd_push_debug(&gpu,&cpu,&hasg,&bltl,&rotl,&scen);
    if(argc>0 && strcmp(argv[0],"mode")==0) {
        snprintf(buf,sizeof(buf),
            "mode %ux%u fps=%u period=%uus flip=%d\nflushes=%u gate=%lluus flipbegin=%lluus flush=%lluus commit=%lluus\nscfail en=%u g2d=%u graph=%u fbinfo=%u off=%u phy=%u\npush gpu=%d cpu=%d has_g2d=%d blt_latched=%d rot_latched=%d scen=%d\n",
            g_cur_w,g_cur_h,(unsigned)(g_cur_fps>>16),g_flip_period_us,g_flip_enabled,
            n,(unsigned long long)gate,(unsigned long long)fb,
            (unsigned long long)fl,(unsigned long long)cm,
            sc[0],sc[1],sc[2],sc[3],sc[4],sc[5],
            gpu,cpu,hasg,bltl,rotl,scen);
        return buf;
    }
    return NULL;
}

int main(int argc, char** argv) {
    (void)argc; (void)argv;
    int lfd = open("/tmp/displayd.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (lfd >= 0) {
        dup2(lfd, 1);
        dup2(lfd, 2);
        if (lfd > 2)
            close(lfd);
        setvbuf(stdout, NULL, _IONBF, 0);
        setvbuf(stderr, NULL, _IONBF, 0);
    }
    printf("displayd: main-enter\n");
    sys_info_t si;
    int sire = sys_get_sys_info(&si);
    if (sire != 0) {
        printf("displayd: sysinfo failed %d\n", sire);
        return 0;
    }
    const apple_m4_platform_data_t* pd =
        (const apple_m4_platform_data_t*)si.platform_data;
    if (pd == NULL || pd->fb.phy_base == 0) {
        printf("displayd: no GOP/real display (QEMU), skipping\n");
        return 0;
    }
    printf("displayd: real display fb=0x%lx %ux%u\n",
            pd->fb.phy_base, pd->fb.width, pd->fb.height);
    fb_fw_phys = pd->fb.phy_base;
    fb_fw_size = pd->fb.size;
    if (!fb_fw_size)
        fb_fw_size = (u64)pd->fb.pitch * pd->fb.height;
    if (fb_fw_size < 0x4000)
        fb_fw_size = 0x4000;
    fb_phys = fb_fw_phys;
    fb_size = fb_fw_size;

    displayd_t fbd;
    memset(&fbd, 0, sizeof(fbd));
    fbd.flush = fb_flush;
    fbd.init = fb_hw_init;
    fbd.get_info = fb_get_info;
    fbd.splash = NULL;
    fbdisplayd_set_flush_rect(fb_flush_rect);
    fbdisplayd_set_page_flip(displayd_flip_begin, displayd_flip_commit);
    fbdisplayd_set_dev_cntl(dp_audio_dev_cntl);
    fbdisplayd_set_dev_cmd(displayd_dev_cmd);
    int r = fbdisplayd_run(&fbd, "/dev/disp0", 1280, 720, "", 0);
    if (r < 0)
        printf("displayd: fbdisplayd_run failed %d\n", r);
    return r;
}
