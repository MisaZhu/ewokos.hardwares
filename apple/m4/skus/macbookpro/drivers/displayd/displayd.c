/* SPDX-License-Identifier: MIT */
/* Apple M4 MacBook Pro (J604) user-space display driver: DCP internal panel
 * and external USB-C DP / HDMI bring-up. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <ewoksys/klog.h>
#include <ewoksys/ipc.h>
#include <sysinfo.h>
#include <apple_m4_platform.h>
#include <displayd/displayd.h>
#include <graph/graph.h>
#include <graph/graph_image.h>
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
static uint32_t fb_fw_width;
static uint32_t fb_fw_height;
static uint32_t fb_fw_pitch;
static uint32_t fb_fw_format;
static uint32_t fb_fw_rmask, fb_fw_gmask, fb_fw_bmask;
static int fb_fw_fallback;
static u64 fb_dma_size;
static ewokos_addr_t fb_dma_va;

static dcp_dev_t* g_dcp;
static dcp_iboot_if_t* g_iboot;
static disp_info_t _fb_info;
static pthread_t _dcp_tid;
static int _dcp_thread_started;
static u64 g_fb_dva;
static u64 g_fb_map_pa;
static u64 g_fb_map_size;
static int g_ext_pd_port = -1;
static int g_ext_hpd_state = -1;
static int g_usb4_started[BSP_USBPD_PORTS];
static u32 g_cur_w, g_cur_h, g_cur_fps, g_cur_bpp, g_cur_enc, g_cur_col, g_cur_eotf;
static int g_cur_valid;
static int g_primary_hpd_state = -1;
static int g_internal_panel;
static int g_panel_power_on;
static int g_panel_timing_cnt;
static int g_panel_color_cnt;
static int g_display_sleeping;
static int g_brightness = 255;
static int g_mode_change_cnt;
static int g_hotplug_mode_ticks;
static int g_dp_audio_on;
static int g_privacy_mic;
static u32 g_color_max_bpp = 32;
static pthread_mutex_t g_dcp_io_lock = PTHREAD_MUTEX_INITIALIZER;

#define DP_AUDIO_CMD_OPEN   0x1001
#define DP_AUDIO_CMD_WRITE  0x1002
#define DP_AUDIO_CMD_STATUS 0x1003
#define DP_AUDIO_CMD_STOP   0x1004
#define DP_AUDIO_CMD_ACIO_FORCE 0x1005
#define DISPLAY_CMD_PANEL_POWER 0x1006
#define DISPLAY_CMD_PRIVACY_MIC 0x1007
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
    if (g_ext_pd_port < 0 || !g_dcp || !g_dcp->phy)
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
        if (g_ext_pd_port >= 0)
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
        if (g_ext_pd_port >= 0)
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
        u64 ndva = map_framebuffer_iova(g_dcp, npa, need);
        if (!ndva) {
            dma_free(va);
            printf("displayd: framebuffer DART mapping failed\n");
            return 0;
        }
        fb_dma_va = va;
        fb_dma_size = need;
        fb_phys = npa;
        fb_size = need;
        g_fb_dva = ndva;
        g_fb_map_pa = npa;
        g_fb_map_size = need;
        printf("displayd: dynamic fb va=%llx pa=%llx size=%llu\n",
                (unsigned long long)va, (unsigned long long)npa,
                (unsigned long long)need);
        return ndva;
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

static u32 displayd_panel_notch(u32 mode_h) {
    if (!g_internal_panel || fb_fw_height == 0 || mode_h <= fb_fw_height)
        return 0;
    u32 notch = mode_h - fb_fw_height;
    return notch <= 160u ? notch : 0;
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
    if ((rhpd > 0 || g_internal_panel) && rt_cnt > 0 && rc_cnt > 0) {
        dcp_timing_mode_t* rtm = NULL;
        ret = dcp_ib_get_timing_modes(g_iboot, &rtm);
        if (ret == rt_cnt) {
            dcp_timing_mode_t rbest;
            choose_timing(rtm, ret, &rbest, 1);
            if (rbest.valid && rbest.width && rbest.height) {
                tbest = rbest;
                timing_cnt = rt_cnt;
            }
        }
        dcp_color_mode_t* rcm = NULL;
        ret = dcp_ib_get_color_modes(g_iboot, &rcm);
        if (ret == rc_cnt) {
            dcp_color_mode_t rcb;
            choose_color(rcm, ret, &rcb, g_color_max_bpp, 1);
            if (rcb.valid && rcb.bpp >= 24 && rcb.bpp <= g_color_max_bpp) {
                cbest = rcb;
                color_cnt = rc_cnt;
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
    g_panel_power_on = 1;
    g_panel_timing_cnt = timing_cnt;
    g_panel_color_cnt = color_cnt;
    g_mode_change_cnt = 0;
    u32 fb_stride = (tbest.width * 4u + 63u) & ~63u;
    u32 notch = displayd_panel_notch(tbest.height);
    u32 visible_h = tbest.height - notch;
    publish_fb_geometry(tbest.width, visible_h, cbest.bpp,
            APPLE_M4_FB_FMT_BGRA);
    {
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
    }
    mdelay(150);
    if (g_dcp)
        (void)dcp_audio_probe(g_dcp);

    void* fb_cpu = fb_dma_va ? (void*)fb_dma_va :
            m4_map_ram_nc(fb_phys, (u32)fb_size);
    if (!fb_cpu) {
        printf("displayd: framebuffer CPU map failed\n");
        return -1;
    }
    if (notch)
        memset(fb_cpu, 0, (size_t)fb_stride * notch);
    memset(&_fb_info, 0, sizeof(_fb_info));
    _fb_info.width = tbest.width;
    _fb_info.height = visible_h;
    _fb_info.vwidth = tbest.width;
    _fb_info.vheight = visible_h;
    _fb_info.pitch = fb_stride;
    _fb_info.depth = 32;
    _fb_info.yoffset = notch;
    _fb_info.pointer = (ewokos_addr_t)(uintptr_t)fb_cpu;
    _fb_info.size = (uint32_t)fb_size;
    _fb_info.size_max = (uint32_t)fb_size;
    _fb_info.dma_id = -1;
    _fb_info.phy_base = fb_phys;
    _fb_info.bus_base = fb_phys;

    printf("displayd: done visible=%ux%u notch=%u\n",
            tbest.width, visible_h, notch);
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
    if (cfg->dptx_phy[0] && cfg->pd_port < 0) {
        ret = dcp_set_hpd(g_dcp, true);
        printf("DPTXPort: set_hpd(1) ret=%d\n", ret);
        if (ret < 0)
            return -1;
    }
    if (!cfg->dptx_phy[0]) {
        /* Internal panel / non-DPTX display engine: power the pipe before
         * querying HPD and modes, matching the bootloader sequence. */
        ret = dcp_ib_set_power(g_iboot, true);
        printf("displayd: panel set_power(1) ret=%d\n", ret);
        if (ret < 0)
            return -1;
        mdelay(100);
    }

    int timing_cnt = 0, color_cnt = 0, hpd = 0;
    int panel_only = cfg->dptx_phy[0] == '\0';
    int pd_hpd_pulsed = cfg->pd_port < 0;
    int pd_wait = cfg->pd_port >= 0 ? 50 : 0;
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
        /* Internal panels have no hot-plug signal; modes are valid even
         * when the firmware reports HPD low. */
        if (panel_only) {
            if (timing_cnt > 0 && color_cnt > 0)
                break;
        } else if (hpd && timing_cnt > 0 && color_cnt > 0) {
            break;
        }
        usleep(100 * 1000);
    }
    printf("displayd: hpd=%d timing=%d color=%d panel=%d\n",
            hpd, timing_cnt, color_cnt, panel_only);
    if ((!panel_only && !hpd) || timing_cnt <= 0 || color_cnt <= 0) {
        printf("displayd: no connected display/modes\n");
        return -1;
    }

    g_internal_panel = panel_only;
    g_ext_pd_port = cfg->pd_port >= 0 ? cfg->pd_port : -1;
    g_ext_hpd_state = 1;
    if (cfg->pd_port < 0)
        g_primary_hpd_state = 1;
    return displayd_program_mode(timing_cnt, color_cnt);
}

static void displayd_cleanup_failed(void) {
    g_fb_dva = 0;
    g_fb_map_pa = 0;
    g_fb_map_size = 0;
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
    int fd = open("/tmp/displayd.path", O_WRONLY | O_CREAT | O_TRUNC, 0644);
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

static int board_is_j604(void) {
    return adt_is_compatible(adt, 0, "J604AP") ||
           adt_is_compatible(adt, 0, "J604") ||
           adt_is_compatible(adt, 0, "apple,j604");
}

#define AOP_PINCTRL_PHYS 0x390824000ULL
#define J604_HDMI_HPD_PIN 41

static int displayd_j604_hdmi_hpd(void) {
    static volatile u32* pin;
    static int pin_configured;
    if (!pin) {
        volatile u8* base = (volatile u8*)m4_map_mmio(AOP_PINCTRL_PHYS, 0x4000);
        if (!base)
            return -1;
        pin = (volatile u32*)(base + J604_HDMI_HPD_PIN * 4u);
    }
    if (!pin_configured) {
        u32 v = *pin;
        if (!(v & (1u << 21))) {
            v &= ~((7u << 1) | (3u << 5));
            v |= (7u << 1) | (1u << 9);
            *pin = v;
            __asm__ volatile("dsb sy" ::: "memory");
            usleep(1000);
        }
        pin_configured = 1;
    }
    return (*pin & 1u) ? 1 : 0;
}

static const display_config_t cfg_j604_panel = {
    .dcp = "/arm-io/dcp",
    .dcp_dart = "/arm-io/dart-dcp",
    .disp_dart = "/arm-io/dart-disp0",
    .dptx_phy = "",
    .dp2hdmi_gpio = "",
    .pmgr_dev = "DISP0_CPU0",
    .dcp_alias = "dcp",
    .dcp_index = 0,
    .num_dptxports = 0,
    .die = 0,
    .dpxbar_base = 0,
    .dpxbar_state = -1,
    .pd_port = -1,
};

struct j604_usbc_port {
    int pd;
    int atc;
    const char* phy;
    const char* label;
    u64 dpxbar;
};

static const struct j604_usbc_port j604_usbc_ports[] = {
    { 0, 0, "/arm-io/atc-phy0", "USB-C Left Front/ATC0", 0x40304c000ULL },
    { 1, 1, "/arm-io/atc-phy1", "USB-C Left Rear/ATC1",  0x40b04c000ULL },
    { 2, 3, "/arm-io/atc-phy3", "USB-C Right/ATC3",     0x41b04c000ULL },
};

static int displayd_try_j604_ext_pipe(const struct j604_usbc_port* port, int pipe) {
    display_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    if (pipe == 0) {
        strcpy((char*)cfg.dcp, "/arm-io/dcpext0");
        strcpy((char*)cfg.dcp_dart, "/arm-io/dart-dcpext0");
        strcpy((char*)cfg.disp_dart, "/arm-io/dart-dispext0");
        strcpy((char*)cfg.pmgr_dev, "DISPEXT0_CPU0");
        strcpy((char*)cfg.dcp_alias, "dcpext0");
        cfg.dcp_index = 1;
        cfg.dpxbar_state = 2;
    } else {
        strcpy((char*)cfg.dcp, "/arm-io/dcpext1");
        strcpy((char*)cfg.dcp_dart, "/arm-io/dart-dcpext1");
        strcpy((char*)cfg.disp_dart, "/arm-io/dart-dispext1");
        strcpy((char*)cfg.pmgr_dev, "DISPEXT1_CPU0");
        strcpy((char*)cfg.dcp_alias, "dcpext1");
        cfg.dcp_index = 2;
        cfg.dpxbar_state = 4;
    }
    strcpy((char*)cfg.dptx_phy, port->phy);
    cfg.num_dptxports = 2;
    cfg.die = 0;
    cfg.dpxbar_base = port->dpxbar;
    cfg.pd_port = port->pd;
    char path[64];
    snprintf(path, sizeof(path), "%s->%s", cfg.dcp_alias, port->label);
    return displayd_try_ext(&cfg, path);
}

static int displayd_try_j604_hdmi(void) {
    static const display_config_t cfg = {
        .dcp = "/arm-io/dcpext0",
        .dcp_dart = "/arm-io/dart-dcpext0",
        .disp_dart = "/arm-io/dart-dispext0",
        .dptx_phy = "/arm-io/atc-phy2",
        .dp2hdmi_gpio = "",
        .pmgr_dev = "DISPEXT0_CPU0",
        .dcp_alias = "dcpext0",
        .dcp_index = 1,
        .num_dptxports = 2,
        .die = 0,
        .dpxbar_base = 0x41304c000ULL,
        .dpxbar_state = 2,
        .pd_port = -1,
    };
    return displayd_try_ext(&cfg, "dcpext0/ATC2-HDMI");
}

static int displayd_bringup_j604(void) {
    printf("displayd: start (J604 internal DCP panel + USB-C DP)\n");
    int hdmi_hpd = -1;
    if (displayd_try_bringup(&cfg_j604_panel) == 0) {
        displayd_note_path("dcp/internal-panel");
        return 0;
    }
    displayd_cleanup_failed();

    int have[3] = { 0, 0, 0 };
    int hpd[3] = { 0, 0, 0 };
    int att[3] = { 0, 0, 0 };
    for (int i = 0; i < 3; i++) {
        int flip = 0, pin = 0;
        if (bsp_usbpd_dp_info(i, &flip, &pin, &hpd[i], &att[i]) == 0)
            have[i] = 1;
        printf("displayd: USB-C pd%d att=%d hpd=%d pin=%d flip=%d info=%d\n",
                i, att[i], hpd[i], pin, flip, have[i]);
    }
    /* Try attached Type-C DP ports on both external pipes. */
    for (unsigned i = 0; i < sizeof(j604_usbc_ports) / sizeof(j604_usbc_ports[0]); i++) {
        const struct j604_usbc_port* p = &j604_usbc_ports[i];
        if (!att[p->pd] && !hpd[p->pd])
            continue;
        for (int pipe = 0; pipe < 2; pipe++) {
            if (displayd_try_j604_ext_pipe(p, pipe) == 0)
                return 0;
        }
    }
    hdmi_hpd = displayd_j604_hdmi_hpd();
    printf("displayd: J604 HDMI HPD (AOP GPIO41) = %d\n", hdmi_hpd);
    if (hdmi_hpd != 0 && displayd_try_j604_hdmi() == 0)
        return 0;
    return -1;
}

static int displayd_bringup(void) {
    adt_init_runtime();
    if (board_is_j604())
        return displayd_bringup_j604();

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

static uint32_t fb_mask_component(uint32_t v8, uint32_t mask) {
    if (!mask)
        return 0;
    uint32_t shift = 0;
    while (shift < 32 && ((mask >> shift) & 1u) == 0)
        shift++;
    uint32_t m = mask >> shift;
    int bits = 0;
    while (m) {
        bits++;
        m >>= 1;
    }
    uint64_t maxv = bits >= 32 ? 0xffffffffULL : ((1ULL << bits) - 1ULL);
    uint64_t v = ((uint64_t)v8 * maxv + 127ULL) / 255ULL;
    return (uint32_t)((v << shift) & mask);
}

static const uint8_t _bright_lut[256] = {
    0, 21, 28, 34, 39, 43, 46, 50, 53, 56, 59, 61, 64, 66, 68, 70,
    72, 74, 76, 78, 80, 82, 84, 85, 87, 89, 90, 92, 93, 95, 96, 98,
    99, 101, 102, 103, 105, 106, 107, 109, 110, 111, 112, 114, 115, 116, 117, 118,
    119, 120, 122, 123, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135,
    136, 137, 138, 139, 140, 141, 142, 143, 144, 144, 145, 146, 147, 148, 149, 150,
    151, 151, 152, 153, 154, 155, 156, 156, 157, 158, 159, 160, 160, 161, 162, 163,
    164, 164, 165, 166, 167, 167, 168, 169, 170, 170, 171, 172, 173, 173, 174, 175,
    175, 176, 177, 178, 178, 179, 180, 180, 181, 182, 182, 183, 184, 184, 185, 186,
    186, 187, 188, 188, 189, 190, 190, 191, 192, 192, 193, 194, 194, 195, 195, 196,
    197, 197, 198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206,
    206, 207, 207, 208, 209, 209, 210, 210, 211, 212, 212, 213, 213, 214, 214, 215,
    215, 216, 217, 217, 218, 218, 219, 219, 220, 220, 221, 221, 222, 223, 223, 224,
    224, 225, 225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231, 232,
    232, 233, 233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 239, 239, 240,
    240, 241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 246, 246, 247, 247, 248,
    248, 249, 249, 249, 250, 250, 251, 251, 252, 252, 253, 253, 254, 254, 255, 255,
};

static uint32_t fb_mask_r, fb_mask_g, fb_mask_b;
static uint32_t fb_mask_r_shift, fb_mask_g_shift, fb_mask_b_shift;
static uint64_t fb_mask_r_max, fb_mask_g_max, fb_mask_b_max;
static int fb_mask_ready;
static int _fb_pixel_direct; /* 0 slow, 1 identity, 2 alpha-masked identity */
static uint8_t _fb_bright_lut[256];
static int _fb_bright_lut_level = -1;

static void fb_mask_prepare(void) {
    if (fb_mask_ready)
        return;
    fb_mask_ready = 1;
    uint32_t masks[3] = { fb_fw_rmask, fb_fw_gmask, fb_fw_bmask };
    uint32_t* out_mask[3] = { &fb_mask_r, &fb_mask_g, &fb_mask_b };
    uint32_t* out_shift[3] = { &fb_mask_r_shift, &fb_mask_g_shift, &fb_mask_b_shift };
    uint64_t* out_max[3] = { &fb_mask_r_max, &fb_mask_g_max, &fb_mask_b_max };
    for (int i = 0; i < 3; i++) {
        uint32_t mask = masks[i];
        uint32_t shift = 0;
        while (shift < 32 && ((mask >> shift) & 1u) == 0)
            shift++;
        uint32_t m = mask >> shift;
        int bits = 0;
        while (m) {
            bits++;
            m >>= 1;
        }
        *out_mask[i] = mask;
        *out_shift[i] = shift;
        *out_max[i] = bits >= 32 ? 0xffffffffULL : ((1ULL << bits) - 1ULL);
    }
    if (!fb_fw_fallback) {
        _fb_pixel_direct = 1;
    } else if (fb_fw_format == 2 &&
            fb_fw_rmask == 0x00ff0000u && fb_fw_gmask == 0x0000ff00u &&
            fb_fw_bmask == 0x000000ffu) {
        _fb_pixel_direct = 2;
    } else if (fb_fw_format != 0 &&
            !(fb_fw_format == 2 && (fb_fw_rmask | fb_fw_gmask | fb_fw_bmask))) {
        _fb_pixel_direct = 1;
    } else {
        _fb_pixel_direct = 0;
    }
}

static inline uint32_t fb_mask_fast(uint32_t v8, uint32_t mask, uint32_t shift, uint64_t maxv) {
    if (!mask)
        return 0;
    if (maxv == 255)
        return (v8 << shift) & mask;
    uint64_t v = ((uint64_t)v8 * maxv + 127ULL) / 255ULL;
    return (uint32_t)((v << shift) & mask);
}

static uint32_t fb_out_pixel(uint32_t c) {
    if (!fb_fw_fallback)
        return c; /* DCP FMT_BGRA path keeps raw 0xAARRGGBB words */
    uint32_t r = (c >> 16) & 0xffu;
    uint32_t g = (c >> 8) & 0xffu;
    uint32_t b = c & 0xffu;
    if (fb_fw_format == 0) /* PixelRedGreenBlueReserved8BitPerColor */
        return r | (g << 8) | (b << 16) | 0xff000000u;
    if (fb_fw_format == 2 && (fb_fw_rmask | fb_fw_gmask | fb_fw_bmask)) {
        fb_mask_prepare();
        return fb_mask_fast(r, fb_mask_r, fb_mask_r_shift, fb_mask_r_max) |
               fb_mask_fast(g, fb_mask_g, fb_mask_g_shift, fb_mask_g_max) |
               fb_mask_fast(b, fb_mask_b, fb_mask_b_shift, fb_mask_b_max);
    }
    return c; /* PixelBlueGreenRedReserved8BitPerColor or unknown */
}

static uint32_t fb_splash_grad(uint32_t c1, uint32_t c2, int32_t i, int32_t n) {
    int32_t a1 = (c1 >> 24) & 0xff, a2 = (c2 >> 24) & 0xff;
    int32_t r1 = (c1 >> 16) & 0xff, r2 = (c2 >> 16) & 0xff;
    int32_t g1 = (c1 >> 8) & 0xff, g2 = (c2 >> 8) & 0xff;
    int32_t b1 = c1 & 0xff, b2 = c2 & 0xff;
    int32_t a = a1 + (((a2 - a1) * i) / n);
    int32_t r = r1 + (((r2 - r1) * i) / n);
    int32_t g = g1 + (((g2 - g1) * i) / n);
    int32_t b = b1 + (((b2 - b1) * i) / n);
    return (uint32_t)((a << 24) | (r << 16) | (g << 8) | b);
}

static void fb_board_splash(graph_t* g, const char* logo_fname) {
    if (g == NULL || g->buffer == NULL || g->w <= 0 || g->h <= 0)
        return;
    for (int32_t y = 0; y < g->h; y++) {
        uint32_t c = fb_splash_grad(0xff444488u, 0xff000000u, y + 1, g->h);
        uint32_t* row = g->buffer + (int64_t)y * g->w;
        for (int32_t x = 0; x < g->w; x++)
            row[x] = c;
    }
    graph_t* logo = graph_image_new("/usr/system/icons/64bits.png");
    if (logo != NULL) {
        graph_blt_alpha(logo, 0, 0, logo->w, logo->h, g,
                g->w - logo->w - 10, 10, logo->w, logo->h, 0xff);
        graph_free(logo);
    }
    if (logo_fname != NULL && logo_fname[0] != 0) {
        logo = graph_image_new(logo_fname);
        if (logo != NULL) {
            graph_blt_alpha(logo, 0, 0, logo->w, logo->h, g,
                    (g->w - logo->w) / 2, (g->h - logo->h) / 2,
                    logo->w, logo->h, 0xff);
            graph_free(logo);
        }
    }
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

    uint32_t pitch = fbinfo->pitch ? fbinfo->pitch : (uint32_t)fbinfo->width * 4u;
    uint32_t pitch_px = pitch / 4u;
    if (pitch_px == 0)
        return 0;
    uint32_t yoff = fbinfo->yoffset;
    if (fbinfo->size && pitch) {
        uint32_t max_rows = fbinfo->size / pitch;
        if (yoff >= max_rows)
            return 0;
        if ((uint32_t)y1 > max_rows - yoff)
            y1 = (int32_t)(max_rows - yoff);
        if (y0 >= y1)
            return 0;
    }
    volatile uint32_t* dst = (volatile uint32_t*)(uintptr_t)fbinfo->pointer;
    const uint32_t* src = g->buffer;
    int blevel = g_brightness < 0 ? 0 : g_brightness;
    if (blevel > 255)
        blevel = 255;
    fb_mask_prepare();
    uint32_t bscale = _bright_lut[blevel];
    if (blevel < 255 && _fb_bright_lut_level != blevel) {
        for (int i = 0; i < 256; i++)
            _fb_bright_lut[i] = (uint8_t)(((unsigned)i * bscale + 127u) / 255u);
        _fb_bright_lut_level = blevel;
    }
    int pr_cx = (int)fbinfo->width - 22;
    int pr_cy = 14;
    for (int32_t y = y0; y < y1; y++) {
        const uint32_t* s = src + (uint32_t)y * g->w;
        volatile uint32_t* d = dst + (uint32_t)(yoff + y) * pitch_px;
        if (blevel == 255 && !g_privacy_mic) {
            if (_fb_pixel_direct == 1) {
                for (int32_t x = x0; x < x1; x++)
                    d[x] = s[x];
            } else if (_fb_pixel_direct == 2) {
                for (int32_t x = x0; x < x1; x++)
                    d[x] = s[x] & 0x00ffffffu;
            } else {
                for (int32_t x = x0; x < x1; x++)
                    d[x] = fb_out_pixel(s[x]);
            }
            continue;
        }
        for (int32_t x = x0; x < x1; x++) {
            uint32_t c = s[x];
            if (blevel < 255) {
                uint32_t a = c & 0xff000000u;
                uint32_t r = _fb_bright_lut[(c >> 16) & 0xffu];
                uint32_t gg = _fb_bright_lut[(c >> 8) & 0xffu];
                uint32_t b = _fb_bright_lut[c & 0xffu];
                c = a | (r << 16) | (gg << 8) | b;
            }
            if (g_privacy_mic) {
                int dx = x - pr_cx;
                int dy = (int)y - pr_cy;
                if (dx * dx + dy * dy <= 49)
                    c = 0xff20e070u;
            }
            d[x] = fb_out_pixel(c);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return (uint32_t)(x1 - x0) * (uint32_t)(y1 - y0) * 4u;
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

static void displayd_brightness_save(void) {
    int fd = open("/tmp/displayd.brightness", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return;
    char b[16];
    int n = snprintf(b, sizeof(b), "%d\n", g_brightness);
    if (n > 0)
        (void)write(fd, b, (size_t)n);
    close(fd);
}

static void displayd_brightness_load(void) {
    int fd = open("/tmp/displayd.brightness", O_RDONLY);
    if (fd < 0)
        return;
    char b[16];
    memset(b, 0, sizeof(b));
    int n = (int)read(fd, b, sizeof(b) - 1);
    close(fd);
    if (n <= 0)
        return;
    int v = atoi(b);
    if (v < 8)
        v = 8;
    if (v > 255)
        v = 255;
    g_brightness = v;
    fbdisplayd_set_g2d_scanout(g_brightness >= 255 && !g_privacy_mic);
}

static int displayd_wake_locked(void) {
    int tc = g_panel_timing_cnt;
    int cc = g_panel_color_cnt;
    int qtc = 0, qcc = 0;
    int hpd = dcp_ib_get_hpd(g_iboot, &qtc, &qcc);
    if (hpd >= 0 && qtc > 0 && qcc > 0) {
        tc = qtc;
        cc = qcc;
    } else if (g_internal_panel) {
        if (dcp_ib_set_power(g_iboot, true) >= 0) {
            mdelay(100);
            if (dcp_ib_get_hpd(g_iboot, &qtc, &qcc) >= 0 &&
                    qtc > 0 && qcc > 0) {
                tc = qtc;
                cc = qcc;
            }
        }
    }
    if (tc <= 0 || cc <= 0)
        return -1;
    return displayd_program_mode(tc, cc);
}

static char* displayd_dev_cmd(int from_pid, int argc, char** argv) {
    (void)from_pid;
    if (argc <= 0 || !argv || !argv[0])
        return NULL;
    if (!strcmp(argv[0], "sleep") || !strcmp(argv[0], "wake")) {
        int on = !strcmp(argv[0], "wake");
        int rc = 0;
        if (g_iboot) {
            pthread_mutex_lock(&g_dcp_io_lock);
            if (!on) {
                if (g_internal_panel) {
                    /* The retained J604 iBoot DCP crashes on IBOOT_SET_POWER(0)
                     * while the panel is active; keep the session alive and let
                     * xserverd's black frame + sleep fan-out blank the panel. */
                    g_display_sleeping = 1;
                } else if (g_panel_power_on) {
                    rc = dcp_ib_set_power(g_iboot, false);
                    if (rc >= 0) {
                        g_panel_power_on = 0;
                        g_display_sleeping = 1;
                    }
                } else {
                    g_display_sleeping = 1;
                }
            } else if (!g_panel_power_on) {
                rc = displayd_wake_locked();
                g_display_sleeping = 0;
                if (rc >= 0 && !g_dp_audio_on)
                    dcp_audio_reset_cookie();
                else if (rc < 0) {
                    g_primary_hpd_state = 0;
                    g_ext_hpd_state = 0;
                }
            } else {
                g_display_sleeping = 0;
            }
            pthread_mutex_unlock(&g_dcp_io_lock);
            printf("displayd: %s rc=%d\n", argv[0], rc);
        } else {
            g_display_sleeping = on ? 0 : 1;
        }
        char* ret = (char*)malloc(24);
        if (ret)
            snprintf(ret, 24, "%s\n", rc < 0 ? "error" :
                    (on ? "awake" : "sleeping"));
        return ret;
    }
    if (!strcmp(argv[0], "status")) {
        char* ret = (char*)malloc(192);
        if (ret) {
            snprintf(ret, 192,
                    "displayd: internal=%d panel_power=%d sleeping=%d brightness=%d "
                    "mode=%ux%u valid=%d dp_audio=%d privacy=%d\n",
                    g_internal_panel, g_panel_power_on, g_display_sleeping,
                    g_brightness, g_cur_w, g_cur_h, g_cur_valid, g_dp_audio_on,
                    g_privacy_mic);
        }
        return ret;
    }
    if (!strcmp(argv[0], "brightness")) {
        if (argc > 1 && argv[1] != NULL) {
            int v = g_brightness;
            if (!strcmp(argv[1], "up") || !strcmp(argv[1], "down")) {
                int step = (argc > 2 && argv[2] != NULL) ? atoi(argv[2]) : 16;
                if (step <= 0)
                    step = 16;
                v += (!strcmp(argv[1], "up")) ? step : -step;
            } else {
                v = atoi(argv[1]);
            }
            if (v < 8)
                v = 8;
            if (v > 255)
                v = 255;
            g_brightness = v;
            fbdisplayd_set_g2d_scanout(g_brightness >= 255 && !g_privacy_mic);
            displayd_brightness_save();
            fbdisplayd_refresh();
            printf("displayd: brightness=%d (software fallback)\n", g_brightness);
        }
        char* ret = (char*)malloc(32);
        if (ret)
            snprintf(ret, 32, "brightness=%d\n", g_brightness);
        return ret;
    }
    return NULL;
}

static int displayd_ext_reconnect(void) {
    if (!g_dcp || !g_iboot || g_display_sleeping)
        return -1;
    int timing_cnt = 0, color_cnt = 0, hpd = 0;
    pthread_mutex_lock(&g_dcp_io_lock);
    if (!g_dp_audio_on)
        dcp_audio_reset_cookie();
    (void)dcp_set_hpd(g_dcp, true);
    pthread_mutex_unlock(&g_dcp_io_lock);
    for (int i = 0; i < 50; i++) {
        pthread_mutex_lock(&g_dcp_io_lock);
        int wr = dcp_work(g_dcp);
        if (wr >= 0)
            hpd = dcp_ib_get_hpd(g_iboot, &timing_cnt, &color_cnt);
        pthread_mutex_unlock(&g_dcp_io_lock);
        if (wr < 0 || hpd < 0)
            return -1;
        if (hpd && timing_cnt > 0 && color_cnt > 0)
            break;
        usleep(100 * 1000);
    }
    if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
        printf("displayd: DP reconnect wait failed hpd=%d timing=%d color=%d\n",
                hpd, timing_cnt, color_cnt);
        return -1;
    }
    printf("displayd: DP reconnect programming mode\n");
    pthread_mutex_lock(&g_dcp_io_lock);
    int rc = displayd_program_mode(timing_cnt, color_cnt);
    pthread_mutex_unlock(&g_dcp_io_lock);
    return rc < 0 ? -1 : 0;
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
    case DISPLAY_CMD_PRIVACY_MIC: {
        if (!in)
            return -1;
        g_privacy_mic = proto_read_int(in) ? 1 : 0;
        fbdisplayd_set_g2d_scanout(g_brightness >= 255 && !g_privacy_mic);
        fbdisplayd_refresh();
        if (out)
            PF->addi(out, g_privacy_mic);
        return 0;
    }
    case DP_AUDIO_CMD_ACIO_FORCE: {
        if (!in)
            return -1;
        int port = proto_read_int(in);
        int usb4 = proto_read_int(in);
        if (port < 0 || port >= BSP_USBPD_PORTS)
            return -1;
        int atc_idx = port == 0 ? 0 : (port == 1 ? 1 : 3);
        pthread_mutex_lock(&g_dcp_io_lock);
        int arc = atc_usb4_init_idx(atc_idx, usb4);
        pthread_mutex_unlock(&g_dcp_io_lock);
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
    case DISPLAY_CMD_PANEL_POWER: {
        if (!in || !g_iboot)
            return -1;
        int on = proto_read_int(in) ? 1 : 0;
        int r = 0;
        pthread_mutex_lock(&g_dcp_io_lock);
        if (!on) {
            if (g_internal_panel) {
                g_display_sleeping = 1;
            } else if (g_panel_power_on) {
                r = dcp_ib_set_power(g_iboot, false);
                if (r >= 0) {
                    g_panel_power_on = 0;
                    g_display_sleeping = 1;
                }
                printf("displayd: panel power off rc=%d\n", r);
            } else {
                g_display_sleeping = 1;
            }
        } else if (!g_panel_power_on) {
            r = displayd_wake_locked();
            g_display_sleeping = 0;
            if (r >= 0 && !g_dp_audio_on)
                dcp_audio_reset_cookie();
            else if (r < 0) {
                g_primary_hpd_state = 0;
                g_ext_hpd_state = 0;
            }
            printf("displayd: panel power on rc=%d\n", r);
        } else {
            g_display_sleeping = 0;
        }
        pthread_mutex_unlock(&g_dcp_io_lock);
        if (out)
            PF->addi(out, r < 0 ? -1 : 0);
        return 0;
    }
    default:
        return -1;
    }
}

static int displayd_get_hpd_quiet(int* timing_cnt, int* color_cnt) {
    pthread_mutex_lock(&g_dcp_io_lock);
    dcp_ib_set_quiet(1);
    int hpd = dcp_ib_get_hpd(g_iboot, timing_cnt, color_cnt);
    dcp_ib_set_quiet(0);
    pthread_mutex_unlock(&g_dcp_io_lock);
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
    if (!g_dcp || !g_iboot || g_internal_panel || g_display_sleeping)
        return;
    int timing_cnt = 0, color_cnt = 0;
    int hdmi_route = board_is_j604() && g_ext_pd_port < 0;
    int hpd;
    if (hdmi_route) {
        static int low_polls;
        int gh = displayd_j604_hdmi_hpd();
        if (gh < 0)
            return;
        if (gh) {
            low_polls = 0;
            hpd = 1;
        } else {
            /* Converter service requests pulse HPD low briefly; require two
             * consecutive poll lows before treating it as an unplug. */
            if (++low_polls < 2)
                return;
            hpd = 0;
        }
        if (hpd) {
            int ihpd = displayd_get_hpd_quiet(&timing_cnt, &color_cnt);
            if (ihpd < 0)
                return;
        }
    } else {
        hpd = displayd_get_hpd_quiet(&timing_cnt, &color_cnt);
        if (hpd < 0)
            return;
    }

    if (g_ext_pd_port < 0) {
        if (!hpd || (!hdmi_route && (timing_cnt <= 0 || color_cnt <= 0))) {
            if (g_primary_hpd_state != 0) {
                printf("displayd: primary HPD 1 -> 0\n");
                if (hdmi_route) {
                    pthread_mutex_lock(&g_dcp_io_lock);
                    (void)dcp_set_hpd(g_dcp, false);
                    pthread_mutex_unlock(&g_dcp_io_lock);
                }
                g_primary_hpd_state = 0;
                g_mode_change_cnt = 0;
            }
            return;
        }
        if (g_primary_hpd_state == 0) {
            printf("displayd: primary HPD 0 -> 1\n");
            if (hdmi_route) {
                pthread_mutex_lock(&g_dcp_io_lock);
                (void)dcp_set_hpd(g_dcp, true);
                pthread_mutex_unlock(&g_dcp_io_lock);
            }
            for (int i = 0; i < 20; i++) {
                pthread_mutex_lock(&g_dcp_io_lock);
                (void)dcp_work(g_dcp);
                pthread_mutex_unlock(&g_dcp_io_lock);
                hpd = displayd_get_hpd_quiet(&timing_cnt, &color_cnt);
                if (hpd > 0 && timing_cnt > 0 && color_cnt > 0)
                    break;
                usleep(100000);
            }
            int reconnected = 0;
            if (hpd > 0 && timing_cnt > 0 && color_cnt > 0) {
                printf("displayd: primary reconnect programming mode\n");
                pthread_mutex_lock(&g_dcp_io_lock);
                reconnected = displayd_program_mode(timing_cnt, color_cnt) >= 0;
                pthread_mutex_unlock(&g_dcp_io_lock);
            }
            g_primary_hpd_state = reconnected ? 1 : 0;
            return;
        }
    } else if (!hpd || timing_cnt <= 0 || color_cnt <= 0) {
        return;
    }
    if (timing_cnt <= 0 || color_cnt <= 0)
        return;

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
    if (!g_dp_audio_on)
        dcp_audio_reset_cookie();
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
            if (g_ext_pd_port >= 0 && g_iboot) {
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
                        if (!hpd && !g_display_sleeping) {
                            pthread_mutex_lock(&g_dcp_io_lock);
                            (void)dcp_set_hpd(g_dcp, false);
                            pthread_mutex_unlock(&g_dcp_io_lock);
                        } else if (hpd && !g_display_sleeping) {
                            if (displayd_ext_reconnect() != 0)
                                g_ext_hpd_state = 0;
                        }
                    }
                }
            }
            for (int p = 0; p < BSP_USBPD_PORTS; p++) {
                if (p == g_ext_pd_port)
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
                    pthread_mutex_lock(&g_dcp_io_lock);
                    int phy_rc = atc_usb4_init_idx(atc_idx, is_usb4);
                    pthread_mutex_unlock(&g_dcp_io_lock);
                    if (phy_rc == 0) {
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
        /* No monitor (or DCP bring-up failure): keep /dev/disp0 alive on
         * the firmware framebuffer instead of failing the whole init.rd
         * chain and tripping the WD1 boot guard. */
        printf("displayd: bringup failed %d, using firmware fb %ux%u\n",
                r, fb_fw_width, fb_fw_height);
        if (fb_fw_width == 0 || fb_fw_height == 0)
            return -1;
        void* fb_cpu = m4_map_ram_nc(fb_phys, (u32)fb_size);
        if (!fb_cpu) {
            printf("displayd: firmware fb map failed\n");
            return -1;
        }
        memset(&_fb_info, 0, sizeof(_fb_info));
        _fb_info.width = fb_fw_width;
        _fb_info.height = fb_fw_height;
        _fb_info.vwidth = fb_fw_width;
        _fb_info.vheight = fb_fw_height;
        _fb_info.pitch = fb_fw_pitch ? fb_fw_pitch : fb_fw_width * 4u;
        _fb_info.depth = 32;
        _fb_info.pointer = (ewokos_addr_t)(uintptr_t)fb_cpu;
        _fb_info.size = (uint32_t)fb_size;
        _fb_info.size_max = (uint32_t)fb_size;
        _fb_info.dma_id = -1;
        /* Keep phy_base zero: the raw g2d scan-out push bypasses the
         * UEFI GOP pixel-format conversion below. */
        _fb_info.phy_base = 0;
        _fb_info.bus_base = 0;
        fb_fw_fallback = 1;
        displayd_note_path("firmware-fallback");
        int okfd = open("/tmp/display_ok", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (okfd >= 0) {
            (void)write(okfd, "fallback\n", 9);
            close(okfd);
        }
        return 0;
    }
    int fd = open("/tmp/display_ok", O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
        (void)write(fd, "1\n", 2);
        close(fd);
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
    fb_fw_width = pd->fb.width;
    fb_fw_height = pd->fb.height;
    fb_fw_pitch = pd->fb.pitch;
    fb_fw_format = pd->fb.format;
    fb_fw_rmask = pd->fb.red_mask;
    fb_fw_gmask = pd->fb.green_mask;
    fb_fw_bmask = pd->fb.blue_mask;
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
    fbd.splash = fb_board_splash;
    displayd_brightness_load();
    fbdisplayd_set_flush_rect(fb_flush_rect);
    fbdisplayd_set_dev_cntl(dp_audio_dev_cntl);
    fbdisplayd_set_dev_cmd(displayd_dev_cmd);
    int r = fbdisplayd_run(&fbd, "/dev/disp0", 1280, 720, "", 0);
    if (r < 0)
        printf("displayd: fbdisplayd_run failed %d\n", r);
    return r;
}
