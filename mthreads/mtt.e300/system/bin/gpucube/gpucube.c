#include <stdio.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/time.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <x/x.h>
#include <x/xwin.h>
#include <graph/graph.h>
#include <bsp/bsp_gpu.h>

#define GPU_CUBE_W 640
#define GPU_CUBE_H 480
#define GPU_CUBE_SUB_VA    0x4100606000ULL
#define GPU_CUBE_SUB_SIZE  0x1550u
#define GPU_CUBE_OUT_VA    0x107445000ULL
#define GPU_CUBE_ARG_VA    0x42e0c3c000ULL
#define GPU_CUBE_ARG_OFF   0x50u
#define GPU_CUBE_ARG2_VA   0xb000800000ULL
#define GPU_CUBE_ARG2_OFF  0x159050u

static uint32_t* _px;
static float* _ang1;
static float* _ang2;
static int _gpu_ok;
static float _angle;
static uint32_t _last_ms;
static uint64_t _t_prev;
static uint32_t _present_ok, _present_skip;
static uint32_t _hud_render_fps, _hud_present_fps;

static const uint8_t kGlyph[][7] = {
    /*0*/ {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},
    /*1*/ {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
    /*2*/ {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},
    /*3*/ {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E},
    /*4*/ {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},
    /*5*/ {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E},
    /*6*/ {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E},
    /*7*/ {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
    /*8*/ {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},
    /*9*/ {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C},
    /*A*/ {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},
    /*B*/ {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
    /*C*/ {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E},
    /*D*/ {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E},
    /*E*/ {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},
    /*F*/ {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
    /*G*/ {0x0E,0x11,0x10,0x17,0x11,0x11,0x0E},
    /*H*/ {0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
    /*I*/ {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},
    /*J*/ {0x07,0x02,0x02,0x02,0x02,0x12,0x0C},
    /*K*/ {0x11,0x12,0x14,0x18,0x14,0x12,0x11},
    /*L*/ {0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
    /*M*/ {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},
    /*N*/ {0x11,0x19,0x15,0x13,0x11,0x11,0x11},
    /*O*/ {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
    /*P*/ {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
    /*Q*/ {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},
    /*R*/ {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
    /*S*/ {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},
    /*T*/ {0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
    /*U*/ {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},
    /*V*/ {0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
    /*W*/ {0x11,0x11,0x11,0x15,0x15,0x1B,0x11},
    /*X*/ {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
    /*Y*/ {0x11,0x11,0x0A,0x04,0x04,0x04,0x04},
    /*Z*/ {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
};

static void hud_fill(uint32_t* px, int w, int h, int x, int y, int rw, int rh,
                     uint32_t color) {
    if (x < 0) { rw += x; x = 0; }
    if (y < 0) { rh += y; y = 0; }
    if (x + rw > w) rw = w - x;
    if (y + rh > h) rh = h - y;
    for (int yy = 0; yy < rh; ++yy) {
        uint32_t* row = px + (y + yy) * w + x;
        for (int xx = 0; xx < rw; ++xx) row[xx] = color;
    }
}

static void hud_glyph(uint32_t* px, int w, int h, int x, int y, uint32_t c,
                      int scale, uint32_t color) {
    if (c == ' ') return;
    int idx;
    if (c >= '0' && c <= '9') idx = (int)(c - '0');
    else if (c >= 'A' && c <= 'Z') idx = 10 + (int)(c - 'A');
    else return;
    const uint8_t* rows = kGlyph[idx];
    for (int r = 0; r < 7; ++r) {
        for (int col = 0; col < 5; ++col) {
            if (rows[r] & (1u << (4 - col)))
                hud_fill(px, w, h, x + col * scale, y + r * scale, scale, scale, color);
        }
    }
}

static void hud_text(uint32_t* px, int w, int h, int x, int y, const char* str,
                     int scale, uint32_t color) {
    for (; *str != 0; ++str) {
        hud_glyph(px, w, h, x, y, (uint32_t)(uint8_t)*str, scale, color);
        x += 6 * scale;
    }
}

static void hud_draw(void) {
    if (_px == NULL)
        return;
    char l1[24], l2[24];
    snprintf(l1, sizeof(l1), "RENDER %u FPS", _hud_render_fps);
    snprintf(l2, sizeof(l2), "SHOW %u FPS", _hud_present_fps);
    const int scale = 3;
    const int pad = 6;
    const int line_h = 7 * scale;
    const int gap = 6;
    const int box_w = 17 * 6 * scale + pad * 2;
    const int box_h = line_h * 2 + gap + pad * 2;
    hud_fill(_px, GPU_CUBE_W, GPU_CUBE_H, 8, 8, box_w, box_h, 0xff101010u);
    hud_text(_px, GPU_CUBE_W, GPU_CUBE_H, 8 + pad, 8 + pad, l1, scale, 0xffffffffu);
    hud_text(_px, GPU_CUBE_W, GPU_CUBE_H, 8 + pad,
             8 + pad + line_h + gap, l2, scale, 0xffffffffu);
}

static void on_repaint(xwin_t* xwin, graph_t* g) {
    (void)xwin;
    if (g == NULL || g->buffer == NULL)
        return;
    if (_px != NULL) {
        if (xwin->xinfo != NULL && xwin->xinfo->fps_async &&
                xwin->xinfo->update_requested != 0) {
            _present_skip++;
            return;
        }
        hud_draw();
        graph_t src;
        graph_init(&src, _px, GPU_CUBE_W, GPU_CUBE_H);
        /* Hand the GPU frame straight to the fps_async present buffer: one
           client-side copy instead of ws_g -> ws_g2 after a ws_g blit. */
        if (xwin_present_direct(xwin, &src)) {
            _present_ok++;
            return;
        }
        if (xwin->xinfo != NULL && xwin->xinfo->fps_async) {
            _present_skip++;
            return;
        }
        graph_blt(&src, 0, 0, GPU_CUBE_W, GPU_CUBE_H,
                g, 0, 0, g->w, g->h);
    } else {
        graph_fill_rect(g, 0, 0, g->w, g->h, 0xff000000);
    }
}

static void on_event(xwin_t* xwin, xevent_t* ev) {
    if (ev->type == XEVT_IM && ev->value.im.value == 27)
        xwin_close(xwin);
}

static uint64_t now_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000000ull + (uint64_t)tv.tv_usec;
}

static void on_loop(void* p) {
    xwin_t* xwin = (xwin_t*)p;
    if (_gpu_ok) {
        uint32_t now = kernel_tic_ms(0);
        if (_last_ms == 0)
            _last_ms = now;
        uint32_t dt = now - _last_ms;
        _last_ms = now;
        if (dt > 200)
            dt = 200;
        _angle += (float)dt * 0.0016f;
        if (_angle > 6.2831853f)
            _angle -= 6.2831853f;
        *_ang1 = _angle;
        if (_ang2 != NULL)
            *_ang2 = _angle;
        int rc = bsp_gpu_bundle_submit(GPU_CUBE_SUB_VA, GPU_CUBE_SUB_SIZE, 3, 1000);
        if (rc != 0) {
            klog("gpucube: submit failed rc=%d\n", rc);
            _gpu_ok = 0;
        }
        xwin_repaint(xwin);
        static uint64_t tm_prev;
        static uint32_t tm_frames;
        uint64_t tn = now_us();
        tm_frames++;
        if (tm_prev == 0)
            tm_prev = tn;
        if (tn - tm_prev >= 1000000ull) {
            double sec = (double)(tn - tm_prev) / 1000000.0;
            _hud_render_fps = (uint32_t)((double)tm_frames / sec + 0.5);
            _hud_present_fps = (uint32_t)((double)_present_ok / sec + 0.5);
            tm_prev = tn;
            tm_frames = 0;
            _present_ok = _present_skip = 0;
        }
    } else {
        xwin_repaint(xwin);
        usleep(16000);
    }
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    int r = bsp_gpu_init("/etc/firmware/mthreads/mtfw-gen2_1.bin");
    if (r != 0) {
        klog("gpucube: bsp_gpu_init failed %d\n", r);
        return -1;
    }
    r = bsp_gpu_bundle_load("/etc/firmware/mthreads/cube", 0);
    if (r != 0) {
        klog("gpucube: bundle load failed %d\n", r);
        return -1;
    }
    _px = (uint32_t*)bsp_gpu_bundle_bo(GPU_CUBE_OUT_VA);
    _ang1 = (float*)bsp_gpu_bundle_bo(GPU_CUBE_ARG_VA + GPU_CUBE_ARG_OFF);
    _ang2 = (float*)bsp_gpu_bundle_bo(GPU_CUBE_ARG2_VA + GPU_CUBE_ARG2_OFF);
    if (_px == NULL || _ang1 == NULL) {
        klog("gpucube: bundle buffers missing\n");
        return -1;
    }
    *_ang1 = 0.0f;
    if (_ang2 != NULL)
        *_ang2 = 0.0f;
    r = bsp_gpu_bundle_submit(GPU_CUBE_SUB_VA, GPU_CUBE_SUB_SIZE, 3, 1000);
    if (r != 0) {
        klog("gpucube: initial submit failed %d\n", r);
        return -1;
    }
    _gpu_ok = 1;
    _last_ms = kernel_tic_ms(0);
    klog("gpucube: gpu ready\n");

    x_t x;
    x_init(&x, NULL);
    x.on_loop = on_loop;
    xwin_t* xwin = xwin_open(&x, -1, 96, 72, GPU_CUBE_W, GPU_CUBE_H,
            "GPU Cube", XWIN_STYLE_NORMAL);
    if (xwin == NULL)
        return -1;
    xwin->on_repaint = on_repaint;
    xwin->on_event = on_event;
    xwin_set_visible(xwin, true);
    x_run(&x, xwin);
    xwin_destroy(xwin);
    return 0;
}
