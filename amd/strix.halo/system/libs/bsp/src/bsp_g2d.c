#include <string.h>
#include <bsp/bsp_g2d.h>
#include <bsp/bsp_amdgpu_gpu.h>
#include <g2dclient/g2dclient.h>
#include "g2d_gfx1151_kernels.h"

/* GPU-only gfx1151 G2D backend.  Every pixel operation runs as a small
 * compute kernel on the same gfx1151 compute queue as the 3D path; there is
 * deliberately no CPU fallback in this back end.  Unsupported operations
 * (or invalid/non-GPU-visible inputs) fail with G2D_ERR_* so g2dd returns
 * the failure verbatim to its client. */

typedef struct __attribute__((packed)) {
    uint64_t dst;
    uint32_t stride, x, y, w, h, color;
} karg_fill_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t sx, sy, dx, dy, dw, dh;
    uint32_t sxl, sxh, syl, syh;
} karg_blit_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t sx, sy, dx, dy, dw, dh;
    uint32_t sxl, sxh, syl, syh;
    uint32_t alpha;
} karg_blit_alpha_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t sw, sh, dw, dh, mode;
} karg_rotq_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t sw, sh, dw, dh, bw, bh;
    int32_t c, s;
} karg_rota_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t pu, qv, sw, sh, dw, dh;
} karg_scale_t;

typedef struct __attribute__((packed)) {
    uint64_t src, dst;
    uint32_t sstride, dstride;
    uint32_t sx0, sy0, dx0, dy0;
    uint32_t w, h, radius, dir;
    uint32_t wk[9];
} karg_gauss_t;

static const uint16_t _gauss_wk[5][9] = {
    { 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    { 6980, 51576, 6980, 0, 0, 0, 0, 0, 0 },
    { 3571, 16004, 26386, 16004, 3571, 0, 0, 0, 0 },
    { 2401, 7293, 14205, 17738, 14205, 7293, 2401, 0, 0 },
    { 1811, 4344, 8115, 11808, 13380, 11808, 8115, 4344, 1811 }
};

static const int16_t _sin_tab[91] = {
    0, 286, 572, 857, 1143, 1428, 1713, 1997,
    2280, 2563, 2845, 3126, 3406, 3686, 3964, 4240,
    4516, 4790, 5063, 5334, 5604, 5872, 6138, 6402,
    6664, 6924, 7182, 7438, 7692, 7943, 8192, 8438,
    8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311,
    10531, 10749, 10963, 11174, 11381, 11585, 11786, 11982,
    12176, 12365, 12551, 12733, 12911, 13085, 13255, 13421,
    13583, 13741, 13894, 14044, 14189, 14330, 14466, 14598,
    14726, 14849, 14968, 15082, 15191, 15296, 15396, 15491,
    15582, 15668, 15749, 15826, 15897, 15964, 16026, 16083,
    16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362,
    16374, 16382, 16384
};

static int32_t norm_degree(int32_t d) {
    d %= 360;
    if(d < 0) d += 360;
    return d;
}
static int32_t sin_fp(int32_t d) {
    d = norm_degree(d);
    if(d <= 90) return _sin_tab[d];
    if(d <= 180) return _sin_tab[180 - d];
    if(d <= 270) return -_sin_tab[d - 180];
    return -_sin_tab[360 - d];
}
static int32_t cos_fp(int32_t d) {
    return sin_fp(d + 90);
}

static int32_t gpu_map(uint64_t phy, uint64_t bytes, uint64_t* gva) {
    if(phy == 0 || bytes == 0 || bytes > 0xffffffffULL)
        return G2D_ERR_FAILED;
    uint64_t g = bsp_amdgpu_gpu_map_phys(phy, (uint32_t)bytes);
    if(g == 0)
        return G2D_ERR_FAILED;
    *gva = g;
    return G2D_OK;
}

static int32_t gpu_launch(const uint32_t* code, uint32_t words,
        uint32_t r1, uint32_t r2, uint32_t r3,
        uint32_t w, uint32_t h,
        const void* karg, uint32_t kbytes) {
    if(w == 0 || h == 0)
        return G2D_ERR_FAILED;
    uint32_t gx = (w + 63u) / 64u;
    int32_t rc = bsp_amdgpu_gpu_launch(code, words, r1, r2, r3,
            gx, h, 1u, karg, kbytes);
    if(rc == 0)
        return G2D_OK;
    if(rc == -3)
        return G2D_ERR_TIMEOUT;
    return G2D_ERR_FAILED;
}

static int32_t gpu_launch_vec4(const uint32_t* code, uint32_t words,
        uint32_t r1, uint32_t r2, uint32_t r3,
        uint32_t w, uint32_t h,
        const void* karg, uint32_t kbytes) {
    if(w == 0 || h == 0)
        return G2D_ERR_FAILED;
    uint32_t gx = (w + 255u) / 256u;
    int32_t rc = bsp_amdgpu_gpu_launch(code, words, r1, r2, r3,
            gx, h, 1u, karg, kbytes);
    if(rc == 0)
        return G2D_OK;
    if(rc == -3)
        return G2D_ERR_TIMEOUT;
    return G2D_ERR_FAILED;
}

static int32_t gpu_launch_grid(const uint32_t* code, uint32_t words,
        uint32_t r1, uint32_t r2, uint32_t r3,
        uint32_t gx, uint32_t gy,
        const void* karg, uint32_t kbytes) {
    if(gx == 0 || gy == 0)
        return G2D_ERR_FAILED;
    int32_t rc = bsp_amdgpu_gpu_launch_lsize(code, words, r1, r2, r3,
            64, 1, 1, gx, gy, 1u, karg, kbytes);
    if(rc == 0)
        return G2D_OK;
    if(rc == -3)
        return G2D_ERR_TIMEOUT;
    return G2D_ERR_FAILED;
}

static void step_q32(uint32_t sw, uint32_t dw, uint32_t* lo, uint32_t* hi) {
    uint64_t st = dw ? (((uint64_t)sw << 32) / dw) : 0;
    *lo = (uint32_t)st;
    *hi = (uint32_t)(st >> 32);
}

int32_t bsp_g2d_init(void) {
    return 0;
}
uint32_t bsp_g2d_clock_hz(void) {
    return 0;
}
uint32_t bsp_g2d_version(void) {
    return 1151;
}
int32_t bsp_g2d_cmd(int argc, char** argv, char* buf, uint32_t len) {
    (void)argc; (void)argv; (void)buf; (void)len;
    return -1;
}

static int32_t fill_gpu(uint64_t phy, int32_t bw, int32_t bh,
        int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color, int alpha) {
    if(bw <= 0 || bh <= 0 || w <= 0 || h <= 0)
        return G2D_ERR_FAILED;
    if(x < 0) { w += x; x = 0; }
    if(y < 0) { h += y; y = 0; }
    if(x + w > bw) w = bw - x;
    if(y + h > bh) h = bh - y;
    if(w <= 0 || h <= 0)
        return G2D_OK;
    if(alpha && ((color >> 24) & 0xffu) == 0)
        return G2D_OK;
    uint64_t gva;
    int32_t rc = gpu_map(phy, (uint64_t)bw * (uint64_t)bh * 4ULL, &gva);
    if(rc != G2D_OK)
        return rc;
    karg_fill_t k;
    k.dst = gva;
    k.stride = (uint32_t)bw;
    k.x = (uint32_t)x; k.y = (uint32_t)y;
    k.w = (uint32_t)w; k.h = (uint32_t)h;
    k.color = color;
    if(alpha) {
        if(((k.stride | k.x | k.w) & 3u) == 0 && k.w >= 4u)
            rc = gpu_launch_vec4(g2d_fill_alpha_vec_code,
                    G2D_FILL_ALPHA_VEC_WORDS,
                    G2D_FILL_ALPHA_VEC_RSRC1, G2D_FILL_ALPHA_VEC_RSRC2,
                    G2D_FILL_ALPHA_VEC_RSRC3,
                    (uint32_t)w, (uint32_t)h, &k, sizeof(k));
        else
            rc = gpu_launch(g2d_fill_alpha_code, G2D_FILL_ALPHA_WORDS,
                    G2D_FILL_ALPHA_RSRC1, G2D_FILL_ALPHA_RSRC2,
                    G2D_FILL_ALPHA_RSRC3,
                    (uint32_t)w, (uint32_t)h, &k, sizeof(k));
    }
    else if(((k.stride | k.x | k.w) & 3u) == 0 && k.w >= 4u)
        rc = gpu_launch_vec4(g2d_fill_rect_vec_code, G2D_FILL_RECT_VEC_WORDS,
                G2D_FILL_RECT_VEC_RSRC1, G2D_FILL_RECT_VEC_RSRC2,
                G2D_FILL_RECT_VEC_RSRC3,
                (uint32_t)w, (uint32_t)h, &k, sizeof(k));
    else
        rc = gpu_launch(g2d_fill_rect_code, G2D_FILL_RECT_WORDS,
                G2D_FILL_RECT_RSRC1, G2D_FILL_RECT_RSRC2, G2D_FILL_RECT_RSRC3,
                (uint32_t)w, (uint32_t)h, &k, sizeof(k));
    bsp_amdgpu_gpu_unmap_phys(gva);
    return rc;
}

int32_t bsp_g2d_fill(uint32_t* argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
        int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
    (void)argb;
    return fill_gpu((uint64_t)argb_phy, argb_w, argb_h, x, y, w, h, color, 0);
}

int32_t bsp_g2d_fill_alpha(uint32_t* argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
        int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
    (void)argb;
    return fill_gpu((uint64_t)argb_phy, argb_w, argb_h, x, y, w, h, color, 1);
}

int32_t bsp_g2d_clean(uint32_t* argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
        int32_t x, int32_t y, int32_t w, int32_t h, uint32_t color) {
    (void)argb;
    return fill_gpu((uint64_t)argb_phy, argb_w, argb_h, x, y, w, h, color, 0);
}

int32_t bsp_g2d_fill_triangle(uint32_t* argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
        int32_t x1, int32_t y1, int32_t x2, int32_t y2, int32_t x3, int32_t y3, uint32_t color) {
    (void)argb; (void)argb_phy; (void)argb_w; (void)argb_h;
    (void)x1; (void)y1; (void)x2; (void)y2; (void)x3; (void)y3; (void)color;
    return G2D_ERR_NOT_SUPPORTED;
}

int32_t bsp_g2d_blt(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
        uint32_t* argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h,
        int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
    (void)argb_src; (void)argb_dst;
    if(src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0 ||
            sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
        return G2D_ERR_FAILED;
    if(sx < 0 || sy < 0 || dx < 0 || dy < 0 ||
            sx + sw > src_w || sy + sh > src_h ||
            dx + dw > dst_w || dy + dh > dst_h)
        return G2D_ERR_FAILED;
    if(sw == dw && sh == dh) {
        int32_t rc = bsp_amdgpu_gpu_copy_rect_phys((uint64_t)src_phy,
                (uint32_t)src_w * 4u, (uint64_t)dst_phy, (uint32_t)dst_w * 4u,
                (uint32_t)sx, (uint32_t)sy, (uint32_t)dx, (uint32_t)dy,
                (uint32_t)sw, (uint32_t)sh);
        if(rc == 0)
            return G2D_OK;
        return rc == -3 ? G2D_ERR_TIMEOUT : G2D_ERR_FAILED;
    }
    uint64_t sg, dg;
    int32_t rc = gpu_map((uint64_t)src_phy,
            (uint64_t)src_w * (uint64_t)src_h * 4ULL, &sg);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)dst_phy,
            (uint64_t)dst_w * (uint64_t)dst_h * 4ULL, &dg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(sg);
        return rc;
    }
    karg_blit_t k;
    k.src = sg; k.dst = dg;
    k.sstride = (uint32_t)src_w; k.dstride = (uint32_t)dst_w;
    k.sx = (uint32_t)sx; k.sy = (uint32_t)sy;
    k.dx = (uint32_t)dx; k.dy = (uint32_t)dy;
    k.dw = (uint32_t)dw; k.dh = (uint32_t)dh;
    step_q32((uint32_t)sw, (uint32_t)dw, &k.sxl, &k.sxh);
    step_q32((uint32_t)sh, (uint32_t)dh, &k.syl, &k.syh);
    rc = gpu_launch(g2d_blit_scale_code, G2D_BLIT_SCALE_WORDS,
            G2D_BLIT_SCALE_RSRC1, G2D_BLIT_SCALE_RSRC2, G2D_BLIT_SCALE_RSRC3,
            (uint32_t)dw, (uint32_t)dh, &k, sizeof(k));
    bsp_amdgpu_gpu_unmap_phys(sg);
    bsp_amdgpu_gpu_unmap_phys(dg);
    return rc;
}

int32_t bsp_g2d_blt_alpha(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
        uint32_t* argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h,
        int32_t dx, int32_t dy, int32_t dw, int32_t dh, uint8_t alpha) {
    (void)argb_src; (void)argb_dst;
    if(alpha == 0)
        return G2D_OK;
    if(src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0 ||
            sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0)
        return G2D_ERR_FAILED;
    if(sx < 0 || sy < 0 || dx < 0 || dy < 0 ||
            sx + sw > src_w || sy + sh > src_h ||
            dx + dw > dst_w || dy + dh > dst_h)
        return G2D_ERR_FAILED;
    uint64_t sg, dg;
    int32_t rc = gpu_map((uint64_t)src_phy,
            (uint64_t)src_w * (uint64_t)src_h * 4ULL, &sg);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)dst_phy,
            (uint64_t)dst_w * (uint64_t)dst_h * 4ULL, &dg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(sg);
        return rc;
    }
    karg_blit_alpha_t k;
    k.src = sg; k.dst = dg;
    k.sstride = (uint32_t)src_w; k.dstride = (uint32_t)dst_w;
    k.sx = (uint32_t)sx; k.sy = (uint32_t)sy;
    k.dx = (uint32_t)dx; k.dy = (uint32_t)dy;
    k.dw = (uint32_t)dw; k.dh = (uint32_t)dh;
    step_q32((uint32_t)sw, (uint32_t)dw, &k.sxl, &k.sxh);
    step_q32((uint32_t)sh, (uint32_t)dh, &k.syl, &k.syh);
    k.alpha = alpha;
    rc = gpu_launch(g2d_blit_alpha_code, G2D_BLIT_ALPHA_WORDS,
            G2D_BLIT_ALPHA_RSRC1, G2D_BLIT_ALPHA_RSRC2, G2D_BLIT_ALPHA_RSRC3,
            (uint32_t)dw, (uint32_t)dh, &k, sizeof(k));
    bsp_amdgpu_gpu_unmap_phys(sg);
    bsp_amdgpu_gpu_unmap_phys(dg);
    return rc;
}

int32_t bsp_g2d_blt_phy(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
        ewokos_addr_t dst_phy, uint32_t dst_size, int32_t dst_w, int32_t dst_h,
        uint32_t dst_pitch,
        int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
    (void)argb_src;
    if(src_phy == 0 || dst_phy == 0 || dst_size == 0 ||
            src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0 ||
            sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0 ||
            (dst_pitch & 3u) != 0 || dst_pitch < (uint32_t)dst_w * 4u)
        return G2D_ERR_FAILED;
    if(sx < 0 || sy < 0 || dx < 0 || dy < 0 ||
            sx + sw > src_w || sy + sh > src_h ||
            dx + dw > dst_w || dy + dh > dst_h)
        return G2D_ERR_FAILED;
    uint64_t dst_need = (uint64_t)(dy + dh) * dst_pitch;
    if(dst_need > dst_size)
        return G2D_ERR_FAILED;
    if(sw == dw && sh == dh) {
        int32_t rc = bsp_amdgpu_gpu_copy_rect_phys((uint64_t)src_phy,
                (uint32_t)src_w * 4u, (uint64_t)dst_phy, dst_pitch,
                (uint32_t)sx, (uint32_t)sy, (uint32_t)dx, (uint32_t)dy,
                (uint32_t)sw, (uint32_t)sh);
        if(rc == 0)
            return G2D_OK;
        return rc == -3 ? G2D_ERR_TIMEOUT : G2D_ERR_FAILED;
    }
    uint64_t sg, dg;
    int32_t rc = gpu_map((uint64_t)src_phy,
            (uint64_t)src_w * (uint64_t)src_h * 4ULL, &sg);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)dst_phy, dst_need, &dg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(sg);
        return rc;
    }
    karg_blit_t k;
    k.src = sg; k.dst = dg;
    k.sstride = (uint32_t)src_w; k.dstride = dst_pitch / 4u;
    k.sx = (uint32_t)sx; k.sy = (uint32_t)sy;
    k.dx = (uint32_t)dx; k.dy = (uint32_t)dy;
    k.dw = (uint32_t)dw; k.dh = (uint32_t)dh;
    step_q32((uint32_t)sw, (uint32_t)dw, &k.sxl, &k.sxh);
    step_q32((uint32_t)sh, (uint32_t)dh, &k.syl, &k.syh);
    rc = gpu_launch(g2d_blit_scale_code, G2D_BLIT_SCALE_WORDS,
            G2D_BLIT_SCALE_RSRC1, G2D_BLIT_SCALE_RSRC2, G2D_BLIT_SCALE_RSRC3,
            (uint32_t)dw, (uint32_t)dh, &k, sizeof(k));
    bsp_amdgpu_gpu_unmap_phys(sg);
    bsp_amdgpu_gpu_unmap_phys(dg);
    return rc;
}

int32_t bsp_g2d_rotate_phy(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
        ewokos_addr_t dst_phy, uint32_t dst_size, int32_t dst_w, int32_t dst_h,
        uint32_t dst_pitch,
        int32_t dx, int32_t dy, int32_t degree) {
    (void)argb_src; (void)src_phy; (void)src_w; (void)src_h;
    (void)sx; (void)sy; (void)sw; (void)sh;
    (void)dst_phy; (void)dst_size; (void)dst_w; (void)dst_h;
    (void)dst_pitch; (void)dx; (void)dy; (void)degree;
    return G2D_ERR_NOT_SUPPORTED;
}

int32_t bsp_g2d_scale_to(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        uint32_t* argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h) {
    (void)argb_src; (void)argb_dst;
    if(src_phy == 0 || dst_phy == 0 ||
            src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0)
        return G2D_ERR_FAILED;
    if(src_w == dst_w && src_h == dst_h) {
        int32_t crc = bsp_amdgpu_gpu_copy_rect_phys((uint64_t)src_phy,
                (uint32_t)src_w * 4u, (uint64_t)dst_phy,
                (uint32_t)dst_w * 4u, 0, 0, 0, 0,
                (uint32_t)src_w, (uint32_t)src_h);
        if(crc == 0)
            return G2D_OK;
        return crc == -3 ? G2D_ERR_TIMEOUT : G2D_ERR_FAILED;
    }
    uint64_t sg, dg;
    int32_t rc = gpu_map((uint64_t)src_phy,
            (uint64_t)src_w * (uint64_t)src_h * 4ULL, &sg);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)dst_phy,
            (uint64_t)dst_w * (uint64_t)dst_h * 4ULL, &dg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(sg);
        return rc;
    }
    uint32_t pu = (dst_w > 1) ?
            (uint32_t)((((uint64_t)(src_w - 1)) << 15) + (uint64_t)dst_w - 2u) /
                    (uint32_t)(dst_w - 1) : 0;
    uint32_t qv = (dst_h > 1) ?
            (uint32_t)((((uint64_t)(src_h - 1)) << 15) + (uint64_t)dst_h - 2u) /
                    (uint32_t)(dst_h - 1) : 0;
    karg_scale_t k;
    k.src = sg; k.dst = dg;
    k.sstride = (uint32_t)src_w; k.dstride = (uint32_t)dst_w;
    k.pu = pu; k.qv = qv;
    k.sw = (uint32_t)src_w; k.sh = (uint32_t)src_h;
    k.dw = (uint32_t)dst_w; k.dh = (uint32_t)dst_h;
    rc = gpu_launch(g2d_scale_q15_code, G2D_SCALE_Q15_WORDS,
            G2D_SCALE_Q15_RSRC1, G2D_SCALE_Q15_RSRC2, G2D_SCALE_Q15_RSRC3,
            (uint32_t)dst_w, (uint32_t)dst_h, &k, sizeof(k));
    bsp_amdgpu_gpu_unmap_phys(sg);
    bsp_amdgpu_gpu_unmap_phys(dg);
    return rc;
}

int32_t bsp_g2d_rotated_size(int32_t src_w, int32_t src_h, int32_t degree,
        int32_t* dst_w, int32_t* dst_h) {
    if(dst_w == NULL || dst_h == NULL)
        return G2D_ERR_FAILED;
    *dst_w = 0;
    *dst_h = 0;
    if(src_w <= 0 || src_h <= 0)
        return G2D_ERR_FAILED;
    degree = norm_degree(degree);
    if((degree % 90) == 0) {
        if(degree == 90 || degree == 270) {
            *dst_w = src_h;
            *dst_h = src_w;
        } else {
            *dst_w = src_w;
            *dst_h = src_h;
        }
        return G2D_OK;
    }
    int32_t c = cos_fp(degree), s = sin_fp(degree);
    if(c < 0) c = -c;
    if(s < 0) s = -s;
    int32_t w = (int32_t)(((int64_t)src_w * c + (int64_t)src_h * s + 16383) >> 14);
    int32_t h = (int32_t)(((int64_t)src_w * s + (int64_t)src_h * c + 16383) >> 14);
    *dst_w = w < 1 ? 1 : w;
    *dst_h = h < 1 ? 1 : h;
    return G2D_OK;
}

int32_t bsp_g2d_rotate(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        uint32_t* argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h, int32_t degree) {
    (void)argb_src; (void)argb_dst;
    if(src_phy == 0 || dst_phy == 0 ||
            src_w <= 0 || src_h <= 0 || dst_w <= 0 || dst_h <= 0)
        return G2D_ERR_FAILED;
    if(argb_src != NULL && argb_dst != NULL && argb_src == argb_dst)
        return G2D_ERR_FAILED;
    degree = norm_degree(degree);
    if(degree == 0)
        return G2D_ERR_FAILED;
    int32_t bw, bh;
    bsp_g2d_rotated_size(src_w, src_h, degree, &bw, &bh);
    if(dst_w < bw || dst_h < bh)
        return G2D_ERR_FAILED;
    uint64_t sg, dg;
    int32_t rc = gpu_map((uint64_t)src_phy,
            (uint64_t)src_w * (uint64_t)src_h * 4ULL, &sg);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)dst_phy,
            (uint64_t)dst_w * (uint64_t)dst_h * 4ULL, &dg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(sg);
        return rc;
    }
    if(degree == 90 || degree == 180 || degree == 270) {
        karg_rotq_t k;
        k.src = sg; k.dst = dg;
        k.sstride = (uint32_t)src_w; k.dstride = (uint32_t)dst_w;
        k.sw = (uint32_t)src_w; k.sh = (uint32_t)src_h;
        k.dw = (uint32_t)dst_w; k.dh = (uint32_t)dst_h;
        k.mode = (uint32_t)degree;
        if(degree == 180 && dst_w == src_w && dst_h == src_h &&
                ((k.sstride | k.dstride | k.sw) & 3u) == 0 && k.sw >= 4u)
            rc = gpu_launch_vec4(g2d_rotate180_vec_code,
                    G2D_ROTATE180_VEC_WORDS,
                    G2D_ROTATE180_VEC_RSRC1, G2D_ROTATE180_VEC_RSRC2,
                    G2D_ROTATE180_VEC_RSRC3,
                    (uint32_t)dst_w, (uint32_t)dst_h, &k, sizeof(k));
        else if(degree == 90 && dst_w == src_h && dst_h == src_w &&
                ((k.sstride | k.dstride | k.sw | k.sh) & 3u) == 0)
            rc = gpu_launch_grid(g2d_rotate90_tile_code,
                    G2D_ROTATE90_TILE_WORDS,
                    G2D_ROTATE90_TILE_RSRC1, G2D_ROTATE90_TILE_RSRC2,
                    G2D_ROTATE90_TILE_RSRC3,
                    ((uint32_t)dst_w + 15u) / 16u,
                    ((uint32_t)dst_h + 15u) / 16u, &k, sizeof(k));
        else
            rc = gpu_launch(g2d_rotate_quad_code, G2D_ROTATE_QUAD_WORDS,
                    G2D_ROTATE_QUAD_RSRC1, G2D_ROTATE_QUAD_RSRC2,
                    G2D_ROTATE_QUAD_RSRC3,
                    (uint32_t)dst_w, (uint32_t)dst_h, &k, sizeof(k));
    } else {
        karg_rota_t k;
        k.src = sg; k.dst = dg;
        k.sstride = (uint32_t)src_w; k.dstride = (uint32_t)dst_w;
        k.sw = (uint32_t)src_w; k.sh = (uint32_t)src_h;
        k.dw = (uint32_t)dst_w; k.dh = (uint32_t)dst_h;
        k.bw = (uint32_t)bw; k.bh = (uint32_t)bh;
        k.c = cos_fp(degree);
        k.s = sin_fp(degree);
        if(dst_w == bw && dst_h == bh)
            rc = gpu_launch_grid(g2d_rotate_arb_rows_code,
                    G2D_ROTATE_ARB_ROWS_WORDS,
                    G2D_ROTATE_ARB_ROWS_RSRC1, G2D_ROTATE_ARB_ROWS_RSRC2,
                    G2D_ROTATE_ARB_ROWS_RSRC3,
                    ((uint32_t)dst_w + 63u) / 64u,
                    ((uint32_t)dst_h + 3u) / 4u, &k, sizeof(k));
        else
            rc = gpu_launch(g2d_rotate_arb_code, G2D_ROTATE_ARB_WORDS,
                    G2D_ROTATE_ARB_RSRC1, G2D_ROTATE_ARB_RSRC2,
                    G2D_ROTATE_ARB_RSRC3,
                    (uint32_t)dst_w, (uint32_t)dst_h, &k, sizeof(k));
    }
    bsp_amdgpu_gpu_unmap_phys(sg);
    bsp_amdgpu_gpu_unmap_phys(dg);
    return rc;
}

static int gauss_stages(int radius, int* stages) {
    if(radius <= 4) {
        stages[0] = radius;
        return 1;
    }
    static const int cand_r[4] = { 4, 3, 2, 1 };
    static const int cand_sq[4] = { 16, 9, 4, 1 };
    int rem = radius * radius;
    int n = 0;
    for(int i = 0; i < 4; i++) {
        while(rem >= cand_sq[i] && n < 80) {
            stages[n++] = cand_r[i];
            rem -= cand_sq[i];
        }
    }
    return n;
}

int32_t bsp_g2d_gaussian_blur(uint32_t* argb, ewokos_addr_t argb_phy,
        uint32_t* tmp, ewokos_addr_t tmp_phy, int32_t argb_w, int32_t argb_h,
        int32_t rect_x, int32_t rect_y, int32_t rect_w, int32_t rect_h,
        int32_t radius) {
    (void)argb; (void)tmp;
    if(argb_phy == 0 || tmp_phy == 0 ||
            argb_w <= 0 || argb_h <= 0 || rect_w <= 0 || rect_h <= 0 ||
            radius < 1 || radius > 64 ||
            rect_x < 0 || rect_y < 0 ||
            rect_x > argb_w - rect_w || rect_y > argb_h - rect_h)
        return G2D_ERR_FAILED;
    uint64_t ag, tg;
    int32_t rc = gpu_map((uint64_t)argb_phy,
            (uint64_t)argb_w * (uint64_t)argb_h * 4ULL, &ag);
    if(rc != G2D_OK)
        return rc;
    rc = gpu_map((uint64_t)tmp_phy,
            (uint64_t)rect_w * (uint64_t)rect_h * 4ULL, &tg);
    if(rc != G2D_OK) {
        bsp_amdgpu_gpu_unmap_phys(ag);
        return rc;
    }
    int stages[80];
    int ns = gauss_stages(radius, stages);
    int hvec = ((rect_w & 3) == 0);
    int vvec = hvec && ((argb_w & 3) == 0) && ((rect_x & 3) == 0);
    for(int si = 0; si < ns; si++) {
        int r = stages[si];
        int ks = r * 2 + 1;
        karg_gauss_t k;
        memset(&k, 0, sizeof(k));
        for(int i = 0; i < ks && i < 9; i++)
            k.wk[i] = _gauss_wk[r][i];
        k.sstride = (uint32_t)argb_w;
        k.dstride = (uint32_t)rect_w;
        k.sx0 = (uint32_t)rect_x; k.sy0 = (uint32_t)rect_y;
        k.dx0 = 0; k.dy0 = 0;
        k.w = (uint32_t)rect_w; k.h = (uint32_t)rect_h;
        k.radius = (uint32_t)r; k.dir = 0;
        k.src = ag; k.dst = tg;
        if(r == 2 && hvec)
            rc = gpu_launch_vec4(gauss_h2_vec_code, GAUSS_H2_VEC_WORDS,
                    GAUSS_H2_VEC_RSRC1, GAUSS_H2_VEC_RSRC2,
                    GAUSS_H2_VEC_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        else if(r == 4 && hvec)
            rc = gpu_launch_vec4(gauss_h4_vec_code, GAUSS_H4_VEC_WORDS,
                    GAUSS_H4_VEC_RSRC1, GAUSS_H4_VEC_RSRC2,
                    GAUSS_H4_VEC_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        else
            rc = gpu_launch(g2d_gauss_pass_code, G2D_GAUSS_PASS_WORDS,
                    G2D_GAUSS_PASS_RSRC1, G2D_GAUSS_PASS_RSRC2,
                    G2D_GAUSS_PASS_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        if(rc != G2D_OK)
            break;
        k.sstride = (uint32_t)rect_w;
        k.dstride = (uint32_t)argb_w;
        k.sx0 = 0; k.sy0 = 0;
        k.dx0 = (uint32_t)rect_x; k.dy0 = (uint32_t)rect_y;
        k.dir = 1;
        k.src = tg; k.dst = ag;
        if(r == 2 && vvec)
            rc = gpu_launch_vec4(gauss_v2_vec_code, GAUSS_V2_VEC_WORDS,
                    GAUSS_V2_VEC_RSRC1, GAUSS_V2_VEC_RSRC2,
                    GAUSS_V2_VEC_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        else if(r == 4 && vvec)
            rc = gpu_launch_vec4(gauss_v4_vec_code, GAUSS_V4_VEC_WORDS,
                    GAUSS_V4_VEC_RSRC1, GAUSS_V4_VEC_RSRC2,
                    GAUSS_V4_VEC_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        else
            rc = gpu_launch(g2d_gauss_pass_code, G2D_GAUSS_PASS_WORDS,
                    G2D_GAUSS_PASS_RSRC1, G2D_GAUSS_PASS_RSRC2,
                    G2D_GAUSS_PASS_RSRC3,
                    (uint32_t)rect_w, (uint32_t)rect_h, &k, sizeof(k));
        if(rc != G2D_OK)
            break;
    }
    bsp_amdgpu_gpu_unmap_phys(ag);
    bsp_amdgpu_gpu_unmap_phys(tg);
    return rc;
}
