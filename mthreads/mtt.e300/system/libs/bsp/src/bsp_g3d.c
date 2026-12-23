/*
 * bsp_g3d.c - MTT E300 / M1000 portablegl 3D offload back end.
 *
 * The fixed portablegl geometry kernels are mapped onto one captured MUSA
 * job bundle (firmware/mthreads/pgl_m1): one kernel handles warp-per-triangle
 * mesh/particle rasterisation (4x8 lane tile), block-tiled scissored texcol
 * overlays with adaptive vertical band splitting, vectorized full-frame clear
 * and pre-lit colour / lit normal / texture draws.  The captured kernel
 * argument VAs for the render target, depth, vertex, attribute, texture and
 * state buffers are remapped at runtime to the client's GPU-visible physical
 * canvases through the MTMMU v4 user page table.  All rendering happens on
 * the M1000 GPU.
 */
#include <bsp/bsp_g3d.h>
#include <bsp/bsp_gpu.h>
#include <g2dclient/g2dclient.h>
#include <ewoksys/dma.h>
#include <ewoksys/klog.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define M1_G2D_VERSION        1000u
#define M1_PROG_MAGIC         0x314d3147u   /* 'G','1','M','1' */
#define M1_PROG_VERSION       1u
#define M1_MAX_PROGS          32

#define M1_FB_VA              0x107445000ULL
#define M1_DEPTH_VA           0x107c46000ULL
#define M1_POS_VA             0x108447000ULL
#define M1_ATTR_VA            0x108a48000ULL
#define M1_TEX_VA             0x108c49000ULL
#define M1_STATE_VA           0x10842f000ULL
#define M1_SUB_VA             0x4100606000ULL
#define M1_SUB_SIZE           0x1550u
#define M1_ARGS_VA            0x42e0c3c000ULL
#define M1_LAUNCH_VA          0x42e0c4d000ULL

#define M1_FB_MAX             0x7e9000ULL  /* 1920x1080 RGBA8 */
#define M1_DEPTH_MAX          0x7e9000ULL
#define M1_POS_MAX            0x500000ULL  /* 131072 * 10 floats */
#define M1_ATTR_MAX           0x200000ULL  /* 131072 * 4 floats */
#define M1_TEX_MAX            0x1000000ULL /* 2048x2048 RGBA8 */
#define M1_BUNDLE_DIR         "/etc/firmware/mthreads/pgl_m1"
#define M1_FW_PATH            "/etc/firmware/mthreads/mtfw-gen2_1.bin"
#define M1_TIMEOUT_MS         2000u

/* state word offsets shared with pgl_m1.mu */
#define ST_MODE               0
#define ST_WIDTH              1
#define ST_HEIGHT             2
#define ST_STRIDE             3
#define ST_CLEAR_COLOR        4
#define ST_CLEAR_DEPTH        5
#define ST_USE_DEPTH          6
#define ST_SPLIT              8
#define ST_EARLY_DEPTH        9
#define ST_TEXCOL_WARP        7
#define U_VP_W                16
#define U_VP_H                17
#define U_FB_STRIDE           18
#define U_TRI_FIRST           19
#define U_TRI_COUNT           20
#define U_BLEND               21
#define U_DEPTH_WRITE         22
#define U_CULL                23
#define U_TEX_W               24
#define U_TEX_H               25
#define U_VERT_COUNT          32
#define U_STATE_WORDS         96

#define M1_MODE_COLOR         0u
#define M1_MODE_LIT           1u
#define M1_MODE_TEX           2u
#define M1_MODE_TEXCOL        3u
#define M1_MODE_CLEAR         4u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t mode;
    uint32_t reserved;
} __attribute__((packed)) m1_trailer_t;

typedef struct {
    uint32_t used;
    uint32_t mode;
} m1_prog_t;

typedef struct {
    uint64_t va;
    uint64_t max_size;
    uint64_t last_phy;
    uint64_t last_size;
} m1_map_t;

enum {
    M1_MAP_FB = 0,
    M1_MAP_DEPTH,
    M1_MAP_POS,
    M1_MAP_ATTR,
    M1_MAP_TEX,
    M1_MAP_COUNT
};

static int g3d_state = 0;  /* 0 unprobed, 1 ready, -1 declined */
static m1_prog_t g_progs[M1_MAX_PROGS];
static m1_map_t g_maps[M1_MAP_COUNT];
static uint32_t* g_state;
static uint64_t g_state_pa;
static uint8_t* g_args_bo;
static uint8_t* g_launch_bo;
static uint32_t g_last_grid, g_last_block;
static int g_submit_lock;
static inline void gpu_lock(void) {
    while (__atomic_exchange_n(&g_submit_lock, 1, __ATOMIC_ACQUIRE) != 0)
        __asm__ __volatile__("yield");
}
static inline void gpu_unlock(void) {
    __atomic_store_n(&g_submit_lock, 0, __ATOMIC_RELEASE);
}
static uint32_t swap_rb(uint32_t c) {
    return (c & 0xff000000u) | ((c & 0x000000ffu) << 16) |
           (c & 0x0000ff00u) | ((c & 0x00ff0000u) >> 16);
}

static int map_buffer(int slot, uint64_t va, uint64_t max_size,
                      uint64_t phy, uint64_t size) {
    if (phy == 0 || size == 0 || size > max_size ||
            (phy & 0xfffu) != 0)
        return -1;
    uint64_t asize = (size + 0xfffu) & ~0xfffull;
    m1_map_t* m = &g_maps[slot];
    if (m->last_phy == phy && m->last_size >= asize)
        return 0;
    if (bsp_gpu_bundle_remap(va, phy, asize) != 0)
        return -1;
    m->va = va;
    m->max_size = max_size;
    m->last_phy = phy;
    m->last_size = asize;
    return 0;
}

uint32_t bsp_g3d_version(void) {
    return M1_G2D_VERSION;
}

int32_t bsp_g3d_init(void) {
    if (g3d_state != 0)
        return 0;
    if (bsp_gpu_init(M1_FW_PATH) != 0) {
        g3d_state = -1;
        klog("m1000 g3d: bsp_gpu_init failed\n");
        return 0;
    }
    if (bsp_gpu_bundle_load(M1_BUNDLE_DIR, 0) != 0) {
        g3d_state = -1;
        klog("m1000 g3d: bundle load failed\n");
        return 0;
    }
    ewokos_addr_t sva = dma_alloc(0x1000u);
    if (sva == 0) {
        g3d_state = -1;
        return 0;
    }
    g_state_pa = dma_phy_addr(sva);
    g_state = (uint32_t*)(uintptr_t)sva;
    memset(g_state, 0, 0x1000u);
    if (g_state_pa == 0 ||
            bsp_gpu_bundle_remap(M1_STATE_VA, g_state_pa, 0x1000u) != 0) {
        g3d_state = -1;
        klog("m1000 g3d: state buffer map failed\n");
        return 0;
    }
    g_args_bo = (uint8_t*)bsp_gpu_bundle_bo(M1_ARGS_VA);
    g_launch_bo = (uint8_t*)bsp_gpu_bundle_bo(M1_LAUNCH_VA);
    g_last_grid = 0; g_last_block = 0;
    memset(g_maps, 0, sizeof(g_maps));
    memset(g_progs, 0, sizeof(g_progs));
    g3d_state = 1;
    klog("m1000 g3d: pgl_m1 ready\n");
    return 0;
}

static int g3d_ready(void) {
    if (g3d_state == 0)
        bsp_g3d_init();
    return g3d_state == 1;
}

static void set_launch_dims(uint32_t grid, uint32_t block) {
    if (grid == 0) grid = 1;
    if (block == 0) block = 64;
    if (grid == g_last_grid && block == g_last_block)
        return;
    if (g_args_bo != NULL) {
        /* pgl_m1.mu is a shared-memory kernel, so its captured arg block
           puts blockDim.x at +0x38 and the buffer VAs from +0x40; the old
           non-shared kernel also kept gridDim.x at +0x44, which is now the
           first pointer's high word.  gridDim only lives in the launch BO. */
        uint32_t* a = (uint32_t*)(g_args_bo + 0x38);
        a[0] = block;                 /* 0x38: blockDim.x */
    }
    if (g_launch_bo != NULL) {
        uint32_t* l = (uint32_t*)g_launch_bo;
        l[0x2c / 4] = grid - 1u;
        l[0x3c / 4] = (block - 1u) << 20;
    }
    g_last_grid = grid;
    g_last_block = block;
}

static int submit_state(const uint32_t* st, uint32_t grid, uint32_t block) {
    set_launch_dims(grid, block);
    memcpy(g_state, st, U_STATE_WORDS * 4u);
    __sync_synchronize();
    return bsp_gpu_bundle_submit(M1_SUB_VA, M1_SUB_SIZE, 3, M1_TIMEOUT_MS);
}

static uint32_t clear_grid(int32_t w, int32_t h, uint32_t stride_px) {
    if (stride_px == (uint32_t)w && (w & 3) == 0) {
        uint32_t n4 = ((uint32_t)w * (uint32_t)h) >> 2;
        uint32_t g = (n4 + 255u) / 256u;
        return g ? g : 1u;
    }
    return (uint32_t)h;
}

static int32_t bsp_g3d_clear_locked(uint32_t* fb, ewokos_addr_t fb_phy, int32_t w, int32_t h,
                      uint32_t stride, uint32_t fmt, uint32_t color,
                      int32_t rb_swap) {
    (void)fb;
    if (!g3d_ready() || fmt != G2D_PGL_FMT_RGBA8)
        return G2D_ERR_NOT_SUPPORTED;
    if (fb_phy == 0 || w <= 0 || h <= 0)
        return G2D_ERR_FAILED;
    uint32_t row_bytes = stride ? stride : (uint32_t)w * 4u;
    if ((row_bytes & 3u) != 0 || row_bytes < (uint32_t)w * 4u)
        return G2D_ERR_FAILED;
    uint64_t bytes = (uint64_t)row_bytes * (uint64_t)h;
    if (bytes > M1_FB_MAX)
        return G2D_ERR_NOT_SUPPORTED;
    if (map_buffer(M1_MAP_FB, M1_FB_VA, M1_FB_MAX, fb_phy, bytes) != 0)
        return G2D_ERR_FAILED;
    uint32_t st[U_STATE_WORDS];
    memset(st, 0, sizeof(st));
    st[ST_MODE] = M1_MODE_CLEAR;
    st[ST_WIDTH] = (uint32_t)w;
    st[ST_HEIGHT] = (uint32_t)h;
    st[ST_STRIDE] = row_bytes / 4u;
    st[ST_CLEAR_COLOR] = rb_swap ? color : swap_rb(color);
    st[ST_CLEAR_DEPTH] = 0xffffffffu;
    st[ST_USE_DEPTH] = 0u;
    if (submit_state(st, clear_grid(w, h, row_bytes / 4u), 256u) != 0)
        return G2D_ERR_FAILED;
    return G2D_OK;
}

int32_t bsp_g3d_clear(uint32_t* fb, ewokos_addr_t fb_phy, int32_t w, int32_t h,
                      uint32_t stride, uint32_t fmt, uint32_t color,
                      int32_t rb_swap) {
    gpu_lock();
    int32_t r = bsp_g3d_clear_locked(fb, fb_phy, w, h, stride, fmt, color, rb_swap);
    gpu_unlock();
    return r;
}

static int32_t bsp_g3d_draw_locked(ewokos_addr_t fb_phy, int32_t w, int32_t h,
                     uint32_t stride, uint32_t fmt, uint32_t mode,
                     uint32_t nverts, ewokos_addr_t pos_phy,
                     ewokos_addr_t col_phy, uint32_t fs_id, uint32_t color,
                     int32_t rb_swap, uint32_t depth_func, int32_t depth_mask,
                     int32_t blend_en, int32_t cull_en, ewokos_addr_t z_phy,
                     uint32_t z_stride, uint8_t first_frame,
                     uint32_t clear_rgba, float clear_z, const void* ext,
                     const void* tex, int32_t prog_handle, const void* unif,
                     uint32_t num_uniforms, const void* ctex) {
    (void)fs_id; (void)color; (void)rb_swap; (void)depth_func;
    (void)depth_mask; (void)blend_en; (void)cull_en; (void)z_stride;
    (void)clear_z; (void)ext; (void)tex;
    if (!g3d_ready() || fmt != G2D_PGL_FMT_RGBA8)
        return G2D_ERR_NOT_SUPPORTED;
    if (mode != G2D_PGL_MODE_TRIANGLES || fb_phy == 0 || w <= 0 || h <= 0)
        return G2D_ERR_FAILED;
    if (prog_handle < 0 || prog_handle >= M1_MAX_PROGS ||
            !g_progs[prog_handle].used)
        return G2D_ERR_NOT_SUPPORTED;
    uint32_t pmode = g_progs[prog_handle].mode;
    if (pmode > M1_MODE_TEXCOL)
        return G2D_ERR_NOT_SUPPORTED;
    uint32_t row_bytes = stride ? stride : (uint32_t)w * 4u;
    if ((row_bytes & 3u) != 0 || row_bytes < (uint32_t)w * 4u)
        return G2D_ERR_FAILED;
    uint64_t fb_bytes = (uint64_t)row_bytes * (uint64_t)h;
    if (fb_bytes > M1_FB_MAX)
        return G2D_ERR_NOT_SUPPORTED;

    uint32_t tex_w = 0, tex_h = 0;
    uint64_t tex_phy = 0, tex_bytes = 0;
    if (pmode == M1_MODE_TEX || pmode == M1_MODE_TEXCOL) {
        if (ctex == NULL)
            return G2D_ERR_NOT_SUPPORTED;
        const g2d_pgl_ctex_t* c = (const g2d_pgl_ctex_t*)ctex;
        if (c->ctex_phy[0] == 0 || c->ctex_w[0] == 0 || c->ctex_h[0] == 0 ||
                c->ctex_tiling[0] != 0 ||
                c->ctex_stride[0] != c->ctex_w[0] * 4u ||
                c->ctex_levels[0] > 1u)
            return G2D_ERR_NOT_SUPPORTED;
        tex_w = c->ctex_w[0];
        tex_h = c->ctex_h[0];
        tex_phy = c->ctex_phy[0];
        tex_bytes = (uint64_t)c->ctex_stride[0] * tex_h;
        if (tex_bytes > M1_TEX_MAX)
            return G2D_ERR_NOT_SUPPORTED;
    }
    int need_depth = (pmode != M1_MODE_TEXCOL);
    if (need_depth && z_phy == 0)
        return G2D_ERR_NOT_SUPPORTED;

    if (map_buffer(M1_MAP_FB, M1_FB_VA, M1_FB_MAX, fb_phy, fb_bytes) != 0)
        return G2D_ERR_FAILED;
    if (need_depth &&
            map_buffer(M1_MAP_DEPTH, M1_DEPTH_VA, M1_DEPTH_MAX, z_phy,
                       fb_bytes) != 0)
        return G2D_ERR_FAILED;
    if (map_buffer(M1_MAP_POS, M1_POS_VA, M1_POS_MAX, pos_phy,
                   M1_POS_MAX) != 0)
        return G2D_ERR_FAILED;
    if (pmode <= M1_MODE_LIT &&
            map_buffer(M1_MAP_ATTR, M1_ATTR_VA, M1_ATTR_MAX, col_phy,
                       M1_ATTR_MAX) != 0)
        return G2D_ERR_FAILED;
    if (tex_phy != 0 &&
            map_buffer(M1_MAP_TEX, M1_TEX_VA, M1_TEX_MAX, tex_phy,
                       tex_bytes) != 0)
        return G2D_ERR_FAILED;

    uint32_t st[U_STATE_WORDS];
    memset(st, 0, sizeof(st));
    if (unif != NULL && num_uniforms > 0) {
        uint32_t n = num_uniforms < U_STATE_WORDS ? num_uniforms : U_STATE_WORDS;
        memcpy(st, unif, (size_t)n * 4u);
    }
    st[ST_MODE] = pmode;
    st[ST_WIDTH] = (uint32_t)w;
    st[ST_HEIGHT] = (uint32_t)h;
    st[ST_STRIDE] = row_bytes / 4u;
    st[ST_USE_DEPTH] = need_depth ? 1u : 0u;
    st[ST_CLEAR_DEPTH] = 0xffffffffu;
    float fw = (float)w, fh = (float)h;
    memcpy(&st[U_VP_W], &fw, 4u);
    memcpy(&st[U_VP_H], &fh, 4u);
    st[U_FB_STRIDE] = row_bytes / 4u;
    st[U_TRI_FIRST] = 0u;
    st[U_TRI_COUNT] = nverts / 3u;
    st[U_VERT_COUNT] = nverts;
    if (tex_phy != 0) {
        st[U_TEX_W] = tex_w;
        st[U_TEX_H] = tex_h;
    }

    if (first_frame) {
        uint32_t cs[U_STATE_WORDS];
        memset(cs, 0, sizeof(cs));
        cs[ST_MODE] = M1_MODE_CLEAR;
        cs[ST_WIDTH] = (uint32_t)w;
        cs[ST_HEIGHT] = (uint32_t)h;
        cs[ST_STRIDE] = row_bytes / 4u;
        cs[ST_CLEAR_COLOR] = swap_rb(clear_rgba);
        cs[ST_CLEAR_DEPTH] = 0xffffffffu;
        cs[ST_USE_DEPTH] = need_depth ? 1u : 0u;
        if (submit_state(cs, clear_grid(w, h, row_bytes / 4u), 256u) != 0)
            return G2D_ERR_FAILED;
    }
    uint32_t ntris = st[U_TRI_COUNT];
    uint32_t grid, block;
    if (ntris == 0)
        return G2D_OK;
    uint32_t split = 1u;
    if (pmode == M1_MODE_TEXCOL) {
        uint32_t scw = st[30];
        uint32_t sch = st[31];
        if (ntris > 160u && scw == 0u && sch == 0u) {
            /* Many small unscissored texcol quads (matrix/Fireworks particle
               scenes): one warp per triangle avoids a 256-thread block per
               tiny quad. */
            block = 128u;
            grid = (ntris * 1u + 3u) / 4u;
            st[ST_SPLIT] = 1u;
            st[ST_EARLY_DEPTH] = 0u;
            st[ST_TEXCOL_WARP] = 1u;
        } else {
            /* Scissored overlay / ImGui HUD: block-tiled path with adaptive
               32-row band splits for tall quads. */
            split = ntris <= 192u ? 8u : 4u;
            block = 256u;
            grid = ntris * split;
            st[ST_SPLIT] = split;
            st[ST_EARLY_DEPTH] = 0u;
            st[ST_TEXCOL_WARP] = 0u;
        }
    } else {
        if (ntris < 512u) {
            split = 512u / ntris;
            if (split < 1u) split = 1u;
            if (split > 64u) split = 64u;
        }
        st[ST_SPLIT] = split;
        st[ST_EARLY_DEPTH] = split > 1u ? 1u : 0u;
        st[ST_TEXCOL_WARP] = 0u;
        block = 128u;
        uint32_t jobs = ntris * split;
        grid = (jobs + 3u) / 4u;
    }
    if (submit_state(st, grid, block) != 0)
        return G2D_ERR_FAILED;
    return G2D_OK;
}

int32_t bsp_g3d_draw(ewokos_addr_t fb_phy, int32_t w, int32_t h,
                     uint32_t stride, uint32_t fmt, uint32_t mode,
                     uint32_t nverts, ewokos_addr_t pos_phy,
                     ewokos_addr_t col_phy, uint32_t fs_id, uint32_t color,
                     int32_t rb_swap, uint32_t depth_func, int32_t depth_mask,
                     int32_t blend_en, int32_t cull_en, ewokos_addr_t z_phy,
                     uint32_t z_stride, uint8_t first_frame,
                     uint32_t clear_rgba, float clear_z, const void* ext,
                     const void* tex, int32_t prog_handle, const void* unif,
                     uint32_t num_uniforms, const void* ctex) {
    gpu_lock();
    int32_t r = bsp_g3d_draw_locked(fb_phy, w, h, stride, fmt, mode, nverts,
        pos_phy, col_phy, fs_id, color, rb_swap, depth_func, depth_mask,
        blend_en, cull_en, z_phy, z_stride, first_frame, clear_rgba, clear_z,
        ext, tex, prog_handle, unif, num_uniforms, ctex);
    gpu_unlock();
    return r;
}

int32_t bsp_g3d_program(const void* blob, uint32_t size) {
    if (!g3d_ready())
        return G2D_ERR_NOT_SUPPORTED;
    if (blob == NULL ||
            size < (uint32_t)(sizeof(g2d_pgl_program_blob_t) +
                              sizeof(m1_trailer_t)))
        return G2D_ERR_NOT_SUPPORTED;
    const g2d_pgl_program_blob_t* hdr =
            (const g2d_pgl_program_blob_t*)blob;
    if (hdr->magic != G2D_PGL_PROGRAM_MAGIC)
        return G2D_ERR_NOT_SUPPORTED;
    m1_trailer_t tr;
    memcpy(&tr, (const uint8_t*)blob + sizeof(*hdr), sizeof(tr));
    if (tr.magic != M1_PROG_MAGIC || tr.version != M1_PROG_VERSION ||
            tr.mode > M1_MODE_TEXCOL)
        return G2D_ERR_NOT_SUPPORTED;
    for (int i = 0; i < M1_MAX_PROGS; i++) {
        if (!g_progs[i].used) {
            g_progs[i].used = 1u;
            g_progs[i].mode = tr.mode;
            return i;
        }
    }
    return G2D_ERR_NOT_SUPPORTED;
}

int32_t bsp_g3d_program_free(int32_t handle) {
    if (handle < 0 || handle >= M1_MAX_PROGS || !g_progs[handle].used)
        return G2D_ERR_NOT_SUPPORTED;
    g_progs[handle].used = 0u;
    return G2D_OK;
}
