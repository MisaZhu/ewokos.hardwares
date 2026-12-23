/*
 * m1_pglc.c - portablegl <pglcompiler.h> backend for the MTT E300 / M1000 GPU.
 *
 * Precompiled-kernel matching: the fixed portablegl geometry kernels
 * (geom_raster_cs.h) map onto the captured MUSA pgl_m1 job bundle.  Every
 * geometry program uses the same 96-dword per-draw state layout defined by
 * the M1000 g3d daemon; the daemon parses the blob mode trailer.
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <pglcompiler.h>
#include <g2dclient/g2dclient.h>
#include <geom_raster_cs.h>

#define M1_G2D_VERSION        1000u
#define M1_BLOB_TRAILER_MAGIC 0x314d3147u   /* 'G','1','M','1' */
#define M1_BLOB_TRAILER_VER   1u
#define M1_UNIF_DWORDS        96u

#define M1_K_XF_COLOR   0u
#define M1_K_XF_LIT     1u
#define M1_K_XF_TEX     2u
#define M1_K_XF_TEXCOL  3u
#define M1_K_RASTER     4u

typedef struct {
    uint32_t id;
} m1_stage_meta_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t version;
    uint32_t mode;       /* 0 color, 1 lit, 2 tex, 3 texcol */
    uint32_t reserved;
} m1_blob_trailer_t;

static const struct pglc_uniform_binding m1_unif[] = {
    { "uMVP",        36u, 16u },
    { "uModelView",  52u, 16u },
    { "uNormalMat",  68u, 16u },
    { "uMaterial",   84u, 4u },
    { "uLightEye",   88u, 4u },
    { "uShade",      92u, 4u },
    { "uViewportWH", 16u, 2u },
    { "uVertCount",  32u, 1u },
    { "uColAlpha",   33u, 1u },
    { "uFbStride",   18u, 1u },
    { "uTriFirst",   19u, 1u },
    { "uTriCount",   20u, 1u },
    { "uBlendMode",  21u, 1u },
    { "uDepthWrite", 22u, 1u },
    { "uCullSign",   23u, 1u },
    { "uTexW",       24u, 1u },
    { "uTexH",       25u, 1u },
    { "uScissor",    28u, 4u },
};
#define M1_UNIF_COUNT ((uint32_t)(sizeof(m1_unif) / sizeof(m1_unif[0])))

void pglc_set_version(int ver) { (void)ver; }

bool pglc_version_supported(uint32_t ver) {
    return ver == M1_G2D_VERSION;
}

static void reset_program(struct pglc_program* res) {
    if (res)
        memset(res, 0, sizeof(*res));
}

void pglc_program_free(struct pglc_program* res) {
    if (!res)
        return;
    for (int i = 0; i < PGLC_STAGE_COUNT; i++) {
        free(res->stage[i].code);
        free(res->stage[i].uniform_bindings);
        free(res->stage[i].backend);
        res->stage[i].code = NULL;
        res->stage[i].uniform_bindings = NULL;
        res->stage[i].backend = NULL;
    }
    res->success = false;
}

static bool fail_log(struct pglc_program* res, const char* msg) {
    if (res) {
        snprintf(res->log, sizeof(res->log), "%s", msg);
        res->success = false;
    }
    return false;
}

static bool match_raw(const char* src, struct pglc_program* res) {
    uint32_t id = 0;
    bool is_xf = false;
    if (strcmp(src, geom_xform_color_cs_glsl) == 0) {
        id = M1_K_XF_COLOR; is_xf = true;
    } else if (strcmp(src, geom_xform_cs_glsl) == 0) {
        id = M1_K_XF_LIT; is_xf = true;
    } else if (strcmp(src, geom_xform_tex_cs_glsl) == 0) {
        id = M1_K_XF_TEX; is_xf = true;
    } else if (strcmp(src, geom_xform_texcol_cs_glsl) == 0) {
        id = M1_K_XF_TEXCOL; is_xf = true;
    } else if (strcmp(src, geom_raster_cs_glsl) == 0 ||
               strcmp(src, geom_raster_tex_cs_glsl) == 0 ||
               strcmp(src, geom_raster_texcol_cs_glsl) == 0) {
        id = M1_K_RASTER; is_xf = false;
    } else {
        return false;
    }
    struct pglc_stage* st = &res->stage[PGLC_STAGE_COMPUTE];
    st->code = (uint32_t*)calloc(1, 4u);
    if (st->code == NULL)
        return false;
    st->code_words = 1u;
    st->local_size[0] = is_xf ? 64u : 256u;
    st->local_size[1] = 1u;
    st->local_size[2] = 1u;
    if (is_xf) {
        st->uniform_bindings = (struct pglc_uniform_binding*)calloc(
                M1_UNIF_COUNT, sizeof(struct pglc_uniform_binding));
        if (st->uniform_bindings == NULL)
            return false;
        memcpy(st->uniform_bindings, m1_unif,
               sizeof(m1_unif));
        st->num_uniform_bindings = M1_UNIF_COUNT;
        st->uniform_blob_dwords = M1_UNIF_DWORDS;
    } else {
        st->uniform_blob_dwords = 0u;
    }
    m1_stage_meta_t* meta = (m1_stage_meta_t*)calloc(1, sizeof(*meta));
    if (meta == NULL)
        return false;
    meta->id = id;
    st->backend = meta;
    res->success = true;
    return true;
}

bool pglc_compile_compute(const char* frag_src, struct pglc_program* res) {
    (void)frag_src;
    reset_program(res);
    return fail_log(res, "m1000: fullscreen compute shader is not precompiled");
}

bool pglc_compile_compute_raw(const char* cs_src, struct pglc_program* res) {
    reset_program(res);
    if (!cs_src)
        return fail_log(res, "m1000: empty compute source");
    if (match_raw(cs_src, res))
        return true;
    return fail_log(res, "m1000: unsupported geometry kernel");
}

bool pglc_compile_glsl(const char* vert_src, const char* frag_src,
                       struct pglc_program* res) {
    (void)vert_src; (void)frag_src;
    reset_program(res);
    return fail_log(res, "m1000: GLSL graphics pipeline is not supported");
}

void pglc_compile_set_cs_local_size(unsigned x, unsigned y) { (void)x; (void)y; }

uint32_t pglc_blob_format_version(void) {
    return G2D_PGL_PROGRAM_VERSION;
}

uint32_t pglc_program_serialize(const struct pglc_program* main_prog,
                                const struct pglc_program* xform_prog,
                                const struct pglc_blob_opts* opts,
                                void* out, uint32_t cap) {
    (void)opts;
    if (!main_prog)
        return 0;
    const struct pglc_stage* cs = &main_prog->stage[PGLC_STAGE_COMPUTE];
    const m1_stage_meta_t* rm = (const m1_stage_meta_t*)cs->backend;
    if (cs->code_words == 0u || rm == NULL || rm->id != M1_K_RASTER)
        return 0;
    if (!xform_prog)
        return 0;
    const struct pglc_stage* xs = &xform_prog->stage[PGLC_STAGE_COMPUTE];
    const m1_stage_meta_t* xm = (const m1_stage_meta_t*)xs->backend;
    if (xs->code_words == 0u || xm == NULL || xm->id > M1_K_XF_TEXCOL)
        return 0;

    uint32_t total = (uint32_t)(sizeof(g2d_pgl_program_blob_t) +
                                sizeof(m1_blob_trailer_t));
    if (out == NULL)
        return total;
    if (cap < total)
        return 0;
    g2d_pgl_program_blob_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = G2D_PGL_PROGRAM_MAGIC;
    hdr.version = G2D_PGL_PROGRAM_VERSION;
    hdr.cs_qpu_words = 1u;
    hdr.cs_local_size[0] = 256u;
    hdr.cs_local_size[1] = 1u;
    hdr.cs_local_size[2] = 1u;
    hdr.cs_is_geom = (xm->id == M1_K_XF_TEXCOL) ? 4u :
                     ((xm->id == M1_K_XF_TEX) ? 2u : 1u);
    hdr.cs_geom_tpw = 0u;
    hdr.cs2_qpu_words = 1u;
    hdr.cs2_local_size[0] = 64u;
    hdr.cs2_local_size[1] = 1u;
    hdr.cs2_local_size[2] = 1u;
    hdr.cs2_uniform_blob_dwords = M1_UNIF_DWORDS;
    hdr.payload_bytes = 0u;
    memcpy(out, &hdr, sizeof(hdr));
    m1_blob_trailer_t tr;
    memset(&tr, 0, sizeof(tr));
    tr.magic = M1_BLOB_TRAILER_MAGIC;
    tr.version = M1_BLOB_TRAILER_VER;
    tr.mode = xm->id;
    tr.reserved = 0u;
    memcpy((uint8_t*)out + sizeof(hdr), &tr, sizeof(tr));
    return total;
}

bool pglc_tex_layout_2d(uint32_t w, uint32_t h, uint32_t cpp,
                        struct pglc_tex_layout* out) {
    if (!out || w == 0 || h == 0 || cpp == 0)
        return false;
    memset(out, 0, sizeof(*out));
    out->tiling = PGLC_TEX_TILING_RASTER;
    out->padded_w = w;
    out->padded_h = h;
    out->stride = w * cpp;
    out->size = out->stride * h;
    return true;
}

bool pglc_tex_layout_mip_chain(uint32_t w, uint32_t h, uint32_t cpp,
                               uint32_t last_level,
                               struct pglc_tex_layout* out) {
    if (last_level != 0u)
        return false;
    return pglc_tex_layout_2d(w, h, cpp, out);
}

bool pglc_tex_sampler_cube_supported(void) {
    return false;
}

void pglc_tex_store_2d(void* dst, const void* src, uint32_t src_stride,
                       uint32_t w, uint32_t h, uint32_t cpp,
                       const struct pglc_tex_layout* l) {
    if (!dst || !src || !l)
        return;
    uint32_t row_bytes = w * cpp;
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;
    for (uint32_t y = 0; y < h; y++) {
        memcpy(d, s, row_bytes);
        d += l->stride;
        s += src_stride;
    }
}

bool pglc_tex_sampler_reads_raster(void) {
    return true;
}
