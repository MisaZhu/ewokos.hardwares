/*
 * m4_pglc.c - Apple M4 (T8132/G16G) pglcompiler backend.
 *
 * portablegl's geometry kernels are a fixed set of GLSL texts from
 * <geom_raster_cs.h>.  They are precompiled offline to Apple9 compute
 * binaries embedded in libagx; this backend maps an exact source match to the
 * matching precompiled kernel id and exposes its uniform layout.  Other
 * compute/GLSL programs are declined so portablegl keeps its CPU rasterizer.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <pglcompiler.h>
#include <geom_raster_cs.h>
#include <g2dclient/g2dclient.h>
#include <m4_pgl.h>
#include "m4_fs_kernels_gen.h"

struct m4_unif {
	const char *name;
	uint32_t offset;
	uint32_t components;
};

static const struct m4_unif xform_color_unif[] = {
	{ "uMVP", 0, 16 }, { "uViewportWH", 16, 2 },
	{ "uVertCount", 18, 1 }, { "uColAlpha", 19, 1 },
};
static const struct m4_unif xform_lit_unif[] = {
	{ "uMVP", 0, 16 }, { "uModelView", 16, 16 },
	{ "uNormalMat", 32, 16 }, { "uMaterial", 48, 4 },
	{ "uLightEye", 52, 4 }, { "uShade", 56, 4 },
	{ "uViewportWH", 60, 2 }, { "uVertCount", 62, 1 },
};
static const struct m4_unif xform_tex_unif[] = {
	{ "uMVP", 0, 16 }, { "uViewportWH", 16, 2 },
	{ "uVertCount", 18, 1 },
};
static const struct m4_unif xform_inst_unif[] = {
	{ "uLightEye", 0, 4 }, { "uShade", 4, 4 },
	{ "uViewportWH", 8, 2 }, { "uVertCount", 10, 1 },
};
static const struct m4_unif raster_unif[] = {
	{ "uViewportWH", 0, 2 }, { "uFbStride", 2, 1 },
	{ "uTriFirst", 3, 1 }, { "uTriCount", 4, 1 },
	{ "uBlendMode", 5, 1 }, { "uDepthWrite", 6, 1 },
	{ "uCullSign", 7, 1 },
};
static const struct m4_unif raster_tex_unif[] = {
	{ "uViewportWH", 0, 2 }, { "uFbStride", 2, 1 },
	{ "uTriFirst", 3, 1 }, { "uTriCount", 4, 1 },
	{ "uTexW", 5, 1 }, { "uTexH", 6, 1 },
};
static const struct m4_unif raster_texcol_unif[] = {
	{ "uViewportWH", 0, 2 }, { "uFbStride", 2, 1 },
	{ "uTriFirst", 3, 1 }, { "uTriCount", 4, 1 },
	{ "uTexW", 5, 1 }, { "uTexH", 6, 1 },
	{ "uScissor", 8, 4 },
};

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define M4_KERNEL(src, id, lx, ly, ubind, dwords, unifs) \
	{ src, id, { lx, ly, 1 }, ubind, dwords, unifs, ARRAY_SIZE(unifs) }

struct m4_kernel {
	const char *src;
	uint32_t shader;
	uint8_t local[3];
	uint8_t unif_binding;
	uint32_t unif_dwords;
	const struct m4_unif *unif;
	uint32_t nunif;
};

static const struct m4_kernel m4_kernels[] = {
	M4_KERNEL(geom_xform_color_cs_glsl, M4_PGL_SHADER_XFORM_COLOR, 8, 8, 3, 20, xform_color_unif),
	M4_KERNEL(geom_xform_cs_glsl, M4_PGL_SHADER_XFORM_LIT, 8, 8, 3, 64, xform_lit_unif),
	M4_KERNEL(geom_xform_tex_cs_glsl, M4_PGL_SHADER_XFORM_TEX, 8, 8, 2, 20, xform_tex_unif),
	M4_KERNEL(geom_xform_texcol_cs_glsl, M4_PGL_SHADER_XFORM_TEXCOL, 8, 8, 2, 20, xform_tex_unif),
	M4_KERNEL(geom_xform_inst_cs_glsl, M4_PGL_SHADER_XFORM_INST, 8, 8, 4, 12, xform_inst_unif),
	M4_KERNEL(geom_xform_instlit_cs_glsl, M4_PGL_SHADER_XFORM_INSTLIT, 8, 8, 4, 12, xform_inst_unif),
	M4_KERNEL(geom_raster_cs_glsl, M4_PGL_SHADER_RASTER, 16, 16, 3, 8, raster_unif),
	M4_KERNEL(geom_raster_tex_cs_glsl, M4_PGL_SHADER_RASTER_TEX, 8, 8, 4, 8, raster_tex_unif),
	M4_KERNEL(geom_raster_texcol_cs_glsl, M4_PGL_SHADER_RASTER_TEXCOL, 16, 16, 4, 12, raster_texcol_unif),
};

static const struct m4_kernel* find_kernel_by_src(const char *src)
{
	for (unsigned i = 0; i < ARRAY_SIZE(m4_kernels); i++)
		if (strcmp(src, m4_kernels[i].src) == 0)
			return &m4_kernels[i];
	return NULL;
}

static const struct m4_kernel* find_kernel_by_id(uint32_t id)
{
	for (unsigned i = 0; i < ARRAY_SIZE(m4_kernels); i++)
		if (m4_kernels[i].shader == id)
			return &m4_kernels[i];
	return NULL;
}

static uint64_t fs_src_hash(const char *s)
{
	uint64_t h = 0xcbf29ce484222325ULL;
	const unsigned char *p = (const unsigned char *)s;
	while (*p) {
		h ^= (uint64_t)*p++;
		h *= 0x100000001b3ULL;
	}
	return h;
}

static const struct m4_fs_kernel* find_fs_kernel_by_hash(uint64_t hash)
{
	for (unsigned i = 0; i < M4_FS_KERNEL_COUNT; i++)
		if (m4_fs_kernels[i].src_hash == hash)
			return &m4_fs_kernels[i];
	return NULL;
}

static const struct m4_fs_kernel* find_fs_kernel_by_id(uint32_t id)
{
	for (unsigned i = 0; i < M4_FS_KERNEL_COUNT; i++)
		if (m4_fs_kernels[i].shader == id)
			return &m4_fs_kernels[i];
	return NULL;
}

static bool fill_fs_stage(const struct m4_fs_kernel *k,
			  struct pglc_stage *st, char *log, size_t logsz)
{
	st->code = (uint32_t *)malloc(sizeof(uint32_t));
	if (!st->code) {
		snprintf(log, logsz, "m4pglc: out of memory");
		return false;
	}
	st->code[0] = k->shader;
	st->code_words = 1;
	for (int i = 0; i < 3; i++)
		st->local_size[i] = k->local[i];
	st->uniform_blob_dwords = k->unif_dwords;
	if (k->nunif) {
		st->uniform_bindings = (struct pglc_uniform_binding *)calloc(
			k->nunif, sizeof(struct pglc_uniform_binding));
		if (!st->uniform_bindings) {
			free(st->code);
			memset(st, 0, sizeof(*st));
			snprintf(log, logsz, "m4pglc: out of memory");
			return false;
		}
		st->num_uniform_bindings = k->nunif;
		for (uint32_t i = 0; i < k->nunif; i++) {
			strncpy(st->uniform_bindings[i].name, k->unif[i].name,
				PGLC_MAX_UNIF_NAME - 1);
			st->uniform_bindings[i].dword_offset = k->unif[i].offset;
			st->uniform_bindings[i].num_components = k->unif[i].components;
		}
	}
	return true;
}

void pglc_set_version(int ver)
{
	(void)ver;
}

bool pglc_version_supported(uint32_t ver)
{
	return ver == M4_PGL_VERSION;
}

bool pglc_compile_glsl(const char *vert_src, const char *frag_src,
				  struct pglc_program *res)
{
	(void)vert_src; (void)frag_src;
	if (res) {
		memset(res, 0, sizeof(*res));
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: no graphics pipeline port (compute kernels only)");
	}
	return false;
}

bool pglc_compile_compute(const char *frag_src,
				     struct pglc_program *res)
{
	if (!res)
		return false;
	memset(res, 0, sizeof(*res));
	if (!frag_src) {
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: fragment source is required");
		return false;
	}
	uint64_t hash = fs_src_hash(frag_src);
	const struct m4_fs_kernel *k = find_fs_kernel_by_hash(hash);
	if (!k) {
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: unsupported fullscreen shader %016llx",
			 (unsigned long long)hash);
		return false;
	}
	if (!fill_fs_stage(k, &res->stage[PGLC_STAGE_COMPUTE],
			   res->log, sizeof(res->log)))
		return false;
	res->success = true;
	return true;
}

bool pglc_compile_compute_raw(const char *cs_src,
					 struct pglc_program *res)
{
	if (!res)
		return false;
	memset(res, 0, sizeof(*res));
	if (!cs_src) {
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: compute source is required");
		return false;
	}
	const struct m4_kernel *k = find_kernel_by_src(cs_src);
	if (!k) {
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: unsupported compute shader");
		return false;
	}
	struct pglc_stage *st = &res->stage[PGLC_STAGE_COMPUTE];
	st->code = (uint32_t *)malloc(sizeof(uint32_t));
	if (!st->code) {
		snprintf(res->log, sizeof(res->log), "m4pglc: out of memory");
		return false;
	}
	st->code[0] = k->shader;
	st->code_words = 1;
	for (int i = 0; i < 3; i++)
		st->local_size[i] = k->local[i];
	st->uniform_blob_dwords = k->unif_dwords;
	if (k->nunif) {
		st->uniform_bindings = (struct pglc_uniform_binding *)calloc(
			k->nunif, sizeof(struct pglc_uniform_binding));
		if (!st->uniform_bindings) {
			free(st->code);
			memset(st, 0, sizeof(*st));
			snprintf(res->log, sizeof(res->log), "m4pglc: out of memory");
			return false;
		}
		st->num_uniform_bindings = k->nunif;
		for (uint32_t i = 0; i < k->nunif; i++) {
			strncpy(st->uniform_bindings[i].name, k->unif[i].name,
				PGLC_MAX_UNIF_NAME - 1);
			st->uniform_bindings[i].dword_offset = k->unif[i].offset;
			st->uniform_bindings[i].num_components = k->unif[i].components;
		}
	}
	res->success = true;
	return true;
}

/* Never-real-compile variant of raw: portablegl calls this for the
 * colour-modulated textured mesh pair.  This v1 backend (precompiled Apple9
 * kernels in libagx, no on-device FE compile) already carries fixed texcol
 * xform/raster kernels, so resolve them through the same fixed table. */
bool pglc_compile_compute_real(const char *cs_src,
                                 struct pglc_program *res)
{
	return pglc_compile_compute_raw(cs_src, res);
}

void pglc_compile_set_cs_local_size(unsigned x, unsigned y)
{
	(void)x; (void)y;
}

void pglc_program_free(struct pglc_program *res)
{
	if (!res)
		return;
	for (int i = 0; i < PGLC_STAGE_COUNT; i++) {
		struct pglc_stage *st = &res->stage[i];
		free(st->code);
		free(st->uniform_bindings);
		memset(st, 0, sizeof(*st));
	}
	res->success = false;
}

static uint32_t pad_blob(uint32_t n)
{
	if (n < sizeof(g2d_pgl_program_blob_t))
		n = sizeof(g2d_pgl_program_blob_t);
	return (n + 3u) & ~3u;
}

uint32_t pglc_program_serialize(const struct pglc_program *main_prog,
					   const struct pglc_program *xform_prog,
					   const struct pglc_blob_opts *opts,
					   void *out, uint32_t cap)
{
	if (!main_prog || !opts)
		return 0;
	if (opts->geom_kind == 0) {
		const struct pglc_stage *cs =
			&main_prog->stage[PGLC_STAGE_COMPUTE];
		if (cs->code_words != 1 || !cs->code)
			return 0;
		const struct m4_fs_kernel *fk = find_fs_kernel_by_id(cs->code[0]);
		if (!fk)
			return 0;
		uint32_t total = pad_blob(sizeof(m4_pgl_blob_t));
		if (!out)
			return total;
		if (cap < total)
			return 0;
		memset(out, 0, total);
		m4_pgl_blob_t b;
		memset(&b, 0, sizeof(b));
		b.magic = M4_PROG_MAGIC;
		b.version = M4_PROG_VERSION;
		b.geom_kind = 0;
		b.xform_shader = fk->shader;
		b.raster_shader = fk->tex_mask;
		b.xform_unif_dwords = cs->uniform_blob_dwords;
		b.xform_unif_binding = 4;
		memcpy(b.xform_local, cs->local_size, sizeof(b.xform_local));
		memcpy(out, &b, sizeof(b));
		return total;
	}
	if (!xform_prog || opts->geom_kind > 4)
		return 0;
	const struct pglc_stage *rs = &main_prog->stage[PGLC_STAGE_COMPUTE];
	const struct pglc_stage *xs = &xform_prog->stage[PGLC_STAGE_COMPUTE];
	if (rs->code_words != 1 || !rs->code || xs->code_words != 1 || !xs->code)
		return 0;
	const struct m4_kernel *rk = find_kernel_by_id(rs->code[0]);
	const struct m4_kernel *xk = find_kernel_by_id(xs->code[0]);
	if (!rk || !xk)
		return 0;
	uint32_t total = pad_blob(sizeof(m4_pgl_blob_t));
	if (!out)
		return total;
	if (cap < total)
		return 0;
	memset(out, 0, total);
	m4_pgl_blob_t b;
	memset(&b, 0, sizeof(b));
	b.magic = M4_PROG_MAGIC;
	b.version = M4_PROG_VERSION;
	b.geom_kind = opts->geom_kind;
	b.geom_tpw = opts->geom_tpw;
	b.xform_shader = xk->shader;
	b.raster_shader = rk->shader;
	b.xform_unif_dwords = xs->uniform_blob_dwords;
	b.raster_unif_dwords = rs->uniform_blob_dwords;
	b.xform_unif_binding = xk->unif_binding;
	b.raster_unif_binding = rk->unif_binding;
	memcpy(b.xform_local, xs->local_size, sizeof(b.xform_local));
	memcpy(b.raster_local, rs->local_size, sizeof(b.raster_local));
	memcpy(out, &b, sizeof(b));
	return total;
}

uint32_t pglc_blob_format_version(void)
{
	return M4_PROG_VERSION;
}

bool pglc_tex_layout_2d(uint32_t w, uint32_t h, uint32_t cpp,
				   struct pglc_tex_layout *out)
{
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
					  struct pglc_tex_layout *out)
{
	if (last_level != 0)
		return false;
	return pglc_tex_layout_2d(w, h, cpp, out);
}

bool pglc_tex_sampler_cube_supported(void)
{
	return true;
}

void pglc_tex_store_2d(void *dst, const void *src,
				  uint32_t src_stride, uint32_t w, uint32_t h,
				  uint32_t cpp, const struct pglc_tex_layout *l)
{
	if (!dst || !src || !l)
		return;
	uint32_t row = w * cpp;
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;
	for (uint32_t y = 0; y < h; y++) {
		memcpy(d, s, row);
		d += l->stride;
		s += src_stride;
	}
}

bool pglc_tex_sampler_reads_raster(void)
{
	return true;
}
