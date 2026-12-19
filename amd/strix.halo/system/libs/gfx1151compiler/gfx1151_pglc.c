/*
 * gfx1151_pglc.c - portablegl <pglcompiler.h> backend for gfx1151.
 *
 * Compilation is precompiled-kernel matching over the GLSL source hashes in
 * gfx1151_kernels.h (fixed geometry kernels + fullscreen fragment shaders).
 * Every generated kernel uses the universal 512-byte pgl_karg_t ABI and a
 * uniform buffer laid out by the reflection table stored with the kernel.
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <pglcompiler.h>
#include <g2dclient/g2dclient.h>

#include "gfx1151_kernels.h"
#include "vk_gfx1151_kernels.h"

#define GFX1151_G2D_VERSION 1151u
#define GFX1151_BLOB_TRAILER_MAGIC 0x35313147u
#define GFX1151_BLOB_TRAILER_VER   2u
#define GFX1151_KARG_BYTES         512u

typedef struct {
	uint32_t rsrc1;
	uint32_t rsrc2;
	uint32_t rsrc3;
	uint32_t category;   /* 0 fullscreen, 1 raw */
} gfx1151_stage_meta_t;

typedef struct __attribute__((packed)) {
	uint32_t magic;
	uint32_t version;
	uint32_t main_rsrc1;
	uint32_t main_rsrc2;
	uint32_t main_rsrc3;
	uint32_t xform_rsrc1;
	uint32_t xform_rsrc2;
	uint32_t xform_rsrc3;
	uint32_t main_kind;
	uint32_t xform_kind;
	uint32_t karg_bytes;
	uint32_t main_local[3];
	uint32_t xform_local[3];
	uint32_t main_unif_span;
	uint32_t xform_unif_span;
} gfx1151_blob_trailer_t;

static uint32_t _version;

static uint64_t fnv1a64(const char* s) {
	uint64_t h = 14695981039346656037ULL;
	const unsigned char* p = (const unsigned char*)s;
	while(*p) {
		h ^= *p++;
		h *= 1099511628211ULL;
	}
	return h;
}

void pglc_set_version(int ver) {
	_version = (uint32_t)ver;
}

bool pglc_version_supported(uint32_t ver) {
	return ver == GFX1151_G2D_VERSION;
}

static void reset_program(struct pglc_program* res) {
	if(res)
		memset(res, 0, sizeof(*res));
}

void pglc_program_free(struct pglc_program* res) {
	if(!res)
		return;
	for(int i = 0; i < PGLC_STAGE_COUNT; i++) {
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
	if(res) {
		snprintf(res->log, sizeof(res->log), "%s", msg);
		res->success = false;
	}
	return false;
}

static const gfx1151_kernel_desc_t* find_kernel(const char* src) {
	uint64_t h = fnv1a64(src);
	for(size_t i = 0; i < GFX1151_KERNEL_COUNT; i++) {
		if(gfx1151_kernels[i].src_hash == h)
			return &gfx1151_kernels[i];
	}
	for(size_t i = 0; i < GFX1151_VK_KERNEL_COUNT; i++) {
		if(gfx1151_vk_kernels[i].src_hash == h)
			return &gfx1151_vk_kernels[i];
	}
	return NULL;
}

static bool build_from_kernel(const gfx1151_kernel_desc_t* k,
		struct pglc_program* res) {
	struct pglc_stage* st = &res->stage[PGLC_STAGE_COMPUTE];
	st->code = (uint32_t*)malloc((size_t)k->words * 4u);
	if(st->code == NULL)
		return fail_log(res, "gfx1151: out of memory");
	memcpy(st->code, k->code, (size_t)k->words * 4u);
	st->code_words = k->words;
	if(k->num_uniforms > 0) {
		st->uniform_bindings = (struct pglc_uniform_binding*)calloc(
				k->num_uniforms, sizeof(struct pglc_uniform_binding));
		if(st->uniform_bindings == NULL) {
			free(st->code); st->code = NULL;
			return fail_log(res, "gfx1151: out of memory");
		}
		memcpy(st->uniform_bindings, k->uniforms,
				(size_t)k->num_uniforms * sizeof(struct pglc_uniform_binding));
		st->num_uniform_bindings = k->num_uniforms;
	}
	st->uniform_blob_dwords = k->unif_span;
	st->local_size[0] = k->lx;
	st->local_size[1] = k->ly;
	st->local_size[2] = k->lz;
	gfx1151_stage_meta_t* meta = (gfx1151_stage_meta_t*)calloc(
			1u, sizeof(gfx1151_stage_meta_t));
	if(meta == NULL) {
		free(st->code); st->code = NULL;
		free(st->uniform_bindings); st->uniform_bindings = NULL;
		st->num_uniform_bindings = 0;
		return fail_log(res, "gfx1151: out of memory");
	}
	meta->rsrc1 = k->rsrc1;
	meta->rsrc2 = k->rsrc2;
	meta->rsrc3 = k->rsrc3;
	meta->category = k->category;
	st->backend = meta;
	res->success = true;
	return true;
}

bool pglc_compile_compute(const char* frag_src, struct pglc_program* res) {
	reset_program(res);
	if(!frag_src)
		return fail_log(res, "gfx1151: empty fragment source");
	const gfx1151_kernel_desc_t* k = find_kernel(frag_src);
	if(k == NULL)
		return fail_log(res, "gfx1151: shader is not precompiled");
	return build_from_kernel(k, res);
}

bool pglc_compile_compute_raw(const char* cs_src, struct pglc_program* res) {
	reset_program(res);
	if(!cs_src)
		return fail_log(res, "gfx1151: empty compute source");
	const gfx1151_kernel_desc_t* k = find_kernel(cs_src);
	if(k == NULL)
		return fail_log(res, "gfx1151: raw compute shader is not precompiled");
	return build_from_kernel(k, res);
}

bool pglc_compile_glsl(const char *vert_src, const char *frag_src,
                       struct pglc_program *res) {
	(void)vert_src; (void)frag_src;
	reset_program(res);
	return fail_log(res, "gfx1151: GLSL graphics pipeline is not supported");
}

void pglc_compile_set_cs_local_size(unsigned x, unsigned y) {
	(void)x; (void)y;
}

uint32_t pglc_blob_format_version(void) {
	return G2D_PGL_PROGRAM_VERSION;
}

uint32_t pglc_program_serialize(const struct pglc_program *main_prog,
                                const struct pglc_program *xform_prog,
                                const struct pglc_blob_opts *opts,
                                void *out, uint32_t cap) {
	if(!main_prog)
		return 0;
	const struct pglc_stage* cs = &main_prog->stage[PGLC_STAGE_COMPUTE];
	const gfx1151_stage_meta_t* mm =
			(const gfx1151_stage_meta_t*)cs->backend;
	if(cs->code == NULL || cs->code_words == 0 || mm == NULL)
		return 0;
	if(main_prog->stage[PGLC_STAGE_VERTEX].code_words ||
			main_prog->stage[PGLC_STAGE_FRAGMENT].code_words ||
			main_prog->stage[PGLC_STAGE_COORD].code_words)
		return 0;
	const struct pglc_stage* xs = NULL;
	const gfx1151_stage_meta_t* xm = NULL;
	if(xform_prog && xform_prog->stage[PGLC_STAGE_COMPUTE].code_words) {
		xs = &xform_prog->stage[PGLC_STAGE_COMPUTE];
		xm = (const gfx1151_stage_meta_t*)xs->backend;
		if(xs->code == NULL || xm == NULL)
			return 0;
	}
	uint64_t main_bytes = (uint64_t)cs->code_words * 4ULL;
	uint64_t xform_bytes = xs ? (uint64_t)xs->code_words * 4ULL : 0ULL;
	uint64_t payload = main_bytes + xform_bytes + sizeof(gfx1151_blob_trailer_t);
	uint64_t total = (uint64_t)sizeof(g2d_pgl_program_blob_t) + payload;
	if(total > 0xffffffffULL)
		return 0;
	if(out == NULL)
		return (uint32_t)total;
	if(cap < (uint32_t)total)
		return 0;
	uint8_t* base = (uint8_t*)out;
	g2d_pgl_program_blob_t hdr;
	memset(&hdr, 0, sizeof(hdr));
	hdr.magic = G2D_PGL_PROGRAM_MAGIC;
	hdr.version = G2D_PGL_PROGRAM_VERSION;
	hdr.cs_qpu_words = cs->code_words;
	hdr.cs_num_uniforms = 0u;
	hdr.cs_local_size[0] = cs->local_size[0] ? cs->local_size[0] : mm->category ? 1u : 64u;
	hdr.cs_local_size[1] = cs->local_size[1] ? cs->local_size[1] : 1u;
	hdr.cs_local_size[2] = cs->local_size[2] ? cs->local_size[2] : 1u;
	hdr.cs_threads = 32u;
	hdr.cs_single_seg = 1u;
	hdr.cs_is_geom = (opts && opts->geom_kind) ? (uint8_t)opts->geom_kind : 0u;
	hdr.cs_geom_tpw = (opts && opts->geom_kind) ? (uint16_t)opts->geom_tpw : 0u;
	if(opts && (opts->geom_kind == 5u || opts->geom_kind == 6u)) {
		hdr.cs2_vout_stride = opts->vout_stride;
		hdr.vk_attr_stride = opts->attr_stride;
	}
	if(xs) {
		hdr.cs2_qpu_words = xs->code_words;
		hdr.cs2_num_uniforms = 0u;
		hdr.cs2_local_size[0] = xs->local_size[0] ? xs->local_size[0] : 8u;
		hdr.cs2_local_size[1] = xs->local_size[1] ? xs->local_size[1] : 8u;
		hdr.cs2_local_size[2] = xs->local_size[2] ? xs->local_size[2] : 1u;
		hdr.cs2_uniform_blob_dwords = xs->uniform_blob_dwords;
		hdr.cs2_threads = 32u;
		hdr.cs2_single_seg = 1u;
	}
	hdr.payload_bytes = (uint32_t)payload;
	memcpy(base, &hdr, sizeof(hdr));
	uint8_t* p = base + sizeof(hdr);
	memcpy(p, cs->code, (size_t)main_bytes);
	p += main_bytes;
	if(xs) {
		memcpy(p, xs->code, (size_t)xform_bytes);
		p += xform_bytes;
	}
	gfx1151_blob_trailer_t tr;
	memset(&tr, 0, sizeof(tr));
	tr.magic = GFX1151_BLOB_TRAILER_MAGIC;
	tr.version = GFX1151_BLOB_TRAILER_VER;
	tr.main_rsrc1 = mm->rsrc1;
	tr.main_rsrc2 = mm->rsrc2;
	tr.main_rsrc3 = mm->rsrc3;
	tr.main_kind = mm->category;
	tr.karg_bytes = GFX1151_KARG_BYTES;
	tr.main_local[0] = hdr.cs_local_size[0];
	tr.main_local[1] = hdr.cs_local_size[1];
	tr.main_local[2] = hdr.cs_local_size[2];
	tr.main_unif_span = cs->uniform_blob_dwords;
	if(xs && xm) {
		tr.xform_rsrc1 = xm->rsrc1;
		tr.xform_rsrc2 = xm->rsrc2;
		tr.xform_rsrc3 = xm->rsrc3;
		tr.xform_kind = xm->category;
		tr.xform_local[0] = hdr.cs2_local_size[0];
		tr.xform_local[1] = hdr.cs2_local_size[1];
		tr.xform_local[2] = hdr.cs2_local_size[2];
		tr.xform_unif_span = xs->uniform_blob_dwords;
	}
	memcpy(p, &tr, sizeof(tr));
	return (uint32_t)total;
}

bool pglc_tex_layout_2d(uint32_t w, uint32_t h, uint32_t cpp,
                        struct pglc_tex_layout *out) {
	if(!out || w == 0 || h == 0 || cpp == 0)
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
                               struct pglc_tex_layout *out) {
	if(last_level != 0)
		return false;
	return pglc_tex_layout_2d(w, h, cpp, out);
}

bool pglc_tex_sampler_cube_supported(void) {
	return true;
}

void pglc_tex_store_2d(void *dst, const void *src, uint32_t src_stride,
                       uint32_t w, uint32_t h, uint32_t cpp,
                       const struct pglc_tex_layout *l) {
	if(!dst || !src || !l)
		return;
	uint32_t row_bytes = w * cpp;
	uint8_t* d = (uint8_t*)dst;
	const uint8_t* s = (const uint8_t*)src;
	for(uint32_t y = 0; y < h; y++) {
		memcpy(d, s, row_bytes);
		d += l->stride;
		s += src_stride;
	}
}

bool pglc_tex_sampler_reads_raster(void) {
	return true;
}
