/*
 * m4_pglc.c - Apple M4 (T8132/G16G) pglcompiler backend.
 *
 * portablegl's geometry kernels are a fixed set of GLSL texts from
 * <geom_raster_cs.h>.  They are precompiled offline to Apple9 compute
 * binaries embedded in libagx; this backend maps an exact source match to the
 * matching precompiled kernel id and exposes its uniform layout (blob v1).
 *
 * Any other compute source (the Vulkan GPU backend's generated kernels) is
 * compiled for real through the FE + Apple9 engine (libs/agxcompiler) and
 * serialized as a VERSION 2 blob carrying the actual shader packages the
 * daemon registers via agx_shader_register.  Sources outside the Apple9
 * subset (shared memory, barriers, textures, ...) are declined by the
 * compiler, so the caller keeps its CPU path.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <pglcompiler.h>
#include <geom_raster_cs.h>
#include <g2dclient/g2dclient.h>
#include <m4_pgl.h>
#include "m4_fs_kernels_gen.h"
#include "m4_pglc.h"
#include "m4_blob.h"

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
	{ "uScissor", 7, 4 },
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
	M4_KERNEL(geom_raster_texcol_cs_glsl, M4_PGL_SHADER_RASTER_TEXCOL, 16, 16, 4, 11, raster_texcol_unif),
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

static const struct m4_fs_kernel* find_fs_kernel_by_name(const char *name)
{
	for (unsigned i = 0; i < M4_FS_KERNEL_COUNT; i++)
		if (strcmp(m4_fs_kernels[i].name, name) == 0)
			return &m4_fs_kernels[i];
	return NULL;
}

/* Vulkan fullscreen (geom_kind 0) kernels whose generated GLSL is the exact
 * twin of a precompiled static FS kernel.  gpu_build_fs hands the transpiled
 * text to pglc_compile_compute_raw; an exact FNV-1a match here routes it onto
 * the same AGX_FS binary and v1 PGL blob the OpenGL apps dispatch through
 * bsp_g3d_draw_fs (agx_dispatch_batch) instead of a dynamic compile + CL
 * dispatch.  The uniform list renames the Vulkan transpiler's flattened
 * Params-UBO members to the static kernel's dwords so gpu_device's
 * gfx_pack_flat fills iResolution (20..22) and iTime (23) unchanged; dword 0
 * and the texture metadata (4..19) are rewritten daemon-side.  Keyed by the
 * exact generated text: any spirv_to_glsl.c change moves the hash and falls
 * back to the dynamic compile, never to a mismatched binary. */
static const struct m4_fs_unif tuner_vk_unif[] = {
	{ "u0_0_m0", 20u, 3u },   /* Params.uResolution -> iResolution */
	{ "u0_0_m1", 23u, 1u },   /* Params.uTime       -> iTime       */
};

struct m4_fs_vk_kernel {
	uint64_t src_hash;        /* FNV-1a of the generated fullscreen GLSL */
	const char *name;         /* static entry in m4_fs_kernels           */
	const struct m4_fs_unif *unif;
	uint32_t nunif;
};

static const struct m4_fs_vk_kernel m4_fs_vk_kernels[] = {
	/* vktuner kTunerFs (tools/shader.py optimize + 32/30 budget) */
	{ 0x92871a8c8df56318ULL, "tuner", tuner_vk_unif, ARRAY_SIZE(tuner_vk_unif) },
};

static const struct m4_fs_vk_kernel* find_fs_vk_kernel_by_hash(uint64_t hash)
{
	for (unsigned i = 0; i < ARRAY_SIZE(m4_fs_vk_kernels); i++)
		if (m4_fs_vk_kernels[i].src_hash == hash)
			return &m4_fs_vk_kernels[i];
	return NULL;
}

static bool fill_fs_stage_unif(const struct m4_fs_kernel *k,
			       const struct m4_fs_unif *unif, uint32_t nunif,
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
	if (nunif) {
		st->uniform_bindings = (struct pglc_uniform_binding *)calloc(
			nunif, sizeof(struct pglc_uniform_binding));
		if (!st->uniform_bindings) {
			free(st->code);
			memset(st, 0, sizeof(*st));
			snprintf(log, logsz, "m4pglc: out of memory");
			return false;
		}
		st->num_uniform_bindings = nunif;
		for (uint32_t i = 0; i < nunif; i++) {
			strncpy(st->uniform_bindings[i].name, unif[i].name,
				PGLC_MAX_UNIF_NAME - 1);
			st->uniform_bindings[i].dword_offset = unif[i].offset;
			st->uniform_bindings[i].num_components = unif[i].components;
		}
	}
	return true;
}

static bool fill_fs_stage(const struct m4_fs_kernel *k,
			  struct pglc_stage *st, char *log, size_t logsz)
{
	return fill_fs_stage_unif(k, k->unif, k->nunif, st, log, logsz);
}

/* ---- real FE + Apple9 compile (blob v2) ----------------------------------
 * A compiled stage owns its shader package through stage->backend; the
 * neutral stage->code aliases the raw binary so code_words != 0 gates work
 * unchanged.  The packaged main is the per-thread code at offset 0 plus the
 * minimal per-threadgroup preamble at code_entry (the launch branch targets
 * it; without it the firmware preamble phase runs per-thread code with
 * invalid thread IDs and never retires - device-proven on the kuda path). */
struct m4_real_stage {
	struct m4_pglc_shader sh;
	uint8_t *main;
	uint32_t main_size;
	uint32_t code_entry;
	uint8_t *launch;
	uint32_t launch_size;
};

static void m4_real_stage_free(struct m4_real_stage *rs)
{
	if (!rs)
		return;
	free(rs->main);
	free(rs->launch);
	m4_pglc_shader_free(&rs->sh);
	free(rs);
}

static bool m4_real_compile(const char *src, struct pglc_stage *st,
			    char *log, size_t logsz)
{
	struct m4_real_stage *rs = (struct m4_real_stage *)calloc(1, sizeof(*rs));
	if (!rs) {
		snprintf(log, logsz, "m4pglc: out of memory");
		return false;
	}
	/* Vulkan GPU route: params ride the SSBO dword path (params_as_ssbo),
	 * since Apple9 indexes a UBO argument in vec4 units but the compiler
	 * emits a dword index. Binding 3 still maps to AGX_PARAMS_VA. */
	if (!m4_pglc_compile_compute(src, 310, true, true, &rs->sh, log, logsz)) {
		free(rs);
		return false;
	}
	const struct agx_apple9_compute_profile *p = &rs->sh.profile;
	uint32_t rc = p->resource_binding_count;
	uint32_t lanes = p->local_size[0] * p->local_size[1] * p->local_size[2];
	size_t lsz = m4_blob_launch_size(rc);
	const char *why = NULL;
	if (p->variable_local_size)
		why = "variable local size";
	else if (rc == 0 || rc > 7)
		why = "resource count out of dynamic launch range";
	else if (lanes == 0 || lanes > 1024)
		why = "local size out of range";
	else if (lsz == 0 || lsz > 256)
		why = "launch blob over the 256B dynamic slot";
	else if (rs->sh.uniform_blob_dwords > 64)
		why = "params UBO over the 256B page";
	else if (p->required_threadgroup_memory_bytes != 0)
		why = "threadgroup memory unsupported";
	if (!why) {
		uint32_t seen = 0;
		for (uint32_t i = 0; i < rc; i++) {
			uint32_t b = p->resource_binding[i];
			if (b >= 8 || (seen & (1u << b))) {
				why = "resource binding out of range/duplicate";
				break;
			}
			seen |= 1u << b;
			if (p->resource_kind[i] == AGX_APPLE9_COMPUTE_RESOURCE_UBO) {
				if (b != 3) {
					why = "UBO outside the params binding";
					break;
				}
			}
			/* An SSBO at binding 3 is the params page (dword-indexed
			 * params route); the real buffer SSBOs occupy 0..nssbo-1
			 * and are validated by m4_v2_ssbo_set below. */
		}
	}
	if (!why && (rs->sh.main_size < 4u ||
		     memcmp(rs->sh.binary + rs->sh.main_offset +
			    rs->sh.main_size - 4u, "\x0e\x00\x00\x00", 4) != 0))
		why = "main does not end in STOP";
	if (why) {
		snprintf(log + strlen(log), logsz - strlen(log),
			 "m4pglc: %s\n", why);
		m4_real_stage_free(rs);
		return false;
	}

	size_t pre_n = 0;
	uint8_t *pre = m4_blob_preamble(rc, &pre_n);
	/* The launch's per-thread frame field (body bytes 23-24, 16-bit LE)
	 * must cover both the atomic-return frame and the register-spill
	 * scratch frame: with an undersized frame the SAVE/FILL scratch
	 * aliases and corrupts results (device-verified spilling probe), and
	 * the heavy-spill raymarch raster wedged the kllm dispatch (stamp
	 * stuck, kind-7 scene timeout). Declare the larger of the two. */
	uint32_t frame_size = rs->sh.profile.atomic_frame_size;
	if (rs->sh.profile.scratch_size > frame_size)
		frame_size = rs->sh.profile.scratch_size;
	rs->launch = m4_blob_launch(rc, 0, (uint16_t)frame_size, &lsz);
	rs->main = (uint8_t *)malloc(rs->sh.main_size + pre_n);
	if (!pre || !rs->launch || !rs->main ||
	    pre_n != M4_BLOB_PREAMBLE_BYTES) {
		free(pre);
		snprintf(log + strlen(log), logsz - strlen(log),
			 "m4pglc: launch/preamble synthesis failed\n");
		m4_real_stage_free(rs);
		return false;
	}
	memcpy(rs->main, rs->sh.binary + rs->sh.main_offset, rs->sh.main_size);
	memcpy(rs->main + rs->sh.main_size, pre, pre_n);
	free(pre);
	rs->main_size = rs->sh.main_size + (uint32_t)pre_n;
	rs->code_entry = rs->sh.main_size;
	rs->launch_size = (uint32_t)lsz;

	st->code = (uint32_t *)rs->sh.binary;
	st->code_words = (rs->sh.binary_size + 3u) / 4u;
	for (int i = 0; i < 3; i++)
		st->local_size[i] = p->local_size[i];
	st->uniform_blob_dwords = rs->sh.uniform_blob_dwords;
	if (rs->sh.num_uniforms) {
		st->uniform_bindings = (struct pglc_uniform_binding *)calloc(
			rs->sh.num_uniforms, sizeof(struct pglc_uniform_binding));
		if (!st->uniform_bindings) {
			snprintf(log, logsz, "m4pglc: out of memory");
			m4_real_stage_free(rs);
			memset(st, 0, sizeof(*st));
			return false;
		}
		st->num_uniform_bindings = rs->sh.num_uniforms;
		for (uint32_t i = 0; i < rs->sh.num_uniforms; i++) {
			strncpy(st->uniform_bindings[i].name, rs->sh.uniforms[i].name,
				PGLC_MAX_UNIF_NAME - 1);
			st->uniform_bindings[i].dword_offset =
				rs->sh.uniforms[i].dword_offset;
			st->uniform_bindings[i].num_components =
				rs->sh.uniforms[i].num_components;
		}
	}
	st->backend = rs;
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
		/* Vulkan fullscreen kernel that twins a precompiled static FS:
		 * serve the static stage (backend NULL, one code word) so the
		 * serializer emits the v1 PGL blob. */
		const struct m4_fs_vk_kernel *vk =
			find_fs_vk_kernel_by_hash(fs_src_hash(cs_src));
		const struct m4_fs_kernel *fk =
			vk ? find_fs_kernel_by_name(vk->name) : NULL;
		if (fk && fill_fs_stage_unif(fk, vk->unif, vk->nunif,
					     &res->stage[PGLC_STAGE_COMPUTE],
					     res->log, sizeof(res->log))) {
			res->success = true;
			return true;
		}
		/* Not a fixed kernel: compile it for real (Vulkan GPU route). */
		if (!m4_real_compile(cs_src, &res->stage[PGLC_STAGE_COMPUTE],
				     res->log, sizeof(res->log)))
			return false;
		res->success = true;
		return true;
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

/* Always compile for real (dynamic v2 route), bypassing the fixed-kernel
 * strcmp lookup.  Used by the GLES colour-modulated textured (imgui) pair so
 * it rides the same proven real-compiled dispatch as Vulkan instead of the
 * stale static vendored blobs. */
bool pglc_compile_compute_real(const char *cs_src, struct pglc_program *res)
{
	if (!res)
		return false;
	memset(res, 0, sizeof(*res));
	if (!cs_src) {
		snprintf(res->log, sizeof(res->log),
			 "m4pglc: compute source is required");
		return false;
	}
	if (!m4_real_compile(cs_src, &res->stage[PGLC_STAGE_COMPUTE],
			     res->log, sizeof(res->log)))
		return false;
	res->success = true;
	return true;
}

/* pglc_compile_set_cs_local_size lives in the shared frontend
 * (pglcompiler_frontend.cpp), merged into this archive by the Makefile. */

void pglc_program_free(struct pglc_program *res)
{
	if (!res)
		return;
	for (int i = 0; i < PGLC_STAGE_COUNT; i++) {
		struct pglc_stage *st = &res->stage[i];
		if (st->backend) {
			/* real compile: the package owns the binary st->code aliases */
			m4_real_stage_free((struct m4_real_stage *)st->backend);
		} else {
			free(st->code);
		}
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

/* ---- VERSION 2 serialization (real compiled packages) -------------------- */

static uint32_t pad4(uint32_t n)
{
	return (n + 3u) & ~3u;
}

/* The geom kind-5 kernels bind a fixed SSBO set (xform: 0=vout 1=attr;
 * raster: 0=fb 1=vout, 2=depth OPTIONAL) plus the params SSBO at 3
 * (dword-indexed params route), and optionally extra buffer SSBOs at
 * bindings 4..7 (soft-texture raster).  The depth binding is optional
 * because the compiler's buffer map only records ACCESSED bindings: a
 * no-depth raster (imgui texcol) declares depth[] but never reads it, so
 * NIR drops it and the profile carries only {0,1,4}.  Validate the profile
 * against that contract so a mis-bound kernel is declined here rather than
 * corrupting memory on the GPU. */
static bool m4_v2_ssbo_set(const struct m4_real_stage *rs, uint32_t nssbo)
{
	const struct agx_apple9_compute_profile *p = &rs->sh.profile;
	uint32_t seen = 0;
	for (uint32_t i = 0; i < p->resource_binding_count; i++) {
		uint32_t b = p->resource_binding[i];
		if (b == 3 || p->resource_kind[i] == AGX_APPLE9_COMPUTE_RESOURCE_UBO)
			continue;   /* params page at binding 3, not a buffer SSBO */
		if (b >= 8)
			return false;
		if (b < nssbo) {
			if (seen & (1u << b))
				return false;
			seen |= 1u << b;
		}
		/* bindings 4..7: extra buffer SSBOs (soft textures); uniqueness
		 * is enforced by m4_real_compile */
	}
	/* fb + vout are mandatory; depth (bit 2) may be absent when the
	 * kernel never accesses it (see the comment above). */
	return (seen & 3u) == 3u && (seen & ~7u) == 0u;
}

static void m4_v2_fill_kernel(m4_pgl_kernel2_t *k, const struct m4_real_stage *rs,
			      uint32_t off, uint32_t *payload_off)
{
	const struct agx_apple9_compute_profile *p = &rs->sh.profile;
	memset(k, 0, sizeof(*k));
	k->main_size = rs->main_size;
	k->code_entry = rs->code_entry;
	k->launch_size = rs->launch_size;
	k->unif_dwords = rs->sh.uniform_blob_dwords;
	for (int i = 0; i < 3; i++)
		k->local[i] = p->local_size[i];
	k->resource_count = p->resource_binding_count;
	for (uint32_t i = 0; i < p->resource_binding_count; i++) {
		k->resource_binding[i] = p->resource_binding[i];
		k->resource_kind[i] = (uint32_t)p->resource_kind[i];
	}
	k->main_off = off + *payload_off;
	*payload_off += pad4(rs->main_size);
	k->launch_off = off + *payload_off;
	*payload_off += pad4(rs->launch_size);
}

/* x = xform package (NULL for a plain compute program), r = raster/compute
 * package.  Layout: blob2 header, then each kernel's main and launch payloads
 * (4-byte padded) at the offsets recorded in the header. */
static uint32_t m4_serialize_v2(const struct m4_real_stage *x,
				const struct m4_real_stage *r,
				const struct pglc_blob_opts *opts,
				uint32_t reserved,
				void *out, uint32_t cap)
{
	uint32_t nk = x ? 2u : 1u;
	uint32_t off = (uint32_t)sizeof(m4_pgl_blob2_t);
	uint32_t total = off;
	total += pad4(r->main_size) + pad4(r->launch_size);
	if (x)
		total += pad4(x->main_size) + pad4(x->launch_size);
	if (!out)
		return total;
	if (cap < total)
		return 0;
	memset(out, 0, total);
	m4_pgl_blob2_t b;
	memset(&b, 0, sizeof(b));
	b.hdr.magic = M4_PROG_MAGIC;
	b.hdr.version = M4_PROG_VERSION2;
	b.hdr.geom_kind = opts->geom_kind;
	b.hdr.geom_tpw = opts->geom_tpw;
	b.nkernels = nk;
	b.reserved = reserved;
	if (x) {
		b.vout_stride = opts->vout_stride;
		b.attr_stride = opts->attr_stride;
		b.hdr.xform_unif_dwords = x->sh.uniform_blob_dwords;
		b.hdr.raster_unif_dwords = r->sh.uniform_blob_dwords;
		memcpy(b.hdr.xform_local, x->sh.profile.local_size,
		       sizeof(b.hdr.xform_local));
		memcpy(b.hdr.raster_local, r->sh.profile.local_size,
		       sizeof(b.hdr.raster_local));
	} else {
		b.hdr.xform_unif_dwords = r->sh.uniform_blob_dwords;
		memcpy(b.hdr.xform_local, r->sh.profile.local_size,
		       sizeof(b.hdr.xform_local));
	}
	uint32_t poff = 0;
	if (x) {
		m4_v2_fill_kernel(&b.kern[0], x, off, &poff);
		m4_v2_fill_kernel(&b.kern[1], r, off, &poff);
	} else {
		m4_v2_fill_kernel(&b.kern[0], r, off, &poff);
	}
	memcpy(out, &b, sizeof(b));
	uint8_t *dst = (uint8_t *)out;
	if (x) {
		memcpy(dst + b.kern[0].main_off, x->main, x->main_size);
		memcpy(dst + b.kern[0].launch_off, x->launch, x->launch_size);
		memcpy(dst + b.kern[1].main_off, r->main, r->main_size);
		memcpy(dst + b.kern[1].launch_off, r->launch, r->launch_size);
	} else {
		memcpy(dst + b.kern[0].main_off, r->main, r->main_size);
		memcpy(dst + b.kern[0].launch_off, r->launch, r->launch_size);
	}
	return total;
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
		if (!cs->code || cs->code_words == 0)
			return 0;
		if (cs->backend) {
			/* real compute program (Vulkan CL route): v2, one kernel */
			return m4_serialize_v2(NULL,
				(const struct m4_real_stage *)cs->backend,
				opts, 0xffffffffu, out, cap);
		}
		if (cs->code_words != 1)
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
	if (opts->geom_kind == 5 || opts->geom_kind == 6 ||
	    opts->geom_kind == 7 || opts->geom_kind == 8) {
		/* Vulkan user-shader geom pair: BOTH stages must be real
		 * compiles (the fixed lookup kernels cannot express the
		 * per-pipeline varying layout). */
		if (!xform_prog)
			return 0;
		const struct pglc_stage *rs = &main_prog->stage[PGLC_STAGE_COMPUTE];
		const struct pglc_stage *xs = &xform_prog->stage[PGLC_STAGE_COMPUTE];
		if (!rs->backend || !xs->backend)
			return 0;
		const struct m4_real_stage *x = (const struct m4_real_stage *)xs->backend;
		const struct m4_real_stage *r = (const struct m4_real_stage *)rs->backend;
		/* stream strides: vout record >= the 8-float harness header and
		 * <= 32 floats; attr stream <= 64 floats (16 vec4 locations). */
		if (opts->vout_stride < 8u || opts->vout_stride > 32u ||
		    opts->attr_stride == 0 || opts->attr_stride > 64u)
			return 0;
		/* xform is 8x8x1 in every raster shape. */
		if (x->sh.profile.local_size[0] != 8 ||
		    x->sh.profile.local_size[1] != 8 ||
		    x->sh.profile.local_size[2] != 1)
			return 0;
		uint32_t reserved = 0xffffffffu;
		if (opts->geom_kind == 5) {
			/* kind 5: raster is either the lane-per-triangle 16x16
			 * (tpw 256) or the cooperative 8x8 (tpw 0) shape, or the
			 * cooperative 16x16 one-workgroup-per-triangle (tpw 0)
			 * shape used by the GLES imgui texcol raster. */
			if (!((opts->geom_tpw == 256u &&
			       r->sh.profile.local_size[0] == 16 &&
			       r->sh.profile.local_size[1] == 16 &&
			       r->sh.profile.local_size[2] == 1) ||
			      (opts->geom_tpw == 0u &&
			       r->sh.profile.local_size[0] == 8 &&
			       r->sh.profile.local_size[1] == 8 &&
			       r->sh.profile.local_size[2] == 1) ||
			      (opts->geom_tpw == 0u &&
			       r->sh.profile.local_size[0] == 16 &&
			       r->sh.profile.local_size[1] == 16 &&
			       r->sh.profile.local_size[2] == 1)))
				return 0;
		} else if (opts->geom_kind == 6) {
			/* kind 6 (ordered depth/colour passes): raster is the
			 * 16x16 lane-per-triangle shape (tpw 256); record the
			 * dword offset of its uPass uniform so the daemon can
			 * patch the per-pass selector. */
			if (opts->geom_tpw != 256u ||
			    r->sh.profile.local_size[0] != 16 ||
			    r->sh.profile.local_size[1] != 16 ||
			    r->sh.profile.local_size[2] != 1)
				return 0;
			for (uint32_t i = 0; i < r->sh.num_uniforms; i++) {
				if (strcmp(r->sh.uniforms[i].name, "uPass") == 0) {
					reserved = r->sh.uniforms[i].dword_offset;
					break;
				}
			}
			if (reserved >= r->sh.uniform_blob_dwords)
				return 0;
		} else if (opts->geom_kind == 7u) {
			/* kind 7 (pixel-ordered, two-pass tiled binning): raster
			 * is 16x16; geom_tpw 0 marks the pixel-grid colour pass,
			 * tpw 2/4 the block-per-lane pass (each lane owns a
			 * tpw x tpw pixel block; the daemon derives its tile grid
			 * from the same field).
			 * Record the uPass dword offset so the daemon can dispatch
			 * the bin pass (0) and the colour pass (1) separately.  The
			 * GLES scatter kernel carries a uScatter marker right after
			 * uPass (the daemon gates its triangle-grid bin pass on that
			 * layout); enforce it here so the count-based gate is sound.
			 * Older gather-only builds (uPass last) and the Vulkan kernel
			 * (uDispatchOffset after uPass) keep the legacy pixel-grid
			 * bin pass. */
			if ((opts->geom_tpw != 0u && opts->geom_tpw != 2u &&
			     opts->geom_tpw != 4u) ||
			    r->sh.profile.local_size[0] != 16 ||
			    r->sh.profile.local_size[1] != 16 ||
			    r->sh.profile.local_size[2] != 1)
				return 0;
			uint32_t scatter_off = 0xffffffffu;
			for (uint32_t i = 0; i < r->sh.num_uniforms; i++) {
				if (strcmp(r->sh.uniforms[i].name, "uPass") == 0)
					reserved = r->sh.uniforms[i].dword_offset;
				else if (strcmp(r->sh.uniforms[i].name, "uScatter") == 0)
					scatter_off = r->sh.uniforms[i].dword_offset;
			}
			if (reserved >= r->sh.uniform_blob_dwords)
				return 0;
			if (scatter_off != 0xffffffffu &&
			    scatter_off != reserved + 1u)
				return 0;
		} else {
			/* kind 8 (race-free two-pass colour tile): raster is the
			 * cooperative 8x8 one-workgroup-per-triangle shape (tpw 0).
			 * Record uPass so the daemon dispatches the packed-key pass
			 * (0) and the unique-winner colour pass (1); require uBands
			 * immediately after uPass (reserved+1) so the daemon can
			 * patch the row-band count it derives from gy. */
			if (opts->geom_tpw != 0u ||
			    r->sh.profile.local_size[0] != 8 ||
			    r->sh.profile.local_size[1] != 8 ||
			    r->sh.profile.local_size[2] != 1)
				return 0;
			uint32_t bands_off = 0xffffffffu;
			for (uint32_t i = 0; i < r->sh.num_uniforms; i++) {
				if (strcmp(r->sh.uniforms[i].name, "uPass") == 0)
					reserved = r->sh.uniforms[i].dword_offset;
				else if (strcmp(r->sh.uniforms[i].name, "uBands") == 0)
					bands_off = r->sh.uniforms[i].dword_offset;
			}
			if (reserved >= r->sh.uniform_blob_dwords)
				return 0;
			if (bands_off != reserved + 1u)
				return 0;
		}
		if (!m4_v2_ssbo_set(x, 2) || !m4_v2_ssbo_set(r, 3))
			return 0;
		return m4_serialize_v2(x, r, opts, reserved, out, cap);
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
	return M4_PROG_VERSION2;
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
