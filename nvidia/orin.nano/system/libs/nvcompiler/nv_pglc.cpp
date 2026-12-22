/*
 * nv_pglc.cpp - the GA10B (Orin Nano / sm_87) implementation of the
 * backend-neutral pglcompiler.h contract (compile half).
 *
 * Two routes fill pglc_stage[PGLC_STAGE_COMPUTE]:
 *   - the fixed geom_raster_cs.h geometry texts map onto kernels precompiled
 *     with nvcc and embedded in the driver (libs/ga10b/kernels): an exact text
 *     match returns the twin's GA10B_PGL_K_* id plus its uniform layout (the
 *     same substitute-by-text scheme the Adreno back end uses).  This is the
 *     fast, verified path the tile rasterizer runs.
 *   - everything else is compiled on device: the shared GLSL->NIR frontend
 *     (pglcompiler_frontend.h) produces linked compute NIR, nv_backend.c lowers
 *     it to sm_87 SASS, and nv_cubin.c wraps the SASS + launch metadata into a
 *     cubin the ga10b_dev module loader consumes.  The SASS lives in
 *     pglc_stage.code; the cubin + metadata in the nv_pglc_stage snapshot.
 *
 * ROUTES: GA10B has no graphics-pipeline port here, so pglc_compile_glsl()
 * declines (portablegl keeps that program on its CPU rasterizer or routes it to
 * a compute kernel); both compute entries compile.
 *
 * WHY C++: this TU is C++ only because the frontend header pulls nir.h and we
 * build it with the same flags as the frontend; the SASS encoder / cubin
 * synthesizer are plain C behind nv_backend.h / nv_cubin.h.  Everything
 * exported is extern "C".
 *
 * Machine library: machines/nvidia/orin.nano/system/libs/nvcompiler, built by
 * gles/Makefile through PGL_G3D_COMPILER_DIR into libpglcompiler_be.a.
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pglcompiler.h"
#include "pglcompiler_frontend.h"
#include "compiler/nir/nir_builder.h"
#include "nv_backend.h"
#include "nv_cubin.h"
#include "nv_pglc.h"
#include <geom_raster_cs.h>
#include <ga10b/ga10b_pgl.h>

/* ---------------------------------------------------------------------------
 * Version gate
 * ------------------------------------------------------------------------- */
extern "C" void
pglc_set_version(int ver)
{
   (void)ver;
}

extern "C" bool
pglc_version_supported(uint32_t ver)
{
   return ver == GA10B_PGL_VERSION;
}

/* ---------------------------------------------------------------------------
 * Precompiled geometry twins (fast path)
 * ------------------------------------------------------------------------- */
struct nv_unif {
   const char* name;
   uint32_t dword_offset;
   uint32_t num_components;
};

struct nv_kernel {
   const char* glsl;
   uint32_t id;
   uint32_t local_size[3];
   uint32_t unif_dwords;
   const struct nv_unif* unif;
   uint32_t num_unif;
};

static const struct nv_unif xform_color_unif[] = {
   { "uMVP",        GA10B_PGL_XF_MVP,         16 },
   { "uViewportWH", GA10B_PGL_XF_VIEWPORT_WH, 2 },
   { "uVertCount",  GA10B_PGL_XF_VERT_COUNT,  1 },
   { "uColAlpha",   GA10B_PGL_XF_COL_ALPHA,   1 },
};
static const struct nv_unif xform_tex_unif[] = {
   { "uMVP",        GA10B_PGL_XF_MVP,         16 },
   { "uViewportWH", GA10B_PGL_XF_VIEWPORT_WH, 2 },
   { "uVertCount",  GA10B_PGL_XF_VERT_COUNT,  1 },
};
static const struct nv_unif xform_lit_unif[] = {
   { "uMVP",        GA10B_PGL_XL_MVP,         16 },
   { "uModelView",  GA10B_PGL_XL_MODELVIEW,   16 },
   { "uNormalMat",  GA10B_PGL_XL_NORMALMAT,   16 },
   { "uMaterial",   GA10B_PGL_XL_MATERIAL,    4 },
   { "uLightEye",   GA10B_PGL_XL_LIGHT_EYE,   4 },
   { "uShade",      GA10B_PGL_XL_SHADE,       4 },
   { "uViewportWH", GA10B_PGL_XL_VIEWPORT_WH, 2 },
   { "uVertCount",  GA10B_PGL_XL_VERT_COUNT,  1 },
};
static const struct nv_unif xform_inst_unif[] = {
   { "uLightEye",   GA10B_PGL_XI_LIGHT_EYE,   4 },
   { "uShade",      GA10B_PGL_XI_SHADE,       4 },
   { "uViewportWH", GA10B_PGL_XI_VIEWPORT_WH, 2 },
   { "uVertCount",  GA10B_PGL_XI_VERT_COUNT,  1 },
};
static const struct nv_unif raster_unif[] = {
   { "uViewportWH", GA10B_PGL_RS_VIEWPORT_WH, 2 },
   { "uFbStride",   GA10B_PGL_RS_FB_STRIDE,   1 },
   { "uTriFirst",   GA10B_PGL_RS_TRI_FIRST,   1 },
   { "uTriCount",   GA10B_PGL_RS_TRI_COUNT,   1 },
   { "uBlendMode",  GA10B_PGL_RS_BLEND_MODE,  1 },
   { "uDepthWrite", GA10B_PGL_RS_DEPTH_WRITE, 1 },
   { "uCullSign",   GA10B_PGL_RS_CULL_SIGN,   1 },
};
static const struct nv_unif raster_tex_unif[] = {
   { "uViewportWH", GA10B_PGL_RS_VIEWPORT_WH, 2 },
   { "uFbStride",   GA10B_PGL_RS_FB_STRIDE,   1 },
   { "uTriFirst",   GA10B_PGL_RS_TRI_FIRST,   1 },
   { "uTriCount",   GA10B_PGL_RS_TRI_COUNT,   1 },
   { "uTexW",       GA10B_PGL_RT_TEX_W,       1 },
   { "uTexH",       GA10B_PGL_RT_TEX_H,       1 },
};
static const struct nv_unif raster_texcol_unif[] = {
   { "uViewportWH", GA10B_PGL_RS_VIEWPORT_WH, 2 },
   { "uFbStride",   GA10B_PGL_RS_FB_STRIDE,   1 },
   { "uTriFirst",   GA10B_PGL_RS_TRI_FIRST,   1 },
   { "uTriCount",   GA10B_PGL_RS_TRI_COUNT,   1 },
   { "uTexW",       GA10B_PGL_RT_TEX_W,       1 },
   { "uTexH",       GA10B_PGL_RT_TEX_H,       1 },
   { "uScissor",    GA10B_PGL_RT_SCISSOR,     4 },
};

#define NV_COUNT(a) ((uint32_t)(sizeof(a) / sizeof((a)[0])))
#define NV_UNIF(t)  t, NV_COUNT(t)

static const struct nv_kernel nv_kernels[] = {
   { geom_xform_color_cs_glsl, GA10B_PGL_K_XFORM_COLOR, { 8, 8, 1 },
     GA10B_PGL_XF_DWORDS, NV_UNIF(xform_color_unif) },
   { geom_xform_cs_glsl, GA10B_PGL_K_XFORM_LIT, { 8, 8, 1 },
     GA10B_PGL_XL_DWORDS, NV_UNIF(xform_lit_unif) },
   { geom_xform_tex_cs_glsl, GA10B_PGL_K_XFORM_TEX, { 8, 8, 1 },
     GA10B_PGL_XF_DWORDS, NV_UNIF(xform_tex_unif) },
   { geom_xform_texcol_cs_glsl, GA10B_PGL_K_XFORM_TEXCOL, { 8, 8, 1 },
     GA10B_PGL_XF_DWORDS, NV_UNIF(xform_tex_unif) },
   { geom_xform_inst_cs_glsl, GA10B_PGL_K_XFORM_INST, { 8, 8, 1 },
     GA10B_PGL_XI_DWORDS, NV_UNIF(xform_inst_unif) },
   { geom_xform_instlit_cs_glsl, GA10B_PGL_K_XFORM_INSTLIT, { 8, 8, 1 },
     GA10B_PGL_XI_DWORDS, NV_UNIF(xform_inst_unif) },
   { geom_raster_cs_glsl, GA10B_PGL_K_RASTER, { 16, 16, 1 },
     GA10B_PGL_RS_DWORDS, NV_UNIF(raster_unif) },
   { geom_raster_tex_cs_glsl, GA10B_PGL_K_RASTER_TEX, { 8, 8, 1 },
     GA10B_PGL_RT_DWORDS, NV_UNIF(raster_tex_unif) },
   { geom_raster_texcol_cs_glsl, GA10B_PGL_K_RASTER_TEXCOL, { 8, 8, 1 },
     GA10B_PGL_RTC_DWORDS, NV_UNIF(raster_texcol_unif) },
};

/* ---------------------------------------------------------------------------
 * Stage packing / release
 * ------------------------------------------------------------------------- */
static void
stage_free(struct pglc_stage *st)
{
   struct nv_pglc_stage *ab = (struct nv_pglc_stage *)st->backend;
   if (ab) {
      free(ab->cubin);
      free(ab);
   }
   pglc_fe_stage_free_common(st);   /* code + uniform_bindings, then zero */
}

extern "C" void
pglc_program_free(struct pglc_program *res)
{
   if (!res)
      return;
   for (int i = 0; i < PGLC_STAGE_COUNT; i++)
      stage_free(&res->stage[i]);
   res->success = false;
}

static bool
nv_decline(struct pglc_program *res, const char *why)
{
   if (res) {
      memset(res, 0, sizeof(*res));
      snprintf(res->log, sizeof(res->log), "ga10b: %s", why);
   }
   return false;
}

/* ---------------------------------------------------------------------------
 * Graphics route: not ported
 * ------------------------------------------------------------------------- */
extern "C" bool
pglc_compile_glsl(const char *vert_src, const char *frag_src,
                  struct pglc_program *res)
{
   (void)vert_src;
   (void)frag_src;
   return nv_decline(res, "no graphics pipeline port (compute kernels only)");
}

/* The GA10B backend has no fsign ALU op; lower it to the equivalent
 * comparisons + selects before codegen (sign(±x) = ±1, sign(0) = 0). */
static bool
lower_fsign(nir_shader *nir)
{
   bool any = false;
   nir_foreach_function_impl(impl, nir) {
      nir_builder b = nir_builder_create(impl);
      bool changed = false;
      nir_foreach_block(block, impl) {
         nir_foreach_instr_safe(instr, block) {
            if (instr->type != nir_instr_type_alu)
               continue;
            nir_alu_instr *alu = nir_instr_as_alu(instr);
            if (alu->op != nir_op_fsign)
               continue;
            b.cursor = nir_before_instr(instr);
            nir_def *x = nir_ssa_for_alu_src(&b, alu, 0);
            nir_def *zero = nir_imm_float(&b, 0.0f);
            nir_def *neg = nir_flt(&b, x, zero);
            nir_def *pos = nir_flt(&b, zero, x);
            nir_def *res = nir_bcsel(&b, neg, nir_imm_float(&b, -1.0f),
                                     nir_bcsel(&b, pos,
                                               nir_imm_float(&b, 1.0f), zero));
            nir_def_rewrite_uses(&alu->def, res);
            nir_instr_remove(instr);
            changed = true;
         }
      }
      if (changed) {
         nir_progress(true, impl, nir_metadata_control_flow);
         any = true;
      }
   }
   return any;
}

/* gl_nir_lower_buffers leaves each SSBO intrinsic carrying the LINKED block
 * index (the linker orders blocks by hash iteration), while the daemon binds
 * buffers by the shader's declared layout(binding=N).  Translate every static
 * block index through the frontend's linked-index -> binding table before the
 * backend lowers SSBO accesses, or multi-SSBO shaders (Vulkan's two-pass geom
 * kernels: vout/attr, fb/vout/depth) read and write the wrong buffers. */
static bool
const_comp(nir_def *d, unsigned comp, uint32_t *out)
{
   if (!d || comp >= d->num_components)
      return false;
   nir_instr *in = nir_def_instr(d);
   if (!in)
      return false;
   if (in->type == nir_instr_type_load_const) {
      *out = nir_instr_as_load_const(in)->value[comp].u32;
      return true;
   }
   if (in->type == nir_instr_type_undef) {
      *out = 0;
      return true;
   }
   if (in->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(in);
   switch (alu->op) {
   case nir_op_mov:
      return const_comp(alu->src[0].src.ssa,
                        alu->src[0].swizzle[comp], out);
   case nir_op_vec2: case nir_op_vec3: case nir_op_vec4:
      return const_comp(alu->src[comp].src.ssa,
                        alu->src[comp].swizzle[0], out);
   default:
      return false;
   }
}

static bool
remap_ssbo_bindings(nir_shader *nir, const struct pglc_fe_shaders *sh,
                    char *log, size_t logsz)
{
   uint32_t nblk = pglc_fe_num_ssbos(sh);
   if (nblk == 0)
      return true;
   uint32_t map[NV_MAX_SSBO];
   for (uint32_t i = 0; i < nblk; i++) {
      uint32_t b = pglc_fe_ssbo_binding(sh, i);
      if (b >= NV_MAX_SSBO) {
         snprintf(log, logsz, "ga10b: SSBO binding %u exceeds %u", b,
                  NV_MAX_SSBO);
         return false;
      }
      map[i] = b;
   }
   nir_foreach_function_impl(impl, nir) {
      nir_builder b = nir_builder_create(impl);
      bool changed = false;
      nir_foreach_block(block, impl) {
         nir_foreach_instr_safe(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
            int src_idx;
            switch (intr->intrinsic) {
            case nir_intrinsic_load_ssbo:
            case nir_intrinsic_load_ssbo_address:
            case nir_intrinsic_ssbo_atomic:
               src_idx = 0;
               break;
            case nir_intrinsic_store_ssbo:
               src_idx = 1;
               break;
            default:
               continue;
            }
            uint32_t blk;
            if (!const_comp(intr->src[src_idx].ssa, 0, &blk))
               continue;
            if (blk >= nblk)
               continue;
            uint32_t binding = map[blk];
            if (binding == blk)
               continue;
            b.cursor = nir_before_instr(instr);
            nir_src_rewrite(&intr->src[src_idx], nir_imm_int(&b, (int)binding));
            changed = true;
         }
      }
      if (changed)
         nir_progress(true, impl, nir_metadata_control_flow);
   }
   return true;
}

/* ---------------------------------------------------------------------------
 * Real on-device compute compile
 * ------------------------------------------------------------------------- */
static bool
compile_compute_source(const char *cs_src,
                       const struct nir_shader_compiler_options *nir_opts,
                       uint32_t be_flags, struct pglc_program *res)
{
   struct pglc_fe_shaders *sh = NULL;
   struct nv_be_result be;
   nir_shader *cs_nir;
   struct pglc_stage *st;
   struct nv_pglc_stage *ab;

   if (!res)
      return false;
   memset(res, 0, sizeof(*res));
   memset(&be, 0, sizeof(be));
   if (!cs_src)
      return nv_decline(res, "compute source is required");

   /* SSBO base for software-sampled textures: the fullscreen compute shape
    * outputs to block 0 (base 1); the Vulkan geom kernels mark their own
    * base (xform 2: vout/attr; raster 3: fb/vout/depth).  A plain comment,
    * ignored by every other backend. */
   uint32_t tex_base = 1;
   {
      const char* m = strstr(cs_src, "pglc_tex_base:");
      if (m) {
         unsigned long v = strtoul(m + 14, NULL, 10);
         if (v >= 1 && v < NV_MAX_SSBO)
            tex_base = (uint32_t)v;
      }
   }
   if (!pglc_fe_compile_compute(cs_src, nir_opts, &sh, res->log, sizeof(res->log)))
      goto fail;
   cs_nir = pglc_fe_nir(sh, PGLC_STAGE_COMPUTE);
   if (cs_nir)
      lower_fsign(cs_nir);
   if (cs_nir && !remap_ssbo_bindings(cs_nir, sh, res->log, sizeof(res->log)))
      goto fail;
   if (!cs_nir) {
      snprintf(res->log, sizeof(res->log),
               "ga10b: linked program lacks a CS NIR");
      goto fail;
   }
   if (!nv_be_compile_compute_ex(cs_nir, &be, tex_base, be_flags,
                                 res->log, sizeof(res->log)))
      goto fail;
   if (be.skipped)
      goto fail;

   st = &res->stage[PGLC_STAGE_COMPUTE];
   ab = (struct nv_pglc_stage *)calloc(1, sizeof(*ab));
   if (!ab) {
      snprintf(res->log, sizeof(res->log), "ga10b: out of memory packing stage");
      goto fail;
   }
   ab->kernel_id = 0;
   ab->tex_mask = be.tex_mask;
   ab->meta = be.meta;
   /* Wrap the SASS into a cubin so the ga10b_dev module loader consumes it
    * unchanged.  Uniforms reach the kernel through constant bank 0
    * (load_uniform c[0][NV_UNIFORM_BASE_OFF+off]); SSBO bases at
    * NV_SSBO_BASE_OFF.  Emit a zeroed cb0 of NV_CB0_SIZE so the loader
    * allocates the bank the daemon fills at launch. */
   {
      uint8_t cb0[NV_CB0_SIZE];
      memset(cb0, 0, sizeof(cb0));
      uint32_t csz = nv_cubin_build(be.bin, be.bin_words, &be.meta, "pgl_cs",
                                    NULL, 0, cb0, sizeof(cb0), NULL, 0);
      if (csz) {
         ab->cubin = (uint8_t *)malloc(csz);
         if (ab->cubin) {
            ab->cubin_size = nv_cubin_build(be.bin, be.bin_words, &be.meta,
                                            "pgl_cs", NULL, 0, cb0, sizeof(cb0),
                                            ab->cubin, csz);
            if (ab->cubin_size == 0) {
               free(ab->cubin);
               ab->cubin = NULL;
            }
         }
      }
   }
   st->backend = ab;
   st->code = be.bin;            /* ownership transferred */
   st->code_words = be.bin_words;
   be.bin = NULL;
   be.bin_words = 0;
   memcpy(st->local_size, be.meta.local_size, sizeof(st->local_size));
   nv_be_result_free(&be);

   /* Name -> dword-offset reflection of the uniforms the kernel reads. */
   if (!pglc_fe_build_uniform_bindings(cs_nir, st)) {
      snprintf(res->log, sizeof(res->log),
               "ga10b: out of memory building uniform reflection");
      goto fail;
   }
   pglc_fe_shaders_free(sh);
   res->success = true;
   return true;

fail:
   nv_be_result_free(&be);
   pglc_fe_shaders_free(sh);
   {
      char keep[sizeof(res->log)];
      memcpy(keep, res->log, sizeof(keep));
      pglc_program_free(res);
      memcpy(res->log, keep, sizeof(keep));
   }
   return false;
}

extern "C" bool
pglc_compile_compute(const char *frag_src, struct pglc_program *res)
{
   char *cs_src;
   bool ok;

   if (!frag_src)
      return nv_decline(res, "fragment source is required");
   cs_src = pglc_fe_fragment_to_compute_source(frag_src);
   if (!cs_src)
      return nv_decline(res, "out of memory building compute source");
   {
      static struct nir_shader_compiler_options pgl_opts;
      static bool pgl_opts_init;
      if (!pgl_opts_init) {
         pgl_opts = *nv_be_nir_options();
         /* Keep MUFU sin/cos/pow instead of the CUDA polynomial expansion
          * (the polynomial bloats ocean past the assembler budget), and do
          * not unroll fixed-trip loops in the frontend: very large fullscreen
          * shaders (rainwin) otherwise exceed the 32K-instruction SASS limit. */
         pgl_opts.max_unroll_iterations = 0;
         pgl_opts.max_unroll_iterations_aggressive = 0;
         pgl_opts_init = true;
      }
      ok = compile_compute_source(cs_src, &pgl_opts, 0, res);
   }
   free(cs_src);
   return ok;
}

/* Verbatim compute entry: a fixed geometry text returns its precompiled twin;
 * any other complete GLSL ES 3.10 compute shader is compiled on device. */
extern "C" bool
pglc_compile_compute_raw(const char *cs_src, struct pglc_program *res)
{
   if (!res)
      return false;
   memset(res, 0, sizeof(*res));
   if (!cs_src)
      return nv_decline(res, "no kernel source");

   for (uint32_t i = 0; i < NV_COUNT(nv_kernels); i++) {
      const struct nv_kernel *k = &nv_kernels[i];
      struct pglc_stage *st = &res->stage[PGLC_STAGE_COMPUTE];
      struct nv_pglc_stage *ab;
      if (strcmp(cs_src, k->glsl) != 0)
         continue;
      st->code = (uint32_t *)malloc(sizeof(uint32_t));
      st->uniform_bindings = (struct pglc_uniform_binding *)
         calloc(k->num_unif, sizeof(*st->uniform_bindings));
      ab = (struct nv_pglc_stage *)calloc(1, sizeof(*ab));
      if (!st->code || !st->uniform_bindings || !ab) {
         free(st->code);
         free(st->uniform_bindings);
         free(ab);
         return nv_decline(res, "out of memory");
      }
      st->code[0] = k->id;
      st->code_words = 1;
      ab->kernel_id = k->id;
      st->backend = ab;
      for (uint32_t u = 0; u < k->num_unif; u++) {
         struct pglc_uniform_binding *b = &st->uniform_bindings[u];
         strncpy(b->name, k->unif[u].name, PGLC_MAX_UNIF_NAME - 1);
         b->dword_offset = k->unif[u].dword_offset;
         b->num_components = k->unif[u].num_components;
      }
      st->num_uniform_bindings = k->num_unif;
      st->uniform_blob_dwords = k->unif_dwords;
      memcpy(st->local_size, k->local_size, sizeof(st->local_size));
      res->success = true;
      return true;
   }
   return compile_compute_source(cs_src, nv_be_nir_options(),
                                 NV_BE_FLAG_CUDA_MATH, res);
}