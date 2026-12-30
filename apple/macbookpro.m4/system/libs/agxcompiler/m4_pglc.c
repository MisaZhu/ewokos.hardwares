/* m4_pglc.c - the host-proven FE GLSL -> NIR -> Apple9 compute pipeline.
 * Port of .tmp/apple9_host/proof.c (52/74 kudacc ops_all kernels compile;
 * kllm reference mains byte-identical). See m4_pglc.h for the contract.
 */
#include "m4_pglc.h"

#include "pglcompiler_frontend.h"
#include "pglcompiler.h"
#include "agx_compile_apple9.h"
#include "agx_nir.h"
#include "compiler/nir/nir_builder.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* FE's focused nir_opt_algebraic replacement (pglcompiler_algebraic.c) does
 * not carry the generic packing rules, so unpack_{unorm,snorm}_4x8 survive to
 * the backend. Expand them exactly as upstream nir_opt_algebraic.py does:
 *   unorm: u2f32(extract_u8(v,i)) * (1/255)
 *   snorm: clamp(i2f32(extract_i8(v,i)) * (1/127), -1, 1)
 * The vec4 result is scalarized later by agx_compile_apple9_tiny. */
static bool
lower_packing_4x8(nir_shader *nir)
{
   bool progress = false;
   nir_foreach_block(block, nir_shader_get_entrypoint(nir)) {
      nir_foreach_instr_safe(instr, block) {
         if (instr->type != nir_instr_type_alu)
            continue;
         nir_alu_instr *alu = nir_instr_as_alu(instr);
         bool unorm = alu->op == nir_op_unpack_unorm_4x8;
         bool snorm = alu->op == nir_op_unpack_snorm_4x8;
         if (!unorm && !snorm)
            continue;
         nir_builder b = nir_builder_at(nir_before_instr(instr));
         nir_def *v = nir_ssa_for_alu_src(&b, alu, 0);
         nir_def *comp[4];
         for (unsigned i = 0; i < 4; ++i) {
            if (unorm) {
               nir_def *byte = nir_iand_imm(&b, nir_ushr_imm(&b, v, 8 * i), 0xff);
               comp[i] = nir_fmul_imm(&b, nir_u2f32(&b, byte), 1.0 / 255.0);
            } else {
               nir_def *ext = nir_ishr_imm(&b, nir_ishl_imm(&b, v, 24 - 8 * i), 24);
               nir_def *f = nir_fmul_imm(&b, nir_i2f32(&b, ext), 1.0 / 127.0);
               comp[i] = nir_fmin(&b, nir_imm_float(&b, 1.0),
                                  nir_fmax(&b, nir_imm_float(&b, -1.0), f));
            }
         }
         nir_def *vec = nir_vec4(&b, comp[0], comp[1], comp[2], comp[3]);
         nir_def_rewrite_uses(&alu->def, vec);
         nir_instr_remove(instr);
         progress = true;
      }
   }
   return progress;
}

/* The FE lowers buffer derefs to 64-bit address pairs, so a block index can
 * arrive as mov(vec2(const, offset).x) instead of a bare load_const (the
 * wrapper survives constant folding whenever the offset is dynamic). Chase
 * mov swizzles and vec components down to the defining constant so the
 * binding remap below never misses a wrapped index. */
static bool
const_buffer_index(nir_def *def, unsigned comp, uint32_t *out, unsigned depth)
{
   if (depth > 8)
      return false;
   nir_instr *instr = nir_def_instr(def);
   if (instr->type == nir_instr_type_load_const) {
      *out = nir_instr_as_load_const(instr)->value[comp].u32;
      return true;
   }
   if (instr->type != nir_instr_type_alu)
      return false;
   nir_alu_instr *alu = nir_instr_as_alu(instr);
   if (alu->op == nir_op_mov)
      return const_buffer_index(alu->src[0].src.ssa,
                                alu->src[0].swizzle[comp], out, depth + 1);
   switch (alu->op) {
   case nir_op_vec2: case nir_op_vec3: case nir_op_vec4:
   case nir_op_vec5: case nir_op_vec8: case nir_op_vec16:
      if (comp >= nir_op_infos[alu->op].num_inputs)
         return false;
      return const_buffer_index(alu->src[comp].src.ssa,
                                alu->src[comp].swizzle[0], out, depth + 1);
   default:
      return false;
   }
}

/* Linked-block sentinel for the default-block params load on the SSBO route.
 * Real SSBO linked blocks are 0..nssbo-1, so 255 cannot collide; the binding
 * remap below turns it into the AGX params binding 3. */
#define M4_PARAMS_SSBO_BLOCK 255u

/* Lower default-block load_uniform (BYTE base/offset) preserving the dense
 * byte layout.  data points to a bool selecting the params route:
 *  - false (kudacc/kllm): load_ubo(block 0), remapped to the params UBO at
 *    binding 3.  Byte-identical to the historical lowering.
 *  - true (Vulkan geom): load_ssbo(sentinel block), remapped to a params SSBO
 *    at binding 3.  Apple9 indexes a UBO/constant-buffer argument in vec4
 *    (16-byte) units but an SSBO argument in dword (4-byte) units (device-
 *    verified: a params UBO scalar at byte B read from B*4, so uVertCount
 *    landed past the page and read 0, blanking the draw).  The compiler emits
 *    a dword index (byte/4) for both, so only the SSBO argument addresses the
 *    dense params page correctly.  agx_dispatch_kllm binds b==3 to
 *    AGX_PARAMS_VA + poff either way, so the launcher plumbing is unchanged.
 * mesa's nir_lower_uniforms_to_ubo is deliberately NOT used: its dword/vec4
 * multiplier would rescale the byte offsets and break the dense params page
 * the reflection reports. */
static bool
lower_uniform_to_params(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   bool params_as_ssbo = *(const bool *)data;
   if (intr->intrinsic != nir_intrinsic_load_uniform)
      return false;

   b->cursor = nir_before_instr(&intr->instr);

   unsigned base = nir_intrinsic_base(intr);
   nir_def *off = nir_iadd_imm(b, intr->src[0].ssa, base);
   nir_def *ld;
   if (params_as_ssbo) {
      ld = nir_load_ssbo(b, intr->def.num_components, intr->def.bit_size,
                         nir_imm_int(b, M4_PARAMS_SSBO_BLOCK), off,
                         .align_mul = 4, .access = ACCESS_NON_WRITEABLE);
   } else {
      unsigned range = nir_intrinsic_range(intr);
      ld = nir_load_ubo(b, intr->def.num_components, intr->def.bit_size,
                        nir_imm_int(b, 0), off,
                        .align_mul = 4, .align_offset = 0,
                        .range_base = base, .range = range);
   }
   nir_def_replace(&intr->def, ld);
   return true;
}

bool
m4_pglc_compile_compute(const char *src, unsigned version, bool is_es,
                        bool params_as_ssbo,
                        struct m4_pglc_shader *out, char *log, size_t logsz)
{
   memset(out, 0, sizeof(*out));
   struct pglc_fe_shaders *sh = NULL;
   /* Graphics-origin kernels (generated fullscreen/raster/xform kernels carry
    * the marker comment) are fragment/vertex shaders wrapped as compute; let
    * the math lowering pick the graphics-stage sincos reduction.  The option
    * is read while the shared frontend still owns the shader, so the stack
    * copy's lifetime (this function) covers every use. */
   struct nir_shader_compiler_options opts = agx_nir_options;
   if (strstr(src, "// pglc_gfx_math:1"))
      opts.agx_graphics_math = true;
   if (!pglc_fe_compile_compute_profile(src, &opts, version, is_es,
                                        16, 0, &sh, log, logsz))
      return false;
   nir_shader *nir = pglc_fe_nir(sh, PGLC_STAGE_COMPUTE);
   if (!nir) {
      pglc_fe_log_append(log, logsz, "m4: no compute stage\n");
      pglc_fe_shaders_free(sh);
      return false;
   }

   /* Uniform reflection must be snapshotted BEFORE the load_uniform lowering
    * below (it consumes the nir_var_uniform reads).  The lowering preserves
    * the dense BYTE layout, so these dword offsets (byte / 4) address exactly
    * the params page the launcher fills. */
   {
      struct pglc_stage st;
      memset(&st, 0, sizeof(st));
      if (!pglc_fe_build_uniform_bindings(nir, &st)) {
         pglc_fe_log_append(log, logsz, "m4: uniform reflection OOM\n");
         pglc_fe_shaders_free(sh);
         return false;
      }
      if (st.num_uniform_bindings > M4_PGLC_MAX_UNIFORMS) {
         pglc_fe_log_append(log, logsz, "m4: too many default uniforms\n");
         pglc_fe_stage_free_common(&st);
         pglc_fe_shaders_free(sh);
         return false;
      }
      out->num_uniforms = st.num_uniform_bindings;
      out->uniform_blob_dwords = st.uniform_blob_dwords;
      for (uint32_t i = 0; i < st.num_uniform_bindings; i++) {
         snprintf(out->uniforms[i].name, sizeof(out->uniforms[i].name),
                  "%s", st.uniform_bindings[i].name);
         out->uniforms[i].dword_offset = st.uniform_bindings[i].dword_offset;
         out->uniforms[i].num_components = st.uniform_bindings[i].num_components;
      }
      pglc_fe_stage_free_common(&st);
   }

   /* gallium st normally lowers sysval derefs before the driver; the FE
    * compute path leaves gl_WorkGroupID/gl_LocalInvocationID as derefs.
    * Apple9 has no base-workgroup/global offsets: fold them to zero. */
   nir_lower_system_values(nir);
   nir_lower_compute_system_values_options csv_opts = {0};
   nir_lower_compute_system_values(nir, &csv_opts);

   /* kudacc codegen emits kernel params + grid shape as DEFAULT-BLOCK uniforms
    * (load_uniform with BYTE base/offset), which the Apple9 buffer subset does
    * not accept.  Lower them preserving the byte layout (lower_uniform_to_params
    * above): the params_as_ssbo flag picks the SSBO dword route (Vulkan geom)
    * or the historical UBO route (kudacc/kllm).  The AGX runtime ABI binds the
    * params page at binding 3 (agx_dispatch_kllm: b==3 -> AGX_PARAMS_VA), so the
    * remap below turns the lowered block into binding 3.  Only run when default
    * uniforms exist.  mesa's nir_lower_uniforms_to_ubo is deliberately NOT used:
    * its dword multiplier would rescale the byte offsets and break the dense
    * params page the reflection reports. */
   {
      bool has_uniform = false;
      nir_foreach_block(block, nir_shader_get_entrypoint(nir)) {
         nir_foreach_instr(instr, block) {
            if (instr->type == nir_instr_type_intrinsic &&
                nir_instr_as_intrinsic(instr)->intrinsic == nir_intrinsic_load_uniform) {
               has_uniform = true;
               break;
            }
         }
         if (has_uniform) break;
      }
      if (has_uniform)
         (void)nir_shader_intrinsics_pass(nir, lower_uniform_to_params,
                                          nir_metadata_control_flow,
                                          &params_as_ssbo);
   }

   /* FE emits ffma as an INTRINSIC (GA10B-local NIR extension); Apple9's
    * subset accepts the ALU nir_op_ffma. Convert before lowering. Likewise
    * kudacc codegen emits natural exp as the GA10B `expf` intrinsic; Apple9
    * has fexp2, so expf(x) -> fexp2(x * log2(e)). */
   nir_foreach_block(block, nir_shader_get_entrypoint(nir)) {
      nir_foreach_instr_safe(instr, block) {
         if (instr->type != nir_instr_type_intrinsic)
            continue;
         nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
         if (intr->intrinsic == nir_intrinsic_expf) {
            nir_builder b = nir_builder_at(nir_before_instr(instr));
            nir_def *x = intr->src[0].ssa;
            nir_def *r = nir_fexp2(&b, nir_fmul_imm(&b, x, 1.4426950408889634));
            nir_def_rewrite_uses(&intr->def, r);
            nir_instr_remove(instr);
            continue;
         }
         if (intr->intrinsic != nir_intrinsic_ffma)
            continue;
         nir_builder b = nir_builder_at(nir_before_instr(instr));
         nir_alu_instr *alu = nir_alu_instr_create(b.shader, nir_op_ffma);
         for (unsigned i = 0; i < 3; ++i) {
            alu->src[i].src = nir_src_for_ssa(intr->src[i].ssa);
            alu->src[i].swizzle[0] = 0;
         }
         nir_def_init(&alu->instr, &alu->def, 1, 32);
         nir_builder_instr_insert(&b, &alu->instr);
         nir_def_rewrite_uses(&intr->def, &alu->def);
         nir_instr_remove(instr);
      }
   }
   /* Driver-side ALU lowering the gallium st would do: packing ops, fpow,
    * fmod, ... per agx_nir_options (already installed by the FE). */
   nir_lower_alu(nir);
   lower_packing_4x8(nir);
   nir_opt_constant_folding(nir);
   nir_opt_dce(nir);

   /* The FE leaves LINKED block indices in load_ubo/load_ssbo; Apple9 and
    * the kuda runtime bind by DECLARED binding (layout(binding=N)). Remap
    * both: SSBOs via the FE table, UBOs via the nir var list order. */
   {
      uint32_t ubo_bind[32];
      unsigned ubo_count = 0;
      nir_foreach_variable_with_modes(var, nir, nir_var_mem_ubo) {
         if (ubo_count < 32)
            ubo_bind[ubo_count++] = var->data.binding;
      }
      nir_foreach_block(block, nir_shader_get_entrypoint(nir)) {
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
            nir_def *idx = NULL;
            unsigned src_i = 0;
            uint32_t binding = 0;
            bool remap = false;
            if (intr->intrinsic == nir_intrinsic_load_ubo) {
               src_i = 0;
               idx = intr->src[0].ssa;
               uint32_t bi;
               if (const_buffer_index(idx, 0, &bi, 0)) {
                  if (bi < ubo_count) {
                     binding = ubo_bind[bi];
                     remap = true;
                  } else if (bi == 0) {
                     /* lowered default-block params UBO -> AGX params binding 3 */
                     binding = 3;
                     remap = true;
                  }
               }
            } else if (intr->intrinsic == nir_intrinsic_load_ssbo ||
                       intr->intrinsic == nir_intrinsic_store_ssbo ||
                       intr->intrinsic == nir_intrinsic_ssbo_atomic ||
                       intr->intrinsic == nir_intrinsic_ssbo_atomic_swap) {
               /* atomics carry the block index in src[0] like loads */
               src_i = intr->intrinsic == nir_intrinsic_store_ssbo ? 1 : 0;
               idx = intr->src[src_i].ssa;
               uint32_t bi;
               if (const_buffer_index(idx, 0, &bi, 0)) {
                  if (bi == M4_PARAMS_SSBO_BLOCK)
                     binding = 3;   /* default-block params -> AGX params page */
                  else {
                     binding = pglc_fe_ssbo_binding(sh, bi);
                     /* AGX binding 3 is reserved for the params page
                      * (agx_dispatch_kllm resolves b==3 to AGX_PARAMS_VA):
                      * dense pointer bindings 3.. shift up by one so a 4th+
                      * pointer cannot collide with it.  The params_as_ssbo
                      * (Vulkan geom) GLSL already declares 3 skipped. */
                     if (!params_as_ssbo && binding >= 3u)
                        binding++;
                  }
                  remap = true;
               }
            }
            if (remap) {
               nir_builder b = nir_builder_at(nir_before_instr(instr));
               nir_src_rewrite(&intr->src[src_i], nir_imm_int(&b, binding));
            }
         }
      }
   }

   /* Subgroup lowering before Apple9 codegen: scalarizes vector exchanges
    * and expands the vote/ballot/scan forms the engine does not carry.
    * The apple9 variant keeps shuffle_xor/up/down native (the full-driver
    * variant would round them through read_invocation, which the subset
    * declines); they reach the DAG's constant-delta SHUFFLE intake.
    * Anything still unsupported keeps the engine's static-reason reject
    * (fail-closed). */
   (void)agx_nir_lower_subgroups_apple9(nir);

   /* Driver-style optimization loop.  The shared FE only links and lowers IO;
    * a gallium driver's nir_optimize() never runs on this route, so do the
    * basic SSA/control-flow cleanup here before Apple9 codegen. */
   bool opt_progress;
   do {
      opt_progress = false;
      if (nir_opt_algebraic(nir)) opt_progress = true;
      if (nir_opt_remove_phis(nir)) opt_progress = true;
      if (nir_opt_if(nir, nir_opt_if_optimize_phi_true_false)) opt_progress = true;
      if (nir_opt_dead_cf(nir)) opt_progress = true;
      if (nir_opt_copy_prop(nir)) opt_progress = true;
      if (nir_opt_cse(nir)) opt_progress = true;
      if (nir_opt_constant_folding(nir)) opt_progress = true;
      if (nir_opt_undef(nir)) opt_progress = true;
      if (nir_opt_loop_unroll(nir)) opt_progress = true;
      if (nir_opt_dce(nir)) opt_progress = true;
   } while (opt_progress);

   struct agx_shader_part part;
   struct agx_apple9_compute_profile profile;
   const char *reason = NULL;
   if (!agx_compile_apple9_tiny(nir, &part, &profile, &reason)) {
      char msg[256];
      snprintf(msg, sizeof(msg), "m4: Apple9 compile failed: %s\n",
               reason ? reason : "?");
      pglc_fe_log_append(log, logsz, msg);
      pglc_fe_shaders_free(sh);
      return false;
   }

   out->binary = (uint8_t *)part.binary;   /* malloc-backed, caller frees */
   out->binary_size = part.info.binary_size;
   out->main_offset = part.info.main_offset;
   out->main_size = part.info.main_size;
   out->profile = profile;
   pglc_fe_shaders_free(sh);
   return true;
}

void
m4_pglc_shader_free(struct m4_pglc_shader *s)
{
   free(s->binary);
   memset(s, 0, sizeof(*s));
}

/* Shared-frontend compute entry point (pglcompiler.h): the FE's weak
 * pglc_compile_compute_real fallback references pglc_compile_compute_raw,
 * so the backend archive must carry it for host-only links (kudacc-m4).
 * Always compiles for real through the Apple9 engine - the host tool has
 * no fixed-kernel table.  The stage owns a COPY of the binary so the
 * generic free path (free(code) + free(uniform_bindings)) applies; backend
 * stays NULL.  pglc_compile_compute_real / pglc_program_free are NOT
 * defined here: the device m4pglc archive (m4_pglc_be.o) owns the strong
 * definitions, and libvulkan merges both archives - duplicates would
 * collide at link time. */
static bool
m4_fill_compute_program(const char *cs_src, struct pglc_program *res)
{
   if (!res)
      return false;
   memset(res, 0, sizeof(*res));
   if (!cs_src) {
      snprintf(res->log, sizeof(res->log),
               "m4pglc: compute source is required");
      return false;
   }
   struct m4_pglc_shader sh;
   if (!m4_pglc_compile_compute(cs_src, 310, true, false, &sh,
                                res->log, sizeof(res->log)))
      return false;
   struct pglc_stage *st = &res->stage[PGLC_STAGE_COMPUTE];
   st->code = (uint32_t *)malloc(sh.binary_size);
   if (!st->code) {
      snprintf(res->log, sizeof(res->log), "m4pglc: out of memory");
      m4_pglc_shader_free(&sh);
      return false;
   }
   memcpy(st->code, sh.binary, sh.binary_size);
   st->code_words = (sh.binary_size + 3u) / 4u;
   st->uniform_blob_dwords = sh.uniform_blob_dwords;
   for (int i = 0; i < 3; i++)
      st->local_size[i] = sh.profile.local_size[i];
   if (sh.num_uniforms) {
      st->uniform_bindings = (struct pglc_uniform_binding *)calloc(
         sh.num_uniforms, sizeof(struct pglc_uniform_binding));
      if (!st->uniform_bindings) {
         snprintf(res->log, sizeof(res->log), "m4pglc: out of memory");
         free(st->code);
         memset(st, 0, sizeof(*st));
         m4_pglc_shader_free(&sh);
         return false;
      }
      st->num_uniform_bindings = sh.num_uniforms;
      for (uint32_t i = 0; i < sh.num_uniforms; i++) {
         snprintf(st->uniform_bindings[i].name,
                  sizeof(st->uniform_bindings[i].name), "%s",
                  sh.uniforms[i].name);
         st->uniform_bindings[i].dword_offset = sh.uniforms[i].dword_offset;
         st->uniform_bindings[i].num_components = sh.uniforms[i].num_components;
      }
   }
   m4_pglc_shader_free(&sh);
   res->success = true;
   return true;
}

/* Weak: the device m4pglc archive (m4_pglc_be.o) carries the strong
 * fixed-kernel-aware definition; libvulkan merges both archives and both
 * members get pulled (the device glue calls m4_pglc_compile_compute), so a
 * strong duplicate here would collide at link time.  Host-only links
 * (kudacc-m4) resolve the FE fallback reference to this definition. */
__attribute__((weak)) bool
pglc_compile_compute_raw(const char *cs_src, struct pglc_program *res)
{
   return m4_fill_compute_program(cs_src, res);
}