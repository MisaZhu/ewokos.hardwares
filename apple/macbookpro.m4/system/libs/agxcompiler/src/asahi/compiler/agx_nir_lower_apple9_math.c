/*
 * Copyright 2026 The Asahi Linux Contributors
 * SPDX-License-Identifier: MIT
 */

#include "compiler/nir/nir_builder.h"
#include "agx_compile_apple9.h"

/* The EwokOS FE mesa tree adds a GA10B-local `ffma` INTRINSIC whose generated
 * builder macro `#define nir_ffma _nir_build_ffma` shadows the upstream ALU
 * nir_ffma() inline. Apple9 codegen wants the ALU nir_op_ffma (it is in the
 * buffer subset); restore the inline builder by dropping the macro. */
#ifdef nir_ffma
#undef nir_ffma
#endif

/* Compute sin/cos argument reduction.
 *
 * The previous implementation synthesized a nine-word fixed-point 2/pi
 * product (Payne-Hanek) so the quadrant stayed exact even at FLT_MAX.  That
 * cost ~560 machine instructions per call, ~80% of a raymarch kernel such as
 * vkmatrix's matrix.comp (host APPLE9_CODEGEN: 9798 instr with sin vs 2001
 * without), and pushed the kernel into register spills.
 *
 * This replacement is a compensated two-part float reduction.  Split
 * 1/(2*pi) into a high float and a low residual; the high product's rounding
 * error is recovered exactly with one FMA, then the low-part product is added
 * with a second FMA.  Subtracting floor() from the high product is exact, so
 * adding the compensation yields the fractional turns to ~48 bits.  Measured
 * against a double-precision reference (host sin_verify.c, ideal SFU factor):
 *   |x| <= pi      max abs err 1.3e-7
 *   |x| <= 8.3e5   max abs err 3.7e-7   (matrix.comp's bounded hash zone)
 *   |x| <= 1e9     max abs err 3.4e-6
 * i.e. essentially correctly rounded far beyond any argument the in-tree
 * compute kernels produce (matrix.comp <= ~8.3e5, kllm RoPE <= ~1e5), and
 * ~200000x more accurate than the single-float graphics reduction at 8.3e5.
 * Accuracy degrades gracefully past ~1e12; GLSL/Vulkan leave sin undefined
 * for such magnitudes.  ~20 instructions instead of ~560. */
static nir_def *
lower_sincos(nir_builder *b, nir_def *x, bool cosine)
{
   const float inv2pi_hi = 0x1.45f306p-3f;   /* 1/(2*pi), high 24 bits */
   const float inv2pi_lo = 0x1.b93910p-28f;  /* low residual of 1/(2*pi) */
   nir_def *ax = nir_fabs(b, x);
   nir_def *thi = nir_fmul_imm(b, ax, inv2pi_hi);
   /* exact rounding error of the high product, plus the low-part product */
   nir_def *e = nir_ffma(b, ax, nir_imm_float(b, inv2pi_hi), nir_fneg(b, thi));
   e = nir_ffma(b, ax, nir_imm_float(b, inv2pi_lo), e);
   /* thi - floor(thi) is exact; the compensation restores the lost low bits */
   nir_def *f = nir_fadd(b, nir_fsub(b, thi, nir_ffloor(b, thi)), e);
   nir_def *q = nir_fmul_imm(b, f, 4.0f);
   /* Fold q into [0,4).  For ordinary arguments q is already in range and
    * floor(q/4) is zero (an exact no-op); this also keeps the SFU domain valid
    * when the compensation nudges q past an edge or for large arguments. */
   q = nir_fsub(b, q,
      nir_fmul_imm(b, nir_ffloor(b, nir_fmul_imm(b, q, 0.25f)), 4.0f));
   if (cosine) {
      q = nir_fadd_imm(b, q, 1.0f);
      q = nir_bcsel(b, nir_fge_imm(b, q, 4.0f), nir_fadd_imm(b, q, -4.0f), q);
   }
   /* quarter-turn phase in [-1,1]: sin(pi*q/2) = p * sin(pi*p/2)/p */
   nir_def *p = nir_bcsel(b, nir_flt_imm(b, q, 1.0f), q,
      nir_bcsel(b, nir_flt_imm(b, q, 3.0f),
                nir_fsub(b, nir_imm_float(b, 2.0f), q), nir_fadd_imm(b, q, -4.0f)));
   nir_def *result = nir_fmul(b, p, nir_fsin_factor_agx(b, p));
   /* sin is odd (flip the sign bit for negative x); cos is even.  XOR, not
    * copysign: the reduced result already carries sin(|x|)'s own sign. */
   return cosine ? result : nir_ixor(b, result, nir_iand_imm(b, x, 0x80000000));
}

/* Graphics uses bounded-accuracy floating-point reduction, like the existing
 * AGX graphics backend. The Apple9 factor consumes quarter-turn units, so
 * fold four quadrants into [-1, 1] before evaluating sin(pi*p/2)/p.
 * Work on the magnitude to avoid cancellation for small negative sine inputs.
 * Unlike the compute reducer, phase accuracy degrades as |x| grows. */
static nir_def *
lower_graphics_sincos(nir_builder *b, nir_def *x, bool cosine)
{
   nir_def *turns = nir_fmul_imm(b, nir_fabs(b, x), 0x1.45f306p-3f);
   nir_def *q = nir_fmul_imm(b, nir_fsub(b, turns, nir_ffloor(b, turns)), 4.0f);
   if (cosine) {
      q = nir_fadd_imm(b, q, 1.0f);
      q = nir_bcsel(b, nir_fge_imm(b, q, 4.0f), nir_fadd_imm(b, q, -4.0f), q);
   }
   nir_def *p = nir_bcsel(b, nir_flt_imm(b, q, 1.0f), q,
      nir_bcsel(b, nir_flt_imm(b, q, 3.0f),
                 nir_fsub(b, nir_imm_float(b, 2.0f), q), nir_fadd_imm(b, q, -4.0f)));
   nir_def *result = nir_fmul(b, p, nir_fsin_factor_agx(b, p));
   return cosine ? result : nir_ixor(b, result, nir_iand_imm(b, x, 0x80000000));
}

/* Wrapped graphics-origin kernels (agx_graphics_math option, marked in the
 * generated GLSL): same single-float reduction as lower_graphics_sincos but
 * on the signed argument.  turns - floor(turns) is periodic, so q already
 * carries the sign's quadrant: no fabs, no sin sign-bit fixup (saves the
 * abs mask/imm and the final iand+ixor per call).  Host-verified against a
 * double reference: worst-case absolute error is unchanged (~1e-4 at
 * |x|=2000, ~1e-6 for tiny negative arguments), invisible at 8-bit color. */
static nir_def *
lower_wrapped_graphics_sincos(nir_builder *b, nir_def *x, bool cosine)
{
   nir_def *turns = nir_fmul_imm(b, x, 0x1.45f306p-3f);
   nir_def *q = nir_fmul_imm(b, nir_fsub(b, turns, nir_ffloor(b, turns)), 4.0f);
   if (cosine) {
      q = nir_fadd_imm(b, q, 1.0f);
      q = nir_bcsel(b, nir_fge_imm(b, q, 4.0f), nir_fadd_imm(b, q, -4.0f), q);
   }
   nir_def *p = nir_bcsel(b, nir_flt_imm(b, q, 1.0f), q,
      nir_bcsel(b, nir_flt_imm(b, q, 3.0f),
                nir_fsub(b, nir_imm_float(b, 2.0f), q), nir_fadd_imm(b, q, -4.0f)));
   return nir_fmul(b, p, nir_fsin_factor_agx(b, p));
}

static bool
math_filter(const nir_instr *instr, UNUSED const void *data)
{
   if (instr->type != nir_instr_type_alu)
      return false;
   const nir_alu_instr *alu = nir_instr_as_alu(instr);
   return alu->def.bit_size == 32 &&
          (alu->op == nir_op_iabs || alu->op == nir_op_fsin || alu->op == nir_op_fcos ||
           alu->op == nir_op_fsat || alu->op == nir_op_fcanonicalize ||
           alu->op == nir_op_fsign);
}

static nir_def *
lower_math(nir_builder *b, nir_instr *instr, UNUSED void *data)
{
   nir_alu_instr *alu = nir_instr_as_alu(instr);
   nir_def *source = nir_mov_alu(b, alu->src[0], alu->def.num_components);
   nir_def *components[NIR_MAX_VEC_COMPONENTS];
   for (unsigned i = 0; i < alu->def.num_components; ++i) {
      nir_def *x = nir_channel(b, source, i);
      /* GLSL clamp/smoothstep may arrive as fsat even though Apple9 does
       * not yet model an ALU saturation modifier. Use its ordinary FP32
       * min/max operations, preserving the NIR clamp ordering. */
      if (alu->op == nir_op_iabs) {
         components[i] = nir_imax(b, x, nir_ineg(b, x));
      } else if (alu->op == nir_op_fcanonicalize) {
         components[i] = nir_fmul_imm(b, x, 1.0f);
      } else if (alu->op == nir_op_fsat) {
         components[i] = nir_fmin(b, nir_fmax(b, x, nir_imm_float(b, 0)),
                                  nir_imm_float(b, 1));
      } else if (alu->op == nir_op_fsign) {
         /* GLSL sign(): (0 < x) - (x < 0), the same expansion mesa's late
          * algebraic pass uses under lower_fsign. Both comparisons are
          * ordered, so NaN yields 0 and +-0 keeps its zero result. */
         components[i] = nir_fsub(b,
            nir_b2f32(b, nir_flt(b, nir_imm_float(b, 0), x)),
            nir_b2f32(b, nir_flt(b, x, nir_imm_float(b, 0))));
      } else if (b->shader->options && b->shader->options->agx_graphics_math) {
         components[i] = lower_wrapped_graphics_sincos(
            b, x, alu->op == nir_op_fcos);
      } else if (b->shader->info.stage == MESA_SHADER_VERTEX ||
                 b->shader->info.stage == MESA_SHADER_FRAGMENT) {
         components[i] = lower_graphics_sincos(b, x, alu->op == nir_op_fcos);
      } else {
         components[i] = lower_sincos(b, x, alu->op == nir_op_fcos);
      }
   }
   return nir_vec(b, components, alu->def.num_components);
}

bool
agx_nir_lower_apple9_math(nir_shader *shader)
{
   bool progress =
      nir_shader_lower_instructions(shader, math_filter, lower_math, NULL);
   /* Apple9 has ordinary multiply/add/FMA, but no modeled interpolation
    * instruction. Use NIR's precision-aware lowering for FP32 mix. */
   progress |= nir_lower_flrp(shader, 32, false);
   if (progress) {
      nir_opt_constant_folding(shader);
      nir_opt_copy_prop(shader);
      nir_opt_dce(shader);
   }
   return progress;
}
