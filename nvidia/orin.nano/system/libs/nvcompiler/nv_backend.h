/*
 * nv_backend.h - C bridge between the shared C++ GLSL->NIR frontend and the
 * GA10B (sm_87) NIR->SASS compiler (nv_sass encoder + nv_codegen lowering).
 *
 * Mirrors machines/qcom/8gen3/.../adreno_backend.h: the frontend (pglcompiler)
 * produces linked compute NIR; this backend lowers it and emits sm_87 SASS.
 * Only nir.h crosses the boundary (C++-safe); the SASS encoder (nv_sass.h) is
 * plain C and never exposed to the C++ frontend TU.
 *
 * The compile unit is one GLSL ES 3.10 compute shader -> one GA10B compute
 * kernel (C7C0 class, QMD v3.0 launch).  GA10B has no graphics-pipeline port
 * here; both the shadertoy fullscreen route and the geometry rasterizer are
 * compute, exactly like the Adreno back end.
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef NV_BACKEND_H
#define NV_BACKEND_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "compiler/nir/nir.h"
#include "nv_meta.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Result of one compute compile: the assembled sm_87 SASS (malloc()ed u32
 * words, 4 per instruction, owned by the result until nv_be_result_free() or
 * stolen by NULLing the pointer) plus launch metadata. */
struct nv_be_result {
    int       skipped;        /* out of subset (e.g. shared over the 48KB cap) */
    uint32_t *bin;            /* SASS instruction words */
    uint32_t  bin_words;      /* = 4 * num_instructions */
    uint32_t  tex_mask;       /* bit i: kernel samples ctex unit i (nv_tex.c) */
    struct nv_kernel_meta meta;
};

/* Software texture sampling (nv_tex.c): expand nir_tex_instr into SSBO loads
 * over the linear RGBA image + bilinear/cube ALU.  Runs before scalarization;
 * sets bit texture_index in *tex_mask per sampled unit.  false + log on an
 * unsupported sampler shape. */
bool nv_lower_tex(nir_shader *nir, uint32_t *tex_mask, uint32_t tex_ssbo_base,
                  char *log, size_t logsz);

/* nir_shader_compiler_options for the sm_87 target: the frontend lowers
 * against these.  NULL if the compiler cannot be initialised. */
const struct nir_shader_compiler_options *nv_be_nir_options(void);

/* Backend compile flags.  NV_BE_FLAG_CUDA_MATH rewrites GLSL sin/cos/pow to
 * CUDA 13.5 polynomial sequences; portablegl shaders keep the direct MUFU
 * lowering instead (smaller and matching the validated GA10B graphics path). */
enum {
    NV_BE_FLAG_CUDA_MATH = 1u << 0,
};

/* Compile a linked compute NIR (uniforms -> load_uniform byte offsets, SSBOs
 * -> linked-block load/store_ssbo, samplers -> indices) to sm_87 SASS.  `cs`
 * is NOT modified: the backend clones it.  On failure returns false with a
 * message in log. */
bool nv_be_compile_compute_ex(nir_shader *cs, struct nv_be_result *res,
                              uint32_t tex_ssbo_base, uint32_t flags,
                              char *log, size_t logsz);
bool nv_be_compile_compute(nir_shader *cs, struct nv_be_result *res,
                           uint32_t tex_ssbo_base, char *log, size_t logsz);

void nv_be_result_free(struct nv_be_result *res);

/* Test hook (host differential tests): called after a successful compile with
 * the lowered NIR the code generator consumed plus the result, both still owned
 * by the backend.  Unset on target. */
typedef void (*nv_be_test_hook_fn)(nir_shader *lowered,
                                   const struct nv_be_result *res, void *user);
void nv_be_set_test_hook(nv_be_test_hook_fn fn, void *user);

#ifdef __cplusplus
}
#endif

#endif /* NV_BACKEND_H */