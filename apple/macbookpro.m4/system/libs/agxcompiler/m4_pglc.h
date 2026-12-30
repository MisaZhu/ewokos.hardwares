/* m4_pglc.h - FE GLSL -> NIR -> GravityLinux Apple9 compute codegen for the
 * kudacc m4 backend (bin/kudacc-m4) and any on-device compiler consumer.
 *
 * The pipeline is host-proven (52/74 kudacc ops_all kernels; kllm reference
 * mains byte-identical): pglc_fe_compile_compute_profile -> the NIR prep the
 * gallium state tracker would do -> agx_compile_apple9_tiny. The prep also
 * remaps linked block indices to DECLARED bindings and the lowered default
 * params UBO to binding 3, matching the AGX runtime ABI (agx_dispatch_kllm:
 * binding 3 -> AGX_PARAMS_VA).
 *
 * C linkage throughout: agx_nir_options is a C99 designated-initializer
 * static const in agx_compile.h, so this glue is C, like the host proof.
 */
#ifndef M4_PGLC_H
#define M4_PGLC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "agx_apple9_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Default-block uniform reflection snapshot (name -> params-UBO dword), taken
 * BEFORE the load_uniform -> load_ubo lowering: that lowering preserves the
 * dense BYTE layout (dword = byte / 4), so the launcher packs the params page
 * exactly like the v3d uniform blob (scalars "p<ordinal>", u_gdimxyz /
 * u_bdimxyz, u_null_mask). */
#define M4_PGLC_MAX_UNIFORMS 64u
#define M4_PGLC_UNIF_NAME 64u

struct m4_pglc_uniform {
    char name[M4_PGLC_UNIF_NAME];
    uint32_t dword_offset;
    uint32_t num_components;
};

struct m4_pglc_shader {
    uint8_t *binary;        /* malloc-backed main program (free with _free)  */
    uint32_t binary_size;
    uint32_t main_offset;   /* main body entry within binary (64B aligned)   */
    uint32_t main_size;
    struct agx_apple9_compute_profile profile;
    uint32_t num_uniforms;
    uint32_t uniform_blob_dwords;   /* params-UBO span in dwords             */
    struct m4_pglc_uniform uniforms[M4_PGLC_MAX_UNIFORMS];
};

/* Compile one compute shader. version/is_es select the GLSL profile (kudacc
 * codegen: 320/true; kllm corpus: 450/false). params_as_ssbo selects the
 * default-block params route: false lowers to the params UBO at binding 3
 * (kudacc/kllm, byte-identical to the historical lowering); true lowers to a
 * params SSBO at binding 3 (Vulkan geom) because Apple9 indexes a UBO argument
 * in vec4 units but an SSBO argument in dword units, and the compiler emits a
 * dword index. agx_dispatch_kllm binds binding 3 -> AGX_PARAMS_VA either way.
 * On success out owns the binary and profile; on failure returns false and
 * appends diagnostics to log. Unsupported NIR (barrier/subgroup/shared/private
 * arrays/...) is rejected by the Apple9 subset with a static reason string. */
bool m4_pglc_compile_compute(const char *src, unsigned version, bool is_es,
                             bool params_as_ssbo,
                             struct m4_pglc_shader *out,
                             char *log, size_t logsz);

void m4_pglc_shader_free(struct m4_pglc_shader *s);

#ifdef __cplusplus
}
#endif

#endif /* M4_PGLC_H */