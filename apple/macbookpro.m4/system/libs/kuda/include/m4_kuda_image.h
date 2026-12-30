/*
 * m4_kuda_image.h - the Apple M4 (AGX Apple9) kuda kernel image (.m4k).
 *
 * Produced by kudacc-m4 (projects/kudacc/backends/m4) from the kmeta sidecar:
 * each in-subset kernel contributes one record plus two AGX payloads - the
 * compiled per-thread main (agx_compile_apple9_tiny) with the minimal
 * reference preamble appended (m4_blob_preamble, at rec.code_entry), and a
 * synthesized launch blob (m4_blob.c, literal32 region + body + argument
 * words + branch + STOP).
 * The m4 kuda BSP parses this image, registers every record with the agx
 * driver (agx_shader_register: assigns the code offsets + entry word +
 * branch disp) and dispatches through agx_dispatch_kllm.
 *
 * Parameter placement mirrors the v3d image (v3d_kuda_image.h):
 *   pointer arg -> SSBO at its declared binding (profile.resource_binding,
 *                  native package-argument order; dense pointer order with
 *                  binding 3 skipped: m4_kuda_ssbo_binding); the launcher
 *                  binds buffer VAs in pointer_ordinals[] order through
 *                  agx_kjob.res_va.
 *   scalar arg  -> default-block uniform "p<ordinal>", lowered into the params
 *                  UBO at binding 3 (AGX_PARAMS_VA); rec.scalars[] carries the
 *                  reflected dword offset so the launcher packs the per-job
 *                  params page (<= 256 bytes, the agx_dispatch_kllm limit).
 *   param window at param_base 0x160 holds every argument by ordinal so the
 *                  libkuda core packs kuda_launch_cfg.params exactly as the
 *                  cubin path does; rec.params[] records offset/size.
 *
 * gridDim/blockDim stay ordinary uniforms (u_gdim{xyz}/u_bdim{xyz}); the
 * record carries their reflected dwords and the launcher packs the dispatch
 * grid / baked local_size per launch.  0xffff marks a dead-stripped component.
 *
 * Freestanding (stdint only): the host packer and the device BSP include it
 * identically.
 */
#ifndef M4_KUDA_IMAGE_H
#define M4_KUDA_IMAGE_H

#include <stdint.h>

#define M4_KUDA_MAGIC 0x5847414bu   /* "KAGX" little-endian */
#define M4_KUDA_VERSION 2u          /* v2: record carries code_entry (preamble) */
#define M4_KUDA_ARCH 9u             /* Apple9 (M4 T8132 / G16G) */
#define M4_KUDA_MAX_RESOURCES 8u    /* agx_shader_desc_t resource window */
#define M4_KUDA_MAX_PARAMS 32u
#define M4_KUDA_NAME_MAX 128u
#define M4_KUDA_MAX_LAUNCH 256u     /* AGX_KLLM_DYN_LAUNCH_STRIDE */

/* param flag: a row count; the launch uses one workgroup per rows_per_group rows */
#define M4_KUDA_PARAM_ROWS 1u

/* resource_kind values (enum agx_apple9_compute_resource_kind) */
#define M4_KUDA_RESOURCE_SSBO 0u
#define M4_KUDA_RESOURCE_UBO  1u

/* AGX binding 3 is reserved for the per-job params page (agx_dispatch_kllm
 * resolves binding 3 to AGX_PARAMS_VA).  Buffer SSBOs therefore take dense
 * bindings with 3 skipped: pointer p binds at m4_kuda_ssbo_binding(p), and
 * the inverse maps a declared SSBO binding back to its pointer ordinal. */
static inline uint32_t m4_kuda_ssbo_binding(uint32_t pointer)
{
    return pointer < 3u ? pointer : pointer + 1u;
}

static inline uint32_t m4_kuda_binding_pointer(uint32_t binding)
{
    return binding < 3u ? binding : binding - 1u;
}

struct m4_kuda_header {
    uint32_t magic;
    uint32_t version;
    uint32_t header_bytes;
    uint32_t total_bytes;
    uint32_t kernel_count;
    uint32_t reserved[3];
};

struct m4_kuda_param {
    uint16_t ordinal;
    uint16_t offset;
    uint16_t size;
    uint16_t flags;
};

struct m4_kuda_scalar {
    uint16_t ordinal;
    uint16_t uniform_dword;
};

#define M4_KUDA_NO_DWORD 0xffffu

struct m4_kuda_record {
    char name[M4_KUDA_NAME_MAX];
    uint32_t main_offset;           /* main body payload, from image start */
    uint32_t main_bytes;
    uint32_t launch_offset;         /* launch blob payload, from image start */
    uint32_t launch_bytes;
    uint32_t entry_offset;          /* 0 in the image: assigned at registration */
    uint32_t code_entry;            /* preamble offset within the main payload:
                                       the launch branch targets main+code_entry
                                       (the per-threadgroup preamble appended
                                       after the per-thread main, which sits at
                                       offset 0 and is targeted by the entry word) */
    uint32_t local_size[3];
    uint32_t resource_count;        /* native package arguments (<= 8) */
    uint8_t resource_binding[M4_KUDA_MAX_RESOURCES];
    uint8_t resource_kind[M4_KUDA_MAX_RESOURCES];
    uint32_t read_mask;             /* native package-argument order */
    uint32_t write_mask;
    uint32_t scratch_size;          /* bytes/thread register-spill scratch */
    uint32_t uniform_dwords;        /* params-UBO span (<= 64: 256B page) */
    uint16_t nparams;
    uint16_t param_base;
    uint16_t param_total;
    uint16_t pointer_count;
    uint16_t scalar_count;
    uint16_t null_mask_dword;
    uint16_t null_mask_present;
    uint16_t rows_per_group;
    uint16_t grid_stride;           /* launcher may collapse the dispatch grid */
    uint16_t gdim_dwords[3];
    uint16_t bdim_dwords[3];
    struct m4_kuda_param params[M4_KUDA_MAX_PARAMS];
    uint8_t pointer_ordinals[M4_KUDA_MAX_RESOURCES];
    struct m4_kuda_scalar scalars[M4_KUDA_MAX_PARAMS];
};

#endif /* M4_KUDA_IMAGE_H */