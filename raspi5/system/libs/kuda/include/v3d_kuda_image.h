#ifndef RASPI5_KUDA_IMAGE_H
#define RASPI5_KUDA_IMAGE_H

#include <stdint.h>

#define V3D_KUDA_MAGIC 0x3744564bu   /* "KVD7" little-endian */
#define V3D_KUDA_VERSION 1u
#define V3D_KUDA_ARCH 71             /* VideoCore VII, V3D 7.1 (g2d_get_version) */
#define V3D_KUDA_MAX_PARAMS 32u
#define V3D_KUDA_MAX_SSBO 8u         /* CL SSBO bases are uniforms; the shared
                                      * mesa frontend caps compute at 8 and the
                                      * g2d CL wire carries 16 args */
#define V3D_KUDA_NAME_MAX 128u

struct v3d_kuda_header {
    uint32_t magic;
    uint32_t version;
    uint32_t header_bytes;
    uint32_t total_bytes;
    uint32_t kernel_count;
    uint32_t reserved[3];
};

/* param flag: a row count; the launch uses one workgroup per rows_per_group rows */
#define V3D_KUDA_PARAM_ROWS 1u

struct v3d_kuda_param {
    uint16_t ordinal;
    uint16_t offset;
    uint16_t size;
    uint16_t flags;
};

struct v3d_kuda_scalar {
    uint16_t ordinal;
    uint16_t uniform_dword;
};

/* Unlike the Adreno record, gridDim/blockDim stay ordinary uniforms: the V3D CSD
   QUNIFORM interpreter has no num-workgroups slot, so the launcher packs
   u_gdim{xyz} (the reshaped dispatch grid) and u_bdim{xyz} (the baked
   local_size) into the per-launch uniform blob at these dword offsets.
   0xffff marks a component the kernel never reads (dead-stripped). */
#define V3D_KUDA_NO_DWORD 0xffffu

struct v3d_kuda_record {
    char name[V3D_KUDA_NAME_MAX];
    uint32_t blob_offset;
    uint32_t blob_bytes;
    uint32_t local_size[3];
    uint32_t shared_size;            /* always 0: the CL route declines shared */
    uint32_t spill_size;             /* bytes/thread register-spill scratch */
    uint32_t uniform_dwords;
    uint16_t nparams;
    uint16_t param_base;
    uint16_t param_total;
    uint16_t pointer_count;
    uint16_t scalar_count;
    uint16_t null_mask_dword;
    uint16_t null_mask_present;
    uint16_t rows_per_group;
    uint16_t grid_stride;            /* launcher may collapse the dispatch grid */
    uint16_t gdim_dwords[3];
    uint16_t bdim_dwords[3];
    struct v3d_kuda_param params[V3D_KUDA_MAX_PARAMS];
    uint8_t pointer_ordinals[V3D_KUDA_MAX_SSBO];
    struct v3d_kuda_scalar scalars[V3D_KUDA_MAX_PARAMS];
};

#endif