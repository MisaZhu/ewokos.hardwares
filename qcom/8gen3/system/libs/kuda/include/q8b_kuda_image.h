#ifndef QCOM8GEN3_KUDA_IMAGE_H
#define QCOM8GEN3_KUDA_IMAGE_H

#include <stdint.h>

#define Q8B_KUDA_MAGIC 0x3844514bu
#define Q8B_KUDA_VERSION 1u
#define Q8B_KUDA_ARCH 690
#define Q8B_KUDA_MAX_PARAMS 32u
#define Q8B_KUDA_MAX_SSBO 16u
#define Q8B_KUDA_NAME_MAX 128u

struct q8b_kuda_header {
    uint32_t magic;
    uint32_t version;
    uint32_t header_bytes;
    uint32_t total_bytes;
    uint32_t kernel_count;
    uint32_t reserved[3];
};

/* param flag: a row count; the launch uses one workgroup per rows_per_group rows */
#define Q8B_KUDA_PARAM_ROWS 1u

struct q8b_kuda_param {
    uint16_t ordinal;
    uint16_t offset;
    uint16_t size;
    uint16_t flags;
};

struct q8b_kuda_scalar {
    uint16_t ordinal;
    uint16_t uniform_dword;
};

struct q8b_kuda_record {
    char name[Q8B_KUDA_NAME_MAX];
    uint32_t blob_offset;
    uint32_t blob_bytes;
    uint32_t local_size[3];
    uint32_t shared_size;
    uint32_t frame_size;
    uint32_t reg_count;
    uint32_t cbank0_size;
    uint32_t uniform_dwords;
    uint16_t nparams;
    uint16_t param_base;
    uint16_t param_total;
    uint16_t pointer_count;
    uint16_t scalar_count;
    uint16_t null_mask_dword;
    uint16_t null_mask_present;
    uint16_t rows_per_group;
    struct q8b_kuda_param params[Q8B_KUDA_MAX_PARAMS];
    uint8_t pointer_ordinals[Q8B_KUDA_MAX_SSBO];
    struct q8b_kuda_scalar scalars[Q8B_KUDA_MAX_PARAMS];
};

#endif
