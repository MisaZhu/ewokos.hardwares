/* gfx1151_kuda_image.h - kudacc AMDGPU (gfx1151) KUDA image format.
 * Produced by bin/kudacc --target strix.halo, consumed by libkudabsp.a. */
#ifndef GFX1151_KUDA_IMAGE_H
#define GFX1151_KUDA_IMAGE_H

#include <stdint.h>

#define GFX1151_KUDA_MAGIC    0x4751314Bu /* "GQ1K" little-endian */
#define GFX1151_KUDA_VERSION  1u
#define GFX1151_KUDA_ARCH     1151u
#define GFX1151_KUDA_MAX_PARAMS 32u
#define GFX1151_KUDA_MAX_HIDDEN 16u
#define GFX1151_KUDA_NAME_MAX  128u

enum gfx1151_param_kind { GFX1151_PARAM_SCALAR = 0, GFX1151_PARAM_POINTER = 1 };
enum gfx1151_hidden_kind {
    GFX1151_HID_BLOCK_COUNT_X = 0, GFX1151_HID_BLOCK_COUNT_Y, GFX1151_HID_BLOCK_COUNT_Z,
    GFX1151_HID_GROUP_SIZE_X, GFX1151_HID_GROUP_SIZE_Y, GFX1151_HID_GROUP_SIZE_Z,
    GFX1151_HID_REMAINDER_X, GFX1151_HID_REMAINDER_Y, GFX1151_HID_REMAINDER_Z,
    GFX1151_HID_GLOBAL_OFFSET_X, GFX1151_HID_GLOBAL_OFFSET_Y, GFX1151_HID_GLOBAL_OFFSET_Z,
    GFX1151_HID_DYNAMIC_LDS_SIZE, GFX1151_HID_GRID_DIMS
};

struct gfx1151_kuda_param {
    uint16_t ordinal;
    uint16_t offset;
    uint16_t size;
    uint16_t kind;
};

struct gfx1151_kuda_hidden {
    uint16_t offset;
    uint16_t size;
    uint16_t kind;
    uint16_t reserved;
};

struct gfx1151_kuda_kernel {
    char     name[GFX1151_KUDA_NAME_MAX];
    uint32_t code_offset;     /* bytes from image start */
    uint32_t code_words;
    uint32_t rsrc1, rsrc2, rsrc3;
    uint32_t kernarg_size;
    uint32_t shared_size;
    uint32_t private_size;
    uint32_t max_workgroup;
    uint16_t nparams;
    uint16_t nhidden;
    uint16_t reserved[2];
    struct gfx1151_kuda_param  params[GFX1151_KUDA_MAX_PARAMS];
    struct gfx1151_kuda_hidden hidden[GFX1151_KUDA_MAX_HIDDEN];
};

struct gfx1151_kuda_header {
    uint32_t magic;
    uint32_t version;
    uint32_t arch;
    uint32_t kernel_count;
    uint32_t total_bytes;
    uint32_t header_bytes;
    uint32_t reserved[2];
};

#endif
