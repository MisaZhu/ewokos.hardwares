#ifndef AGX_AGX_H
#define AGX_AGX_H

#include <stdint.h>

/* Apple AGX (M4 T8132 / G16G) compute driver API for EwokOS. */

#define AGX_OK            0
#define AGX_ERR_FAILED   (-1)
#define AGX_ERR_TIMEOUT  (-2)
#define AGX_ERR_UNSUPPORTED (-3)

enum {
	AGX_BUF_DST = 0,
	AGX_BUF_SRC = 1,
	AGX_BUF_TMP = 2,
	AGX_BUF_VOUT = 3,
	AGX_BUF_FB = 4,
	AGX_BUF_DEPTH = 5,
	AGX_BUF_POS = 6,
	AGX_BUF_ATTR2 = 7,
	AGX_BUF_TEX = 8,
	AGX_BUF_UNIFORM = 9,
	AGX_BUF_GEAR = 10,
	AGX_BUF_UNIFORM_X = 11,
	AGX_BUF_UNIFORM_R = 12,
	AGX_BUF_UNIFORM_C = 13,
	AGX_BUF_SLOTS = 14
};

/* Shader ids, in the same order as the generated shader table. */
#define AGX_SHADER_FILL       0
#define AGX_SHADER_FILL_ALPHA 1
#define AGX_SHADER_COPY       2
#define AGX_SHADER_BLEND      3
#define AGX_SHADER_SCALE      4
#define AGX_SHADER_XFORM_COLOR    5
#define AGX_SHADER_XFORM_LIT      6
#define AGX_SHADER_XFORM_TEX      7
#define AGX_SHADER_XFORM_TEXCOL   8
#define AGX_SHADER_XFORM_INST     9
#define AGX_SHADER_XFORM_INSTLIT  10
#define AGX_SHADER_RASTER         11
#define AGX_SHADER_RASTER_TEX     12
#define AGX_SHADER_RASTER_TEXCOL  13
#define AGX_SHADER_CLEAR2     14
#define AGX_SHADER_COPY_W30R  15
/* slot 15 repurposed: 4x4 uvec4 copy for aligned 4-multiple blits */
#define AGX_SHADER_COPY_VEC   15
#define AGX_SHADER_COUNT      16
/* Fused geometry kernels appended to the generated descriptor table. */
#define AGX_SHADER_FUSED_COLOR 35
#define AGX_SHADER_FUSED_TEXCOL 36
#define AGX_SHADER_BLUR       37
#define AGX_SHADER_ROTATE     38
#define AGX_SHADER_TRIANGLE   39
#define AGX_SHADER_SCALE_ALPHA 40
/* Benchmark kernels appended to the fullscreen descriptor table. */
#define AGX_SHADER_BENCH_FMA  41
#define AGX_SHADER_BENCH_BW   42
#define AGX_SHADER_KLLM_Q4K_S4   43
#define AGX_SHADER_KLLM_Q6K_T4A   44
#define AGX_SHADER_KLLM_RMSNORM_ADD8   45
#define AGX_SHADER_KLLM_ROPE64   46
#define AGX_SHADER_KLLM_ATTN_GQA64   47
#define AGX_SHADER_KLLM_SILU_MUL   48
#define AGX_SHADER_KLLM_ARGMAX   49
#define AGX_SHADER_KLLM_Q4K_GU_S   50
#define AGX_SHADER_KLLM_LTU8   51
/* Legacy aliases kept for bench command compilation. */
#define AGX_SHADER_KLLM_Q4K   43
#define AGX_SHADER_KLLM_Q6K   44
#define AGX_SHADER_KLLM_Q4K_R2 43
#define AGX_SHADER_KLLM_Q4K_R4 43
#define AGX_SHADER_KLLM_Q6K_W4 44
#define AGX_SHADER_KLLM_Q6K_T4 44
#define AGX_SHADER_KLLM_Q4K_S2 43
#define AGX_SHADER_KLLM_RMSNORM_ADD 45
#define AGX_SHADER_KLLM_ARGMAX256 49
#define AGX_SHADER_KLLM_ARGMAX1024 49
#define AGX_SHADER_KLLM_Q4K_H2 43
#define AGX_SHADER_KLLM_Q4K_H4 43
#define AGX_SHADER_KLLM_Q4K_GU 50


struct agx_fill_params {
	uint32_t dst_base;    /* word offset inside AGX_BUF_DST */
	uint32_t dst_stride;  /* words per row */
	uint32_t x, y, w, h;
	uint32_t color;
};

struct agx_scale_params {
	uint32_t src_base;
	uint32_t src_stride;
	uint32_t dst_base;
	uint32_t dst_stride;
	uint32_t pu, pv;      /* Q15 step coefficients */
	uint32_t w, h;
	uint32_t dx, dy;
};

struct agx_blt_params {
	uint32_t src_base;    /* word offset inside AGX_BUF_SRC */
	uint32_t src_stride;  /* words per row */
	uint32_t dst_base;    /* word offset inside AGX_BUF_DST */
	uint32_t dst_stride;  /* words per row */
	uint32_t sx, sy;
	uint32_t dx, dy;
	uint32_t w, h;
	uint32_t alpha;       /* global alpha 0..255 for the blend shader */
};

struct agx_clear2_params {
	uint32_t w, h;
	uint32_t fb_stride;   /* words per row inside AGX_BUF_DST */
	uint32_t z_stride;    /* words per row inside AGX_BUF_SRC */
	uint32_t fb_color;
	uint32_t z_color;
	uint32_t flags;       /* bit0: fb, bit1: depth */
};

struct agx_scale_alpha_params {
	uint32_t src_base;
	uint32_t src_stride;
	uint32_t dst_base;
	uint32_t dst_stride;
	uint32_t pu, pv;
	uint32_t w, h;
	uint32_t dx, dy;
	uint32_t alpha;
};

struct agx_rotate_params {
	uint32_t src_base;
	uint32_t src_stride;
	uint32_t sw, sh;
	uint32_t dst_base;
	uint32_t dst_stride;
	int32_t dx, dy;
	int32_t dw, dh;
	int32_t degree;
	int32_t cos_fp, sin_fp;
	uint32_t w30r;
};

struct agx_triangle_params {
	uint32_t dst_base;
	uint32_t dst_stride;
	int32_t bx, by;
	int32_t bw, bh;
	uint32_t color;
	int32_t x0, y0, x1, y1, x2, y2;
};

struct agx_blur_params {
	uint32_t dst_base;
	uint32_t dst_stride;
	uint32_t tmp_base;
	uint32_t tmp_stride;
	int32_t rx, ry;
	int32_t w, h;
	uint32_t dir;
	uint32_t radius;
	uint32_t weights[9];
};

int agx_init(void);
int agx_ready(void);
int agx_buf_map(int slot, uint64_t phy, uint32_t bytes, int writable);
void agx_buf_unmap(int slot);
int agx_dispatch(int shader_id, const void *params, uint32_t params_size,
                 uint32_t gx, uint32_t gy, uint32_t gz);

struct agx_job {
	int shader_id;
	uint32_t gx, gy, gz;
	uint32_t lx, ly, lz;   /* optional local-size override (0 = shader default) */
};
int agx_dispatch_batch(const struct agx_job *jobs, uint32_t count);


/* Batched kllm compute graph: multiple launches in one firmware Work.
 * res_va is indexed by GLSL binding number (0..7); binding 3 is reserved
 * for the per-job std140 uniform block copied from params. */
struct agx_kjob {
	int shader_id;
	uint32_t gx, gy, gz;   /* group counts */
	const void* params;
	uint32_t params_size;
	uint64_t res_va[8];
};

/* Map a DMA physical range into the AGX user UAT at a caller-chosen VA
 * (0x0..0x3fffffffff, 16 KiB aligned). Call agx_kllm_flush() once after a
 * batch of maps before dispatching. */
int agx_kllm_map(uint64_t va, uint64_t phy, uint32_t bytes);
void agx_kllm_flush(void);
int agx_dispatch_kllm(const struct agx_kjob* jobs, uint32_t count);

/* Dynamic compute shader registration (kuda m4 BSP, m4k images). The main
 * is copied to a free 64B-aligned code slot; its per-thread code entry is at
 * main + code_entry (the per-threadgroup preamble offset: the kuda m4 packer
 * appends the minimal reference preamble after the per-thread main, which
 * sits at offset 0; a reference main carries its own preamble likewise). The
 * launch blob is the m4_blob branch form with a zero entry word + zero branch
 * disp, patched here to the allocated entry block (-> main at offset 0) and
 * code entry (-> main + code_entry, the preamble). Both are copied into free
 * slots, so the caller's buffers need not stay alive. resource_binding follows
 * the agx_kjob convention (binding 3 = per-job params page). Constraints:
 * launch_size <= 256 (dynamic launch slot stride), resource_count <= 7,
 * local x*y*z <= 1024. Returns the shader id for agx_dispatch_kllm
 * (>= the static table total), or AGX_ERR_FAILED. */
struct agx_compute_shader {
	const char *name;
	const uint8_t *main;
	uint32_t main_size;
	const uint8_t *launch;
	uint32_t launch_size;
	uint16_t local[3];
	uint8_t resource_count;
	uint8_t resource_binding[8];
	uint32_t code_entry;   /* code entry offset within main (preamble size) */
};
int agx_shader_register(const struct agx_compute_shader *cs);

/* Diagnostic: register a static reference shader (static_id < the static
 * table total) through the dynamic registration path and return the new
 * dynamic id. Recovers the reference main's code entry (preamble size) from
 * its baked launch branch so the dynamic shader matches the static one.
 * Isolates the dynamic dispatch machinery from tiny-main content. */
int agx_shader_register_reference(uint32_t static_id);

/* Live firmware bundle / SGX diagnostic register reads. */
uint32_t agx_fw_bundle_read32(uint32_t offset);
uint32_t agx_sgx_read32(uint32_t offset);

#endif
