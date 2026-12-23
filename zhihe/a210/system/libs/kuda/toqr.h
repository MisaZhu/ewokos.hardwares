// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_H
#define A210_TOQR_H

#include <stddef.h>

#define TOQR_MODULE_IMAGE "TOQR/1\nvec_add(f32[],f32[],f32[],i32)\n"

#define TOQR_LLAMA_TILE "TOQR/1 llama-libllm-v1 backend=torq-tile-rvv\n"
#define TOQR_LLAMA_PATH "/etc/toqr/llama-torq-tile.torq"
#define TOQR_DEVICE_NAME "TORQ / TORQ-Tile RVV"

enum toqr_op {
    TOQR_ADD, TOQR_MUL, TOQR_SILU, TOQR_RMS, TOQR_FP32_GEMV,
    TOQR_Q4_GEMV, TOQR_Q6_GEMV, TOQR_Q4_ROW, TOQR_Q6_ROW,
    TOQR_ROPE, TOQR_NEOX, TOQR_NEOX_SCALE, TOQR_GQA, TORQ_PREPACK,
    TORQ_Q4_GEMM, TORQ_Q6_GEMM,
    /* Keep last so the serial control can omit this optional entry. */
    TORQ_GQA_ROWS, TOQR_OP_COUNT
};

enum { TOQR_K_BLOCK = 256, TOQR_Q4_K_BYTES = 144, TOQR_Q6_K_BYTES = 210 };

int toqr_rvv_available(void);
int torq_current_hart(unsigned long *hart);
unsigned long toqr_launches(enum toqr_op op);
void torq_gqa_enable(int enabled);

struct torq_q4_stats {
    unsigned long panels, rows;
};

struct torq_q6_stats {
    unsigned long panels, rows, saved_passes;
};

#ifdef __cplusplus
extern "C" {
#endif
void torq_q4_enable(int enabled);
void torq_q4_reset(void);
struct torq_q4_stats torq_q4_stats(void);
/* 1 shares up to four rows, 0 keeps TORQ-Tile's row pairs, -1 runs one at a time. */
void torq_q6_enable(int mode);
void torq_q6_reset(void);
struct torq_q6_stats torq_q6_stats(void);
#ifdef __cplusplus
}
#endif

/* An empty layout denotes ordinary GGUF bytes. */
struct torq_layout {
    size_t rows, stride, block_bytes, lanes;
    float *scales;
};

struct torq_pack_stats {
    unsigned long matrices, prepacked_tiles, reused_tiles, online_tiles;
    unsigned long scratch_bytes, prepack_us;
    unsigned long scale_bytes, scale_hits, scale_expansions, batch_reuses;
    unsigned long streamed_tiles;
};

void torq_configure(int prepack, int cache_scales, int stream_gemv);
struct torq_pack_stats torq_pack_stats(void);
void torq_prepack(void *data, struct torq_layout *layout, size_t rows,
                  size_t stride, size_t block_bytes, size_t available);
void torq_drop_layout(struct torq_layout *layout);
void torq_rvv_quant_gemm(const void *weights, const float *x, float *y,
                         int tokens, int rows, int cols, size_t block_bytes,
                         const struct torq_layout *layout, size_t offset);
int torq_restore(void *data, struct torq_layout *layout);
void torq_read_gguf(const void *data, const struct torq_layout *layout,
                    size_t offset, void *out, size_t bytes);

#endif
