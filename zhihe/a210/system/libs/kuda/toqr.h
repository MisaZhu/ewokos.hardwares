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
    TOQR_ROPE, TOQR_NEOX, TOQR_NEOX_SCALE, TOQR_GQA, TORQ_PREPACK, TOQR_OP_COUNT
};

enum { TOQR_K_BLOCK = 256, TOQR_Q4_K_BYTES = 144, TOQR_Q6_K_BYTES = 210 };

int toqr_rvv_available(void);
void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y, int rows, int cols, int prepacked);
void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y, int rows, int cols, int prepacked);
unsigned long toqr_launches(enum toqr_op op);

/* An empty layout denotes ordinary GGUF bytes. */
struct torq_layout {
    size_t rows, stride, block_bytes, lanes;
};

struct torq_pack_stats {
    unsigned long matrices, prepacked_tiles, reused_tiles, online_tiles;
    unsigned long scratch_bytes, prepack_us;
};

void torq_set_prepack(int enabled);
struct torq_pack_stats torq_pack_stats(void);
void torq_prepack(void *data, struct torq_layout *layout, size_t rows,
                  size_t stride, size_t block_bytes);
int torq_restore(void *data, struct torq_layout *layout);
void torq_read_gguf(const void *data, const struct torq_layout *layout,
                    size_t offset, void *out, size_t bytes);

#endif
