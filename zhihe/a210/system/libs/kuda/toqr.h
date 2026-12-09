// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_H
#define A210_TOQR_H

#define TOQR_MODULE_IMAGE "TOQR/1\nvec_add(f32[],f32[],f32[],i32)\n"

#define TOQR_LLAMA_TILE "TOQR/1 llama-libllm-v1 backend=torq-tile-rvv\n"
#define TOQR_LLAMA_PATH "/etc/toqr/llama-torq-tile.toqr"
#define TOQR_DEVICE_NAME "TOQR / TORQ-Tile RVV"

enum toqr_op {
    TOQR_ADD, TOQR_MUL, TOQR_SILU, TOQR_RMS, TOQR_FP32_GEMV,
    TOQR_Q4_GEMV, TOQR_Q6_GEMV, TOQR_Q4_ROW, TOQR_Q6_ROW,
    TOQR_ROPE, TOQR_NEOX, TOQR_NEOX_SCALE, TOQR_GQA, TOQR_OP_COUNT
};

enum { TOQR_K_BLOCK = 256, TOQR_Q4_K_BYTES = 144, TOQR_Q6_K_BYTES = 210 };

int toqr_rvv_available(void);
void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y, int rows, int cols);
void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y, int rows, int cols);
unsigned long toqr_launches(enum toqr_op op);

#endif
