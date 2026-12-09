// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_H
#define A210_TOQR_H

#define TOQR_MODULE_IMAGE "TOQR/1\nvec_add(f32[],f32[],f32[],i32)\n"

#define TOQR_LLAMA_SHL "TOQR/1 llama-libllm-v1 vec_add=shl-rvv\n"
#define TOQR_LLAMA_RVV "TOQR/1 llama-libllm-v1 vec_add=shl-rvv q4k_gemv=rvv q6k_gemv=rvv\n"
#define TOQR_LLAMA_SCALAR "TOQR/1 llama-libllm-v1 vec_add=scalar\n"

enum toqr_quant_format {
    TOQR_Q4_K,
    TOQR_Q6_K
};

enum { TOQR_K_BLOCK = 256, TOQR_Q4_K_BYTES = 144, TOQR_Q6_K_BYTES = 210 };

int toqr_rvv_available(void);
int toqr_shl_add(const float *a, const float *b, float *c, int count);
void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y, int rows, int cols);
void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y, int rows, int cols);
unsigned long toqr_shl_launches(void);
unsigned long toqr_quant_launches(enum toqr_quant_format format);

#endif
