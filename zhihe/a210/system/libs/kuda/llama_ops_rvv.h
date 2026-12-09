// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_LLAMA_OPS_RVV_H
#define A210_TOQR_LLAMA_OPS_RVV_H

#include <stdint.h>

void toqr_rvv_vec_add(const float *a, const float *b, float *out, int count);
void toqr_rvv_vec_mul(const float *a, const float *b, float *out, int count);
void toqr_rvv_silu(float *x, int count);
void toqr_rvv_rmsnorm(const float *x, const float *gamma, float *out,
                      int rows, int cols, float eps);
void toqr_rvv_gemv(const float *weights, const float *x, const float *bias,
                   float *out, int rows, int cols);
void toqr_rvv_q4k_row(const uint8_t *row, float *out, int cols);
void toqr_rvv_q6k_row(const uint8_t *row, float *out, int cols);

#endif
