// SPDX-License-Identifier: Apache-2.0

#include "llama_ops_rvv.h"

#include <riscv_vector.h>
#include <stddef.h>

#include "quant.h"
#include "toqr.h"
#include "src/activation/silu_f32_f32/silu_f32_f32/tqt_silu_f32_f32_1x4vl_rvv.h"
#include "src/elementwise/add_f32_f32/addvv_f32_f32_f32/tqt_addvv_f32_f32_f32_8vl_rvv.h"
#include "src/elementwise/mul_f32_f32/mulvv_f32_f32_f32/tqt_mulvv_f32_f32_f32_8vl_rvv.h"
#include "src/gemm/gemm_f32_f32/sgemm_f32_f32_f32t/tqt_sgemm_f32_f32_f32t_8x3vl_rvv.h"

void toqr_rvv_vec_add(const float *a, const float *b, float *out, int count)
{
    tqt_run_addvv_f32_f32_f32_8vl_rvv((size_t)count, a, b, out);
}

void toqr_rvv_vec_mul(const float *a, const float *b, float *out, int count)
{
    tqt_run_mulvv_f32_f32_f32_8vl_rvv((size_t)count, a, b, out);
}

void toqr_rvv_silu(float *x, int count)
{
    size_t size = (size_t)count;
    tqt_run_silu_f32_f32_1x4vl_rvv(1, size, x, size, x, size);
}

void toqr_rvv_rmsnorm(const float *x, const float *gamma, float *out,
                      int rows, int cols, float eps)
{
    size_t width = (size_t)cols;
    size_t lanes = __riscv_vsetvl_e32m4(width);

    for (int row = 0; row < rows; ++row, x += width, out += width) {
        vfloat32m4_t squares = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
        for (size_t j = 0, vl; j < width; j += vl) {
            vl = __riscv_vsetvl_e32m4(width - j);
            vfloat32m4_t value = __riscv_vle32_v_f32m4(x + j, vl);
            squares = __riscv_vfmacc_vv_f32m4_tu(squares, value, value, vl);
        }
        vfloat32m1_t zero = __riscv_vfmv_s_f_f32m1(0.0f, 1);
        vfloat32m1_t sum = __riscv_vfredusum_vs_f32m4_f32m1(squares, zero, lanes);
        float mean = __riscv_vfmv_f_s_f32m1_f32(sum) / (float)cols;
        float inv = 1.0f / __builtin_sqrtf(mean + eps);

        for (size_t j = 0, vl; j < width; j += vl) {
            vl = __riscv_vsetvl_e32m4(width - j);
            vfloat32m4_t value = __riscv_vle32_v_f32m4(x + j, vl);
            vfloat32m4_t gain = __riscv_vle32_v_f32m4(gamma + j, vl);
            value = __riscv_vfmul_vv_f32m4(value, gain, vl);
            value = __riscv_vfmul_vf_f32m4(value, inv, vl);
            __riscv_vse32_v_f32m4(out + j, value, vl);
        }
    }
}

void toqr_rvv_gemv(const float *weights, const float *x, const float *bias,
                   float *out, int rows, int cols)
{
    size_t n = (size_t)rows;
    size_t k = (size_t)cols;
    /* A is x[1,K], and the existing weight rows are already B[N,K]. */
    tqt_run_sgemm_f32_f32_f32t_8x3vl_rvv(1, n, k, x, k, 0, weights, k, 0,
                                         bias, n, out, n, 1.0f, bias ? 1.0f : 0.0f);
}

enum {
    Q4K_GROUP = 32,
    Q6K_GROUP = 16,
};

static vuint8m1_t nibble(vuint8m1_t packed, int high, size_t vl)
{
    return high ? __riscv_vsrl_vx_u8m1(packed, 4, vl) :
                  __riscv_vand_vx_u8m1(packed, 15, vl);
}

void toqr_rvv_q4k_row(const uint8_t *row, float *out, int cols)
{
    for (int block = 0; block < cols / TOQR_K_BLOCK; ++block,
             row += TOQR_Q4_K_BYTES, out += TOQR_K_BLOCK) {
        float d = qk_h2f(qk_rd16(row));
        float dmin = qk_h2f(qk_rd16(row + 2));
        for (int group = 0; group < TOQR_K_BLOCK / Q4K_GROUP; ++group) {
            const uint8_t *q = row + 16 + (group / 2) * Q4K_GROUP;
            float scale, min;
            qk_scale_min(row + 4, group, &scale, &min);
            scale *= d;
            min *= dmin;
            for (size_t i = 0, vl; i < Q4K_GROUP; i += vl) {
                vl = __riscv_vsetvl_e32m4(Q4K_GROUP - i);
                vuint8m1_t packed = __riscv_vle8_v_u8m1(q + i, vl);
                vuint32m4_t code = __riscv_vzext_vf4_u32m4(nibble(packed, group & 1, vl), vl);
                vfloat32m4_t weight = __riscv_vfcvt_f_xu_v_f32m4(code, vl);
                weight = __riscv_vfmul_vf_f32m4(weight, scale, vl);
                weight = __riscv_vfsub_vf_f32m4(weight, min, vl);
                __riscv_vse32_v_f32m4(out + group * Q4K_GROUP + i, weight, vl);
            }
        }
    }
}

void toqr_rvv_q6k_row(const uint8_t *row, float *out, int cols)
{
    for (int block = 0; block < cols / TOQR_K_BLOCK; ++block,
             row += TOQR_Q6_K_BYTES, out += TOQR_K_BLOCK) {
        const int8_t *scales = (const int8_t *)(row + 192);
        float d = qk_h2f(qk_rd16(row + 208));
        for (int group = 0; group < TOQR_K_BLOCK / Q6K_GROUP; ++group) {
            int slot = (group % 8) / 2;
            int half = group / 8;
            int offset = (group % 2) * Q6K_GROUP;
            const uint8_t *ql = row + half * 64 + (slot & 1) * 32 + offset;
            const uint8_t *qh = row + 128 + half * 32 + offset;
            float scale = d * (float)scales[group];
            for (size_t i = 0, vl; i < Q6K_GROUP; i += vl) {
                vl = __riscv_vsetvl_e32m4(Q6K_GROUP - i);
                vuint8m1_t low = __riscv_vle8_v_u8m1(ql + i, vl);
                vuint8m1_t high = __riscv_vle8_v_u8m1(qh + i, vl);
                low = nibble(low, slot >> 1, vl);
                high = __riscv_vsrl_vx_u8m1(high, 2 * slot, vl);
                high = __riscv_vand_vx_u8m1(high, 3, vl);
                high = __riscv_vsll_vx_u8m1(high, 4, vl);
                vuint8m1_t code = __riscv_vor_vv_u8m1(low, high, vl);
                code = __riscv_vsub_vx_u8m1(code, 32, vl);
                vint8m1_t signed_code = __riscv_vreinterpret_v_u8m1_i8m1(code);
                vint32m4_t wide = __riscv_vsext_vf4_i32m4(signed_code, vl);
                vfloat32m4_t weight = __riscv_vfcvt_f_x_v_f32m4(wide, vl);
                weight = __riscv_vfmul_vf_f32m4(weight, scale, vl);
                __riscv_vse32_v_f32m4(out + group * Q6K_GROUP + i, weight, vl);
            }
        }
    }
}
