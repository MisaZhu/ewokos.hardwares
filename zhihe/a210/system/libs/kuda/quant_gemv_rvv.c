// SPDX-License-Identifier: Apache-2.0

#include <riscv_vector.h>
#include <stddef.h>
#include <stdint.h>

/* Built as C with KUDA_SIM to share the GGML block-layout helpers. */
#include "quant.h"
#include "toqr.h"

enum {
    Q4K_GROUP = 32,
    Q6K_GROUP = 16,
};

static float reduce_lanes(vfloat32m4_t accum, size_t vl)
{
    vfloat32m1_t zero = __riscv_vfmv_s_f_f32m1(0.0f, 1);
    return __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(accum, zero, vl));
}

void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y, int rows, int cols)
{
    size_t blocks = (size_t)cols / TOQR_K_BLOCK;
    size_t lanes = __riscv_vsetvl_e32m4(Q4K_GROUP);
    const uint8_t *row = weights;

    for (int r = 0; r < rows; ++r, row += blocks * TOQR_Q4_K_BYTES) {
        vfloat32m4_t accum = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
        for (size_t b = 0; b < blocks; ++b) {
            const uint8_t *block = row + b * TOQR_Q4_K_BYTES;
            float d = qk_h2f(qk_rd16(block));
            float dmin = qk_h2f(qk_rd16(block + 2));
            const float *xb = x + b * TOQR_K_BLOCK;

            /* Each pair of 32-weight groups shares packed bytes. */
            for (int group = 0; group < TOQR_K_BLOCK / Q4K_GROUP; ++group) {
                float scale, min;
                qk_scale_min(block + 4, group, &scale, &min);
                const uint8_t *q = block + 16 + (group / 2) * Q4K_GROUP;
                const float *xg = xb + group * Q4K_GROUP;

                for (size_t i = 0, vl; i < Q4K_GROUP; i += vl) {
                    vl = __riscv_vsetvl_e32m4(Q4K_GROUP - i);
                    vuint8m1_t packed = __riscv_vle8_v_u8m1(q + i, vl);
                    vuint8m1_t nibble = (group & 1) ?
                        __riscv_vsrl_vx_u8m1(packed, 4, vl) :
                        __riscv_vand_vx_u8m1(packed, 15, vl);
                    vuint32m4_t wide = __riscv_vzext_vf4_u32m4(nibble, vl);
                    vfloat32m4_t quant = __riscv_vfcvt_f_xu_v_f32m4(wide, vl);
                    vfloat32m4_t offset = __riscv_vfmv_v_f_f32m4(-dmin * min, vl);
                    vfloat32m4_t w = __riscv_vfmacc_vf_f32m4(offset, d * scale, quant, vl);
                    vfloat32m4_t act = __riscv_vle32_v_f32m4(xg + i, vl);
                    accum = __riscv_vfmacc_vv_f32m4_tu(accum, w, act, vl);
                }
            }
        }
        y[r] = reduce_lanes(accum, lanes);
    }
}

void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y, int rows, int cols)
{
    size_t blocks = (size_t)cols / TOQR_K_BLOCK;
    size_t lanes = __riscv_vsetvl_e32m4(Q6K_GROUP);
    const uint8_t *row = weights;

    for (int r = 0; r < rows; ++r, row += blocks * TOQR_Q6_K_BYTES) {
        vfloat32m4_t accum = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
        for (size_t b = 0; b < blocks; ++b) {
            const uint8_t *block = row + b * TOQR_Q6_K_BYTES;
            const float *xb = x + b * TOQR_K_BLOCK;
            const int8_t *scales = (const int8_t *)(block + 192);
            float d = qk_h2f(qk_rd16(block + 208));

            /* Each half has four 32-weight slots. The slots share two
             * nibble streams and one high-2-bit stream. */
            for (int group = 0; group < TOQR_K_BLOCK / Q6K_GROUP; ++group) {
                int slot = (group % 8) / 2;
                int half = group / 8;
                const uint8_t *ql = block + half * 64 + (slot & 1) * 32;
                const uint8_t *qh = block + 128 + half * 32;
                int offset = (group % 2) * Q6K_GROUP;
                const float *xg = xb + group * Q6K_GROUP;
                float scale = d * (float)scales[group];

                for (size_t i = 0, vl; i < Q6K_GROUP; i += vl) {
                    vl = __riscv_vsetvl_e32m4(Q6K_GROUP - i);
                    vuint8m1_t low = __riscv_vle8_v_u8m1(ql + offset + i, vl);
                    vuint8m1_t high = __riscv_vle8_v_u8m1(qh + offset + i, vl);
                    low = (slot >> 1) ? __riscv_vsrl_vx_u8m1(low, 4, vl) :
                                     __riscv_vand_vx_u8m1(low, 15, vl);
                    high = __riscv_vsrl_vx_u8m1(high, 2 * slot, vl);
                    high = __riscv_vand_vx_u8m1(high, 3, vl);
                    high = __riscv_vsll_vx_u8m1(high, 4, vl);
                    vuint8m1_t code = __riscv_vor_vv_u8m1(low, high, vl);
                    code = __riscv_vsub_vx_u8m1(code, 32, vl);
                    vint8m1_t signed_code = __riscv_vreinterpret_v_u8m1_i8m1(code);
                    vint32m4_t wide = __riscv_vsext_vf4_i32m4(signed_code, vl);
                    vfloat32m4_t quant = __riscv_vfcvt_f_x_v_f32m4(wide, vl);
                    vfloat32m4_t w = __riscv_vfmul_vf_f32m4(quant, scale, vl);
                    vfloat32m4_t act = __riscv_vle32_v_f32m4(xg + i, vl);
                    accum = __riscv_vfmacc_vv_f32m4_tu(accum, w, act, vl);
                }
            }
        }
        y[r] = reduce_lanes(accum, lanes);
    }
}
