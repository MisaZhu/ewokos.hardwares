// SPDX-License-Identifier: Apache-2.0
#pragma once

/* Included only in TORQ-Tile's qsi6c16p 4x1VL driver. Keep its packing,
 * panel traversal and public entry point for all three execution modes. */
#include <riscv_vector.h>
#include "src/gemm/gemm_i8_i6/tqt_kernel_gemm_qsi8d256_qsi6c16_4x1vl_rvv.h"
#include "toqr.h"

static int q6_mode = 1;
static struct torq_q6_stats shared;

extern "C" void torq_q6_enable(int mode)
{
    q6_mode = mode;
}

extern "C" struct torq_q6_stats torq_q6_stats(void)
{
    return shared;
}

extern "C" void torq_q6_reset(void)
{
    shared = {};
}

/* The two high bits are packed four weights per byte. Center the
 * decoded weights here instead of applying -32 * sum(a) afterwards. */
static inline vint8mf2_t q6_decode(vuint8mf2_t low, vuint8mf2_t high, size_t vl)
{
    high = __riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(high, 3, vl), 4, vl);
    vuint8mf2_t code = __riscv_vor_vv_u8mf2(low, high, vl);
    return __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(code), 32, vl);
}

template <size_t M>
static inline void q6_pair(size_t vl, const int8_t *a, const uint8_t *b, vuint8mf2_t high,
                           vint16m1_t &s0, vint16m1_t &s1, vint16m1_t &s2, vint16m1_t &s3)
{
    vuint8mf2_t low = __riscv_vle8_v_u8mf2(b, vl);
    vint8mf2_t x = q6_decode(__riscv_vand_vx_u8mf2(low, 15, vl), high, vl);
    vint8mf2_t y = q6_decode(__riscv_vsrl_vx_u8mf2(low, 4, vl),
                             __riscv_vsrl_vx_u8mf2(high, 2, vl), vl);
    s0 = __riscv_vwmacc_vx_i16m1(s0, a[0], x, vl);
    s1 = __riscv_vwmacc_vx_i16m1(s1, a[1], x, vl);
    if constexpr (M >= 3) s2 = __riscv_vwmacc_vx_i16m1(s2, a[2], x, vl);
    if constexpr (M == 4) s3 = __riscv_vwmacc_vx_i16m1(s3, a[3], x, vl);
    s0 = __riscv_vwmacc_vx_i16m1(s0, a[M], y, vl);
    s1 = __riscv_vwmacc_vx_i16m1(s1, a[M + 1], y, vl);
    if constexpr (M >= 3) s2 = __riscv_vwmacc_vx_i16m1(s2, a[M + 2], y, vl);
    if constexpr (M == 4) s3 = __riscv_vwmacc_vx_i16m1(s3, a[M + 3], y, vl);
}

/* quantize_activation clamps to [-127,127]. Eight products fit in i16
 * (8 * 127 * 32 = 32512). Widen before adding the two halves. */
template <size_t M, size_t Half>
static inline void q6_half(size_t vl, size_t nr, const int8_t *a, const uint8_t *b,
                           vint16m1_t &s0, vint16m1_t &s1, vint16m1_t &s2, vint16m1_t &s3)
{
    s0 = s1 = s2 = s3 = __riscv_vmv_v_x_i16m1(0, vl);
    for (size_t h = 2 * Half; h < 2 * Half + 2; ++h) {
        vuint8mf2_t high = __riscv_vle8_v_u8mf2(b + (8 + h) * nr, vl);
        q6_pair<M>(vl, a + 4 * h * M, b + 2 * h * nr, high, s0, s1, s2, s3);
        q6_pair<M>(vl, a + (4 * h + 2) * M, b + (2 * h + 1) * nr,
                   __riscv_vsrl_vx_u8mf2(high, 4, vl), s0, s1, s2, s3);
    }
}

static inline vfloat32m2_t finish_group(vfloat32m2_t acc, vint16m1_t x, vint16m1_t y,
                                        float sa, vfloat32m2_t scale, size_t vl)
{
    vint32m2_t dot = __riscv_vwadd_vv_i32m2(x, y, vl);
    vfloat32m2_t f = __riscv_vfcvt_f_x_v_f32m2(dot, vl);
    return __riscv_vfmacc_vv_f32m2(acc, __riscv_vfmul_vf_f32m2(f, sa, vl), scale, vl);
}

static inline void store_row(vfloat32m2_t acc, const float *c, float *d,
                             size_t row, size_t ldc, size_t ldd, size_t vl)
{
    if (c)
        acc = __riscv_vfadd_vv_f32m2(acc, __riscv_vle32_v_f32m2(c + row * ldc, vl), vl);
    __riscv_vse32_v_f32m2(d + row * ldd, acc, vl);
}

template <size_t M>
static void q6_panel(size_t nr, float *d, const int8_t *a, const uint8_t *b,
                     const float *sa, size_t ldsa, const float *sb, size_t ldsb,
                     const float *c, size_t ldc, size_t ldd)
{
    /* Half-width strips leave room for both sets of i16 accumulators and
     * all four FP32 rows. Each packed B byte and scale is read once. */
    for (size_t col = 0; col < nr;) {
        const size_t vl = __riscv_vsetvl_e8mf2(nr - col);
        vfloat32m2_t f0 = __riscv_vfmv_v_f_f32m2(0.0f, vl);
        vfloat32m2_t f1 = f0, f2 = f0, f3 = f0;
        for (size_t g = 0; g < 16; ++g) {
            const int8_t *ag = a + g * 16 * M;
            const uint8_t *bg = b + g * 12 * nr + col;
            vint16m1_t x0, x1, x2, x3, y0, y1, y2, y3;
            q6_half<M, 0>(vl, nr, ag, bg, x0, x1, x2, x3);
            q6_half<M, 1>(vl, nr, ag, bg, y0, y1, y2, y3);
            vfloat32m2_t scale = __riscv_vlse32_v_f32m2(sb + col * ldsb + g,
                                                         ldsb * sizeof(float), vl);
            f0 = finish_group(f0, x0, y0, sa[0], scale, vl);
            f1 = finish_group(f1, x1, y1, sa[ldsa], scale, vl);
            if constexpr (M >= 3) f2 = finish_group(f2, x2, y2, sa[2 * ldsa], scale, vl);
            if constexpr (M == 4) f3 = finish_group(f3, x3, y3, sa[3 * ldsa], scale, vl);
        }
        const float *src = c ? c + col : nullptr;
        store_row(f0, src, d + col, 0, ldc, ldd, vl);
        store_row(f1, src, d + col, 1, ldc, ldd, vl);
        if constexpr (M >= 3) store_row(f2, src, d + col, 2, ldc, ldd, vl);
        if constexpr (M == 4) store_row(f3, src, d + col, 3, ldc, ldd, vl);
        col += vl;
    }
}

static inline void torq_q6_compute(
    size_t mr, size_t nr, size_t k, size_t k_idx, float *d, const int8_t *a,
    const uint8_t *b, const float *sa, size_t ldsa, const int16_t *sums,
    size_t ldsum, const float *sb, size_t ldsb, const float *c, const float *bias,
    size_t ldc, size_t ldd, float lo, float hi, bool clamp)
{
    if (!q6_mode || mr < 2 || mr > 4 || k != 256 || k_idx || bias || clamp) {
        tqt_compute_tile_kernel_gemm_qsi8d256_qsi6c16_4x1vl_rvv(
            mr, nr, k, k_idx, d, a, b, sa, ldsa, sums, ldsum, sb, ldsb,
            c, bias, ldc, ldd, lo, hi, clamp);
        return;
    }
    if (q6_mode < 0) {
        for (size_t row = 0; row < mr; ++row)
            tqt_qsi6c16_compute_rows<false>(row, mr, nr, k, k_idx, d, a, b, sa, ldsa,
                                            sums, ldsum, sb, ldsb, c, bias, ldc, ldd,
                                            lo, hi, clamp);
        return;
    }
    ++shared.panels;
    shared.rows += mr;
    shared.saved_passes += mr >= 3; // Stock visits each panel once per pair of rows.
    if (mr == 4)
        q6_panel<4>(nr, d, a, b, sa, ldsa, sb, ldsb, c, ldc, ldd);
    else if (mr == 3)
        q6_panel<3>(nr, d, a, b, sa, ldsa, sb, ldsb, c, ldc, ldd);
    else
        q6_panel<2>(nr, d, a, b, sa, ldsa, sb, ldsb, c, ldc, ldd);
}

#define tqt_compute_tile_kernel_gemm_qsi8d256_qsi6c16_4x1vl_rvv torq_q6_compute
