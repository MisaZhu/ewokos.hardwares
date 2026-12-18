// SPDX-License-Identifier: Apache-2.0
#pragma once

/* Included only when building TORQ-Tile's qau4c32p 4x1VL translation unit.
 * Keep its public entry point, packers, 4-row traversal and stock kernel.
 * Specialize only the unbounded 256-column panels used by this backend. */
#include <riscv_vector.h>
#include "src/gemm/gemm_i8_u4/tqt_kernel_gemm_qsi8d256_qau4c32_4x1vl_rvv.h"
#include "toqr.h"

static bool share_weights = true;
static struct torq_q4_stats shared;

extern "C" void torq_q4_enable(int enabled)
{
    share_weights = enabled != 0;
}

extern "C" struct torq_q4_stats torq_q4_stats(void)
{
    return shared;
}

extern "C" void torq_q4_reset(void)
{
    shared = {};
}

/* Center U4 at 8 so a 32-value dot fits in signed i16, even at the
 * activation limit: 32 * 127 * 8 = 32512. Restore 8 * sum(a) on widening
 * before applying exactly the same FP32 operations as TORQ-Tile. */
static inline vfloat32m4_t finish_group(vfloat32m4_t acc, vint16m2_t dot,
                                        float sa, const int16_t *sums,
                                        vfloat32m4_t scale, size_t vl)
{
    const int sum = sums[0] + sums[1];
    vint32m4_t wide = __riscv_vwadd_vx_i32m4(dot, (int16_t)(8 * sum), vl);
    vfloat32m4_t f = __riscv_vfcvt_f_x_v_f32m4(wide, vl);
    return __riscv_vfmacc_vv_f32m4(acc, __riscv_vfmul_vf_f32m4(f, sa, vl), scale, vl);
}

static inline vfloat32m4_t subtract_min(vfloat32m4_t acc, float sa, const int16_t *sums,
                                        vfloat32m4_t minimum, size_t vl)
{
    return __riscv_vfnmsac_vf_f32m4(acc, sa * (float)(sums[0] + sums[1]), minimum, vl);
}

static inline void store_row(vfloat32m4_t acc, const float *c, float *d,
                             size_t row, size_t ldc, size_t ldd, size_t vl)
{
    if (c)
        acc = __riscv_vfadd_vv_f32m4(acc, __riscv_vle32_v_f32m4(c + row * ldc, vl), vl);
    __riscv_vse32_v_f32m4(d + row * ldd, acc, vl);
}

// Use the first pair to initialize the accumulators. The remaining
// pairs reuse them without keeping a zero vector live across the group.
template <size_t M, bool First>
static inline void q4_pair(size_t vl, const int8_t *a, const uint8_t *b,
                           vint16m2_t &s0, vint16m2_t &s1, vint16m2_t &s2, vint16m2_t &s3)
{
    // One weight load and one nibble split serve all M token rows.
    vuint8m1_t w = __riscv_vle8_v_u8m1(b, vl);
    vint8m1_t lo = __riscv_vreinterpret_v_u8m1_i8m1(__riscv_vand_vx_u8m1(w, 15, vl));
    vint8m1_t hi = __riscv_vreinterpret_v_u8m1_i8m1(__riscv_vsrl_vx_u8m1(w, 4, vl));
    lo = __riscv_vsub_vx_i8m1(lo, 8, vl);
    hi = __riscv_vsub_vx_i8m1(hi, 8, vl);
    if constexpr (First) {
        s0 = __riscv_vwmul_vx_i16m2(lo, a[0], vl);
        s1 = __riscv_vwmul_vx_i16m2(lo, a[1], vl);
        if constexpr (M >= 3) s2 = __riscv_vwmul_vx_i16m2(lo, a[2], vl);
        if constexpr (M == 4) s3 = __riscv_vwmul_vx_i16m2(lo, a[3], vl);
    } else {
        s0 = __riscv_vwmacc_vx_i16m2(s0, a[0], lo, vl);
        s1 = __riscv_vwmacc_vx_i16m2(s1, a[1], lo, vl);
        if constexpr (M >= 3) s2 = __riscv_vwmacc_vx_i16m2(s2, a[2], lo, vl);
        if constexpr (M == 4) s3 = __riscv_vwmacc_vx_i16m2(s3, a[3], lo, vl);
    }
    s0 = __riscv_vwmacc_vx_i16m2(s0, a[M], hi, vl);
    s1 = __riscv_vwmacc_vx_i16m2(s1, a[M + 1], hi, vl);
    if constexpr (M >= 3) s2 = __riscv_vwmacc_vx_i16m2(s2, a[M + 2], hi, vl);
    if constexpr (M == 4) s3 = __riscv_vwmacc_vx_i16m2(s3, a[M + 3], hi, vl);
}

template <size_t M>
static void q4_panel(size_t vl, float *d, const int8_t *a, const uint8_t *b,
                     const float *sa, size_t ldsa, const int16_t *sums, size_t ldsum,
                     const float *sb, const float *minimum, size_t ldsb,
                     const float *c, size_t ldc, size_t ldd)
{
    vfloat32m4_t f0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
    vfloat32m4_t f1 = f0, f2 = f0, f3 = f0;
    for (size_t g = 0; g < 8; ++g) {
        vint16m2_t s0, s1, s2, s3;
        q4_pair<M, true>(vl, a, b, s0, s1, s2, s3);
        for (size_t p = 1; p < 16; ++p)
            q4_pair<M, false>(vl, a + 2 * p * M, b + p * vl, s0, s1, s2, s3);
        a += 32 * M;
        b += 16 * vl;
        const ptrdiff_t stride = ldsb * sizeof(float);
        const int16_t *sg = sums + 2 * g;
        vfloat32m4_t scale = __riscv_vlse32_v_f32m4(sb + g, stride, vl);
        f0 = finish_group(f0, s0, sa[0], sg, scale, vl);
        f1 = finish_group(f1, s1, sa[ldsa], sg + ldsum, scale, vl);
        if constexpr (M >= 3) f2 = finish_group(f2, s2, sa[2 * ldsa], sg + 2 * ldsum, scale, vl);
        if constexpr (M == 4) f3 = finish_group(f3, s3, sa[3 * ldsa], sg + 3 * ldsum, scale, vl);
        vfloat32m4_t zero = __riscv_vlse32_v_f32m4(minimum + g, stride, vl);
        f0 = subtract_min(f0, sa[0], sg, zero, vl);
        f1 = subtract_min(f1, sa[ldsa], sg + ldsum, zero, vl);
        if constexpr (M >= 3) f2 = subtract_min(f2, sa[2 * ldsa], sg + 2 * ldsum, zero, vl);
        if constexpr (M == 4) f3 = subtract_min(f3, sa[3 * ldsa], sg + 3 * ldsum, zero, vl);
    }
    store_row(f0, c, d, 0, ldc, ldd, vl);
    store_row(f1, c, d, 1, ldc, ldd, vl);
    if constexpr (M >= 3) store_row(f2, c, d, 2, ldc, ldd, vl);
    if constexpr (M == 4) store_row(f3, c, d, 3, ldc, ldd, vl);
}

static inline void torq_q4_compute(
    size_t mr, size_t nr, size_t k, size_t k_idx, float *d, const int8_t *a,
    const uint8_t *b, const float *sa, size_t ldsa, const int16_t *sums,
    size_t ldsum, const float *sb, const float *minimum, size_t ldsb, const float *c,
    const float *bias, size_t ldc, size_t ldd, float lo, float hi, bool clamp)
{
    if (!share_weights || mr < 2 || mr > 4 || k != 256 || k_idx || bias || clamp) {
        tqt_compute_tile_kernel_gemm_qsi8d256_qau4c32_4x1vl_rvv(
            mr, nr, k, k_idx, d, a, b, sa, ldsa, sums, ldsum, sb, minimum, ldsb,
            c, bias, ldc, ldd, lo, hi, clamp);
        return;
    }
    ++shared.panels;
    shared.rows += mr;
    if (mr == 4)
        q4_panel<4>(nr, d, a, b, sa, ldsa, sums, ldsum, sb, minimum, ldsb, c, ldc, ldd);
    else if (mr == 3)
        q4_panel<3>(nr, d, a, b, sa, ldsa, sums, ldsum, sb, minimum, ldsb, c, ldc, ldd);
    else
        q4_panel<2>(nr, d, a, b, sa, ldsa, sums, ldsum, sb, minimum, ldsb, c, ldc, ldd);
}

// The upstream header above is guarded by pragma once. Only the driver's
// subsequent call site sees this binding. No change to the fetched sources.
#define tqt_compute_tile_kernel_gemm_qsi8d256_qau4c32_4x1vl_rvv torq_q4_compute
