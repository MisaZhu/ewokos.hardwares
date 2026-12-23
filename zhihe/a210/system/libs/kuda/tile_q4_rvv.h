// SPDX-License-Identifier: Apache-2.0
#pragma once

/* Included only when building TORQ-Tile's qau4c32p 4x1VL translation unit.
 * Reuse its activation panels, epilogue and stock row kernel. The A210
 * wide path consumes two adjacent packed panels for a 256-column block. */
#include <riscv_vector.h>
#include "src/gemm/gemm_i8_u4/tqt_kernel_gemm_qsi8d256_qau4c32_4x1vl_rvv.h"
#include "toqr.h"
#include "tile_gemv_rvv.h"

static int q4_mode = TORQ_Q4_WIDE;
static struct torq_q4_stats shared;

extern "C" void torq_q4_enable(int mode)
{
    q4_mode = mode;
}

extern "C" int torq_q4_mode_get(void)
{
    return q4_mode;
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
    if (q4_mode == TORQ_Q4_SERIAL || mr < 2 || mr > 4 || k != 256 || k_idx || bias || clamp) {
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

/* Compute once per activation block, outside the output-tile loop. */
extern "C" void torq_q4_prepare(struct torq_q4_corrections *fix, size_t m,
                                const float *sa, const int16_t *sums)
{
    for (size_t g = 0; g < 8; ++g) {
        for (size_t i = 0; i < m; ++i) {
            const int16_t *pair = sums + i * 16 + 2 * g;
            int sum = pair[0] + pair[1];
            fix->center[g][i] = (int16_t)(8 * sum);
            fix->scaled_sum[g][i] = sa[i] * (float)sum;
        }
    }
}

static inline void accumulate_wide(float *partial, size_t group, vint16m2_t dot,
                                   int16_t center, float sa, float scaled_sum,
                                   vfloat32m4_t scale, vfloat32m4_t minimum, size_t vl)
{
    vfloat32m4_t acc = group ? __riscv_vle32_v_f32m4(partial, vl)
                             : __riscv_vfmv_v_f_f32m4(0.0f, vl);
    vint32m4_t wide = __riscv_vwadd_vx_i32m4(dot, center, vl);
    vfloat32m4_t f = __riscv_vfcvt_f_x_v_f32m4(wide, vl);
    acc = __riscv_vfmacc_vv_f32m4(acc, __riscv_vfmul_vf_f32m4(f, sa, vl), scale, vl);
    acc = __riscv_vfnmsac_vf_f32m4(acc, scaled_sum, minimum, vl);
    __riscv_vse32_v_f32m4(partial, acc, vl);
}

static inline vfloat32m4_t load_group(const float *values, size_t g, size_t col,
                                      size_t nr, size_t vl, int grouped)
{
    if (grouped)
        return __riscv_vle32_v_f32m4(values + g * nr + col, vl);
    return __riscv_vlse32_v_f32m4(values + col * 8 + g, 8 * sizeof(float), vl);
}

/* Keep the eight full-width INT16 dots in registers. A bounded 1 KiB
 * scratch holds FP32 partial sums between groups so the inner loop can
 * consume both packed activation panels without splitting the weight load. */
template <size_t M>
static void wide_panel(size_t nr, const int8_t *a, const uint8_t *b, const float *sa,
                       const struct torq_q4_corrections *fix, const float *scale,
                       const float *c, float *d, size_t ld, int grouped)
{
    constexpr size_t tail = M - 4;
    constexpr size_t step = 32;
    float partial[M][step];
    for (size_t first = 0; first < nr;) {
        size_t n = nr - first < step ? nr - first : step;
        size_t vl = __riscv_vsetvl_e8m1(n);
        for (size_t g = 0; g < 8; ++g) {
            const int8_t *x = a + g * 32 * 4;
            const int8_t *y = a + 4 * 256 + g * 32 * tail;
            const int16_t *z = fix->center[g];
            /* Start at -8*sum(a) so each signed scalar can multiply an
             * unsigned nibble directly. At any point the coefficients are
             * q-8 or -8, hence every partial sum fits in signed INT16. */
            vint16m2_t s0 = __riscv_vmv_v_x_i16m2(-z[0], vl);
            vint16m2_t s1 = __riscv_vmv_v_x_i16m2(-z[1], vl);
            vint16m2_t s2 = __riscv_vmv_v_x_i16m2(-z[2], vl);
            vint16m2_t s3 = __riscv_vmv_v_x_i16m2(-z[3], vl);
            vint16m2_t s4 = __riscv_vmv_v_x_i16m2(-z[4], vl);
            vint16m2_t s5, s6, s7;
            if constexpr (M >= 6) s5 = __riscv_vmv_v_x_i16m2(-z[5], vl);
            if constexpr (M >= 7) s6 = __riscv_vmv_v_x_i16m2(-z[6], vl);
            if constexpr (M == 8) s7 = __riscv_vmv_v_x_i16m2(-z[7], vl);
            for (size_t p = 0; p < 16; ++p, x += 8, y += 2 * tail) {
                vuint8m1_t w = __riscv_vle8_v_u8m1(b + (16 * g + p) * nr + first, vl);
                vuint8m1_t lo = __riscv_vand_vx_u8m1(w, 15, vl);
                vuint8m1_t hi = __riscv_vsrl_vx_u8m1(w, 4, vl);
                s0 = __riscv_vwmaccsu_vx_i16m2(s0, x[0], lo, vl);
                s1 = __riscv_vwmaccsu_vx_i16m2(s1, x[1], lo, vl);
                s2 = __riscv_vwmaccsu_vx_i16m2(s2, x[2], lo, vl);
                s3 = __riscv_vwmaccsu_vx_i16m2(s3, x[3], lo, vl);
                s4 = __riscv_vwmaccsu_vx_i16m2(s4, y[0], lo, vl);
                if constexpr (M >= 6) s5 = __riscv_vwmaccsu_vx_i16m2(s5, y[1], lo, vl);
                if constexpr (M >= 7) s6 = __riscv_vwmaccsu_vx_i16m2(s6, y[2], lo, vl);
                if constexpr (M == 8) s7 = __riscv_vwmaccsu_vx_i16m2(s7, y[3], lo, vl);
                s0 = __riscv_vwmaccsu_vx_i16m2(s0, x[4], hi, vl);
                s1 = __riscv_vwmaccsu_vx_i16m2(s1, x[5], hi, vl);
                s2 = __riscv_vwmaccsu_vx_i16m2(s2, x[6], hi, vl);
                s3 = __riscv_vwmaccsu_vx_i16m2(s3, x[7], hi, vl);
                s4 = __riscv_vwmaccsu_vx_i16m2(s4, y[tail], hi, vl);
                if constexpr (M >= 6) s5 = __riscv_vwmaccsu_vx_i16m2(s5, y[tail + 1], hi, vl);
                if constexpr (M >= 7) s6 = __riscv_vwmaccsu_vx_i16m2(s6, y[tail + 2], hi, vl);
                if constexpr (M == 8) s7 = __riscv_vwmaccsu_vx_i16m2(s7, y[tail + 3], hi, vl);
            }
            vfloat32m4_t sc = load_group(scale, g, first, nr, vl, grouped);
            vfloat32m4_t mn = load_group(scale + 8 * nr, g, first, nr, vl, grouped);
            const float *sum = fix->scaled_sum[g];
            accumulate_wide(partial[0], g, s0, z[0], sa[0], sum[0], sc, mn, vl);
            accumulate_wide(partial[1], g, s1, z[1], sa[1], sum[1], sc, mn, vl);
            accumulate_wide(partial[2], g, s2, z[2], sa[2], sum[2], sc, mn, vl);
            accumulate_wide(partial[3], g, s3, z[3], sa[3], sum[3], sc, mn, vl);
            accumulate_wide(partial[4], g, s4, z[4], sa[4], sum[4], sc, mn, vl);
            if constexpr (M >= 6)
                accumulate_wide(partial[5], g, s5, z[5], sa[5], sum[5], sc, mn, vl);
            if constexpr (M >= 7)
                accumulate_wide(partial[6], g, s6, z[6], sa[6], sum[6], sc, mn, vl);
            if constexpr (M == 8)
                accumulate_wide(partial[7], g, s7, z[7], sa[7], sum[7], sc, mn, vl);
        }
        for (size_t i = 0; i < M; ++i)
            store_row(__riscv_vle32_v_f32m4(partial[i], vl), c ? c + first : nullptr,
                      d + first, i, ld, ld, vl);
        first += vl;
    }
}

extern "C" void torq_q4_wide(size_t m, size_t nr, const int8_t *a, const uint8_t *b,
                             const float *sa, const struct torq_q4_corrections *fix,
                             const float *scale, const float *c, float *d, size_t ld, int grouped)
{
    ++shared.panels;
    ++shared.wide_panels;
    shared.rows += m;
    shared.wide_rows += m;
    if (m == 8)
        wide_panel<8>(nr, a, b, sa, fix, scale, c, d, ld, grouped);
    else if (m == 7)
        wide_panel<7>(nr, a, b, sa, fix, scale, c, d, ld, grouped);
    else if (m == 6)
        wide_panel<6>(nr, a, b, sa, fix, scale, c, d, ld, grouped);
    else
        wide_panel<5>(nr, a, b, sa, fix, scale, c, d, ld, grouped);
}

/* For a group-major scale cache keep TORQ-Tile's single-row dot and
 * epilogue. Only the addresses and stride of its scale loads change. */
extern "C" void torq_q4_single(size_t nr, const int8_t *a, const uint8_t *b, float sa,
                               const int16_t *sums, const float *scale, const float *c, float *d)
{
    tqt_qsi8d256_qau4c32_init_f32(nr);
    for (size_t g = 0; g < 8; ++g) {
        tqt_qsi8d256_qau4c32_init_i32(nr);
        for (size_t p = 0; p < 16; ++p) {
            const size_t i = g * 16 + p;
            tqt_qsi8d256_qau4c32_dot_u4_pair(nr, b + i * nr, a[2 * i], a[2 * i + 1]);
        }
        tqt_qsi8d256_qau4c32_accumulate_group(nr, sa, scale + g * nr, sizeof(float));
        float sum = sa * (float)(sums[g * 2] + sums[g * 2 + 1]);
        tqt_qsi8d256_qau4c32_apply_real_zero(nr, sum, scale + (8 + g) * nr, sizeof(float));
    }
    tqt_qsi8d256_qau4c32_epilogue_f32(nr, d, c, nullptr, 0.0f, 0.0f, false);
}

/* One TORQ-Tile 1VL panel. Each nibble stream has just 16 products
 * (16 * 127 * 15 = 30480). Keep the streams independent in i16 until
 * the group boundary, where the full dot needs i32. */
extern "C" void torq_q4_gemv(size_t nr, const int8_t *a, const uint8_t *b, float sa,
                            const int16_t *sums, const float *scale,
                            const float *c, float *d, int grouped)
{
    const bool full = nr == __riscv_vsetvlmax_e8m1();
    vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, nr);
    for (size_t g = 0; g < 8; ++g) {
        vint16m2_t even = __riscv_vmv_v_x_i16m2(0, nr);
        vint16m2_t odd = even;
        if (full) {
            /* Two loads cover all 16 packed pairs for a full tile. */
            for (size_t j = 0; j < 2; ++j) {
                const int8_t *x = a + 16 * j;
                vuint8m8_t w = __riscv_vle8_v_u8m8(b + 8 * nr * j, 8 * nr);
                vuint8m8_t lo = __riscv_vand_vx_u8m8(w, 15, 8 * nr);
                vuint8m8_t hi = __riscv_vsrl_vx_u8m8(w, 4, 8 * nr);
                even = torq_dot4(even, __riscv_vget_v_u8m8_u8m4(lo, 0), x, 2, nr);
                odd = torq_dot4(odd, __riscv_vget_v_u8m8_u8m4(hi, 0), x + 1, 2, nr);
                even = torq_dot4(even, __riscv_vget_v_u8m8_u8m4(lo, 1), x + 8, 2, nr);
                odd = torq_dot4(odd, __riscv_vget_v_u8m8_u8m4(hi, 1), x + 9, 2, nr);
            }
        } else {
#pragma GCC unroll 4
            for (size_t i = 0; i < 16; ++i) {
                vuint8m1_t pair = __riscv_vle8_v_u8m1(b + i * nr, nr);
                vuint8m1_t lo = __riscv_vand_vx_u8m1(pair, 15, nr);
                vuint8m1_t hi = __riscv_vsrl_vx_u8m1(pair, 4, nr);
                even = __riscv_vwmaccsu_vx_i16m2(even, a[2 * i], lo, nr);
                odd = __riscv_vwmaccsu_vx_i16m2(odd, a[2 * i + 1], hi, nr);
            }
        }
        a += 32;
        b += 16 * nr;
        vint32m4_t dot = __riscv_vwadd_vv_i32m4(even, odd, nr);
        vfloat32m4_t f = __riscv_vfcvt_f_x_v_f32m4(dot, nr);
        vfloat32m4_t sc = load_group(scale, g, 0, nr, nr, grouped);
        vfloat32m4_t mn = load_group(scale + 8 * nr, g, 0, nr, nr, grouped);
        acc = __riscv_vfmacc_vv_f32m4(acc, __riscv_vfmul_vf_f32m4(f, sa, nr), sc, nr);
        acc = subtract_min(acc, sa, sums + 2 * g, mn, nr);
    }
    store_row(acc, c, d, 0, nr, nr, nr);
}

// The upstream header above is guarded by pragma once. Only the driver's
// subsequent call site sees this binding. No change to the fetched sources.
#define tqt_compute_tile_kernel_gemm_qsi8d256_qau4c32_4x1vl_rvv torq_q4_compute
