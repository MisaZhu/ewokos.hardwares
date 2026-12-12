// SPDX-License-Identifier: Apache-2.0

#include <float.h>
#include <math.h>
#include <riscv_vector.h>
#include <stdint.h>

#include "src/common/tqt_math_rvv.h"
#include "tile_attention_rvv.h"

static float reduce_sum(vfloat32m4_t values, size_t vl)
{
    vfloat32m1_t zero = __riscv_vfmv_s_f_f32m1(0.0f, 1);
    return __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(values, zero, vl));
}

static float dot(const float *a, const float *b, size_t n)
{
    size_t lanes = __riscv_vsetvl_e32m4(n);
    vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
    for (size_t i = 0, vl; i < n; i += vl) {
        vl = __riscv_vsetvl_e32m4(n - i);
        vfloat32m4_t av = __riscv_vle32_v_f32m4(a + i, vl);
        vfloat32m4_t bv = __riscv_vle32_v_f32m4(b + i, vl);
        acc = __riscv_vfmacc_vv_f32m4_tu(acc, av, bv, vl);
    }
    return reduce_sum(acc, lanes);
}

static float softmax_weights(float *scores, size_t n, float max_score)
{
    size_t lanes = __riscv_vsetvl_e32m4(n);
    vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
    for (size_t i = 0, vl; i < n; i += vl) {
        vl = __riscv_vsetvl_e32m4(n - i);
        vfloat32m4_t s = __riscv_vle32_v_f32m4(scores + i, vl);
        vfloat32m4_t w = tqt_vexp_f32m4(__riscv_vfsub_vf_f32m4(s, max_score, vl), vl);
        __riscv_vse32_v_f32m4(scores + i, w, vl);
        acc = __riscv_vfadd_vv_f32m4_tu(acc, acc, w, vl);
    }
    return reduce_sum(acc, lanes);
}

static void weighted_values(const float *v, const float *weights, float *out, size_t n,
                            size_t hd, size_t kv_stride, float inv_sum)
{
    for (size_t i = 0, vl; i < hd; i += vl) {
        vl = __riscv_vsetvl_e32m4(hd - i);
        vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, vl);
        for (size_t p = 0; p < n; ++p) {
            vfloat32m4_t vp = __riscv_vle32_v_f32m4(v + p * kv_stride + i, vl);
            /* weights 由 softmax 向量写落 L2;标量读 weights[p] 会命中 L1 旧副本,
               改用向量 load(旁路 L1 直取 L2)拿新权重再广播。 */
            float wp = __riscv_vfmv_f_s_f32m1_f32(
                __riscv_vle32_v_f32m1(weights + p, 1));
            acc = __riscv_vfmacc_vf_f32m4(acc, wp, vp, vl);
        }
        __riscv_vse32_v_f32m4(out + i, __riscv_vfmul_vf_f32m4(acc, inv_sum, vl), vl);
    }
}

int toqr_tile_attention_gqa(const float *q, const float *k, const float *v, float *out,
                            int heads, int active_heads, int kv_heads, int hd, int plen, float scale)
{
    /* A100 blob 无 libc:静态 scratch(.bss,上传前由用户态清零)。 */
    static float scores[16384];
    if (plen > (int)(sizeof(scores) / sizeof(scores[0])))
        return 0;

    size_t kv_stride = (size_t)kv_heads * hd;
    int heads_per_group = heads / kv_heads;
    for (int h = 0; h < active_heads; ++h) {
        size_t kv_offset = (size_t)(h / heads_per_group) * hd;
        size_t q_offset = (size_t)h * hd;
        float max_score = -FLT_MAX;

        for (int p = 0; p < plen; ++p) {
            float s = scale * dot(q + q_offset, k + (size_t)p * kv_stride + kv_offset, hd);
            /* scores 用向量 store 直落 L2(与后续 softmax 向量读同侧),避免
               标量写落 L1 而向量读旁路 L1 拿到代码窗 DRAM 旧值。 */
            __riscv_vse32_v_f32m1(scores + p,
                                  __riscv_vfmv_s_f_f32m1(s, 1), 1);
            if (s > max_score)
                max_score = s;
        }
        float sum = softmax_weights(scores, plen, max_score);
        weighted_values(v + kv_offset, scores, out + q_offset, plen, hd, kv_stride, 1.0f / sum);
    }
    return 1;
}

static void rotate(float *x, size_t pairs, ptrdiff_t step, ptrdiff_t second,
                   const float *cosines, const float *sines)
{
    ptrdiff_t stride = step * (ptrdiff_t)sizeof(float);
    for (size_t j = 0, vl; j < pairs; j += vl) {
        vl = __riscv_vsetvl_e32m4(pairs - j);
        float *a = x + (ptrdiff_t)j * step;
        vfloat32m4_t first = __riscv_vlse32_v_f32m4(a, stride, vl);
        vfloat32m4_t last = __riscv_vlse32_v_f32m4(a + second, stride, vl);
        vfloat32m4_t c = __riscv_vle32_v_f32m4(cosines + j, vl);
        vfloat32m4_t s = __riscv_vle32_v_f32m4(sines + j, vl);
        vfloat32m4_t ac = __riscv_vfmul_vv_f32m4(first, c, vl);
        vfloat32m4_t bs = __riscv_vfmul_vv_f32m4(last, s, vl);
        vfloat32m4_t bc = __riscv_vfmul_vv_f32m4(last, c, vl);
        vfloat32m4_t as = __riscv_vfmul_vv_f32m4(first, s, vl);
        __riscv_vsse32_v_f32m4(a, stride, __riscv_vfsub_vv_f32m4(ac, bs, vl), vl);
        __riscv_vsse32_v_f32m4(a + second, stride, __riscv_vfadd_vv_f32m4(as, bc, vl), vl);
    }
}

int toqr_tile_rope(float *x, int rows, int cols, int heads, int pos0, float base,
                   const float *freq, size_t pairs, int split_half)
{
    enum { COEFFICIENT_TILE = 64 };
    float cosines[COEFFICIENT_TILE];
    float sines[COEFFICIENT_TILE];
    size_t half = (size_t)cols / 2;
    ptrdiff_t step = split_half ? 1 : 2;
    ptrdiff_t second = split_half ? (ptrdiff_t)half : 1;

    if (!pairs)
        return 1;
    size_t last_row = (pairs - 1) / half;
    size_t last_pairs = pairs - last_row * half;
    for (size_t start = 0; start <= last_row; start += (size_t)heads) {
        size_t end = start + (size_t)heads;
        if (end > (size_t)rows)
            end = (size_t)rows;
        if (end > last_row + 1)
            end = last_row + 1;
        float pos = (float)((int64_t)pos0 + (int64_t)(start / (size_t)heads));

        /* Every query/key head at one token shares the same angles. */
        size_t group_pairs = start == last_row ? last_pairs : half;
        for (size_t j0 = 0; j0 < group_pairs; j0 += COEFFICIENT_TILE) {
            size_t n = group_pairs - j0;
            if (n > COEFFICIENT_TILE)
                n = COEFFICIENT_TILE;
            for (size_t i = 0; i < n; ++i) {
                size_t j = j0 + i;
                float f = powf(base, -(float)(2 * j) / (float)cols);
                if (freq)
                    f /= freq[j];
                float angle = pos * f;
                cosines[i] = cosf(angle);
                sines[i] = sinf(angle);
            }
            for (size_t r = start; r < end; ++r) {
                size_t row_pairs = r == last_row ? last_pairs : half;
                if (j0 >= row_pairs)
                    continue;
                size_t count = row_pairs - j0;
                if (count > n)
                    count = n;
                rotate(x + r * cols + (ptrdiff_t)j0 * step, count, step, second, cosines, sines);
            }
        }
    }
    return 1;
}
