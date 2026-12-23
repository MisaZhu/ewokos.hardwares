// SPDX-License-Identifier: Apache-2.0

#include <float.h>
#include <math.h>
#include <riscv_vector.h>
#include <stdint.h>

#include "src/common/tqt_math_rvv.h"
#include "src/gemm/gemm_f32_f32/sgemm_f32_f32_f32/tqt_sgemm_f32_f32_f32_8x3vl_rvv.h"
#include "profile.h"
#include "tile_attention_rvv.h"

/* Keep counter reads outside the key, feature and softmax loops. */
static inline void record_part(uint64_t *start, uint64_t *ticks)
{
    uint64_t now = fine_cnt_read();
    *ticks += now - *start;
    *start = now;
}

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
            acc = __riscv_vfmacc_vf_f32m4(acc, weights[p], vp, vl);
        }
        __riscv_vse32_v_f32m4(out + i, __riscv_vfmul_vf_f32m4(acc, inv_sum, vl), vl);
    }
}

void toqr_tile_attention_gqa(const float *q, const float *k, const float *v, float *out,
                             int heads, int active_heads, int kv_heads, int hd, int plen,
                             float scale, float *scores)
{
    size_t kv_stride = (size_t)kv_heads * hd;
    int heads_per_group = heads / kv_heads;
    struct torq_phase *phase = torq_profile_current();
    for (int h = 0; h < active_heads; ++h) {
        size_t kv_offset = (size_t)(h / heads_per_group) * hd;
        size_t q_offset = (size_t)h * hd;
        float max_score = -FLT_MAX;
        uint64_t start = phase ? fine_cnt_read() : 0;

        for (int p = 0; p < plen; ++p) {
            float s = scale * dot(q + q_offset, k + (size_t)p * kv_stride + kv_offset, hd);
            scores[p] = s;
            if (s > max_score)
                max_score = s;
        }
        if (phase) record_part(&start, &phase->qk_ticks);
        float sum = softmax_weights(scores, plen, max_score);
        if (phase) record_part(&start, &phase->softmax_ticks);
        weighted_values(v + kv_offset, scores, out + q_offset, plen, hd, kv_stride, 1.0f / sum);
        if (phase) record_part(&start, &phase->pv_ticks);
    }
}

struct query {
    const float *q;
    float *scores, *out;
    size_t length;
    float peak, inv_sum;
};

static inline void score(struct query *r, size_t p, float value)
{
    r->scores[p] = value;
    if (value > r->peak)
        r->peak = value;
}

/* For complete tiles and aligned head widths (including Qwen3's 128),
 * keep VL and tail policy fixed for the whole dot product. */
static void score_full(struct query *r, const float *keys, size_t stride,
                       size_t hd, size_t vl, float scale)
{
    const float *q0 = r[0].q, *q1 = r[1].q, *q2 = r[2].q, *q3 = r[3].q;
    for (size_t p = 0; p < r[0].length; ++p) {
        const float *k = keys + p * stride;
        vfloat32m4_t a = __riscv_vfmv_v_f_f32m4(0.0f, vl);
        vfloat32m4_t b = a, c = a, d = a;
        for (size_t i = 0; i < hd; i += vl) {
            vfloat32m4_t key = __riscv_vle32_v_f32m4(k + i, vl);
            a = __riscv_vfmacc_vv_f32m4(a, __riscv_vle32_v_f32m4(q0 + i, vl), key, vl);
            b = __riscv_vfmacc_vv_f32m4(b, __riscv_vle32_v_f32m4(q1 + i, vl), key, vl);
            c = __riscv_vfmacc_vv_f32m4(c, __riscv_vle32_v_f32m4(q2 + i, vl), key, vl);
            d = __riscv_vfmacc_vv_f32m4(d, __riscv_vle32_v_f32m4(q3 + i, vl), key, vl);
        }
        score(r, p, scale * reduce_sum(a, vl));
        score(r + 1, p, scale * reduce_sum(b, vl));
        score(r + 2, p, scale * reduce_sum(c, vl));
        score(r + 3, p, scale * reduce_sum(d, vl));
    }
}

/* Short query or feature tails keep the same lane partition and reduction
 * as dot(), including lanes left untouched by a partial last vector. */
static void score_tail(struct query *r, size_t count, const float *keys,
                       size_t stride, size_t hd, size_t lanes, float scale)
{
    for (size_t p = 0; p < r[0].length; ++p) {
        const float *k = keys + p * stride;
        vfloat32m4_t a = __riscv_vfmv_v_f_f32m4(0.0f, lanes);
        vfloat32m4_t b = a, c = a, d = a;
        for (size_t i = 0, vl; i < hd; i += vl) {
            vl = __riscv_vsetvl_e32m4(hd - i);
            vfloat32m4_t key = __riscv_vle32_v_f32m4(k + i, vl);
            a = __riscv_vfmacc_vv_f32m4_tu(a, __riscv_vle32_v_f32m4(r[0].q + i, vl), key, vl);
            if (count > 1)
                b = __riscv_vfmacc_vv_f32m4_tu(b, __riscv_vle32_v_f32m4(r[1].q + i, vl), key, vl);
            if (count > 2)
                c = __riscv_vfmacc_vv_f32m4_tu(c, __riscv_vle32_v_f32m4(r[2].q + i, vl), key, vl);
            if (count > 3)
                d = __riscv_vfmacc_vv_f32m4_tu(d, __riscv_vle32_v_f32m4(r[3].q + i, vl), key, vl);
        }
        score(r, p, scale * reduce_sum(a, lanes));
        if (count > 1) score(r + 1, p, scale * reduce_sum(b, lanes));
        if (count > 2) score(r + 2, p, scale * reduce_sum(c, lanes));
        if (count > 3) score(r + 3, p, scale * reduce_sum(d, lanes));
    }
}

static void score_tile(struct query *r, size_t count, const float *keys,
                       size_t stride, size_t hd, float scale)
{
    const size_t common = r[0].length;
    const size_t lanes = __riscv_vsetvl_e32m4(hd);
    if (count == TORQ_GQA_TILE && hd % lanes == 0)
        score_full(r, keys, stride, hd, lanes, scale);
    else
        score_tail(r, count, keys, stride, hd, lanes, scale);
    /* At most three extra positions on the causal diagonal. Never read a
     * later token into an earlier query's softmax or value sum. */
    for (size_t j = 0; j < count; ++j) {
        for (size_t p = common; p < r[j].length; ++p)
            score(r + j, p, scale * dot(r[j].q, keys + p * stride, hd));
    }
}

static inline size_t smaller(size_t a, size_t b)
{
    return a < b ? a : b;
}

static void copy_head(float *dst, const float *src, size_t hd)
{
    for (size_t i = 0, vl; i < hd; i += vl) {
        vl = __riscv_vsetvl_e32m4(hd - i);
        __riscv_vse32_v_f32m4(dst + i, __riscv_vle32_v_f32m4(src + i, vl), vl);
    }
}

/* Both pointers start at the first changed token. The source has
 * [token,head,feature] order and the mirror has [head,token,feature]. */
void torq_copy_values(float *dst, const float *src, size_t rows,
                      size_t kv_heads, size_t hd, size_t capacity)
{
    for (size_t t = 0; t < rows; ++t)
        for (size_t h = 0; h < kv_heads; ++h)
            copy_head(dst + (h * capacity + t) * hd, src + (t * kv_heads + h) * hd, hd);
}

/* Q [queries,hd] times K [hd,history]. Read one contiguous head from the
 * public KV cache at a time. The strided stores stay in a small local block.
 * Each SGEMM lane then accumulates one token without a horizontal dot sum. */
static void score_blocks(struct query *r, size_t count, const float *keys,
                         size_t stride, size_t hd, float scale, size_t pitch,
                         float *q, float *block, struct torq_phase *phase, uint64_t *start)
{
    const size_t common = r[0].length;
    for (size_t j = 0; j < count; ++j)
        copy_head(q + j * hd, r[j].q, hd);
    for (size_t pos = 0; pos < common; pos += TORQ_GQA_BLOCK) {
        size_t n = smaller(TORQ_GQA_BLOCK, common - pos);
        for (size_t p = 0; p < n; ++p) {
            const float *src = keys + (pos + p) * stride;
            for (size_t i = 0, vl; i < hd; i += vl) {
                vl = __riscv_vsetvl_e32m4(hd - i);
                vfloat32m4_t row = __riscv_vle32_v_f32m4(src + i, vl);
                __riscv_vsse32_v_f32m4(block + i * n + p, n * sizeof(float), row, vl);
            }
        }
        if (phase) {
            ++phase->k_blocks;
            record_part(start, &phase->k_pack_ticks);
        }
        tqt_run_sgemm_f32_f32_f32_8x3vl_rvv(count, n, hd, q, hd, 0, block, n, 0,
                                              NULL, 0, r[0].scores + pos, pitch, scale, 0.0f);
        if (phase) record_part(start, &phase->qk_ticks);
    }
    for (size_t j = 0; j < count; ++j) {
        const size_t lanes = __riscv_vsetvl_e32m4(common);
        vfloat32m4_t maxima = __riscv_vfmv_v_f_f32m4(-FLT_MAX, lanes);
        for (size_t p = 0, vl; p < common; p += vl) {
            vl = __riscv_vsetvl_e32m4(common - p);
            vfloat32m4_t s = __riscv_vle32_v_f32m4(r[j].scores + p, vl);
            maxima = __riscv_vfmax_vv_f32m4_tu(maxima, maxima, s, vl);
        }
        vfloat32m1_t seed = __riscv_vfmv_s_f_f32m1(-FLT_MAX, 1);
        vfloat32m1_t peak = __riscv_vfredmax_vs_f32m4_f32m1(maxima, seed, lanes);
        r[j].peak = __riscv_vfmv_f_s_f32m1_f32(peak);
        /* Only the shared history is rectangular. Do not touch future K. */
        for (size_t p = common; p < r[j].length; ++p)
            score(r + j, p, scale * dot(r[j].q, keys + p * stride, hd));
    }
}

static inline void finish_values(const struct query *r, const float *v, size_t stride,
                                 size_t common, size_t i, size_t vl, vfloat32m4_t acc)
{
    for (size_t p = common; p < r->length; ++p)
        acc = __riscv_vfmacc_vf_f32m4(acc, r->scores[p],
                                       __riscv_vle32_v_f32m4(v + p * stride + i, vl), vl);
    __riscv_vse32_v_f32m4(r->out + i, __riscv_vfmul_vf_f32m4(acc, r->inv_sum, vl), vl);
}

static inline __attribute__((always_inline))
void value_tile(const struct query *r, size_t count, const float *v, size_t stride,
                size_t hd, int carry)
{
    const size_t common = r[0].length;
    for (size_t i = 0, vl; i < hd; i += vl) {
        vl = __riscv_vsetvl_e32m4(hd - i);
        vfloat32m4_t a = __riscv_vfmv_v_f_f32m4(0.0f, vl);
        vfloat32m4_t b = a, c = a, d = a;
        if (carry) {
            a = __riscv_vle32_v_f32m4(r[0].out + i, vl);
            if (count > 1) b = __riscv_vle32_v_f32m4(r[1].out + i, vl);
            if (count > 2) c = __riscv_vle32_v_f32m4(r[2].out + i, vl);
            if (count > 3) d = __riscv_vle32_v_f32m4(r[3].out + i, vl);
        }
        for (size_t p = 0; p < common; ++p) {
            vfloat32m4_t value = __riscv_vle32_v_f32m4(v + p * stride + i, vl);
            a = __riscv_vfmacc_vf_f32m4(a, r[0].scores[p], value, vl);
            if (count > 1) b = __riscv_vfmacc_vf_f32m4(b, r[1].scores[p], value, vl);
            if (count > 2) c = __riscv_vfmacc_vf_f32m4(c, r[2].scores[p], value, vl);
            if (count > 3) d = __riscv_vfmacc_vf_f32m4(d, r[3].scores[p], value, vl);
        }
        finish_values(r, v, stride, common, i, vl, a);
        if (count > 1) finish_values(r + 1, v, stride, common, i, vl, b);
        if (count > 2) finish_values(r + 2, v, stride, common, i, vl, c);
        if (count > 3) finish_values(r + 3, v, stride, common, i, vl, d);
    }
}

/* A null scratch block selects the already contiguous head. Use the
 * same token order and carry partial sums across the same boundaries. */
static void value_blocks(const struct query *r, size_t count, const float *v,
                         size_t stride, size_t hd, float *block, int single,
                         struct torq_phase *phase, uint64_t *start)
{
    const size_t history = r[count - 1].length;
    for (size_t pos = 0; pos < history; pos += TORQ_GQA_BLOCK) {
        size_t n = smaller(TORQ_GQA_BLOCK, history - pos);
        const float *values = v + pos * stride;
        if (block) {
            for (size_t p = 0; p < n; ++p)
                copy_head(block + p * hd, values + p * stride, hd);
            values = block;
            if (phase) {
                if (single)
                    ++phase->single_v_blocks;
                else
                    ++phase->v_blocks;
                record_part(start, &phase->v_pack_ticks);
            }
        }
        for (size_t j = 0; j < count; j += TORQ_GQA_TILE) {
            struct query part[TORQ_GQA_TILE];
            size_t rows = smaller(TORQ_GQA_TILE, count - j);
            for (size_t t = 0; t < rows; ++t) {
                const struct query *src = r + j + t;
                part[t].out = src->out;
                part[t].scores = src->scores + pos;
                part[t].length = pos < src->length ? smaller(n, src->length - pos) : 0;
                part[t].inv_sum = pos + n == history ? src->inv_sum : 1.0f;
            }
            /* Qwen3-0.6B decode has two queries per KV head. Specialize
             * the history loop so one V load feeds both without row tests. */
            if (rows == 2)
                value_tile(part, 2, values, hd, hd, pos != 0);
            else if (rows == TORQ_GQA_TILE)
                value_tile(part, TORQ_GQA_TILE, values, hd, hd, pos != 0);
            else
                value_tile(part, rows, values, hd, hd, pos != 0);
        }
        if (phase) record_part(start, &phase->pv_ticks);
    }
}

void torq_tile_gqa_rows(const float *q, const float *k, const float *v, float *out,
                        int heads, int kv_heads, int hd, int plen, int rows,
                        float scale, struct torq_gqa_workspace *work, size_t v_capacity)
{
    const size_t group = heads / kv_heads, stride = (size_t)kv_heads * hd;
    const size_t queries = group * rows, pitch = plen + rows - 1;
    /* A single token shares a KV head across its query heads. Preserve
     * decode's dot reduction order while reusing the contiguous V block. */
    const int eligible = torq_gqa_can_pack(plen, hd);
    const int transpose = rows > 1 && eligible && work->transpose_k;
    const int pack = eligible && (rows == 1 ? work->decode_v : work->pack_v);
    size_t limit = TORQ_GQA_TILE;
    float *block = NULL;
    if (transpose || pack) {
        /* Fit up to 16 queries into the original 32 KiB score budget. */
        limit = smaller(TORQ_GQA_QUERIES, TORQ_GQA_TILE * TORQ_GQA_LIMIT / pitch);
        limit -= limit % TORQ_GQA_TILE;
        block = work->extra + TORQ_GQA_QUERIES * TORQ_GQA_HD;
    }
    struct torq_phase *phase = torq_profile_current();
    /* Flatten (token, query head within group) so even short batches share
     * a KV head. The scratch footprint is independent of the head count. */
    for (int h = 0; h < kv_heads; ++h) {
        size_t base = (size_t)h * hd;
        for (size_t first = 0; first < queries; first += limit) {
            struct query r[TORQ_GQA_QUERIES];
            size_t count = smaller(queries - first, limit);
            for (size_t j = 0; j < count; ++j) {
                size_t token = (first + j) / group;
                size_t head = h * group + (first + j) % group;
                size_t offset = (token * heads + head) * hd;
                r[j] = (struct query){q + offset, work->scores + j * pitch, out + offset,
                                      plen + token, -FLT_MAX, 0.0f};
            }
            uint64_t start = phase ? fine_cnt_read() : 0;
            if (transpose)
                score_blocks(r, count, k + base, stride, hd, scale, pitch,
                             work->extra, block, phase, &start);
            else
                for (size_t j = 0; j < count; j += TORQ_GQA_TILE)
                    score_tile(r + j, smaller(TORQ_GQA_TILE, count - j), k + base, stride, hd, scale);
            if (phase) record_part(&start, &phase->qk_ticks);
            for (size_t j = 0; j < count; ++j)
                r[j].inv_sum = 1.0f / softmax_weights(r[j].scores, r[j].length, r[j].peak);
            if (phase) record_part(&start, &phase->softmax_ticks);
            if (pack) {
                if (v_capacity)
                    value_blocks(r, count, v + base * v_capacity, hd, hd, NULL,
                                 rows == 1, phase, &start);
                else
                    value_blocks(r, count, v + base, stride, hd, block, rows == 1, phase, &start);
            } else {
                for (size_t j = 0; j < count; j += TORQ_GQA_TILE) {
                    size_t n = smaller(TORQ_GQA_TILE, count - j);
                    if (n == TORQ_GQA_TILE)
                        value_tile(r + j, TORQ_GQA_TILE, v + base, stride, hd, 0);
                    else
                        value_tile(r + j, n, v + base, stride, hd, 0);
                }
                if (phase) record_part(&start, &phase->pv_ticks);
            }
        }
    }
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
