// SPDX-License-Identifier: Apache-2.0

#include <riscv_vector.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* KUDA_SIM exposes the existing GGML block-layout helpers as C functions. */
#include "quant.h"
#include "toqr.h"
#include "profile.h"
#include "src/gemm/gemm_i8_u4/gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p/tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv.h"
#include "src/gemm/gemm_i8_i6/gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p/tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p_4x1vl_rvv.h"

enum {
    TILE_ROWS = 32,
    TOKEN_BATCH = 8,
    GEMV_BLOCKS = 16,
    SCALE_LIMIT = 64 * 1024 * 1024,
    EXTRA_LIMIT = 96 * 1024 * 1024,
    EXTRA_RESERVE = 128 * 1024 * 1024,
    FREE_RESERVE = 32 * 1024 * 1024,
    Q4_GROUP = 32,
    Q4_GROUPS = TOQR_K_BLOCK / Q4_GROUP,
    Q6_GROUP = 16,
    Q6_GROUPS = TOQR_K_BLOCK / Q6_GROUP,
    Q6_GROUP_BYTES = 12,
};

/* TORQ-Tile qsi8d256 expects one scale per block, plus sums of 16 codes. */
static void quantize_activation(const float *x, int8_t *codes, int16_t *sums, float *scale)
{
    vfloat32m1_t max = __riscv_vfmv_s_f_f32m1(0.0f, 1);
    for (size_t i = 0, vl; i < TOQR_K_BLOCK; i += vl) {
        vl = __riscv_vsetvl_e32m4(TOQR_K_BLOCK - i);
        vfloat32m4_t v = __riscv_vle32_v_f32m4(x + i, vl);
        v = __riscv_vfabs_v_f32m4(v, vl);
        max = __riscv_vfredmax_vs_f32m4_f32m1(v, max, vl);
    }
    *scale = __riscv_vfmv_f_s_f32m1_f32(max) / 127.0f;
    const float divisor = *scale > 0.0f ? *scale : 1.0f;
    /* An RVV 1.0 implementation has at least 16 e32,m4 lanes. */
    const size_t vl = __riscv_vsetvl_e32m4(Q6_GROUP);
    const vint16m1_t zero = __riscv_vmv_s_x_i16m1(0, 1);
    for (size_t g = 0; g < Q6_GROUPS; ++g) {
        vfloat32m4_t v = __riscv_vle32_v_f32m4(x + g * Q6_GROUP, vl);
        v = __riscv_vfdiv_vf_f32m4(v, divisor, vl);
        v = __riscv_vfmin_vf_f32m4(v, 127.0f, vl);
        v = __riscv_vfmax_vf_f32m4(v, -127.0f, vl);
        vint16m2_t q16 = __riscv_vfncvt_x_f_w_i16m2_rm(v, __RISCV_FRM_RNE, vl);
        vint8m1_t q8 = __riscv_vnsra_wx_i8m1(q16, 0, vl);
        __riscv_vse8_v_i8m1(codes + g * Q6_GROUP, q8, vl);
        vint16m1_t sum = __riscv_vwredsum_vs_i8m1_i16m1(q8, zero, vl);
        sums[g] = __riscv_vmv_x_s_i16m1_i16(sum);
    }
}

static void scales_q4(const uint8_t *src, size_t stride, size_t nr,
                      float *scale, float *real_zero)
{
    for (size_t row = 0; row < nr; ++row) {
        const uint8_t *block = src + row * stride;
        const float d = qk_h2f(qk_rd16(block));
        const float dmin = qk_h2f(qk_rd16(block + 2));
        for (size_t g = 0; g < Q4_GROUPS; ++g) {
            float qs, qm;
            qk_scale_min(block + 4, (int)g, &qs, &qm);
            scale[row * Q4_GROUPS + g] = d * qs;
            real_zero[row * Q4_GROUPS + g] = dmin * qm;
        }
    }
}

static inline void expand_u6(float *out, vuint8m1_t codes, vfloat32m4_t factor, size_t nr)
{
    vuint16m2_t value = __riscv_vzext_vf2_u16m2(codes, nr);
    vfloat32m4_t f = __riscv_vfwcvt_f_xu_v_f32m4(value, nr);
    __riscv_vse32_v_f32m4(out, __riscv_vfmul_vv_f32m4(f, factor, nr), nr);
}

/* Expand the same GGUF metadata as scales_q4, with channels contiguous
 * for each of the eight groups. nr never exceeds VLMAX(e8,m1). */
static void grouped_scales_q4(const uint8_t *src, size_t stride, size_t nr, float *scale)
{
    float d[TILE_ROWS], dmin[TILE_ROWS];
    for (size_t i = 0; i < nr; ++i) {
        d[i] = qk_h2f(qk_rd16(src + i * stride));
        dmin[i] = qk_h2f(qk_rd16(src + i * stride + 2));
    }
    vfloat32m4_t factor = __riscv_vle32_v_f32m4(d, nr);
    vfloat32m4_t min_factor = __riscv_vle32_v_f32m4(dmin, nr);
    float *minimum = scale + nr * Q4_GROUPS;
    for (size_t g = 0; g < 4; ++g) {
        vuint8m1_t s = __riscv_vlse8_v_u8m1(src + 4 + g, stride, nr);
        vuint8m1_t m = __riscv_vlse8_v_u8m1(src + 8 + g, stride, nr);
        vuint8m1_t pair = __riscv_vlse8_v_u8m1(src + 12 + g, stride, nr);
        expand_u6(scale + g * nr, __riscv_vand_vx_u8m1(s, 63, nr), factor, nr);
        expand_u6(minimum + g * nr, __riscv_vand_vx_u8m1(m, 63, nr), min_factor, nr);
        s = __riscv_vsrl_vx_u8m1(__riscv_vand_vx_u8m1(s, 192, nr), 2, nr);
        m = __riscv_vsrl_vx_u8m1(__riscv_vand_vx_u8m1(m, 192, nr), 2, nr);
        s = __riscv_vor_vv_u8m1(s, __riscv_vand_vx_u8m1(pair, 15, nr), nr);
        m = __riscv_vor_vv_u8m1(m, __riscv_vsrl_vx_u8m1(pair, 4, nr), nr);
        expand_u6(scale + (g + 4) * nr, s, factor, nr);
        expand_u6(minimum + (g + 4) * nr, m, min_factor, nr);
    }
}

/* Small tails or a runtime switch back to the reference kernel may use
 * a matrix that was uploaded in group-major mode. */
static void row_scales_q4(float *dst, const float *src, size_t nr)
{
    for (size_t g = 0; g < 2 * Q4_GROUPS; ++g) {
        float *base = dst + (g / Q4_GROUPS) * nr * Q4_GROUPS + g % Q4_GROUPS;
        __riscv_vsse32_v_f32m4(base, Q4_GROUPS * sizeof(float),
                               __riscv_vle32_v_f32m4(src + g * nr, nr), nr);
    }
}

/* GGUF Q4_K shares each byte between two groups. TORQ-Tile stores a pair
 * from the same group in one byte and interleaves output rows. */
static void pack_q4(const uint8_t *src, size_t stride, size_t nr, uint8_t *packed)
{
    for (size_t g = 0; g < Q4_GROUPS; g += 2) {
        const uint8_t *group = src + 16 + (g / 2) * Q4_GROUP;
        uint8_t *dst = packed + g * (Q4_GROUP / 2) * nr;
        for (size_t p = 0; p < Q4_GROUP / 2; ++p) {
            const vuint8m1x2_t pair = __riscv_vlsseg2e8_v_u8m1x2(group + p * 2, stride, nr);
            const vuint8m1_t a = __riscv_vget_v_u8m1x2_u8m1(pair, 0);
            const vuint8m1_t b = __riscv_vget_v_u8m1x2_u8m1(pair, 1);
            const vuint8m1_t lower = __riscv_vor_vv_u8m1(__riscv_vand_vx_u8m1(a, 15, nr),
                                                         __riscv_vsll_vx_u8m1(b, 4, nr), nr);
            const vuint8m1_t upper = __riscv_vor_vv_u8m1(__riscv_vsrl_vx_u8m1(a, 4, nr),
                                                         __riscv_vand_vx_u8m1(b, 240, nr), nr);
            __riscv_vse8_v_u8m1(dst + p * nr, lower, nr);
            __riscv_vse8_v_u8m1(dst + (p + Q4_GROUP / 2) * nr, upper, nr);
        }
    }
}

static vuint8m1_t high_crumb(vuint8m1_t bits, unsigned shift, size_t nr)
{
    return __riscv_vand_vx_u8m1(__riscv_vsrl_vx_u8m1(bits, shift, nr), 3, nr);
}

/* Group-major storage makes adjacent output channels contiguous in
 * both the single-row kernel and the shared Q6_K panels. */
static void scales_q6(const uint8_t *src, size_t stride, size_t nr, float *scale, int grouped)
{
    for (size_t row = 0; row < nr; ++row) {
        const uint8_t *block = src + row * stride;
        const float d = qk_h2f(qk_rd16(block + 16));
        const int8_t *scales = (const int8_t *)block;
        for (size_t g = 0; g < Q6_GROUPS; ++g)
            scale[grouped ? g * nr + row : row * Q6_GROUPS + g] = d * (float)scales[g];
    }
}

/* GGUF Q6_K groups lower nibbles and high pairs separately across slots.
 * TORQ-Tile keeps each 16-code group compact as eight low bytes and four
 * high bytes per row. The unsigned codes represent signed values plus 32. */
static void pack_q6(const uint8_t *src, size_t stride, size_t nr, uint8_t *packed)
{
    for (size_t g = 0; g < Q6_GROUPS; ++g) {
        const size_t half = g / 8;
        const size_t slot = (g % 8) / 2;
        const size_t offset = (g % 2) * Q6_GROUP;
        const uint8_t *low = src + half * 64 + (slot % 2) * 32 + offset;
        const uint8_t *high = src + 128 + half * 32 + offset;
        uint8_t *dst = packed + g * Q6_GROUP_BYTES * nr;
        for (size_t p = 0; p < Q6_GROUP / 2; ++p) {
            const vuint8m1x2_t pair = __riscv_vlsseg2e8_v_u8m1x2(low + p * 2, stride, nr);
            const vuint8m1_t a = __riscv_vget_v_u8m1x2_u8m1(pair, 0);
            const vuint8m1_t b = __riscv_vget_v_u8m1x2_u8m1(pair, 1);
            const vuint8m1_t byte = (slot < 2) ?
                __riscv_vor_vv_u8m1(__riscv_vand_vx_u8m1(a, 15, nr),
                                     __riscv_vsll_vx_u8m1(b, 4, nr), nr) :
                __riscv_vor_vv_u8m1(__riscv_vsrl_vx_u8m1(a, 4, nr),
                                     __riscv_vand_vx_u8m1(b, 240, nr), nr);
            __riscv_vse8_v_u8m1(dst + p * nr, byte, nr);
        }
        for (size_t j = 0; j < Q6_GROUP / 4; ++j) {
            const vuint8m1x4_t codes = __riscv_vlsseg4e8_v_u8m1x4(high + j * 4, stride, nr);
            const unsigned shift = 2 * slot;
            const vuint8m1_t a = high_crumb(__riscv_vget_v_u8m1x4_u8m1(codes, 0), shift, nr);
            const vuint8m1_t b = high_crumb(__riscv_vget_v_u8m1x4_u8m1(codes, 1), shift, nr);
            const vuint8m1_t c = high_crumb(__riscv_vget_v_u8m1x4_u8m1(codes, 2), shift, nr);
            const vuint8m1_t d = high_crumb(__riscv_vget_v_u8m1x4_u8m1(codes, 3), shift, nr);
            const vuint8m1_t ab = __riscv_vor_vv_u8m1(a, __riscv_vsll_vx_u8m1(b, 2, nr), nr);
            const vuint8m1_t cd = __riscv_vor_vv_u8m1(c, __riscv_vsll_vx_u8m1(d, 2, nr), nr);
            const vuint8m1_t byte = __riscv_vor_vv_u8m1(ab, __riscv_vsll_vx_u8m1(cd, 4, nr), nr);
            __riscv_vse8_v_u8m1(dst + (Q6_GROUP / 2 + j) * nr, byte, nr);
        }
    }
}

static int prepack_enabled = 1, cache_enabled = 1, stream_enabled = 1;
static int fast_q4 = 1, fast_q6 = 1;
static int q4_extra_enabled, q6_extra_enabled = 1;
static size_t live_scale_bytes, live_q4_extra_bytes, live_q6_extra_bytes;
static struct torq_pack_stats stats;

void torq_configure(int prepack, int cache_scales, int stream_gemv)
{
    prepack_enabled = prepack;
    cache_enabled = cache_scales;
    stream_enabled = stream_gemv;
    q4_extra_enabled = 0;
    q6_extra_enabled = 1;
    fast_q4 = fast_q6 = 1;
    torq_q4_reset();
    torq_q6_reset();
    stats = (struct torq_pack_stats){0};
}

void torq_gemv_enable(int q4, int q6)
{
    fast_q4 = q4;
    fast_q6 = q6;
}

void torq_q4_cache_extra(int enabled)
{
    q4_extra_enabled = enabled;
}

void torq_q6_cache_extra(int enabled)
{
    q6_extra_enabled = enabled;
}

struct torq_pack_stats torq_pack_stats(void)
{
    stats.scale_bytes = live_scale_bytes + live_q4_extra_bytes + live_q6_extra_bytes;
    stats.extra_bytes = live_q4_extra_bytes;
    stats.q6_extra_bytes = live_q6_extra_bytes;
    return stats;
}

/* Each block has either eight scale/min pairs or sixteen signed scales.
 * Keep the FP32 values in tile order. A full overwrite, a layout change
 * or destruction of the allocation ends their lifetime. */
static size_t scale_bytes(const struct torq_layout *layout)
{
    return layout->rows * (layout->stride / layout->block_bytes) * Q6_GROUPS * sizeof(float);
}

void torq_drop_layout(struct torq_layout *layout)
{
    if (layout->scales) {
        if (!layout->extra_cache)
            live_scale_bytes -= scale_bytes(layout);
        else if (layout->block_bytes == TOQR_Q4_K_BYTES)
            live_q4_extra_bytes -= scale_bytes(layout);
        else
            live_q6_extra_bytes -= scale_bytes(layout);
        free(layout->scales);
    }
    *layout = (struct torq_layout){0};
}

static void count_tiles(size_t tiles, size_t tokens, const struct torq_layout *layout)
{
    if (layout->rows)
        stats.reused_tiles += tiles;
    else
        stats.online_tiles += tiles;
    if (layout->scales)
        stats.scale_hits += tiles;
    else
        stats.scale_expansions += tiles;
    stats.batch_reuses += tiles * (tokens - 1);
}

static unsigned long now_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts))
        return 0;
    return (unsigned long)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

/* Keep each group of up to 'lanes' rows in the original byte range. Each
 * K-block contains interleaved codes followed by the original per-row
 * metadata for byte-exact KUDA copies. Cache expanded scales separately
 * for whole matrices only while both the process and RAM budgets allow. */
void torq_prepack(void *data, struct torq_layout *layout, size_t rows,
                  size_t stride, size_t block_bytes, size_t available)
{
    if (!prepack_enabled || layout->rows)
        return;
    const size_t lanes = __riscv_vsetvl_e8m1(TILE_ROWS);
    const size_t bytes = (rows < lanes ? rows : lanes) * stride;
    if (bytes > 256 * 1024)
        return;
    unsigned long start = now_us();
    uint8_t *tmp = malloc(bytes);
    if (!tmp)
        return;
    *layout = (struct torq_layout){.rows = rows, .stride = stride,
                                   .block_bytes = block_bytes, .lanes = lanes};
    const int q4 = block_bytes == TOQR_Q4_K_BYTES;
    const size_t needed = scale_bytes(layout);
    /* Keep the original placement in the base pool. Late Q6 matrices
     * (including the output head) and opt-in Q4 share one overflow cap. */
    const int extra = needed > SCALE_LIMIT - live_scale_bytes;
    const int allow_extra = q4 ? q4_extra_enabled : q6_extra_enabled;
    const int fits = !extra || (allow_extra &&
        needed <= EXTRA_LIMIT - live_q4_extra_bytes - live_q6_extra_bytes);
    const size_t reserve = extra ? EXTRA_RESERVE : FREE_RESERVE;
    if (cache_enabled && fits && available >= reserve + bytes + needed) {
        layout->scales = malloc(needed);
        if (layout->scales) {
            layout->grouped = q4 ? torq_q4_mode_get() == TORQ_Q4_WIDE :
                                   fast_q6 && torq_q6_mode_get() > 0;
            layout->extra_cache = extra;
            if (!extra)
                live_scale_bytes += needed;
            else if (q4)
                live_q4_extra_bytes += needed;
            else
                live_q6_extra_bytes += needed;
        }
    }
    float *cache = layout->scales;
    const size_t codes = q4 ? 128 : 192;
    const size_t meta = block_bytes - codes;
    for (size_t r = 0; r < rows; r += lanes) {
        size_t nr = rows - r < lanes ? rows - r : lanes;
        uint8_t *group = (uint8_t *)data + r * stride;
        for (size_t k = 0; k < stride; k += block_bytes) {
            const uint8_t *src = group + k;
            uint8_t *tile = tmp + k * nr;
            if (q4)
                pack_q4(src, stride, nr, tile);
            else
                pack_q6(src, stride, nr, tile);
            for (size_t i = 0; i < nr; ++i)
                memcpy(tile + codes * nr + i * meta, src + i * stride + (q4 ? 0 : 192), meta);
            if (cache) {
                if (q4 && layout->grouped)
                    grouped_scales_q4(tile + codes * nr, meta, nr, cache);
                else if (q4)
                    scales_q4(tile + codes * nr, meta, nr, cache, cache + nr * Q4_GROUPS);
                else
                    scales_q6(tile + codes * nr, meta, nr, cache, layout->grouped);
                cache += nr * Q6_GROUPS;
            }
            ++stats.prepacked_tiles;
        }
        memcpy(group, tmp, nr * stride);
    }
    free(tmp);
    ++stats.matrices;
    if (stats.scratch_bytes < bytes)
        stats.scratch_bytes = bytes;
    unsigned long end = now_us();
    if (start && end >= start)
        stats.prepack_us += end - start;
}

/* Reverse the code permutation for a single GGUF block. In particular,
 * libllm copies one embedding row from a tied output matrix per token. */
static void unpack_block(const uint8_t *src, size_t nr, size_t lane,
                         size_t block_bytes, uint8_t *dst)
{
    if (block_bytes == TOQR_Q4_K_BYTES) {
        memcpy(dst, src + nr * 128 + lane * 16, 16);
        for (size_t g = 0; g < 4; ++g) {
            const uint8_t *pair = src + g * 32 * nr + lane;
            for (size_t p = 0; p < 16; ++p) {
                uint8_t lo = pair[p * nr], hi = pair[(16 + p) * nr];
                dst[16 + g * 32 + 2 * p] = (lo & 15) | (hi << 4);
                dst[17 + g * 32 + 2 * p] = (lo >> 4) | (hi & 240);
            }
        }
        return;
    }
    memset(dst, 0, 192);
    memcpy(dst + 192, src + nr * 192 + lane * 18, 18);
    for (size_t g = 0; g < Q6_GROUPS; ++g) {
        const size_t slot = (g % 8) / 2;
        const size_t offset = (g % 2) * Q6_GROUP;
        uint8_t *low = dst + (g / 8) * 64 + (slot % 2) * 32 + offset;
        uint8_t *high = dst + 128 + (g / 8) * 32 + offset;
        const uint8_t *codes = src + g * Q6_GROUP_BYTES * nr + lane;
        for (size_t i = 0; i < Q6_GROUP; ++i) {
            uint8_t lo = codes[(i / 2) * nr] >> (4 * (i % 2));
            uint8_t hi = codes[(8 + i / 4) * nr] >> (2 * (i % 4));
            low[i] |= (lo & 15) << (4 * (slot / 2));
            high[i] |= (hi & 3) << (2 * slot);
        }
    }
}

void torq_read_gguf(const void *data, const struct torq_layout *layout,
                    size_t offset, void *out, size_t bytes)
{
    const size_t stride = layout->stride, lanes = layout->lanes;
    const size_t block = layout->block_bytes;
    uint8_t raw[TOQR_Q6_K_BYTES];
    uint8_t *dst = out;
    while (bytes) {
        const size_t row = offset / stride;
        const size_t first = row - row % lanes;
        const size_t left = layout->rows - first;
        const size_t nr = left < lanes ? left : lanes;
        const size_t skip = offset % block;
        const size_t k = offset % stride - skip;
        const uint8_t *tile = (const uint8_t *)data + first * stride + k * nr;
        unpack_block(tile, nr, row - first, block, raw);
        size_t n = bytes < block - skip ? bytes : block - skip;
        memcpy(dst, raw + skip, n);
        dst += n;
        bytes -= n;
        offset += n;
    }
}

/* A write or an incompatible view ends reuse. Allocate before changing
 * any bytes, so even a failed restore leaves a valid packed allocation. */
int torq_restore(void *data, struct torq_layout *layout)
{
    size_t rows = layout->rows, lanes = layout->lanes;
    uint8_t *tmp = malloc((rows < lanes ? rows : lanes) * layout->stride);
    if (!tmp)
        return 0;
    for (size_t r = 0; r < rows; r += lanes) {
        size_t nr = rows - r < lanes ? rows - r : lanes;
        size_t offset = r * layout->stride;
        torq_read_gguf(data, layout, offset, tmp, nr * layout->stride);
        memcpy((uint8_t *)data + offset, tmp, nr * layout->stride);
    }
    free(tmp);
    torq_drop_layout(layout);
    return 1;
}

/* X[T,K] times transposed W[N,K]. A panel shares one weight tile and
 * its expanded scales. Each token keeps its own dynamic INT8 scale and
 * sums, and accumulates K-blocks in the same order as single-token GEMV. */
void torq_rvv_quant_gemm(const void *weights, const float *x, float *y,
                         int tokens, int rows, int cols, size_t block_bytes,
                         const struct torq_layout *layout, size_t offset)
{
    const int q4 = block_bytes == TOQR_Q4_K_BYTES;
    struct torq_phase *phase = torq_profile_current();
    struct torq_cost *cost = phase ? (q4 ? &phase->q4 : &phase->q6) : NULL;
    uint64_t start = cost ? fine_cnt_read() : 0;
    uint64_t old_scale = cost ? cost->scale_ticks : 0;
    const int q4_mode = q4 ? torq_q4_mode_get() : TORQ_Q4_SERIAL;
    const int q6_shared = !q4 && torq_q6_mode_get() > 0;
    const int fast = q4 ? fast_q4 : fast_q6;
    const size_t blocks = (size_t)cols / TOQR_K_BLOCK;
    const size_t stride = blocks * block_bytes;
    const size_t lanes = __riscv_vsetvl_e8m1(TILE_ROWS);
    const size_t tiles = ((rows + lanes - 1) / lanes) * blocks;
    const float inf = __builtin_inff();
    const float *cache = layout->scales;
    if (cache)
        cache += (offset / block_bytes) * Q6_GROUPS;
    /* One K-block per token for GEMM, or a window of K-blocks for GEMV. */
    enum { slots = GEMV_BLOCKS > TOKEN_BATCH ? GEMV_BLOCKS : TOKEN_BATCH };
    int8_t a[slots * TOQR_K_BLOCK], packed_a[TOKEN_BATCH * TOQR_K_BLOCK];
    float sa[slots], sb[TILE_ROWS * Q6_GROUPS];
    int16_t sums[slots * Q6_GROUPS];
    uint8_t packed_b[TILE_ROWS * Q6_GROUPS * Q6_GROUP_BYTES];
    struct torq_q4_corrections fix;

    for (size_t t = 0; t < (size_t)tokens; t += TOKEN_BATCH) {
        size_t m = (size_t)tokens - t;
        if (m > TOKEN_BATCH)
            m = TOKEN_BATCH;
        count_tiles(tiles, m, layout);
        const int wide = q4_mode >= TORQ_Q4_STRIDED && m >= 5;
        const int grouped = cache ? layout->grouped : wide && q4_mode == TORQ_Q4_WIDE;
        if (cost) {
            if (tokens == 1 && fast)
                cost->fast_tiles += tiles;
            if (cache)
                cost->scale_hits += tiles;
            if (wide) {
                cost->wide_panels += tiles;
                cost->wide_rows += tiles * m;
            }
        }
        /* Packed weights are contiguous along K within a row group.
         * For one token, quantize several blocks first and consume each
         * group in order. Keep each 256-column FP32 epilogue unchanged. */
        const int stream = stream_enabled && layout->rows && m == 1 && blocks > 1;
        const size_t step = stream ? GEMV_BLOCKS : 1;
        if (stream)
            stats.streamed_tiles += tiles;
        for (size_t first = 0; first < blocks; first += step) {
            size_t width = blocks - first < step ? blocks - first : step;
            const uint64_t act_start = cost && q4 ? fine_cnt_read() : 0;
            for (size_t i = 0; i < m * width; ++i) {
                size_t pos = t * cols + first * TOQR_K_BLOCK + i * (m == 1 ? TOQR_K_BLOCK : cols);
                quantize_activation(x + pos, a + i * TOQR_K_BLOCK, sums + i * Q6_GROUPS, sa + i);
            }

            /* Both TORQ-Tile kernels use the same qsi8d256p A layout. */
            if (m > 1)
                tqt_run_a_pack_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv(
                    m, TOQR_K_BLOCK, TOQR_K_BLOCK, TOQR_K_BLOCK, 0, a, packed_a);
            if (wide)
                torq_q4_prepare(&fix, m, sa, sums);
            if (cost && q4)
                cost->act_ticks += fine_cnt_read() - act_start;
            for (size_t r = 0; r < (size_t)rows; r += lanes) {
                const size_t left = (size_t)rows - r;
                const size_t nr = left < lanes ? left : lanes;
                const uint8_t *group = (const uint8_t *)weights + r * stride;
                for (size_t j = 0; j < width; ++j) {
                    const size_t b = first + j;
                    const int8_t *activation = m > 1 ? packed_a : a + j * TOQR_K_BLOCK;
                    const uint8_t *codes = group + b * nr * block_bytes;
                    const float *scale;
                    if (cache) {
                        scale = cache + (r * blocks + b * nr) * Q6_GROUPS;
                    } else {
                        const uint8_t *src = group + b * block_bytes;
                        const uint8_t *meta = layout->rows ? codes + nr * (q4 ? 128 : 192)
                                                          : src + (q4 ? 0 : 192);
                        const size_t pitch = layout->rows ? (q4 ? 16 : 18) : stride;
                        uint64_t tick = cost ? fine_cnt_read() : 0;
                        if (grouped)
                            grouped_scales_q4(meta, pitch, nr, sb);
                        else if (q4)
                            scales_q4(meta, pitch, nr, sb, sb + nr * Q4_GROUPS);
                        else
                            scales_q6(meta, pitch, nr, sb, 0);
                        if (cost) {
                            cost->scale_ticks += fine_cnt_read() - tick;
                            ++cost->scale_tiles;
                        }
                        scale = sb;
                        if (!layout->rows) {
                            if (q4)
                                pack_q4(src, stride, nr, packed_b);
                            else
                                pack_q6(src, stride, nr, packed_b);
                            codes = packed_b;
                        }
                    }
                    float *out = y + t * rows + r;
                    if (m == 1 && fast) {
                        if (q4)
                            torq_q4_gemv(nr, activation, codes, sa[j], sums + j * Q6_GROUPS,
                                         scale, b ? out : NULL, out, grouped);
                        else
                            torq_q6_gemv(nr, activation, codes, sa[j], sums + j * Q6_GROUPS,
                                         scale, b ? out : NULL, out, grouped);
                    } else if (wide) {
                        torq_q4_wide(m, nr, activation, codes, sa, &fix, scale,
                                     b ? out : NULL, out, rows, grouped);
                    } else if (q4 && grouped && m == 1) {
                        torq_q4_single(nr, activation, codes, sa[j], sums + j * Q6_GROUPS,
                                       scale, b ? out : NULL, out);
                    } else if (q4) {
                        if (grouped) {
                            row_scales_q4(sb, scale, nr);
                            scale = sb;
                        }
                        const struct tqt_qsi8d256_qau4c32_params params = {
                            .scale_a = sa + j, .ldsa = 1,
                            .bsums_a = sums + j * Q6_GROUPS, .ldbsuma = Q6_GROUPS,
                            .scale_b = scale, .real_zero_b = scale + nr * Q4_GROUPS, .ldsb = Q4_GROUPS,
                        };
                        tqt_run_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv(
                            m, nr, TOQR_K_BLOCK, activation, TOQR_K_BLOCK, 0, codes, TOQR_K_BLOCK, 0,
                            b ? out : NULL, rows, out, rows, NULL, -inf, inf, &params);
                    } else if (grouped && q6_shared && fast_q6) {
                        /* The TORQ-Tile activation packer emits groups of
                         * four rows followed by a compact final group. */
                        for (size_t i = 0; i < m; i += 4) {
                            size_t mr = m - i < 4 ? m - i : 4;
                            const int8_t *ap = activation + i * TOQR_K_BLOCK;
                            float *dp = out + i * rows;
                            if (mr == 1)
                                torq_q6_gemv(nr, ap, codes, sa[i], sums + i * Q6_GROUPS,
                                             scale, b ? dp : NULL, dp, 1);
                            else
                                torq_q6_grouped_panel(mr, nr, ap, codes, sa + i, scale,
                                                      b ? dp : NULL, dp, rows);
                        }
                    } else {
                        /* A control can change after upload. The stock
                         * kernels always expect [channel,group] scales. */
                        if (grouped) {
                            for (size_t g = 0; g < Q6_GROUPS; ++g)
                                __riscv_vsse32_v_f32m4(sb + g, Q6_GROUPS * sizeof(float),
                                    __riscv_vle32_v_f32m4(scale + g * nr, nr), nr);
                            scale = sb;
                        }
                        const struct tqt_qsi8d256_qsi6c16_params params = {
                            .scale_a = sa + j, .ldsa = 1,
                            .bsums_a = sums + j * Q6_GROUPS, .ldbsuma = Q6_GROUPS,
                            .scale_b = scale, .ldsb = Q6_GROUPS,
                        };
                        tqt_run_gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p_4x1vl_rvv(
                            m, nr, TOQR_K_BLOCK, activation, TOQR_K_BLOCK, 0, codes, TOQR_K_BLOCK, 0,
                            b ? out : NULL, rows, out, rows, NULL, -inf, inf, &params);
                    }
                }
            }
        }
    }
    if (cost) {
        uint64_t elapsed = fine_cnt_read() - start;
        cost->ticks += elapsed;
        if (tokens > 1) {
            cost->gemm_ticks += elapsed - (cost->scale_ticks - old_scale);
            ++cost->gemm;
        } else
            ++cost->gemv;
    }
}
