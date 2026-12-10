// SPDX-License-Identifier: Apache-2.0

#include <riscv_vector.h>
#include <stddef.h>
#include <stdint.h>

/* KUDA_SIM exposes the existing GGML block-layout helpers as C functions. */
#include "quant.h"
#include "k3_a100_ops.h"
#include "src/gemm/gemm_i8_u4/gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p/tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv.h"
#include "src/gemm/gemm_i8_i6/gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p/tqt_gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p_4x1vl_rvv.h"

enum {
    TILE_ROWS = 32,
    Q4_GROUP = 32,
    Q4_GROUPS = K3_K_BLOCK / Q4_GROUP,
    Q6_GROUP = 16,
    Q6_GROUPS = K3_K_BLOCK / Q6_GROUP,
    Q6_GROUP_BYTES = 12,
};

/* 向量 store 旁路 L1 落 L2;X100 以 nocache 读 DMA 缓冲需数据到达 DRAM。
   输出范围 cbo.flush(清+无效)把脏行写到 PoC。 */
static void a100_flush_range(const void *addr, size_t bytes) {
    uintptr_t p = (uintptr_t)addr & ~(uintptr_t)63;
    uintptr_t end = (uintptr_t)addr + bytes;
    for (; p < end; p += 64)
        __asm__ volatile("cbo.flush (%0)" :: "r"(p) : "memory");
    __asm__ volatile("fence w, w" ::: "memory");
}

struct activation_tile {
    int8_t codes[K3_K_BLOCK];
    int16_t sums[Q6_GROUPS];
    float scale;
};

/* TORQ-Tile qsi8d256 expects one scale per block, plus sums of 16 codes. */
static void quantize_activation(const float *x, struct activation_tile *tile)
{
    vfloat32m1_t max = __riscv_vfmv_s_f_f32m1(0.0f, 1);
    for (size_t i = 0, vl; i < K3_K_BLOCK; i += vl) {
        vl = __riscv_vsetvl_e32m4(K3_K_BLOCK - i);
        vfloat32m4_t v = __riscv_vle32_v_f32m4(x + i, vl);
        v = __riscv_vfabs_v_f32m4(v, vl);
        max = __riscv_vfredmax_vs_f32m4_f32m1(v, max, vl);
    }
    tile->scale = __riscv_vfmv_f_s_f32m1_f32(max) / 127.0f;
    const float divisor = tile->scale > 0.0f ? tile->scale : 1.0f;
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
        __riscv_vse8_v_i8m1(tile->codes + g * Q6_GROUP, q8, vl);
        vint16m1_t sum = __riscv_vwredsum_vs_i8m1_i16m1(q8, zero, vl);
        tile->sums[g] = __riscv_vmv_x_s_i16m1_i16(sum);
    }
}

/* GGUF Q4_K shares each byte between two groups. TORQ-Tile stores a pair
 * from the same group in one byte and interleaves output rows. */
static void pack_q4(const uint8_t *src, size_t stride, size_t nr, uint8_t *packed,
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

/* GGUF Q6_K groups lower nibbles and high pairs separately across slots.
 * TORQ-Tile keeps each 16-code group compact as eight low bytes and four
 * high bytes per row. The unsigned codes represent signed values plus 32. */
static void pack_q6(const uint8_t *src, size_t stride, size_t nr, uint8_t *packed,
                    float *scale)
{
    for (size_t row = 0; row < nr; ++row) {
        const uint8_t *block = src + row * stride;
        const float d = qk_h2f(qk_rd16(block + 208));
        const int8_t *scales = (const int8_t *)(block + 192);
        for (size_t g = 0; g < Q6_GROUPS; ++g)
            scale[row * Q6_GROUPS + g] = d * (float)scales[g];
    }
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

void toqr_rvv_q4k_gemv(const void *weights, const float *x, float *y, int rows, int cols)
{
    const size_t blocks = (size_t)cols / K3_K_BLOCK;
    const size_t stride = blocks * K3_Q4_K_BYTES;
    const size_t lanes = __riscv_vsetvl_e8m1(TILE_ROWS);
    const float inf = __builtin_inff();
    struct activation_tile activation;
    uint8_t packed[TILE_ROWS * (K3_K_BLOCK / 2)];
    float scale[TILE_ROWS * Q4_GROUPS], real_zero[TILE_ROWS * Q4_GROUPS];
    const struct tqt_qsi8d256_qau4c32_params params = {
        .scale_a = &activation.scale,
        .ldsa = 1,
        .bsums_a = activation.sums,
        .ldbsuma = Q6_GROUPS,
        .scale_b = scale,
        .real_zero_b = real_zero,
        .ldsb = Q4_GROUPS,
    };

    /* Process one K-block at a time so activation quantization is reused
     * across the matrix, and only one weight tile occupies scratch space. */
    for (size_t b = 0; b < blocks; ++b) {
        quantize_activation(x + b * K3_K_BLOCK, &activation);
        for (size_t r = 0; r < (size_t)rows; r += lanes) {
            size_t left = (size_t)rows - r;
            size_t nr = left < lanes ? left : lanes;
            const uint8_t *src = (const uint8_t *)weights + r * stride + b * K3_Q4_K_BYTES;
            pack_q4(src, stride, nr, packed, scale, real_zero);
            /* Single-activation GEMV already matches upstream packed A. */
            tqt_run_gemm_1xnbias_clamp_f32_qsi8d256p_qau4c32p_4x1vl_rvv(
                1, nr, K3_K_BLOCK, activation.codes, K3_K_BLOCK, 0, packed, K3_K_BLOCK, 0,
                b ? y + r : NULL, nr, y + r, nr, NULL, -inf, inf, &params);
        }
    }
    a100_flush_range(y, (size_t)rows * sizeof(float));
}

void toqr_rvv_q6k_gemv(const void *weights, const float *x, float *y, int rows, int cols)
{
    const size_t blocks = (size_t)cols / K3_K_BLOCK;
    const size_t stride = blocks * K3_Q6_K_BYTES;
    const size_t lanes = __riscv_vsetvl_e8m1(TILE_ROWS);
    const float inf = __builtin_inff();
    struct activation_tile activation;
    uint8_t packed[TILE_ROWS * Q6_GROUPS * Q6_GROUP_BYTES];
    float scale[TILE_ROWS * Q6_GROUPS];
    const struct tqt_qsi8d256_qsi6c16_params params = {
        .scale_a = &activation.scale,
        .ldsa = 1,
        .bsums_a = activation.sums,
        .ldbsuma = Q6_GROUPS,
        .scale_b = scale,
        .ldsb = Q6_GROUPS,
    };

    for (size_t b = 0; b < blocks; ++b) {
        quantize_activation(x + b * K3_K_BLOCK, &activation);
        for (size_t r = 0; r < (size_t)rows; r += lanes) {
            size_t left = (size_t)rows - r;
            size_t nr = left < lanes ? left : lanes;
            const uint8_t *src = (const uint8_t *)weights + r * stride + b * K3_Q6_K_BYTES;
            pack_q6(src, stride, nr, packed, scale);
            tqt_run_gemm_1xnbias_clamp_f32_qsi8d256p_qsi6c16p_4x1vl_rvv(
                1, nr, K3_K_BLOCK, activation.codes, K3_K_BLOCK, 0, packed, K3_K_BLOCK, 0,
                b ? y + r : NULL, nr, y + r, nr, NULL, -inf, inf, &params);
        }
    }
    a100_flush_range(y, (size_t)rows * sizeof(float));
}
