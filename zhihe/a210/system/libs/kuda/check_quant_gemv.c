// SPDX-License-Identifier: Apache-2.0
#include <gguf.h>
#include <kuda.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "toqr.h"
#include <stdio.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("TORQ quant: %s returned %d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

/* A full 16-block GEMV window followed by a one-block tail. */
enum { rows = 17, block_cols = 256, max_cols = 17 * block_cols, max_block_size = 210 };

struct gemv_case {
    uint32_t type;
    const char *kernel_name;
    int cols;
};

static uint32_t next_random(uint32_t *state)
{
    *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
    return *state >> 24;
}

/* Fill all quant fields, including Q4_K packed scales and signed Q6_K
 * scales. Set the half-precision multipliers to finite values explicitly. */
static void make_weights(uint8_t *weights, size_t block_count,
                         size_t block_size, uint32_t type, uint32_t *state)
{
    for (size_t b = 0; b < block_count; ++b) {
        uint8_t *block = weights + b * block_size;
        for (size_t i = 0; i < block_size; ++i)
            block[i] = next_random(state);
        if (type == GGML_TYPE_Q4_K) {
            block[1] = 0x14;
            block[3] = 0x10;
        } else {
            block[208] |= 1;
            /* Include a subnormal and a negative normal FP16 block scale. */
            block[209] = b % 3 == 0 ? 0 : b % 3 == 1 ? 0x14 : 0x94;
        }
    }
}

static CUresult launch(CUfunction fn, CUdeviceptr dw, CUdeviceptr dx,
                       CUdeviceptr dy, int n, int k)
{
    void *args[] = {&dw, &dx, &dy, &n, &k};
    return kuLaunchKernel(fn, 1, 1, 1, 32, 1, 1, 0, NULL, args, NULL);
}

static CUresult launch_gemm(CUfunction fn, CUdeviceptr dw, CUdeviceptr dx,
                            CUdeviceptr dy, int t, int n, int k)
{
    void *args[] = {&dw, &dx, &dy, &t, &n, &k};
    return kuLaunchKernel(fn, 1, 1, 1, 256, 1, 1, 0, NULL, args, NULL);
}

static int check_gemm(CUmodule mod, const struct gemv_case *test, CUfunction gemv,
                      CUdeviceptr raw, CUdeviceptr packed, CUdeviceptr strided,
                      unsigned long tiles)
{
    enum { max_tokens = 9 };
    const int k = test->cols;
    const int q4 = test->type == GGML_TYPE_Q4_K;
    const size_t stride = (size_t)k * sizeof(float);
    const char *name = q4 ? "q4k_gemm" : "q6k_gemm";
    CUfunction gemm;
    CUdeviceptr dx, dy;
    static float x[max_cols];
    float reference[max_tokens][rows], result[max_tokens][rows];
    CHECK_CALL(kuModuleGetFunction(&gemm, mod, name));
    CHECK_CALL(kuMemAlloc(&dx, max_tokens * stride));
    CHECK_CALL(kuMemAlloc(&dy, sizeof(result)));

    /* Different activation scales per token, including an all-zero row.
     * Use the unconverted weights for every single-token reference. */
    torq_gemv_enable(0, 0);
    uint32_t state = 937;
    for (int i = 0; i < max_tokens; ++i) {
        for (int j = 0; j < k; ++j)
            x[j] = ((int)next_random(&state) - 128) * i / 129.0f;
        if (i == 1 || i == 2)
            for (int j = 0; j < k; ++j)
                x[j] = i == 1 ? 127.0f : -127.0f;
        CHECK_CALL(kuMemcpyHtoD(dx + i * stride, x, stride));
        CHECK_CALL(launch(gemv, raw, dx + i * stride, dy + i * sizeof(result[0]), rows, k));
    }
    CHECK_CALL(kuMemcpyDtoH(reference, dy, sizeof(reference)));
    /* Each 32-element U4 group can reach +/-60960 before scaling. */
    if (q4 && (reference[1][0] != 0 || reference[2][0] != 0 ||
               reference[1][1] != 127 * 15 * k || reference[2][1] != -127 * 15 * k)) {
        puts("TORQ Q4_K extreme dot product mismatch");
        return 1;
    }
    /* Q6_K groups reach +/-65024, beyond signed 16-bit accumulation. */
    if (!q4 && (reference[1][0] != -127 * 32 * k || reference[2][0] != 127 * 32 * k ||
                reference[1][1] != 127 * 31 * k || reference[2][1] != -127 * 31 * k)) {
        puts("TORQ Q6_K extreme dot product mismatch");
        return 1;
    }

    /* Reuse the same allocations across modes. Scale layout belongs to
     * the packed matrix, even when the selected kernel changes. */
    const CUdeviceptr weights[] = {raw, packed, strided};
    void (*enable)(int) = q4 ? torq_q4_enable : torq_q6_enable;
    const int default_mode = q4 ? TORQ_Q4_WIDE : 1;
    for (int layout = 0; layout < 3; ++layout) {
        int cached = layout != 0;
        /* Check both single-row loops against the original raw-weight
         * kernel, including a mode change after the scale upload. */
        for (int fast = 0; fast <= 1; ++fast) {
            torq_gemv_enable(fast, fast);
            CHECK_CALL(kuMemsetD8(dy, 0xff, sizeof(result)));
            for (int i = 0; i < max_tokens; ++i)
                CHECK_CALL(launch(gemv, weights[layout], dx + i * stride,
                                  dy + i * sizeof(result[0]), rows, k));
            CHECK_CALL(kuMemcpyDtoH(result, dy, sizeof(result)));
            if (memcmp(result, reference, sizeof(result))) {
                printf("TORQ %s mismatch K=%d layout=%d fast=%d\n",
                       test->kernel_name, k, layout, fast);
                return 1;
            }
        }
        for (int mode = default_mode; mode >= (q4 ? TORQ_Q4_SERIAL : -1); --mode) {
            enable(mode);
            for (int t = 2; t <= max_tokens; ++t) {
                /* Q6 controls cover a full panel and a three-row tail. */
                if (!q4 && mode <= 0 && t != 7)
                    continue;
                unsigned long visits = tiles * ((t + 7) / 8);
                CHECK_CALL(kuMemsetD8(dy, 0xff, sizeof(result)));
                struct torq_pack_stats before = torq_pack_stats();
                struct torq_q4_stats start = torq_q4_stats();
                struct torq_q6_stats start6 = torq_q6_stats();
                CHECK_CALL(launch_gemm(gemm, weights[layout], dx, dy, t, rows, k));
                CHECK_CALL(kuMemcpyDtoH(result, dy, sizeof(result)));
                struct torq_pack_stats after = torq_pack_stats();
                struct torq_q4_stats end = torq_q4_stats();
                struct torq_q6_stats end6 = torq_q6_stats();

                /* One-row tails stay on the upstream single-row kernel.
                 * A 5..8 row tile must use one pass, including T=8+1. */
                int width = q4 && mode >= TORQ_Q4_STRIDED ? 8 : 4;
                int shared = mode > 0 ? t - (t % width == 1) : 0;
                unsigned long panels = tiles * ((shared + width - 1) / width);
                unsigned long wide = width == 8 && t >= 5 ? tiles : 0;
                unsigned long saved = mode > 0 ? tiles * (t / 4 + (t % 4 == 3)) : 0;
                if (end.panels - start.panels != (q4 ? panels : 0) ||
                    end.rows - start.rows != (q4 ? tiles * shared : 0) ||
                    end.wide_panels - start.wide_panels != wide ||
                    end.wide_rows - start.wide_rows != wide * shared ||
                    end6.panels - start6.panels != (q4 ? 0 : panels) ||
                    end6.rows - start6.rows != (q4 ? 0 : tiles * shared) ||
                    end6.saved_passes - start6.saved_passes != (q4 ? 0 : saved)) {
                    printf("TORQ %s panel mismatch T=%d K=%d layout=%d mode=%d\n",
                           name, t, k, layout, mode);
                    return 1;
                }
                if (memcmp(result, reference, t * sizeof(result[0])) ||
                    after.batch_reuses - before.batch_reuses != tiles * t - visits ||
                    after.scale_hits - before.scale_hits != (cached ? visits : 0) ||
                    after.scale_expansions - before.scale_expansions != (cached ? 0 : visits)) {
                    printf("TORQ %s output or scale reuse mismatch T=%d K=%d layout=%d mode=%d\n",
                           name, t, k, layout, mode);
                    return 1;
                }
                for (size_t j = t * sizeof(result[0]); j < sizeof(result); ++j) {
                    if (((const uint8_t *)result)[j] != 0xff) {
                        printf("TORQ %s wrote past token batch T=%d K=%d\n", name, t, k);
                        return 1;
                    }
                }
            }
        }
    }
    enable(default_mode);
    if (launch_gemm(gemm, raw, dx, dy, 0, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx, dy, 2, -1, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx, dy, 2, rows, k - 1) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw + 1, dx, dy, 2, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx + sizeof(float), dy, max_tokens, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx, dy + sizeof(float), max_tokens, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx, dx + stride, 2, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch_gemm(gemm, raw, dx, raw + 2, 2, rows, k) != KUDA_ERROR_INVALID_VALUE) {
        printf("TORQ %s accepted invalid dimensions, short buffers or an overlap\n", name);
        return 1;
    }
    CHECK_CALL(kuMemFree(dy));
    CHECK_CALL(kuMemFree(dx));
    return 0;
}

static int within(double diff, double tolerance)
{
    return diff >= -tolerance && diff <= tolerance;
}

static int check_readback(CUdeviceptr dw, const uint8_t *expected, size_t size)
{
    /* Deliberately cross GGUF block and row boundaries. */
    uint8_t bytes[512];
    for (size_t off = 0; off < size; off += sizeof(bytes)) {
        size_t n = size - off < sizeof(bytes) ? size - off : sizeof(bytes);
        CHECK_CALL(kuMemcpyDtoH(bytes, dw + off, n));
        if (memcmp(bytes, expected + off, n)) {
            printf("TORQ GGUF readback mismatch at offset %lu\n", (unsigned long)off);
            return 1;
        }
    }
    return 0;
}

static int check_case(const struct gemv_case *test, CUmodule rvv_mod)
{
    static uint8_t weights[rows * (max_cols / block_cols) * max_block_size];
    static float x[max_cols], decoded[max_cols], quant_input[max_cols];
    float rvv[rows];
    int k = test->cols;
    size_t block_size = ggml_type_size(test->type);
    size_t blocks_per_row = (size_t)k / block_cols;
    size_t row_bytes = blocks_per_row * block_size;
    size_t weight_bytes = rows * row_bytes;
    size_t input_bytes = (size_t)k * sizeof(*x);
    const size_t weight_offset = 2;
    uint32_t random_state = 173;
    CUdeviceptr weight_base, dx, dy;
    CUfunction rvv_fn;

    make_weights(weights, rows * blocks_per_row, block_size, test->type, &random_state);
    if (test->type == GGML_TYPE_Q4_K) {
        /* First two output rows are exactly 0 and 15, with unit scales
         * and zero minima. Leave the other rows random. */
        for (size_t b = 0; b < 2 * blocks_per_row; ++b) {
            uint8_t *block = weights + b * block_size;
            memset(block, 0, 16);
            block[1] = 0x3c; /* FP16 1.0 */
            memset(block + 4, 1, 4);
            memset(block + 12, 1, 4);
            memset(block + 16, b < blocks_per_row ? 0 : 0xff, block_size - 16);
        }
    } else {
        /* All six bits clear/set give -32 and +31 with unit scales. */
        for (size_t b = 0; b < 2 * blocks_per_row; ++b) {
            uint8_t *block = weights + b * block_size;
            memset(block, b < blocks_per_row ? 0 : 0xff, 192);
            memset(block + 192, 1, 16);
            block[208] = 0;
            block[209] = 0x3c;
        }
    }
    for (int i = 0; i < k; ++i)
        x[i] = ((int)next_random(&random_state) - 128) / 129.0f;

    /* Independently reconstruct the INT8 activation followed by its block scale.
     * Include a zero block, arbitrary inputs, and exact half-way cases. */
    for (int block = 0; block < k; block += block_cols) {
        if (block == block_cols) {
            for (int i = block; i < block + block_cols; ++i)
                x[i] = 0.0f;
        } else if (block == 2 * block_cols) {
            x[block] = 127.0f / 128.0f;
            x[block + 1] = -3.5f / 128.0f;
            x[block + 2] = 2.5f / 128.0f;
        }
        float maximum = 0.0f;
        for (int i = block; i < block + block_cols; ++i)
            maximum = fmaxf(maximum, fabsf(x[i]));
        float scale = maximum / 127.0f;
        for (int i = block; i < block + block_cols; ++i) {
            float code = scale ? x[i] / scale : 0.0f;
            int rounded = (int)floor((double)code);
            float fraction = code - (float)rounded;
            if (fraction > 0.5f || (fraction == 0.5f && rounded % 2))
                ++rounded;
            quant_input[i] = scale * rounded;
        }
    }

    CHECK_CALL(kuModuleGetFunction(&rvv_fn, rvv_mod, test->kernel_name));
    CHECK_CALL(kuMemAlloc(&weight_base, weight_offset + weight_bytes));
    CHECK_CALL(kuMemAlloc(&dx, input_bytes));
    CHECK_CALL(kuMemAlloc(&dy, sizeof(rvv)));
    /* Exercise the byte-addressed W ABI at +2. Q6_K's 210-byte block
     * stride also changes the word alignment across adjacent blocks. */
    CUdeviceptr dw = weight_base + weight_offset;
    CHECK_CALL(kuMemcpyHtoD(dw, weights, weight_bytes));
    CHECK_CALL(kuMemcpyHtoD(dx, x, input_bytes));

    const float sentinel = 123456.0f;
    for (int i = 0; i < rows; ++i)
        rvv[i] = sentinel;
    CHECK_CALL(kuMemcpyHtoD(dy, rvv, sizeof(rvv)));
    CHECK_CALL(launch(rvv_fn, dw, dx, dy, rows, k));
    CHECK_CALL(kuCtxSynchronize());
    CHECK_CALL(kuMemcpyDtoH(rvv, dy, sizeof(rvv)));

    for (int i = 0; i < rows; ++i) {
        if (ggml_dequantize(test->type, weights + (size_t)i * row_bytes, decoded, k) != 0)
            return 1;
        double reference = 0, magnitude = 0;
        for (int j = 0; j < k; ++j) {
            double product = (double)decoded[j] * quant_input[j];
            reference += product;
            magnitude += product < 0 ? -product : product;
        }
        /* Bound FP32 accumulation error even near cancellation. */
        const double tolerance = 1e-6 + 5e-5 * magnitude;
        if (!within(rvv[i] - reference, tolerance)) {
            printf("TORQ %s mismatch row=%d K=%d rvv=%g ref=%g tol=%g\n",
                   test->kernel_name, i, k, (double)rvv[i],
                   reference, tolerance);
            return 1;
        }
    }

    if (launch(rvv_fn, dw, dx, dy, rows, k - 1) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw + 1, dx, dy, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw, dx + sizeof(*x), dy, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw, dx, dy + sizeof(*rvv), rows, k) != KUDA_ERROR_INVALID_VALUE) {
        printf("TORQ %s accepted a malformed K or short buffer\n", test->kernel_name);
        return 1;
    }

    /* libllm prepacks whole tensors. A tied output matrix is also read
     * as individual embedding rows, directly or through a device copy. */
    CUfunction prepack, row_fn;
    CHECK_CALL(kuModuleGetFunction(&prepack, rvv_mod, "k3_prepack"));
    CHECK_CALL(kuModuleGetFunction(&row_fn, rvv_mod,
                                   test->type == GGML_TYPE_Q4_K ? "q4k_row" : "q6k_row"));
    CHECK_CALL(kuMemAlloc(&dw, weight_bytes));
    CHECK_CALL(kuMemcpyHtoD(dw, weights, weight_bytes));
    int n = rows, type = (int)test->type;
    void *args[] = {&dw, &n, &k, &type};
    struct torq_pack_stats before = torq_pack_stats();
    for (int i = 0; i < 2; ++i)
        CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuMemcpyDtoD(dw, dw, weight_bytes));
    CHECK_CALL(kuMemsetD8(dw, 0, 0));
    if (kuMemcpyDtoD(dw, dx, weight_bytes) != KUDA_ERROR_INVALID_VALUE)
        return 1; /* the shorter source must not invalidate packed weights */
    uint8_t copied[max_block_size * (max_cols / block_cols)];
    for (int i = 0; i < rows; ++i) {
        size_t offset = (size_t)i * row_bytes;
        CHECK_CALL(kuMemcpyDtoD(dx, dw + offset, row_bytes));
        CHECK_CALL(kuMemcpyDtoH(copied, dx, row_bytes));
        void *row_args[] = {&dw, &dx, &i, &k};
        CHECK_CALL(kuLaunchKernel(row_fn, 1, 1, 1, 64, 1, 1, 0, NULL, row_args, NULL));
        CHECK_CALL(kuMemcpyDtoH(quant_input, dx, input_bytes));
        if (memcmp(copied, weights + offset, row_bytes) ||
            ggml_dequantize(test->type, weights + offset, decoded, k) != 0 ||
            memcmp(decoded, quant_input, input_bytes)) {
            printf("TORQ %s packed embedding mismatch row=%d K=%d\n", test->kernel_name, i, k);
            return 1;
        }
    }
    CHECK_CALL(kuMemcpyHtoD(dx, x, input_bytes));
    CHECK_CALL(kuMemsetD8(dy, 0, sizeof(rvv)));
    CHECK_CALL(launch(rvv_fn, dw, dx, dy, rows, k));
    CHECK_CALL(kuMemcpyDtoH(decoded, dy, sizeof(rvv)));
    struct torq_pack_stats after = torq_pack_stats();
    if (memcmp(decoded, rvv, sizeof(rvv)) || after.matrices != before.matrices + 1 ||
        after.streamed_tiles - before.streamed_tiles !=
            (blocks_per_row > 1 ? after.reused_tiles - before.reused_tiles : 0) ||
        after.scale_bytes <= before.scale_bytes ||
        after.reused_tiles <= before.reused_tiles || after.online_tiles != before.online_tiles ||
        after.reused_tiles - before.reused_tiles != after.prepacked_tiles - before.prepacked_tiles) {
        printf("TORQ %s prepack or reuse failed K=%d\n", test->kernel_name, k);
        return 1;
    }

    /* Keep a second matrix with the original [row,group] scales. */
    CUdeviceptr strided;
    CHECK_CALL(kuMemAlloc(&strided, weight_bytes));
    CHECK_CALL(kuMemcpyHtoD(strided, weights, weight_bytes));
    void *old_args[] = {&strided, &n, &k, &type};
    torq_q4_enable(TORQ_Q4_FOUR);
    torq_gemv_enable(0, 0);
    CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, old_args, NULL));
    torq_gemv_enable(1, 1);
    torq_q4_enable(TORQ_Q4_WIDE);
    if (check_gemm(rvv_mod, test, rvv_fn, weight_base + weight_offset, dw, strided,
                   after.prepacked_tiles - before.prepacked_tiles))
        return 1;
    CHECK_CALL(kuMemFree(strided));
    CHECK_CALL(kuMemFree(weight_base));

    /* A partial upload must invalidate scales and preserve surrounding bytes. */
    if (check_readback(dw, weights, weight_bytes))
        return 1;
    CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
    size_t pos = weight_bytes - row_bytes + (test->type == GGML_TYPE_Q4_K ? 4 : 192);
    weights[pos] ^= 0xff;
    CHECK_CALL(kuMemcpyHtoD(dw + pos, weights + pos, 1));
    if (torq_pack_stats().scale_bytes != before.scale_bytes) {
        printf("TORQ %s stale scale cache after partial upload\n", test->kernel_name);
        return 1;
    }
    if (check_readback(dw, weights, weight_bytes))
        return 1;

    /* Exercise overlapping copies and both memset widths on packed data. */
    CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuMemcpyDtoD(dw + 1, dw, row_bytes));
    memmove(weights + 1, weights, row_bytes);
    CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuMemsetD32(dw + 4, 0xa5a5a5a5, 2));
    memset(weights + 4, 0xa5, 8);
    CHECK_CALL(kuLaunchKernel(prepack, 1, 1, 1, 1, 1, 1, 0, NULL, args, NULL));
    CHECK_CALL(kuMemsetD8(dw + 17, 0x5a, 7));
    memset(weights + 17, 0x5a, 7);
    if (check_readback(dw, weights, weight_bytes))
        return 1;
    CHECK_CALL(kuMemFree(dw));
    CHECK_CALL(kuMemFree(dy));
    CHECK_CALL(kuMemFree(dx));
    return 0;
}

static int check_modules(void)
{
    torq_q4_enable(TORQ_Q4_WIDE);
    torq_q6_enable(1);
    static const struct gemv_case cases[] = {
        {GGML_TYPE_Q4_K, "q4k_gemv", block_cols},
        {GGML_TYPE_Q4_K, "q4k_gemv", max_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", block_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", max_cols},
    };
    CUmodule rvv;
    CHECK_CALL(kuModuleLoad(&rvv, TOQR_LLAMA_PATH));
    for (size_t i = 0; i < sizeof(cases) / sizeof(*cases); ++i)
        if (check_case(&cases[i], rvv))
            return 1;
    puts("TORQ_QUANT_GEMV_OK formats=2 cases=4 rows=17");
    puts("TORQ_GEMV_COMPARE_OK formats=2 layouts=3 inputs=9");
    puts("TORQ_Q4_GEMM_OK tokens=2-9 modes=4 layouts=3");
    return 0;
}

int toqr_check_quant_gemv(void)
{
    CUdevice dev;
    CUcontext ctx;
    CHECK_CALL(kuInit(0));
    CHECK_CALL(kuDeviceGet(&dev, 0));
    CHECK_CALL(kuCtxCreate(&ctx, 0, dev));
    int result = check_modules();
    /* Frees the module and any allocations left by an early failure. */
    CHECK_CALL(kuCtxDestroy(ctx));
    return result;
}
