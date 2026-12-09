// SPDX-License-Identifier: Apache-2.0
#include <gguf.h>
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("TOQR quant GEMV: %s returned %d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

enum { rows = 17, block_cols = 256, max_cols = 768, max_block_size = 210 };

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

static int within(double diff, double tolerance)
{
    return diff >= -tolerance && diff <= tolerance;
}

static int check_case(const struct gemv_case *test, CUmodule scalar_mod, CUmodule rvv_mod)
{
    uint8_t weights[rows * (max_cols / block_cols) * max_block_size];
    float x[max_cols], decoded[max_cols], scalar[rows], rvv[rows];
    int k = test->cols;
    size_t block_size = ggml_type_size(test->type);
    size_t blocks_per_row = (size_t)k / block_cols;
    size_t row_bytes = blocks_per_row * block_size;
    size_t weight_bytes = rows * row_bytes;
    size_t input_bytes = (size_t)k * sizeof(*x);
    const size_t weight_offset = 2;
    uint32_t random_state = 173;
    CUdeviceptr weight_base, dx, dy;
    CUfunction scalar_fn, rvv_fn;

    make_weights(weights, rows * blocks_per_row, block_size, test->type, &random_state);
    for (int i = 0; i < k; ++i)
        x[i] = ((int)next_random(&random_state) - 128) / 129.0f;

    CHECK_CALL(kuModuleGetFunction(&scalar_fn, scalar_mod, test->kernel_name));
    CHECK_CALL(kuModuleGetFunction(&rvv_fn, rvv_mod, test->kernel_name));
    CHECK_CALL(kuMemAlloc(&weight_base, weight_offset + weight_bytes));
    CHECK_CALL(kuMemAlloc(&dx, input_bytes));
    CHECK_CALL(kuMemAlloc(&dy, sizeof(scalar)));
    /* Exercise the byte-addressed W ABI at +2. Q6_K's 210-byte block
     * stride also changes the word alignment across adjacent blocks. */
    CUdeviceptr dw = weight_base + weight_offset;
    CHECK_CALL(kuMemcpyHtoD(dw, weights, weight_bytes));
    CHECK_CALL(kuMemcpyHtoD(dx, x, input_bytes));

    const float sentinel = 123456.0f;
    for (int i = 0; i < rows; ++i)
        rvv[i] = sentinel;
    CHECK_CALL(kuMemcpyHtoD(dy, rvv, sizeof(rvv)));
    CHECK_CALL(launch(scalar_fn, dw, dx, dy, rows, k));
    CHECK_CALL(kuCtxSynchronize());
    CHECK_CALL(kuMemcpyDtoH(scalar, dy, sizeof(scalar)));
    CHECK_CALL(kuMemcpyHtoD(dy, rvv, sizeof(rvv)));
    CHECK_CALL(launch(rvv_fn, dw, dx, dy, rows, k));
    CHECK_CALL(kuCtxSynchronize());
    CHECK_CALL(kuMemcpyDtoH(rvv, dy, sizeof(rvv)));

    for (int i = 0; i < rows; ++i) {
        if (ggml_dequantize(test->type, weights + (size_t)i * row_bytes, decoded, k) != 0)
            return 1;
        double reference = 0, magnitude = 0;
        for (int j = 0; j < k; ++j) {
            double product = (double)decoded[j] * x[j];
            reference += product;
            magnitude += product < 0 ? -product : product;
        }
        /* The scalar recurrence and vector reduction use different summation
         * orders. Scale the error budget by the sum of absolute terms, so
         * cancellation in a near-zero result does not cause a false mismatch. */
        const double tolerance = 1e-6 + 5e-5 * magnitude;
        if (!within(scalar[i] - reference, tolerance) ||
            !within(rvv[i] - reference, tolerance) ||
            !within(rvv[i] - scalar[i], 2 * tolerance)) {
            printf("TOQR %s mismatch row=%d K=%d scalar=%g rvv=%g ref=%g tol=%g\n",
                   test->kernel_name, i, k, (double)scalar[i], (double)rvv[i],
                   reference, tolerance);
            return 1;
        }
    }

    if (launch(rvv_fn, dw, dx, dy, rows, k - 1) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw + 1, dx, dy, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw, dx + sizeof(*x), dy, rows, k) != KUDA_ERROR_INVALID_VALUE ||
        launch(rvv_fn, dw, dx, dy + sizeof(*rvv), rows, k) != KUDA_ERROR_INVALID_VALUE) {
        printf("TOQR %s accepted a malformed K or short buffer\n", test->kernel_name);
        return 1;
    }
    CHECK_CALL(kuMemFree(dy));
    CHECK_CALL(kuMemFree(dx));
    CHECK_CALL(kuMemFree(weight_base));
    return 0;
}

static int check_modules(void)
{
    static const struct gemv_case cases[] = {
        {GGML_TYPE_Q4_K, "q4k_gemv", block_cols},
        {GGML_TYPE_Q4_K, "q4k_gemv", max_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", block_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", max_cols},
    };
    CUmodule scalar, rvv;
    CHECK_CALL(kuModuleLoad(&scalar, "/etc/toqr/llama-scalar.toqr"));
    CHECK_CALL(kuModuleLoad(&rvv, "/etc/toqr/llama-rvv.toqr"));
    for (size_t i = 0; i < sizeof(cases) / sizeof(*cases); ++i)
        if (check_case(&cases[i], scalar, rvv))
            return 1;
    puts("TOQR_QUANT_GEMV_OK formats=2 cases=4 rows=17");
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
    /* Frees both modules and any allocations left by an early failure. */
    CHECK_CALL(kuCtxDestroy(ctx));
    return result;
}
