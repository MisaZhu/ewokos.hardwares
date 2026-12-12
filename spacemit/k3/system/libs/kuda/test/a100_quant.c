/* a100_quant.c - A100 量化 GEMV 对拍(移植自 a210 check_quant_gemv)。
 * 随机构造 GGUF Q4_K/Q6_K 块,独立重构 INT8 激活, RVV gemv 结果对
 * ggml_dequantize×quant_input 的 double 参考。cols 覆盖真实模型 2048。 */
#include <gguf.h>
#include <kuda.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CHECK_CALL(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("a100_quant: %s rc=%d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

enum { rows = 64, block_cols = 256, max_cols = 2048, max_block_size = 210 };

struct gemv_case { uint32_t type; const char *kernel_name; int cols; };

static uint32_t next_random(uint32_t *state) {
    *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
    return *state >> 24;
}

static void make_weights(uint8_t *weights, size_t block_count,
                         size_t block_size, uint32_t type, uint32_t *state) {
    for (size_t b = 0; b < block_count; ++b) {
        uint8_t *block = weights + b * block_size;
        for (size_t i = 0; i < block_size; ++i)
            block[i] = next_random(state);
        if (type == GGML_TYPE_Q4_K) {
            block[1] = 0x14; block[3] = 0x10;
        } else {
            block[208] |= 1;
            block[209] = b % 3 == 0 ? 0 : b % 3 == 1 ? 0x14 : 0x94;
        }
    }
}

static CUresult launch(CUfunction fn, CUdeviceptr dw, CUdeviceptr dx,
                       CUdeviceptr dy, int n, int k) {
    void *args[] = {&dw, &dx, &dy, &n, &k};
    return kuLaunchKernel(fn, 1, 1, 1, 32, 1, 1, 0, NULL, args, NULL);
}

static int within(double diff, double tol) { return diff >= -tol && diff <= tol; }

static int check_case(const struct gemv_case *test, CUmodule mod) {
    static uint8_t weights[rows * (max_cols / block_cols) * max_block_size];
    static float x[max_cols], decoded[max_cols], quant_input[max_cols], rvv[rows];
    int k = test->cols;
    size_t block_size = ggml_type_size(test->type);
    size_t blocks_per_row = (size_t)k / block_cols;
    size_t row_bytes = blocks_per_row * block_size;
    size_t weight_bytes = rows * row_bytes;
    size_t input_bytes = (size_t)k * sizeof(*x);
    const size_t weight_offset = 2;
    uint32_t random_state = 173;
    CUdeviceptr weight_base, dx, dy;
    CUfunction fn;

    make_weights(weights, rows * blocks_per_row, block_size, test->type, &random_state);
    for (int i = 0; i < k; ++i)
        x[i] = ((int)next_random(&random_state) - 128) / 129.0f;

    for (int block = 0; block < k; block += block_cols) {
        if (block == block_cols) {
            for (int i = block; i < block + block_cols; ++i) x[i] = 0.0f;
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
            if (fraction > 0.5f || (fraction == 0.5f && rounded % 2)) ++rounded;
            quant_input[i] = scale * rounded;
        }
    }

    CHECK_CALL(kuModuleGetFunction(&fn, mod, test->kernel_name));
    CHECK_CALL(kuMemAlloc(&weight_base, weight_offset + weight_bytes));
    CHECK_CALL(kuMemAlloc(&dx, input_bytes));
    CHECK_CALL(kuMemAlloc(&dy, sizeof(rvv)));
    CUdeviceptr dw = weight_base + weight_offset;
    CHECK_CALL(kuMemcpyHtoD(dw, weights, weight_bytes));
    CHECK_CALL(kuMemcpyHtoD(dx, x, input_bytes));
    for (int i = 0; i < rows; ++i) rvv[i] = 123456.0f;
    CHECK_CALL(kuMemcpyHtoD(dy, rvv, sizeof(rvv)));
    CHECK_CALL(launch(fn, dw, dx, dy, rows, k));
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
        const double tolerance = 1e-6 + 5e-5 * magnitude;
        if (!within(rvv[i] - reference, tolerance)) {
            printf("a100_quant %s MISMATCH row=%d K=%d rvv=%g ref=%g tol=%g\n",
                   test->kernel_name, i, k, (double)rvv[i], reference, tolerance);
            return 1;
        }
    }
    printf("a100_quant %s K=%d OK (%d rows)\n", test->kernel_name, k, rows);
    CHECK_CALL(kuMemFree(dy));
    CHECK_CALL(kuMemFree(dx));
    CHECK_CALL(kuMemFree(weight_base));
    return 0;
}

int main(void) {
    static const struct gemv_case cases[] = {
        {GGML_TYPE_Q4_K, "q4k_gemv", block_cols},
        {GGML_TYPE_Q4_K, "q4k_gemv", 768},
        {GGML_TYPE_Q4_K, "q4k_gemv", max_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", block_cols},
        {GGML_TYPE_Q6_K, "q6k_gemv", 768},
        {GGML_TYPE_Q6_K, "q6k_gemv", max_cols},
    };
    CUdevice dev; CUcontext ctx; CUmodule mod;
    CHECK_CALL(kuInit(0));
    CHECK_CALL(kuDeviceGet(&dev, 0));
    CHECK_CALL(kuCtxCreate(&ctx, 0, dev));
    CHECK_CALL(kuModuleLoad(&mod, "/lib/kuda/ops.a100"));
    int rc = 0;
    for (size_t i = 0; i < sizeof(cases) / sizeof(*cases); ++i)
        if (check_case(&cases[i], mod)) { rc = 1; break; }
    if (!rc) printf("A100_QUANT_GEMV_OK\n");
    kuCtxDestroy(ctx);
    return rc;
}