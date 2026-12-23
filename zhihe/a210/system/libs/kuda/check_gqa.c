// SPDX-License-Identifier: Apache-2.0
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include "toqr.h"

#define CHECK(call) do { \
    CUresult rc_ = (call); \
    if (rc_ != KUDA_SUCCESS) { \
        printf("TORQ GQA: %s returned %d\n", #call, (int)rc_); \
        return 1; \
    } \
} while (0)

static CUresult launch(CUfunction fn, CUdeviceptr q, CUdeviceptr k, CUdeviceptr v,
                       CUdeviceptr out, int heads, int kv, int hd, int plen, int limit,
                       int rows, int block)
{
    float scale = 0.125f;
    void *args[] = {&q, &k, &v, &out, &heads, &kv, &hd, &plen, &limit, &scale};
    return kuLaunchKernel(fn, rows * heads, 1, 1, block, 1, 1, 0, NULL, args, NULL);
}

static void fill(float *data, int count, uint32_t *state)
{
    for (int i = 0; i < count; ++i) {
        *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
        data[i] = ((int)(*state >> 24) - 128) / 128.0f;
    }
}

static int check_case(CUfunction decode, CUfunction prefill, int heads, int kv, int hd,
                      int pos0, int rows)
{
    /* Keep only one row of each result on the host, off the task stack. */
    static float data[16 * 128], reference[16 * 128];
    int qd = heads * hd, kd = kv * hd, limit = pos0 + rows, plen = pos0 + 1;
    if (qd > (int)(sizeof(data) / sizeof(data[0])))
        return 1;
    size_t qb = qd * sizeof(float), kb = kd * sizeof(float);
    CUdeviceptr q, k, v, out, ref;
    CHECK(kuMemAlloc(&q, rows * qb));
    CHECK(kuMemAlloc(&k, limit * kb));
    CHECK(kuMemAlloc(&v, limit * kb));
    CHECK(kuMemAlloc(&out, rows * qb));
    CHECK(kuMemAlloc(&ref, qb));
    uint32_t state = 47;
    for (int p = 0; p < limit; ++p) {
        fill(data, kd, &state);
        CHECK(kuMemcpyHtoD(k + p * kb, data, kb));
        fill(data, kd, &state);
        /* Only the last query may see this marker, in every KV group. */
        for (int h = 0; h < kv; ++h)
            data[h * hd] = p == limit - 1 ? 1.0f : 0.0f;
        CHECK(kuMemcpyHtoD(v + p * kb, data, kb));
    }
    for (int t = 0; t < rows; ++t) {
        fill(data, qd, &state);
        CHECK(kuMemcpyHtoD(q + t * qb, data, qb));
    }
    CHECK(kuMemsetD8(out, 0xff, rows * qb));
    CHECK(launch(prefill, q, k, v, out, heads, kv, hd, plen, limit, rows, 64));
    for (int t = 0; t < rows; ++t) {
        CHECK(launch(decode, q + t * qb, k, v, ref, heads, kv, hd, plen + t, limit, 1, 256));
        CHECK(kuMemcpyDtoH(reference, ref, qb));
        CHECK(kuMemcpyDtoH(data, out + t * qb, qb));
        for (int i = 0; i < qd; ++i) {
            float diff = data[i] - reference[i];
            int causal = t == rows - 1 ? data[i] > 0.0f : data[i] == 0.0f;
            if (!(diff >= -2e-5f && diff <= 2e-5f) || (i % hd == 0 && !causal)) {
                printf("TORQ GQA mismatch T=%d pos=%d i=%d got=%g expected=%g\n",
                       rows, pos0 + t, i, (double)data[i], (double)reference[i]);
                return 1;
            }
        }
    }

    /* Validate the complete causal span, including the last key and value. */
    size_t step = sizeof(float);
    const struct {
        CUdeviceptr q, k, v, out;
        int limit, rows;
    } bad[] = {
        {q, k, v, out, limit - 1, rows},
        {q, k, v, out, limit, 1},
        {q + step, k, v, out, limit, rows},
        {q, k + step, v, out, limit, rows},
        {q, k, v + step, out, limit, rows},
        {q, k, v, out + step, limit, rows},
        {q, k, v, q, limit, rows},
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(*bad); ++i) {
        CUresult rc = launch(prefill, bad[i].q, bad[i].k, bad[i].v, bad[i].out,
                             heads, kv, hd, plen, bad[i].limit, bad[i].rows, 64);
        if (rc != KUDA_ERROR_INVALID_VALUE) {
            printf("TORQ GQA malformed case %d returned %d\n", (int)i, (int)rc);
            return 1;
        }
    }
    if (launch(prefill, q, k, v, out, heads, kv, hd, plen, limit, rows, 32)
        != KUDA_ERROR_INVALID_VALUE)
        return 1;
    CHECK(kuMemFree(ref));
    CHECK(kuMemFree(out));
    CHECK(kuMemFree(v));
    CHECK(kuMemFree(k));
    CHECK(kuMemFree(q));
    return 0;
}

static int check_module(void)
{
    CUmodule module;
    CUfunction decode, prefill;
    CHECK(kuModuleLoad(&module, TOQR_LLAMA_PATH));
    CHECK(kuModuleGetFunction(&decode, module, "attention_decode_gqa"));
    CHECK(kuModuleGetFunction(&prefill, module, "attention_prefill_gqa_rows"));
    if (check_case(decode, prefill, 4, 4, 64, 0, 2) ||
        check_case(decode, prefill, 6, 2, 37, 13, 3) ||
        check_case(decode, prefill, 16, 8, 128, 248, 8) ||
        check_case(decode, prefill, 4, 2, 128, 0, 7))
        return 1;
    CHECK(kuModuleUnload(module));
    return 0;
}

int torq_check_gqa(void)
{
    CUdevice dev;
    CUcontext ctx;
    CHECK(kuInit(0));
    CHECK(kuDeviceGet(&dev, 0));
    CHECK(kuCtxCreate(&ctx, 0, dev));
    int result = check_module();
    /* The context owns any allocations left by an early failure. */
    CHECK(kuCtxDestroy(ctx));
    if (!result)
        puts("TORQ_GQA_OK cases=4 rows=20");
    return result;
}
