// SPDX-License-Identifier: Apache-2.0
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "profile.h"
#include "tile_attention_rvv.h"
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
    float scale = hd == 128 ? 0.08838834765f : 0.125f;
    void *args[] = {&q, &k, &v, &out, &heads, &kv, &hd, &plen, &limit, &scale};
    return kuLaunchKernel(fn, rows * heads, 1, 1, block, 1, 1, 0, NULL, args, NULL);
}

static void fill(float *data, int count, uint32_t *state)
{
    for (int i = 0; i < count; ++i) {
        *state = *state * UINT32_C(1664525) + UINT32_C(1013904223);
        /* Non-dyadic inputs exercise the change in FP32 summation order. */
        data[i] = ((int)(*state >> 24) - 128) / 129.0f;
    }
}

static int check_case(CUfunction decode, CUfunction candidate, int heads, int kv, int hd,
                      int pos0, int rows, int overwrite, float *max_error)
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
    for (int t = 0; t < rows; ++t) {
        fill(data, qd, &state);
        CHECK(kuMemcpyHtoD(q + t * qb, data, qb));
    }
    /* Keep Q, addresses and lengths fixed. Replace K alone, then V alone,
     * so a stale transposed key or packed value fails against row decode. */
    for (int pass = 0; pass < (overwrite ? 3 : 1); ++pass) {
        for (int p = 0; p < limit; ++p) {
            if (pass != 2) {
                fill(data, kd, &state);
                CHECK(kuMemcpyHtoD(k + p * kb, data, kb));
            }
            if (pass != 1) {
                fill(data, kd, &state);
                /* Only the last query may see this marker, in every KV group. */
                for (int h = 0; h < kv; ++h)
                    data[h * hd] = p == limit - 1 ? 1.0f : 0.0f;
                CHECK(kuMemcpyHtoD(v + p * kb, data, kb));
            }
        }
        CHECK(kuMemsetD8(out, 0xff, rows * qb));
        CHECK(launch(candidate, q, k, v, out, heads, kv, hd, plen, limit, rows,
                     rows == 1 ? 256 : 64));
        for (int t = 0; t < rows; ++t) {
            CHECK(launch(decode, q + t * qb, k, v, ref, heads, kv, hd, plen + t, limit, 1, 256));
            CHECK(kuMemcpyDtoH(reference, ref, qb));
            CHECK(kuMemcpyDtoH(data, out + t * qb, qb));
            for (int i = 0; i < qd; ++i) {
                float diff = data[i] - reference[i];
                float error = diff < 0 ? -diff : diff;
                int causal = t == rows - 1 ? data[i] > 0.0f : data[i] == 0.0f;
                if (!(error <= (rows == 1 ? 0.0f : 2e-5f)) || (i % hd == 0 && !causal)) {
                    printf("TORQ GQA mismatch pass=%d T=%d pos=%d i=%d got=%g expected=%g\n",
                           pass, rows, pos0 + t, i, (double)data[i], (double)reference[i]);
                    return 1;
                }
                if (error > *max_error)
                    *max_error = error;
            }
        }
    }

    if (rows == 1)
        goto done;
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
        CUresult rc = launch(candidate, bad[i].q, bad[i].k, bad[i].v, bad[i].out,
                             heads, kv, hd, plen, bad[i].limit, bad[i].rows, 64);
        if (rc != KUDA_ERROR_INVALID_VALUE) {
            printf("TORQ GQA malformed case %d returned %d\n", (int)i, (int)rc);
            return 1;
        }
    }
    if (launch(candidate, q, k, v, out, heads, kv, hd, plen, limit, rows, 32)
        != KUDA_ERROR_INVALID_VALUE)
        return 1;
done:
    CHECK(kuMemFree(ref));
    CHECK(kuMemFree(out));
    CHECK(kuMemFree(v));
    CHECK(kuMemFree(k));
    CHECK(kuMemFree(q));
    return 0;
}

static int check_module(int kt, int vp, float *max_error)
{
    CUmodule module;
    CUfunction decode, prefill;
    CHECK(kuModuleLoad(&module, TOQR_LLAMA_PATH));
    CHECK(kuModuleGetFunction(&decode, module, "attention_decode_gqa"));
    CHECK(kuModuleGetFunction(&prefill, module, "attention_prefill_gqa_rows"));
    static const struct {
        int heads, kv, hd, pos0, rows, overwrite;
    } cases[] = {
        {4, 4, 64, 0, 2, 0},
        {6, 2, 37, 15, 3, 0}, /* first query has exactly 16 visible keys */
        {2, 1, 128, TORQ_GQA_LIMIT - 4, 4, 0},
        /* A second query panel, then a V tail with lengths [0,0,1,1]
         * in the last four-query tile, then a short final block. */
        {8, 2, 37, TORQ_GQA_BLOCK - 5, 5, 0},
        {4, 2, 128, TORQ_GQA_BLOCK + 1 - 6, 6, 0},
        {4, 2, 128, TORQ_GQA_BLOCK - 1 - 7, 7, 0},
        {16, 8, 128, 248, 8, 1}, /* Qwen3-0.6B, 4 KiB KV stride */
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(*cases); ++i) {
        struct torq_phase phases[2] = {0};
        int generated = 0;
        torq_profile_set(phases, &generated);
        int failed = check_case(decode, prefill, cases[i].heads, cases[i].kv, cases[i].hd,
                                cases[i].pos0, cases[i].rows, cases[i].overwrite, max_error);
        torq_profile_set(NULL, NULL);
        if (failed)
            return 1;
        /* The Qwen3 case fits all 16 queries in one panel per KV head.
         * The three passes and their single-row references must pack each
         * selected block exactly three times in total. */
        if (cases[i].overwrite) {
            unsigned long panels = 3UL * cases[i].kv;
            int k_last = cases[i].pos0, v_last = cases[i].pos0 + cases[i].rows - 1;
            if (phases[0].k_blocks != kt * panels * (1 + k_last / TORQ_GQA_BLOCK) ||
                phases[0].v_blocks != vp * panels * (1 + v_last / TORQ_GQA_BLOCK)) {
                printf("TORQ GQA block mismatch K=%lu V=%lu\n",
                       phases[0].k_blocks, phases[0].v_blocks);
                return 1;
            }
        }
    }
    CHECK(kuModuleUnload(module));
    return 0;
}

/* Qwen3-0.6B with a 4 KiB token stride and two layers sharing one allocation. */
enum { heads = 16, kv = 8, hd = 128, qd = heads * hd, kd = kv * hd,
       qb = qd * sizeof(float), kb = kd * sizeof(float), capacity = 51 };

struct cache_case {
    CUfunction reference, decode, prefill;
    CUdeviceptr q, k, out, ref;
};

static int compare_cache(struct cache_case *c, CUdeviceptr v, int end, int rows, int limit)
{
    static float actual[qd], expected[qd];
    int plen = end - rows + 1;
    CHECK(kuMemsetD8(c->out, 0xff, rows * qb));
    CHECK(launch(rows == 1 ? c->decode : c->prefill, c->q, c->k, v, c->out,
                 heads, kv, hd, plen, limit, rows, rows == 1 ? 256 : 64));
    for (int t = 0; t < rows; ++t) {
        CHECK(launch(c->reference, c->q + t * qb, c->k, v, c->ref,
                     heads, kv, hd, plen + t, limit, 1, 256));
        CHECK(kuMemcpyDtoH(expected, c->ref, qb));
        CHECK(kuMemcpyDtoH(actual, c->out + t * qb, qb));
        if (memcmp(actual, expected, qb)) {
            printf("TORQ V cache mismatch plen=%d rows=%d\n", plen + t, rows);
            return 1;
        }
    }
    return 0;
}

static int check_v_writes(CUfunction reference, struct torq_phase *phases, int *generated)
{
    CUmodule module;
    CUfunction gemv, add;
    struct cache_case c = {.reference = reference};
    /* Keep K in row order for bitwise comparison. The reference module
     * still reads the original V even after this module builds a cache. */
    torq_gqa_layout(0, 1);
    torq_gqa_cache_v(1);
    CHECK(kuModuleLoad(&module, TOQR_LLAMA_PATH));
    CHECK(kuModuleGetFunction(&c.decode, module, "attention_decode_gqa"));
    CHECK(kuModuleGetFunction(&c.prefill, module, "attention_prefill_gqa_rows"));
    CHECK(kuModuleGetFunction(&gemv, module, "q6k_gemv"));
    CHECK(kuModuleGetFunction(&add, module, "vec_add"));
    size_t before = torq_gqa_cache_bytes();
    CUdeviceptr v, w;
    CHECK(kuMemAlloc(&c.q, 8 * qb));
    CHECK(kuMemAlloc(&c.out, 8 * qb));
    CHECK(kuMemAlloc(&c.ref, qb));
    CHECK(kuMemAlloc(&c.k, capacity * kb));
    CHECK(kuMemAlloc(&v, 2 * capacity * kb));
    CUdeviceptr second = v + capacity * kb;
    static float row[qd];
    uint32_t state = 71;
    for (int t = 0; t < 8; ++t) {
        fill(row, qd, &state);
        CHECK(kuMemcpyHtoD(c.q + t * qb, row, qb));
    }
    for (int t = 0; t < capacity; ++t) {
        fill(row, kd, &state);
        CHECK(kuMemcpyHtoD(c.k + t * kb, row, kb));
    }
    CHECK(kuMemsetD8(v, 0, 2 * capacity * kb));
    CHECK(kuMemcpyDtoD(v, c.k, 8 * kb));
    CHECK(kuMemcpyDtoD(second, c.k + 2 * kb, 49 * kb));
    /* Prime from a short prefix, append a batch, and read layer two. */
    if (compare_cache(&c, v, 8, 8, capacity))
        return 1;
    CHECK(kuMemcpyDtoD(v + 8 * kb, c.k + 8 * kb, 40 * kb));
    if (compare_cache(&c, v, 48, 8, capacity) || compare_cache(&c, second, 49, 1, capacity))
        return 1;
    const struct torq_phase *p = phases;
    if (p->v_fill_rows != 8 + 49 || p->v_write_rows != 40 || p->v_cache_calls != 2 ||
        p->v_pack_ticks || p->single_v_blocks || p->v_blocks ||
        torq_gqa_cache_bytes() != before + 2 * capacity * kb) {
        printf("TORQ V prefill fill=%lu write=%lu calls=%lu\n",
               p->v_fill_rows, p->v_write_rows, p->v_cache_calls);
        return 1;
    }
    *generated = 1;
    ++p;
    CHECK(kuMemcpyHtoD(v + 48 * kb, row, kb));
    if (compare_cache(&c, v, 49, 1, capacity) || p->v_fill_rows || p->v_write_rows != 1)
        return 1;

    /* A partial write crossing a token boundary touches both rows. */
    CHECK(kuMemcpyHtoD(v + 4 * kb - sizeof(float), row, 2 * sizeof(float)));
    CHECK(kuMemsetD8(v + 6 * kb, 0, kb));
    CHECK(kuMemsetD32(v + 8 * kb, 0, kd));
    CHECK(kuMemcpyDtoD(v + 10 * kb, second, kb));
    CHECK(kuMemAlloc(&w, kd * TOQR_Q6_K_BYTES));
    CHECK(kuMemsetD8(w, 0, kd * TOQR_Q6_K_BYTES));
    CUdeviceptr dest = v + 12 * kb;
    int n = kd, cols = TOQR_K_BLOCK;
    void *projection[] = {&w, &c.q, &dest, &n, &cols};
    CHECK(kuLaunchKernel(gemv, 1, 1, 1, 256, 1, 1, 0, NULL, projection, NULL));
    CHECK(kuMemFree(w));
    if (compare_cache(&c, v, 49, 1, capacity))
        return 1;

    /* The same captured write must refresh the mirror on every replay. */
    CUstream stream;
    CUgraph graph;
    CUgraphExec exec;
    dest = v + 14 * kb;
    void *args[] = {&c.q, &c.q, &dest, &n};
    CHECK(kuStreamCreate(&stream, 0));
    CHECK(kuStreamBeginCapture(stream, KU_STREAM_CAPTURE_MODE_GLOBAL));
    CHECK(kuLaunchKernel(add, kd / 256, 1, 1, 256, 1, 1, 0, stream, args, NULL));
    CHECK(kuStreamEndCapture(stream, &graph));
    CHECK(kuGraphInstantiate(&exec, graph, 0));
    for (int i = 0; i < 2; ++i) {
        fill(row, qd, &state);
        CHECK(kuMemcpyHtoD(c.q, row, qb));
        CHECK(kuGraphLaunch(exec, NULL));
        if (compare_cache(&c, v, 49, 1, capacity))
            return 1;
    }
    CHECK(kuGraphExecDestroy(exec));
    CHECK(kuGraphDestroy(graph));
    CHECK(kuStreamDestroy(stream));

    /* Skip position 49. Fill the gap and the following row at first
     * use, then rewind and switch layers without rebuilding history. */
    CHECK(kuMemcpyHtoD(v + 50 * kb, row, kb));
    if (compare_cache(&c, v, 51, 1, capacity) || compare_cache(&c, v, 24, 1, capacity) ||
        compare_cache(&c, second, 49, 1, capacity))
        return 1;
    if (p->v_fill_rows != 2 || p->v_write_rows != 9 || p->v_cache_calls != 7 ||
        p->v_pack_ticks || p->single_v_blocks || p->v_blocks) {
        printf("TORQ V decode fill=%lu write=%lu calls=%lu\n",
               p->v_fill_rows, p->v_write_rows, p->v_cache_calls);
        return 1;
    }
    /* The visible prefix fits but the requested capacity would exceed
     * the allocation. Fall back to packing only the visible positions. */
    if (compare_cache(&c, second, 49, 1, capacity + 1) ||
        p->v_cache_calls != 7 || p->single_v_blocks != 2 * kv)
        return 1;

    /* Free the older span first. Writes to the surviving allocation
     * must still reach its mirror after the list unlink. */
    torq_profile_set(NULL, NULL);
    CUdeviceptr other;
    CHECK(kuMemAlloc(&other, capacity * kb));
    CHECK(kuMemcpyDtoD(other, second, capacity * kb));
    if (compare_cache(&c, other, 49, 1, capacity) ||
        torq_gqa_cache_bytes() != before + 3 * capacity * kb)
        return 1;
    CHECK(kuMemsetD8(second + 9 * kb, 0, kb));
    if (compare_cache(&c, second, 49, 1, capacity))
        return 1;
    CHECK(kuMemFree(v));
    CHECK(kuMemcpyHtoD(other + 11 * kb, row, kb));
    if (compare_cache(&c, other, 49, 1, capacity) ||
        torq_gqa_cache_bytes() != before + capacity * kb)
        return 1;
    CHECK(kuMemFree(other));
    CHECK(kuMemFree(c.k));
    CHECK(kuMemFree(c.ref));
    CHECK(kuMemFree(c.out));
    CHECK(kuMemFree(c.q));
    CHECK(kuModuleUnload(module));
    if (torq_gqa_cache_bytes() != before)
        return 1;
    puts("TORQ_V_CACHE_OK layers=2 decode_calls=7 write_rows=9 fill_rows=2");
    return 0;
}

static int check_decode_v(void)
{
    /* Bind independent switches at load time, even with prefill packing off. */
    CUmodule old, packed;
    CUfunction reference, candidate;
    torq_gqa_layout(0, 0);
    torq_gqa_decode_v(0);
    CHECK(kuModuleLoad(&old, TOQR_LLAMA_PATH));
    CHECK(kuModuleGetFunction(&reference, old, "attention_decode_gqa"));
    torq_gqa_decode_v(1);
    CHECK(kuModuleLoad(&packed, TOQR_LLAMA_PATH));
    CHECK(kuModuleGetFunction(&candidate, packed, "attention_decode_gqa"));

    static const struct {
        int heads, kv, hd, plen, overwrite, expect_pack;
    } cases[] = {
        {4, 4, 64, 1, 0, 0},
        {4, 2, 128, 15, 0, 0},
        {6, 2, 37, 16, 0, 1},
        {8, 2, 37, TORQ_GQA_BLOCK - 1, 0, 1},
        {4, 2, 128, TORQ_GQA_BLOCK, 0, 1},
        {4, 2, 128, TORQ_GQA_BLOCK + 1, 0, 1},
        {16, 8, 128, 257, 1, 1}, /* Qwen3, same pointers with replaced K then V */
        {2, 1, 128, TORQ_GQA_LIMIT, 0, 1},
        {2, 1, 128, TORQ_GQA_LIMIT + 1, 0, 0},
        {2, 1, TORQ_GQA_HD + 1, 49, 0, 0},
    };
    const size_t count = sizeof(cases) / sizeof(*cases);
    float max_error = 0;
    for (size_t i = 0; i < count; ++i) {
        struct torq_phase phases[2] = {0};
        int generated = 1;
        torq_profile_set(phases, &generated);
        int failed = check_case(reference, candidate, cases[i].heads, cases[i].kv,
                                cases[i].hd, cases[i].plen - 1, 1, cases[i].overwrite, &max_error);
        torq_profile_set(NULL, NULL);
        if (failed)
            return 1;
        unsigned long calls = cases[i].expect_pack * (cases[i].overwrite ? 3UL : 1UL);
        unsigned long blocks = calls * cases[i].kv * (1 + (cases[i].plen - 1) / TORQ_GQA_BLOCK);
        if (phases[1].single_v_calls != calls || phases[1].single_v_blocks != blocks ||
            phases[1].k_blocks || phases[1].v_blocks || phases[1].attention_batches) {
            printf("TORQ decode V mismatch plen=%d calls=%lu blocks=%lu\n", cases[i].plen,
                   phases[1].single_v_calls, phases[1].single_v_blocks);
            return 1;
        }
    }
    CHECK(kuModuleUnload(packed));
    struct torq_phase phases[2] = {0};
    int generated = 0;
    torq_profile_set(phases, &generated);
    int failed = check_v_writes(reference, phases, &generated);
    torq_profile_set(NULL, NULL);
    CHECK(kuModuleUnload(old));
    if (failed)
        return 1;
    printf("TORQ_DECODE_V_OK cases=%d max_error=%g\n", (int)count, (double)max_error);
    return 0;
}

int torq_check_gqa(void)
{
    CUdevice dev;
    CUcontext ctx;
    CHECK(kuInit(0));
    CHECK(kuDeviceGet(&dev, 0));
    CHECK(kuCtxCreate(&ctx, 0, dev));
    int result = 0;
    float max_error = 0;
    torq_gqa_cache_v(0);
    torq_gqa_decode_v(0); /* Every prefill layout uses the original row reference. */
    for (int mode = 0; mode < 4; ++mode) {
        int kt = mode & 1, vp = mode >> 1;
        float error = 0;
        torq_gqa_layout(kt, vp);
        result = check_module(kt, vp, &error);
        printf("TORQ_GQA_LAYOUT k_transpose=%d v_pack=%d max_error=%g\n", kt, vp, (double)error);
        if (result)
            break;
        if (error > max_error)
            max_error = error;
    }
    if (!result)
        result = check_decode_v();
    torq_gqa_cache_v(1);
    torq_gqa_decode_v(1);
    torq_gqa_layout(1, 1);
    /* The context owns any allocations left by an early failure. */
    CHECK(kuCtxDestroy(ctx));
    if (!result)
        printf("TORQ_GQA_OK cases=7 rows=35 layouts=4 max_error=%g\n", (double)max_error);
    return result;
}
