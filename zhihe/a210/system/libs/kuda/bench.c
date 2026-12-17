// SPDX-License-Identifier: Apache-2.0
#include <llm.h>
#include <float.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "toqr.h"

int toqr_check_quant_gemv(void);

struct dispatch_counts {
    unsigned long count[TOQR_OP_COUNT];
};

static struct dispatch_counts dispatch_counts(void)
{
    struct dispatch_counts current;
    for (int op = 0; op < TOQR_OP_COUNT; ++op)
        current.count[op] = toqr_launches(op);
    return current;
}

static struct dispatch_counts dispatch_delta(struct dispatch_counts start)
{
    struct dispatch_counts end = dispatch_counts();
    for (int op = 0; op < TOQR_OP_COUNT; ++op)
        end.count[op] -= start.count[op];
    return end;
}

static unsigned long total_calls(struct dispatch_counts calls)
{
    unsigned long total = 0;
    for (int op = 0; op < TOQR_OP_COUNT; ++op)
        total += calls.count[op];
    return total;
}

static llm_engine *bench_load(const char *path, int context, int prepack, double *load_ms)
{
    /* Reset counters here so standalone GEMV checks do not affect the model. */
    torq_set_prepack(prepack);
    struct timespec start, end;
    int timed = clock_gettime(CLOCK_MONOTONIC, &start) == 0;
    llm_engine *engine = llm_load(path, TOQR_LLAMA_PATH, context);
    *load_ms = 0;
    if (timed && !clock_gettime(CLOCK_MONOTONIC, &end))
        *load_ms = (end.tv_sec - start.tv_sec) * 1e3 + (end.tv_nsec - start.tv_nsec) * 1e-6;
    return engine;
}

static struct torq_pack_stats report_pack(int prepack, double load_ms)
{
    struct torq_pack_stats s = torq_pack_stats();
    printf("TORQ_PACK enabled=%d load_ms=%.3f prepack_us=%lu matrices=%lu "
           "prepacked_tiles=%lu reused_tiles=%lu online_tiles=%lu scratch_bytes=%lu\n",
           prepack, load_ms, s.prepack_us, s.matrices, s.prepacked_tiles,
           s.reused_tiles, s.online_tiles, s.scratch_bytes);
    return s;
}

/* Deterministic libllm fixture. Golden logits use GGUF dequantization
 * and FP64 dot products with independently reconstructed activations.
 * Each 256-value activation block uses round-to-nearest-even INT8 and
 * a scale of max(abs(x)) / 127. */
static int check_fixture(int prepack)
{
    const int tokens[] = {1, 5, 9};
    const int positions = sizeof(tokens) / sizeof(*tokens);
    static const int indices[] = {0, 1, 5, 9, 31, 63, 127, 177, 191, 255};
    static const float reference[3][10] = {
        {-30.29682591f, -17.01106652f, 0.42506217f, 0.05458105f, -11.42067618f,
         -3.03743741f, -9.52738570f, 46.14059865f, 0.87887520f, 0.70933273f},
        {-29.20027569f, -16.53340779f, 0.31366542f, 0.05540293f, -11.07776795f,
         -2.95514102f, -9.20822931f, 44.29437205f, 0.87387667f, 0.69185888f},
        {-28.74943591f, -16.33407371f, 0.29507874f, 0.05501519f, -10.91681616f,
         -2.91223421f, -9.03878644f, 43.58525864f, 0.85831611f, 0.68108409f},
    };
    static float logits[256];
    double load_ms;
    llm_engine *engine = bench_load("/etc/toqr/tiny-llama.gguf", 8, prepack, &load_ms);
    if (!engine)
        return 1;
    int ok = llm_config(engine)->n_vocab == 256;
    double max_error = 0.0;
    struct dispatch_counts before = dispatch_counts();
    for (int p = 0; ok && p < positions; ++p) {
        ok = llm_step(engine, tokens[p], p, logits) == 0;
        int best = 0;
        for (int i = 0; ok && i < 256; ++i) {
            ok = logits[i] >= -FLT_MAX && logits[i] <= FLT_MAX;
            if (logits[i] > logits[best])
                best = i;
        }
        if (ok && best != 177) {
            printf("TORQ fixture argmax mismatch position=%d token=%d\n", p, best);
            ok = 0;
        }
        for (size_t i = 0; ok && i < sizeof(indices) / sizeof(*indices); ++i) {
            double diff = (double)logits[indices[i]] - reference[p][i];
            double error = diff < 0 ? -diff : diff;
            if (error > max_error)
                max_error = error;
            ok = error <= 0.002;
            if (!ok)
                printf("TORQ logits mismatch position=%d token=%d diff=%g\n",
                       p, indices[i], diff);
        }
    }
    struct dispatch_counts calls = dispatch_delta(before);
    struct torq_pack_stats s = report_pack(prepack, load_ms);
    llm_free(engine);
    /* Each position uses every matrix in this fixture once. */
    int packing_ok = prepack
        ? s.matrices && s.prepacked_tiles && !s.online_tiles &&
          s.reused_tiles == positions * s.prepacked_tiles
        : !s.matrices && !s.prepacked_tiles && !s.reused_tiles && s.online_tiles;
    if (!packing_ok) {
        puts("TORQ fixture weight packing mismatch");
        ok = 0;
    }
    const enum toqr_op required[] = {TOQR_ADD, TOQR_MUL, TOQR_SILU, TOQR_RMS,
                                    TOQR_GQA, TOQR_ROPE, TOQR_Q4_GEMV, TOQR_Q6_GEMV};
    for (size_t i = 0; i < sizeof(required) / sizeof(*required); ++i)
        ok = ok && calls.count[required[i]] > 0;
    ok = ok && (calls.count[TOQR_Q4_ROW] || calls.count[TOQR_Q6_ROW]);
    printf("TORQ fixture tile_launches=%lu q4k=%lu q6k=%lu max_error=%g\n",
           total_calls(calls), calls.count[TOQR_Q4_GEMV], calls.count[TOQR_Q6_GEMV], max_error);
    if (!ok)
        return 1;
    printf("TORQ_LLAMA_FIXTURE_OK positions=%d vocab=256\n", positions);
    return 0;
}

int main(int argc, char **argv)
{
    int prepack = 1;
    if (argc > 1 && !strcmp(argv[argc - 1], "--no-prepack")) {
        prepack = 0;
        --argc;
    }
    if (argc == 2 && !strcmp(argv[1], "--check"))
        return toqr_check_quant_gemv() || check_fixture(prepack);
    if ((argc != 3 && argc != 4) || (strcmp(argv[2], "torq-tile") && strcmp(argv[2], "rvv"))) {
        puts("usage: a210-rvv-bench model.gguf torq-tile [2-96 tokens] [--no-prepack]");
        puts("       a210-rvv-bench --check [--no-prepack]");
        return 1;
    }
    enum { max_tokens = 96 };
    int tokens = max_tokens;
    if (argc == 4) {
        char *end;
        long count = strtol(argv[3], &end, 10);
        if (*end != '\0' || count < 2 || count > max_tokens) {
            puts("TORQ: token count must be between 2 and 96");
            return 1;
        }
        tokens = (int)count;
    }
    double load_ms;
    llm_engine *engine = bench_load(argv[1], 512, prepack, &load_ms);
    if (!engine)
        return 1;
    setenv("LLM_PB", "8", 1);
    llm_set_ignore_eos(1);
    /* Match llm --gen's one user turn and greedy sampling. */
    const tok_msg turn = {"user", "Explain in one paragraph why the sky appears blue during the day."};
    int ids[max_tokens], nids = 0;
    llm_params params = {.max_tokens = tokens, .temperature = 0, .out_ids = ids,
                         .n_out_ids = &nids, .out_ids_cap = max_tokens};
    llm_stats stats = {0};
    struct dispatch_counts start = dispatch_counts();
    int rc = llm_chat(engine, &turn, 1, &params, NULL, NULL, &stats);
    struct dispatch_counts calls = dispatch_delta(start);
    report_pack(prepack, load_ms);
    if (rc || nids != tokens || stats.gen_tokens != tokens || !stats.decode_steps ||
        stats.prefill_ms <= 0 || stats.decode_ms <= 0 || !calls.count[TOQR_ADD]) {
        printf("TORQ bench incomplete rc=%d tokens=%d tile_launches=%lu q4k=%lu q6k=%lu\n",
               rc, nids, total_calls(calls), calls.count[TOQR_Q4_GEMV], calls.count[TOQR_Q6_GEMV]);
        llm_free(engine);
        return 1;
    }
    printf("TORQ_IDS");
    for (int i = 0; i < nids; ++i)
        printf(" %d", ids[i]);
    printf("\nTORQ_BENCH arm=torq-tile prompt=%d gen=%d decode_steps=%d "
           "prefill_ms=%.3f decode_ms=%.3f prefill_tps=%.3f decode_tps=%.3f "
           "tile_launches=%lu q4k_rvv_launches=%lu q6k_rvv_launches=%lu\n",
           stats.prompt_tokens, stats.gen_tokens, stats.decode_steps,
           stats.prefill_ms, stats.decode_ms, 1000.0 * stats.prompt_tokens / stats.prefill_ms,
           1000.0 * stats.decode_steps / stats.decode_ms,
           total_calls(calls), calls.count[TOQR_Q4_GEMV], calls.count[TOQR_Q6_GEMV]);
    llm_free(engine);
    return 0;
}
