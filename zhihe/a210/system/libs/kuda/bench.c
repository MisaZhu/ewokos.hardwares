// SPDX-License-Identifier: Apache-2.0
#include <llm.h>
#include <float.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <ewoksys/kernel_tic.h>
#include "toqr.h"
#include "profile.h"
#include "tile_attention_rvv.h"

int toqr_check_quant_gemv(void);
int torq_check_gqa(void);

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

struct options {
    int prepack, gemm, cache, stream, q4_mode, extra_cache, profile, gqa_rows;
    int q6_mode, q6_extra_cache, transpose_k, pack_v, decode_v;
    int q4_fast, q6_fast, cache_v;
};

static llm_engine *bench_load(const char *path, int context, struct options opts, double *load_ms)
{
    /* Reset counters here so standalone GEMV checks do not affect the model. */
    torq_configure(opts.prepack, opts.cache, opts.stream);
    torq_gemv_enable(opts.q4_fast, opts.q6_fast);
    torq_q4_enable(opts.q4_mode);
    torq_q4_cache_extra(opts.extra_cache);
    torq_q6_enable(opts.q6_mode);
    torq_q6_cache_extra(opts.q6_extra_cache);
    torq_gqa_enable(opts.gqa_rows);
    torq_gqa_layout(opts.transpose_k, opts.pack_v);
    torq_gqa_decode_v(opts.decode_v);
    torq_gqa_cache_v(opts.cache_v);
    if (setenv("LLM_PB", "8", 1) || setenv("LLM_MX", opts.gemm ? "1" : "0", 1))
        return NULL;
    struct timespec start, end;
    int timed = clock_gettime(CLOCK_MONOTONIC, &start) == 0;
    llm_engine *engine = llm_load(path, TOQR_LLAMA_PATH, context);
    *load_ms = 0;
    if (timed && !clock_gettime(CLOCK_MONOTONIC, &end))
        *load_ms = (end.tv_sec - start.tv_sec) * 1e3 + (end.tv_nsec - start.tv_nsec) * 1e-6;
    return engine;
}

static struct torq_pack_stats report_pack(struct options opts, double load_ms,
                                          struct dispatch_counts calls)
{
    struct torq_pack_stats s = torq_pack_stats();
    struct torq_q4_stats q4 = torq_q4_stats();
    struct torq_q6_stats q6 = torq_q6_stats();
    printf("TORQ_GQA enabled=%d batched=%lu single=%lu\n",
           opts.gqa_rows, calls.count[TORQ_GQA_ROWS], calls.count[TOQR_GQA]);
    printf("TORQ_KV k_transpose=%d v_pack=%d decode_v=%d v_cache=%d v_cache_bytes=%lu\n",
           opts.transpose_k, opts.pack_v, opts.decode_v, opts.cache_v,
           (unsigned long)torq_gqa_cache_bytes());
    printf("TORQ_Q6 mode=%s panels=%lu panel_rows=%lu saved_passes=%lu "
           "extra_cache=%d extra_bytes=%lu\n",
           opts.q6_mode > 0 ? "shared" : opts.q6_mode < 0 ? "serial" : "stock",
           q6.panels, q6.rows, q6.saved_passes, opts.q6_extra_cache, s.q6_extra_bytes);
    static const char *const modes[] = {"serial", "four", "strided", "wide"};
    printf("TORQ_Q4 shared=%d panels=%lu panel_rows=%lu saved_passes=%lu "
           "mode=%s wide_panels=%lu wide_rows=%lu extra_cache=%d extra_bytes=%lu\n",
           opts.q4_mode != TORQ_Q4_SERIAL, q4.panels, q4.rows, q4.rows - q4.panels,
           modes[opts.q4_mode], q4.wide_panels, q4.wide_rows, opts.extra_cache, s.extra_bytes);
    printf("TORQ_PACK enabled=%d load_ms=%.3f prepack_us=%lu matrices=%lu "
           "prepacked_tiles=%lu reused_tiles=%lu online_tiles=%lu scratch_bytes=%lu\n",
           opts.prepack, load_ms, s.prepack_us, s.matrices, s.prepacked_tiles,
           s.reused_tiles, s.online_tiles, s.scratch_bytes);
    printf("TORQ_GEMM gemm=%d cache=%d q4k_gemm=%lu q6k_gemm=%lu batch_reuses=%lu "
           "scale_bytes=%lu scale_hits=%lu scale_expansions=%lu\n",
           opts.gemm, opts.cache, calls.count[TORQ_Q4_GEMM], calls.count[TORQ_Q6_GEMM],
           s.batch_reuses, s.scale_bytes, s.scale_hits, s.scale_expansions);
    printf("TORQ_GEMV stream=%d streamed_tiles=%lu q4_fast=%d q6_fast=%d\n",
           opts.stream, s.streamed_tiles, opts.q4_fast, opts.q6_fast);
    return s;
}

static void report_phase(const char *name, const struct torq_phase *p, uint32_t hz)
{
    const double ms = 1000.0 / hz;
    const struct torq_cost *a = &p->q4, *b = &p->q6;
    /* Charge the nested scale intervals once, separately from projections. */
    printf("TORQ_PHASE phase=%s q4k_ms=%.6f q6k_ms=%.6f attention_ms=%.6f "
           "scale_ms=%.6f q4_scale_ms=%.6f q6_scale_ms=%.6f\n",
           name, (a->ticks - a->scale_ticks) * ms, (b->ticks - b->scale_ticks) * ms,
           p->attention_ticks * ms, (a->scale_ticks + b->scale_ticks) * ms,
           a->scale_ticks * ms, b->scale_ticks * ms);
    printf("TORQ_Q4_PHASE phase=%s gemm_ms=%.6f gemv_ms=%.6f act_ms=%.6f "
           "scale_hits=%lu scale_expansions=%lu wide_panels=%lu wide_rows=%lu fast_tiles=%lu\n",
           name, a->gemm_ticks * ms, (a->ticks - a->scale_ticks - a->gemm_ticks) * ms,
           a->act_ticks * ms, a->scale_hits, a->scale_tiles, a->wide_panels, a->wide_rows,
           a->fast_tiles);
    printf("TORQ_Q6_PHASE phase=%s gemm_ms=%.6f gemv_ms=%.6f "
           "scale_hits=%lu scale_expansions=%lu fast_tiles=%lu\n",
           name, b->gemm_ticks * ms, (b->ticks - b->scale_ticks - b->gemm_ticks) * ms,
           b->scale_hits, b->scale_tiles, b->fast_tiles);
    printf("TORQ_ATTN phase=%s qk_ms=%.6f softmax_ms=%.6f pv_ms=%.6f "
           "k_pack_ms=%.6f v_pack_ms=%.6f k_blocks=%lu v_blocks=%lu "
           "single_v_calls=%lu single_v_blocks=%lu v_cache_calls=%lu "
           "v_write_rows=%lu v_fill_rows=%lu v_write_ms=%.6f v_fill_ms=%.6f\n",
           name, p->qk_ticks * ms, p->softmax_ticks * ms, p->pv_ticks * ms,
           p->k_pack_ticks * ms, p->v_pack_ticks * ms, p->k_blocks, p->v_blocks,
           p->single_v_calls, p->single_v_blocks, p->v_cache_calls,
           p->v_write_rows, p->v_fill_rows, p->v_write_ticks * ms, p->v_fill_ticks * ms);
    printf("TORQ_CALLS phase=%s q4_gemm=%lu q4_gemv=%lu q6_gemm=%lu q6_gemv=%lu "
           "attention=%lu attention_rows=%lu attention_batches=%lu "
           "q4_scale_tiles=%lu q6_scale_tiles=%lu\n",
           name, a->gemm, a->gemv, b->gemm, b->gemv, p->attention_calls,
           p->attention_rows, p->attention_batches, a->scale_tiles, b->scale_tiles);
}

/* Deterministic libllm fixture. Golden logits use GGUF dequantization
 * and FP64 dot products with independently reconstructed activations.
 * Each 256-value activation block uses round-to-nearest-even INT8 and
 * a scale of max(abs(x)) / 127. */
static int check_fixture(struct options opts)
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
    static float single[3][256], triple[3][256];
    double load_ms;
    llm_engine *engine = bench_load("/etc/toqr/tiny-llama.gguf", 8, opts, &load_ms);
    if (!engine)
        return 1;
    int ok = llm_config(engine)->n_vocab == 256;
    double max_error = 0.0;
    struct dispatch_counts before = dispatch_counts();
    for (int p = 0; ok && p < positions; ++p) {
        float *logits = single[p];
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
    /* Run the identical positions in one libllm step, including the tied head. */
    if (ok && (llm_triple(engine, tokens[0], tokens[1], tokens[2], 0, triple[0]) ||
               memcmp(single, triple, sizeof(single)))) {
        puts("TORQ batched logits differ from single-token logits");
        ok = 0;
    }
    struct dispatch_counts calls = dispatch_delta(before);
    struct torq_pack_stats s = report_pack(opts, load_ms, calls);
    llm_free(engine);
    if (torq_pack_stats().scale_bytes || torq_gqa_cache_bytes())
        return 1;
    const unsigned long visits = s.reused_tiles + s.online_tiles;
    const unsigned long passes = positions + (opts.gemm ? 1 : positions);
    int packing_ok = opts.prepack
        ? s.matrices && s.prepacked_tiles && !s.online_tiles &&
          s.reused_tiles == passes * s.prepacked_tiles
        : !s.matrices && !s.prepacked_tiles && !s.reused_tiles && s.online_tiles;
    if (calls.count[TORQ_GQA_ROWS] != (opts.gqa_rows ? 2 : 0) ||
        calls.count[TOQR_GQA] != (opts.gqa_rows ? 6 : 12)) {
        puts("TORQ fixture GQA dispatch mismatch");
        ok = 0;
    }
    if (!packing_ok || s.scale_expansions + s.scale_hits != visits ||
        (opts.cache ? (!s.scale_bytes || s.scale_hits != visits) : (s.scale_bytes || s.scale_hits)) ||
        calls.count[TORQ_Q4_GEMM] != (opts.gemm ? 10 : 0) ||
        calls.count[TORQ_Q6_GEMM] != (opts.gemm ? 5 : 0) ||
        s.batch_reuses != (opts.gemm ? 2 * (visits / passes) : 0)) {
        puts("TORQ fixture packing or GEMM dispatch mismatch");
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
    struct options opts = {
        .prepack = 1, .gemm = 1, .cache = 1, .stream = 1, .q4_mode = TORQ_Q4_WIDE,
        .gqa_rows = 1, .q6_mode = 1, .q6_extra_cache = 1,
        .transpose_k = 1, .pack_v = 1, .decode_v = 1,
        .q4_fast = 1, .q6_fast = 1, .cache_v = 1
    };
    while (argc > 1) {
        const char *arg = argv[argc - 1];
        if (!strcmp(arg, "--no-prepack"))
            opts.prepack = opts.cache = opts.stream = 0;
        else if (!strcmp(arg, "--no-gemm"))
            opts.gemm = 0;
        else if (!strcmp(arg, "--no-scale-cache"))
            opts.cache = 0;
        else if (!strcmp(arg, "--no-gemv-stream"))
            opts.stream = 0;
        else if (!strcmp(arg, "--no-q4-gemv"))
            opts.q4_fast = 0;
        else if (!strcmp(arg, "--no-q6-gemv"))
            opts.q6_fast = 0;
        else if (!strcmp(arg, "--no-v-cache"))
            opts.cache_v = 0;
        else if (!strcmp(arg, "--q4-cache-extra"))
            opts.extra_cache = 1;
        else if (!strcmp(arg, "--no-q6-cache-extra"))
            opts.q6_extra_cache = 0;
        else if (!strcmp(arg, "--q4-serial") || !strcmp(arg, "--q4-four") ||
                 !strcmp(arg, "--q4-strided")) {
            int mode = !strcmp(arg, "--q4-serial") ? TORQ_Q4_SERIAL :
                       !strcmp(arg, "--q4-four") ? TORQ_Q4_FOUR : TORQ_Q4_STRIDED;
            if (opts.q4_mode != TORQ_Q4_WIDE && opts.q4_mode != mode) {
                puts("TORQ: select only one Q4 mode");
                return 1;
            }
            opts.q4_mode = mode;
        } else if (!strcmp(arg, "--q6-stock") || !strcmp(arg, "--q6-serial")) {
            int mode = !strcmp(arg, "--q6-stock") ? 0 : -1;
            if (opts.q6_mode != 1 && opts.q6_mode != mode) {
                puts("TORQ: select either --q6-stock or --q6-serial");
                return 1;
            }
            opts.q6_mode = mode;
        } else if (!strcmp(arg, "--gqa-serial"))
            opts.gqa_rows = opts.transpose_k = opts.pack_v = opts.decode_v = 0;
        else if (!strcmp(arg, "--no-k-transpose"))
            opts.transpose_k = 0;
        else if (!strcmp(arg, "--no-v-pack"))
            opts.pack_v = 0;
        else if (!strcmp(arg, "--no-decode-v"))
            opts.decode_v = 0;
        else if (!strcmp(arg, "--profile"))
            opts.profile = 1;
        else
            break;
        --argc;
    }
    if (!opts.decode_v && !opts.pack_v)
        opts.cache_v = 0;
    if (!opts.cache)
        opts.q6_extra_cache = 0;
    if (opts.extra_cache && !opts.cache) {
        puts("TORQ: --q4-cache-extra requires scale caching");
        return 1;
    }
    unsigned long hart;
    if (torq_current_hart(&hart))
        printf("TORQ_HART hart_id=%lu source=firmware-a0 single_hart=1\n", hart);
    else
        puts("TORQ_HART hart_id=unknown");
    /* Even resetting the tile counters may use vector stores. */
    if (!toqr_rvv_available()) {
        puts("TORQ: user RVV unavailable on this kernel");
        return 1;
    }
    if (argc == 2 && !strcmp(argv[1], "--check") && !opts.profile)
        return toqr_check_quant_gemv() || torq_check_gqa() || check_fixture(opts);
    if ((argc != 3 && argc != 4) || (strcmp(argv[2], "torq-tile") && strcmp(argv[2], "rvv"))) {
        puts("usage: a210-rvv-bench model.gguf torq-tile [2-96 tokens | 256+1] [options]");
        puts("       a210-rvv-bench --check [options]");
        puts("options: --no-gemm --no-scale-cache --no-gemv-stream --no-prepack");
        puts("         --no-q4-gemv --no-q6-gemv --no-v-cache");
        puts("         [--q4-serial | --q4-four | --q4-strided] --q4-cache-extra");
        puts("         [--q6-stock | --q6-serial] --no-q6-cache-extra");
        puts("         --gqa-serial --no-decode-v");
        puts("         --no-k-transpose --no-v-pack --profile (generation only)");
        return 1;
    }
    enum { max_tokens = 96, prompt_len = 256 };
    const int fixed = argc == 4 && !strcmp(argv[3], "256+1");
    /* The first sampled ID comes from prefill. Request two IDs so libllm
     * performs exactly one timed decode forward pass. */
    int tokens = fixed ? 2 : max_tokens;
    if (argc == 4 && !fixed) {
        char *end;
        long count = strtol(argv[3], &end, 10);
        if (*end != '\0' || count < 2 || count > max_tokens) {
            puts("TORQ: use 2 to 96 output tokens or 256+1");
            return 1;
        }
        tokens = (int)count;
    }
    double load_ms;
    llm_engine *engine = bench_load(argv[1], 512, opts, &load_ms);
    if (!engine)
        return 1;
    llm_set_ignore_eos(1);
    /* Match llm --gen's one user turn and greedy sampling. */
    const tok_msg turn = {"user", "Explain in one paragraph why the sky appears blue during the day."};
    int ids[max_tokens], nids = 0;
    llm_params params = {.max_tokens = tokens, .temperature = 0, .out_ids = ids,
                         .n_out_ids = &nids, .out_ids_cap = max_tokens};
    llm_stats stats = {0};
    struct torq_phase phases[2] = {0};
    uint32_t hz = opts.profile ? kernel_tic_fine_hz() : 0;
    if (opts.profile && !hz) {
        puts("TORQ: --profile requires the kernel fine counter");
        llm_free(engine);
        return 1;
    }
    struct dispatch_counts start = dispatch_counts();
    int prompt[prompt_len];
    if (fixed) {
        const llm_cfg *cfg = llm_config(engine);
        printf("TORQ_CASE workload=pp256-tg1 arch=%s layers=%d embd=%d vocab=%d\n",
               llm_arch(engine), cfg->n_layers, cfg->n_embd, cfg->n_vocab);
        if (cfg->n_vocab < prompt_len || llm_ctx(engine) < prompt_len + tokens) {
            puts("TORQ: 256+1 requires at least 256 vocabulary entries and 258 context slots");
            llm_free(engine);
            return 1;
        }
        for (int i = 0; i < prompt_len; ++i)
            prompt[i] = i;
    }
    if (opts.profile)
        torq_profile_set(phases, &nids);
    int rc = fixed ? llm_generate_ids(engine, prompt, prompt_len, &params, &stats)
                   : llm_chat(engine, &turn, 1, &params, NULL, NULL, &stats);
    torq_profile_set(NULL, NULL);
    struct dispatch_counts calls = dispatch_delta(start);
    if (opts.profile) {
        printf("TORQ_PROFILE counter_hz=%u\n", (unsigned)hz);
        report_phase("prefill", &phases[0], hz);
        report_phase("decode", &phases[1], hz);
    }
    report_pack(opts, load_ms, calls);
    if (rc || nids != tokens || stats.gen_tokens != tokens || !stats.decode_steps ||
        (fixed && (stats.prompt_tokens != prompt_len || stats.prompt_cached ||
                   stats.decode_steps != 1 || (opts.gqa_rows && !calls.count[TORQ_GQA_ROWS]) ||
                   (opts.gemm &&
                   !calls.count[TORQ_Q4_GEMM] && !calls.count[TORQ_Q6_GEMM]))) ||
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
