// SPDX-License-Identifier: Apache-2.0
#include <llm.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "toqr.h"

int toqr_check_quant_gemv(void);

struct dispatch_counts {
    unsigned long add, q4k, q6k;
};

static struct dispatch_counts dispatch_counts(void)
{
    return (struct dispatch_counts){
        toqr_shl_launches(),
        toqr_quant_launches(TOQR_Q4_K),
        toqr_quant_launches(TOQR_Q6_K)
    };
}

static struct dispatch_counts dispatch_delta(struct dispatch_counts start)
{
    struct dispatch_counts end = dispatch_counts();
    return (struct dispatch_counts){end.add - start.add, end.q4k - start.q4k, end.q6k - start.q6k};
}

/* The upstream synthetic Llama has a fixed 256-token vocabulary and two layers. */
static int check_fixture(void)
{
    const int tokens[] = {1, 5, 9};
    static float first[3][256], logits[256];
    static double reference[256];
    const char *files[] = {"/etc/toqr/llama-scalar.toqr", "/etc/toqr/llama-rvv.toqr"};
    for (int arm = 0; arm < 2; ++arm) {
        printf("TOQR loading fixture arm=%d\n", arm);
        llm_engine *engine = llm_load("/etc/toqr/tiny-llama.gguf", files[arm], 8);
        if (!engine)
            return 1;
        puts("TOQR fixture loaded");
        int ok = llm_config(engine)->n_vocab == 256;
        struct dispatch_counts before = dispatch_counts();
        for (int p = 0; ok && p < 3; ++p) {
            ok = llm_step(engine, tokens[p], p, logits) == 0 &&
                 llm_ref_forward(engine, tokens, p + 1, reference) == 0;
            for (int i = 0; ok && i < 256; ++i) {
                double diff = logits[i] - reference[i];
                ok = diff >= -0.002 && diff <= 0.002;
                if (!arm)
                    first[p][i] = logits[i];
                else {
                    double arm_diff = (double)first[p][i] - logits[i];
                    ok = ok && arm_diff >= -0.002 && arm_diff <= 0.002;
                }
            }
        }
        struct dispatch_counts calls = dispatch_delta(before);
        llm_free(engine);
        if (!ok || !!calls.add != arm || !!calls.q4k != arm || !!calls.q6k != arm) {
            printf("TOQR fixture mismatch arm=%d shl=%lu q4k=%lu q6k=%lu\n",
                   arm, calls.add, calls.q4k, calls.q6k);
            return 1;
        }
        printf("TOQR fixture arm=%d shl=%lu q4k=%lu q6k=%lu\n",
               arm, calls.add, calls.q4k, calls.q6k);
    }
    puts("TOQR_LLAMA_FIXTURE_OK positions=3 vocab=256");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--check"))
        return toqr_check_quant_gemv() || check_fixture();
    if ((argc != 3 && argc != 4) || (strcmp(argv[2], "scalar") && strcmp(argv[2], "rvv"))) {
        puts("usage: toqr-bench model.gguf scalar|rvv [2-96 tokens]");
        return 1;
    }
    enum { max_tokens = 96 };
    int tokens = max_tokens;
    if (argc == 4) {
        char *end;
        long count = strtol(argv[3], &end, 10);
        if (*end != '\0' || count < 2 || count > max_tokens) {
            puts("TOQR: token count must be between 2 and 96");
            return 1;
        }
        tokens = (int)count;
    }
    int vector = !strcmp(argv[2], "rvv");
    const char *image = vector ? "/etc/toqr/llama-rvv.toqr" :
                                 "/etc/toqr/llama-scalar.toqr";
    llm_engine *engine = llm_load(argv[1], image, 512);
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
    if (rc || nids != tokens || stats.gen_tokens != tokens || !stats.decode_steps ||
        stats.prefill_ms <= 0 || stats.decode_ms <= 0 || !!calls.add != vector ||
        (!vector && (calls.q4k || calls.q6k))) {
        printf("TOQR bench incomplete rc=%d tokens=%d shl=%lu q4k=%lu q6k=%lu\n",
               rc, nids, calls.add, calls.q4k, calls.q6k);
        llm_free(engine);
        return 1;
    }
    printf("TOQR_IDS");
    for (int i = 0; i < nids; ++i)
        printf(" %d", ids[i]);
    printf("\nTOQR_BENCH arm=%s prompt=%d gen=%d decode_steps=%d "
           "prefill_ms=%.3f decode_ms=%.3f prefill_tps=%.3f decode_tps=%.3f "
           "shl_launches=%lu q4k_rvv_launches=%lu q6k_rvv_launches=%lu\n",
           argv[2], stats.prompt_tokens, stats.gen_tokens, stats.decode_steps,
           stats.prefill_ms, stats.decode_ms, 1000.0 * stats.prompt_tokens / stats.prefill_ms,
           1000.0 * stats.decode_steps / stats.decode_ms,
           calls.add, calls.q4k, calls.q6k);
    llm_free(engine);
    return 0;
}
