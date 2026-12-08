// SPDX-License-Identifier: Apache-2.0
#include <llm.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "toqr.h"

/* The upstream synthetic Llama has a fixed 256-token vocabulary and two layers. */
static int check_fixture(void)
{
    const int tokens[] = {1, 5, 9};
    static float first[3][256], logits[256];
    static double reference[256];
    const char *files[] = {"/etc/toqr/llama-scalar.toqr", "/etc/toqr/llama-shl-rvv.toqr"};
    for (int arm = 0; arm < 2; ++arm) {
        printf("TOQR loading fixture arm=%d\n", arm);
        llm_engine *engine = llm_load("/etc/toqr/tiny-llama.gguf", files[arm], 8);
        if (!engine)
            return 1;
        puts("TOQR fixture loaded");
        int ok = llm_config(engine)->n_vocab == 256;
        unsigned long before = toqr_shl_launches();
        for (int p = 0; ok && p < 3; ++p) {
            ok = llm_step(engine, tokens[p], p, logits) == 0 &&
                 llm_ref_forward(engine, tokens, p + 1, reference) == 0;
            for (int i = 0; ok && i < 256; ++i) {
                double diff = logits[i] - reference[i];
                ok = diff >= -0.002 && diff <= 0.002;
                if (!arm)
                    first[p][i] = logits[i];
                else
                    ok = ok && first[p][i] == logits[i];
            }
        }
        unsigned long launches = toqr_shl_launches() - before;
        llm_free(engine);
        if (!ok || (!!launches != arm)) {
            printf("TOQR fixture mismatch arm=%d shl=%lu\n", arm, launches);
            return 1;
        }
        printf("TOQR fixture arm=%d shl=%lu\n", arm, launches);
    }
    puts("TOQR_LLAMA_FIXTURE_OK positions=3 vocab=256");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--check"))
        return check_fixture();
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
    const char *image = vector ? "/etc/toqr/llama-shl-rvv.toqr" :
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
    unsigned long start = toqr_shl_launches();
    int rc = llm_chat(engine, &turn, 1, &params, NULL, NULL, &stats);
    unsigned long shl = toqr_shl_launches() - start;
    if (rc || nids != tokens || stats.gen_tokens != tokens || !stats.decode_steps ||
        stats.prefill_ms <= 0 || stats.decode_ms <= 0 || (!!shl != vector)) {
        printf("TOQR bench incomplete rc=%d tokens=%d shl=%lu\n", rc, nids, shl);
        llm_free(engine);
        return 1;
    }
    printf("TOQR_IDS");
    for (int i = 0; i < nids; ++i)
        printf(" %d", ids[i]);
    printf("\nTOQR_BENCH arm=%s prompt=%d gen=%d decode_steps=%d "
           "prefill_ms=%.3f decode_ms=%.3f prefill_tps=%.3f decode_tps=%.3f shl_launches=%lu\n",
           argv[2], stats.prompt_tokens, stats.gen_tokens, stats.decode_steps,
           stats.prefill_ms, stats.decode_ms, 1000.0 * stats.prompt_tokens / stats.prefill_ms,
           1000.0 * stats.decode_steps / stats.decode_ms, shl);
    llm_free(engine);
    return 0;
}
