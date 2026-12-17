#include <llm.h>
#include "fp16.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "llama-fixture.inc"
int main(int argc, char **argv)
{
    lcg = 777;
    if (argc == 3 && !strcmp(argv[1], "--qwen3")) {
        /* Exercise NeoX, per-head Q/K normalization and the full 256+1 path
         * without requiring a tokenizer or shipping real model weights. */
        T_CTX = 512;
        T_HD = 128;
        for (int i = 0; i < N_FAM; ++i)
            if (!strcmp(fams[i].arch, "qwen3"))
                return !syn_write(&fams[i], argv[2], 1);
        return 1;
    }
    return argc != 2 || !syn_write(&fams[0], argv[1], 1);
}
