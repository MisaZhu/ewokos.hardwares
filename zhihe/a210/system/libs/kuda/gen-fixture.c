#include <llm.h>
#include "fp16.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "llama-fixture.inc"
int main(int argc, char **argv)
{
    lcg = 777;
    return argc != 2 || !syn_write(&fams[0], argv[1], 1);
}
