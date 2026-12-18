/* Host debug tool: dump the lowered NIR for a GLSL compute shader read from a
 * file, so a kudacc-generated .glsl can be inspected before codegen. */
#include "pglcompiler.h"
#include "nv_backend.h"
#include <stdio.h>
#include <stdlib.h>
#include <string>

static void hook(nir_shader *nir, const struct nv_be_result *res, void *user) {
    (void)res;
    (void)user;
    nir_print_shader(nir, stdout);
}

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: %s <shader.glsl>\n", argv[0]); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) { perror(argv[1]); return 2; }
    std::string src;
    char buf[65536];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) src.append(buf, n);
    fclose(f);
    struct pglc_program res;
    nv_be_set_test_hook(hook, NULL);
    bool ok = pglc_compile_compute_raw(src.c_str(), &res);
    if (!ok) fprintf(stderr, "compile FAIL: %s\n", res.log);
    pglc_program_free(&res);
    return ok ? 0 : 1;
}