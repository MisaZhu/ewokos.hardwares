/*
 * test_asm.c - verify the label-resolving assembler's branch patching.
 * Builds a small loop and a forward branch, checks the encoded rel offsets
 * (dword units, target - ip - 4) match hand-computed values.  Host-only.
 * Build: cc -std=c99 -I.. test_asm.c ../nv_sass.c -o test_asm
 * SPDX-License-Identifier: MIT
 */
#include "nv_sass.h"
#include "host/nv_emu.h"
#include <stdio.h>
#include <string.h>

static int g_pass, g_fail;

/* sign-extend an n-bit field to int64 */
static int64_t sext(uint64_t v, unsigned n) {
    uint64_t sign = 1ull << (n - 1);
    return (int64_t)((v ^ sign) - sign);
}

static void expect(const char* name, int64_t got, int64_t want) {
    if (got == want) { g_pass++; printf("  PASS %s = %lld\n", name, (long long)got); }
    else { g_fail++; printf("  FAIL %s got=%lld want=%lld\n", name,
                            (long long)got, (long long)want); }
}

static void check_emu(const char* name, const nv_asm* a, unsigned threads,
                      const char* expected_error) {
    struct nv_emu_env env = {0};
    env.code = &a->w[0][0];
    env.ninstr = a->n;
    env.num_gprs = 4;
    env.block[0] = threads;
    env.block[1] = env.block[2] = 1;
    char err[256] = {0};
    struct nv_emu* e = nv_emu_create(&env, err, sizeof(err));
    if (!e) {
        g_fail++;
        printf("  FAIL %s: decode: %s\n", name, err);
        return;
    }
    const uint32_t cta[3] = {0};
    int rc = nv_emu_run_cta(e, cta, err, sizeof(err));
    int ok = expected_error ? rc == -1 && strstr(err, expected_error) != NULL
                            : rc == 0;
    if (!ok) printf("  %s: rc=%d %s\n", name, rc, err);
    expect(name, ok, 1);
    nv_emu_destroy(e);
}

static void test_reconvergence(void) {
    nv_asm a;
    nv_asm_init(&a);
    nv_ctrl c = nv_ctrl_none();
    uint32_t w[4];
    int arrive = nv_asm_label(&a), resume = nv_asm_label(&a);
    nv_bclear(w, 0, c); nv_asm_emit(&a, w);             /* 0 */
    nv_asm_bssy(&a, 0, resume, nv_pt(), c);             /* 1 */
    nv_asm_bra(&a, arrive, nv_pt(), c);                 /* 2 */
    nv_nop(w, c); nv_asm_emit(&a, w);                   /* 3 */
    nv_asm_bind(&a, arrive);
    nv_bsync(w, 0, nv_pt(), c); nv_asm_emit(&a, w);     /* 4 */
    /* Falling through instead of using BSSY's PC reads an unwritten GPR. */
    nv_mov(w, 0, nv_gpr(1), c); nv_asm_emit(&a, w);     /* 5 */
    nv_asm_bind(&a, resume);
    nv_exit(w, c); nv_asm_emit(&a, w);                 /* 6 */
    expect("reconvergence finish", nv_asm_finish(&a), 0);
    expect("BSSY resume rel", sext(nv_get_field(a.w[1], 34, 64), 30), 16);
    expect("BRA arrival rel", sext(nv_get_field(a.w[2], 34, 82), 48), 4);
    check_emu("resume skips fallthrough", &a, 32, NULL);
    check_emu("resume with partial warp", &a, 17, NULL);

    /* Reproduce the old backend's BSSY destination, at BSYNC itself. */
    nv_set_field(a.w[1], 34, 64, 8);
    check_emu("self-targeted BSYNC rejected", &a, 32,
              "BSYNC resumes at itself");

    nv_asm_init(&a);
    int outer = nv_asm_label(&a), outer_resume = nv_asm_label(&a);
    int inner = nv_asm_label(&a), inner_resume = nv_asm_label(&a);
    int final = nv_asm_label(&a), final_resume = nv_asm_label(&a);
    nv_bclear(w, 0, c); nv_asm_emit(&a, w);
    nv_asm_bssy(&a, 0, outer_resume, nv_pt(), c);
    nv_s2r(w, 0, NV_SR_TID_X, c); nv_asm_emit(&a, w);
    nv_isetp(w, 0, nv_gpr(0), nv_imm(16), NV_ICMP_GE, NV_SET_AND,
             nv_pt(), 0, 0, c); nv_asm_emit(&a, w);
    nv_exit(w, c); nv_set_guard(w, nv_p(0)); nv_asm_emit(&a, w);
    nv_isetp(w, 0, nv_gpr(0), nv_imm(8), NV_ICMP_LT, NV_SET_AND,
             nv_pt(), 0, 0, c); nv_asm_emit(&a, w);
    nv_asm_bra(&a, outer, nv_p(0), c);
    nv_bclear(w, 1, c); nv_asm_emit(&a, w);
    nv_asm_bssy(&a, 1, inner_resume, nv_pt(), c);
    nv_asm_bra(&a, inner, nv_pt(), c);
    nv_asm_bind(&a, inner);
    nv_bsync(w, 1, nv_pt(), c); nv_asm_emit(&a, w);
    nv_asm_bind(&a, inner_resume);
    nv_asm_bra(&a, outer, nv_pt(), c);
    nv_asm_bind(&a, outer);
    nv_bsync(w, 0, nv_pt(), c); nv_asm_emit(&a, w);
    nv_asm_bind(&a, outer_resume);
    /* Reusing B0 must replace its old resume PC as well as its lane mask. */
    nv_bclear(w, 0, c); nv_asm_emit(&a, w);
    nv_asm_bssy(&a, 0, final_resume, nv_pt(), c);
    nv_asm_bra(&a, final, nv_pt(), c);
    nv_asm_bind(&a, final);
    nv_bsync(w, 0, nv_pt(), c); nv_asm_emit(&a, w);
    nv_asm_bind(&a, final_resume);
    nv_exit(w, c); nv_asm_emit(&a, w);
    expect("nested reconvergence finish", nv_asm_finish(&a), 0);
    check_emu("nested scopes, early exits, B0 reuse", &a, 64, NULL);
    check_emu("nested scopes with partial warp", &a, 13, NULL);
    check_emu("nested scopes with one lane", &a, 1, NULL);
}

int main(void) {
    nv_asm a;
    nv_asm_init(&a);
    nv_ctrl c = nv_ctrl_none();
    c.delay = 4;
    uint32_t w[4];

    printf("nv_sass assembler branch patching:\n");

    /* loop:
     *   0: S2R R0, TID.X        (instr 0, ip=0 dwords)
     *   1: IADD3 R0,R0,R0,RZ    (instr 1)
     *   2: BRA back to instr 1  (instr 2, ip=8; target instr1 ip=4)
     *   3: EXIT                 (instr 3)
     */
    int loop = nv_asm_label(&a);
    nv_s2r(w, 0, NV_SR_TID_X, c); nv_asm_emit(&a, w);   /* instr 0 */
    nv_asm_bind(&a, loop);                              /* loop at instr 1 */
    nv_iadd3(w, 0, nv_gpr(0), nv_gpr(0), nv_zero(), c); nv_asm_emit(&a, w); /* 1 */
    nv_asm_bra(&a, loop, nv_pt(), c);                   /* instr 2 */
    nv_exit(w, c); nv_asm_emit(&a, w);                  /* instr 3 */
    expect("finish", nv_asm_finish(&a), 0);
    /* backward bra at instr2 (ip=8 dwords) -> loop instr1 (ip=4): 4-8-4 = -8 */
    expect("loop rel", sext(nv_get_field(a.w[2], 34, 82), 48), -8);

    /* forward branch:
     *   0: BRA to end (instr 0, ip=0; target instr3 ip=12): 12-0-4 = 8
     *   1: NOP
     *   2: NOP
     *   3: EXIT (end)
     */
    nv_asm b;
    nv_asm_init(&b);
    int end = nv_asm_label(&b);
    nv_asm_bra(&b, end, nv_pt(), c);                    /* instr 0 */
    nv_nop(w, c); nv_asm_emit(&b, w);                   /* 1 */
    nv_nop(w, c); nv_asm_emit(&b, w);                   /* 2 */
    nv_asm_bind(&b, end);
    nv_exit(w, c); nv_asm_emit(&b, w);                  /* 3 */
    expect("finish fwd", nv_asm_finish(&b), 0);
    expect("fwd rel", sext(nv_get_field(b.w[0], 34, 82), 48), 8);

    /* unbound label must fail */
    nv_asm d;
    nv_asm_init(&d);
    int missing = nv_asm_label(&d);
    nv_asm_bra(&d, missing, nv_pt(), c);
    expect("unbound fails", nv_asm_finish(&d), -1);

    test_reconvergence();
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}