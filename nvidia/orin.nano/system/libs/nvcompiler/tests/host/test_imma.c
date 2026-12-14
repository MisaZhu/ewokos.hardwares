/* IMMA encoder conformance against nvcc's own sm_87 output.
 *
 * The eight words below are every IMMA in nvcc's q4k_gemv, captured from
 * projects/kuda/cubin/ops.cubin (the oracle kudacc is compared against) with
 * tests/dump_sass.py --raw.  Each is IMMA.16864.U4.S4, row_A=0, col_B=1,
 * Rc=RZ.  nv_imma must reproduce all eight bit-for-bit, including the control
 * word: nvcc emits IMMA with no scoreboard (wr=rd=7) and covers the result
 * with delay, because it is a coupled instruction.
 *
 *   clang -I<nvcompiler> -o /tmp/test_imma tests/host/test_imma.c nv_sass.c
 *   /tmp/test_imma
 */
#include "nv_sass.h"
#include <stdio.h>
#include <string.h>

struct ref {
    const char* addr;
    uint32_t w[4];
    uint8_t rd, ra, rb, rc;
    uint8_t delay, yld, wr, rd_bar, wt, reuse;
};

static const struct ref refs[] = {
    { "0x1fe0", { 0x08087237, 0x00000012, 0x007844ff, 0x080ff000 },   8,   8,  18, 255,  8, 1, 7, 7, 0x00, 2 },
    { "0x1ff0", { 0x0c0c7237, 0x00000012, 0x007844ff, 0x000fe200 },  12,  12,  18, 255,  1, 1, 7, 7, 0x00, 0 },
    { "0x2120", { 0x0c0c7237, 0x0000000a, 0x007844ff, 0x081ff000 },  12,  12,  10, 255,  8, 1, 7, 7, 0x01, 2 },
    { "0x2130", { 0x10107237, 0x0000000a, 0x007844ff, 0x000fe200 },  16,  16,  10, 255,  1, 1, 7, 7, 0x00, 0 },
    { "0x2290", { 0x0c0c7237, 0x00000008, 0x007844ff, 0x082ff000 },  12,  12,   8, 255,  8, 1, 7, 7, 0x02, 2 },
    { "0x22a0", { 0x10107237, 0x00000008, 0x007844ff, 0x000fee00 },  16,  16,   8, 255,  7, 1, 7, 7, 0x00, 0 },
    { "0x2370", { 0x0c0c7237, 0x00000006, 0x007844ff, 0x081ff000 },  12,  12,   6, 255,  8, 1, 7, 7, 0x01, 2 },
    { "0x2380", { 0x08087237, 0x00000006, 0x007844ff, 0x000fee00 },   8,   8,   6, 255,  7, 1, 7, 7, 0x00, 0 },
};

int main(void) {
    int fail = 0;
    for (unsigned i = 0; i < sizeof refs / sizeof refs[0]; i++) {
        const struct ref* r = &refs[i];
        nv_ctrl c = nv_ctrl_none();
        c.delay = r->delay; c.yld = r->yld;
        c.wr_bar = r->wr; c.rd_bar = r->rd_bar;
        c.wt_mask = r->wt; c.reuse = r->reuse;
        uint32_t out[4];
        nv_imma(out, r->rd, r->ra, r->rb, r->rc, NV_IMMA_16864,
                NV_IMMA_U4, NV_IMMA_S4, 0, 1, 0, c);
        if (memcmp(out, r->w, sizeof out) != 0) {
            fail++;
            printf("FAIL %s: got %08x %08x %08x %08x  want %08x %08x %08x %08x\n",
                   r->addr, out[0], out[1], out[2], out[3],
                   r->w[0], r->w[1], r->w[2], r->w[3]);
        }
    }
    printf("%zu IMMA words checked, %d failures\n",
           sizeof refs / sizeof refs[0], fail);
    return fail ? 1 : 0;
}
