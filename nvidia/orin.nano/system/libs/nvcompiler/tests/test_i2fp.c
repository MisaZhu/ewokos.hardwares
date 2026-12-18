/* I2FP encoder conformance against nvcc's own sm_87 output.
 *
 * The words below are register-source I2FP instructions captured from the
 * reference cubin (.tmp-sass/nvcc_v3.cubin, 1501 such words in 58 kernels).
 * nv_i2fp must reproduce each bit-for-bit, including the control word: nvcc
 * emits I2FP with no scoreboard (wr = rd = 7) and only a delay, unlike the
 * MIO I2F this replaces.
 *
 *   cc -I.. -o /tmp/test_i2fp test_i2fp.c ../nv_sass.c && /tmp/test_i2fp
 */
#include "nv_sass.h"
#include <stdio.h>
#include <string.h>

struct ref {
    const char* addr;
    uint32_t w[4];
    uint8_t dst, rb, is_signed, delay, yld, wt, reuse;
};

static const struct ref refs[] = {
    { "gdn_step+0x1ad0",   { 0x00207245, 0x00000019, 0x00201400, 0x000fe200 }, 32, 25, 1, 1, 1, 0x00, 0 },
    { "idx_pool+0x36d0",   { 0x00057245, 0x00000005, 0x00201400, 0x000fc600 },  5,  5, 1, 3, 0, 0x00, 0 },
    { "idx_pool+0x3cc0",   { 0x00107245, 0x00000003, 0x00201400, 0x000fca00 }, 16,  3, 1, 5, 0, 0x00, 0 },
    { "idx_pool+0x3d40",   { 0x00037245, 0x00000000, 0x00201400, 0x001fe200 },  3,  0, 1, 1, 1, 0x01, 0 },
    { "idx_scores+0x2770", { 0x000d7245, 0x00000003, 0x00201400, 0x081fe400 }, 13,  3, 1, 2, 1, 0x01, 2 },
    { "iq1m_gemv+0x6e0",   { 0x00167245, 0x0000000d, 0x00201400, 0x000fe400 }, 22, 13, 1, 2, 1, 0x00, 0 },
    { "iq2s_gemv+0x600",   { 0x00247245, 0x0000001a, 0x00201000, 0x004fe200 }, 36, 26, 0, 1, 1, 0x04, 0 },
    { "iq2s_gemv+0x6e0",   { 0x000a7245, 0x0000000a, 0x00201000, 0x008fca00 }, 10, 10, 0, 5, 0, 0x08, 0 },
    { "iq2s_gemv+0x760",   { 0x00227245, 0x0000001f, 0x00201000, 0x020fe400 }, 34, 31, 0, 2, 1, 0x20, 0 },
    { "iq2s_gemv+0x840",   { 0x00227245, 0x0000000b, 0x00201000, 0x020fc600 }, 34, 11, 0, 3, 0, 0x20, 0 },
    { "iq2s_gemv+0xab0",   { 0x001e7245, 0x0000001e, 0x00201000, 0x000fc600 }, 30, 30, 0, 3, 0, 0x00, 0 },
};

int main(void) {
    int fail = 0;
    for (unsigned i = 0; i < sizeof refs / sizeof refs[0]; i++) {
        const struct ref* r = &refs[i];
        nv_ctrl c = nv_ctrl_none();
        c.delay = r->delay; c.yld = r->yld;
        c.wr_bar = 7; c.rd_bar = 7;
        c.wt_mask = r->wt; c.reuse = r->reuse;
        uint32_t out[4];
        nv_i2fp(out, r->dst, nv_gpr(r->rb), r->is_signed, c);
        if (memcmp(out, r->w, sizeof out) != 0) {
            fail++;
            printf("FAIL %s: got %08x %08x %08x %08x  want %08x %08x %08x %08x\n",
                   r->addr, out[0], out[1], out[2], out[3],
                   r->w[0], r->w[1], r->w[2], r->w[3]);
        }
    }
    printf("%zu I2FP words checked, %d failures\n",
           sizeof refs / sizeof refs[0], fail);
    return fail ? 1 : 0;
}
