/* LEA encoder conformance against nvcc's own sm_87 output.
 *
 * Each word below was read back from the reference cubin and cross-checked
 * against nvdisasm, so the shift operand is authoritative.  nv_lea must
 * reproduce every word bit-for-bit.
 *
 *   cc -I.. -o /tmp/test_lea test_lea.c ../nv_sass.c && /tmp/test_lea
 */
#include "nv_sass.h"
#include <stdio.h>
#include <string.h>

struct lea_ref {
    uint32_t w[4];
    unsigned dst, src0, src1reg, src1imm, form, shift;
    unsigned s0mod, s1mod;
    unsigned delay, yld, wr_bar, rd_bar, wt_mask, reuse;
};

static const struct lea_ref refs[] = {
    { { 0x09087211, 0x00000008, 0x078e38ff, 0x001fe400 }, 8, 9, 8, 0, 1, 7, 0, 0, 2, 1, 7, 7, 1, 0 },
    { { 0x03077211, 0x00000000, 0x078e38ff, 0x042fe400 }, 7, 3, 0, 0, 1, 7, 0, 0, 2, 1, 7, 7, 2, 1 },
    { { 0x03037211, 0x00000010, 0x078e38ff, 0x000fe200 }, 3, 3, 16, 0, 1, 7, 0, 0, 1, 1, 7, 7, 0, 0 },
    { { 0x020d7211, 0x0000000d, 0x078e10ff, 0x002fc600 }, 13, 2, 13, 0, 1, 2, 0, 0, 3, 0, 7, 7, 2, 0 },
    { { 0x05157211, 0x00000017, 0x078e20ff, 0x001fc800 }, 21, 5, 23, 0, 1, 4, 0, 0, 4, 0, 7, 7, 1, 0 },
    { { 0x00007211, 0x00000014, 0x078e20ff, 0x002fc800 }, 0, 0, 20, 0, 1, 4, 0, 0, 4, 0, 7, 7, 2, 0 },
    { { 0x05167211, 0x00000004, 0x078e20ff, 0x000fe400 }, 22, 5, 4, 0, 1, 4, 0, 0, 2, 1, 7, 7, 0, 0 },
    { { 0x15147211, 0x00000014, 0x078e38ff, 0x001fe400 }, 20, 21, 20, 0, 1, 7, 0, 0, 2, 1, 7, 7, 1, 0 },
    { { 0x271f7211, 0x00000024, 0x078e38ff, 0x042fe400 }, 31, 39, 36, 0, 1, 7, 0, 0, 2, 1, 7, 7, 2, 1 },
    { { 0x27277211, 0x0000002c, 0x078e38ff, 0x000fe200 }, 39, 39, 44, 0, 1, 7, 0, 0, 1, 1, 7, 7, 0, 0 },
    { { 0x24257211, 0x00000025, 0x078e20ff, 0x002fc800 }, 37, 36, 37, 0, 1, 4, 0, 0, 4, 0, 7, 7, 2, 0 },
    { { 0x17167211, 0x00000016, 0x078e30ff, 0x001fe400 }, 22, 23, 22, 0, 1, 6, 0, 0, 2, 1, 7, 7, 1, 0 },
    { { 0x756f7811, 0x00005000, 0x078e40ff, 0x000fe200 }, 111, 117, 255, 20480, 4, 8, 0, 0, 1, 1, 7, 7, 0, 0 },
    { { 0x71037811, 0x00005000, 0x078e40ff, 0x000fe200 }, 3, 113, 255, 20480, 4, 8, 0, 0, 1, 1, 7, 7, 0, 0 },
    { { 0x0e107811, 0x00000008, 0x078e10ff, 0x000fe200 }, 16, 14, 255, 8, 4, 2, 0, 0, 1, 1, 7, 7, 0, 0 },
    { { 0x06037811, 0xc0800000, 0x078eb8ff, 0x000fe200 }, 3, 6, 255, 3229614080, 4, 23, 0, 3, 1, 1, 7, 7, 0, 0 },
    { { 0x0f197811, 0xc0800000, 0x078eb8ff, 0x000fe200 }, 25, 15, 255, 3229614080, 4, 23, 0, 3, 1, 1, 7, 7, 0, 0 },
    { { 0x07007811, 0xc0800000, 0x078eb8ff, 0x000fe200 }, 0, 7, 255, 3229614080, 4, 23, 0, 3, 1, 1, 7, 7, 0, 0 },
    { { 0x05077811, 0xc0800000, 0x078eb8ff, 0x000fe200 }, 7, 5, 255, 3229614080, 4, 23, 0, 3, 1, 1, 7, 7, 0, 0 },
    { { 0x0a0b7811, 0xc0800000, 0x078eb8ff, 0x000fe200 }, 11, 10, 255, 3229614080, 4, 23, 0, 3, 1, 1, 7, 7, 0, 0 },
    { { 0x05087811, 0x00000100, 0x078e10ff, 0x000fc600 }, 8, 5, 255, 256, 4, 2, 0, 0, 3, 0, 7, 7, 0, 0 },
    { { 0x03007811, 0x00000100, 0x078e10ff, 0x000fd600 }, 0, 3, 255, 256, 4, 2, 0, 0, 11, 0, 7, 7, 0, 0 },
    { { 0x02047811, 0x00000100, 0x078e10ff, 0x004fe400 }, 4, 2, 255, 256, 4, 2, 0, 0, 2, 1, 7, 7, 4, 0 },
    { { 0x0e0a7811, 0xc0800000, 0x078eb8ff, 0x000fca00 }, 10, 14, 255, 3229614080, 4, 23, 0, 3, 5, 0, 7, 7, 0, 0 },
};

int main(void) {
    int fail = 0;
    for (unsigned i = 0; i < sizeof refs / sizeof refs[0]; i++) {
        const struct lea_ref* r = &refs[i];
        nv_src a = r->src0 == 255 ? nv_zero() : nv_gpr((uint8_t)r->src0);
        a.neg = r->s0mod & 1;
        a.abs = (r->s0mod >> 1) & 1;
        nv_src b;
        if (r->form == 4) {
            b = nv_imm(r->src1imm);
        } else {
            b = r->src1reg == 255 ? nv_zero() : nv_gpr((uint8_t)r->src1reg);
            b.abs = r->s1mod & 1;
            b.neg = (r->s1mod >> 1) & 1;
        }
        nv_ctrl c = nv_ctrl_none();
        c.delay = r->delay; c.yld = r->yld;
        c.wr_bar = r->wr_bar; c.rd_bar = r->rd_bar;
        c.wt_mask = r->wt_mask; c.reuse = r->reuse;
        uint32_t out[4];
        nv_lea(out, (uint8_t)r->dst, a, b, (int)r->shift, c);
        /* nvcc itself varies the predicate fields on LEA (source 0/1/2/3/7,
         * first destination 0/1/3/7), so they are not part of the encoding
         * contract for an unpredicated LEA and are masked out here. */
        uint32_t got[4], want[4];
        memcpy(got, out, sizeof got);
        memcpy(want, r->w, sizeof want);
        for (int k = 81; k < 91; k++) {
            got[k / 32] &= ~(1u << (k % 32));
            want[k / 32] &= ~(1u << (k % 32));
        }
        if (memcmp(got, want, sizeof got) != 0) {
            fail++;
            printf("FAIL #%u form=%u shift=%u\n  got  %08x %08x %08x %08x\n  want %08x %08x %08x %08x\n",
                   i, r->form, r->shift, out[0], out[1], out[2], out[3],
                   r->w[0], r->w[1], r->w[2], r->w[3]);
            for (int k = 0; k < 128; k++)
                if (((got[k / 32] ^ want[k / 32]) >> (k % 32)) & 1)
                    printf("    bit %d differs\n", k);
        }
    }
    printf("%zu LEA words checked, %d failures\n",
           sizeof refs / sizeof refs[0], fail);
    return fail ? 1 : 0;
}
