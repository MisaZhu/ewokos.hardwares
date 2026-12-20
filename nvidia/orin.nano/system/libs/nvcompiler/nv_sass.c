/*
 * nv_sass.c - sm_87 SASS encoder.  See nv_sass.h for the layout contract.
 * Transcribed from Mesa NAK sm70_encode.rs (ShaderModel70, sm_70..sm_87).
 * SPDX-License-Identifier: MIT
 */
#include "nv_sass.h"
#include <stdlib.h>
#include <string.h>
#include <limits.h>

/* ---- bit field helpers -------------------------------------------------- */
void nv_set_field(uint32_t w[4], unsigned lo, unsigned hi, uint64_t val) {
    unsigned n = hi - lo;
    uint64_t mask = (n >= 64) ? ~0ull : ((1ull << n) - 1);
    val &= mask;
    while (n) {
        unsigned word = lo / 32;
        unsigned bit = lo % 32;
        unsigned take = 32 - bit;
        if (take > n) take = n;
        uint32_t m = (uint32_t)(((1ull << take) - 1) << bit);
        w[word] = (w[word] & ~m) | ((uint32_t)(val << bit) & m);
        val >>= take;
        lo += take;
        n -= take;
    }
}

uint64_t nv_get_field(const uint32_t w[4], unsigned lo, unsigned hi) {
    unsigned n = hi - lo;
    uint64_t val = 0;
    unsigned got = 0;
    while (n) {
        unsigned word = lo / 32;
        unsigned bit = lo % 32;
        unsigned take = 32 - bit;
        if (take > n) take = n;
        uint64_t chunk = (w[word] >> bit) & ((1ull << take) - 1);
        val |= chunk << got;
        got += take;
        lo += take;
        n -= take;
    }
    return val;
}

void nv_set_ctrl(uint32_t w[4], nv_ctrl c) {
    nv_set_field(w, 105, 109, c.delay);
    nv_set_field(w, 110, 113, c.wr_bar);
    nv_set_field(w, 113, 116, c.rd_bar);
    nv_set_field(w, 116, 122, c.wt_mask);
    nv_set_field(w, 109, 110, c.yld);
    nv_set_field(w, 122, 126, c.reuse);
}

void nv_set_guard(uint32_t w[4], nv_pred p) {
    nv_set_field(w, 12, 15, p.idx);
    nv_set_field(w, 15, 16, p.inv);
}

static void set_dst(uint32_t w[4], uint8_t dst) {
    nv_set_field(w, 16, 24, dst);
}

static void set_pred_dst(uint32_t w[4], unsigned lo, uint8_t p) {
    nv_set_field(w, lo, lo + 3, p);
}

/* predicate source: idx [lo:lo+3], invert [not_bit] */
static void set_pred_src(uint32_t w[4], unsigned lo, unsigned not_bit,
                         nv_pred p) {
    nv_set_field(w, lo, lo + 3, p.idx);
    nv_set_field(w, not_bit, not_bit + 1, p.inv);
}

static void set_src_cb(uint32_t w[4], unsigned lo, unsigned cx_bit,
                       uint8_t buf, uint32_t off) {
    nv_set_field(w, lo + 6, lo + 22, off);
    nv_set_field(w, lo + 22, lo + 27, buf);
    nv_set_field(w, cx_bit, cx_bit + 1, 0);
}

/* ---- ALU source encoding (encode_alu_base) ------------------------------ */
static void alu_src0(uint32_t w[4], nv_src s) {
    if (s.kind == NV_SRC_NONE) return;   /* field left 0 */
    if (s.kind == NV_SRC_ZERO) {
        nv_set_field(w, 24, 32, NV_RZ);
    } else if (s.kind == NV_SRC_GPR) {
        nv_set_field(w, 24, 32, s.reg);
    } else if (s.kind == NV_SRC_UGPR) {
        nv_set_field(w, 24, 30, s.reg);
    }
    nv_set_field(w, 72, 73, s.neg);
    nv_set_field(w, 73, 74, s.abs);
}

static void alu_src1_reg(uint32_t w[4], nv_src s) {
    uint8_t r = (s.kind == NV_SRC_ZERO) ? NV_RZ : s.reg;
    nv_set_field(w, 32, 40, r);
    nv_set_field(w, 62, 63, s.abs);
    nv_set_field(w, 63, 64, s.neg);
}

static void alu_src1_ureg(uint32_t w[4], nv_src s) {
    uint8_t r = (s.kind == NV_SRC_ZERO) ? NV_URZ : s.reg;
    nv_set_field(w, 32, 38, r);
    nv_set_field(w, 62, 63, s.abs);
    nv_set_field(w, 63, 64, s.neg);
    nv_set_field(w, 91, 92, 1);
}

static void alu_src1_imm(uint32_t w[4], uint32_t imm) {
    nv_set_field(w, 32, 64, imm);
}

static void alu_src1_cb(uint32_t w[4], nv_src s) {
    set_src_cb(w, 32, 91, s.cb_buf, s.cb_off);
    nv_set_field(w, 62, 63, s.abs);
    nv_set_field(w, 63, 64, s.neg);
}

static void alu_src2_reg(uint32_t w[4], nv_src s) {
    uint8_t r = (s.kind == NV_SRC_ZERO) ? NV_RZ : s.reg;
    nv_set_field(w, 64, 72, r);
    nv_set_field(w, 74, 75, s.abs);
    nv_set_field(w, 75, 76, s.neg);
}

/* Generic ALU: opcode [0:9], form [9:12].  Mirrors encode_alu_base. */
static void encode_alu(uint32_t w[4], uint16_t opcode, uint8_t dst,
                       nv_src s0, nv_src s1, nv_src s2, int has_s1, int has_s2) {
    set_dst(w, dst);
    alu_src0(w, s0);

    uint8_t form;
    if (!has_s2 || s2.kind == NV_SRC_GPR || s2.kind == NV_SRC_ZERO) {
        if (has_s2) alu_src2_reg(w, s2);
        if (!has_s1) {
            form = 1;
        } else if (s1.kind == NV_SRC_GPR || s1.kind == NV_SRC_ZERO) {
            alu_src1_reg(w, s1); form = 1;
        } else if (s1.kind == NV_SRC_UGPR) {
            alu_src1_ureg(w, s1); form = 6;
        } else if (s1.kind == NV_SRC_IMM) {
            alu_src1_imm(w, s1.imm); form = 4;
        } else {
            alu_src1_cb(w, s1); form = 5;
        }
    } else if (s2.kind == NV_SRC_UGPR) {
        nv_set_field(w, 32, 38, s2.reg);
        nv_set_field(w, 62, 63, s2.abs);
        nv_set_field(w, 63, 64, s2.neg);
        nv_set_field(w, 91, 92, 1);
        alu_src2_reg(w, s1);
        form = 7;
    } else if (s2.kind == NV_SRC_IMM) {
        alu_src1_imm(w, s2.imm);
        alu_src2_reg(w, s1);
        form = 2;
    } else {
        alu_src1_cb(w, s2);
        alu_src2_reg(w, s1);
        form = 3;
    }
    nv_set_field(w, 0, 9, opcode);
    nv_set_field(w, 9, 12, form);
}

static void finish(uint32_t out[4], nv_ctrl c) {
    nv_set_guard(out, nv_pt());
    nv_set_ctrl(out, c);
}

/* ---- MOV ---------------------------------------------------------------- */
void nv_mov(uint32_t out[4], uint8_t dst, nv_src src, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x002, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 72, 76, 0xf);   /* quad_lanes = all lanes */
    finish(out, c);
}

/* ---- LEA ---------------------------------------------------------------- *
 * LEA Rd, Ra, Rb, shift: Rd = (Ra << shift) + Rb.  The shift sits in bits
 * [75:80), which is where src2's negate modifier lives on other ALU forms, so
 * it must be written after encode_alu.  src2 is always RZ: nvcc only fills it
 * on the .HI.X variant, which this encoder does not emit. */
void nv_lea(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, int shift,
            nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x011, dst, a, b, nv_none(), 1, 0);
    nv_set_field(out, 64, 72, NV_RZ);
    nv_set_field(out, 75, 80, (unsigned)shift);
    /* nvcc writes PT with the invert bit set on an unpredicated LEA; the
     * second destination field stays 0.  Its own LEA words vary these fields
     * (predsrc 0/1/2/3/7, first destination 0/1/3/7), so they carry no
     * meaning here beyond matching the common spelling. */
    set_pred_dst(out, 81, NV_PT);
    nv_pred p = { NV_PT, 1 };
    set_pred_src(out, 87, 90, p);
    finish(out, c);
}

void nv_umov(uint32_t out[4], uint8_t udst, nv_src src, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0xc82);
    nv_set_field(out, 16, 22, udst);
    uint8_t form;
    if (src.kind == NV_SRC_IMM) {
        alu_src1_imm(out, src.imm); form = 4;
    } else {
        uint8_t r = (src.kind == NV_SRC_ZERO) ? NV_URZ : src.reg;
        nv_set_field(out, 32, 38, r);
        nv_set_field(out, 62, 63, src.abs);
        nv_set_field(out, 63, 64, src.neg);
        nv_set_field(out, 91, 92, 1);
        form = 6;
    }
    nv_set_field(out, 9, 12, form);
    finish(out, c);
}

/* ---- float ALU ---------------------------------------------------------- */
void nv_fadd(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
             int sat, int ftz, enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    if (b.kind == NV_SRC_ZERO || b.kind == NV_SRC_GPR)
        encode_alu(out, 0x021, dst, a, b, nv_none(), 1, 0);
    else
        encode_alu(out, 0x021, dst, a, nv_zero(), b, 1, 1);
    nv_set_field(out, 77, 78, sat);
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 80, 81, ftz);
    finish(out, c);
}

void nv_fmul(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
             int sat, int ftz, enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    /* src1 carries the immediate/cbuf form (form 4/5), src2 is always RZ */
    encode_alu(out, 0x020, dst, a, b, nv_zero(), 1, 1);
    nv_set_field(out, 76, 77, 0);   /* dnz */
    nv_set_field(out, 77, 78, sat);
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 80, 81, ftz);
    nv_set_field(out, 84, 87, 0x4); /* PDIV */
    finish(out, c);
}

void nv_ffma(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
             int sat, int ftz, enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x023, dst, a, b, cc, 1, 1);
    nv_set_field(out, 76, 77, 0);   /* dnz */
    nv_set_field(out, 77, 78, sat);
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 80, 81, ftz);
    finish(out, c);
}

/* ---- fp64 ALU -----------------------------------------------------------
 * Operands are even-aligned register pairs; the width is implied by the
 * opcode, so no size field is set.  Slot usage and the all-zero modifier
 * fields are taken from nvcc's own sm_87 DADD/DMUL/DFMA: DADD leaves src1
 * unused and carries b in src2, DMUL carries b in src1, DFMA uses all three. */
void nv_dadd(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
             enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x029, dst, a, nv_none(), b, 0, 1);
    nv_set_field(out, 78, 80, rnd);
    finish(out, c);
}

void nv_dmul(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
             enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x028, dst, a, b, nv_none(), 1, 0);
    nv_set_field(out, 78, 80, rnd);
    finish(out, c);
}

void nv_dfma(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
             enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x02b, dst, a, b, cc, 1, 1);
    nv_set_field(out, 78, 80, rnd);
    finish(out, c);
}

void nv_fmnmx(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
              nv_pred min_pred, int ftz, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x009, dst, a, b, nv_none(), 1, 0);
    set_pred_src(out, 87, 90, min_pred);
    nv_set_field(out, 80, 81, ftz);
    nv_set_field(out, 65, 66, 0);
    finish(out, c);
}

void nv_fsetp(uint32_t out[4], uint8_t pdst, nv_src a, nv_src b,
              enum nvfcmp cmp, enum nvsetop setop, nv_pred accum,
              int ftz, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x00b, NV_RZ, a, b, nv_none(), 1, 0);
    set_pred_dst(out, 81, pdst);
    set_pred_dst(out, 84, NV_PT);
    set_pred_src(out, 87, 90, accum);
    nv_set_field(out, 74, 76, setop);
    nv_set_field(out, 76, 80, cmp);
    nv_set_field(out, 80, 81, ftz);
    finish(out, c);
}

/* ---- integer ALU -------------------------------------------------------- */
void nv_imad(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
             int is_signed, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x024, dst, a, b, cc, 1, 1);
    set_pred_dst(out, 81, NV_PT);
    set_pred_src(out, 87, 90, nv_pn(NV_PT));   /* carry-in = false */
    nv_set_field(out, 73, 74, is_signed);
    finish(out, c);
}

void nv_imad_wide(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
                  int is_signed, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x025, dst, a, b, cc, 1, 1);
    set_pred_dst(out, 81, NV_PT);
    set_pred_src(out, 87, 90, nv_pn(NV_PT));   /* carry-in = false */
    nv_set_field(out, 73, 74, is_signed);
    finish(out, c);
}

void nv_iadd3(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
              nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x010, dst, a, b, cc, 1, 1);
    set_pred_src(out, 87, 90, nv_pn(NV_PT));   /* false */
    set_pred_src(out, 77, 80, nv_pn(NV_PT));   /* false */
    set_pred_dst(out, 81, NV_PT);   /* overflow0 none */
    set_pred_dst(out, 84, NV_PT);   /* overflow1 none */
    finish(out, c);
}

void nv_imnmx(uint32_t out[4], uint8_t dst, nv_src a, nv_src b,
              nv_pred min_pred, int is_signed, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x017, dst, a, b, nv_none(), 1, 0);
    set_pred_src(out, 87, 90, min_pred);
    nv_set_field(out, 73, 74, is_signed);
    finish(out, c);
}

void nv_isetp(uint32_t out[4], uint8_t pdst, nv_src a, nv_src b,
              enum nvicmp cmp, enum nvsetop setop, nv_pred accum,
              int is_signed, int ex, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x00c, NV_RZ, a, b, nv_none(), 1, 0);
    set_pred_src(out, 68, 71, nv_pt());   /* low_cmp = PT */
    set_pred_src(out, 87, 90, accum);
    nv_set_field(out, 72, 73, ex);
    nv_set_field(out, 73, 74, is_signed);
    nv_set_field(out, 74, 76, setop);
    nv_set_field(out, 76, 79, cmp);
    set_pred_dst(out, 81, pdst);
    set_pred_dst(out, 84, NV_PT);
    finish(out, c);
}

void nv_lop3(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src cc,
             uint8_t lut, nv_pred pdst, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x012, dst, a, b, cc, 1, 1);
    set_pred_src(out, 87, 90, nv_pn(NV_PT));   /* false */
    nv_set_field(out, 72, 80, lut);
    nv_set_field(out, 80, 81, 0);   /* .PAND */
    set_pred_dst(out, 81, pdst.idx);
    finish(out, c);
}

/* PRMT: byte permute of {a,b} under a 4-nibble selector.  The selector
 * always takes src1; B takes src2 for both immediate and register forms. */
void nv_prmt(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_src sel,
             nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x016, dst, a, sel, b, 1, 1);
    finish(out, c);
}

void nv_shf(uint32_t out[4], uint8_t dst, nv_src lo, nv_src hi, nv_src shift,
            int right, int wrap, int is_64, int is_signed, int dst_high,
            nv_ctrl c) {
    memset(out, 0, 16);
    /* SHF: src0=lo, src1=shift, src2=hi */
    encode_alu(out, 0x019, dst, lo, shift, hi, 1, 1);
    /* data_type [73:75]: I64=0 U64=1 I32=2 U32=3 */
    uint8_t dt = is_64 ? (is_signed ? 0 : 1) : (is_signed ? 2 : 3);
    nv_set_field(out, 73, 75, dt);
    nv_set_field(out, 75, 76, wrap);
    nv_set_field(out, 76, 77, right);
    nv_set_field(out, 80, 81, dst_high);
    finish(out, c);
}

void nv_sel(uint32_t out[4], uint8_t dst, nv_src a, nv_src b, nv_pred sel,
            nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x007, dst, a, b, nv_none(), 1, 0);
    set_pred_src(out, 87, 90, sel);
    finish(out, c);
}

void nv_mufu(uint32_t out[4], uint8_t dst, nv_src src, uint8_t op, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x108, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 73, 74, 0);   /* fp16 = 0 (F32) */
    nv_set_field(out, 74, 80, op);
    finish(out, c);
}

/* ---- conversions -------------------------------------------------------- */
static uint8_t size_log2(int bits) {
    /* ilog2(bits/8): 16->1, 32->2, 64->3 */
    int bytes = bits / 8;
    uint8_t r = 0;
    while (bytes > 1) { bytes >>= 1; r++; }
    return r;
}

void nv_f2f(uint32_t out[4], uint8_t dst, nv_src src, int dst_bits,
            int src_bits, enum nv_rnd rnd, int ftz, nv_ctrl c) {
    memset(out, 0, 16);
    uint16_t op = (src_bits <= 32 && dst_bits <= 32) ? 0x104 : 0x110;
    encode_alu(out, op, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 75, 77, size_log2(dst_bits));
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 80, 81, ftz);
    nv_set_field(out, 84, 86, size_log2(src_bits));
    finish(out, c);
}

void nv_f2i(uint32_t out[4], uint8_t dst, nv_src src, int is_signed,
            int dst_bits, int src_bits, enum nv_rnd rnd, int ftz, nv_ctrl c) {
    memset(out, 0, 16);
    uint16_t op = (src_bits <= 32 && dst_bits <= 32) ? 0x105 : 0x111;
    encode_alu(out, op, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 72, 73, is_signed);
    nv_set_field(out, 75, 77, size_log2(dst_bits));
    nv_set_field(out, 77, 78, 0);   /* NTZ */
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 80, 81, ftz);
    nv_set_field(out, 84, 86, size_log2(src_bits));
    finish(out, c);
}

void nv_i2f(uint32_t out[4], uint8_t dst, nv_src src, int is_signed,
            int dst_bits, int src_bits, enum nv_rnd rnd, nv_ctrl c) {
    memset(out, 0, 16);
    uint16_t op = (src_bits <= 32 && dst_bits <= 32) ? 0x106 : 0x112;
    encode_alu(out, op, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 60, 62, 0);   /* subop */
    nv_set_field(out, 74, 75, is_signed);
    nv_set_field(out, 75, 77, size_log2(dst_bits));
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 84, 86, size_log2(src_bits));
    finish(out, c);
}

/* I2FP.F32.{S32,U32} Rd, Rb: nvcc's integer->float conversion.  The sm_87
 * latency table puts I2FP on int_pipe and I2F on mio_pipe, and every I2FP word
 * in the reference cubin carries no scoreboard (wr = rd = 7), only a delay.
 * Layout verified bit-for-bit against the 1501 register-source I2FP words nvcc
 * emits: opcode 0x245 in bits [0:12], srcfmt bit 74 = 1 for S32 and 0 for U32
 * with bit 85 = 1 and bit 84 = 0, dstfmt bits [75:77] = 2 (F32), rnd = 0 (RN).
 * The constant-bank form (opcode 0xa45) is not implemented. */
void nv_i2fp(uint32_t out[4], uint8_t dst, nv_src src, int is_signed,
             nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x245);
    set_dst(out, dst);
    uint8_t r = (src.kind == NV_SRC_ZERO) ? NV_RZ : src.reg;
    nv_set_field(out, 32, 40, r);
    nv_set_field(out, 74, 75, is_signed ? 1u : 0u);
    nv_set_field(out, 76, 77, 1);   /* dstfmt = F32 */
    nv_set_field(out, 85, 86, 1);   /* srcfmt high bit */
    finish(out, c);
}

void nv_frnd(uint32_t out[4], uint8_t dst, nv_src src, int bits,
             enum nv_rnd rnd, int ftz, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x107, dst, nv_none(), src, nv_none(), 1, 0);
    nv_set_field(out, 84, 86, size_log2(bits));
    nv_set_field(out, 80, 81, ftz);
    nv_set_field(out, 78, 80, rnd);
    nv_set_field(out, 75, 77, size_log2(bits));
    finish(out, c);
}

/* Bit-exact against eight HADD2.F32 samples nvcc 13.5 emits for __half2float
 * (ops_all q4k_ffn_an): every field is constant except dst, src and the half
 * selector, so only those three are parameterised. */
void nv_hadd2_f32(uint32_t out[4], uint8_t dst, uint8_t src, int half_hi,
                  nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 9, 0x030);
    nv_set_field(out, 9, 12, 1);          /* form 1: src0 + src1 */
    set_dst(out, dst);
    nv_set_field(out, 24, 32, 0xff);      /* src0 = RZ, negated below */
    nv_set_field(out, 32, 40, src);
    nv_set_field(out, 60, 61, half_hi ? 1u : 0u);
    nv_set_field(out, 61, 62, 1);
    nv_set_field(out, 72, 73, 1);         /* -RZ: h + (-0) == h */
    nv_set_field(out, 78, 79, 1);         /* .F32 destination */
    finish(out, c);
}

/* ---- memory ------------------------------------------------------------- */
static void set_mem_access(uint32_t w[4], enum nvmt mt, enum nvorder order,
                           enum nvevict ev) {
    nv_set_field(w, 73, 76, mt);
    nv_set_field(w, 77, 81, order);
    nv_set_field(w, 84, 87, ev);
}

void nv_ldg(uint32_t out[4], uint8_t dst, nv_src addr, int addr64, nv_src uaddr,
            int32_t offset, enum nvmt mt, enum nvorder order,
            enum nvevict ev, int dst64, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x981);
    set_dst(out, dst);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    nv_set_field(out, 90, 91, addr64);
    /* uniform base UGPR [32:38]; zero UGPR is treated as 64-bit (size bit 1) */
    uint8_t ur = (uaddr.kind == NV_SRC_ZERO || uaddr.kind == NV_SRC_NONE)
                 ? NV_URZ : uaddr.reg;
    int u64 = (uaddr.kind == NV_SRC_ZERO || uaddr.kind == NV_SRC_NONE)
              ? 1 : (uaddr.comps == 2);
    nv_set_field(out, 32, 38, ur);
    nv_set_field(out, 72, 73, u64);
    nv_set_field(out, 64, 67, 0);   /* rev pred src = PT */
    nv_set_field(out, 67, 68, 0);
    set_pred_dst(out, 81, NV_PT);
    set_mem_access(out, mt, order, ev);
    nv_set_field(out, 76, 77, 1);   /* .E global cache-op */
    nv_set_field(out, 40, 64, (uint32_t)offset);
    nv_set_field(out, 91, 92, 1);
    (void)dst64;
    finish(out, c);
}

void nv_stg(uint32_t out[4], nv_src addr, int addr64, nv_src uaddr, nv_src data,
            int32_t offset, enum nvmt mt, enum nvorder order,
            enum nvevict ev, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x986);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    nv_set_field(out, 90, 91, addr64);
    uint8_t dr = (data.kind == NV_SRC_ZERO) ? NV_RZ : data.reg;
    nv_set_field(out, 32, 40, dr);
    uint8_t ur = (uaddr.kind == NV_SRC_ZERO || uaddr.kind == NV_SRC_NONE)
                 ? NV_URZ : uaddr.reg;
    int u64 = (uaddr.kind == NV_SRC_ZERO || uaddr.kind == NV_SRC_NONE)
              ? 1 : (uaddr.comps == 2);
    nv_set_field(out, 64, 70, ur);
    nv_set_field(out, 72, 73, u64);
    set_mem_access(out, mt, order, ev);
    nv_set_field(out, 76, 77, 1);   /* .E global cache-op */
    nv_set_field(out, 40, 64, (uint32_t)offset);
    nv_set_field(out, 91, 92, 1);
    finish(out, c);
}

void nv_atomg(uint32_t out[4], uint8_t dst, nv_src addr, int addr64,
              nv_src data, int32_t offset, uint32_t subop, nv_ctrl c) {
    memset(out, 0, 16);
    /* sm_87 spec: opcode 0b1110101000 in bits[0:12] (bit 91 is the opcode's
     * high bit, NOT an addr64 flag -- .E at bit 72 already widens Ra to 64).
     * sz lives at [73:77] (U32=0); mem at [77:81] = TABLES_mem_0(STRONG=2,
     * GPU=4, private=0) = 7; cop at [84:87] = EN=1; op at [87:91]. */
    nv_set_field(out, 0, 12, 0x3a8);
    set_dst(out, dst);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    uint8_t dr = (data.kind == NV_SRC_ZERO) ? NV_RZ : data.reg;
    nv_set_field(out, 32, 40, dr);
    nv_set_field(out, 40, 64, (uint32_t)offset);
    nv_set_field(out, 64, 72, 0xc4);   /* no-uniform-base form (nvcc sample) */
    nv_set_field(out, 72, 73, 1);      /* .E */
    nv_set_field(out, 73, 77, 0);      /* sz = U32 */
    nv_set_field(out, 77, 81, 7);      /* STRONG.GPU */
    set_pred_dst(out, 81, NV_PT);
    nv_set_field(out, 84, 87, 1);      /* cop = EN */
    nv_set_field(out, 87, 91, subop);
    (void)addr64;
    finish(out, c);
}

void nv_lds(uint32_t out[4], uint8_t dst, nv_src addr, int32_t offset,
            enum nvmt mt, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x984);
    set_dst(out, dst);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    nv_set_field(out, 73, 76, mt);
    /* bit78 set scales the address register by 4 (element index); clear it
     * and the register is a byte address, which is what NIR gives us -- so no
     * byte->element shift is needed anywhere. */
    nv_set_field(out, 78, 79, 0);
    nv_set_field(out, 87, 88, 0);
    nv_set_field(out, 40, 64, (uint32_t)offset);
    /* shared offset form (nvcc LDS [R+imm]): no uniform base, bit91=0.
     * The uniform-base form (URZ + bit91=1) makes the hardware treat the
     * register as a 64-bit generic address -> OOR_ADDR on a shared offset. */
    nv_set_field(out, 91, 92, 0);
    finish(out, c);
}

void nv_sts(uint32_t out[4], nv_src addr, nv_src data, int32_t offset,
            enum nvmt mt, nv_ctrl c) {
    memset(out, 0, 16);
    /* 0x388 = shared immediate-offset form (nvcc STS [R+imm]); 0x988 is the
     * uniform-base/generic form which faults OOR_ADDR on a shared offset. */
    nv_set_field(out, 0, 12, 0x388);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    uint8_t dr = (data.kind == NV_SRC_ZERO) ? NV_RZ : data.reg;
    nv_set_field(out, 32, 40, dr);
    nv_set_field(out, 73, 76, mt);
    nv_set_field(out, 78, 79, 0);
    nv_set_field(out, 40, 64, (uint32_t)offset);
    nv_set_field(out, 91, 92, 0);
    finish(out, c);
}

/* ---- local memory (spill slots) -----------------------------------------
 * Same shape as the shared absolute form: address register plus a byte
 * immediate, no .X4 scale.  Transcribed from nvcc sm_87 spill output:
 * STL 0x387, LDL 0x983, addr [24:32], data [32:40], imm [40:64], mt [73:76].
 * The base comes from c[0x0][0x28], which the driver sets to the top of the
 * thread's local window, so slots are addressed with a negative bias. */
void nv_ldl(uint32_t out[4], uint8_t dst, nv_src addr, int32_t offset,
            enum nvmt mt, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x983);
    set_dst(out, dst);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    nv_set_field(out, 73, 76, mt);
    nv_set_field(out, 84, 87, 3);   /* cache policy nvcc uses for spill reloads */
    nv_set_field(out, 40, 64, (uint32_t)offset);
    finish(out, c);
}

void nv_stl(uint32_t out[4], nv_src addr, nv_src data, int32_t offset,
            enum nvmt mt, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x387);
    uint8_t ar = (addr.kind == NV_SRC_ZERO) ? NV_RZ : addr.reg;
    nv_set_field(out, 24, 32, ar);
    uint8_t dr = (data.kind == NV_SRC_ZERO) ? NV_RZ : data.reg;
    nv_set_field(out, 32, 40, dr);
    nv_set_field(out, 73, 76, mt);
    nv_set_field(out, 84, 87, 1);   /* cache policy nvcc uses for spill stores */
    nv_set_field(out, 40, 64, (uint32_t)offset);
    finish(out, c);
}

void nv_shfl(uint32_t out[4], uint8_t dst, uint8_t src, int mode,
             nv_src delta, uint32_t clamp, nv_ctrl c) {
    memset(out, 0, 16);
    int immediate = mode != 0 && delta.kind == NV_SRC_IMM;
    nv_set_field(out, 0, 12, immediate ? 0xf89 : 0x589);
    set_dst(out, dst);
    nv_set_field(out, 24, 32, src);
    nv_set_field(out, 40, 48, clamp);
    nv_set_field(out, 58, 60, mode);
    if (immediate)
        nv_set_field(out, 53, 58, delta.imm & 31u);
    else
        nv_set_field(out, 32, 40, delta.reg);
    out[2] = 0x000e0000u;   /* SHFL lane-select field (nvcc constant) */
    finish(out, c);
}

void nv_ldc(uint32_t out[4], uint8_t dst, nv_src offset, uint8_t cbuf,
            uint32_t cb_off, enum nvmt mt, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0xb82);
    set_dst(out, dst);
    uint8_t or_ = (offset.kind == NV_SRC_ZERO) ? NV_RZ : offset.reg;
    nv_set_field(out, 24, 32, or_);
    nv_set_field(out, 78, 80, 0);
    nv_set_field(out, 91, 92, 0);
    nv_set_field(out, 54, 59, cbuf);
    nv_set_field(out, 38, 54, cb_off);
    nv_set_field(out, 73, 76, mt);
    finish(out, c);
}

void nv_uldc(uint32_t out[4], uint8_t udst, uint8_t cbuf, uint32_t cb_off,
             enum nvmt mt, int dst64, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0xab9);
    nv_set_field(out, 91, 92, 0);
    nv_set_field(out, 16, 22, udst);
    nv_set_field(out, 54, 59, cbuf);
    nv_set_field(out, 38, 54, cb_off);
    nv_set_field(out, 73, 76, mt);
    (void)dst64;
    finish(out, c);
}

/* ---- control flow ------------------------------------------------------- */
void nv_imma(uint32_t out[4], uint8_t rd, uint8_t ra, uint8_t rb, uint8_t rc,
             enum nv_imma_size size, enum nv_imma_fmt fmt_a,
             enum nv_imma_fmt fmt_b, int row_a, int col_b, int sat, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x237);
    nv_set_field(out, 16, 24, rd);
    nv_set_field(out, 24, 32, ra);
    nv_set_field(out, 32, 40, rb);
    nv_set_field(out, 64, 72, rc);
    /* size/srcFmtA/srcFmtB are split fields; the spec lists the high part
     * first, so the low bits go to the low field */
    nv_set_field(out, 75, 76, (unsigned)size & 1u);
    nv_set_field(out, 85, 87, ((unsigned)size >> 1) & 3u);
    nv_set_field(out, 76, 78, (unsigned)fmt_a & 3u);
    nv_set_field(out, 83, 84, ((unsigned)fmt_a >> 2) & 1u);
    nv_set_field(out, 78, 80, (unsigned)fmt_b & 3u);
    nv_set_field(out, 84, 85, ((unsigned)fmt_b >> 2) & 1u);
    nv_set_field(out, 73, 74, row_a);
    nv_set_field(out, 74, 75, col_b);
    nv_set_field(out, 82, 83, sat);
    finish(out, c);
}

void nv_bra(uint32_t out[4], int32_t rel_dwords, nv_pred cond, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x947);
    nv_set_field(out, 32, 33, 0);
    set_pred_src(out, 87, 90, cond);
    nv_set_field(out, 34, 82, (uint64_t)(int64_t)rel_dwords);
    finish(out, c);
}

void nv_exit(uint32_t out[4], nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x94d);
    nv_set_field(out, 84, 85, 0);
    nv_set_field(out, 85, 86, 0);
    nv_set_field(out, 87, 90, 7);
    nv_set_field(out, 90, 91, 0);
    finish(out, c);
}

void nv_nop(uint32_t out[4], nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x918);
    finish(out, c);
}

void nv_bar(uint32_t out[4], nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0xb1d);
    /* DEFER_BLOCKING (bit80): __syncthreads must block until every warp in the
     * CTA arrives and its shared stores are visible; the plain form lets a warp
     * read another warp's shared slot before it is written. */
    nv_set_field(out, 80, 81, 1);
    /* full-CTA barrier orders shared stores itself, but the next instruction
     * must not issue until it has retired: nvcc stalls 6 here.  A shorter
     * stall lets a post-barrier LDS read a slot another warp has not written
     * yet, which only shows up once no incidental ALU covers the gap. */
    c.wt_mask = 0; c.delay = 6; c.yld = 1;
    finish(out, c);
}

void nv_membar(uint32_t out[4], int scope, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x992);
    nv_set_field(out, 72, 73, 0);   /* !MMIO */
    nv_set_field(out, 76, 79, scope);
    nv_set_field(out, 80, 81, 0);   /* SC */
    finish(out, c);
}

void nv_bmov(uint32_t out[4], uint8_t bar, nv_src src, int to_bar, int clear,
             nv_ctrl c) {
    memset(out, 0, 16);
    if (to_bar) {
        nv_set_field(out, 0, 12, 0x956);
        nv_set_field(out, 16, 24, bar);
        uint8_t r = (src.kind == NV_SRC_ZERO) ? NV_RZ : src.reg;
        nv_set_field(out, 32, 40, r);
    } else {
        /* nvcc BMOV.32.CLEAR B1, B0 == 0x00017f55 / 0x00100000: opcode 0xf55,
         * dst barrier at 16..24, src barrier at 24..28, clear bit at 84.
         * Writing RZ into 16..24 (the old form) clears barrier 255, i.e. never
         * the one BSSY is about to arm, so the barrier keeps its entry garbage
         * and reconvergence becomes nondeterministic. */
        nv_set_field(out, 0, 12, clear ? 0xf55 : 0x955);
        nv_set_field(out, 16, 24, bar);
        nv_set_field(out, 24, 28, bar);
    }
    nv_set_field(out, 84, 85, clear);
    finish(out, c);
}

void nv_bclear(uint32_t out[4], uint8_t bar, nv_ctrl c) {
    nv_bmov(out, bar, nv_zero(), 0, 1, c);
}

/* nvcc's entry prologue is a CHAIN, not one self-clear per barrier:
 *   BMOV.32 B0, 0xffffffff ; BMOV.32.CLEAR B1, B0 ; ... ; BMOV.32 B15, 0x0
 * BMOV.32.CLEAR Bdst, Bsrc means Bdst = Bsrc then clear Bsrc, so dst == src
 * may be a no-op in hardware.  Reproduce the chain verbatim. */
void nv_bmov_imm(uint32_t out[4], uint8_t bar, uint32_t imm, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x956);
    nv_set_field(out, 16, 24, bar);
    nv_set_field(out, 32, 64, imm);
    finish(out, c);
}

void nv_bmov_clear(uint32_t out[4], uint8_t dst, uint8_t src, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0xf55);
    nv_set_field(out, 16, 24, dst);
    nv_set_field(out, 24, 28, src);
    nv_set_field(out, 84, 85, 1);
    finish(out, c);
}

void nv_bsync(uint32_t out[4], uint8_t bar, nv_pred cond, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x941);
    nv_set_field(out, 16, 20, bar);
    set_pred_src(out, 87, 90, cond);
    finish(out, c);
}

void nv_break(uint32_t out[4], uint8_t bar, int32_t rel_dwords, nv_pred cond,
              nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x942);
    nv_set_field(out, 16, 20, bar);
    nv_set_field(out, 34, 64, (uint64_t)(int64_t)rel_dwords);
    set_pred_src(out, 87, 90, cond);
    finish(out, c);
}

void nv_bssy(uint32_t out[4], uint8_t bar, int32_t rel_dwords, nv_pred cond,
             nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x945);
    nv_set_field(out, 16, 20, bar);
    nv_set_field(out, 34, 64, (uint64_t)(int64_t)rel_dwords);
    set_pred_src(out, 87, 90, cond);
    finish(out, c);
}

void nv_warpsync(uint32_t out[4], uint32_t mask, nv_ctrl c) {
    memset(out, 0, 16);
    encode_alu(out, 0x148, NV_RZ, nv_none(), nv_imm(mask), nv_none(), 1, 0);
    set_pred_src(out, 87, 90, nv_pt());
    finish(out, c);
}

/* ---- special registers -------------------------------------------------- */
void nv_s2r(uint32_t out[4], uint8_t dst, uint8_t idx, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x919);
    set_dst(out, dst);
    nv_set_field(out, 72, 80, idx);
    finish(out, c);
}

void nv_cs2r(uint32_t out[4], uint8_t dst, uint8_t idx, int dst64, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x805);
    set_dst(out, dst);
    nv_set_field(out, 72, 80, idx);
    nv_set_field(out, 80, 81, dst64);
    finish(out, c);
}

void nv_r2ur(uint32_t out[4], uint8_t udst, nv_src src, nv_ctrl c) {
    memset(out, 0, 16);
    nv_set_field(out, 0, 12, 0x3c2);   /* sm<100 (0x2ca is sm>=100) */
    nv_set_field(out, 16, 22, udst);
    uint8_t r = (src.kind == NV_SRC_ZERO) ? NV_RZ : src.reg;
    nv_set_field(out, 24, 32, r);
    set_pred_dst(out, 81, NV_PT);
    finish(out, c);
}

/* ---- within-run scheduling with control reassignment -------------------- */
static unsigned __int128 s2w(const uint32_t w[4]) {
    unsigned __int128 v = 0;
    for (int i = 3; i >= 0; i--) v = (v << 32) | w[i];
    return v;
}
static unsigned s2f(const uint32_t w[4], int lo, int hi) {
    return (unsigned)((s2w(w) >> lo) & (((unsigned __int128)1 << (hi - lo)) - 1));
}
static int s2class(unsigned op) {
    switch (op) {
    case 0x002: case 0x021: case 0x020: case 0x023: case 0x009:
    case 0x024: case 0x025: case 0x010: case 0x017: case 0x012:
    case 0x019: case 0x007:
        return 0;
    /* F2I/I2F/FRND: nvcc's own producer->consumer mode is 17, not the ALU 6 */
    case 0x105: case 0x106: case 0x107:
        return 4;
    /* I2FP runs on the fixed-latency integer pipe. */
    case 0x045:
        return 0;
    /* HADD2 is fp16_pipe: fixed latency, so it schedules like an ALU op. */
    case 0x030:
        return 0;
    /* LEA Rd, Ra, Rb, shift is a plain ALU op.  Leaving it unmodelled makes
     * the retimer treat it as opaque (no reads, no writes) and hand out delays
     * that let a consumer read the destination too early. */
    case 0x011:
        return 0;
    case 0x00c: case 0x00b:
        return 1;
    case 0x181: case 0x184:
        return 2;
    default:
        return -1;
    }
}
static void s2sets(const uint32_t w[4], uint64_t rd[4], uint64_t wr[4],
                   unsigned* rdp, unsigned* wrp) {
    unsigned op = s2f(w, 0, 9);
    for (int t = 0; t < 4; t++) rd[t] = wr[t] = 0;
    *rdp = *wrp = 0;
    unsigned dst = s2f(w, 16, 24);
    if (dst != 255) {
        unsigned n = 1;
        if (op == 0x025) n = 2;
        if (op == 0x181 || op == 0x184) {
            unsigned mt = s2f(w, 73, 76);
            n = mt == 6 ? 4 : mt == 5 ? 2 : 1;
        }
        for (unsigned e = 0; e < n && dst + e < 255; e++)
            wr[(dst + e) >> 6] |= 1ull << ((dst + e) & 63);
    }
    if (op == 0x00c || op == 0x00b) {
        for (int b = 81; b <= 84; b += 3) {
            unsigned p = s2f(w, b, b + 3);
            if (p != 7) *wrp |= 1u << p;
        }
    }
    unsigned g = s2f(w, 12, 15);
    if (g != 7) *rdp |= 1u << g;
    unsigned ps = s2f(w, 87, 90);
    if (ps != 7) *rdp |= 1u << ps;
    unsigned form = s2f(w, 9, 12);
    if (op == 0x045) {                    /* I2FP: source is Rb at [32:40] */
        unsigned r = s2f(w, 32, 40);
        if (r != 255) rd[r >> 6] |= 1ull << (r & 63);
    } else {
        int slots[3]; int ns = 0;
        slots[ns++] = 24;
        if (form == 1) slots[ns++] = 32;
        slots[ns++] = 64;
        int wide = (op == 0x181) ? 2 : 1;
        for (int t = 0; t < ns; t++) {
            unsigned r = s2f(w, slots[t], slots[t] + 8);
            int width = op == 0x025 && form == 1 && slots[t] == 64 ? 2 : wide;
            for (int e = 0; e < width && r != 255; e++)
                rd[(r + e) >> 6] |= 1ull << ((r + e) & 63);
        }
    }
}
/* Minimum issue spacing. Also keeps the slot-counted LSU and predicate
 * spacing guards meaningful in cycles once stalls are demand-driven. */
#define S2_FLOOR ((int)nv_hw_ga10b()->timing.issue_cycles)
enum { S2_DEFAULT, S2_U4, S2_U8 };

/* Replay the emitter's scoreboard protocol, then set each stall to what the
 * actual consumer distances demand instead of a blanket per-class value. */
/* Returns the barrier mask still outstanding at the run exit.  Loads get
 * distinct write scoreboards so a consumer waits only for the loads it reads;
 * with one shared scoreboard every wait drains the whole load pipeline. */
static unsigned s2retime(uint32_t w[NV_GA10B_SCHEDULE_RUN_SLOTS][4], const int cls[NV_GA10B_SCHEDULE_RUN_SLOTS], unsigned n,
                         const uint64_t rd[NV_GA10B_SCHEDULE_RUN_SLOTS][4], const uint64_t wr[NV_GA10B_SCHEDULE_RUN_SLOTS][4],
                         const unsigned rdp[NV_GA10B_SCHEDULE_RUN_SLOTS], const unsigned wrp[NV_GA10B_SCHEDULE_RUN_SLOTS],
                         unsigned entry_wait, int grouped, int* valid) {
    *valid = 1;
    const struct nv_hw_profile *hw = nv_hw_ga10b();
    int rdy[256], prdy[8];
    for (int t = 0; t < 256; t++) rdy[t] = -64;
    for (int t = 0; t < 8; t++) prdy[t] = -64;
    uint64_t pend[6][4];
    memset(pend, 0, sizeof pend);
    unsigned near = 0, far = 0;
    unsigned nextbar = 0;
    int T = 0;
    for (unsigned q = 0; q < n; q++) {
        int need = -64;
        unsigned wmask = q == 0 ? entry_wait : 0u;
        for (int b = 0; b < 6; b++) {
            int hit = 0;
            for (int t = 0; t < 4; t++)
                if ((rd[q][t] | wr[q][t]) & pend[b][t]) hit = 1;
            if (hit) {
                wmask |= 1u << b;
                for (int t = 0; t < 4; t++) pend[b][t] = 0;
            }
        }
        for (int t = 0; t < 4; t++) {
            uint64_t m = rd[q][t] | wr[q][t];
            while (m) {
                int b = __builtin_ctzll(m); m &= m - 1;
                int r = t * 64 + b;
                if (r < 256 && rdy[r] > need) need = rdy[r];
            }
        }
        for (int b = 0; b < 8; b++)
            if (((rdp[q] | wrp[q]) >> b & 1) && prdy[b] > need) need = prdy[b];
        int issue = 0;
        if (q) {
            issue = T + S2_FLOOR;
            if (need > issue) issue = need;
            if (issue - T > 15) { *valid = 0; return 0; }
            nv_set_field(w[q - 1], 105, 109, (unsigned)(issue - T));
        }
        unsigned wrb = 7, rdb = 7;
        if (cls[q] == 2) {
            rdb = 0;
            if (grouped == S2_U8) {
                /* First two consumers wait independently, the next pair shares B3. */
                static const unsigned tags[] = {1, 2, 3, 3, 4, 4};
                if (s2f(w[q], 0, 9) == 0x184) wrb = 5;
                else if (s2f(w[q], 73, 76) == NV_MT_B128) wrb = 4;
                else wrb = tags[near++];
            } else if (grouped == S2_U4) {
                /* Do not wait on later tiles while unpacking the first pair. */
                int local = 0;
                for (unsigned k = q + 1; k < n && !local; k++)
                    for (int t = 0; t < 4; t++)
                        if ((rd[k][t] | wr[k][t]) & wr[q][t]) local = 1;
                if (s2f(w[q], 0, 9) == 0x184) wrb = 5;
                else if (s2f(w[q], 73, 76) == NV_MT_B128) wrb = 1;
                else if (local) wrb = 2 + (near++ & 1);
                else wrb = far++ < 2 ? 1 : 4;
            } else {
                /* B0 is the address-read barrier (rdb below); a write barrier must
                 * never share it, or a consumer's wait retires the fast address
                 * counter and reads the load's data before it lands.  Rotate over
                 * B1..B5 only. */
                for (int b = 0; b < 5; b++) {
                    unsigned cand = 1u + (nextbar + (unsigned)b) % 5u;
                    int free = 1;
                    for (int t = 0; t < 4; t++) if (pend[cand][t]) free = 0;
                    if (free) { nextbar = cand; break; }
                }
                wrb = nextbar;
                nextbar = 1u + (nextbar % 5u);
            }
        }
        unsigned wt = wmask;
        nv_set_field(w[q], 110, 113, wrb);
        nv_set_field(w[q], 113, 116, rdb);
        nv_set_field(w[q], 116, 122, wt);
        T = issue;
        int lat = cls[q] == 1 ? hw->timing.predicate_cycles : cls[q] == 2 ? 0 :
                  cls[q] == 4 ? hw->timing.conversion_cycles : hw->timing.alu_cycles;
        unsigned op = s2f(w[q], 0, 9);
        unsigned dst = s2f(w[q], 16, 24);
        for (int t = 0; t < 4; t++) {
            uint64_t m = wr[q][t];
            while (m) {
                int b = __builtin_ctzll(m); m &= m - 1;
                int r = t * 64 + b;
                /* IMAD.WIDE carries into the high half a cycle later */
                int l = (op == 0x025 && (unsigned)r == dst + 1) ? hw->timing.wide_high_cycles : lat;
                if (r < 256) rdy[r] = T + l;
            }
        }
        for (int b = 0; b < 8; b++)
            if (wrp[q] >> b & 1) prdy[b] = T + hw->timing.predicate_cycles;
        if (cls[q] == 2)
            for (int t = 0; t < 4; t++) pend[wrb][t] |= wr[q][t];
        else
            for (int b = 0; b < 6; b++)
                for (int t = 0; t < 4; t++) pend[b][t] &= ~wr[q][t];
    }
    unsigned outmask = 0;
    for (int b = 0; b < 6; b++)
        for (int t = 0; t < 4; t++)
            if (pend[b][t]) outmask |= 1u << b;
    /* Values consumed after the run must also be ready by the time the
     * successor issues, so the exit stall covers every live-out result. */
    int exitdelay = hw->timing.alu_cycles;
    for (unsigned q = 0; q < n; q++) {
        for (int t = 0; t < 4; t++) {
            uint64_t m = wr[q][t];
            while (m) {
                int b = __builtin_ctzll(m); m &= m - 1;
                int r = t * 64 + b;
                if (r < 256 && rdy[r] - T > exitdelay) exitdelay = rdy[r] - T;
            }
        }
        for (int b = 0; b < 8; b++)
            if ((wrp[q] >> b & 1) && prdy[b] - T > exitdelay) exitdelay = prdy[b] - T;
    }
    if (exitdelay > 15) { *valid = 0; return 0; }
    nv_set_field(w[n - 1], 105, 109, (unsigned)exitdelay);
    return outmask;
}
static int s2_has_dst(unsigned op) {
    switch (op) {
    case 0x188: case 0x186: case 0x11d: case 0x192: case 0x118:
    case 0x155: case 0x156: case 0x148:
        return 0;
    default:
        return 1;
    }
}
static int s2cf(unsigned op) {
    switch (op) {
    case 0x147: case 0x14d: case 0x142: case 0x145: case 0x141:
        return 1;
    default:
        return 0;
    }
}
static void retime_loaded_dots(nv_asm* a, unsigned begin, unsigned end) {
    for (unsigned i = begin + 3; i + 16 <= end; i++) {
        if (s2f(a->w[i], 0, 16) != 0x7207 || s2f(a->w[i], 110, 122) != 0x83f) continue;
        unsigned k = i - 3;
        for (; k < i; k++) {
            uint32_t* w = a->w[k];
            if (s2f(w, 105, 109) != 6) break;
            if (k == i-3 || k == i-1) {
                if (s2f(w, 0, 16) != 0x7981 || s2f(w, 73, 76) != NV_MT_B128 || s2f(w, 110, 122) != 5) break;
            } else if (s2f(w, 0, 16) != 0x7625u || s2f(w, 81, 84) != NV_PT ||
                       s2f(w, 16, 24) != s2f(a->w[i-1], 24, 32)) break;
        }
        if (k != i) continue;
        unsigned width = 0, j = i;
        for (; j < end; j++) {
            uint32_t* w = a->w[j];
            if (s2f(w, 105, 109) != 6 || (j > i && s2f(w, 110, 122) != 63)) break;
            unsigned op = s2f(w, 0, 16);
            if (j < i + 8) {
                if (op != 0x7207) break;
            } else if (op == 0x7220 && j == i + 8 + width) width++;
            else if (op != 0x7223) break;
        }
        if ((width != 2 && width != 4) || j != i + 8 + width * 4) continue;
        /* GA10B forwards FP32 results in four cycles; SEL and WAW still need six. */
        int raw[256] = {0}, waw[256] = {0}, time = 0;
        for (unsigned q = i; q < j; q++) {
            uint32_t* w = a->w[q];
            unsigned op = s2f(w, 0, 16), dst = s2f(w, 16, 24);
            int need = waw[dst];
            const unsigned slots[] = {24, 32, 64};
            for (unsigned t = 0; t < (op == 0x7223 ? 3u : 2u); t++) {
                unsigned r = s2f(w, slots[t], slots[t] + 8);
                if (need < raw[r]) need = raw[r];
            }
            if (q > i) {
                int delay = need > time ? need - time : 1;
                nv_set_field(a->w[q-1], 105, 109, delay);
                time += delay;
            }
            if (dst != NV_RZ) {
                raw[dst] = time + (op == 0x7207 ? 6 : 4);
                waw[dst] = time + 6;
            }
        }
        i = j - 1;
    }
}

static void prefetch_quant_vectors(nv_asm* a, const unsigned char* pinned) {
    static const unsigned ops[] = {0x7220, 0x7305, 0x7810, 0x7812};
    const unsigned next = 17;
    unsigned busy = 0;
    for (unsigned i = 0; i + next + 1 < a->n; i++) {
        uint32_t (*w)[4] = a->w + i;
        if (i) {
            busy &= ~s2f(w[-1], 116, 122);
            busy |= (1u << s2f(w[-1], 110, 113)) | (1u << s2f(w[-1], 113, 116));
        }
        if (i < 14 || (busy & 0x3e) || s2f(w[0], 0, 16) != 0x7981 || s2f(w[next], 0, 16) != 0x7981 ||
            s2f(w[0], 73, 76) != NV_MT_B128 || s2f(w[0], 77, 81) != NV_ORD_WEAK ||
            !s2f(w[0], 90, 91) || s2f(w[0], 81, 84) != NV_PT || w[0][2] != w[next][2] ||
            s2f(w[0], 24, 40) != s2f(w[next], 24, 40) ||
            s2f(w[next], 40, 64) != s2f(w[0], 40, 64) + 16 ||
            s2f(w[next + 1], 0, 16) != 0x7220 || s2f(w[next + 1], 110, 122) != (63 | (32 << 6))) continue;
        unsigned first = s2f(w[0], 16, 24), dst = s2f(w[next], 16, 24), addr = s2f(w[0], 24, 32);
        if (dst > 251 || first > 251 || addr > 253 || (dst < first + 4 && first < dst + 4) ||
            (dst < addr + 2 && addr < dst + 4) || s2f(w[next + 1], 24, 32) != dst) continue;
        int valid = 1;
        /* Fourteen six-cycle slots keep the earlier IMMA result outside the moved load. */
        for (unsigned d = 1; d <= 14; d++) {
            const uint32_t* prev = a->w[i - d];
            unsigned op = s2f(prev, 0, 9);
            int cls = s2class(op);
            if ((pinned[i - d] & 1) || s2f(prev, 105, 109) != 6 || (cls != 0 && cls != 2) ||
                (d <= 8 && (cls != 0 || s2f(prev, 110, 122) != 63)) ||
                (d == 1 && op == 0x025 && s2f(prev, 16, 24) + 1 - dst < 4)) valid = 0;
        }
        for (unsigned j = 0; valid && j <= next + 1; j++) {
            if ((pinned[i + j] & 1) || s2f(w[j], 105, 109) != 6 || s2f(w[j], 122, 126)) valid = 0;
            if (j == next + 1) break;
            if (!j || j == next) {
                if (s2f(w[j], 110, 122) != 5) valid = 0;
                if (j == next) continue;
            } else {
                unsigned stage = (j - 1) % 4;
                unsigned bar = stage == 1 ? 5 : 7;
                unsigned wait = j == 1 || stage == 2 ? 32 : 0;
                if (s2f(w[j], 0, 16) != ops[stage] || s2f(w[j], 110, 113) != bar ||
                    s2f(w[j], 113, 116) != bar || s2f(w[j], 116, 122) != wait ||
                    (stage == 2 && s2f(w[j], 81, 87) != 63) || (stage == 3 && s2f(w[j], 81, 84) != NV_PT) ||
                    (!stage && s2f(w[j], 24, 32) != first + (j - 1) / 4)) valid = 0;
            }
            uint64_t rd[4], wr[4];
            unsigned rp, wp;
            s2sets(w[j], rd, wr, &rp, &wp);
            for (unsigned r = dst; r < dst + 4; r++)
                if (((rd[r >> 6] | wr[r >> 6]) >> (r & 63)) & 1) valid = 0;
            for (unsigned r = addr; r < addr + 2; r++)
                if ((wr[r >> 6] >> (r & 63)) & 1) valid = 0;
        }
        if (!valid) continue;
        /* B5 is reused by each conversion before the second vector is consumed. */
        uint32_t load[4];
        memcpy(load, w[next], sizeof load);
        nv_set_field(load, 110, 113, 4);
        memmove(w + 2, w + 1, (next - 1) * sizeof load);
        memcpy(w[1], load, sizeof load);
        nv_set_field(w[next + 1], 116, 122, 16);
    }
}

/* Delay assignment does not reorder, so only real control flow bounds a
 * straight line -- not SHFL/IMMA/BAR, which bound the movable runs. */
void nv_retime_straight(nv_asm* a) {
    const struct nv_hw_profile *hw = nv_hw_ga10b();
    int has_imma = 0;
    unsigned char pinned[NV_ASM_MAX_INSTR];
    memset(pinned, 0, a->n);
    for (unsigned i = 0; i < a->npatch; i++)
        if (a->patch[i].instr < a->n) pinned[a->patch[i].instr] = 1;
    for (unsigned i = 0; i < a->nlabel; i++)
        if (a->label_at[i] >= 0 && (unsigned)(a->label_at[i] / 4) < a->n)
            pinned[a->label_at[i] / 4] = 1;
    /* The high nibble preserves original stalls without another large stack array. */
    for (unsigned i = 0; i < a->n; i++) {
        pinned[i] |= (unsigned char)(s2f(a->w[i], 105, 109) << 4);
        if (s2f(a->w[i], 0, 9) == 0x037) has_imma = 1;
    }
    unsigned i = 0;
    while (i < a->n) {
        if ((pinned[i] & 1) || s2cf(s2f(a->w[i], 0, 9))) { i++; continue; }
        unsigned j = i;
        while (j < a->n && !(pinned[j] & 1) && !s2cf(s2f(a->w[j], 0, 9))) j++;
        unsigned n = j - i;
        if (n < 2) { i = j; continue; }
        int rdy[256], prdy[8];
        for (int t = 0; t < 256; t++) rdy[t] = -1024;
        for (int t = 0; t < 8; t++) prdy[t] = -1024;
        uint64_t rd[4], wr[4];
        unsigned rdp, wrp;
        int T = 0, rejected = 0;
        for (unsigned q = 0; q < n; q++) {
            uint32_t* w = a->w[i + q];
            unsigned op = s2f(w, 0, 9);
            int cls = s2class(op);
            if (cls >= 0) s2sets(w, rd, wr, &rdp, &wrp);
            else {
                for (int t = 0; t < 4; t++) rd[t] = wr[t] = 0;
                rdp = wrp = 0;
            }
            /* R4 is the pinned unit multiplier; only an adjacent LDG gets the high-half bypass. */
            int bypass = -1;
            if (!has_imma && q && s2f(w, 0, 16) == 0x7981 && s2f(w, 90, 91)) {
                const uint32_t* pw = a->w[i + q - 1];
                unsigned dst = s2f(pw, 16, 24);
                if (s2f(pw, 0, 16) == 0x7625 && s2f(pw, 64, 72) == 4 &&
                    !s2f(pw, 73, 74) && !s2f(pw, 54, 59) && !s2f(pw, 38, 41) &&
                    dst < 254 && !(dst & 1) && s2f(w, 24, 32) == dst)
                    bypass = (int)dst + 1;
            }
            int need = -1024;
            if (cls < 0) {
                for (int r = 0; r < 256; r++) if (rdy[r] > need) need = rdy[r];
                for (int b = 0; b < 8; b++) if (prdy[b] > need) need = prdy[b];
            } else {
                for (int t = 0; t < 4; t++) {
                    uint64_t m = rd[t] | wr[t];
                    while (m) {
                        int b = __builtin_ctzll(m); m &= m - 1;
                        int r = t * 64 + b, ready = rdy[r];
                        if (r == bypass && !(wr[t] & (1ull << b)))
                            ready -= 7;
                        if (ready > need) need = ready;
                    }
                }
                for (int b = 0; b < 8; b++)
                    if (((rdp | wrp) >> b & 1) && prdy[b] > need) need = prdy[b];
            }
            if (q) {
                uint32_t* pw = a->w[i + q - 1];
                unsigned orig = s2f(pw, 105, 109);
                unsigned want = need > T + S2_FLOOR ? (unsigned)(need - T) : S2_FLOOR;
                if (want > orig) { rejected = 1; break; }
                int pc = s2class(s2f(pw, 0, 9));
                unsigned eff = orig;
                if (pc == 0 && want < orig) {
                    nv_set_field(pw, 105, 109, want);
                    eff = want;
                }
                T += (int)eff;
            }
            unsigned dst = s2f(w, 16, 24);
            int lat;
            if (op == 0x037) lat = hw->timing.imma_cycles;
            else if (cls == 1) lat = hw->timing.predicate_cycles;
            else if (cls == 4) lat = hw->timing.conversion_cycles;
            else if (cls == 0) lat = hw->timing.alu_cycles;
            else lat = 0;
            if (cls >= 0) {
                for (int t = 0; t < 4; t++) {
                    uint64_t m = wr[t];
                    while (m) {
                        int b = __builtin_ctzll(m); m &= m - 1;
                        int r = t * 64 + b;
                        int l = (op == 0x025 && (unsigned)r == dst + 1) ? hw->timing.wide_high_cycles : lat;
                        if (r < 256) rdy[r] = T + l;
                    }
                }
                for (int b = 0; b < 8; b++)
                    if (wrp >> b & 1) prdy[b] = T + hw->timing.predicate_cycles;
            } else if (s2_has_dst(op) && dst < 255) {
                /* Grouped shuffles use a write scoreboard, not a fixed ALU latency. */
                const uint32_t* next = q + 1 < n ? a->w[i + q + 1] : NULL;
                int grouped = s2f(w, 0, 16) == 0x7f89 && s2f(w, 110, 113) < 6 &&
                              (s2f(w, 113, 116) == 0 || (next && s2f(next, 0, 16) == 0x7f89 &&
                                                        s2f(next, 113, 116) == 0));
                rdy[dst] = T + (grouped ? 0 : hw->timing.alu_cycles);
            }
        }
        int exit = T + (int)s2f(a->w[j - 1], 105, 109);
        for (int r = 0; r < 256; r++) if (rdy[r] > exit) rejected = 1;
        for (int p = 0; p < 8; p++) if (prdy[p] > exit) rejected = 1;
        if (rejected)
            for (unsigned q = i; q < j; q++)
                nv_set_field(a->w[q], 105, 109, pinned[q] >> 4);
        if (rejected && !has_imma) retime_loaded_dots(a, i, j);
        i = j;
    }
    if (has_imma) prefetch_quant_vectors(a, pinned);
}

static unsigned s2_weight_base(const uint32_t w[][4], unsigned n, const uint64_t wr[][4]) {
    unsigned pairs = 0, wide = 0, shared = 0, base = n, addr = NV_RZ;
    for (unsigned k = 0; k < n; k++) {
        unsigned op = s2f(w[k], 0, 16), mt = s2f(w[k], 73, 76);
        if (pairs && (wr[k][addr >> 6] & (1ull << (addr & 63)))) return n;
        if (op == 0x7984) {
            if (mt != NV_MT_B64) return n;
            shared++;
        }
        if (op != 0x7981) continue;
        if (mt == NV_MT_B128) { wide++; continue; }
        if (mt != NV_MT_B64) return n;
        unsigned r = s2f(w[k], 24, 32);
        if (!pairs) {
            addr = r;
            unsigned q = k;
            while (q && !(wr[q - 1][r >> 6] & (1ull << (r & 63)))) q--;
            if (!q || s2f(w[q - 1], 0, 16) != 0x7625 || s2f(w[q - 1], 16, 24) != r) return n;
            base = q - 1;
        } else if (r != addr) return n;
        pairs++;
    }
    return pairs == 8 && wide == 2 && shared == 1 ? base : n;
}

static int order_fragment_pairs(const nv_asm* a, const unsigned char* pinned, unsigned end,
                                unsigned n, unsigned order[], const uint64_t rd[][4], const uint64_t wr[][4]) {
    unsigned dots = 0;
    for (unsigned k = end; ; k++) {
        if (k == a->n || pinned[k] || s2cf(s2f(a->w[k], 0, 9))) return 0;
        unsigned op = s2f(a->w[k], 0, 16);
        if (op == 0x7237 && (++dots > 2 || s2f(a->w[k], 72, 88) != 0x404c ||
                            s2f(a->w[k], 64, 72) != NV_RZ)) return 0;
        if (s2f(a->w[k], 0, 9) != 0x181) continue;
        if (dots != 2 || op != 0x7981 || s2f(a->w[k], 73, 76) != NV_MT_B64) return 0;
        break;
    }
    unsigned first = n, pairs = 0, wide = 0, shared = 0, addr = NV_RZ;
    for (unsigned k = 0; k < n; k++) {
        const uint32_t* w = a->w[end - n + order[k]];
        if (s2class(s2f(w, 0, 9)) != 2) continue;
        unsigned op = s2f(w, 0, 16), mt = s2f(w, 73, 76);
        if (op == 0x7984 && mt == NV_MT_B64) shared++;
        else if (op == 0x7981 && mt == NV_MT_B128) wide++;
        else if (op == 0x7981 && mt == NV_MT_B64) {
            if (wide || shared || s2f(w, 16, 24) > 253 || !s2f(w, 90, 91) ||
                s2f(w, 77, 81) != NV_ORD_WEAK || s2f(w, 81, 84) != NV_PT) return 0;
            if (!pairs) { first = k; addr = s2f(w, 24, 32); }
            const uint32_t* start = a->w[end - n + order[first]];
            if (k != first + pairs || s2f(w, 24, 40) != s2f(start, 24, 40) || w[2] != start[2]) return 0;
            pairs++;
        } else return 0;
    }
    if (pairs != 6 || wide != 2 || shared != 1 || addr > 253) return 0;
    unsigned rank[6], local = 0;
    for (unsigned r = 0; r < pairs; r++) {
        unsigned idx = order[first + r];
        rank[r] = n;
        for (unsigned k = first; k < n && rank[r] == n; k++) {
            unsigned q = order[k];
            for (int t = 0; t < 4; t++) {
                if (!((rd[q][t] | (q == idx ? 0 : wr[q][t])) & wr[idx][t])) continue;
                if (k < first + pairs) return 0;
                rank[r] = k;
            }
        }
        if (rank[r] != n) local++;
    }
    if (local != 4) return 0;
    for (unsigned r = 1; r < pairs; r++) {
        unsigned k = r, use = rank[r], idx = order[first + r];
        while (k && rank[k - 1] > use) {
            rank[k] = rank[k - 1];
            order[first + k] = order[first + k - 1];
            k--;
        }
        rank[k] = use;
        order[first + k] = idx;
    }
    return 1;
}

void nv_schedule_runs(nv_asm* a) {
    const struct nv_hw_profile *hw = nv_hw_ga10b();
    const unsigned run = hw->policy.run_slots;
    unsigned char pinned[NV_ASM_MAX_INSTR];
    memset(pinned, 0, a->n);
    for (unsigned i = 0; i < a->npatch; i++)
        if (a->patch[i].instr < a->n) pinned[a->patch[i].instr] = 1;
    for (unsigned i = 0; i < a->nlabel; i++)
        if (a->label_at[i] >= 0 && (unsigned)(a->label_at[i] / 4) < a->n)
            pinned[a->label_at[i] / 4] = 1;
    unsigned i = 0;
    int chunk = 0;
    while (i < a->n) {
        if (pinned[i] || s2class(s2f(a->w[i], 0, 9)) < 0) {
            chunk = 0; i++; continue;
        }
        unsigned j = i;
        while (j < a->n && j - i < run && !pinned[j] &&
               s2class(s2f(a->w[j], 0, 9)) >= 0) j++;
        unsigned n = j - i;
        unsigned entry_wait = chunk ? s2f(a->w[i], 116, 122) : 0u;
        if (!chunk && i > 0) {
            unsigned pw = s2f(a->w[i - 1], 110, 113);
            unsigned pr = s2f(a->w[i - 1], 113, 116);
            if (pw == 5 || pr == 5) entry_wait = 0x20u;
        }
        if (n < 3) { chunk = 0; i = j; continue; }
        uint64_t rd[NV_GA10B_SCHEDULE_RUN_SLOTS][4], wr[NV_GA10B_SCHEDULE_RUN_SLOTS][4];
        unsigned rdp[NV_GA10B_SCHEDULE_RUN_SLOTS], wrp[NV_GA10B_SCHEDULE_RUN_SLOTS];
        int cls[NV_GA10B_SCHEDULE_RUN_SLOTS];
        for (unsigned k = 0; k < n; k++) {
            s2sets(a->w[i + k], rd[k], wr[k], &rdp[k], &wrp[k]);
            cls[k] = s2class(s2f(a->w[i + k], 0, 9));
        }
        unsigned weight = n;
        if (j < a->n && !pinned[j] && s2f(a->w[j], 0, 16) == 0x7237 &&
            s2f(a->w[j], 72, 88) == 0x7844 && s2f(a->w[j], 105, 109) == 8)
            weight = s2_weight_base(a->w + i, n, wr);
        unsigned char done[NV_GA10B_SCHEDULE_RUN_SLOTS]; memset(done, 0, n);
        unsigned order[NV_GA10B_SCHEDULE_RUN_SLOTS], no = 0;
        while (no < n) {
            int best = -1; long bestscore = LONG_MIN;
            for (unsigned k = 0; k < n; k++) {
                if (done[k]) continue;
                int ok = 1;
                for (unsigned m = 0; m < k && ok; m++) {
                    if (done[m]) continue;
                    for (int t = 0; t < 4; t++)
                        if ((wr[m][t] & rd[k][t]) || (rd[m][t] & wr[k][t]) ||
                            (wr[m][t] & wr[k][t]))
                            ok = 0;
                    if ((wrp[m] & rdp[k]) || (rdp[m] & wrp[k]) ||
                        (wrp[m] & wrp[k])) ok = 0;
                }
                if (ok) {
                    for (unsigned q = 0; q < no && ok; q++) {
                        unsigned p = order[q];
                        if (cls[p] == 2 && no - q < hw->timing.lsu_address_slots) {
                            for (int t = 0; t < 4; t++)
                                if (wr[k][t] & rd[p][t]) ok = 0;
                        }
                        /* predicate reach exceeds its 13-cycle stall */
                        if (cls[p] == 1 && no - q < hw->timing.predicate_guard_slots &&
                            ((rdp[k] | wrp[k]) & wrp[p])) ok = 0;
                    }
                }
                if (!ok) continue;
                long score = 0;
                /* A load's latency is ~400 cycles, not the 6 of an ALU op, so
                 * its consumer must be pushed much further away: within 6 slots
                 * the penalty window never spans the load shadow, and the
                 * scheduler fills the gap with nothing useful.  Widen the
                 * window for load producers only. */
                for (unsigned q = no; q-- > 0; ) {
                    unsigned p = order[q];
                    unsigned dist = no - q;
                    unsigned win = cls[p] == 2 ?
                        nv_hw_load_shadow_slots(hw, s2f(a->w[i + p], 0, 9) == 0x184) :
                        hw->timing.alu_cycles;
                    if (dist > win) break;
                    long pen = hw->policy.dependency_penalty * (long)(win + 1 - dist);
                    for (int t = 0; t < 4; t++)
                        if (rd[k][t] & wr[p][t]) score -= pen;
                    if (rdp[k] & wrp[p]) score -= pen;
                }
                /* start memory as early as possible: with per-load
                 * scoreboards a batched run of loads overlaps */
                if (cls[k] == 2) score += hw->policy.load_priority;
                if (k == weight) score += hw->policy.weight_priority;
                score -= (long)k;
                if (score > bestscore) { bestscore = score; best = (int)k; }
            }
            if (best < 0) break;
            done[best] = 1;
            order[no++] = (unsigned)best;
        }
        if (no == n) {
            int group = weight < n ? S2_U4 : S2_DEFAULT;
            if (!chunk && n < run && j < a->n && s2f(a->w[j], 0, 16) == 0x7237 &&
                s2f(a->w[j], 72, 88) == 0x404c && s2f(a->w[j], 64, 72) == NV_RZ &&
                order_fragment_pairs(a, pinned, j, n, order, rd, wr)) group = S2_U8;
            uint32_t tmp[NV_GA10B_SCHEDULE_RUN_SLOTS][4];
            for (unsigned k = 0; k < n; k++)
                memcpy(tmp[k], a->w[i + order[k]], 16);
            /* Rejected schedules must leave original order and controls intact. */
            for (unsigned k = 0; k < n; k++) {
                cls[k] = s2class(s2f(tmp[k], 0, 9));
                s2sets(tmp[k], rd[k], wr[k], &rdp[k], &wrp[k]);
            }
            int valid = 1;
            uint64_t brd[4], bwr[4];
            unsigned brdp, bwrp;
            /* Stalls and entry waits do not replace slot-counted guards.
             * Check the previous (possibly rejected) chunk's actual tail. */
            for (unsigned d = 1; chunk && d < hw->timing.lsu_address_slots && valid; d++) {
                int bc = s2class(s2f(a->w[i - d], 0, 9));
                s2sets(a->w[i - d], brd, bwr, &brdp, &bwrp);
                for (unsigned k = 0; k < n && d + k < hw->timing.lsu_address_slots; k++) {
                    if (bc == 2)
                        for (int t = 0; t < 4; t++)
                            if (wr[k][t] & brd[t]) valid = 0;
                    if (bc == 1 && d + k < hw->timing.predicate_guard_slots &&
                        ((rdp[k] | wrp[k]) & bwrp)) valid = 0;
                }
            }
            /* Also protect the original successor prefix: if its candidate
             * fails or is too short, that prefix remains in place. */
            for (unsigned k = 0; n == run && k + 1 < hw->timing.lsu_address_slots && j + k < a->n && valid; k++) {
                if (pinned[j + k] || s2class(s2f(a->w[j + k], 0, 9)) < 0) break;
                s2sets(a->w[j + k], brd, bwr, &brdp, &bwrp);
                for (unsigned d = 1; d + k < hw->timing.lsu_address_slots; d++) {
                    unsigned p = n - d;
                    if (cls[p] == 2)
                        for (int t = 0; t < 4; t++)
                            if (bwr[t] & rd[p][t]) valid = 0;
                    if (cls[p] == 1 && d + k < hw->timing.predicate_guard_slots &&
                        ((brdp | bwrp) & wrp[p])) valid = 0;
                }
            }
            if (j < a->n) {
                unsigned guard = s2f(a->w[j], 12, 15);
                for (unsigned d = 1; guard < 7 && d < hw->timing.predicate_guard_slots && d <= n; d++)
                    if (wrp[n - d] & (1u << guard)) valid = 0;
            }
            if (valid) {
                unsigned outmask = s2retime(tmp, cls, n, rd, wr, rdp, wrp,
                                            entry_wait, group, &valid);
                if (valid) {
                    for (unsigned k = 0; k < n; k++)
                        memcpy(a->w[i + k], tmp[k], 16);
                    /* Let sched_scoreboards track the IMMA input and output windows instead of draining unrelated loads. */
                    if (j < a->n && !pinned[j] && s2f(a->w[j], 0, 12) == 0x237 &&
                        s2f(a->w[j], 12, 16) == NV_PT)
                        outmask = 0;
                    if (j < a->n && outmask) {
                        unsigned wt = s2f(a->w[j], 116, 122);
                        nv_set_field(a->w[j], 116, 122, wt | outmask);
                    }
                }
            }
        }
        chunk = n == run;
        i = j;
    }
}



static int imma_slot_alu(const uint32_t* w, unsigned* dst, unsigned src[3], unsigned* ns) {
    unsigned op = (unsigned)nv_get_field(w, 0, 9);
    unsigned form = (unsigned)nv_get_field(w, 9, 12);
    if ((form != 1 && form != 4) || nv_get_field(w, 12, 16) != NV_PT ||
        nv_get_field(w, 110, 113) != 7 || nv_get_field(w, 113, 116) != 7 ||
        nv_get_field(w, 122, 126) != 0)
        return 0;
    *dst = (unsigned)nv_get_field(w, 16, 24);
    if (*dst == NV_RZ) return 0;
    *ns = 0;
    if (op == 0x002) {
        if (nv_get_field(w, 72, 76) != 15) return 0;
    } else if (op == 0x012 || op == 0x019) {
        if (op == 0x012 && (nv_get_field(w, 81, 84) != NV_PT ||
                            nv_get_field(w, 87, 90) != NV_PT))
            return 0;
        if (op == 0x019 && nv_get_field(w, 73, 75) < 2) return 0;
        src[(*ns)++] = (unsigned)nv_get_field(w, 24, 32);
        src[(*ns)++] = (unsigned)nv_get_field(w, 64, 72);
    } else {
        return 0;
    }
    if (form == 1) src[(*ns)++] = (unsigned)nv_get_field(w, 32, 40);
    return 1;
}

static int imma_slot_lsu_hold(const uint32_t* w, unsigned dst) {
    unsigned op = (unsigned)nv_get_field(w, 0, 9);
    int global = op == 0x181 || op == 0x186;
    int store = op == 0x186 || op == 0x187;
    if (!global && op != 0x184 && op != 0x187) return 0;
    unsigned addr = (unsigned)nv_get_field(w, 24, 32);
    if (dst == addr || (global && nv_get_field(w, 90, 91) && dst == addr + 1))
        return 1;
    if (store) {
        unsigned data = (unsigned)nv_get_field(w, 32, 40);
        unsigned mt = (unsigned)nv_get_field(w, 73, 76);
        unsigned width = mt == 6 ? 4 : mt == 5 ? 2 : 1;
        if (dst >= data && dst < data + width) return 1;
    }
    return 0;
}

static int op_reads_regs(const uint32_t* w, unsigned d, unsigned n) {
    uint64_t rd[4], wr[4];
    unsigned rdp, wrp;
    s2sets(w, rd, wr, &rdp, &wrp);
    for (unsigned t = 0; t < n && d + t < 255; t++)
        if (rd[(d + t) >> 6] & (1ull << ((d + t) & 63)))
            return 1;
    return 0;
}

/* GA10B IMMA result needs a long fixed latency before a consumer reads it;
 * the emitter's five delay-15 NOPs cover 82 cycles, but moving ALU work into
 * the shadow and collapsing the old stalls must not bring a D consumer below
 * this floor. */
#define IMMA_D_MIN_LAT (nv_hw_ga10b()->timing.imma_cycles)

static unsigned fill_load_slots(nv_asm* a, const uint8_t* blocked);

static int shift_ready(const nv_asm* a, const uint8_t* blocked, unsigned i, unsigned dst) {
    /* The moved SHF no longer carries its wait; only outstanding address reads are safe. */
    for (unsigned t = i - 3; t < i; t++) {
        unsigned op = s2f(a->w[t], 0, 9);
        if (s2f(a->w[t], 105, 109) < 6 ||
            (op != 0x181 && op != 0x010 && op != 0x012 && op != 0x024)) return 0;
    }
    unsigned elapsed = 0, waited = 0;
    for (unsigned t = i; t--;) {
        const uint32_t* w = a->w[t];
        if (blocked[t]) return 0;
        unsigned wr = s2f(w, 110, 113), rd = s2f(w, 113, 116);
        if (wr != 7 && !(waited & (1u << wr))) return 0;
        if (rd != 7 && !(waited & (1u << rd)) &&
            (s2f(w, 0, 16) != 0x7981 || imma_slot_lsu_hold(w, dst))) return 0;
        elapsed += s2f(w, 105, 109);
        if (s2f(w, 0, 9) == 0x037 && elapsed < IMMA_D_MIN_LAT) return 0;
        waited |= s2f(w, 116, 122);
        if (elapsed >= IMMA_D_MIN_LAT && (waited & 0x21) == 0x21) return 1;
    }
    return 0;
}

unsigned nv_fill_imma_slots(nv_asm* a) {
    if (a->n < 7) return 0;
    uint8_t* blocked = calloc(a->n, 1);
    if (!blocked) return 0;
    for (unsigned i = 0; i < a->nlabel; i++)
        if (a->label_at[i] >= 0 && (unsigned)a->label_at[i] / 4 < a->n)
            blocked[(unsigned)a->label_at[i] / 4] = 1;
    for (unsigned i = 0; i < a->npatch; i++)
        if (a->patch[i].instr < a->n) blocked[a->patch[i].instr] = 1;
    unsigned moved = 0;
    for (unsigned k = 0; k + 6 < a->n; k++) {
        uint32_t* mma = a->w[k];
        unsigned size = (unsigned)nv_get_field(mma, 75, 76) |
                        ((unsigned)nv_get_field(mma, 85, 87) << 1);
        unsigned fa = (unsigned)nv_get_field(mma, 76, 78) |
                     ((unsigned)nv_get_field(mma, 83, 84) << 2);
        unsigned fb = (unsigned)nv_get_field(mma, 78, 80) |
                     ((unsigned)nv_get_field(mma, 84, 85) << 2);
        if (nv_get_field(mma, 0, 12) != 0x237 || size != NV_IMMA_16832 ||
            fa != NV_IMMA_U8 || fb != NV_IMMA_S8 ||
            nv_get_field(mma, 64, 72) != NV_RZ || nv_get_field(mma, 12, 16) != NV_PT ||
            nv_get_field(mma, 105, 109) != 7)
            continue;
        unsigned wait = 0;
        int valid = 1;
        for (unsigned j = 1; j <= 5; j++) {
            uint32_t* w = a->w[k + j];
            if (blocked[k + j] || nv_get_field(w, 0, 12) != 0x918 ||
                nv_get_field(w, 12, 16) != NV_PT || nv_get_field(w, 105, 109) != 15 ||
                nv_get_field(w, 110, 113) != 7 || nv_get_field(w, 113, 116) != 7) {
                valid = 0;
                break;
            }
            wait |= (unsigned)nv_get_field(w, 116, 122);
        }
        if (!valid) continue;
        uint8_t forbidden[256] = {0};
        uint8_t imma_src[256] = {0};
        {
            unsigned ra = (unsigned)nv_get_field(mma, 24, 32);
            unsigned rb = (unsigned)nv_get_field(mma, 32, 40);
            if (ra > 251 || rb > 253) { valid = 0; }
            else {
                for (unsigned t = 0; t < 4; t++) imma_src[ra + t] = 1;
                for (unsigned t = 0; t < 2; t++) imma_src[rb + t] = 1;
            }
        }
        if (!valid) continue;
        unsigned elapsed = 7;
        for (unsigned j = k;;) {
            if (nv_get_field(a->w[j], 0, 12) == 0x237) {
                unsigned d = (unsigned)nv_get_field(a->w[j], 16, 24);
                if (d > 251) { valid = 0; break; }
                for (unsigned t = 0; t < 4; t++) forbidden[d + t] = 1;
            }
            if (j == 0) break;
            j--;
            elapsed += (unsigned)nv_get_field(a->w[j], 105, 109);
            if (elapsed >= nv_hw_ga10b()->timing.imma_cycles) break;
        }
        if (!valid) continue;
        unsigned count = 0;
        for (; count < 5 && k + 6 + count < a->n; count++) {
            unsigned dst, src[3], ns;
            uint32_t* w = a->w[k + 6 + count];
            if (blocked[k + 6 + count] || !imma_slot_alu(w, &dst, src, &ns) ||
                forbidden[dst] || imma_src[dst])
                break;
            for (unsigned t = 0; t < ns; t++)
                if (forbidden[src[t]]) valid = 0;
            unsigned at = k + 1 + count;
            for (unsigned j = at > 7 ? at - 7 : 0; j < at; j++)
                if (imma_slot_lsu_hold(a->w[j], dst)) valid = 0;
            if (!valid) break;
            wait |= (unsigned)nv_get_field(w, 116, 122);
        }
        if (count) {
            unsigned cur_d = (unsigned)nv_get_field(mma, 16, 24);
            unsigned origD = 0;
            for (unsigned j = 0; j < count; j++)
                origD += (unsigned)nv_get_field(a->w[k + 6 + j], 105, 109);
            unsigned save = origD > count ? origD - count : 0;
            if (save > 0 && cur_d <= 251) {
                unsigned d0 = ~0u, dcyc = 0;
                unsigned lim = k + 6 + count + 64;
                if (lim > a->n) lim = a->n;
                for (unsigned p = k; p < lim; p++) {
                    if (p >= k + 6 + count && op_reads_regs(a->w[p], cur_d, 4)) {
                        d0 = dcyc;
                        break;
                    }
                    dcyc += (unsigned)nv_get_field(a->w[p], 105, 109);
                }
                if (d0 != ~0u) {
                    unsigned maxsave = d0 > IMMA_D_MIN_LAT ? d0 - IMMA_D_MIN_LAT : 0;
                    if (save > maxsave) save = maxsave;
                }
            }
            if (save > 0) {
                unsigned total = origD - save;
                unsigned rem = total - count;
                for (unsigned j = 0; j < count; j++) {
                    uint32_t w[4];
                    memcpy(w, a->w[k + 6 + j], sizeof(w));
                    unsigned original_wait = (unsigned)nv_get_field(w, 116, 122);
                    nv_set_field(w, 105, 109, 15);
                    nv_set_field(w, 116, 122, wait);
                    memcpy(a->w[k + 1 + j], w, sizeof(w));
                    unsigned add = rem > 14 ? 14 : rem;
                    rem -= add;
                    nv_ctrl c = nv_ctrl_none();
                    c.delay = (unsigned char)(1 + add); c.yld = 1; c.wt_mask = original_wait;
                    nv_nop(a->w[k + 6 + j], c);
                }
                moved += count;
                k += 5 + count;
            }
        }
    }
    moved += fill_load_slots(a, blocked);
    free(blocked);
    return moved;
}

static unsigned fill_load_slots(nv_asm* a, const uint8_t* blocked) {
    unsigned moved = 0, pending = 0;
    for (unsigned i = 1; i + 2 < a->n; i++) {
        const uint32_t* prev = a->w[i - 1];
        pending &= ~s2f(prev, 116, 122);
        for (unsigned bit = 110; bit <= 113; bit += 3) {
            unsigned bar = s2f(prev, bit, bit + 3);
            if (bar != 7) pending |= 1u << bar;
        }
        if (i < 7 || (pending & ~1u)) continue;
        uint32_t* w = a->w[i];
        if (s2f(w, 0, 16) != 0x7625 || s2f(a->w[i + 1], 0, 16) != 0x7981 ||
            s2f(w, 16, 24) != s2f(a->w[i + 1], 24, 32))
            continue;
        int reuse = s2f(w, 116, 117) && s2f(a->w[i - 7], 0, 16) == 0x7981 &&
                    s2f(a->w[i - 7], 24, 32) == s2f(w, 16, 24);
        int batch = s2f(a->w[i + 1], 116, 117) && s2f(a->w[i - 3], 0, 16) == 0x7981;
        if (!reuse && !batch) continue;
        for (unsigned j = i; j <= i + 32 && j + 2 < a->n; j++) {
            uint32_t *p = a->w[j], *q = a->w[j + 1];
            unsigned op = s2f(p, 0, 16);
            if (blocked[j] || (op != 0x7625 && op != 0x7981 && op != 0x7210 && op != 0x7810 &&
                               op != 0x7219 && op != 0x7819 && op != 0x7824 && op != 0x7812))
                break;
            if (j < i + 3 || op != 0x7219 || s2f(p, 64, 72) != 255 || s2f(p, 72, 84) != 14 ||
                s2f(q, 0, 16) != 0x7819 || s2f(q, 24, 32) != 255 || s2f(q, 64, 72) != s2f(p, 16, 24) ||
                blocked[j + 1] || s2f(p, 110, 116) != 63 || s2f(q, 110, 126) != 63 || s2f(p, 122, 126) ||
                (s2f(p, 116, 122) & ~32u) || s2f(p, 105, 109) != 6)
                continue;
            unsigned tmp = s2f(p, 16, 24), d = s2f(q, 16, 24);
            if (tmp == d || tmp == NV_RZ || d == NV_RZ || q[1] != 24 || s2f(q, 72, 84) != 0x11c ||
                !shift_ready(a, blocked, i, d))
                continue;
            int ok = 1, killed = 0;
            for (unsigned t = i; t < j; t++) {
                uint64_t rd[4], wr[4];
                unsigned rp, wp;
                s2sets(a->w[t], rd, wr, &rp, &wp);
                if ((rd[d / 64] | wr[d / 64]) & (1ull << (d % 64))) ok = 0;
                for (int bit = 24; bit <= 32; bit += 8) {
                    unsigned g = s2f(p, bit, bit + 8);
                    if (wr[g / 64] & (1ull << (g % 64))) ok = 0;
                }
            }
            if (!ok) continue;
            /* Reuse the final destination only if the old temporary dies before its next read. */
            for (unsigned t = j + 2; t < a->n && t <= j + 10; t++) {
                unsigned u = s2f(a->w[t], 0, 16);
                if (blocked[t] ||
                    (u != 0x7219 && u != 0x7819 && u != 0x7224 && u != 0x7810 && u != 0x7981))
                    break;
                if (op_reads_regs(a->w[t], tmp, 1)) break;
                if (s2f(a->w[t], 16, 24) == tmp) {
                    killed = 1;
                    break;
                }
            }
            if (!killed) continue;
            uint32_t v[4];
            memcpy(v, p, sizeof v);
            nv_set_field(v, 16, 24, d);
            nv_set_field(v, 105, 109, 1);
            nv_set_field(v, 116, 122, 0);
            nv_set_field(q, 64, 72, d);
            nv_set_field(q, 116, 122, s2f(p, 116, 122));
            memmove(a->w + i + 1, a->w + i, (j - i) * sizeof v);
            memcpy(a->w[i], v, sizeof v);
            moved++;
            i++;
            break;
        }
    }
    return moved;
}

/* ---- assembler ---------------------------------------------------------- */
void nv_asm_init(nv_asm* a) {
    memset(a, 0, sizeof(*a));
    for (unsigned i = 0; i < NV_ASM_MAX_LABEL; i++) a->label_at[i] = -1;
}

unsigned nv_asm_emit(nv_asm* a, const uint32_t w[4]) {
    if (a->n >= NV_ASM_MAX_INSTR) {
        a->overflow = 1;
        return NV_ASM_MAX_INSTR - 1;
    }
    unsigned idx = a->n;
    memcpy(a->w[idx], w, 16);
    a->n++;
    return idx;
}

int nv_asm_label(nv_asm* a) {
    if (a->nlabel >= NV_ASM_MAX_LABEL) {
        a->overflow = 1;
        return NV_ASM_MAX_LABEL - 1;
    }
    return (int)a->nlabel++;
}

void nv_asm_bind(nv_asm* a, int label) {
    if (label < 0 || label >= NV_ASM_MAX_LABEL) {
        a->overflow = 1;
        return;
    }
    a->label_at[label] = (int)(a->n * 4);
}

static void asm_branch(nv_asm* a, int label, nv_pred cond, nv_ctrl c,
                       int kind, uint8_t bar) {
    uint32_t w[4];
    if (kind == 0) nv_bra(w, 0, cond, c);
    else if (kind == 1) nv_break(w, bar, 0, cond, c);
    else nv_bssy(w, bar, 0, cond, c);
    unsigned idx = nv_asm_emit(a, w);
    if (a->npatch >= NV_ASM_MAX_PATCH) {
        a->overflow = 1;
        return;
    }
    a->patch[a->npatch].instr = idx;
    a->patch[a->npatch].lo = 34;
    a->patch[a->npatch].hi = (kind == 0) ? 82 : 64;
    a->patch[a->npatch].label = label;
    a->npatch++;
}

void nv_asm_bra(nv_asm* a, int label, nv_pred cond, nv_ctrl c) {
    asm_branch(a, label, cond, c, 0, 0);
}
void nv_asm_break(nv_asm* a, uint8_t bar, int label, nv_pred cond, nv_ctrl c) {
    asm_branch(a, label, cond, c, 1, bar);
}
void nv_asm_bssy(nv_asm* a, uint8_t bar, int label, nv_pred cond, nv_ctrl c) {
    asm_branch(a, label, cond, c, 2, bar);
}

int nv_asm_finish(nv_asm* a) {
    a->bad_label = -1;
    if (a->overflow)
        return -1;
    for (unsigned i = 0; i < a->npatch; i++) {
        int label = a->patch[i].label;
        if (label < 0 || label >= (int)a->nlabel || a->label_at[label] < 0) {
            a->bad_label = label;
            a->bad_instr = a->patch[i].instr;
            return -1;
        }
        int ip = (int)(a->patch[i].instr * 4);
        int target = a->label_at[label];
        int64_t rel = (int64_t)target - ip - 4;
        nv_set_field(a->w[a->patch[i].instr], a->patch[i].lo, a->patch[i].hi,
                     (uint64_t)rel);
    }
    return 0;
}