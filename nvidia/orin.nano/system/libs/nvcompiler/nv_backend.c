/*
 * nv_backend.c - NIR -> sm_87 SASS compiler core for the GA10B back end.
 *
 * Lowers the linked compute NIR the shared frontend produced and emits sm_87
 * SASS through the nv_sass encoder + assembler.  Mirrors the role of Mesa NAK's
 * from_nir.rs + assign_regs.rs + calc_instr_deps.rs, restricted to the compute
 * subset portablegl uses (no graphics pipeline).
 *
 *   - lowering: ALU/phi/load_const are scalarized, so every value is a run of
 *     32-bit components and every ALU op is scalar; constants are operands.
 *   - registers: linear scan over the structured emission order.  The hardware
 *     owns the top two GPRs of the declared count, so R0..R252 are usable and
 *     the kernel declares (highest used + 1) + 2.
 *   - scheduling: serial, as NAK's assign_deps_serial: every instruction waits
 *     for its predecessor's write (scoreboard 0) and read (scoreboard 1).
 *   - control flow: every if/loop is a BCLEAR+BSSY ... BSYNC scope; break and
 *     continue leave through each enclosing BSYNC (nak_nir_lower_cf).
 *
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"

#include "nv_sass.h"
#include "nv_backend.h"

/* ---- compiler options for sm_87 ----------------------------------------- */
static struct nir_shader_compiler_options s_options = {
    .lower_fpow = false,
    .lower_fdiv = false,
    .lower_fmod = true,
    .lower_fsqrt = true,
    .lower_bitops = true,
    .lower_pack_64_2x32 = true,
    .lower_extract_word = true,
    .lower_insert_word = true,
    .has_fused_comp_and_csel = true,
    .has_tanh = true,
    .has_imul24 = true,
    .has_isub = true,
    /* Partial unrolling of a runtime-bound loop emits one nested guard-if per
     * unrolled iteration (plus a residual loop); each if consumes a BSSY/BSYNC
     * barrier register and GA10B has only 16.  Keep the unroll factor small so
     * an unrolled cascade plus real nesting stays within the barrier budget. */
    .max_unroll_iterations = 4,
    /* Exact-trip-count loops whose body is straight-line indirect loads unroll
     * fully so the loads can issue back-to-back; GA10B needs many outstanding
     * LDGs to reach DRAM bandwidth.  The default 4 with LOOP_UNROLL_LIMIT 26
     * caps the cost at 104 and rejects the ~800-cost 32-trip inner loop. */
    .max_unroll_iterations_aggressive = 64,
};

const struct nir_shader_compiler_options *nv_be_nir_options(void) {
    return &s_options;
}

/* ---- context ------------------------------------------------------------ */
#define NV_GPR_LIMIT   253   /* R0..R252: the top two declared GPRs are the hardware's */
#define NV_NUM_SCRATCH 4     /* R0..R3: per-instruction temporaries */
/* R4 holds the constant 1 for the whole kernel: ssbo_addr_pair widens a
 * 32-bit byte offset with IMAD.WIDE off*1+base, and without a pinned 1 it
 * pays two MOVs per memory access. */
#define NV_ONE_REG     NV_NUM_SCRATCH
#define NV_MAX_SCOPE   16    /* B0..B15 */
/* Every .E global access names a uniform register that must hold
 * c[0x0][0x118] (zero at launch), exactly as nvcc emits it: GA10B faults with
 * INVALID_ADDR_SPACE when a buffer address is placed there instead. */
#define NV_GLOBAL_UR       4
#define NV_CB0_GLOBAL_BASE 0x118

typedef struct {
    uint8_t is_const;
    uint8_t neg, abs;   /* float source modifiers of a folded fneg / fabs */
    uint32_t imm;
    int reg;
} opnd;

/* nv_ctx.fold[]: this fneg / fabs has no register, its users apply it as a
 * source modifier on its operand */
#define FOLD_NEG 1
#define FOLD_ABS 2

typedef struct {
    uint32_t start, end;
    uint32_t def;
    uint8_t ncomp;
    uint8_t align;         /* IMMA writes D in place: needs a 4-aligned run */
    int grp;               /* IMMA A-fragment group, -1 if none */
    int slot;
} interval;

typedef struct {
    int merge;       /* label of this scope's BSYNC */
    int resume;      /* BSSY destination after this scope's BSYNC */
    int escapes;     /* break/continue paths that leave through this merge */
    int targeted;    /* an escaping path lands here: reset the escape register */
    int is_loop;     /* single-scope loop: continue lanes redirect to head */
    int head;        /* loop head label (continue target) */
} nv_scope;

/* esc_reg high bit marks a continue escape (redirect to loop head at the loop
 * scope); the low bits carry the target scope depth. */
#define NV_CONT_FLAG 0x80000000u

typedef struct {
    nir_function_impl* impl;
    nv_asm* out;
    char log[256];
    int failed;

    /* emission-order numbering */
    uint32_t pos;
    uint32_t* block_end;
    uint32_t* loop_start;
    uint32_t* loop_end;
    unsigned nloops, loop_iter;
    unsigned loop_stack[NV_MAX_SCOPE];
    int loop_sp;

    /* registers */
    interval* iv;
    int* def_reg;
    uint8_t* fold;
    unsigned ndefs;
    uint8_t used[256];
    int first_alloc;
    int* grp_leader;       /* def -> group leader def, -1 */
    int* grp_slot;
    uint8_t* mov_alias;    /* def is a rename of a live vector component */
    int imma_win;      /* reserved IMMA fragment window, -1 if none */
    int max_reg;     /* highest GPR index used + 1 */
    int esc_reg;     /* escape depth register, -1 when there are no jumps */
    int ntmp;
    /* Predicate register in use.  A value-select holds its predicate across
     * both arms, so nested selects/comparisons must not reuse it: GA10B has
     * P0..P6 and the arms are branch-free, so nesting depth indexes them. */
    int pred_depth;
    /* Mask register whose comparison predicate is still live in pred_cache_p.
     * Cleared by every emission, so a hit means nothing has intervened. */
    int pred_cache_reg;
    int pred_cache_p;
    /* Pn currently holds this def's comparison result, or -1.  Unlike the
     * single-slot cache this survives intervening ALU, so a select reuses the
     * predicate instead of re-deriving it from the mask. */
    int pred_def[8];
    int alu_def;
    uint8_t* peel_dead;    /* def index -> offset add consumed by the LDG imm */
    int store_guard;         /* >=0: predicate shared/global stores (nvcc form) */

    /* control flow */
    nv_scope scope[NV_MAX_SCOPE];
    int nscope;
    int loop_scope[NV_MAX_SCOPE];
    int loop_head[NV_MAX_SCOPE];   /* head label of each open loop (continue target) */
    int loop_uniform[NV_MAX_SCOPE];/* warp-uniform loop: plain BRA, no BSSY/BSYNC */
    int nloop_scope;
    uint8_t ssbo_used[NV_MAX_SSBO];
    /* persistent SSBO base pairs above the RA range, so a load's 64-bit address
     * lives in a dedicated register instead of the scratch pair R0:R1 that the
     * next address computation overwrites */
    int bp_reg[8], bp_block[8];
    nir_def* bp_def[8];
    int bp_cap;               /* address-pair cache entries actually used */
    int bp_n, bp_rr;
    /* Persistent constants: a register-only use otherwise materialises the
     * immediate into scratch at every site.  These live above the RA range and
     * are written once in the entry prologue, so every path sees them defined. */
    int ddiv_base;            /* fp64 division temporaries, -1 until needed */
    int cc_base, cc_cap, ncc;
    uint32_t cc_imm[8];
    unsigned cc_slot[8];      /* prologue instruction to patch with the MOV */
    uint32_t cc_hot[32];      /* constants worth a register: >=3 uses */
    int ncc_hot;
} nv_ctx;

static void pred_clobber(nv_ctx* c, int p);
static void pred_forget_all(nv_ctx* c);

static void fail(nv_ctx* c, const char* fmt, ...) {
    if (c->failed)
        return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(c->log, sizeof(c->log), fmt, ap);
    va_end(ap);
    c->failed = 1;
}

/* ---- scheduling control ------------------------------------------------- */
/* Dependency-tracked scoreboard on B0: memory ops (LDG/STG/SHFL) signal B0
 * and raise mem_pending; the next ALU waits B0 then clears it.  ALU-after-ALU
 * uses a fixed delay with no barrier wait, so B0 is held only transiently
 * across a memory op, not permanently across the loop back-edge.
 * BSSY/BSYNC/branch always wait B0 so memory results retire.
 *
 * The delay is per class, measured on GA10B by lowering one class at a time
 * and running the full 96-case parity suite: ALU 6 is the floor (5 gives wrong
 * values, 4 destroys the context), predicates need 13.  A single blanket 15
 * for both cost ~45% of decode throughput, because the predicate latency was
 * being paid on every plain ALU op too. */
static int g_mem_pending;
static nv_ctrl ct_make(int has_dst, int has_src, int delay) {
    nv_ctrl k = nv_ctrl_none();
    (void)has_dst; (void)has_src;
    k.wt_mask = g_mem_pending ? 0x20 : 0;
    g_mem_pending = 0;
    k.delay = (uint8_t)delay;
    return k;
}
static nv_ctrl ct_alu(void)   { return ct_make(1, 1, 6); }
/* MUFU (EX2/LG2/RCP/RSQ/SQRT/SIN/COS) is a variable-latency unit like memory:
 * a fixed ALU delay lets the consumer read the destination before the result
 * lands, which silently yields the register's previous occupant. */
static nv_ctrl ct_mio(void) {
    nv_ctrl k = nv_ctrl_none();
    k.wt_mask = g_mem_pending ? 0x20 : 0;
    k.wr_bar = 5; k.rd_bar = 5; k.delay = 6;
    g_mem_pending = 1;
    return k;
}
static nv_ctrl ct_shfl(void) {
    nv_ctrl k = nv_ctrl_none();
    k.wt_mask = 0x20;
    k.wr_bar = 5; k.rd_bar = 5; k.delay = 2; k.yld = 1;
    g_mem_pending = 1;
    return k;
}
static nv_ctrl ct_pred(void)  { return ct_make(1, 1, 13); }
static nv_ctrl ct_nosrc(void) { return ct_make(1, 0, 6); }
static nv_ctrl ct_store(void) {
    nv_ctrl k = nv_ctrl_none();
    k.wt_mask = 0x20;
    k.rd_bar = 5; k.delay = 4;
    g_mem_pending = 1;
    return k;
}
static nv_ctrl ct_mem(void) {
    nv_ctrl k = nv_ctrl_none();
    /* A load must not wait on its own write scoreboard: B5 is a counter, so
     * back-to-back LDGs all increment it and the consumer's wait retires the
     * whole group.  Waiting here serialises one memory round trip per element.
     * rd_bar goes on B0 (free: convergence starts at B1) because the scratch
     * address pair is rewritten by the next load and the LSU must take the
     * address first; wr_bar (data, slow) and rd_bar (address read, fast) must
     * not share a counter. */
    k.wt_mask = 0;
    k.wr_bar = 5; k.rd_bar = 0; k.delay = 6;
    g_mem_pending = 1;
    return k;
}
static nv_ctrl ct_branch(void) {
    nv_ctrl k = nv_ctrl_none();
    k.wt_mask = 0x20;
    k.delay = 5; k.yld = 1;
    return k;
}
static nv_ctrl ct_sync(int delay) {
    nv_ctrl k = nv_ctrl_none();
    k.wt_mask = 0x20;
    k.delay = (uint8_t)delay; k.yld = 1;
    return k;
}

/* ---- operands ----------------------------------------------------------- */
static void emit(nv_ctx* c, const uint32_t w[4]) {
    c->pred_cache_reg = -1;
    nv_asm_emit(c->out, w);
}

static void e_mov(nv_ctx* c, int dst, nv_src s) {
    uint32_t w[4];
    nv_mov(w, (uint8_t)dst, s, ct_alu());
    emit(c, w);
}

/* GPRs a def occupies: an fp64 scalar is a pair, not one component */
static unsigned nreg_of(const nir_def* d) {
    nir_instr* instr = nir_def_instr(d);
    if (d->bit_size == 32 && d->num_components == 3 &&
        instr->type == nir_instr_type_intrinsic) {
        nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
        if (intr->intrinsic == nir_intrinsic_load_local_invocation_id ||
            intr->intrinsic == nir_intrinsic_load_workgroup_id) {
            unsigned mask = nir_def_components_read(d);
            if (mask)
                return 32u - (unsigned)__builtin_clz(mask);
        }
    }
    return d->bit_size == 64 ? 2u : d->num_components;
}

static bool def_const(nir_def* d, unsigned comp, uint32_t* v) {
    nir_instr* in = nir_def_instr(d);
    /* a 64-bit value cannot ride a 32-bit immediate: it must be materialised
     * into an aligned register pair like any other value */
    if (d->bit_size > 32)
        return false;
    if (in->type == nir_instr_type_load_const) {
        *v = nir_instr_as_load_const(in)->value[comp].u32;
        return true;
    }
    if (in->type == nir_instr_type_undef) {
        *v = 0;
        return true;
    }
    return false;
}

/* the zero accumulator often arrives as uint(zero_var): follow the widening
 * mov/cast chain so the C window can ride RZ like nvcc */
static bool zero_through_casts(nir_def* d, int depth) {
    if (depth > 8 || d == NULL) return false;
    uint32_t v;
    if (def_const(d, 0, &v)) return v == 0;
    nir_instr* in = nir_def_instr(d);
    if (in == NULL || in->type != nir_instr_type_alu) return false;
    nir_alu_instr* a = nir_instr_as_alu(in);
    if (a->def.num_components != 1) return false;
    switch (a->op) {
    case nir_op_mov: case nir_op_i2i32: case nir_op_u2u32:
    case nir_op_i2i16: case nir_op_u2u16:
        return a->src[0].swizzle[0] == 0 &&
               zero_through_casts(a->src[0].src.ssa, depth + 1);
    default:
        return false;
    }
}

static opnd get_opnd(nv_ctx* c, nir_def* d, unsigned comp) {
    opnd o;
    memset(&o, 0, sizeof(o));
    if (def_const(d, comp, &o.imm)) {
        o.is_const = 1;
        return o;
    }
    int r = d->index < c->ndefs ? c->def_reg[d->index] : -1;
    if (r < 0) {
        fail(c, "use of unallocated def %u", d->index);
        r = 0;
    }
    o.reg = r + (int)comp;
    return o;
}

static opnd alu_opnd(nv_ctx* c, nir_alu_instr* alu, unsigned i) {
    nir_def* d = alu->src[i].src.ssa;
    uint8_t f = d->index < c->ndefs ? c->fold[d->index] : 0;
    if (!f)
        return get_opnd(c, d, alu->src[i].swizzle[0]);
    nir_alu_instr* m = nir_instr_as_alu(nir_def_instr(d));
    opnd o = get_opnd(c, m->src[0].src.ssa, m->src[0].swizzle[0]);
    o.neg = f == FOLD_NEG;
    o.abs = f == FOLD_ABS;
    return o;
}

static int dst_reg(nv_ctx* c, nir_def* d) {
    int r = d->index < c->ndefs ? c->def_reg[d->index] : -1;
    if (r < 0) {
        fail(c, "def %u has no register", d->index);
        r = 0;
    }
    return r;
}

static int tmp_reg(nv_ctx* c) {
    if (c->ntmp >= NV_NUM_SCRATCH) {
        fail(c, "out of scratch registers");
        return 0;
    }
    return c->ntmp++;
}

/* any encodable source: register, RZ or immediate */
static nv_src s_any(opnd o) {
    if (o.is_const)
        return o.imm ? nv_imm(o.imm) : nv_zero();
    nv_src s = nv_gpr((uint8_t)o.reg);
    s.neg = o.neg;
    s.abs = o.abs;
    return s;
}

/* negated float source */
static nv_src s_fneg(nv_src s) {
    if (s.kind == NV_SRC_IMM)
        s.imm ^= 0x80000000u;
    else
        s.neg ^= 1;
    return s;
}

/* register-only slot: a non-zero constant is materialized in a scratch GPR */
static nv_src s_reg(nv_ctx* c, opnd o) {
    if (!o.is_const)
        return s_any(o);
    if (o.imm == 0)
        return nv_zero();
    if (c->cc_cap) {
        for (int i = 0; i < c->ncc; i++)
            if (c->cc_imm[i] == o.imm)
                return nv_gpr((uint8_t)(c->cc_base + i));
        for (int h = 0; h < c->ncc_hot && c->ncc < c->cc_cap; h++) {
            if (c->cc_hot[h] != o.imm)
                continue;
            c->cc_imm[c->ncc++] = o.imm;
            return nv_gpr((uint8_t)(c->cc_base + c->ncc - 1));
        }
    }
    int t = tmp_reg(c);
    e_mov(c, t, nv_imm(o.imm));
    return nv_gpr((uint8_t)t);
}

static void commute(opnd* a, opnd* b) {
    if (a->is_const && !b->is_const) {
        opnd t = *a; *a = *b; *b = t;
    }
}

static nv_src neg_rz(void) {
    nv_src z = nv_zero();
    z.neg = 1;
    return z;
}

/* ---- floor without the rounding unit ------------------------------------ *
 * FRND goes through the same unit as MUFU and costs about as much as 16
 * FADDs on GA10B.  For |x| < 2^22, x + 1.5*2^23 lies in [2^23, 2^24), where
 * the floats are exactly the integers, so that sum rounded down is
 * floor(x) + bias and taking the bias off again is exact. */
#define FLOOR_BIAS  0x4b400000u   /* 1.5 * 2^23 */
#define FLOOR_RANGE 0x4a800000u   /* 2^22 */

/* an upper bound of |src i|, infinity when nothing is known */
static float src_bound(nir_alu_instr* alu, unsigned i, int depth) {
    nir_def* d = alu->src[i].src.ssa;
    nir_instr* in = nir_def_instr(d);
    if (d->bit_size != 32)
        return INFINITY;
    if (in->type == nir_instr_type_load_const) {
        float v = fabsf(nir_instr_as_load_const(in)->value[alu->src[i].swizzle[0]].f32);
        return v == v ? v : INFINITY;
    }
    if (in->type != nir_instr_type_alu || depth == 0)
        return INFINITY;
    nir_alu_instr* a = nir_instr_as_alu(in);
    float x, y;
    switch (a->op) {
    case nir_op_fsin: case nir_op_fcos:
    case nir_op_fsin_normalized_2_pi: case nir_op_fcos_normalized_2_pi:
    case nir_op_fsat: case nir_op_ffract:
        return 1.0f;
    case nir_op_fneg: case nir_op_fabs:
        return src_bound(a, 0, depth - 1);
    case nir_op_fmul:
        x = src_bound(a, 0, depth - 1);
        y = src_bound(a, 1, depth - 1);
        return isfinite(x) && isfinite(y) ? x * y : INFINITY;
    case nir_op_fadd: case nir_op_fsub:
        return src_bound(a, 0, depth - 1) + src_bound(a, 1, depth - 1);
    default:
        return INFINITY;
    }
}

/* dst = floor(x); dst must not be x's register */
static void e_floor(nv_ctx* c, int dst, nv_src x, int in_range) {
    uint32_t w[4];
    nv_src t = nv_gpr((uint8_t)dst);
    nv_fadd(w, (uint8_t)dst, x, nv_imm(FLOOR_BIAS), 0, 0, NV_RND_NEGINF, ct_alu());
    emit(c, w);
    nv_fadd(w, (uint8_t)dst, t, nv_imm(FLOOR_BIAS ^ 0x80000000u), 0, 0,
            NV_RND_NEAREST, ct_alu());
    emit(c, w);
    if (in_range)
        return;
    /* anything else, NaN included, takes the real thing */
    nv_src ax = x;
    ax.abs = 1;
    pred_clobber(c, 0);
    nv_fsetp(w, 0, ax, nv_imm(FLOOR_RANGE), NV_FCMP_OLT, NV_SET_AND, nv_pt(), 0,
             ct_pred());
    emit(c, w);
    nv_frnd(w, (uint8_t)dst, x, 32, NV_RND_NEGINF, 0, ct_alu());
    nv_set_guard(w, nv_pn(0));
    emit(c, w);
}

/* ---- ALU emission ------------------------------------------------------- */
static int flip_icmp(int op) {
    switch (op) {
    case NV_ICMP_LT: return NV_ICMP_GT;
    case NV_ICMP_GT: return NV_ICMP_LT;
    case NV_ICMP_LE: return NV_ICMP_GE;
    case NV_ICMP_GE: return NV_ICMP_LE;
    default: return op;
    }
}

static int flip_fcmp(int op) {
    switch (op) {
    case NV_FCMP_OLT: return NV_FCMP_OGT;
    case NV_FCMP_OGT: return NV_FCMP_OLT;
    case NV_FCMP_OLE: return NV_FCMP_OGE;
    case NV_FCMP_OGE: return NV_FCMP_OLE;
    case NV_FCMP_LT: return NV_FCMP_GT;
    case NV_FCMP_GT: return NV_FCMP_LT;
    case NV_FCMP_LE: return NV_FCMP_GE;
    case NV_FCMP_GE: return NV_FCMP_LE;
    default: return op;
    }
}

static void pred_clobber(nv_ctx* c, int p) {
    if (p >= 0 && p < 8) c->pred_def[p] = -1;
}
static void pred_forget_all(nv_ctx* c) {
    for (int i = 0; i < 8; i++) c->pred_def[i] = -1;
}
/* P0 = (x != 0) for an int32-lowered bool */
static void pred_from_bool_at(nv_ctx* c, opnd x, int p) {
    uint32_t w[4];
    /* A comparison has just produced both this mask and its predicate: the
     * predicate is still live, so re-deriving it from the mask is redundant. */
    if (!x.is_const && !x.neg && !x.abs && x.reg == c->pred_cache_reg &&
        p == c->pred_cache_p)
        return;
    nv_isetp(w, (uint8_t)p, s_reg(c, x), nv_zero(), NV_ICMP_NE,
             NV_SET_AND, nv_pt(), 0, 0, ct_pred());
    emit(c, w);
    pred_clobber(c, p);
}

static void pred_from_bool(nv_ctx* c, opnd x) {
    if (c->pred_depth > (c->store_guard >= 0 ? 5 : 6)) {
        fail(c, "predicate nesting deeper than P6");
        return;
    }
    pred_from_bool_at(c, x, c->pred_depth);
}

/* Reuse P_depth when it already holds exactly this condition's result. */
static void pred_for_cond(nv_ctx* c, nir_def* d, opnd x) {
    if (d && d->index < c->ndefs &&
        c->pred_def[c->pred_depth] == (int)d->index)
        return;
    pred_from_bool(c, x);
}

/* dst = Pn ? ~0 : 0 (SEL src0 is register-only, hence the inverted select) */
static void bool_from_pred(nv_ctx* c, int dr) {
    uint32_t w[4];
    nv_sel(w, (uint8_t)dr, nv_zero(), nv_imm(0xffffffffu),
           nv_pn(c->pred_depth), ct_alu());
    emit(c, w);
}

static void emit_icmp(nv_ctx* c, int dr, opnd a, opnd b, int cmp, int is_signed) {
    uint32_t w[4];
    if (c->store_guard >= 0 && c->pred_depth >= 6) {
        fail(c, "predicate nesting collides with the store guard");
        return;
    }
    if (a.is_const && !b.is_const) {
        opnd t = a; a = b; b = t;
        cmp = flip_icmp(cmp);
    }
    nv_isetp(w, (uint8_t)c->pred_depth, s_reg(c, a), s_any(b), (enum nvicmp)cmp,
             NV_SET_AND, nv_pt(), is_signed, 0, ct_pred());
    emit(c, w);
    bool_from_pred(c, dr);
    c->pred_cache_reg = dr;
    c->pred_cache_p = c->pred_depth;
    if (c->pred_depth >= 0 && c->pred_depth < 8)
        c->pred_def[c->pred_depth] = c->alu_def;
}

static void emit_fcmp(nv_ctx* c, int dr, opnd a, opnd b, int cmp) {
    uint32_t w[4];
    if (c->store_guard >= 0 && c->pred_depth >= 6) {
        fail(c, "predicate nesting collides with the store guard");
        return;
    }
    if (a.is_const && !b.is_const) {
        opnd t = a; a = b; b = t;
        cmp = flip_fcmp(cmp);
    }
    nv_fsetp(w, (uint8_t)c->pred_depth, s_reg(c, a), s_any(b), (enum nvfcmp)cmp,
             NV_SET_AND, nv_pt(), 0, ct_pred());
    emit(c, w);
    bool_from_pred(c, dr);
    c->pred_cache_reg = dr;
    c->pred_cache_p = c->pred_depth;
    if (c->pred_depth >= 0 && c->pred_depth < 8)
        c->pred_def[c->pred_depth] = c->alu_def;
}

static void emit_mufu(nv_ctx* c, int dr, nv_src s, uint8_t op) {
    uint32_t w[4];
    nv_mufu(w, (uint8_t)dr, s, op, ct_mio());
    emit(c, w);
}

static nir_alu_instr* imad_multiply(nir_alu_instr* add, unsigned* operand) {
    if (add->op != nir_op_iadd || add->def.num_components != 1 ||
        add->def.bit_size != 32)
        return NULL;
    for (unsigned i = 0; i < 2; i++) {
        nir_instr* instr = nir_def_instr(add->src[i].src.ssa);
        if (instr->type != nir_instr_type_alu)
            continue;
        nir_alu_instr* mul = nir_instr_as_alu(instr);
        if (mul->op != nir_op_imul || mul->def.num_components != 1 ||
            mul->def.bit_size != 32 || !list_is_singular(&mul->def.uses))
            continue;
        nir_src* use = list_first_entry(&mul->def.uses, nir_src, use_link);
        if (nir_src_is_if(use) || nir_src_use_instr(use) != &add->instr)
            continue;
        uint32_t value;
        if (def_const(add->src[1 - i].src.ssa, add->src[1 - i].swizzle[0], &value) &&
            (def_const(mul->src[0].src.ssa, mul->src[0].swizzle[0], &value) ||
             def_const(mul->src[1].src.ssa, mul->src[1].swizzle[0], &value)))
            continue;
        *operand = i;
        return mul;
    }
    return NULL;
}

static nir_alu_instr* half_extract(nir_def* d, unsigned* operand, int* high) {
    if (d->num_components != 1 || d->bit_size != 32 ||
        !list_is_singular(&d->uses))
        return NULL;
    nir_src* use = list_first_entry(&d->uses, nir_src, use_link);
    if (nir_src_is_if(use))
        return NULL;
    nir_instr* consumer = nir_src_use_instr(use);
    if (consumer->type != nir_instr_type_intrinsic ||
        nir_instr_as_intrinsic(consumer)->intrinsic != nir_intrinsic_h2f)
        return NULL;
    nir_instr* instr = nir_def_instr(d);
    if (instr->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* alu = nir_instr_as_alu(instr);
    uint32_t k;
    if (alu->op == nir_op_iand) {
        for (unsigned i = 0; i < 2; i++) {
            if (def_const(alu->src[i].src.ssa, alu->src[i].swizzle[0], &k) &&
                k == 0xffffu && alu->src[1 - i].src.ssa->bit_size == 32) {
                *operand = 1 - i;
                *high = 0;
                return alu;
            }
        }
    }
    if ((alu->op == nir_op_ushr || alu->op == nir_op_ishr) &&
        def_const(alu->src[1].src.ssa, alu->src[1].swizzle[0], &k) && k == 16 &&
        alu->src[0].src.ssa->bit_size == 32) {
        *operand = 0;
        *high = 1;
        return alu;
    }
    return NULL;
}

static bool independent_imma_pair(nir_intrinsic_instr* first,
                                  nir_intrinsic_instr* second) {
    if (first->intrinsic != nir_intrinsic_imma ||
        second->intrinsic != nir_intrinsic_imma ||
        !zero_through_casts(first->src[6].ssa, 0) ||
        !zero_through_casts(second->src[6].ssa, 0) ||
        first->src[4].ssa != second->src[4].ssa ||
        first->src[5].ssa != second->src[5].ssa)
        return false;
    for (unsigned i = 0; i < 7; i++)
        if (second->src[i].ssa == &first->def)
            return false;
    return true;
}

static void emit_alu(nv_ctx* c, nir_alu_instr* alu) {
    nir_def* def = &alu->def;
    unsigned nin = nir_op_infos[alu->op].num_inputs;
    if (def->index < c->ndefs && c->fold[def->index])
        return;
    c->alu_def = (int)def->index;
    int dr = dst_reg(c, def);
    uint8_t d8 = (uint8_t)dr;
    uint32_t w[4];
    /* ct belongs to this op's FINAL instruction.  Capturing it must not
     * consume the pending memory barrier: multi-instruction lowerings (fdiv's
     * RCP, fsin's scale, fpow's LG2) emit their own first instruction, and
     * that one is what has to wait for the preceding load. */
    int entry_pending = g_mem_pending;
    nv_ctrl ct = ct_alu();
    g_mem_pending = entry_pending;

    if (alu->op == nir_op_mov) {
        if (c->mov_alias && def->index < c->ndefs && c->mov_alias[def->index])
            return;
        if (def->bit_size == 64) {
            opnd s = get_opnd(c, alu->src[0].src.ssa, 0);
            e_mov(c, dr, s_any(s));
            e_mov(c, dr + 1, nv_gpr((uint8_t)(s.reg + 1)));
            return;
        }
        for (unsigned i = 0; i < def->num_components; i++)
            e_mov(c, dr + (int)i,
                  s_any(get_opnd(c, alu->src[0].src.ssa, alu->src[0].swizzle[i])));
        return;
    }
    if (alu->op == nir_op_vec2 || alu->op == nir_op_vec3 ||
        alu->op == nir_op_vec4) {
        for (unsigned i = 0; i < nin; i++)
            e_mov(c, dr + (int)i, s_any(alu_opnd(c, alu, i)));
        return;
    }
    if (def->num_components != 1) {
        fail(c, "vector ALU op %s survived scalarization",
             nir_op_infos[alu->op].name);
        return;
    }

    unsigned operand = 0;
    nir_alu_instr* mul = imad_multiply(alu, &operand);
    if (mul && c->peel_dead[mul->def.index] == 2) {
        opnd a = alu_opnd(c, mul, 0), b = alu_opnd(c, mul, 1);
        opnd addend = alu_opnd(c, alu, 1 - operand);
        commute(&a, &b);
        nv_imad(w, d8, s_reg(c, a), s_any(b), s_any(addend), 0, ct);
        emit(c, w);
        return;
    }

    opnd A, B, C;
    memset(&A, 0, sizeof(A)); B = A; C = A;
    if (nin >= 1) A = alu_opnd(c, alu, 0);
    if (nin >= 2) B = alu_opnd(c, alu, 1);
    if (nin >= 3) C = alu_opnd(c, alu, 2);

    /* fp64: operands and result are even-aligned register pairs, and no
     * immediate form exists, so every operand is already a register. */
    unsigned sbits = nin >= 1 ? alu->src[0].src.ssa->bit_size : 0;
    if (def->bit_size == 64 || sbits == 64) {
        nv_src a = s_any(A), b = s_any(B), cc = s_any(C);
        /* FP64 is variable-latency (1/64 rate), not fixed like the ALU: nvcc
         * puts a write scoreboard on DADD/DMUL/DFMA/F2F, and a fixed stall --
         * even the field max -- lets a consumer read stale bits.  Use the same
         * MIO scoreboard path as MUFU/F2I/I2F/FRND. */
        ct = ct_mio();
        switch (alu->op) {
        case nir_op_f2f32: case nir_op_f2f64:
            nv_f2f(w, d8, a, (int)def->bit_size, (int)sbits,
                   NV_RND_NEAREST, 0, ct);
            break;
        case nir_op_i2f64: case nir_op_i2f32:
            nv_i2f(w, d8, a, 1, (int)def->bit_size, (int)sbits,
                   NV_RND_NEAREST, ct);
            break;
        case nir_op_u2f64: case nir_op_u2f32:
            nv_i2f(w, d8, a, 0, (int)def->bit_size, (int)sbits,
                   NV_RND_NEAREST, ct);
            break;
        case nir_op_f2i32: case nir_op_f2i64:
            nv_f2i(w, d8, a, 1, (int)def->bit_size, (int)sbits,
                   NV_RND_NEAREST, 0, ct);
            break;
        case nir_op_f2u32: case nir_op_f2u64:
            nv_f2i(w, d8, a, 0, (int)def->bit_size, (int)sbits,
                   NV_RND_NEAREST, 0, ct);
            break;
        case nir_op_fadd:
            nv_dadd(w, d8, a, b, NV_RND_NEAREST, ct); break;
        case nir_op_fsub:
            nv_dadd(w, d8, a, s_fneg(b), NV_RND_NEAREST, ct); break;
        case nir_op_fmul:
            nv_dmul(w, d8, a, b, NV_RND_NEAREST, ct); break;
        case nir_op_fdiv: {
            /* Same reciprocal-then-quotient refinement as the FP32 path, but
             * RCP64 only gives ~24 bits from the divisor's high word, so the
             * reciprocal needs the cubic step r*(1+e+e^2) before the linear
             * one.  Temporaries are four pairs above the RA range: scratch is
             * only two pairs. */
            if (c->ddiv_base < 0) {
                int base = (c->max_reg + 1) & ~1;
                if (base + 8 > NV_GPR_LIMIT) {
                    fail(c, "fp64 division: no temporary window");
                    return;
                }
                c->ddiv_base = base;
                c->max_reg = base + 8;
            }
            int rr = c->ddiv_base, er = rr + 2, tr = rr + 4, qr = rr + 6;
            nv_src sb = b, sa = a;
            /* r.hi = RCP64(b.hi); r.lo = 0 */
            emit_mufu(c, rr + 1, nv_gpr((uint8_t)(sb.reg + 1)), NV_MUFU_RCP64);
            e_mov(c, rr, nv_imm(0));
            for (int pass = 0; pass < 2; pass++) {
                nv_dfma(w, (uint8_t)er, s_fneg(sb), nv_gpr64((uint8_t)rr),
                        nv_imm(0x3ff00000u), NV_RND_NEAREST, ct_mio());
                emit(c, w);
                if (pass == 0) {
                    nv_dfma(w, (uint8_t)tr, nv_gpr64((uint8_t)er),
                            nv_gpr64((uint8_t)er), nv_gpr64((uint8_t)er),
                            NV_RND_NEAREST, ct_mio());
                    emit(c, w);
                    nv_dfma(w, (uint8_t)rr, nv_gpr64((uint8_t)rr),
                            nv_gpr64((uint8_t)tr), nv_gpr64((uint8_t)rr),
                            NV_RND_NEAREST, ct_mio());
                } else {
                    nv_dfma(w, (uint8_t)rr, nv_gpr64((uint8_t)rr),
                            nv_gpr64((uint8_t)er), nv_gpr64((uint8_t)rr),
                            NV_RND_NEAREST, ct_mio());
                }
                emit(c, w);
            }
            nv_dmul(w, (uint8_t)qr, sa, nv_gpr64((uint8_t)rr),
                    NV_RND_NEAREST, ct_mio());
            emit(c, w);
            nv_dfma(w, (uint8_t)er, s_fneg(sb), nv_gpr64((uint8_t)qr), sa,
                    NV_RND_NEAREST, ct_mio());
            emit(c, w);
            nv_dfma(w, d8, nv_gpr64((uint8_t)rr), nv_gpr64((uint8_t)er),
                    nv_gpr64((uint8_t)qr), NV_RND_NEAREST, ct_mio());
            emit(c, w);
            return;
        }
        case nir_op_ffma:
            nv_dfma(w, d8, a, b, cc, NV_RND_NEAREST, ct); break;
        default:
            fail(c, "unsupported fp64 op %s", nir_op_infos[alu->op].name);
            return;
        }
        emit(c, w);
        return;
    }

    switch (alu->op) {
    /* ---- float ---- */
    case nir_op_fadd:
        commute(&A, &B);
        nv_fadd(w, d8, s_reg(c, A), s_any(B), 0, 0, NV_RND_NEAREST, ct);
        break;
    case nir_op_fsub:
        /* const - x is -x + const: the immediate only fits the second slot */
        if (A.is_const && !B.is_const)
            nv_fadd(w, d8, s_fneg(s_any(B)), s_any(A), 0, 0, NV_RND_NEAREST, ct);
        else if (B.is_const)
            nv_fadd(w, d8, s_reg(c, A), nv_imm(B.imm ^ 0x80000000u), 0, 0,
                    NV_RND_NEAREST, ct);
        else
            nv_fadd(w, d8, s_reg(c, A), s_fneg(s_any(B)), 0, 0, NV_RND_NEAREST, ct);
        break;
    case nir_op_fmul:
        commute(&A, &B);
        /* mark_folds admits one |x| operand; nvcc only puts it first */
        if (B.abs) {
            opnd t = A; A = B; B = t;
        }
        nv_fmul(w, d8, s_reg(c, A), s_any(B), 0, 0, NV_RND_NEAREST, ct);
        break;
    case nir_op_ffma: {
        /* a negated product is encoded on the second factor, as nvcc does */
        int pneg = A.neg ^ B.neg;
        A.neg = B.neg = 0;
        commute(&A, &B);
        nv_src a = s_reg(c, A), b = s_any(B), cc = s_any(C);
        if (pneg)
            b = s_fneg(b);
        if (b.kind == NV_SRC_IMM && cc.kind == NV_SRC_IMM) {
            int t = tmp_reg(c);
            e_mov(c, t, b);
            b = nv_gpr((uint8_t)t);
        }
        nv_ffma(w, d8, a, b, cc, 0, 0, NV_RND_NEAREST, ct);
        break;
    }
    case nir_op_fmin:
        commute(&A, &B);
        nv_fmnmx(w, d8, s_reg(c, A), s_any(B), nv_pt(), 0, ct);
        break;
    case nir_op_fmax:
        commute(&A, &B);
        nv_fmnmx(w, d8, s_reg(c, A), s_any(B), nv_pn(NV_PT), 0, ct);
        break;
    case nir_op_fneg: {
        nv_src a = s_reg(c, A);
        a.neg = 1;
        nv_fadd(w, d8, a, neg_rz(), 0, 0, NV_RND_NEAREST, ct);
        break;
    }
    case nir_op_fabs: {
        nv_src a = s_reg(c, A);
        a.abs = 1;
        nv_fadd(w, d8, a, neg_rz(), 0, 0, NV_RND_NEAREST, ct);
        break;
    }
    case nir_op_fsat:
        nv_fadd(w, d8, s_reg(c, A), neg_rz(), 1, 0, NV_RND_NEAREST, ct);
        break;
    case nir_op_fsin:
    case nir_op_fcos:
        /* MUFU.SIN/COS take the angle in turns: scale by 1/(2*pi) first */
        nv_fmul(w, d8, s_reg(c, A), nv_imm(0x3e22f983u), 0, 0,
                NV_RND_NEAREST, ct);
        emit(c, w);
        emit_mufu(c, dr, nv_gpr(d8),
                  alu->op == nir_op_fsin ? NV_MUFU_SIN : NV_MUFU_COS);
        return;
    case nir_op_fsin_normalized_2_pi:
        emit_mufu(c, dr, s_any(A), NV_MUFU_SIN); return;
    case nir_op_fcos_normalized_2_pi:
        emit_mufu(c, dr, s_any(A), NV_MUFU_COS); return;
    case nir_op_fexp2: emit_mufu(c, dr, s_any(A), NV_MUFU_EX2); return;
    case nir_op_flog2: emit_mufu(c, dr, s_any(A), NV_MUFU_LG2); return;
    case nir_op_frcp:  emit_mufu(c, dr, s_any(A), NV_MUFU_RCP); return;
    case nir_op_frsq:  emit_mufu(c, dr, s_any(A), NV_MUFU_RSQ); return;
    case nir_op_fsqrt: emit_mufu(c, dr, s_any(A), NV_MUFU_SQRT); return;
    case nir_op_ftanh: {
        /* CUDA 13.5 libdevice tanhf: exp2/rcp for |x| >= 0.6, otherwise
         * its odd polynomial; saturate the exponential arm at 9.010913. */
        nv_src x = s_reg(c, A), ax = x;
        ax.abs = 1;
        int a = tmp_reg(c), e = tmp_reg(c), q = tmp_reg(c), p = tmp_reg(c);
        int pd = c->pred_depth;
        nv_fadd(w, (uint8_t)a, ax, neg_rz(), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_fmul(w, (uint8_t)e, nv_gpr((uint8_t)a), nv_imm(0x4038aa3bu), 0, 0,
                NV_RND_NEAREST, ct_alu());
        emit(c, w);
        emit_mufu(c, e, nv_gpr((uint8_t)e), NV_MUFU_EX2);
        nv_fadd(w, (uint8_t)e, nv_gpr((uint8_t)e), nv_imm(0x3f800000u), 0, 0,
                NV_RND_NEAREST, ct_alu());
        emit(c, w);
        emit_mufu(c, e, nv_gpr((uint8_t)e), NV_MUFU_RCP);
        e_mov(c, q, nv_imm(0xc0000000u));
        nv_ffma(w, (uint8_t)e, nv_gpr((uint8_t)e), nv_gpr((uint8_t)q),
                nv_imm(0x3f800000u), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        pred_clobber(c, pd);
        nv_fsetp(w, (uint8_t)pd, nv_gpr((uint8_t)a), nv_imm(0x41102cb4u),
                 NV_FCMP_OGE, NV_SET_AND, nv_pt(), 0, ct_pred());
        emit(c, w);
        nv_sel(w, (uint8_t)e, nv_imm(0x3f800000u), nv_gpr((uint8_t)e),
               nv_p((uint8_t)pd), ct_alu());
        emit(c, w);

        nv_fmul(w, (uint8_t)q, x, x, 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        e_mov(c, p, nv_imm(0xbd563caeu));
        nv_ffma(w, (uint8_t)p, nv_gpr((uint8_t)q), nv_imm(0x3c80f082u),
                nv_gpr((uint8_t)p), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)p, nv_gpr((uint8_t)p), nv_gpr((uint8_t)q),
                nv_imm(0x3e085941u), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)p, nv_gpr((uint8_t)p), nv_gpr((uint8_t)q),
                nv_imm(0xbeaaa9edu), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)p, nv_gpr((uint8_t)p), nv_gpr((uint8_t)q),
                nv_zero(), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)p, nv_gpr((uint8_t)p), x, x,
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        pred_clobber(c, pd);
        nv_fsetp(w, (uint8_t)pd, nv_gpr((uint8_t)a), nv_imm(0x3f19999au),
                 NV_FCMP_OGE, NV_SET_AND, nv_pt(), 0, ct_pred());
        emit(c, w);
        nv_sel(w, (uint8_t)e, nv_gpr((uint8_t)e), nv_gpr((uint8_t)p),
               nv_p((uint8_t)pd), ct_alu());
        emit(c, w);
        nv_lop3(w, (uint8_t)q, x, nv_imm(0x80000000u), nv_zero(), 0xc0,
                nv_pt(), ct_alu());
        emit(c, w);
        nv_lop3(w, d8, nv_gpr((uint8_t)e), nv_gpr((uint8_t)q), nv_zero(), 0xfc,
                nv_pt(), ct);
        emit(c, w);
        return;
    }
    case nir_op_fdiv: {
        /* Match nvcc's normal-path reciprocal and quotient refinement. */
        nv_src sa = s_any(A), sb = s_reg(c, B);
        int rr = tmp_reg(c), er = tmp_reg(c), qr = tmp_reg(c);
        emit_mufu(c, rr, sb, NV_MUFU_RCP);
        nv_ffma(w, (uint8_t)er, s_fneg(sb), nv_gpr((uint8_t)rr),
                nv_imm(0x3f800000u), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)rr, nv_gpr((uint8_t)rr), nv_gpr((uint8_t)er),
                nv_gpr((uint8_t)rr), 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)qr, nv_gpr((uint8_t)rr), sa, nv_zero(),
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)er, s_fneg(sb), nv_gpr((uint8_t)qr), sa,
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, d8, nv_gpr((uint8_t)rr), nv_gpr((uint8_t)er),
                nv_gpr((uint8_t)qr), 0, 0, NV_RND_NEAREST, ct);
        emit(c, w);
        return;
    }
    case nir_op_fpow:
        emit_mufu(c, dr, s_any(A), NV_MUFU_LG2);
        nv_fmul(w, d8, nv_gpr(d8), s_any(B), 0, 0, NV_RND_NEAREST, ct);
        emit(c, w);
        emit_mufu(c, dr, nv_gpr(d8), NV_MUFU_EX2);
        return;
    case nir_op_ffloor: {
        /* the biased sum turns floor(-0.0) into +0.0 */
        if (alu->fp_math_ctrl & nir_fp_preserve_signed_zero) {
            nv_frnd(w, d8, s_any(A), 32, NV_RND_NEGINF, 0, ct);
            break;
        }
        nv_src a = s_reg(c, A);
        int in_range = src_bound(alu, 0, 4) < 2097152.0f;
        if (a.reg != d8) {
            e_floor(c, dr, a, in_range);
            return;
        }
        int t = tmp_reg(c);
        e_floor(c, t, a, in_range);
        e_mov(c, dr, nv_gpr((uint8_t)t));
        return;
    }
    case nir_op_fceil:
        nv_frnd(w, d8, s_any(A), 32, NV_RND_POSINF, 0, ct_mio());
        emit(c, w); return;
    case nir_op_ftrunc:
        nv_frnd(w, d8, s_any(A), 32, NV_RND_ZERO, 0, ct_mio());
        emit(c, w); return;
    case nir_op_fround_even:
        nv_frnd(w, d8, s_any(A), 32, NV_RND_NEAREST, 0, ct_mio());
        emit(c, w); return;
    case nir_op_ffract: {
        nv_src a = s_reg(c, A), f = nv_gpr((uint8_t)tmp_reg(c));
        if (alu->fp_math_ctrl & nir_fp_preserve_signed_zero) {
            nv_frnd(w, f.reg, a, 32, NV_RND_NEGINF, 0, ct);
            emit(c, w);
        } else {
            e_floor(c, f.reg, a, src_bound(alu, 0, 4) < 2097152.0f);
        }
        f.neg = 1;
        nv_fadd(w, d8, a, f, 0, 0, NV_RND_NEAREST, ct);
        break;
    }

    /* ---- conversions ---- */
    /* F2I/I2F/FRND are mio_pipe ops (variable latency), so they need a write
     * barrier like MUFU; a plain ALU delay lets the consumer read the stale
     * destination and silently corrupts e.g. the Q4_K scale conversion. */
    case nir_op_f2i32:
        nv_f2i(w, d8, s_any(A), 1, 32, 32, NV_RND_ZERO, 0, ct_mio());
        emit(c, w); return;
    case nir_op_f2i32_rtne:
        nv_f2i(w, d8, s_any(A), 1, 32, 32, NV_RND_NEAREST, 0, ct_mio());
        emit(c, w); return;
    case nir_op_f2u32:
        nv_f2i(w, d8, s_any(A), 0, 32, 32, NV_RND_ZERO, 0, ct_mio());
        emit(c, w); return;
    case nir_op_i2f32:
    case nir_op_u2f32: {
        /* I2FP is the integer-pipe conversion nvcc emits here and carries no
         * scoreboard; only its register form is implemented, so an immediate or
         * cbuf source keeps the MIO I2F. */
        nv_src src = s_any(A);
        int is_signed = alu->op == nir_op_i2f32;
        if (src.kind == NV_SRC_GPR || src.kind == NV_SRC_ZERO) {
            nv_i2fp(w, d8, src, is_signed, ct_alu());
            emit(c, w);
            return;
        }
        nv_i2f(w, d8, src, is_signed, 32, 32, NV_RND_NEAREST, ct_mio());
        emit(c, w);
        return;
    }
    /* int32 bools are canonical 0 / ~0, so b2f/b2i are a mask */
    case nir_op_b2f32:
        nv_lop3(w, d8, s_reg(c, A), nv_imm(0x3f800000u), nv_zero(), 0xc0,
                nv_pt(), ct);
        break;
    case nir_op_b2i32:
        nv_lop3(w, d8, s_reg(c, A), nv_imm(1), nv_zero(), 0xc0, nv_pt(), ct);
        break;
    case nir_op_b2b32:
        e_mov(c, dr, s_any(A)); return;

    /* ---- integer ---- */
    case nir_op_iadd:
        commute(&A, &B);
        nv_iadd3(w, d8, s_reg(c, A), s_any(B), nv_zero(), ct);
        break;
    case nir_op_isub: {
        nv_src a = s_reg(c, A), b;
        if (B.is_const) {
            b = s_any((opnd){ .is_const = 1, .imm = 0u - B.imm });
        } else {
            b = nv_gpr((uint8_t)B.reg);
            b.neg = 1;
        }
        nv_iadd3(w, d8, a, b, nv_zero(), ct);
        break;
    }
    case nir_op_ineg: {
        nv_src a = s_reg(c, A);
        a.neg = 1;
        nv_iadd3(w, d8, nv_zero(), a, nv_zero(), ct);
        break;
    }
    case nir_op_imul:
        commute(&A, &B);
        nv_imad(w, d8, s_reg(c, A), s_any(B), nv_zero(), 0, ct);
        break;
    case nir_op_umul_high: {
        /* IMAD.WIDE writes the 64-bit product into (t, t+1); the high half is
         * the result.  A scratch pair keeps the def's own register free. */
        int t = tmp_reg(c), t1 = tmp_reg(c);
        nv_imad_wide(w, (uint8_t)t, s_reg(c, A), s_reg(c, B), nv_zero(), 0,
                     ct_alu());
        emit(c, w);
        e_mov(c, dr, nv_gpr((uint8_t)t1));
        return;
    }
    case nir_op_imin: case nir_op_umin:
        commute(&A, &B);
        nv_imnmx(w, d8, s_reg(c, A), s_any(B), nv_pt(),
                 alu->op == nir_op_imin, ct);
        break;
    case nir_op_imax: case nir_op_umax:
        commute(&A, &B);
        nv_imnmx(w, d8, s_reg(c, A), s_any(B), nv_pn(NV_PT),
                 alu->op == nir_op_imax, ct);
        break;
    case nir_op_iand:
        commute(&A, &B);
        nv_lop3(w, d8, s_reg(c, A), s_any(B), nv_zero(), 0xc0, nv_pt(), ct);
        break;
    case nir_op_ior:
        commute(&A, &B);
        nv_lop3(w, d8, s_reg(c, A), s_any(B), nv_zero(), 0xfc, nv_pt(), ct);
        break;
    case nir_op_ixor:
        commute(&A, &B);
        nv_lop3(w, d8, s_reg(c, A), s_any(B), nv_zero(), 0x3c, nv_pt(), ct);
        break;
    case nir_op_inot:
        nv_lop3(w, d8, s_reg(c, A), nv_zero(), nv_zero(), 0x0f, nv_pt(), ct);
        break;
    case nir_op_ishl:
        nv_shf(w, d8, s_reg(c, A), nv_zero(), s_any(B), 0, 1, 0, 0, 0, ct);
        break;
    case nir_op_ishr:
        nv_shf(w, d8, nv_zero(), s_reg(c, A), s_any(B), 1, 1, 0, 1, 1, ct);
        break;
    case nir_op_ushr:
        nv_shf(w, d8, nv_zero(), s_reg(c, A), s_any(B), 1, 1, 0, 0, 1, ct);
        break;

    /* ---- select / compare ---- */
    case nir_op_bcsel: case nir_op_b32csel:
        pred_for_cond(c, alu->src[0].src.ssa, A);
        if (B.is_const && !C.is_const)
            nv_sel(w, d8, s_reg(c, C), s_any(B), nv_pn(c->pred_depth), ct);
        else
            nv_sel(w, d8, s_reg(c, B), s_any(C), nv_p(c->pred_depth), ct);
        break;
    case nir_op_ilt: case nir_op_ilt32:
        emit_icmp(c, dr, A, B, NV_ICMP_LT, 1); return;
    case nir_op_ige: case nir_op_ige32:
        emit_icmp(c, dr, A, B, NV_ICMP_GE, 1); return;
    case nir_op_ieq: case nir_op_ieq32:
        emit_icmp(c, dr, A, B, NV_ICMP_EQ, 1); return;
    case nir_op_ine: case nir_op_ine32:
        emit_icmp(c, dr, A, B, NV_ICMP_NE, 1); return;
    case nir_op_ult: case nir_op_ult32:
        emit_icmp(c, dr, A, B, NV_ICMP_LT, 0); return;
    case nir_op_uge: case nir_op_uge32:
        emit_icmp(c, dr, A, B, NV_ICMP_GE, 0); return;
    case nir_op_flt: case nir_op_flt32:
        emit_fcmp(c, dr, A, B, NV_FCMP_OLT); return;
    case nir_op_fge: case nir_op_fge32:
        emit_fcmp(c, dr, A, B, NV_FCMP_OGE); return;
    case nir_op_feq: case nir_op_feq32:
        emit_fcmp(c, dr, A, B, NV_FCMP_OEQ); return;
    case nir_op_fneu: case nir_op_fneu32:
        emit_fcmp(c, dr, A, B, NV_FCMP_NE); return;
    case nir_op_fneo: case nir_op_fneo32:
        emit_fcmp(c, dr, A, B, NV_FCMP_ONE); return;
    case nir_op_fequ: case nir_op_fequ32:
        emit_fcmp(c, dr, A, B, NV_FCMP_EQ); return;
    case nir_op_fltu: case nir_op_fltu32:
        emit_fcmp(c, dr, A, B, NV_FCMP_LT); return;
    case nir_op_fgeu: case nir_op_fgeu32:
        emit_fcmp(c, dr, A, B, NV_FCMP_GE); return;

    default:
        fail(c, "unsupported ALU op %s", nir_op_infos[alu->op].name);
        return;
    }
    /* ct already waited on the entry barrier, so it is consumed here. */
    g_mem_pending = 0;
    emit(c, w);
}

/* ---- intrinsic emission ------------------------------------------------- */
/* Evaluate a compile-time-constant component of a def through load_const /
 * vecN / mov+swizzle chains. */
static bool eval_const_comp(nir_def* d, unsigned comp, uint32_t* out) {
    if (!d || comp >= d->num_components)
        return false;
    if (def_const(d, comp, out))
        return true;
    nir_instr* instr = nir_def_instr(d);
    if (instr->type != nir_instr_type_alu)
        return false;
    nir_alu_instr* alu = nir_instr_as_alu(instr);
    switch (alu->op) {
    case nir_op_mov:
        return eval_const_comp(alu->src[0].src.ssa,
                               alu->src[0].swizzle[comp], out);
    case nir_op_vec2: case nir_op_vec3: case nir_op_vec4:
        return eval_const_comp(alu->src[comp].src.ssa,
                               alu->src[comp].swizzle[0], out);
    default:
        return false;
    }
}

static int ssbo_block(nv_ctx* c, nir_src src) {
    uint32_t block;
    if (!eval_const_comp(src.ssa, 0, &block)) {
        fail(c, "non-constant SSBO block index");
        return 0;
    }
    if (block >= NV_MAX_SSBO) {
        fail(c, "SSBO block %u exceeds %u", block, NV_MAX_SSBO);
        return 0;
    }
    return (int)block;
}

/* 64-bit address base + offset in the even-aligned scratch pair R0:R1 */
/* Peel the constant addends off an SSBO byte offset: the hot loops address
 * consecutive elements as base+i*4, so one base address pair plus the LDG
 * immediate replaces a fresh 64-bit pair per element.  Accumulate through
 * nested iadds rather than stopping at the first: a run whose elements peel to
 * different remaining defs gets a base pair per element and cannot merge into
 * one wide load.  Only constants fitting the 24-bit immediate are taken. */
static nir_def* peel_const_offset(nir_def* off, int32_t* imm) {
    int64_t acc = 0;
    nir_def* cur = off;
    *imm = 0;
    for (int depth = 0; depth < 8 && cur; depth++) {
        nir_instr* di = nir_def_instr(cur);
        if (!di || di->type != nir_instr_type_alu)
            break;
        nir_alu_instr* alu = nir_instr_as_alu(di);
        if (alu->op != nir_op_iadd || alu->def.num_components != 1 ||
            alu->def.bit_size != 32)
            break;
        int taken = 0;
        for (int i = 0; i < 2; i++) {
            nir_src* s = &alu->src[i].src;
            if (!nir_src_is_const(*s)) continue;
            int64_t v = nir_src_as_int(*s);
            if (v < 0 || acc + v > 0xffffff) continue;
            acc += v;
            cur = alu->src[1 - i].src.ssa;
            taken = 1;
            break;
        }
        if (!taken)
            break;
    }
    if (cur == off)
        return off;
    *imm = (int32_t)acc;
    return cur;
}

static unsigned off_align_bits(nir_def* d, int depth);

/* LDS/STS.64/.128 need the byte address and the register run both aligned to
 * the transfer width; the allocator honours iv->align for the run. */
static enum nvmt shared_vec_mt(nir_def* a, int32_t base, unsigned nc, int reg) {
    if (nc != 2 && nc != 4)
        return NV_MT_B32;
    unsigned ab = off_align_bits(a, 0);
    unsigned bb = base ? (unsigned)__builtin_ctz((uint32_t)base) : 32;
    unsigned al = ab < bb ? ab : bb;
    if (nc == 4 && al >= 4 && (reg & 3) == 0)
        return NV_MT_B128;
    if (nc == 2 && al >= 3 && (reg & 1) == 0)
        return NV_MT_B64;
    return NV_MT_B32;
}

/* LDS/STS scale the address register by 4 and add a byte immediate, so a
 * constant offset needs no address register and no byte->element shift. */
static nv_src shared_addr(nv_ctx* c, nir_def* a, int32_t* base) {
    nir_instr* di = a ? nir_def_instr(a) : NULL;
    if (di && di->type == nir_instr_type_load_const) {
        nir_load_const_instr* lc = nir_instr_as_load_const(di);
        if (lc->def.num_components == 1 && lc->def.bit_size == 32) {
            int64_t nb = (int64_t)*base + (int64_t)lc->value[0].u32;
            if (nb >= 0 && nb <= 0xffffff && !(nb & 3)) {
                *base = (int32_t)nb;
                return nv_zero();
            }
        }
    }
    /* bit78 clear: the register is a byte address, no element conversion */
    return s_reg(c, get_opnd(c, a, 0));
}

static int ssbo_addr_pair_at(nv_ctx* c, int block, opnd off, int r) {
    uint32_t w[4];
    uint32_t base = NV_SSBO_BASE_OFF + (uint32_t)block * 8;
    c->ntmp = 0;
    nv_src o = s_any(off);
    if (o.kind != NV_SRC_GPR && o.kind != NV_SRC_ZERO) {
        e_mov(c, 0, o);
        o = nv_gpr(0);
        c->ntmp = 1;
    }
    /* R0:R1 = offset*1 + base_low as a 64-bit result (carry lands in R1) */
    nv_imad_wide(w, (uint8_t)r, o, nv_gpr(NV_ONE_REG), nv_cb(0, base), 0, ct_alu());
    emit(c, w);
    /* the SSBO base is a full 64-bit GPU VA: add the high half (c[base+4])
     * into R1, else the VA window high bits are dropped -> MMU fault */
    nv_iadd3(w, (uint8_t)(r + 1), nv_gpr((uint8_t)(r + 1)), nv_cb(0, base + 4),
             nv_zero(), ct_alu());
    emit(c, w);
    return r;
}

static int ssbo_addr_pair(nv_ctx* c, int block, opnd off) {
    c->ntmp = 2;
    return ssbo_addr_pair_at(c, block, off, 0);
}

static void emit_s2r_components(nv_ctx* c, int dr, uint8_t sr, unsigned count) {
    uint32_t w[4];
    for (unsigned i = 0; i < count; i++) {
        /* S2R is variable-latency like a load: nvcc gives it a write barrier
         * and makes the consumer wait.  Without one the index arithmetic reads
         * the destination's previous occupant, so lanes compute a bogus global
         * id and take the bounds-check exit, leaving their elements unwritten. */
        nv_s2r(w, (uint8_t)(dr + i), (uint8_t)(sr + i), ct_mem());
        emit(c, w);
    }
}

static void emit_intrinsic(nv_ctx* c, nir_intrinsic_instr* intr) {
    uint32_t w[4];
    bool has_def = nir_intrinsic_infos[intr->intrinsic].has_dest;
    int dr = has_def ? dst_reg(c, &intr->def) : 0;
    unsigned ncomp = has_def ? intr->def.num_components : 0;

    switch (intr->intrinsic) {
    case nir_intrinsic_clock: {
        /* S2R is variable-latency: same write-barrier discipline as emit_s2r_components */
        uint32_t w[4];
        nv_s2r(w, (uint8_t)dr, NV_SR_CLOCK_LO, ct_mem());
        emit(c, w);
        return;
    }
    case nir_intrinsic_load_local_invocation_id:
        emit_s2r_components(c, dr, NV_SR_TID_X, nreg_of(&intr->def));
        return;
    case nir_intrinsic_load_workgroup_id:
        emit_s2r_components(c, dr, NV_SR_CTAID_X, nreg_of(&intr->def));
        return;
    case nir_intrinsic_load_base_workgroup_id:
    case nir_intrinsic_load_base_global_invocation_id:
        /* a plain (non-offset) dispatch */
        for (unsigned i = 0; i < ncomp; i++)
            e_mov(c, dr + (int)i, nv_zero());
        return;
    case nir_intrinsic_load_num_workgroups:
        for (unsigned i = 0; i < ncomp; i++)
            e_mov(c, dr + (int)i, nv_cb(0, 0x0c + 4 * i));
        return;
    case nir_intrinsic_load_workgroup_size:
        /* Runtime CTA shape: the launcher writes the requested block into
         * cb0[0x00] (CB0_BLOCK_DIM).  Only reached when the shader was
         * compiled with info.workgroup_size_variable set; otherwise
         * nir_lower_compute_system_values folds it to a constant first. */
        for (unsigned i = 0; i < ncomp; i++)
            e_mov(c, dr + (int)i, nv_cb(0, 0x00 + 4 * i));
        return;
    case nir_intrinsic_load_uniform: {
        uint32_t ioff;
        if (!eval_const_comp(intr->src[0].ssa, 0, &ioff)) {
            fail(c, "indirect uniform load");
            return;
        }
        unsigned off = (unsigned)nir_intrinsic_base(intr) + ioff;
        /* the uniform window, or the texture descriptor table nv_tex.c reads
         * (base NV_TEXDESC_OFF - NV_UNIFORM_BASE_OFF) */
        bool in_unif = off + 4 * ncomp <= NV_SSBO_BASE_OFF - NV_UNIFORM_BASE_OFF;
        bool in_desc = off >= NV_TEXDESC_OFF - NV_UNIFORM_BASE_OFF &&
                       off + 4 * ncomp <= NV_CB0_SIZE - NV_UNIFORM_BASE_OFF;
        if (!in_unif && !in_desc) {
            fail(c, "uniform offset %u outside the cb0 uniform window", off);
            return;
        }
        for (unsigned i = 0; i < ncomp; i++)
            e_mov(c, dr + (int)i, nv_cb(0, NV_UNIFORM_BASE_OFF + off + 4 * i));
        return;
    }
    case nir_intrinsic_load_ssbo: {
        int ur = NV_GLOBAL_UR;
        int blk = ssbo_block(c, intr->src[0]);
        int32_t imm0 = 0;
        nir_def* bd = peel_const_offset(intr->src[1].ssa, &imm0);
        int ap = -1;
        for (int t = 0; t < c->bp_n; t++)
            if (c->bp_def[t] == bd && c->bp_block[t] == blk) { ap = c->bp_reg[t]; break; }
        if (ap < 0) {
            /* round-robin eviction: a FIFO that never evicts lets cold prologue
             * bases fill the cache so the hot loop falls back to scratch */
            int t = -1;
            for (int u = 0; u < c->bp_n; u++)
                if (!c->bp_def[u]) { t = u; break; }
            if (t < 0 && c->bp_n < c->bp_cap) t = c->bp_n++;
            if (t < 0) t = (int)(c->bp_rr++ % (unsigned)c->bp_cap);
            unsigned r = ((unsigned)c->max_reg + 1) & ~1u;
            if (c->bp_reg[t]) r = (unsigned)c->bp_reg[t];
            /* the pair occupies r and r+1 only */
            if (r + 2 <= NV_GPR_LIMIT) {
                ap = (int)r;
                c->bp_reg[t] = ap;
                c->bp_def[t] = bd;
                c->bp_block[t] = blk;
                if ((int)r + 2 > c->max_reg)
                    c->max_reg = (int)r + 2;
                ssbo_addr_pair_at(c, blk, get_opnd(c, bd, 0), ap);
            }
        }
        if (ap < 0)
            ap = ssbo_addr_pair(c, blk, get_opnd(c, bd, 0));
        /* fold_byte_load marks narrow loads with their honest alignment:
         * align_mul 1 = byte, 2 = halfword; anything else is a 32-bit word. */
        unsigned am = nir_intrinsic_align_mul(intr);
        enum nvmt mt = am == 1 ? NV_MT_U8 : am == 2 ? NV_MT_U16 : NV_MT_B32;
        /* a merged vector load issues one wide LDG: 512 bytes per warp for
         * .128 instead of four separate 128-byte words */
        if (ncomp == 4 && am >= 16) {
            nv_ldg(w, (uint8_t)dr, nv_gpr((uint8_t)ap), 1,
                   nv_ugpr64((uint8_t)ur), imm0, NV_MT_B128,
                   NV_ORD_WEAK, NV_EV_NORMAL, 0, ct_mem());
            emit(c, w);
            return;
        }
        if (ncomp == 2 && am >= 8) {
            nv_ldg(w, (uint8_t)dr, nv_gpr((uint8_t)ap), 1,
                   nv_ugpr64((uint8_t)ur), imm0, NV_MT_B64,
                   NV_ORD_WEAK, NV_EV_NORMAL, 0, ct_mem());
            emit(c, w);
            return;
        }
        for (unsigned i = 0; i < ncomp; i++) {
            nv_ldg(w, (uint8_t)(dr + (int)i), nv_gpr((uint8_t)ap), 1,
                   nv_ugpr64((uint8_t)ur), imm0 + (int32_t)(4 * i), mt,
                   NV_ORD_WEAK, NV_EV_NORMAL, 0, ct_mem());
            emit(c, w);
        }
        return;
    }
    case nir_intrinsic_store_ssbo: {
        nir_def* val = intr->src[0].ssa;
        unsigned mask = nir_intrinsic_write_mask(intr);
        int ur = NV_GLOBAL_UR;
        int ap = ssbo_addr_pair(c, ssbo_block(c, intr->src[1]),
                                get_opnd(c, intr->src[2].ssa, 0));
        for (unsigned i = 0; i < val->num_components; i++) {
            if (!(mask & (1u << i)))
                continue;
            opnd v = get_opnd(c, val, i);
            nv_src data = s_any(v);
            if (data.kind == NV_SRC_IMM) {
                e_mov(c, 2, data);
                data = nv_gpr(2);
            }
            nv_stg(w, nv_gpr((uint8_t)ap), 1, nv_ugpr64((uint8_t)ur), data,
                   (int32_t)(4 * i), NV_MT_B32, NV_ORD_WEAK, NV_EV_NORMAL,
                   ct_store());
            if (c->store_guard >= 0)
                nv_set_guard(w, nv_p((uint8_t)c->store_guard));
            emit(c, w);
        }
        return;
    }
    case nir_intrinsic_shuffle:
    case nir_intrinsic_shuffle_xor:
    case nir_intrinsic_shuffle_up:
    case nir_intrinsic_shuffle_down: {
        int mode = intr->intrinsic == nir_intrinsic_shuffle ? 0 :
                   intr->intrinsic == nir_intrinsic_shuffle_up ? 1 :
                   intr->intrinsic == nir_intrinsic_shuffle_down ? 2 : 3;
        uint32_t dimm;
        nv_src delta;
        if (eval_const_comp(intr->src[1].ssa, 0, &dimm))
            delta = nv_imm(dimm);
        else
            delta = s_reg(c, get_opnd(c, intr->src[1].ssa, 0));
        for (unsigned i = 0; i < ncomp; i++) {
            nv_src val = s_reg(c, get_opnd(c, intr->src[0].ssa, i));
            nv_shfl(w, (uint8_t)(dr + (int)i), val.reg, mode, delta, 0x1f,
                    ct_shfl());
            emit(c, w);
        }
        return;
    }
    case nir_intrinsic_ssbo_atomic: {
        uint32_t subop;
        switch (nir_intrinsic_atomic_op(intr)) {
        case nir_atomic_op_iadd: subop = 0; break;
        case nir_atomic_op_umin: subop = 1; break;
        case nir_atomic_op_umax: subop = 2; break;
        default:
            fail(c, "unsupported ssbo atomic op %d",
                 (int)nir_intrinsic_atomic_op(intr));
            return;
        }
        int block = ssbo_block(c, intr->src[0]);
        int ap = ssbo_addr_pair(c, block, get_opnd(c, intr->src[1].ssa, 0));
        opnd v = get_opnd(c, intr->src[2].ssa, 0);
        nv_src data = s_any(v);
        if (data.kind == NV_SRC_IMM) {
            e_mov(c, 2, data);
            data = nv_gpr(2);
        }
        /* An atomic is a memory write: it needs the store scoreboard so the
         * result is ordered before kernel exit and the host readback, not the
         * ALU control a plain arithmetic op would use. */
        nv_atomg(w, (uint8_t)dr, nv_gpr((uint8_t)ap), 1, data, 0, subop,
                 ct_store());
        emit(c, w);
        return;
    }
    case nir_intrinsic_barrier:
        /* __threadfence(): a memory-only barrier has no execution scope, just
         * a memory scope.  MEMBAR at device scope (2) orders this thread's
         * global/SSBO accesses; nvcc emits scope 2 with stall 6 and no
         * scoreboard, verified against its sm_87 output. */
        if (nir_intrinsic_execution_scope(intr) == SCOPE_NONE) {
            if (nir_intrinsic_memory_scope(intr) != SCOPE_DEVICE) {
                fail(c, "threadfence memory scope %u beyond device",
                     (unsigned)nir_intrinsic_memory_scope(intr));
                return;
            }
            nv_ctrl fc = ct_branch();
            fc.wt_mask = 0; fc.delay = 6;
            nv_membar(w, 2, fc);
            emit(c, w);
            return;
        }
        /* __syncthreads(): BAR.SYNC waits for every outstanding memory op
         * (all scoreboards) and synchronizes the CTA.  __syncwarp() lowers to
         * a subgroup-scope barrier: WARPSYNC with the full mask, which is the
         * only mask codegen emits (a partial mask is declined there). */
        if (nir_intrinsic_execution_scope(intr) == SCOPE_SUBGROUP) {
            nv_warpsync(w, 0xffffffffu, ct_branch());
            emit(c, w);
            return;
        }
        if (nir_intrinsic_execution_scope(intr) != SCOPE_WORKGROUP) {
            fail(c, "barrier execution scope %u beyond workgroup",
                 nir_intrinsic_execution_scope(intr));
            return;
        }
        nv_bar(w, ct_branch());
        emit(c, w);
        return;
    case nir_intrinsic_load_shared: {
        int32_t base = (int32_t)nir_intrinsic_base(intr);
        enum nvmt mt = shared_vec_mt(intr->src[0].ssa, base, ncomp, dr);
        nv_src addr = shared_addr(c, intr->src[0].ssa, &base);
        if (mt != NV_MT_B32) {
            nv_lds(w, (uint8_t)dr, addr, base, mt, ct_mem());
            emit(c, w);
            return;
        }
        for (unsigned i = 0; i < ncomp; i++) {
            /* LDS is a variable-latency memory op, not an ALU op: without a
             * write barrier the consumer reads the destination's previous
             * occupant (same failure mode as MUFU). */
            nv_lds(w, (uint8_t)(dr + (int)i), addr, base + (int32_t)(4 * i),
                   NV_MT_B32, ct_mem());
            emit(c, w);
        }
        return;
    }
    case nir_intrinsic_store_shared: {
        nir_def* val = intr->src[0].ssa;
        unsigned mask = nir_intrinsic_write_mask(intr);
        int32_t base = (int32_t)nir_intrinsic_base(intr);
        uint32_t vc;
        unsigned nc = val->num_components;
        enum nvmt mt = NV_MT_B32;
        if (!def_const(val, 0, &vc) && mask == (1u << nc) - 1u)
            mt = shared_vec_mt(intr->src[1].ssa, base, nc,
                               c->def_reg[val->index]);
        nv_src addr = shared_addr(c, intr->src[1].ssa, &base);
        if (mt != NV_MT_B32) {
            nv_sts(w, addr, nv_gpr((uint8_t)c->def_reg[val->index]), base, mt,
                   ct_store());
            if (c->store_guard >= 0)
                nv_set_guard(w, nv_p((uint8_t)c->store_guard));
            emit(c, w);
            return;
        }
        for (unsigned i = 0; i < val->num_components; i++) {
            if (!(mask & (1u << i)))
                continue;
            int save = c->ntmp;
            nv_sts(w, addr, s_reg(c, get_opnd(c, val, i)),
                   base + (int32_t)(4 * i), NV_MT_B32, ct_store());
            if (c->store_guard >= 0)
                nv_set_guard(w, nv_p((uint8_t)c->store_guard));
            emit(c, w);
            c->ntmp = save;
        }
        return;
    }
    case nir_intrinsic_ffma: {
        nv_src a = s_reg(c, get_opnd(c, intr->src[0].ssa, 0));
        nv_src b = s_any(get_opnd(c, intr->src[1].ssa, 0));
        nv_src cc = s_any(get_opnd(c, intr->src[2].ssa, 0));
        if (b.kind == NV_SRC_IMM && cc.kind == NV_SRC_IMM) {
            int t = tmp_reg(c);
            e_mov(c, t, b);
            b = nv_gpr((uint8_t)t);
        }
        nv_ffma(w, (uint8_t)dr, a, b, cc, 0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        return;
    }
    case nir_intrinsic_expf: {
        nv_src add = nv_zero();
        if (list_is_singular(&intr->def.uses)) {
            nir_src *use = list_first_entry(&intr->def.uses, nir_src, use_link);
            nir_instr *pi = nir_src_use_instr(use);
            if (pi->type == nir_instr_type_alu) {
                nir_alu_instr *alu = nir_instr_as_alu(pi);
                if (alu->op == nir_op_fadd) {
                    int i = use == &alu->src[0].src ? 1 : 0;
                    opnd a = get_opnd(c, alu->src[i].src.ssa,
                                      alu->src[i].swizzle[0]);
                    add = s_any(a);
                    dr = dst_reg(c, &alu->def);
                    exec_node_remove(&alu->instr.node);
                }
            }
        }
        nv_src x = s_reg(c, get_opnd(c, intr->src[0].ssa, 0));
        int j = tmp_reg(c), nf = tmp_reg(c), sc = tmp_reg(c);
        e_mov(c, nf, nv_imm(0x3bbb989du));
        nv_ffma(w, (uint8_t)j, x, nv_gpr((uint8_t)nf), nv_imm(0x3f000000u),
                1, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        e_mov(c, nf, nv_imm(0x437c0000u));
        nv_ffma(w, (uint8_t)j, nv_gpr((uint8_t)j), nv_gpr((uint8_t)nf),
                nv_imm(0x4b400001u), 0, 0, NV_RND_NEGINF, ct_alu());
        emit(c, w);
        nv_fadd(w, (uint8_t)nf, nv_gpr((uint8_t)j), nv_imm(0xcb40007fu),
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_imad(w, (uint8_t)sc, nv_gpr((uint8_t)j), nv_imm(0x00800000u),
                nv_zero(), 0, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)nf, x, nv_imm(0x3fb8aa3bu), s_fneg(nv_gpr((uint8_t)nf)),
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        nv_ffma(w, (uint8_t)nf, x, nv_imm(0x32a57060u), nv_gpr((uint8_t)nf),
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        emit_mufu(c, nf, nv_gpr((uint8_t)nf), NV_MUFU_EX2);
        nv_ffma(w, (uint8_t)dr, nv_gpr((uint8_t)sc), nv_gpr((uint8_t)nf), add,
                0, 0, NV_RND_NEAREST, ct_alu());
        emit(c, w);
        return;
    }
    case nir_intrinsic_prmt: {
        nv_src sa = s_any(get_opnd(c, intr->src[0].ssa, 0));
        nv_src sb = s_any(get_opnd(c, intr->src[1].ssa, 0));
        nv_src ss = s_any(get_opnd(c, intr->src[2].ssa, 0));
        if (sa.kind == NV_SRC_IMM) {
            int t = tmp_reg(c); e_mov(c, t, sa); sa = nv_gpr((uint8_t)t);
        }
        if (sb.kind == NV_SRC_IMM) {
            int t = tmp_reg(c); e_mov(c, t, sb); sb = nv_gpr((uint8_t)t);
        }
        if (ss.kind != NV_SRC_IMM && ss.kind != NV_SRC_GPR &&
            ss.kind != NV_SRC_ZERO) {
            int t = tmp_reg(c); e_mov(c, t, ss); ss = nv_gpr((uint8_t)t);
        }
        nv_prmt(w, (uint8_t)dr, sa, sb, ss, ct_alu());
        emit(c, w);
        return;
    }
    case nir_intrinsic_h2f: {
        unsigned operand = 0;
        int high = 0;
        nir_alu_instr* extract = half_extract(intr->src[0].ssa, &operand, &high);
        bool fused = extract && c->peel_dead[extract->def.index] == 3;
        opnd value = fused ? alu_opnd(c, extract, operand)
                           : get_opnd(c, intr->src[0].ssa, 0);
        nv_src s = s_reg(c, value);
        nv_hadd2_f32(w, (uint8_t)dr, s.reg, fused ? high : 0, ct_alu());
        emit(c, w);
        return;
    }
    case nir_intrinsic_imma: case nir_intrinsic_imma8: {
        /* Warp-collective m16n8k64 u4/s4.  A and D need 4-aligned 4-register
         * windows, B a 2-aligned 2-register window (spec CONDITIONS).  Take
         * them from register runs the allocator never used so num_gprs does
         * not move; the .cu already builds the per-lane fragments, so this is
         * only a placement problem, not a data-layout transform. */
        /* tensor-pipeline.md §3: D,A,B,C are laid out CONTIGUOUSLY in one
         * register window.  For 16864 U4/S4 the 16832 offsets apply:
         * D=0, A=4, B=8, C=10, end=14.  Independent windows leave D unwritten
         * (measured: D reads back all zero). */
        /* nvcc's actual sm_87 arrangement is B=6, A=8, D=12: B below A,
         * D above A (the corpus lowering-table order D,A,B,C is not the
         * final register order).  Replicate it: B=base, A=base+2, D=base+6,
         * with base == 2 mod 4 so A and D stay 4-aligned and B 2-aligned. */
        /* a zero accumulator rides RZ like nvcc, so the C window is not
         * needed at all: 10 reserved registers instead of 14 */
        int c_is_zero = zero_through_casts(intr->src[6].ssa, 0);
        int win = c_is_zero ? 6 : 10;
        int base = c->imma_win >= 0 ? c->imma_win
                                    : (((c->max_reg + 1) + 1) & ~3) + 2;
        if (base + win > NV_GPR_LIMIT) {
            fail(c, "imma: no fragment window");
            return;
        }
        if (c->imma_win < 0) c->max_reg = base + win;
        int bw = base, aw = base + 2, cw = base + 6;
        /* D is the def's own 4-aligned run, so no D window and no copies */
        int dw = dst_reg(c, &intr->def);
        int save = c->ntmp;
        /* when the fragment sources already sit in a consecutive aligned run,
         * IMMA reads them in place: no window copy at all (nvcc does this) */
        int ar[4], br[2], a_direct = 1, b_direct = 1, i;
        for (i = 0; i < 4; i++) {
            opnd o = get_opnd(c, intr->src[i].ssa, 0);
            ar[i] = o.is_const ? -1 : o.reg;
            if (ar[i] < 0 || (i && ar[i] != ar[i-1] + 1)) a_direct = 0;
        }
        if (a_direct && (ar[0] & 3)) a_direct = 0;
        for (i = 0; i < 2; i++) {
            opnd o = get_opnd(c, intr->src[4+i].ssa, 0);
            br[i] = o.is_const ? -1 : o.reg;
            if (br[i] < 0 || (i && br[i] != br[i-1] + 1)) b_direct = 0;
        }
        if (b_direct && (br[0] & 1)) b_direct = 0;
        if (a_direct) aw = ar[0];
        else for (i = 0; i < 4; i++)
            e_mov(c, aw + i, s_reg(c, get_opnd(c, intr->src[i].ssa, 0)));
        if (b_direct) bw = br[0];
        else for (i = 0; i < 2; i++)
            e_mov(c, bw + i, s_reg(c, get_opnd(c, intr->src[4+i].ssa, 0)));
        if (!c_is_zero) {
            nv_src cr = s_reg(c, get_opnd(c, intr->src[6].ssa, 0));
            for (int i = 0; i < 4; i++) e_mov(c, cw + i, cr);
        }
        uint32_t w[4];
        nv_ctrl ic = ct_alu();
        /* nvcc's IMMA carries a wait mask (wt=0x04 on its B2 loads): it waits
         * for the fragment loads.  Our loads use B5, so wait B5. */
        ic.delay = 7; ic.yld = 1; ic.reuse = 0; ic.wt_mask = 0;
        enum nv_imma_size isz = NV_IMMA_16864;
        enum nv_imma_fmt ifa = NV_IMMA_U4, ifb = NV_IMMA_S4;
        if (intr->intrinsic == nir_intrinsic_imma8) {
            /* src[7] is a constant variant: 1 = u8/s8, 2 = s8/s8 */
            nir_def *vd = intr->src[7].ssa;
            nir_instr *vi = vd ? nir_def_instr(vd) : NULL;
            int var = 1;
            if (vi && vi->type == nir_instr_type_load_const)
                var = (int)nir_instr_as_load_const(vi)->value[0].u32;
            isz = NV_IMMA_16832;
            ifa = (var == 2) ? NV_IMMA_S8 : NV_IMMA_U8;
            ifb = NV_IMMA_S8;
        }
        nv_imma(w, (uint8_t)dw, (uint8_t)aw, (uint8_t)bw,
                c_is_zero ? (uint8_t)NV_RZ : (uint8_t)cw,
                isz, ifa, ifb, 0, 1, 0, ic);
        emit(c, w);
        /* IMMA is coupled: no write scoreboard, and the delay field is only
         * 4 bits (max 15).  Its result latency exceeds that, so pad with NOPs
         * before any consumer reads the D window. */
        {
            nir_instr* next = nir_instr_next(&intr->instr);
            nir_instr* prev = nir_instr_prev(&intr->instr);
            bool second = prev && prev->type == nir_instr_type_intrinsic &&
                          independent_imma_pair(nir_instr_as_intrinsic(prev), intr);
            bool paired = !second && a_direct && b_direct && next &&
                          next->type == nir_instr_type_intrinsic &&
                          independent_imma_pair(intr, nir_instr_as_intrinsic(next));
            int npad = paired ? 0 : 5;
            for (int i = 0; i < npad; i++) {
                uint32_t nw[4];
                nv_ctrl nc = ct_alu();
                nc.delay = 15; nc.yld = 1; nc.wt_mask = 0;
                nv_nop(nw, nc);
                emit(c, nw);
            }
        }
        c->ntmp = save;
        return;
    }
    default:
        fail(c, "unsupported intrinsic %s",
             nir_intrinsic_infos[intr->intrinsic].name);
        return;
    }
}

/* ---- control flow ------------------------------------------------------- */
static void emit_cf_list(nv_ctx* c, struct exec_list* list);

static void e_bra(nv_ctx* c, int label) {
    nv_asm_bra(c->out, label, nv_pt(), ct_branch());
}

/* @P0 / @!P0 BRA: the condition is the guard, as nvcc emits it */
static void e_bra_if(nv_ctx* c, int label, nv_pred guard) {
    nv_asm_bra(c->out, label, nv_pt(), ct_branch());
    if (!c->out->overflow)
        nv_set_guard(c->out->w[c->out->n - 1], guard);
}

/* GA10B has 16 convergence/scoreboard barriers per warp (B0..B15, as nvcc
 * clears at entry).  The serial scheduler occupies B0; BSSY divergence
 * barriers live in B1..B15, indexed by scope depth + 1. */
#define NV_BSSY_BASE 1
#define NV_BSSY_MAX  15   /* B1..B15; serial scoreboard on B0 */

static int push_scope(nv_ctx* c) {
    if (c->nscope >= NV_BSSY_MAX) {
        fail(c, "control flow nested deeper than %d", NV_BSSY_MAX);
        return 0;
    }
    int d = c->nscope++;
    int bar = d + NV_BSSY_BASE;
    c->scope[d].merge = nv_asm_label(c->out);
    c->scope[d].resume = nv_asm_label(c->out);
    c->scope[d].escapes = 0;
    c->scope[d].targeted = 0;
    c->scope[d].is_loop = 0;
    c->scope[d].head = -1;
    /* barrier registers hold garbage at kernel entry: clear before arming.
     * nvcc emits NO per-scope clear -- only the entry chain -- so allow
     * dropping this to test whether a mid-execution CLEAR Bbar,Bbar (dst==src)
     * disturbs an already-armed barrier. */
    uint32_t w[4];
    nv_bclear(w, (uint8_t)bar, ct_sync(1));
    emit(c, w);
    nv_asm_bssy(c->out, (uint8_t)bar, c->scope[d].resume, nv_pt(), ct_sync(1));
    return d;
}

static void pop_scope(nv_ctx* c) {
    int d = --c->nscope;
    nv_scope s = c->scope[d];
    uint32_t w[4];
    nv_asm_bind(c->out, s.merge);
    nv_bsync(w, (uint8_t)(d + NV_BSSY_BASE), nv_pt(), ct_sync(5));
    emit(c, w);
    /* NAK's bar_sync_nv places the BSSY label after BSYNC.  Branches still
     * land on merge so every arriving lane participates in the sync. */
    nv_asm_bind(c->out, s.resume);
    if (s.escapes && d > 0) {
        /* lanes heading for an outer scope carry its depth in the low bits of
         * esc_reg (high bit = continue): pass them on to the enclosing merge */
        c->ntmp = 0;
        int t = tmp_reg(c);
        nv_lop3(w, (uint8_t)t, nv_gpr((uint8_t)c->esc_reg),
                nv_imm(0x7fffffffu), nv_zero(), 0xc0, nv_pt(), ct_alu());
        emit(c, w);
        pred_clobber(c, 0);
        nv_isetp(w, 0, nv_gpr((uint8_t)t), nv_imm((uint32_t)d),
                 NV_ICMP_LT, NV_SET_AND, nv_pt(), 0, 0, ct_pred());
        emit(c, w);
        e_bra_if(c, c->scope[d - 1].merge, nv_p(0));
        if (s.is_loop) {
            /* continue lanes reaching the loop scope redirect to the head */
            nv_lop3(w, (uint8_t)t, nv_gpr((uint8_t)c->esc_reg),
                    nv_imm(NV_CONT_FLAG), nv_zero(), 0xc0, nv_pt(), ct_alu());
            emit(c, w);
            pred_clobber(c, 0);
            nv_isetp(w, 0, nv_gpr((uint8_t)t), nv_zero(),
                     NV_ICMP_NE, NV_SET_AND, nv_pt(), 0, 0, ct_pred());
            emit(c, w);
            e_bra_if(c, s.head, nv_p(0));
        }
    }
    if (s.targeted)
        e_mov(c, c->esc_reg, nv_imm(0xffffffffu));
}

/* leave for scope `target` through every enclosing merge point.  cont marks
 * a continue: esc_reg carries NV_CONT_FLAG so the loop scope redirects it to
 * the head instead of the exit. */
static void emit_escape_ex(nv_ctx* c, int target, int cont, nv_pred guard,
                           int guarded) {
    int inner = c->nscope - 1;
    if (target < 0 || target > inner) {
        fail(c, "jump to a scope that is not open");
        return;
    }
    uint32_t val = (uint32_t)target | (cont ? NV_CONT_FLAG : 0u);
    if (target != inner || cont) {
        if (guarded) {
            uint32_t w[4];
            nv_mov(w, (uint8_t)c->esc_reg, nv_imm(val), ct_alu());
            nv_set_guard(w, guard);
            emit(c, w);
        } else {
            e_mov(c, c->esc_reg, nv_imm(val));
        }
        for (int i = inner; i > target; i--)
            c->scope[i].escapes++;
        c->scope[target].targeted = 1;
        c->scope[target].escapes++;   /* continue lands at loop scope merge */
    }
    if (guarded)
        e_bra_if(c, c->scope[inner].merge, guard);
    else
        e_bra(c, c->scope[inner].merge);
}

static void emit_escape(nv_ctx* c, int target) {
    emit_escape_ex(c, target, 0, nv_pt(), 0);
}

/* Guarded escape: only lanes satisfying `guard` leave for `target`; the rest
 * fall through.  esc_reg is written under the same guard so non-escaping
 * lanes keep the sentinel and are not mistaken for escapees at pop_scope. */
static void emit_escape_guarded(nv_ctx* c, int target, nv_pred guard) {
    emit_escape_ex(c, target, 0, guard, 1);
}

typedef struct {
    int dst;
    opnd src;
    int done;
} pmove;

/* Phi copies leaving `block`, as one parallel copy sequentialized here. */
static void emit_phi_moves(nv_ctx* c, nir_block* block) {
    pmove* mv = NULL;
    unsigned n = 0, cap = 0;
    for (int s = 0; s < 2; s++) {
        nir_block* succ = block->successors[s];
        if (!succ)
            continue;
        nir_foreach_phi(phi, succ) {
            nir_foreach_phi_src(ps, phi) {
                if (ps->pred != block)
                    continue;
                int dr = dst_reg(c, &phi->def);
                for (unsigned i = 0; i < nreg_of(&phi->def); i++) {
                    opnd src = get_opnd(c, ps->src.ssa, i);
                    if (!src.is_const && src.reg == dr + (int)i)
                        continue;
                    if (n == cap) {
                        cap = cap ? cap * 2 : 16;
                        mv = realloc(mv, cap * sizeof(*mv));
                    }
                    mv[n].dst = dr + (int)i;
                    mv[n].src = src;
                    mv[n].done = 0;
                    n++;
                }
            }
        }
    }
    c->ntmp = 0;
    unsigned left = n;
    while (left && !c->failed) {
        bool progress = false;
        for (unsigned i = 0; i < n; i++) {
            if (mv[i].done)
                continue;
            bool blocked = false;
            for (unsigned j = 0; j < n && !blocked; j++)
                blocked = j != i && !mv[j].done && !mv[j].src.is_const &&
                          mv[j].src.reg == mv[i].dst;
            if (blocked)
                continue;
            e_mov(c, mv[i].dst, s_any(mv[i].src));
            mv[i].done = 1;
            left--;
            progress = true;
        }
        if (progress)
            continue;
        /* a cycle: park one destination's old value in a scratch register */
        for (unsigned i = 0; i < n; i++) {
            if (mv[i].done)
                continue;
            int t = tmp_reg(c);
            e_mov(c, t, nv_gpr((uint8_t)mv[i].dst));
            for (unsigned j = 0; j < n; j++)
                if (!mv[j].done && !mv[j].src.is_const &&
                    mv[j].src.reg == mv[i].dst)
                    mv[j].src.reg = t;
            break;
        }
    }
    free(mv);
}

/* Once peel_const_offset moves an addend into the LDG immediate, the iadd that
 * produced it is dead if every consumer was such a load.  NIR DCE cannot see
 * that (the peel happens at emission), so the add would still be emitted. */
static void mark_peeled_dead(nv_ctx* c, nir_function_impl* impl) {
    c->peel_dead = calloc(c->ndefs ? c->ndefs : 1, 1);
    if (!c->peel_dead)
        return;
    nir_foreach_block(blk, impl) {
        nir_foreach_instr(instr, blk) {
            if (instr->type != nir_instr_type_intrinsic)
                continue;
            nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
            if (intr->intrinsic != nir_intrinsic_load_ssbo)
                continue;
            nir_def* off = intr->src[1].ssa;
            int32_t im = 0;
            if (!off || off->index >= c->ndefs || c->peel_dead[off->index])
                continue;
            if (peel_const_offset(off, &im) == off)
                continue;
            nir_instr* oi = nir_def_instr(off);
            if (!oi || oi->type != nir_instr_type_alu)
                continue;
            bool all = true;
            nir_foreach_use_including_if(use, off) {
                nir_instr* ui = nir_src_use_instr(use);
                if (!ui || ui->type != nir_instr_type_intrinsic) { all = false; break; }
                nir_intrinsic_instr* u = nir_instr_as_intrinsic(ui);
                if (u->intrinsic != nir_intrinsic_load_ssbo ||
                    u->src[1].ssa != off) { all = false; break; }
                int32_t im2 = 0;
                if (peel_const_offset(off, &im2) == off) { all = false; break; }
            }
            if (all)
                c->peel_dead[off->index] = 1;
        }
    }
    nir_foreach_block(blk, impl) {
        nir_foreach_instr(instr, blk) {
            if (instr->type != nir_instr_type_alu)
                continue;
            nir_alu_instr* add = nir_instr_as_alu(instr);
            if (c->peel_dead[add->def.index])
                continue;
            unsigned operand;
            nir_alu_instr* mul = imad_multiply(add, &operand);
            if (mul)
                c->peel_dead[mul->def.index] = 2;
        }
    }
    nir_foreach_block(blk, impl) {
        nir_foreach_instr(instr, blk) {
            if (instr->type != nir_instr_type_intrinsic)
                continue;
            nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
            if (intr->intrinsic != nir_intrinsic_h2f)
                continue;
            unsigned operand;
            int high;
            nir_alu_instr* extract = half_extract(intr->src[0].ssa, &operand, &high);
            if (extract)
                c->peel_dead[extract->def.index] = 3;
        }
    }
}

static void emit_block(nv_ctx* c, nir_block* block) {
    /* pair validity is a runtime property: a block can be entered by a
     * back-edge from a path that never computed the pair, and that branch may
     * be emitted after this block in program order.  Only reuse a pair inside
     * the block that computed it. */
    for (int t = 0; t < c->bp_n; t++)
        c->bp_def[t] = NULL;
    nir_jump_instr* jump = NULL;
    nir_foreach_instr(instr, block) {
        if (c->failed)
            return;
        c->ntmp = 0;
        switch (instr->type) {
        case nir_instr_type_alu: {
            nir_alu_instr* alu = nir_instr_as_alu(instr);
            if (c->peel_dead && alu->def.index < c->ndefs &&
                c->peel_dead[alu->def.index])
                break;
            emit_alu(c, alu);
            break;
        }
        case nir_instr_type_intrinsic:
            emit_intrinsic(c, nir_instr_as_intrinsic(instr)); break;
        case nir_instr_type_jump:
            jump = nir_instr_as_jump(instr); break;
        case nir_instr_type_phi:
        case nir_instr_type_undef:
            break;
        case nir_instr_type_load_const: {
            nir_load_const_instr* lc = nir_instr_as_load_const(instr);
            if (lc->def.bit_size != 64)
                break;   /* 32-bit constants fold into their uses */
            int r = dst_reg(c, &lc->def);
            uint64_t u = lc->value[0].u64;
            e_mov(c, r, nv_imm((uint32_t)u));
            e_mov(c, r + 1, nv_imm((uint32_t)(u >> 32)));
            break;
        }
        default:
            fail(c, "unsupported instruction type %d", instr->type);
            return;
        }
    }
    emit_phi_moves(c, block);
    if (!jump || c->failed)
        return;
    switch (jump->type) {
    case nir_jump_return:
    case nir_jump_halt: {
        /* exited lanes never hold up a BSYNC */
        uint32_t w[4];
        nv_exit(w, ct_branch());
        emit(c, w);
        break;
    }
    case nir_jump_break:
    case nir_jump_continue:
        if (c->nloop_scope == 0) {
            fail(c, "break/continue outside a loop");
            break;
        }
        if (c->loop_uniform[c->nloop_scope - 1]) {
            /* uniform loop: plain branch, no convergence escape */
            int lbl = (jump->type == nir_jump_continue)
                          ? c->loop_head[c->nloop_scope - 1]
                          : c->loop_scope[c->nloop_scope - 1];
            e_bra(c, lbl);
        } else {
            emit_escape(c, c->loop_scope[c->nloop_scope - 1] +
                           (jump->type == nir_jump_continue ? 1 : 0));
        }
        break;
    default:
        fail(c, "unsupported jump type %d", jump->type);
    }
}

static bool list_is_trivial(struct exec_list* list) {
    if (!exec_list_is_singular(list))
        return false;
    nir_cf_node* first = exec_node_data(nir_cf_node, exec_list_get_head(list),
                                        node);
    if (first->type != nir_cf_node_block)
        return false;
    nir_block* b = nir_cf_node_as_block(first);
    if (!exec_list_is_empty(&b->instr_list))
        return false;
    nir_block* succ = b->successors[0];
    if (succ) {
        nir_instr* fi = nir_block_first_instr(succ);
        if (fi && fi->type == nir_instr_type_phi)
            return false;
    }
    return true;
}

/* If `list` is a single block holding exactly one jump instruction, return
 * it; else NULL.  Used to predicate simple `if (cond) break/continue/return;`
 * guards without spending a BSSY barrier (the jump escapes to the enclosing
 * loop scope, which already has one). */
static nir_jump_instr* sole_jump(struct exec_list* list) {
    if (!exec_list_is_singular(list))
        return NULL;
    nir_cf_node* first = exec_node_data(nir_cf_node, exec_list_get_head(list),
                                        node);
    if (first->type != nir_cf_node_block)
        return NULL;
    nir_block* b = nir_cf_node_as_block(first);
    nir_instr* only = NULL;
    nir_foreach_instr(instr, b) {
        if (only != NULL)
            return NULL;
        only = instr;
    }
    if (only != NULL && only->type == nir_instr_type_jump)
        return nir_instr_as_jump(only);
    return NULL;
}

/* Conservative warp-uniform test: a value is uniform if it is constant or
 * derives only from uniforms / workgroup ids.  Lane-dependent sources
 * (local_invocation_id, SSBO data, shuffles, phis) make it divergent.  A
 * uniform `if` splits no lanes, so it needs no BSSY divergence barrier. */
/* threadIdx.x, or threadIdx.x with its low 5 bits cleared: within a warp the
 * first spans 32 consecutive lanes and the second is constant. */
static bool is_warp_lane_expr(nir_def* d) {
    nir_instr* i = d ? nir_def_instr(d) : NULL;
    if (!i)
        return false;
    if (i->type == nir_instr_type_alu) {
        nir_alu_instr* a = nir_instr_as_alu(i);
        switch (a->op) {
        case nir_op_mov: case nir_op_i2i32: case nir_op_u2u32:
        case nir_op_i2i16: case nir_op_u2u16:
            return is_warp_lane_expr(a->src[0].src.ssa);
        case nir_op_iand:
            for (int k = 0; k < 2; k++) {
                nir_instr* ci = nir_def_instr(a->src[k].src.ssa);
                if (ci && ci->type == nir_instr_type_load_const &&
                    (nir_instr_as_load_const(ci)->value[0].u32 & 31u) == 0 &&
                    is_warp_lane_expr(a->src[1 - k].src.ssa))
                    return true;
            }
            return false;
        default:
            return false;
        }
    }
    return i->type == nir_instr_type_intrinsic &&
           nir_instr_as_intrinsic(i)->intrinsic ==
               nir_intrinsic_load_local_invocation_id;
}

static bool is_uniform_def(nir_def* def, int depth) {
    if (depth > 32 || def == NULL)
        return false;
    nir_instr* instr = nir_def_instr(def);
    if (instr == NULL)
        return false;
    switch (instr->type) {
    case nir_instr_type_load_const:
    case nir_instr_type_undef:
        return true;
    case nir_instr_type_intrinsic: {
        nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
        switch (intr->intrinsic) {
        case nir_intrinsic_load_uniform:
        case nir_intrinsic_load_workgroup_id:
        case nir_intrinsic_load_num_workgroups:
        case nir_intrinsic_load_workgroup_size:
        case nir_intrinsic_load_base_workgroup_id:
        case nir_intrinsic_load_base_global_invocation_id:
            return true;
        case nir_intrinsic_load_shared:
            /* a shared load at a warp-uniform address returns the same value
             * for every lane (e.g. si[0] after a reduction), so a ternary on
             * it stays uniform and needs no BSSY divergence scope. */
            return is_uniform_def(intr->src[0].ssa, depth + 1);
        default:
            return false;
        }
    }
    case nir_instr_type_alu: {
        nir_alu_instr* alu = nir_instr_as_alu(instr);
        /* A right shift by >= 5 collapses the 32 lanes of a warp to a single
         * value (e.g. threadIdx.x >> 5 = warp id), so it is warp-uniform even
         * when the source is lane-dependent. */
        if (alu->op == nir_op_ishr || alu->op == nir_op_ushr) {
            nir_def* sh = alu->src[1].src.ssa;
            nir_instr* si = sh ? nir_def_instr(sh) : NULL;
            if (si && si->type == nir_instr_type_load_const &&
                nir_instr_as_load_const(si)->value[0].u32 >= 5) {
                /* Only sound when the shifted value spans at most one warp's
                 * 32 consecutive lanes, i.e. it comes from threadIdx.x (possibly
                 * masked).  An arbitrary lane-dependent value >> 24 (e.g. the
                 * sign-extension of a per-lane int8 scale) does NOT collapse
                 * lanes, and claiming uniformity mis-lowers the enclosing
                 * control flow. */
                nir_def* v = alu->src[0].src.ssa;
                nir_instr* vi = v ? nir_def_instr(v) : NULL;
                /* the frontend wraps threadIdx.x in int(...), so strip the
                 * value-preserving casts before looking for the lane source */
                while (vi && vi->type == nir_instr_type_alu) {
                    nir_op op = nir_instr_as_alu(vi)->op;
                    if (op != nir_op_mov && op != nir_op_i2i32 &&
                        op != nir_op_u2u32)
                        break;
                    v = nir_instr_as_alu(vi)->src[0].src.ssa;
                    vi = v ? nir_def_instr(v) : NULL;
                }
                if (vi && vi->type == nir_instr_type_alu &&
                    nir_instr_as_alu(vi)->op == nir_op_iand)
                    vi = nir_def_instr(nir_instr_as_alu(vi)->src[0].src.ssa);
                /* global tid = blockIdx*bdim + threadIdx.x.  With bdim a
                 * multiple of 32 a warp still spans 32 consecutive values, so
                 * >>5 collapses it just like the bare threadIdx.x form. */
                if (vi && vi->type == nir_instr_type_alu &&
                    nir_instr_as_alu(vi)->op == nir_op_iadd &&
                    1) {
                    nir_alu_instr* add = nir_instr_as_alu(vi);
                    for (int k = 0; k < 2; k++) {
                        if (is_warp_lane_expr(add->src[k].src.ssa) &&
                            is_uniform_def(add->src[1 - k].src.ssa, depth + 1))
                            return true;
                    }
                }
                if (vi && vi->type == nir_instr_type_intrinsic &&
                    nir_instr_as_intrinsic(vi)->intrinsic ==
                        nir_intrinsic_load_local_invocation_id)
                    return true;
            }
        }
        /* `threadIdx.x < C` with C a multiple of 32 splits warps, not lanes:
         * every warp is wholly inside or wholly outside, so the condition is
         * warp-uniform and needs no BSSY (an_build's `if (tid < 256)` guards a
         * body full of __shfl_sync, which the divergent path would drop). */
        if ((alu->op == nir_op_ilt32 || alu->op == nir_op_ige32 ||
             alu->op == nir_op_ult32 || alu->op == nir_op_uge32 ||
             alu->op == nir_op_ilt || alu->op == nir_op_ige ||
             alu->op == nir_op_ult || alu->op == nir_op_uge) &&
            1) {
            for (int k = 0; k < 2; k++) {
                nir_instr* ci = nir_def_instr(alu->src[k].src.ssa);
                if (ci && ci->type == nir_instr_type_load_const &&
                    (nir_instr_as_load_const(ci)->value[0].u32 & 31u) == 0 &&
                    is_warp_lane_expr(alu->src[1 - k].src.ssa))
                    return true;
            }
        }
        unsigned n = nir_op_infos[alu->op].num_inputs;
        for (unsigned i = 0; i < n; i++)
            if (!is_uniform_def(alu->src[i].src.ssa, depth + 1))
                return false;
        return true;
    }
    case nir_instr_type_phi: {
        /* Loop induction phi (e.g. the shared-memory reduction's s =
         * blockDim.x>>1; s; s>>=1) is warp-uniform when its entry inputs are
         * uniform and the back-edge derives from it through uniform ops.
         * Co-inductive: mark in-progress so a re-entrant check of this same
         * phi returns true, then require every source to be uniform.  A
         * uniform loop runs as plain BRA, keeping BAR.SYNC out of any BSSY
         * divergence region (BAR.SYNC inside an armed BSSY does not sync the
         * CTA across warps). */
        static nir_def* inprog[64];
        static int ninprog;
        for (int i = 0; i < ninprog; i++)
            if (inprog[i] == def)
                return true;
        if (ninprog >= 64)
            return false;
        inprog[ninprog++] = def;
        nir_phi_instr* phi = nir_instr_as_phi(instr);
        bool uni = true;
        nir_foreach_phi_src(src, phi) {
            if (!is_uniform_def(src->src.ssa, depth + 1)) {
                uni = false;
                break;
            }
        }
        ninprog--;
        return uni;
    }
    default:
        return false;
    }
}

static bool branch_value_only(nir_block* b) {
    nir_foreach_instr(instr, b) {
        if (instr->type == nir_instr_type_jump)
            return false;
        if (instr->type == nir_instr_type_intrinsic) {
            nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
            switch (intr->intrinsic) {
            case nir_intrinsic_load_shared:
            case nir_intrinsic_load_ssbo:
            case nir_intrinsic_load_uniform:
            case nir_intrinsic_load_workgroup_id:
            case nir_intrinsic_load_num_workgroups:
            case nir_intrinsic_load_workgroup_size:
            case nir_intrinsic_load_local_invocation_id:
            case nir_intrinsic_load_global_invocation_id:
                break;
            default:
                return false;
            }
        }
    }
    return true;
}

/* The value-select path emits BOTH arms unconditionally, but the register
 * allocator sized their live ranges as if the arms were mutually exclusive.
 * If any def shares a register across the arms, the second arm clobbers the
 * first and the resolving SEL reads the wrong value (observed: Q4_K j<4
 * picking up the j>=4 arm's min instead of its scale).  Fall back to the
 * branch form in that case. */
static bool arms_regs_disjoint(nv_ctx* c, nir_block* tb, nir_block* eb) {
    uint8_t seen[256];
    memset(seen, 0, sizeof seen);
    nir_foreach_instr(instr, tb) {
        if (instr->type == nir_instr_type_alu) {
            nir_def* d = &nir_instr_as_alu(instr)->def;
            /* folded fneg/fabs have no register by design */
            if (c->fold[d->index])
                continue;
            int r = dst_reg(c, d);
            if (r >= 0 && r < 256)
                for (unsigned k = 0; k < nreg_of(d); k++)
                    seen[r + k] = 1;
        } else if (instr->type == nir_instr_type_intrinsic) {
            nir_def* d = &nir_instr_as_intrinsic(instr)->def;
            int r = dst_reg(c, d);
            if (r >= 0 && r < 256)
                for (unsigned k = 0; k < nreg_of(d); k++)
                    seen[r + k] = 1;
        }
    }
    nir_foreach_instr(instr, eb) {
        nir_def* d = NULL;
        if (instr->type == nir_instr_type_alu)
            d = &nir_instr_as_alu(instr)->def;
        else if (instr->type == nir_instr_type_intrinsic)
            d = &nir_instr_as_intrinsic(instr)->def;
        if (!d || c->fold[d->index])
            continue;
        int r = dst_reg(c, d);
        if (r < 0 || r >= 256)
            continue;
        for (unsigned k = 0; k < nreg_of(d); k++)
            if (seen[r + k])
                return false;
    }
    return true;
}

static void emit_if(nv_ctx* c, nir_if* nif) {
    c->ntmp = 0;
    /* value-select ternary `cond ? a : b`: when both arms only produce a
     * value (loads/alu, no stores/jumps/barriers) feeding a single phi, emit
     * both arms unconditionally and resolve the phi with one predicated SEL.
     * This avoids a BSSY scope and the branch-end phi moves, which on GA10B
     * mis-resolve a single-lane (tid==0) select. */
    nir_block* tb = nir_if_last_then_block(nif);
    nir_block* eb = nir_if_last_else_block(nif);
    nir_block* merge_blk = tb->successors[0];
    bool else_empty = exec_list_is_empty(&nif->else_list);
    /* NIR keeps an instruction-less else BLOCK for a missing else, so the
     * list is not empty even though the arm is. */
    if (!else_empty && exec_list_is_singular(&nif->else_list)) {
        nir_block* eb0 = nir_if_last_else_block(nif);
        else_empty = eb0 && exec_list_is_empty(&eb0->instr_list);
    }
    if (exec_list_is_singular(&nif->then_list) &&
        merge_blk &&
        (else_empty ||
         (exec_list_is_singular(&nif->else_list) && merge_blk == eb->successors[0])) &&
        branch_value_only(tb) && (else_empty || branch_value_only(eb)) &&
        (else_empty || arms_regs_disjoint(c, tb, eb))) {
        /* value-select: both branches only compute values, merged by phis.
           Lower every phi to a predicated SEL (no divergent BSSY region,
           whose single-lane phi resolution mis-selects on GA10B). */
        int nphi = 0;
        bool ok = true;
        nir_foreach_phi(p, merge_blk) {
            nphi++;
            if (p->def.num_components != 1) { ok = false; break; }
            nir_def* tsrc = NULL;
            nir_def* esrc = NULL;
            nir_foreach_phi_src(ps, p) {
                if (ps->pred == tb) tsrc = ps->src.ssa;
                else esrc = ps->src.ssa;
            }
            if (!tsrc || !esrc) { ok = false; break; }
        }
        if (ok && nphi > 0) {
            pred_for_cond(c, nif->condition.ssa, get_opnd(c, nif->condition.ssa, 0));
            pred_forget_all(c);
            c->pred_depth++;
            emit_cf_list(c, &nif->then_list);
            emit_cf_list(c, &nif->else_list);
            c->pred_depth--;
            pred_forget_all(c);
            nir_foreach_phi(p, merge_blk) {
                nir_def* tsrc = NULL;
                nir_def* esrc = NULL;
                nir_foreach_phi_src(ps, p) {
                    if (ps->pred == tb) tsrc = ps->src.ssa;
                    else esrc = ps->src.ssa;
                }
                int dr = dst_reg(c, &p->def);
                uint32_t w[4];
                nv_sel(w, (uint8_t)dr, s_reg(c, get_opnd(c, tsrc, 0)),
                       s_any(get_opnd(c, esrc, 0)), nv_p(c->pred_depth),
                       ct_alu());
                emit(c, w);
            }
            return;
        }
    }
    /* fast path: one branch is a single jump (break/continue/return).  The
     * loop-exit `if (i >= n) break; else { body }` (or its inverse) lowers to
     * this every for-loop; predicate the jump instead of spending a BSSY
     * scope, since the jump escapes to the loop scope which already has one. */
    nir_jump_instr* sj = sole_jump(&nif->then_list);
    nir_jump_instr* ej = sole_jump(&nif->else_list);
    nir_jump_instr* j = NULL;
    nv_pred guard = nv_pt();
    struct exec_list* body = NULL;
    if (sj != NULL && (sj->type == nir_jump_return || sj->type == nir_jump_halt ||
                       ((sj->type == nir_jump_break || sj->type == nir_jump_continue) &&
                        c->nloop_scope > 0))) {
        j = sj; guard = nv_p(0); body = &nif->else_list;
    } else if (ej != NULL && (ej->type == nir_jump_return || ej->type == nir_jump_halt ||
                              ((ej->type == nir_jump_break || ej->type == nir_jump_continue) &&
                               c->nloop_scope > 0))) {
        j = ej; guard = nv_pn(0); body = &nif->then_list;
    }
    if (j != NULL) {
        pred_for_cond(c, nif->condition.ssa, get_opnd(c, nif->condition.ssa, 0));
        if (j->type == nir_jump_return || j->type == nir_jump_halt) {
            uint32_t w[4];
            nv_exit(w, ct_branch());
            nv_set_guard(w, guard);
            emit(c, w);
        } else {
            int top = c->nloop_scope - 1;
            if (c->loop_uniform[top]) {
                int lbl = (j->type == nir_jump_continue)
                              ? c->loop_head[top] : c->loop_scope[top];
                e_bra_if(c, lbl, guard);
            } else {
                emit_escape_guarded(c, c->loop_scope[top] +
                                    (j->type == nir_jump_continue ? 1 : 0),
                                    guard);
            }
        }
        emit_cf_list(c, body);
        return;
    }
    /* `if (cond) { body }` with an empty else that falls straight out of the
     * kernel: nvcc emits a predicated EXIT here, not a BSSY/BSYNC pair.  GA10B
     * mis-resolves that convergence for some warp slots and silently drops
     * lanes from the body (whole warps, or every lane but lane 0). */
    if (else_empty && merge_blk) {
        nir_instr* only = NULL;
        int ninstr = 0;
        nir_foreach_instr(instr, merge_blk) {
            only = instr;
            ninstr++;
        }
        bool straight_exit =
            merge_blk == nir_impl_last_block(c->impl) ||
            (ninstr == 1 && only->type == nir_instr_type_jump &&
             (nir_instr_as_jump(only)->type == nir_jump_return ||
              nir_instr_as_jump(only)->type == nir_jump_halt));
        if (straight_exit) {
            pred_for_cond(c, nif->condition.ssa, get_opnd(c, nif->condition.ssa, 0));
            uint32_t w[4];
            nv_exit(w, ct_branch());
            nv_set_guard(w, nv_pn(c->pred_depth));
            emit(c, w);
            emit_cf_list(c, &nif->then_list);
            return;
        }
    }
    /* A straight-line then-body with no barrier/shuffle/exit needs no
     * convergence barrier either: the predicated branch alone is correct,
     * and GA10B's BSSY/BSYNC form silently drops every lane but lane 0
     * (measured on gqa2's `if (lane < nd) pa[wid][lane*4+k] = ...`). */
    bool straight_safe = list_is_trivial(&nif->else_list);
    if (straight_safe) {
        /* nested cf handles its own divergence; only a barrier/shuffle/IMMA
         * or an escape out of the if needs the convergence barrier */
        struct exec_list* tl = &nif->then_list;
        foreach_list_typed(nir_cf_node, tn2, node, tl) {
            if (tn2->type == nir_cf_node_if) { straight_safe = false; break; }
            if (tn2->type == nir_cf_node_loop) {
                nir_loop* lp = nir_cf_node_as_loop(tn2);
                nir_foreach_block_in_cf_node(blk2, tn2) {
                    nir_instr* ins2;
                    nir_foreach_instr(ins2, blk2) {
                        if (ins2->type == nir_instr_type_jump) {
                            nir_jump_instr* j2 = nir_instr_as_jump(ins2);
                            if (j2->type == nir_jump_return ||
                                j2->type == nir_jump_halt) straight_safe = false;
                        }
                        if (ins2->type != nir_instr_type_intrinsic) continue;
                        nir_intrinsic_instr* ii = nir_instr_as_intrinsic(ins2);
                        if (ii->intrinsic == nir_intrinsic_barrier ||
                            ii->intrinsic == nir_intrinsic_shuffle ||
                            ii->intrinsic == nir_intrinsic_shuffle_xor ||
                            ii->intrinsic == nir_intrinsic_shuffle_up ||
                            ii->intrinsic == nir_intrinsic_shuffle_down ||
                            ii->intrinsic == nir_intrinsic_imma ||
                            ii->intrinsic == nir_intrinsic_imma8)
                            straight_safe = false;
                    }
                }
                (void)lp;
                continue;
            }
            if (tn2->type != nir_cf_node_block) { straight_safe = false; break; }
            nir_block* tb = nir_cf_node_as_block(tn2);
            if (nir_block_ends_in_jump(tb)) { straight_safe = false; break; }
            nir_instr* ins;
            nir_foreach_instr(ins, tb) {
                if (ins->type == nir_instr_type_jump ||
                    ins->type == nir_instr_type_phi) { straight_safe = false; break; }
                if (ins->type != nir_instr_type_intrinsic) continue;
                nir_intrinsic_instr* ii = nir_instr_as_intrinsic(ins);
                if (ii->intrinsic == nir_intrinsic_barrier ||
                    ii->intrinsic == nir_intrinsic_shuffle ||
                    ii->intrinsic == nir_intrinsic_shuffle_xor ||
                    ii->intrinsic == nir_intrinsic_shuffle_up ||
                    ii->intrinsic == nir_intrinsic_shuffle_down ||
                    ii->intrinsic == nir_intrinsic_imma ||
                    ii->intrinsic == nir_intrinsic_imma8)
                    straight_safe = false;
            }
        }
    }
    /* uniform condition: no lane splits, so a plain conditional branch needs
     * no BSSY divergence barrier (the body's own nested cf handles any
     * divergence inside it).  This keeps barrier depth low on if(vec) etc. */
    if (straight_safe && c->store_guard < 0 &&
        !is_uniform_def(nif->condition.ssa, 0)) {
        /* nvcc: @P6-predicated stores, no branch, no BSSY.  P6 is reserved so
         * comparisons/selects inside the body (which use P0..P5) cannot
         * clobber the guard. */
        pred_from_bool_at(c, get_opnd(c, nif->condition.ssa, 0), 6);
        c->store_guard = 6;
        emit_cf_list(c, &nif->then_list);
        c->store_guard = -1;
        return;
    }
    if (is_uniform_def(nif->condition.ssa, 0) || straight_safe) {
        pred_for_cond(c, nif->condition.ssa, get_opnd(c, nif->condition.ssa, 0));
        int merge = nv_asm_label(c->out);
        bool else_trivial = list_is_trivial(&nif->else_list);
        int else_label = else_trivial ? merge : nv_asm_label(c->out);
        e_bra_if(c, else_label, nv_pn(0));
        emit_cf_list(c, &nif->then_list);
        if (!else_trivial) {
            if (!nir_block_ends_in_jump(nir_if_last_then_block(nif)))
                e_bra(c, merge);
            nv_asm_bind(c->out, else_label);
            emit_cf_list(c, &nif->else_list);
        }
        nv_asm_bind(c->out, merge);
        return;
    }
    pred_for_cond(c, nif->condition.ssa, get_opnd(c, nif->condition.ssa, 0));
    int d = push_scope(c);
    if (c->failed)
        return;
    int merge = c->scope[d].merge;
    bool else_trivial = list_is_trivial(&nif->else_list);
    int else_label = else_trivial ? merge : nv_asm_label(c->out);
    e_bra_if(c, else_label, nv_pn(0));
    emit_cf_list(c, &nif->then_list);
    if (!else_trivial) {
        if (!nir_block_ends_in_jump(nir_if_last_then_block(nif)))
            e_bra(c, merge);
        nv_asm_bind(c->out, else_label);
        emit_cf_list(c, &nif->else_list);
    }
    if (!c->failed)
        pop_scope(c);
}

/* Does this loop body contain an explicit `continue` jump (one that targets
 * THIS loop, not a nested loop)?  Only such jumps need the continue BSSY
 * scope; a plain for-loop reaches its increment by fall-through and needs
 * just the break scope.  Descend into ifs but stop at nested loops. */
static bool cf_has_continue(struct exec_list* list) {
    foreach_list_typed(nir_cf_node, node, node, list) {
        if (node->type == nir_cf_node_block) {
            nir_block* b = nir_cf_node_as_block(node);
            nir_foreach_instr(instr, b)
                if (instr->type == nir_instr_type_jump &&
                    nir_instr_as_jump(instr)->type == nir_jump_continue)
                    return true;
        } else if (node->type == nir_cf_node_if) {
            nir_if* nif = nir_cf_node_as_if(node);
            if (cf_has_continue(&nif->then_list) ||
                cf_has_continue(&nif->else_list))
                return true;
        }
    }
    return false;
}

static void emit_loop(nv_ctx* c, nir_loop* loop) {
    /* A warp-uniform loop (exit condition uniform across the warp, e.g. the
     * grid-stride `for (i = warp; i < N; i += nw)`) splits no lanes, so it
     * needs no BSSY/BSYNC — a plain BRA back-edge suffices.  Emitting a BSYNC
     * for it deadlocks the warp at the loop exit.  Only divergent loops (lane
     * -dependent induction, e.g. `j = lane`) get a convergence scope. */
    /* The loop's exit-condition if is the first if cf-node in the body; a
     * leading header block (e.g. the reduction's induction setup) may precede
     * it, so scan past blocks rather than requiring the very first node. */
    nir_if* cond_if = NULL;
    nir_cf_node* cond_node = NULL;
    foreach_list_typed(nir_cf_node, n, node, &loop->body) {
        if (n->type == nir_cf_node_if) {
            cond_node = n;
            cond_if = nir_cf_node_as_if(n);
            break;
        }
        if (n->type != nir_cf_node_block)
            break;
    }
    if (cond_if && is_uniform_def(cond_if->condition.ssa, 0)) {
        int exit = nv_asm_label(c->out);
        int head = nv_asm_label(c->out);
        nv_asm_bind(c->out, head);
        c->loop_scope[c->nloop_scope] = exit;   /* break target = exit label */
        c->loop_head[c->nloop_scope] = head;
        c->loop_uniform[c->nloop_scope] = 1;
        c->nloop_scope++;
        emit_cf_list(c, &loop->body);
        if (c->failed)
            return;
        if (nir_loop_has_continue_construct(loop))
            emit_cf_list(c, &loop->continue_list);
        c->nloop_scope--;
        e_bra(c, head);
        nv_asm_bind(c->out, exit);
        return;
    }
    /* divergent loop: break scope armed once + continue scope re-armed every
     * iteration to reconverge lanes at the back-edge (nvcc re-arms the inner
     * convergence barrier each iteration). */
    int b = push_scope(c);
    int head = nv_asm_label(c->out);
    nv_asm_bind(c->out, head);
    push_scope(c);
    if (c->failed)
        return;
    c->loop_scope[c->nloop_scope] = b;
    c->loop_head[c->nloop_scope] = head;
    c->loop_uniform[c->nloop_scope] = 0;
    c->nloop_scope++;
    emit_cf_list(c, &loop->body);
    if (c->failed)
        return;
    pop_scope(c);
    if (nir_loop_has_continue_construct(loop))
        emit_cf_list(c, &loop->continue_list);
    c->nloop_scope--;
    e_bra(c, head);
    if (!c->failed)
        pop_scope(c);
}

static void emit_cf_list(nv_ctx* c, struct exec_list* list) {
    foreach_list_typed(nir_cf_node, node, node, list) {
        if (c->failed)
            return;
        switch (node->type) {
        case nir_cf_node_block:
            emit_block(c, nir_cf_node_as_block(node)); break;
        case nir_cf_node_if:
            emit_if(c, nir_cf_node_as_if(node)); break;
        case nir_cf_node_loop:
            emit_loop(c, nir_cf_node_as_loop(node)); break;
        default:
            fail(c, "unsupported cf node %d", node->type);
        }
    }
}

/* ---- liveness + register allocation ------------------------------------- */
/* Pass 1: number every instruction, block end (phi copies) and loop extent in
 * emission order. */
static void number_list(nv_ctx* c, struct exec_list* list) {
    foreach_list_typed(nir_cf_node, node, node, list) {
        switch (node->type) {
        case nir_cf_node_block: {
            nir_block* block = nir_cf_node_as_block(node);
            nir_foreach_instr(instr, block)
                instr->index = c->pos++;
            c->block_end[block->index] = c->pos++;
            break;
        }
        case nir_cf_node_if: {
            nir_if* nif = nir_cf_node_as_if(node);
            number_list(c, &nif->then_list);
            number_list(c, &nif->else_list);
            break;
        }
        case nir_cf_node_loop: {
            nir_loop* loop = nir_cf_node_as_loop(node);
            unsigned l = c->nloops++;
            if (c->loop_start) c->loop_start[l] = c->pos;
            number_list(c, &loop->body);
            number_list(c, &loop->continue_list);
            if (c->loop_end) c->loop_end[l] = c->pos - 1;
            break;
        }
        default:
            break;
        }
    }
}

static uint32_t def_start(nv_ctx* c, nir_def* d) {
    nir_instr* in = nir_def_instr(d);
    uint32_t s = in->index;
    if (in->type == nir_instr_type_phi) {
        nir_foreach_phi_src(ps, nir_instr_as_phi(in)) {
            uint32_t p = c->block_end[ps->pred->index];
            if (p < s) s = p;
        }
    }
    return s;
}

/* The value of `d` is needed (or written) at `pos`.  A value that enters a
 * loop from outside stays live for the whole loop. */
static void touch(nv_ctx* c, nir_def* d, uint32_t pos) {
    uint32_t dummy;
    if (def_const(d, 0, &dummy))
        return;
    if (d->bit_size != 32 && d->bit_size != 64) {
        fail(c, "unsupported %u-bit value (def %u)", d->bit_size, d->index);
        return;
    }
    interval* iv = &c->iv[d->index];
    if (!iv->ncomp) {
        nir_instr* di = nir_def_instr(d);
        /* an fp64 scalar occupies two consecutive even-aligned GPRs */
        iv->ncomp = nreg_of(d);
        if (d->bit_size == 64)
            iv->align = 2;
        iv->def = d->index;
        iv->start = iv->end = def_start(c, d);
        if (di && di->type == nir_instr_type_intrinsic) {
            nir_intrinsic_instr* ii = nir_instr_as_intrinsic(di);
            if (ii->intrinsic == nir_intrinsic_imma ||
                ii->intrinsic == nir_intrinsic_imma8)
                iv->align = 4;
            /* a wide LDG writes a consecutive aligned register run */
            if (ii->intrinsic == nir_intrinsic_load_ssbo &&
                ii->def.num_components == 4)
                iv->align = 4;
            if (ii->intrinsic == nir_intrinsic_load_ssbo &&
                ii->def.num_components == 2)
                iv->align = 2;
            if (ii->intrinsic == nir_intrinsic_load_shared &&
                ii->def.num_components == 4)
                iv->align = 4;
            if (ii->intrinsic == nir_intrinsic_load_shared &&
                ii->def.num_components == 2)
                iv->align = 2;
        }
    }
    if (pos > iv->end)
        iv->end = pos;
    for (int i = 0; i < c->loop_sp; i++) {
        unsigned l = c->loop_stack[i];
        if (iv->start < c->loop_start[l]) {
            if (c->loop_end[l] > iv->end)
                iv->end = c->loop_end[l];
            break;
        }
    }
}

struct use_state { nv_ctx* c; uint32_t pos; };

static bool use_cb(nir_src* src, void* state) {
    struct use_state* u = (struct use_state*)state;
    nir_def* d = src->ssa;
    if (u->c->peel_dead[d->index] == 2) {
        /* The multiply's operands stay live until its fused consumer. */
        nir_alu_instr* mul = nir_instr_as_alu(nir_def_instr(d));
        touch(u->c, mul->src[0].src.ssa, u->pos);
        touch(u->c, mul->src[1].src.ssa, u->pos);
        return true;
    }
    if (u->c->peel_dead[d->index] == 3) {
        unsigned operand;
        int high;
        nir_alu_instr* extract = half_extract(d, &operand, &high);
        touch(u->c, extract->src[operand].src.ssa, u->pos);
        return true;
    }
    /* a folded modifier is read as its operand, at the user's position */
    if (u->c->fold[d->index])
        d = nir_instr_as_alu(nir_def_instr(d))->src[0].src.ssa;
    touch(u->c, d, u->pos);
    nir_instr* ui = nir_src_use_instr(src);
    if (ui && ui->type == nir_instr_type_intrinsic) {
        nir_intrinsic_instr* ii = nir_instr_as_intrinsic(ui);
        if (ii->intrinsic == nir_intrinsic_store_shared &&
            ii->src[0].ssa == d && d->index < u->c->ndefs) {
            unsigned need = d->num_components == 4 ? 4 :
                            d->num_components == 2 ? 2 : 0;
            if (need > u->c->iv[d->index].align)
                u->c->iv[d->index].align = need;
        }
    }
    return true;
}

static bool is_fmod(nir_def* d) {
    nir_instr* in = nir_def_instr(d);
    return in->type == nir_instr_type_alu &&
           (nir_instr_as_alu(in)->op == nir_op_fneg ||
            nir_instr_as_alu(in)->op == nir_op_fabs);
}

/* An fneg / fabs whose every user can take it as a source modifier needs no
 * instruction.  The accepted forms are the ones nvcc itself emits: any
 * modifier on FADD sources, |x| on one FMUL factor, negation on FFMA. */
static void mark_folds(nv_ctx* c, nir_function_impl* impl) {
    nir_foreach_block(block, impl) {
        nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_alu)
                continue;
            nir_alu_instr* m = nir_instr_as_alu(instr);
            uint32_t k;
            if (!is_fmod(&m->def) || m->def.num_components != 1 ||
                m->def.bit_size != 32 ||
                def_const(m->src[0].src.ssa, m->src[0].swizzle[0], &k))
                continue;
            bool ok = false;
            nir_foreach_use_including_if(use, &m->def) {
                ok = false;
                if (nir_src_is_if(use) ||
                    nir_src_use_instr(use)->type != nir_instr_type_alu)
                    break;
                nir_alu_instr* u = nir_instr_as_alu(nir_src_use_instr(use));
                if (u->def.num_components != 1)
                    break;
                if (u->op == nir_op_fadd || u->op == nir_op_fsub ||
                    u->op == nir_op_fmin || u->op == nir_op_fmax ||
                    u->op == nir_op_flt || u->op == nir_op_fge ||
                    u->op == nir_op_feq || u->op == nir_op_fneu ||
                    u->op == nir_op_fneo || u->op == nir_op_fequ ||
                    u->op == nir_op_fltu || u->op == nir_op_fgeu) {
                    /* FMNMX and FSETP take |x| / -x on both sources, exactly
                     * as nvcc emits them */
                    ok = true;
                } else if (u->op == nir_op_fmul) {
                    unsigned other = &u->src[0].src == use ? 1 : 0;
                    ok = m->op == nir_op_fabs && !is_fmod(u->src[other].src.ssa);
                } else if (u->op == nir_op_ffma) {
                    ok = m->op == nir_op_fneg;
                }
                if (!ok)
                    break;
            }
            if (ok)
                c->fold[m->def.index] = m->op == nir_op_fneg ? FOLD_NEG : FOLD_ABS;
        }
    }
}

/* Pass 2: build one live interval per value. */
static void liveness_list(nv_ctx* c, struct exec_list* list) {
    foreach_list_typed(nir_cf_node, node, node, list) {
        if (c->failed)
            return;
        switch (node->type) {
        case nir_cf_node_block: {
            nir_block* block = nir_cf_node_as_block(node);
            nir_foreach_instr(instr, block) {
                nir_def* def = nir_instr_def(instr);
                if (def && !c->fold[def->index])
                    touch(c, def, instr->index);
                if (instr->type == nir_instr_type_phi)
                    continue;
                struct use_state u = { c, instr->index };
                nir_foreach_src(instr, use_cb, &u);
            }
            uint32_t end = c->block_end[block->index];
            for (int s = 0; s < 2; s++) {
                nir_block* succ = block->successors[s];
                if (!succ)
                    continue;
                nir_foreach_phi(phi, succ) {
                    nir_foreach_phi_src(ps, phi) {
                        if (ps->pred != block)
                            continue;
                        touch(c, ps->src.ssa, end);
                        touch(c, &phi->def, end);
                    }
                }
            }
            break;
        }
        case nir_cf_node_if: {
            nir_if* nif = nir_cf_node_as_if(node);
            nir_block* prev = nir_cf_node_as_block(nir_cf_node_prev(node));
            touch(c, nif->condition.ssa, c->block_end[prev->index]);
            liveness_list(c, &nif->then_list);
            liveness_list(c, &nif->else_list);
            break;
        }
        case nir_cf_node_loop: {
            nir_loop* loop = nir_cf_node_as_loop(node);
            if (c->loop_sp >= NV_MAX_SCOPE) {
                fail(c, "loops nested deeper than %d", NV_MAX_SCOPE);
                return;
            }
            c->loop_stack[c->loop_sp++] = c->loop_iter++;
            liveness_list(c, &loop->body);
            liveness_list(c, &loop->continue_list);
            c->loop_sp--;
            break;
        }
        default:
            break;
        }
    }
}

static int iv_cmp(const void* a, const void* b) {
    const interval* x = (const interval*)a;
    const interval* y = (const interval*)b;
    if (x->start != y->start)
        return x->start < y->start ? -1 : 1;
    return x->def < y->def ? -1 : (x->def > y->def);
}

static int alloc_run(nv_ctx* c, unsigned n, unsigned align) {
    if (align < 1) align = 1;
    int r0 = (c->first_alloc + (int)align - 1) & ~((int)align - 1);
    for (int r = r0; r + (int)n <= NV_GPR_LIMIT; r += (int)align) {
        unsigned k = 0;
        while (k < n && !c->used[r + k]) k++;
        if (k < n) {
            r += (int)k;
            r = (r + (int)align - 1) & ~((int)align - 1);
            continue;
        }
        memset(c->used + r, 1, n);
        if (r + (int)n > c->max_reg)
            c->max_reg = r + (int)n;
        return r;
    }
    return -1;
}

/* Linear scan without spilling: a value never shares a register with one that
 * is still read by the instruction defining it. */
/* IMMA reads A from a 4-aligned consecutive register run.  When the allocator
 * scatters the four fragments the emitter must MOV them into a window (five
 * MOVs per IMMA, ~109 in q4k_gemvr's executed path vs nvcc's ~0).  Allocate each
 * A group as one 4-register run spanning the union of its members' live ranges
 * so the fragments are computed in place and the copy disappears. */
static void group_imma_a(nv_ctx* c, unsigned n) {
    for (unsigned i = 0; i < n; i++) { c->iv[i].grp = -1; c->iv[i].slot = 0; }
    c->grp_leader = malloc((n ? n : 1) * sizeof(int));
    c->grp_slot = malloc((n ? n : 1) * sizeof(int));
    if (!c->grp_leader || !c->grp_slot) return;
    for (unsigned i = 0; i < n; i++) { c->grp_leader[i] = -1; c->grp_slot[i] = 0; }
    if (!c->impl) return;
    int gid = 0;
    nir_foreach_block(block, c->impl) {
        nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic) continue;
            nir_intrinsic_instr* ii = nir_instr_as_intrinsic(instr);
            if (ii->intrinsic != nir_intrinsic_imma &&
                ii->intrinsic != nir_intrinsic_imma8) continue;
            unsigned idx[4];
            int ok = 1;
            for (int k = 0; k < 4; k++) {
                nir_def* d = ii->src[k].ssa;
                if (!d || d->num_components != 1 || d->bit_size != 32) { ok = 0; break; }
                if (d->index >= c->ndefs || !c->iv[d->index].ncomp) { ok = 0; break; }
                idx[k] = d->index;
                for (int q = 0; q < k; q++) if (idx[q] == idx[k]) { ok = 0; break; }
                if (!ok) break;
            }
            if (!ok) continue;
            uint32_t lo = 0xffffffffu, hi = 0;
            for (int k = 0; k < 4; k++) {
                interval* v = &c->iv[idx[k]];
                if (v->grp >= 0) { ok = 0; break; }
                if (v->start < lo) lo = v->start;
                if (v->end > hi) hi = v->end;
            }
            if (!ok) continue;
            /* merge into the first member; the others are dropped from the
             * scan and mapped to base+slot afterwards */
            interval* g = &c->iv[idx[0]];
            g->ncomp = 4; g->align = 4; g->start = lo; g->end = hi;
            g->grp = gid; g->slot = 0;
            c->grp_leader[idx[0]] = (int)idx[0];
            c->grp_slot[idx[0]] = 0;
            for (int k = 1; k < 4; k++) {
                c->iv[idx[k]].grp = gid;
                c->iv[idx[k]].slot = k;
                c->iv[idx[k]].ncomp = 0;      /* removed from the scan */
                c->grp_leader[idx[k]] = (int)idx[0];
                c->grp_slot[idx[k]] = k;
            }
            gid++;
            /* B is a 2-aligned consecutive pair; group it the same way */
            unsigned bidx[2];
            int bok = 1;
            for (int k = 0; k < 2; k++) {
                nir_def* d = ii->src[4 + k].ssa;
                if (!d || d->num_components != 1 || d->bit_size != 32) { bok = 0; break; }
                if (d->index >= c->ndefs || !c->iv[d->index].ncomp) { bok = 0; break; }
                bidx[k] = d->index;
                if (k && bidx[0] == bidx[1]) { bok = 0; break; }
                if (c->iv[d->index].grp >= 0) { bok = 0; break; }
            }
            if (bok) {
                uint32_t blo = 0xffffffffu, bhi = 0;
                for (int k = 0; k < 2; k++) {
                    interval* v = &c->iv[bidx[k]];
                    if (v->start < blo) blo = v->start;
                    if (v->end > bhi) bhi = v->end;
                }
                interval* g2 = &c->iv[bidx[0]];
                g2->ncomp = 2; g2->align = 2; g2->start = blo; g2->end = bhi;
                g2->grp = gid; g2->slot = 0;
                c->grp_leader[bidx[0]] = (int)bidx[0];
                c->grp_slot[bidx[0]] = 0;
                c->iv[bidx[1]].grp = gid;
                c->iv[bidx[1]].slot = 1;
                c->iv[bidx[1]].ncomp = 0;
                c->grp_leader[bidx[1]] = (int)bidx[0];
                c->grp_slot[bidx[1]] = 1;
                gid++;
            }
        }
    }
}

/* A scalar mov that re-reads one component of an already-live value is a
 * rename, not a computation.  Merged wide loads arrive as a vector plus one
 * mov per channel, so without this every LDG.64/.128 buys back its saving in
 * MOVs.  Map the mov onto the source's run and extend the source's live range
 * over the mov's uses so the allocator cannot hand the register to anyone
 * else while the alias is still read. */
static void group_mov_alias(nv_ctx* c, unsigned n) {
    if (!c->impl || !c->grp_leader)
        return;
    c->mov_alias = calloc(n ? n : 1, 1);
    if (!c->mov_alias)
        return;
    nir_foreach_block(block, c->impl) {
        nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_alu)
                continue;
            nir_alu_instr* a = nir_instr_as_alu(instr);
            if (a->op != nir_op_mov || a->def.num_components != 1 ||
                a->def.bit_size != 32)
                continue;
            unsigned di = a->def.index;
            if (di >= n || !c->iv[di].ncomp || c->iv[di].grp >= 0)
                continue;
            nir_def* s = a->src[0].src.ssa;
            if (!s || s->bit_size != 32)
                continue;
            unsigned sw = a->src[0].swizzle[0];
            if (sw >= s->num_components)
                continue;
            unsigned si = s->index;
            if (si >= n || si == di)
                continue;
            /* follow an already-collapsed rename so a copy chain flattens in
             * one walk instead of one level per iteration */
            unsigned base = si, slot = sw;
            if (c->mov_alias[si]) {
                slot += (unsigned)c->grp_slot[si];
                base = (unsigned)c->grp_leader[si];
            }
            if (base >= n || !c->iv[base].ncomp || slot >= c->iv[base].ncomp)
                continue;
            if (c->grp_leader[base] >= 0 && (unsigned)c->grp_leader[base] != base)
                continue;
            interval* v = &c->iv[base];
            interval* m = &c->iv[di];
            if (m->end > v->end)
                v->end = m->end;
            m->ncomp = 0;
            c->grp_leader[di] = (int)base;
            c->grp_slot[di] = (int)slot;
            c->mov_alias[di] = 1;
        }
    }
}

static void assign_registers(nv_ctx* c) {
    /* group before compaction: the pass indexes c->iv by def index */
    group_imma_a(c, c->ndefs);
    group_mov_alias(c, c->ndefs);
    unsigned n = 0;
    for (unsigned i = 0; i < c->ndefs; i++)
        if (c->iv[i].ncomp)
            c->iv[n++] = c->iv[i];
    qsort(c->iv, n, sizeof(interval), iv_cmp);

    unsigned* active = malloc((n ? n : 1) * sizeof(unsigned));
    unsigned nactive = 0;
    for (unsigned i = 0; i < n && !c->failed; i++) {
        interval* iv = &c->iv[i];
        unsigned keep = 0;
        for (unsigned k = 0; k < nactive; k++) {
            interval* a = &c->iv[active[k]];
            if (a->end < iv->start)
                memset(c->used + c->def_reg[a->def], 0, a->ncomp);
            else
                active[keep++] = active[k];
        }
        nactive = keep;
        int r = alloc_run(c, iv->ncomp, iv->align);
        if (r < 0) {
            fail(c, "out of GPRs (%u values live at once)", nactive);
            break;
        }
        c->def_reg[iv->def] = r;
        active[nactive++] = i;
    }
    /* map the dropped group members onto leader base + slot */
    if (c->grp_leader) {
        for (unsigned i = 0; i < c->ndefs; i++)
            if (c->grp_leader[i] >= 0)
                c->def_reg[i] = c->def_reg[c->grp_leader[i]] + c->grp_slot[i];
        free(c->grp_leader); c->grp_leader = NULL;
        free(c->grp_slot); c->grp_slot = NULL;
    }
    free(active);
}

static bool scan_block_cb(nv_ctx* c, nir_block* block, bool* has_jump) {
    nir_foreach_instr(instr, block) {
        if (instr->type == nir_instr_type_jump) {
            nir_jump_type t = nir_instr_as_jump(instr)->type;
            if (t == nir_jump_break || t == nir_jump_continue)
                *has_jump = true;
        } else if (instr->type == nir_instr_type_intrinsic) {
            nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
            if (intr->intrinsic == nir_intrinsic_load_ssbo)
                c->ssbo_used[ssbo_block(c, intr->src[0])] = 1;
            else if (intr->intrinsic == nir_intrinsic_store_ssbo)
                c->ssbo_used[ssbo_block(c, intr->src[1])] = 1;
            else if (intr->intrinsic == nir_intrinsic_ssbo_atomic)
                c->ssbo_used[ssbo_block(c, intr->src[0])] = 1;
        }
    }
    return !c->failed;
}

/* ---- top-level compile -------------------------------------------------- */
static nv_be_test_hook_fn s_test_hook;
static void* s_test_hook_user;

void nv_be_set_test_hook(nv_be_test_hook_fn fn, void* user) {
    s_test_hook = fn;
    s_test_hook_user = user;
}

/* ---- NIR peepholes ------------------------------------------------------ */
/* The shared frontend ships no generic nir_opt_algebraic, so the two rewrites
 * that matter for instruction count are done here on scalar code: x + 0 and
 * x * 1 left behind by scalarization, and multiply-add fusion. */
static bool src_const(nir_alu_instr* alu, unsigned i, uint32_t* v) {
    return def_const(alu->src[i].src.ssa, alu->src[i].swizzle[0], v);
}

static nir_alu_instr* fusable_mul(nir_alu_instr* add, unsigned i) {
    nir_instr* in = nir_def_instr(add->src[i].src.ssa);
    if (in->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* mul = nir_instr_as_alu(in);
    if (mul->op != nir_op_fmul || mul->def.num_components != 1 ||
        mul->def.bit_size != 32 ||
        ((mul->fp_math_ctrl | add->fp_math_ctrl) & nir_fp_no_contract))
        return NULL;
    unsigned uses = 0;
    nir_foreach_use_including_if(use, &mul->def)
        uses++;
    return uses == 1 ? mul : NULL;
}

/* source i when it is a scalar `op`, else NULL */
static nir_alu_instr* src_alu(nir_alu_instr* alu, unsigned i, nir_op op) {
    nir_instr* in = nir_def_instr(alu->src[i].src.ssa);
    if (in->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* a = nir_instr_as_alu(in);
    return a->op == op && a->def.num_components == 1 ? a : NULL;
}

/* Bools are 0/~0 masks here, so a bitwise not of a comparison result is
 * exactly the complement comparison.  Floats must swap ordered/unordered too:
 * ~(a<b) is "unordered or a>=b", not the ordered a>=b. */
static nir_op invert_cmp(nir_op op) {
    switch (op) {
    case nir_op_ilt: case nir_op_ilt32: return nir_op_ige;
    case nir_op_ige: case nir_op_ige32: return nir_op_ilt;
    case nir_op_ieq: case nir_op_ieq32: return nir_op_ine;
    case nir_op_ine: case nir_op_ine32: return nir_op_ieq;
    case nir_op_ult: case nir_op_ult32: return nir_op_uge;
    case nir_op_uge: case nir_op_uge32: return nir_op_ult;
    case nir_op_flt: case nir_op_flt32: return nir_op_fgeu;
    case nir_op_fge: case nir_op_fge32: return nir_op_fltu;
    case nir_op_fltu: return nir_op_fge;
    case nir_op_fgeu: return nir_op_flt;
    case nir_op_feq: case nir_op_feq32: return nir_op_fneu;
    case nir_op_fneu: return nir_op_feq;
    case nir_op_fequ: return nir_op_fneo;
    case nir_op_fneo: return nir_op_fequ;
    default: return nir_num_opcodes;
    }
}

static bool expose_aligned_offset(nir_builder* b, nir_alu_instr* alu, void* data) {
    (void)data;
    if (alu->op != nir_op_iand || alu->def.num_components != 1 ||
        alu->def.bit_size != 32)
        return false;
    uint32_t mask, offset;
    int mi = src_const(alu, 1, &mask) ? 1 : src_const(alu, 0, &mask) ? 0 : -1;
    if (mi < 0 || mask != 0xfffffffcu)
        return false;
    nir_alu_instr* add = src_alu(alu, 1 - mi, nir_op_iadd);
    if (!add || add->def.num_components != 1 || add->def.bit_size != 32)
        return false;
    int ci = src_const(add, 1, &offset) ? 1 : src_const(add, 0, &offset) ? 0 : -1;
    if (ci < 0 || (offset & 3u) || offset > 0xffffffu)
        return false;
    b->cursor = nir_before_instr(&alu->instr);
    nir_def* base = nir_iand_imm(b, nir_ssa_for_alu_src(b, add, 1 - ci), mask);
    nir_def_replace(&alu->def, nir_iadd_imm(b, base, offset));
    return true;
}

static bool peephole_alu(nir_builder* b, nir_alu_instr* alu) {
    if (alu->def.num_components != 1 || alu->def.bit_size != 32 ||
        (alu->fp_math_ctrl & nir_fp_no_transform))
        return false;
    nir_def* repl = NULL;
    uint32_t k;
    b->cursor = nir_before_instr(&alu->instr);
    /* (x >> s) * 2^s == x & ~(2^s - 1).  The GLSL word-index round trip
     * b[BA/4] lowers to (BA>>2)*4, so this collapses two ops into one mask. */
    if ((alu->op == nir_op_imul || alu->op == nir_op_ishl) &&
        src_const(alu, 1, &k) && k > 1 && !(k & (k - 1))) {
        unsigned s = 31 - __builtin_clz(k);
        nir_def* x = nir_ssa_for_alu_src(b, alu, 0);
        nir_instr* xi = nir_def_instr(x);
        if (xi && xi->type == nir_instr_type_alu) {
            nir_alu_instr* sh = nir_instr_as_alu(xi);
            uint32_t t;
            if (sh->op == nir_op_ushr && src_const(sh, 1, &t) && t == s)
                repl = nir_iand_imm(b, nir_ssa_for_alu_src(b, sh, 0), ~(k - 1));
        }
    }
    /* (x + C) * K == x*K + C*K (32-bit wraps, so this is exact).  The element
     * address arrives as (idx + k) * 4, which hides the constant under the
     * scale: peel_const_offset then sees no top-level addend and every element
     * of a consecutive run builds its own 64-bit base pair instead of sharing
     * one pair plus LDG immediates. */
    if (alu->op == nir_op_imul || alu->op == nir_op_ishl) {
        uint32_t k2, scale = 0;
        if (src_const(alu, 1, &k2)) {
            if (alu->op == nir_op_imul) scale = k2;
            else if (k2 < 24) scale = 1u << k2;
        }
        if (scale && scale <= 0xffffffu) {
            nir_alu_instr* ad = src_alu(alu, 0, nir_op_iadd);
            uint32_t c2;
            if (ad && ad->def.bit_size == 32 && src_const(ad, 1, &c2) && c2 &&
                (uint64_t)c2 * scale <= 0xffffffu) {
                unsigned uses = 0;
                nir_foreach_use_including_if(u, &ad->def)
                    uses++;
                if (uses == 1) {
                    nir_def* x = nir_ssa_for_alu_src(b, ad, 0);
                    nir_def* m = alu->op == nir_op_imul
                                     ? nir_imul_imm(b, x, k2)
                                     : nir_ishl_imm(b, x, k2);
                    repl = nir_iadd_imm(b, m, (uint32_t)((uint64_t)c2 * scale));
                }
            }
        }
    }
    /* integer div/mod by a power-of-two constant: GA10B has no integer
     * divide, so reduce to shift/mask (signed divides round toward zero,
     * hence the sign-bias add before the arithmetic shift) */
    if ((alu->op == nir_op_udiv || alu->op == nir_op_umod ||
         alu->op == nir_op_idiv || alu->op == nir_op_imod) &&
        src_const(alu, 1, &k) && k && !(k & (k - 1))) {
        nir_def* x = nir_ssa_for_alu_src(b, alu, 0);
        unsigned s = k > 1 ? 31 - __builtin_clz(k) : 0;
        bool sign = alu->op == nir_op_idiv || alu->op == nir_op_imod;
        nir_def* q;
        if (!sign)
            q = k > 1 ? nir_ushr_imm(b, x, s) : x;
        else if (k > 1)
            q = nir_ishr_imm(b, nir_iadd(b, x,
                    nir_iand_imm(b, nir_ishr_imm(b, x, 31), k - 1)), s);
        else
            q = x;
        if (alu->op == nir_op_umod || alu->op == nir_op_imod) {
            if (k == 1)
                repl = nir_imm_int(b, 0);
            else if (!sign)
                repl = nir_iand_imm(b, x, k - 1);
            else
                repl = nir_isub(b, x, nir_ishl_imm(b, q, s));
        } else {
            repl = q;
        }
    }
    /* Integer identities left by scalarized address arithmetic (x+0, x*1,
     * x<<0, x&~0, x|0): each would otherwise cost a real IADD3/IMAD/SHF. */
    if (!repl && (alu->op == nir_op_iadd || alu->op == nir_op_isub ||
                  alu->op == nir_op_imul || alu->op == nir_op_ior ||
                  alu->op == nir_op_iand || alu->op == nir_op_ishl ||
                  alu->op == nir_op_ishr || alu->op == nir_op_ushr)) {
        for (unsigned i = 0; i < 2 && !repl; i++) {
            if (!src_const(alu, i, &k))
                continue;
            bool ident;
            switch (alu->op) {
            case nir_op_iadd: case nir_op_ior:
                ident = k == 0; break;
            case nir_op_isub:
                ident = i == 1 && k == 0; break;
            case nir_op_imul:
                ident = k == 1; break;
            case nir_op_iand:
                ident = k == 0xffffffffu; break;
            default:
                ident = i == 1 && k == 0; break;
            }
            if (ident)
                repl = nir_ssa_for_alu_src(b, alu, 1 - i);
        }
    }
    if ((alu->op == nir_op_fmul ||
         ((alu->op == nir_op_fadd || alu->op == nir_op_fsub) &&
          !(alu->fp_math_ctrl & nir_fp_preserve_signed_zero)))) {
        uint32_t ident = alu->op == nir_op_fmul ? 0x3f800000u : 0;
        for (unsigned i = alu->op == nir_op_fsub ? 1 : 0; i < 2 && !repl; i++)
            if (src_const(alu, i, &k) &&
                (alu->op == nir_op_fmul ? k : k << 1) == ident)
                repl = nir_ssa_for_alu_src(b, alu, 1 - i);
    }
    /* MUFU.SIN/COS take turns: expose the scaling so sin(x) and cos(x) of the
     * same angle share it through CSE */
    if (alu->op == nir_op_fsin || alu->op == nir_op_fcos) {
        nir_def* t = nir_fmul(b, nir_ssa_for_alu_src(b, alu, 0),
                              nir_imm_int(b, 0x3e22f983));   /* 1/(2*pi) */
        repl = alu->op == nir_op_fsin ? nir_fsin_normalized_2_pi(b, t)
                                      : nir_fcos_normalized_2_pi(b, t);
    }
    /* pow(x, n) arrives as exp2(n * log2(|x|)), two trips through the MUFU
     * unit: a small whole n is cheaper, and more accurate, as
     * square-and-multiply */
    nir_alu_instr* mul = alu->op == nir_op_fexp2 ? src_alu(alu, 0, nir_op_fmul) : NULL;
    for (unsigned i = 0; i < 2 && mul && !repl; i++) {
        nir_alu_instr* lg = src_alu(mul, 1 - i, nir_op_flog2);
        float y;
        if (!lg || !src_const(mul, i, &k))
            continue;
        memcpy(&y, &k, 4);
        unsigned n = y >= 1.0f && y <= 128.0f ? (unsigned)y : 0;
        if (!n || y != (float)n || 31 - __builtin_clz(n) + __builtin_popcount(n) > 9)
            continue;
        nir_def* x = nir_ssa_for_alu_src(b, lg, 0);
        nir_alu_instr* ab = src_alu(lg, 0, nir_op_fabs);
        /* squares do not need the |x| */
        nir_def* sq = ab ? nir_ssa_for_alu_src(b, ab, 0) : x;
        if (n & 1)
            repl = x;
        for (n >>= 1; n; n >>= 1) {
            sq = nir_fmul(b, sq, sq);
            if (n & 1)
                repl = repl ? nir_fmul(b, repl, sq) : sq;
        }
    }
    for (unsigned i = 0; i < 2 && !repl; i++) {
        if (alu->op != nir_op_fadd && alu->op != nir_op_fsub)
            break;
        nir_alu_instr* mul = fusable_mul(alu, i);
        if (!mul)
            continue;
        bool c0 = src_const(mul, 0, &k), c1 = src_const(mul, 1, &k);
        /* FFMA takes one immediate: a constant factor and a constant addend
         * would need a MOV, no better than FMUL + FADD */
        if ((c0 || c1) && src_const(alu, 1 - i, &k))
            continue;
        nir_def* x = nir_ssa_for_alu_src(b, mul, 0);
        nir_def* y = nir_ssa_for_alu_src(b, mul, 1);
        nir_def* z = nir_ssa_for_alu_src(b, alu, 1 - i);
        if (alu->op == nir_op_fsub) {
            if (i == 0)
                z = nir_fneg(b, z);          /* x*y - z */
            else if (c0)
                x = nir_fneg(b, x);          /* z - x*y, sign into the constant */
            else
                y = nir_fneg(b, y);
        }
        repl = nir_ffma(b, x, y, z);
    }
    if (!repl)
        return false;
    nir_def_replace(&alu->def, repl);
    return true;
}

/* Match  outer(inner(BA, inner_k), outer_k)  where outer is imul by outer_k or
 * ishl by log2(outer_k), and return BA. */
static nir_def* match_scaled(nir_builder* b, nir_def* v, nir_op inner,
                             uint32_t inner_k, uint32_t outer_k) {
    nir_instr* vi = nir_def_instr(v);
    if (!vi || vi->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* outer = nir_instr_as_alu(vi);
    uint32_t k;
    bool ok = (outer->op == nir_op_imul && src_const(outer, 1, &k) &&
               k == outer_k) ||
              (outer->op == nir_op_ishl && src_const(outer, 1, &k) &&
               (1u << k) == outer_k);
    if (!ok)
        return NULL;
    nir_def* x = nir_ssa_for_alu_src(b, outer, 0);
    nir_instr* xi = nir_def_instr(x);
    if (!xi || xi->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* in = nir_instr_as_alu(xi);
    if (in->op != inner || !src_const(in, 1, &k) || k != inner_k)
        return NULL;
    return nir_ssa_for_alu_src(b, in, 0);
}

/* Peel the byte/halfword extract idiom the GLSL codegen emits over a uint
 * SSBO:  (b[BA>>2] >> ((BA&(n-1))*s)) & mask.  Returns the byte address, the
 * producing load and the hardware width.  A signed pointee wraps this in
 * (int(x) << (32-bits)) >> (32-bits); that wrapper is left in place and the
 * inner mask folds on its own visit, so no signedness needs to be signalled. */
static nir_def* match_extract(nir_builder* b, nir_def* v, enum nvmt* mt,
                              nir_intrinsic_instr** ldout) {
    nir_instr* vi = nir_def_instr(v);
    if (!vi || vi->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* a = nir_instr_as_alu(vi);
    uint32_t k;
    if (a->op != nir_op_iand || !src_const(a, 1, &k) ||
        (k != 0xffu && k != 0xffffu))
        return NULL;
    int bits = (k == 0xffu) ? 8 : 16;
    *mt = (k == 0xffu) ? NV_MT_U8 : NV_MT_U16;

    nir_def* sh = nir_ssa_for_alu_src(b, a, 0);
    nir_instr* si = nir_def_instr(sh);
    if (!si || si->type != nir_instr_type_alu)
        return NULL;
    nir_alu_instr* ushr = nir_instr_as_alu(si);
    if (ushr->op != nir_op_ushr)
        return NULL;
    nir_def* word = nir_ssa_for_alu_src(b, ushr, 0);
    nir_def* shamt = nir_ssa_for_alu_src(b, ushr, 1);
    nir_instr* wi = nir_def_instr(word);
    if (!wi || wi->type != nir_instr_type_intrinsic)
        return NULL;
    nir_intrinsic_instr* ld = nir_instr_as_intrinsic(wi);
    if (ld->intrinsic != nir_intrinsic_load_ssbo ||
        ld->def.num_components != 1 || ld->def.bit_size != 32)
        return NULL;
    nir_def* ba = match_scaled(b, shamt, nir_op_iand,
                               bits == 8 ? 3 : 1, bits == 8 ? 8 : 16);
    if (!ba)
        return NULL;
    nir_def* ba2 = match_scaled(b, ld->src[1].ssa, nir_op_ushr, 2, 4);
    if (!ba2) {
        /* the (x>>s)*2^s identity peephole may already have turned the word
         * index (BA>>2)*4 into BA&~3, which is the same byte address */
        nir_instr* ii = nir_def_instr(ld->src[1].ssa);
        if (ii && ii->type == nir_instr_type_alu) {
            nir_alu_instr* ma = nir_instr_as_alu(ii);
            uint32_t mk;
            if (ma->op == nir_op_iand && src_const(ma, 1, &mk) &&
                mk == 0xfffffffcu)
                ba2 = nir_ssa_for_alu_src(b, ma, 0);
        }
    }
    if (!ba2 || ba2 != ba)
        return NULL;
    *ldout = ld;
    return ba;
}

/* GA10B has LDG.E.U8/U16 and load_ssbo's index is already a byte offset, so
 * the idiom collapses to one narrow load at BA, dropping six address/shift/
 * mask instructions.  align_mul=1 marks the byte width for the emitter; the
 * 8-vs-16 choice is recoverable from the mask the fold consumed. */
static bool fold_byte_load(nir_builder* b, nir_alu_instr* alu) {
    if (alu->def.bit_size != 32 || alu->def.num_components != 1 ||
        alu->op != nir_op_iand)
        return false;
    b->cursor = nir_before_instr(&alu->instr);
    enum nvmt mt;
    nir_intrinsic_instr* ld = NULL;
    nir_def* ba = match_extract(b, &alu->def, &mt, &ld);
    if (!ba || !ld)
        return false;

    b->cursor = nir_before_instr(&ld->instr);
    nir_intrinsic_instr* nl =
        nir_intrinsic_instr_create(b->shader, nir_intrinsic_load_ssbo);
    nl->num_components = 1;
    nl->src[0] = nir_src_for_ssa(ld->src[0].ssa);
    nl->src[1] = nir_src_for_ssa(ba);
    nir_intrinsic_set_access(nl, nir_intrinsic_access(ld));
    /* align_mul 1 = byte load, 2 = halfword load: both are honest alignment
     * values for the access and keep align_offset < align_mul. */
    nir_intrinsic_set_align(nl, mt == NV_MT_U8 ? 1 : 2, 0);
    nir_intrinsic_set_offset_shift(nl, 0);
    nir_def_init(&nl->instr, &nl->def, 1, 32);
    nir_builder_instr_insert(b, &nl->instr);
    nir_def_rewrite_uses(&alu->def, &nl->def);
    nir_instr_remove(&alu->instr);
    return true;
}

/* Guaranteed trailing-zero bits of a byte offset relative to the SSBO base
 * (device allocations are page-aligned).  4 means 16-byte aligned. */
static unsigned off_align_bits(nir_def* d, int depth) {
    if (depth > 12 || !d)
        return 0;
    nir_instr* di = nir_def_instr(d);
    if (!di)
        return 0;
    if (di->type == nir_instr_type_load_const) {
        uint32_t v = nir_instr_as_load_const(di)->value[0].u32;
        return v ? (unsigned)__builtin_ctz(v) : 32;
    }
    if (di->type != nir_instr_type_alu)
        return 0;
    nir_alu_instr* a = nir_instr_as_alu(di);
    if (a->def.num_components != 1 || a->def.bit_size != 32)
        return 0;
    uint32_t k;
    unsigned x, y;
    switch (a->op) {
    case nir_op_iadd: case nir_op_isub:
        x = off_align_bits(a->src[0].src.ssa, depth + 1);
        y = off_align_bits(a->src[1].src.ssa, depth + 1);
        return x < y ? x : y;
    case nir_op_imul:
        x = off_align_bits(a->src[0].src.ssa, depth + 1);
        y = off_align_bits(a->src[1].src.ssa, depth + 1);
        return x + y > 32 ? 32 : x + y;
    case nir_op_ishl:
        if (!src_const(a, 1, &k) || k > 31)
            return 0;
        x = off_align_bits(a->src[0].src.ssa, depth + 1);
        return x + k > 32 ? 32 : x + k;
    case nir_op_ushr: case nir_op_ishr:
        if (!src_const(a, 1, &k) || k > 31)
            return 0;
        x = off_align_bits(a->src[0].src.ssa, depth + 1);
        return x > k ? x - k : 0;
    case nir_op_iand:
        x = off_align_bits(a->src[0].src.ssa, depth + 1);
        y = off_align_bits(a->src[1].src.ssa, depth + 1);
        return x > y ? x : y;   /* masking cannot set low bits */
    case nir_op_bcsel: case nir_op_b32csel:
        /* a value-select is as aligned as its weaker arm; the CUDA ternary on
         * a pointer leaves the address a SEL, which otherwise proofs as 0 and
         * splits every uint4 header load into four LDG.32 */
        x = off_align_bits(a->src[1].src.ssa, depth + 1);
        y = off_align_bits(a->src[2].src.ssa, depth + 1);
        return x < y ? x : y;
    default:
        return 0;
    }
}

/* Merge four consecutive 32-bit SSBO word loads into one 4-component load so
 * the emitter can issue LDG.128: 512 bytes per warp instead of 4x128, which is
 * what lifts bytes-in-flight.  Deliberately not nir_opt_load_store_vectorize:
 * that pass rewrites alignment on every entry and destroys the align_mul=1/2
 * width markers fold_byte_load relies on.  This one only ever touches loads
 * already marked as words (align_mul >= 4) and leaves byte/half loads alone. */
static bool merge_word_loads(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        nir_foreach_block(block, impl) {
            nir_intrinsic_instr* ld[256];
            nir_def* base[256];
            int32_t imm[256];
            unsigned ab[256];
            unsigned n = 0;
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_intrinsic || n >= 256)
                    continue;
                nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
                if (intr->intrinsic != nir_intrinsic_load_ssbo ||
                    intr->def.num_components != 1 || intr->def.bit_size != 32 ||
                    nir_intrinsic_align_mul(intr) < 4)
                    continue;
                int32_t im = 0;
                nir_def* bd = peel_const_offset(intr->src[1].ssa, &im);
                unsigned a = off_align_bits(bd, 0);
                if (a < 3)
                    continue;
                ld[n] = intr; base[n] = bd; imm[n] = im; ab[n] = a; n++;
            }
            for (unsigned i = 0; i < n; i++) {
                if (!ld[i])
                    continue;
                for (unsigned w = 4; w >= 2; w -= 2) {
                    if (ab[i] < (w == 4 ? 4u : 3u))
                        continue;
                    if (imm[i] & (int32_t)(4 * w - 1))
                        continue;
                    unsigned idx[4] = { i, 0, 0, 0 };
                    bool ok = true;
                    for (unsigned k = 1; k < w && ok; k++) {
                        ok = false;
                        for (unsigned j = i + 1; j < n; j++) {
                            if (!ld[j] || base[j] != base[i] ||
                                ld[j]->src[0].ssa != ld[i]->src[0].ssa ||
                                nir_intrinsic_access(ld[j]) !=
                                    nir_intrinsic_access(ld[i]) ||
                                imm[j] != imm[i] + (int32_t)(4 * k))
                                continue;
                            idx[k] = j; ok = true; break;
                        }
                    }
                    if (!ok)
                        continue;
                    b.cursor = nir_before_instr(&ld[i]->instr);
                    nir_def* off = imm[i] ? nir_iadd_imm(&b, base[i], (uint64_t)imm[i])
                                          : base[i];
                    nir_intrinsic_instr* nl = nir_intrinsic_instr_create(
                        b.shader, nir_intrinsic_load_ssbo);
                    nl->num_components = w;
                    nl->src[0] = nir_src_for_ssa(ld[i]->src[0].ssa);
                    nl->src[1] = nir_src_for_ssa(off);
                    nir_intrinsic_set_access(nl, nir_intrinsic_access(ld[i]));
                    nir_intrinsic_set_align(nl, 4 * w, 0);
                    nir_intrinsic_set_offset_shift(nl, 0);
                    nir_def_init(&nl->instr, &nl->def, w, 32);
                    nir_builder_instr_insert(&b, &nl->instr);
                    for (unsigned k = 0; k < w; k++) {
                        b.cursor = nir_before_instr(&ld[idx[k]]->instr);
                        nir_def* ch = nir_channel(&b, &nl->def, k);
                        nir_def_rewrite_uses(&ld[idx[k]]->def, ch);
                        nir_instr_remove(&ld[idx[k]]->instr);
                        ld[idx[k]] = NULL;
                    }
                    progress = true;
                    break;
                }
            }
        }
        nir_progress(progress, impl, nir_metadata_control_flow);
    }
    return progress;
}

/* Same idea as merge_word_loads for shared memory: the digit-table build reads
 * xl[i] / xh[i] over unrolled i, which arrives as separate scalar loads.  Each
 * narrow LDS carries its own address arithmetic, so merging them removes both
 * the loads and the address work.  shared_vec_mt already emits .64/.128 once
 * the load is 2- or 4-component and the allocator honours iv->align. */
static uint32_t shared_load_constant(nir_def* d, unsigned depth) {
    if (depth > 12 || d->bit_size != 32 || d->num_components != 1)
        return 0;
    uint32_t k;
    if (def_const(d, 0, &k))
        return k;
    nir_instr* instr = nir_def_instr(d);
    if (instr->type != nir_instr_type_alu)
        return 0;
    nir_alu_instr* alu = nir_instr_as_alu(instr);
    if (alu->op == nir_op_iadd) {
        uint32_t a, c;
        if (!src_const(alu, 0, &a))
            a = shared_load_constant(alu->src[0].src.ssa, depth + 1);
        if (!src_const(alu, 1, &c))
            c = shared_load_constant(alu->src[1].src.ssa, depth + 1);
        return a + c;
    }
    if (alu->op == nir_op_imul) {
        int ci = src_const(alu, 1, &k) ? 1 : src_const(alu, 0, &k) ? 0 : -1;
        if (ci >= 0) {
            uint32_t a;
            if (!src_const(alu, 1 - ci, &a))
                a = shared_load_constant(alu->src[1 - ci].src.ssa, depth + 1);
            return a * k;
        }
    }
    if (alu->op == nir_op_ishl && src_const(alu, 1, &k) && k < 32) {
        uint32_t a;
        if (!src_const(alu, 0, &a))
            a = shared_load_constant(alu->src[0].src.ssa, depth + 1);
        return a << k;
    }
    return 0;
}

static nir_def* shared_load_variable(nir_builder* b, nir_def* d, unsigned depth);

static nir_def* shared_load_source(nir_builder* b, nir_alu_instr* alu,
                                  unsigned src, unsigned depth) {
    uint32_t k;
    if (src_const(alu, src, &k))
        return NULL;
    return shared_load_variable(b, nir_ssa_for_alu_src(b, alu, src), depth + 1);
}

static nir_def* shared_load_variable(nir_builder* b, nir_def* d, unsigned depth) {
    if (depth > 12 || d->bit_size != 32 || d->num_components != 1)
        return d;
    uint32_t k;
    if (def_const(d, 0, &k))
        return NULL;
    nir_instr* instr = nir_def_instr(d);
    if (instr->type != nir_instr_type_alu)
        return d;
    nir_alu_instr* alu = nir_instr_as_alu(instr);
    if (alu->op == nir_op_iadd) {
        nir_def* a = shared_load_source(b, alu, 0, depth);
        nir_def* c = shared_load_source(b, alu, 1, depth);
        return a ? (c ? nir_iadd(b, a, c) : a) : c;
    }
    if (alu->op == nir_op_imul) {
        int ci = src_const(alu, 1, &k) ? 1 : src_const(alu, 0, &k) ? 0 : -1;
        if (ci >= 0) {
            nir_def* a = shared_load_source(b, alu, 1 - ci, depth);
            return !a || !k ? NULL : k == 1 ? a : nir_imul_imm(b, a, k);
        }
    }
    if (alu->op == nir_op_ishl && src_const(alu, 1, &k) && k < 32) {
        nir_def* a = shared_load_source(b, alu, 0, depth);
        return !a ? NULL : !k ? a : nir_ishl_imm(b, a, k);
    }
    return d;
}

static bool expose_shared_load_offsets(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        bool changed = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_intrinsic)
                    continue;
                nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
                if (intr->intrinsic != nir_intrinsic_load_shared)
                    continue;
                nir_def* address = intr->src[0].ssa;
                uint32_t offset = shared_load_constant(address, 0);
                if (!offset)
                    continue;
                int64_t base = (int64_t)(int32_t)nir_intrinsic_base(intr) + (int32_t)offset;
                if (base < 0 || base > 0x7fffff || (base & 3))
                    continue;
                b.cursor = nir_before_instr(instr);
                nir_def* variable = shared_load_variable(&b, address, 0);
                nir_src_rewrite(&intr->src[0], variable ? variable : nir_imm_int(&b, 0));
                nir_intrinsic_set_base(intr, (uint32_t)base);
                changed = true;
            }
        }
        progress |= nir_progress(changed, impl, nir_metadata_control_flow);
    }
    return progress;
}

static bool merge_shared_loads(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        nir_foreach_block(block, impl) {
            nir_intrinsic_instr* ld[256];
            nir_def* base[256];
            int32_t imm[256];
            int32_t bimm[256];
            unsigned n = 0;
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_intrinsic || n >= 256)
                    continue;
                nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
                if (intr->intrinsic != nir_intrinsic_load_shared ||
                    intr->def.num_components != 1 || intr->def.bit_size != 32 ||
                    nir_intrinsic_align_mul(intr) < 4)
                    continue;
                int32_t im = 0;
                nir_def* bd = peel_const_offset(intr->src[0].ssa, &im);
                if (off_align_bits(bd, 0) < 3)
                    continue;
                ld[n] = intr; base[n] = bd; imm[n] = im;
                bimm[n] = (int32_t)nir_intrinsic_base(intr); n++;
            }
            for (unsigned i = 0; i < n; i++) {
                if (!ld[i])
                    continue;
                unsigned ab = off_align_bits(base[i], 0);
                unsigned bb = bimm[i] ? (unsigned)__builtin_ctz((uint32_t)bimm[i]) : 32;
                unsigned al = ab < bb ? ab : bb;
                unsigned want = 0;
                if (al >= 4 && !(imm[i] & 15)) want = 4;
                else if (al >= 3 && !(imm[i] & 7)) want = 2;
                if (!want)
                    continue;
                unsigned idx[4] = { i, 0, 0, 0 };
                bool ok = true;
                for (unsigned k = 1; k < want && ok; k++) {
                    ok = false;
                    for (unsigned j = i + 1; j < n; j++) {
                        if (!ld[j] || base[j] != base[i] ||
                            bimm[j] != bimm[i] ||
                            imm[j] != imm[i] + (int32_t)(4 * k))
                            continue;
                        idx[k] = j; ok = true; break;
                    }
                }
                if (!ok)
                    continue;
                b.cursor = nir_before_instr(&ld[i]->instr);
                nir_def* off = imm[i] ? nir_iadd_imm(&b, base[i], (uint64_t)imm[i])
                                      : base[i];
                nir_intrinsic_instr* nl = nir_intrinsic_instr_create(
                    b.shader, nir_intrinsic_load_shared);
                nl->num_components = want;
                nl->src[0] = nir_src_for_ssa(off);
                nir_intrinsic_set_base(nl, (uint32_t)bimm[i]);
                nir_intrinsic_set_align(nl, 4 * want, 0);
                nir_def_init(&nl->instr, &nl->def, want, 32);
                nir_builder_instr_insert(&b, &nl->instr);
                for (unsigned k = 0; k < want; k++) {
                    b.cursor = nir_before_instr(&ld[idx[k]]->instr);
                    nir_def* ch = nir_channel(&b, &nl->def, k);
                    nir_def_rewrite_uses(&ld[idx[k]]->def, ch);
                    nir_instr_remove(&ld[idx[k]]->instr);
                    ld[idx[k]] = NULL;
                }
                progress = true;
            }
        }
        nir_progress(progress, impl, nir_metadata_control_flow);
    }
    return progress;
}

/* After bool lowering a condition is a 0/~0 int32 mask, which the generic
 * constant folder does not recognise as a select condition.  A constant mask
 * makes the select a copy -- and left alone it costs a MOV, a 13-cycle ISETP
 * and the SEL itself. */
static bool nv_fold_const_select(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr* a = nir_instr_as_alu(instr);
                if (a->op != nir_op_bcsel && a->op != nir_op_b32csel)
                    continue;
                if (a->def.num_components != 1)
                    continue;
                if (!nir_src_is_const(a->src[0].src))
                    continue;
                uint32_t c = nir_src_as_uint(a->src[0].src);
                nir_def* pick = a->src[c ? 1 : 2].src.ssa;
                nir_def_rewrite_uses(&a->def, pick);
                nir_instr_remove(&a->instr);
                progress = true;
            }
        }
        nir_progress(progress, impl, nir_metadata_control_flow);
    }
    return progress;
}

/* Runs after nir_lower_bool_to_int32: bools are 0/~0 masks by then, so ~cmp
 * is the complement comparison and the mask NOT disappears. */
static bool nv_invert_not(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        bool p = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr* alu = nir_instr_as_alu(instr);
                if (alu->op != nir_op_inot ||
                    alu->def.num_components != 1 || alu->def.bit_size != 32 ||
                    alu->src[0].swizzle[0] != 0)
                    continue;
                nir_instr* si = nir_def_instr(alu->src[0].src.ssa);
                if (!si || si->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr* ca = nir_instr_as_alu(si);
                nir_op inv = invert_cmp(ca->op);
                if (inv == nir_num_opcodes || ca->def.num_components != 1 ||
                    ca->def.bit_size != 32 ||
                    (ca->fp_math_ctrl & nir_fp_no_transform))
                    continue;
                unsigned uses = 0;
                nir_foreach_use_including_if(u, &ca->def)
                    uses++;
                if (uses != 1)
                    continue;
                b.cursor = nir_before_instr(instr);
                nir_alu_instr* na = nir_alu_instr_create(b.shader, inv);
                na->src[0] = ca->src[0];
                na->src[1] = ca->src[1];
                na->fp_math_ctrl = ca->fp_math_ctrl;
                nir_def_init(&na->instr, &na->def, 1, 32);
                nir_builder_instr_insert(&b, &na->instr);
                nir_def_rewrite_uses(&alu->def, &na->def);
                nir_instr_remove(instr);
                p = true;
            }
        }
        progress |= nir_progress(p, impl, nir_metadata_control_flow);
    }
    return progress;
}

static bool nv_peephole(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        bool p = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type == nir_instr_type_alu) {
                    if (!peephole_alu(&b, nir_instr_as_alu(instr)))
                        p |= fold_byte_load(&b, nir_instr_as_alu(instr));
                }
            }
        }
        progress |= nir_progress(p, impl, nir_metadata_control_flow);
    }
    return progress;
}

/* GA10B has no integer divide unit: expand div/mod with a non-power-of-two
 * divisor into a 32-step restoring shift-subtract sequence.  Power-of-two
 * constants stay for the peephole (shift/mask).  Signed ops divide absolute
 * values and fix the signs afterwards (C99: quotient truncates toward zero,
 * remainder takes the dividend's sign). */
static void divmod_seq(nir_builder* b, nir_def* x, nir_def* y,
                       nir_def** qout, nir_def** rout) {
    nir_def* q = nir_imm_int(b, 0);
    nir_def* r = nir_imm_int(b, 0);
    for (int i = 31; i >= 0; i--) {
        nir_def* bit = nir_iand_imm(b, nir_ushr_imm(b, x, (unsigned)i), 1);
        r = nir_ior(b, nir_ishl_imm(b, r, 1), bit);
        nir_def* ge = nir_uge(b, r, y);
        r = nir_bcsel(b, ge, nir_isub(b, r, y), r);
        q = nir_ior(b, nir_ishl_imm(b, q, 1),
                    nir_bcsel(b, ge, nir_imm_int(b, 1), nir_imm_int(b, 0)));
    }
    *qout = q;
    *rout = r;
}

/* unpack_half_2x16 is a horizontal op the scalarizer leaves intact, and the
 * vendored NIR tables have no scalar unpack_half_1x16.  Both halves become
 * h2f, which the emitter lowers to the single HADD2.F32 nvcc itself uses. */
static nir_def *half_to_f32(nir_builder *b, nir_def *h)
{
    nir_intrinsic_instr *ii =
        nir_intrinsic_instr_create(b->shader, nir_intrinsic_h2f);
    ii->src[0] = nir_src_for_ssa(h);
    nir_def_init(&ii->instr, &ii->def, 1, 32);
    nir_builder_instr_insert(b, &ii->instr);
    return &ii->def;
}

static bool lower_half_unpack(nir_shader *nir)
{
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                nir_alu_instr *alu;
                nir_def *src, *hi, *v;
                if (instr->type != nir_instr_type_alu) continue;
                alu = nir_instr_as_alu(instr);
                if (alu->op != nir_op_unpack_half_2x16) continue;
                b.cursor = nir_before_instr(instr);
                src = alu->src[0].src.ssa;
                /* no 0xffff mask: HADD2.F32 with .H0_H0 reads bits 15:0 only */
                hi = nir_ushr_imm(&b, src, 16);
                v = nir_vec2(&b, half_to_f32(&b, src), half_to_f32(&b, hi));
                nir_def_rewrite_uses(&alu->def, v);
                nir_instr_remove(instr);
                progress = true;
            }
        }
    }
    return progress;
}

/* __float2int_rn lowers to int(roundEven(x)); NIR has the single-op form, and
 * the separate FRND costs both an instruction and a 17-cycle mio hop on the
 * dequant chain. */
static bool fuse_f2i_rtne(nir_shader *nir)
{
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                nir_alu_instr *alu, *sa;
                if (instr->type != nir_instr_type_alu) continue;
                alu = nir_instr_as_alu(instr);
                if (alu->op != nir_op_f2i32) continue;
                nir_def *s = alu->src[0].src.ssa;
                nir_instr *si = nir_def_instr(s);
                if (!si || si->type != nir_instr_type_alu) continue;
                sa = nir_instr_as_alu(si);
                if (sa->op != nir_op_fround_even) continue;
                if (sa->def.bit_size != 32 || s->bit_size != 32) continue;
                if (!list_is_singular(&s->uses)) continue;
                alu->src[0].src.ssa = sa->src[0].src.ssa;
                alu->src[0].swizzle[0] = sa->src[0].swizzle[0];
                alu->op = nir_op_f2i32_rtne;
                nir_instr_remove(&sa->instr);
                progress = true;
            }
        }
    }
    return progress;
}


/* Magic-number division.  With m = ceil(2^32 / y), q0 = mulhi(x, m) satisfies
 * q0 >= floor(x/y) (m >= 2^32/y) and q0 <= floor(x/y) + 1 (m < 2^32/y + 1 and
 * x < 2^32), so one conditional step makes it exact.  That is ~8 instructions
 * against the ~256 of divmod_seq's 32-step restoring loop, and the magic is
 * computed once per divisor instead of once per site.
 *
 * Two cases need care.  y == 1 is the one divisor whose magic does not fit in
 * 32 bits: it wraps to 0, which the fixup detects.  And when y > 2^31 the
 * wrapped negative remainder can fall below y, so the correction test misses
 * it; there q is only ever 0 or 1, so that case is handled directly. */
static void divmod_magic(nir_builder* b, nir_def* x, nir_def* y, nir_def* m,
                         nir_def* big, nir_def** qout, nir_def** rout) {
    nir_def* q0 = nir_umul_high(b, x, m);
    nir_def* r0 = nir_isub(b, x, nir_imul(b, q0, y));
    nir_def* ge = nir_uge(b, r0, y);
    /* q0 one too large means r0 is a wrapped negative: add the divisor back */
    nir_def* q = nir_bcsel(b, ge, nir_isub(b, q0, nir_imm_int(b, 1)), q0);
    nir_def* r = nir_bcsel(b, ge, nir_iadd(b, r0, y), r0);
    uint32_t mk;
    if (!def_const(m, 0, &mk)) {
        nir_def* y1 = nir_ieq(b, m, nir_imm_int(b, 0));
        q = nir_bcsel(b, y1, x, q);
        r = nir_bcsel(b, y1, nir_imm_int(b, 0), r);
    }
    if (big) {
        nir_def* qb = nir_bcsel(b, nir_uge(b, x, y), nir_imm_int(b, 1),
                                nir_imm_int(b, 0));
        nir_def* rb = nir_isub(b, x, nir_imul(b, qb, y));
        q = nir_bcsel(b, big, qb, q);
        r = nir_bcsel(b, big, rb, r);
    }
    *qout = q;
    *rout = r;
}

static nir_def* magic_quotient(nir_builder* b, nir_def* y) {
    unsigned fp_math_ctrl = b->fp_math_ctrl;
    b->fp_math_ctrl |= nir_fp_exact;
    /* Bias below 2^32 before exact integer refinement. */
    nir_def* reciprocal = nir_f2u32(b, nir_fmul_imm(b,
        nir_frcp(b, nir_u2f32(b, y)), 4294966784.0));
    b->fp_math_ctrl = fp_math_ctrl;
    nir_def* error = nir_imul(b, reciprocal, nir_ineg(b, y));
    reciprocal = nir_iadd(b, reciprocal, nir_umul_high(b, reciprocal, error));
    nir_def* numerator = nir_imm_int(b, (int)0xffffffffu);
    nir_def* quotient = nir_umul_high(b, numerator, reciprocal);
    nir_def* remainder = nir_isub(b, numerator, nir_imul(b, quotient, y));
    for (unsigned i = 0; i < 2; i++) {
        nir_def* correct = nir_uge(b, remainder, y);
        quotient = nir_bcsel(b, correct, nir_iadd_imm(b, quotient, 1), quotient);
        remainder = nir_bcsel(b, correct, nir_isub(b, remainder, y), remainder);
    }
    return quotient;
}

/* Share divisor setup without entering loops that do not define the divisor. */
#define NV_MAGIC_CACHE 64
static nir_block* magic_block(nir_def* key, nir_block* block) {
    if (!block) return nir_def_instr(key)->block;
    for (nir_cf_node* parent = block->cf_node.parent; parent; parent = parent->parent) {
        if (parent->type != nir_cf_node_loop)
            continue;
        bool defined_inside = false;
        for (nir_cf_node* p = nir_def_instr(key)->block->cf_node.parent; p; p = p->parent)
            if (p == parent) defined_inside = true;
        if (!defined_inside)
            block = nir_cf_node_as_block(nir_cf_node_prev(parent));
    }
    return block;
}

static nir_def* magic_of(nir_builder* b, nir_def* key, nir_def* y, bool is_signed,
                         nir_block* placement, nir_def** big_out, nir_def** ys,
                         nir_def** ms, nir_def** bs, bool* signs, int* n) {
    /* keyed on the original divisor: the absolute value a signed site builds
     * is a fresh def per site, which would defeat the sharing */
    for (int i = 0; i < *n; i++)
        if (ys[i] == key && signs[i] == is_signed) {
            *big_out = bs[i];
            return ms[i];
        }
    nir_instr* yi = nir_def_instr(key);
    placement = magic_block(key, placement);
    b->cursor = placement != yi->block || yi->type == nir_instr_type_phi
                    ? nir_after_phis(placement) : nir_after_instr(yi);
    uint32_t k;
    nir_def* m;
    nir_def* big = NULL;
    if (def_const(y, 0, &k)) {
        if (k == 0) {
            *big_out = NULL;
            return NULL;
        }
        m = nir_imm_int(b, (uint32_t)(0xffffffffu / k) + 1u);
        if (k > 0x80000000u)
            big = nir_imm_int(b, 1);
    } else {
        y = key;
        if (is_signed) {
            nir_def* negative = nir_ilt(b, key, nir_imm_int(b, 0));
            y = nir_bcsel(b, negative, nir_ineg(b, key), key);
        }
        m = nir_iadd_imm(b, magic_quotient(b, y), 1);
        big = nir_ult(b, nir_imm_int(b, (int)0x80000000u), y);   /* y > 2^31 */
    }
    if (*n < NV_MAGIC_CACHE) {
        ys[*n] = key;
        ms[*n] = m;
        bs[*n] = big;
        signs[*n] = is_signed;
        (*n)++;
    }
    *big_out = big;
    return m;
}

static bool lower_int_div(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        nir_def* mys[NV_MAGIC_CACHE], *mms[NV_MAGIC_CACHE], *mbs[NV_MAGIC_CACHE];
        bool signs[NV_MAGIC_CACHE];
        nir_def* keys[NV_MAGIC_CACHE];
        nir_block* blocks[NV_MAGIC_CACHE];
        bool key_signs[NV_MAGIC_CACHE];
        int nkeys = 0;
        nir_metadata_require(impl, nir_metadata_dominance_lca);
        nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr* alu = nir_instr_as_alu(instr);
                if ((alu->op != nir_op_udiv && alu->op != nir_op_umod &&
                     alu->op != nir_op_idiv && alu->op != nir_op_imod) ||
                    alu->def.bit_size != 32 || alu->def.num_components != 1 ||
                    alu->src[1].src.ssa->num_components != 1)
                    continue;
                nir_def* key = alu->src[1].src.ssa;
                bool sign = alu->op == nir_op_idiv || alu->op == nir_op_imod;
                int i = 0;
                while (i < nkeys && (keys[i] != key || key_signs[i] != sign)) i++;
                if (i == nkeys) {
                    if (nkeys == NV_MAGIC_CACHE) continue;
                    keys[i] = key; key_signs[i] = sign; blocks[i] = NULL;
                    nkeys++;
                }
                blocks[i] = nir_dominance_lca(blocks[i], block);
            }
        }
        int nmagic = 0;
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr* alu = nir_instr_as_alu(instr);
                if (alu->op != nir_op_udiv && alu->op != nir_op_umod &&
                    alu->op != nir_op_idiv && alu->op != nir_op_imod)
                    continue;
                if (alu->def.bit_size != 32 || alu->def.num_components != 1)
                    continue;
                uint32_t k;
                if (def_const(alu->src[1].src.ssa, alu->src[1].swizzle[0], &k) &&
                    k && !(k & (k - 1)))
                    continue;   /* peephole reduces it to shift/mask */
                b.cursor = nir_before_instr(instr);
                nir_def* x = nir_ssa_for_alu_src(&b, alu, 0);
                nir_def* y = nir_ssa_for_alu_src(&b, alu, 1);
                nir_def *q, *r;
                nir_def* ax = x, *ay = y;
                bool is_signed = alu->op == nir_op_idiv || alu->op == nir_op_imod;
                nir_def *sx = NULL, *sy = NULL;
                if (is_signed) {
                    sx = nir_ilt(&b, x, nir_imm_int(&b, 0));
                    sy = nir_ilt(&b, y, nir_imm_int(&b, 0));
                    ax = nir_bcsel(&b, sx, nir_ineg(&b, x), x);
                    ay = nir_bcsel(&b, sy, nir_ineg(&b, y), y);
                }
                nir_def* big = NULL;
                nir_block* placement = NULL;
                for (int i = 0; i < nkeys; i++)
                    if (keys[i] == y && key_signs[i] == is_signed) placement = blocks[i];
                nir_def* m = magic_of(&b, y, ay, is_signed, placement, &big,
                                      mys, mms, mbs, signs, &nmagic);
                b.cursor = nir_before_instr(instr);
                if (m)
                    divmod_magic(&b, ax, ay, m, big, &q, &r);
                else
                    divmod_seq(&b, ax, ay, &q, &r);
                if (is_signed) {
                    q = nir_bcsel(&b, nir_ine(&b, sx, sy), nir_ineg(&b, q), q);
                    r = nir_bcsel(&b, sx, nir_ineg(&b, r), r);
                }
                nir_def_rewrite_uses(&alu->def,
                    (alu->op == nir_op_udiv || alu->op == nir_op_idiv) ? q : r);
                nir_instr_remove(instr);
                progress = true;
            }
        }
    }
    return progress;
}

/* root variable of a deref chain, or NULL for cast/pointer chains */
static nir_variable* deref_root_var(nir_deref_instr* d) {
    while (d->deref_type != nir_deref_type_var) {
        if (d->deref_type != nir_deref_type_array &&
            d->deref_type != nir_deref_type_struct)
            return NULL;
        d = nir_instr_as_deref(nir_def_instr(d->parent.ssa));
    }
    return d->var;
}

/* Dynamically indexed private arrays cannot scalarize to SSA and this
 * backend has no per-thread scratch (LDL/STL) path: give each thread a
 * private slice of a new shared array instead (slice base =
 * local_invocation_index * array_len, so threads never alias).  Runs before
 * the shared explicit-io lowering, which then handles the new variable.
 * Only flat element access is supported; anything else is left alone. */
static bool lower_private_arrays(nir_shader* nir) {
    if (nir->info.stage != MESA_SHADER_COMPUTE)
        return false;
    unsigned nthreads = nir->info.workgroup_size[0] *
                        nir->info.workgroup_size[1] *
                        nir->info.workgroup_size[2];
    /* The slice base uses the runtime local invocation id, so the allocation
     * must stay at the baked workgroup size. */
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_foreach_variable_in_list_safe(var, &impl->locals) {
            if (var->data.mode != nir_var_function_temp ||
                !glsl_type_is_array(var->type))
                continue;
            bool dynamic = false, simple = true;
            nir_foreach_block(block, impl) {
                nir_foreach_instr(instr, block) {
                    if (instr->type == nir_instr_type_deref) {
                        nir_deref_instr* d = nir_instr_as_deref(instr);
                        if (deref_root_var(d) != var)
                            continue;
                        if (d->deref_type == nir_deref_type_var)
                            continue;
                        if (d->deref_type != nir_deref_type_array ||
                            nir_instr_as_deref(nir_def_instr(d->parent.ssa))
                                ->deref_type != nir_deref_type_var) {
                            simple = false;   /* nested/struct access */
                            continue;
                        }
                        if (!nir_src_is_const(d->arr.index))
                            dynamic = true;
                    } else if (instr->type == nir_instr_type_intrinsic) {
                        nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
                        if (intr->intrinsic != nir_intrinsic_load_deref &&
                            intr->intrinsic != nir_intrinsic_store_deref &&
                            intr->intrinsic != nir_intrinsic_copy_deref)
                            continue;
                        nir_deref_instr* d = nir_src_as_deref(intr->src[0]);
                        if (d && d->deref_type == nir_deref_type_var &&
                            d->var == var)
                            simple = false;   /* whole-array access */
                    }
                }
            }
            if (!dynamic || !simple)
                continue;
            unsigned len = glsl_get_length(var->type);
            const struct glsl_type* elem = glsl_get_array_element(var->type);
            nir_variable* sv = nir_variable_create(
                nir, nir_var_mem_shared,
                glsl_array_type(elem, len * nthreads, 0),
                ralloc_asprintf(nir, "priv_%s", var->name ? var->name : "arr"));
            /* pass 1: offset every element index into the thread's slice */
            nir_foreach_block(block, impl) {
                nir_foreach_instr(instr, block) {
                    if (instr->type != nir_instr_type_deref)
                        continue;
                    nir_deref_instr* d = nir_instr_as_deref(instr);
                    if (d->deref_type != nir_deref_type_array ||
                        deref_root_var(d) != var)
                        continue;
                    d->modes = nir_var_mem_shared;
                    nir_builder b = nir_builder_create(impl);
                    b.cursor = nir_before_instr(instr);
                    nir_def* ix = d->arr.index.ssa;
                    if (ix->bit_size != 32)
                        ix = nir_i2i32(&b, ix);
                    /* flat local index from local_invocation_id (which the
                     * backend emits) and the baked workgroup size */
                    nir_def* lid = nir_load_local_invocation_id(&b);
                    unsigned sx = nir->info.workgroup_size[0];
                    unsigned sy = nir->info.workgroup_size[1];
                    nir_def* li = nir_channel(&b, lid, 0);
                    if (sy > 1 || nir->info.workgroup_size[2] > 1) {
                        li = nir_iadd(&b, li,
                            nir_imul(&b, nir_channel(&b, lid, 1),
                                     nir_imm_int(&b, (int)sx)));
                        li = nir_iadd(&b, li,
                            nir_imul(&b, nir_channel(&b, lid, 2),
                                     nir_imm_int(&b, (int)(sx * sy))));
                    }
                    nir_def* base = nir_imul(&b, li, nir_imm_int(&b, (int)len));
                    nir_src_rewrite(&d->arr.index, nir_iadd(&b, base, ix));
                }
            }
            /* pass 2: re-root the var derefs onto the shared array */
            nir_foreach_block(block, impl) {
                nir_foreach_instr(instr, block) {
                    if (instr->type != nir_instr_type_deref)
                        continue;
                    nir_deref_instr* d = nir_instr_as_deref(instr);
                    if (d->deref_type == nir_deref_type_var && d->var == var) {
                        d->var = sv;
                        d->type = sv->type;
                        d->modes = nir_var_mem_shared;
                    }
                }
            }
            exec_node_remove(&var->node);
            progress = true;
        }
    }
    return progress;
}

/* A dynamically indexed private array costs len*threads bytes of shared once
 * lower_private_arrays slices it, which overflows the 48KB SM limit on the
 * fused GEMV kernels.  Fully unroll the exact-trip-count loops that index such
 * arrays first: the indices fold to constants and vars_to_ssa then keeps the
 * elements in registers, as nvcc does. */
static void unroll_private_array_loops(nir_shader* nir) {
    bool any = false;
    nir_foreach_function_impl(impl, nir) {
        bool has = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_deref)
                    continue;
                nir_deref_instr* d = nir_instr_as_deref(instr);
                if (d->deref_type != nir_deref_type_array ||
                    nir_src_is_const(d->arr.index))
                    continue;
                nir_variable* v = deref_root_var(d);
                if (v && v->data.mode == nir_var_function_temp &&
                    glsl_type_is_array(v->type))
                    has = true;
            }
        }
        /* A divergent loop whose body is straight line hits the same GA10B
         * lane-drop as a divergent if; a 1-2 trip loop unrolls into an if that
         * the predicated-branch path handles. */
        if (!has) {
            nir_metadata_require(impl, nir_metadata_loop_analysis,
                                 (int)nir_var_function_temp, 0);
            nir_foreach_block(block, impl) {
                for (nir_cf_node* n = &block->cf_node; n; n = n->parent) {
                    if (n->type != nir_cf_node_loop) continue;
                    nir_loop* loop = nir_cf_node_as_loop(n);
                    if (loop->info && loop->info->exact_trip_count_known &&
                        loop->info->max_trip_count > 0 &&
                        loop->info->max_trip_count <= 2)
                        loop->control = nir_loop_control_unroll;
                }
            }
            any = true;
            continue;
        }
        any = true;
        nir_metadata_require(impl, nir_metadata_loop_analysis,
                             (int)nir_var_function_temp, 0);
        nir_foreach_block(block, impl) {
            for (nir_cf_node* n = &block->cf_node; n; n = n->parent) {
                if (n->type != nir_cf_node_loop)
                    continue;
                nir_loop* loop = nir_cf_node_as_loop(n);
                if (loop->info && loop->info->exact_trip_count_known &&
                    loop->info->max_trip_count > 0 &&
                    loop->info->max_trip_count <= 64)
                    loop->control = nir_loop_control_unroll;
            }
        }
    }
    if (!any)
        return;
    for (int i = 0; i < 8; i++) {
        bool progress = nir_opt_loop_unroll(nir);
        progress |= nir_opt_copy_prop(nir);
        progress |= nir_opt_constant_folding(nir);
        progress |= nir_opt_dce(nir);
        progress |= nir_opt_dead_cf(nir);
        if (!progress)
            break;
    }
}

static nir_def *f32bits(nir_builder *b, uint32_t u) {
    union { uint32_t u; float f; } v = { .u = u };
    return nir_imm_float(b, v.f);
}

static nir_def *cuda_trig(nir_builder *b, nir_def *x, bool cosine) {
    /* CUDA 13.5 ordinary reduction; keep the old MUFU path above its threshold. */
    nir_def *q = nir_f2i32_rtne(b, nir_fmul_imm(b, x, 0.63661974668502808f));
    nir_def *j = nir_i2f32(b, q);
    nir_def *r = nir_ffma(b, j, f32bits(b, 0xbfc90fdau), x);
    r = nir_ffma(b, j, f32bits(b, 0xb3a22168u), r);
    r = nir_ffma(b, j, f32bits(b, 0xa7c234c5u), r);
    if (cosine)
        q = nir_iadd_imm(b, q, 1);
    nir_def *r2 = nir_fmul(b, r, r);
    nir_def *odd = nir_ine(b, nir_iand_imm(b, q, 1), nir_imm_int(b, 0));
    nir_def *base = nir_bcsel(b, odd, f32bits(b, 0x3f800000u), r);
    nir_def *t = nir_fmul(b, r2, base);
    nir_def *p = nir_ffma(b, f32bits(b, 0x37cbac00u), r2,
                          f32bits(b, 0xbab607edu));
    p = nir_bcsel(b, odd, p, f32bits(b, 0xb94d4153u));
    nir_def *c = nir_bcsel(b, odd, f32bits(b, 0x3d2aaabbu),
                           f32bits(b, 0x3c0885e4u));
    p = nir_ffma(b, p, r2, c);
    c = nir_bcsel(b, odd, f32bits(b, 0xbeffffffu),
                  f32bits(b, 0xbe2aaaa8u));
    p = nir_ffma(b, p, r2, c);
    p = nir_ffma(b, p, t, base);
    nir_def *neg = nir_ine(b, nir_iand_imm(b, q, 2), nir_imm_int(b, 0));
    p = nir_bcsel(b, neg, nir_fneg(b, p), p);

    nir_def *turns = nir_fmul_imm(b, x, 0.15915493667125702f);
    nir_def *raw = cosine ? nir_fcos_normalized_2_pi(b, turns)
                          : nir_fsin_normalized_2_pi(b, turns);
    return nir_bcsel(b, nir_fge_imm(b, nir_fabs(b, x), 105615.0f), raw, p);
}

static nir_def *cuda_pow(nir_builder *b, nir_def *a, nir_def *y) {
    /* CUDA 13.5 compensated log2/exp2 for normal positive bases. */
    nir_def *aa = nir_fabs(b, a);
    nir_def *bits = nir_mov(b, aa);
    nir_def *e = nir_iand(b, nir_isub(b, bits, nir_imm_int(b, 0x3f3504f3)),
                          nir_imm_int(b, 0xff800000));
    nir_def *m = nir_mov(b, nir_isub(b, nir_mov(b, aa), e));
    nir_def *ef = nir_fmul_imm(b, nir_i2f32(b, e), 1.1920928955078125e-7f);
    nir_def *u = nir_fsub(b, m, f32bits(b, 0x3f800000u));
    nir_def *v = nir_fadd(b, m, f32bits(b, 0x3f800000u));
    nir_def *r = nir_frcp(b, v);
    nir_def *z = nir_fmul(b, nir_fmul_imm(b, u, 2.0f), r);
    nir_def *z2 = nir_fmul(b, z, z);
    nir_def *h = nir_fmul_imm(b, nir_fsub(b, u, z), 2.0f);
    h = nir_ffma(b, nir_fneg(b, z), u, h);
    h = nir_fmul(b, r, h);
    nir_def *p = nir_ffma(b, f32bits(b, 0x3a2c32e4u), z2,
                          f32bits(b, 0x3b52e7dbu));
    p = nir_ffma(b, p, z2, f32bits(b, 0x3c93bb73u));
    p = nir_ffma(b, p, z2, f32bits(b, 0x3df6384fu));
    p = nir_fmul(b, p, z2);
    nir_def *hi = nir_ffma(b, z, f32bits(b, 0x3fb8aa3bu), ef);
    nir_def *lo = nir_ffma(b, z, f32bits(b, 0x3fb8aa3bu), nir_fsub(b, ef, hi));
    lo = nir_ffma(b, h, f32bits(b, 0x3fb8aa3bu), lo);
    lo = nir_ffma(b, z, f32bits(b, 0x32a55e34u), lo);
    lo = nir_ffma(b, nir_fmul_imm(b, p, 3.0f), h, lo);
    lo = nir_ffma(b, p, z, lo);
    nir_def *sum = nir_fadd(b, hi, lo);
    lo = nir_fsub(b, lo, nir_fsub(b, sum, hi));

    nir_def *ph = nir_fmul(b, sum, y);
    nir_def *err = nir_ffma(b, sum, y, nir_fneg(b, ph));
    nir_def *plo = nir_ffma(b, lo, y, err);
    nir_def *rounded = nir_fround_even(b, ph);
    nir_def *f = nir_fadd(b, nir_fsub(b, ph, rounded), plo);
    p = nir_ffma(b, f32bits(b, 0x391fcb8eu), f, f32bits(b, 0x3aaf85edu));
    p = nir_ffma(b, p, f, f32bits(b, 0x3c1d9856u));
    p = nir_ffma(b, p, f, f32bits(b, 0x3d6357bbu));
    p = nir_ffma(b, p, f, f32bits(b, 0x3e75fdecu));
    p = nir_ffma(b, p, f, f32bits(b, 0x3f317218u));
    p = nir_ffma(b, p, f, f32bits(b, 0x3f800000u));
    nir_def *ei = nir_f2i32(b, rounded);
    nir_def *off = nir_bcsel(b, nir_flt(b, f32bits(b, 0), rounded),
                             nir_imm_int(b, 0), nir_imm_int(b, 0x83000000));
    nir_def *s1 = nir_mov(b, nir_iadd(b, nir_imm_int(b, 0x7f000000), off));
    nir_def *s2 = nir_mov(b, nir_isub(b, nir_ishl_imm(b, ei, 23), off));
    p = nir_fmul(b, nir_fmul(b, p, s1), s2);
    nir_def *overflow = nir_flt(b, f32bits(b, 0x43180000u), nir_fabs(b, ph));
    p = nir_bcsel(b, overflow,
                  nir_bcsel(b, nir_flt_imm(b, ph, 0.0f),
                            f32bits(b, 0), f32bits(b, 0x7f800000u)), p);

    nir_def *raw = nir_fexp2(b, nir_fmul(b, nir_flog2(b, aa), y));
    nir_def *normal = nir_fge_imm(b, a, 1.1754943508222875e-38f);
    return nir_bcsel(b, normal, p, raw);
}

static void lower_cuda_math(nir_shader *nir) {
    nir_foreach_function_impl(impl, nir) {
        nir_builder b = nir_builder_create(impl);
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_alu)
                    continue;
                nir_alu_instr *alu = nir_instr_as_alu(instr);
                if (!alu || (alu->op != nir_op_fsin && alu->op != nir_op_fcos &&
                             alu->op != nir_op_fpow))
                    continue;
                b.cursor = nir_before_instr(instr);
                nir_def *a = alu->src[0].src.ssa;
                nir_def *d;
                if (alu->op == nir_op_fpow)
                    d = cuda_pow(&b, a, alu->src[1].src.ssa);
                else
                    d = cuda_trig(&b, a, alu->op == nir_op_fcos);
                nir_def_replace(&alu->def, d);
            }
        }
    }
}

static bool pair_independent_imma(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        bool changed = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr_safe(instr, block) {
                if (instr->type != nir_instr_type_intrinsic)
                    continue;
                nir_intrinsic_instr* first = nir_instr_as_intrinsic(instr);
                if (first->intrinsic != nir_intrinsic_imma)
                    continue;
                nir_instr* next = nir_instr_next(instr);
                nir_instr* second_instr = next;
                unsigned gap = 0;
                while (second_instr && gap < 24 &&
                       (second_instr->type == nir_instr_type_alu ||
                        second_instr->type == nir_instr_type_load_const)) {
                    second_instr = nir_instr_next(second_instr);
                    gap++;
                }
                if (!gap || !second_instr ||
                    second_instr->type != nir_instr_type_intrinsic)
                    continue;
                nir_intrinsic_instr* second = nir_instr_as_intrinsic(second_instr);
                if (!independent_imma_pair(first, second))
                    continue;
                bool ready = true;
                for (nir_instr* p = next; p != second_instr; p = nir_instr_next(p)) {
                    nir_def* d = nir_instr_def(p);
                    for (unsigned i = 0; i < 7; i++)
                        if (second->src[i].ssa == d)
                            ready = false;
                }
                if (!ready)
                    continue;
                nir_instr_remove(second_instr);
                nir_instr_insert_after(instr, second_instr);
                changed = true;
            }
        }
        progress |= nir_progress(changed, impl, nir_metadata_control_flow);
    }
    return progress;
}

static bool hoist_imma8_independent_alu(nir_shader* nir) {
    bool progress = false;
    nir_foreach_function_impl(impl, nir) {
        nir_metadata_require(impl, nir_metadata_dominance);
        bool changed = false;
        nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
                if (instr->type != nir_instr_type_intrinsic ||
                    nir_instr_as_intrinsic(instr)->intrinsic != nir_intrinsic_imma8)
                    continue;
                nir_intrinsic_instr* mma = nir_instr_as_intrinsic(instr);
                uint32_t variant;
                if (!def_const(mma->src[7].ssa, 0, &variant) || variant != 1 ||
                    !zero_through_casts(mma->src[6].ssa, 0))
                    continue;
                nir_instr* selected[5];
                unsigned count = 0, scanned = 0;
                for (nir_instr* candidate = nir_instr_next(instr);
                     candidate && scanned < 32 && count < 5;
                     candidate = nir_instr_next(candidate), scanned++) {
                    if (candidate->type == nir_instr_type_load_const)
                        continue;
                    if (candidate->type != nir_instr_type_alu)
                        break;
                    nir_alu_instr* alu = nir_instr_as_alu(candidate);
                    switch (alu->op) {
                    case nir_op_iand: case nir_op_ior: case nir_op_ixor:
                    case nir_op_ishl: case nir_op_ishr: case nir_op_ushr:
                        break;
                    default:
                        continue;
                    }
                    if (alu->def.num_components != 1 || alu->def.bit_size != 32)
                        continue;
                    bool ready = true;
                    for (unsigned i = 0; i < nir_op_infos[alu->op].num_inputs && ready; i++) {
                        nir_def* src = alu->src[i].src.ssa;
                        if (!src || src->num_components != 1 || src->bit_size != 32 ||
                            alu->src[i].swizzle[0] != 0) {
                            ready = false;
                            break;
                        }
                        nir_instr* def = nir_def_instr(src);
                        bool available = false;
                        if (def->block == block) {
                            for (nir_instr* p = nir_instr_prev(instr); p && !available;
                                 p = nir_instr_prev(p))
                                available = p == def;
                            for (unsigned j = 0; j < count && !available; j++)
                                available = selected[j] == def;
                        } else {
                            available = nir_block_dominates(def->block, block);
                        }
                        ready = available;
                    }
                    if (ready)
                        selected[count++] = candidate;
                }
                nir_instr* cursor = instr;
                for (unsigned i = 0; i < count; i++) {
                    changed |= nir_instr_move(nir_after_instr(cursor), selected[i]);
                    cursor = selected[i];
                }
            }
        }
        progress |= nir_progress(changed, impl, nir_metadata_control_flow);
    }
    return progress;
}

static bool lower(nir_shader* nir) {
    /* shared variables: assign byte offsets (info.shared_size) and turn
     * derefs into load_shared/store_shared; private locals become SSA where
     * the indexing allows it */
    unroll_private_array_loops(nir);
    nir_lower_indirect_derefs_to_if_else_trees(nir, nir_var_function_temp, 4);
    nir_lower_vars_to_ssa(nir);
    nir_opt_dce(nir);
    lower_private_arrays(nir);
    nir_lower_vars_to_explicit_types(nir, nir_var_mem_shared,
                                     glsl_get_natural_size_align_bytes);
    nir_lower_explicit_io(nir, nir_var_mem_shared,
                          nir_address_format_32bit_offset);
    /* sm_87 caps static shared at 48KB; a private array promoted to a
     * per-thread shared slice can silently push a kernel past it, and the
     * resulting cubin traps at launch instead of failing to build. */
    if (nir->info.shared_size > 49152)
        return false;
    nir_lower_vars_to_ssa(nir);
    nir_lower_system_values(nir);
    nir_lower_compute_system_values(nir, NULL);
    lower_cuda_math(nir);
    lower_half_unpack(nir);
    nir_lower_alu_to_scalar(nir, NULL, NULL);
    nir_lower_load_const_to_scalar(nir);
    nir_lower_phis_to_scalar(nir, NULL, NULL);
    /* MUFU.RCP flushes denormals even when the final quotient is normal. */
    nir_scale_fdiv(nir);
    lower_int_div(nir);
    for (int i = 0; i < 16; i++) {
        bool progress = false;
        progress |= nir_opt_copy_prop(nir);
        progress |= nir_opt_remove_phis(nir);
        progress |= nir_opt_dce(nir);
        progress |= nir_opt_dead_cf(nir);
        /* glsl_to_nir only records NON_WRITEABLE; without CAN_REORDER the
         * CSE below treats every readonly SSBO read as unrepeatable, so the
         * hot loops re-load the same scales instead of keeping them live. */
        nir_opt_access_options ao = { .is_vulkan = false };
        progress |= nir_opt_access(nir, &ao);
        progress |= nir_opt_cse(nir);
        progress |= nir_opt_constant_folding(nir);
        progress |= nir_shader_alu_pass(nir, expose_aligned_offset,
                                        nir_metadata_control_flow, NULL);
        progress |= nv_peephole(nir);
        if (!progress)
            break;
    }
    /* last: the passes above expect 1-bit booleans */
    nir_lower_bool_to_int32(nir);
    for (int i = 0; i < 8; i++) {
        bool progress = false;
        progress |= nir_opt_copy_prop(nir);
        progress |= merge_word_loads(nir);
        progress |= merge_shared_loads(nir);
        progress |= expose_shared_load_offsets(nir);
        /* Wide-load merging introduces aligned offsets after boolean lowering. */
        progress |= nir_shader_alu_pass(nir, expose_aligned_offset,
                                        nir_metadata_control_flow, NULL);
        progress |= nv_invert_not(nir);
        progress |= nv_fold_const_select(nir);
        progress |= fuse_f2i_rtne(nir);
        progress |= nir_opt_dce(nir);
        progress |= nir_opt_cse(nir);
        progress |= nir_opt_constant_folding(nir);
        if (!progress)
            break;
    }
    pair_independent_imma(nir);
    hoist_imma8_independent_alu(nir);
    return true;
}

static void compile_impl(nv_ctx* c, nir_function_impl* impl) {
    uint32_t w[4];
    c->impl = impl;
    nir_metadata_require(impl, nir_metadata_control_flow);
    nir_index_blocks(impl);
    nir_index_ssa_defs(impl);
    c->ndefs = impl->ssa_alloc;
    mark_peeled_dead(c, impl);

    c->block_end = calloc(impl->num_blocks + 1, sizeof(uint32_t));
    c->iv = calloc(c->ndefs ? c->ndefs : 1, sizeof(interval));
    c->def_reg = malloc((c->ndefs ? c->ndefs : 1) * sizeof(int));
    c->fold = calloc(c->ndefs ? c->ndefs : 1, 1);
    mark_folds(c, impl);
    for (unsigned i = 0; i < c->ndefs; i++)
        c->def_reg[i] = -1;

    bool has_jump = false;
    nir_foreach_block(block, impl) {
        if (!scan_block_cb(c, block, &has_jump))
            return;
    }

    /* count loops, then number for real */
    number_list(c, &impl->body);
    unsigned nloops = c->nloops;
    c->loop_start = calloc(nloops ? nloops : 1, sizeof(uint32_t));
    c->loop_end = calloc(nloops ? nloops : 1, sizeof(uint32_t));
    c->pos = 0;
    c->nloops = 0;
    number_list(c, &impl->body);
    liveness_list(c, &impl->body);
    if (c->failed)
        return;

    c->esc_reg = has_jump ? NV_ONE_REG + 1 : -1;
    c->first_alloc = NV_ONE_REG + 1 + (has_jump ? 1 : 0);
    /* Reserve the IMMA fragment window up front so no other value can occupy
     * it: allocating above max_reg fails on register-heavy fused GEMV kernels
     * (max_reg already ~244 of 253).  B=win, A=win+2, D=win+6, C=win+10 keeps
     * A/D 4-aligned and B 2-aligned when win == 2 (mod 4). */
    c->imma_win = -1;
    c->ddiv_base = -1;
    c->pred_cache_reg = -1;
    c->pred_cache_p = -1;
    for (int i = 0; i < 8; i++) c->pred_def[i] = -1;
    int has_imma = 0;
    {
        nir_block *blk;
        nir_foreach_block(blk, impl) {
            nir_instr *ins;
            nir_foreach_instr(ins, blk) {
                if (ins->type == nir_instr_type_intrinsic &&
                    (nir_instr_as_intrinsic(ins)->intrinsic == nir_intrinsic_imma ||
                     nir_instr_as_intrinsic(ins)->intrinsic == nir_intrinsic_imma8))
                    has_imma = 1;
            }
        }
        if (has_imma) {
            /* every zero accumulator rides RZ, so the C window is unneeded */
            int all_zero = 1;
            nir_foreach_block(blk2, impl) {
                nir_instr *ins2;
                nir_foreach_instr(ins2, blk2) {
                    if (ins2->type != nir_instr_type_intrinsic) continue;
                    nir_intrinsic_instr *ii = nir_instr_as_intrinsic(ins2);
                    if (ii->intrinsic != nir_intrinsic_imma &&
                        ii->intrinsic != nir_intrinsic_imma8) continue;
                    if (!zero_through_casts(ii->src[6].ssa, 0))
                        all_zero = 0;
                }
            }
            int win = all_zero ? 6 : 10;
            /* lowest 2-mod-4 base above scratch/one/esc: A stays 4-aligned,
             * B 2-aligned, and every later allocation moves down with it */
            int w = ((c->first_alloc + 1) & ~3) + 2;
            if (w + win <= NV_GPR_LIMIT) {
                c->imma_win = w;
                c->first_alloc = w + win;
            }
        }
    }
    c->max_reg = c->first_alloc;
    assign_registers(c);
    if (c->failed)
        return;
    bool direct_imma = has_imma && c->imma_win >= 0;
    nir_foreach_block(block, impl) {
        nir_foreach_instr(instr, block) {
            if (!direct_imma || instr->type != nir_instr_type_intrinsic)
                continue;
            nir_intrinsic_instr* intr = nir_instr_as_intrinsic(instr);
            if (intr->intrinsic != nir_intrinsic_imma &&
                intr->intrinsic != nir_intrinsic_imma8)
                continue;
            if (!zero_through_casts(intr->src[6].ssa, 0)) {
                direct_imma = false;
                continue;
            }
            for (unsigned part = 0; part < 2; part++) {
                unsigned start = part ? 4 : 0, count = part ? 2 : 4;
                int base = -1;
                for (unsigned j = 0; j < count; j++) {
                    opnd source = get_opnd(c, intr->src[start + j].ssa, 0);
                    if (source.is_const || (j && source.reg != base + (int)j) ||
                        (!j && (source.reg & (int)(count - 1)))) {
                        direct_imma = false;
                        break;
                    }
                    if (!j) base = source.reg;
                }
            }
        }
    }
    if (c->failed)
        return;
    if (direct_imma) {
        /* Removing four unused slots preserves every fragment's alignment. */
        for (unsigned i = 0; i < c->ndefs; i++)
            if (c->def_reg[i] >= c->first_alloc)
                c->def_reg[i] -= 4;
        c->first_alloc -= 4;
        c->max_reg -= 4;
        c->bp_n = 1;
        c->bp_reg[0] = c->imma_win;
    }

    /* Constant prologue.  Only take registers that fit inside the slack the
     * GPR granule already rounds up to, so the declaration -- and therefore
     * occupancy -- is unchanged.  IMMA kernels are excluded: their fragment
     * window and address pairs grow above max_reg during emission and would
     * be pushed past the granule by the reservation. */
    if (!has_imma) {
        nir_block* blk;
        nir_foreach_block(blk, impl) {
            nir_instr* ins;
            nir_foreach_instr(ins, blk) {
                if (ins->type != nir_instr_type_load_const)
                    continue;
                nir_load_const_instr* lc = nir_instr_as_load_const(ins);
                if (lc->def.num_components != 1 || lc->def.bit_size != 32)
                    continue;
                uint32_t v = lc->value[0].u32;
                if (!v)
                    continue;
                int nu = 0;
                nir_foreach_use(u, &lc->def) nu++;
                if (nu < 3)
                    continue;
                int dup = 0;
                for (int h = 0; h < c->ncc_hot; h++)
                    if (c->cc_hot[h] == v) { dup = 1; break; }
                if (!dup && c->ncc_hot < 32)
                    c->cc_hot[c->ncc_hot++] = v;
            }
        }
        unsigned g0 = ((unsigned)c->max_reg + 2 + 7) & ~7u;
        if (g0 < 32) g0 = 32;
        int slack = (int)g0 - (c->max_reg + 2);
        int k = slack < c->ncc_hot ? slack : c->ncc_hot;
        if (k > 8) k = 8;
        if (k > 0) {
            c->cc_base = c->max_reg;
            c->cc_cap = k;
            c->max_reg += k;
        }
    }

    /* Barrier registers hold garbage at warp launch.  Clear all 16 (B0..B15)
     * as nvcc does at entry: B0 is the serial scoreboard the first ALU waits,
     * and BSSY divergence barriers must start clean. */
    for (unsigned bar = 0; bar < 16; bar++) {
        nv_bclear(w, (uint8_t)bar, ct_sync(1));
        emit(c, w);
    }
    e_mov(c, NV_ONE_REG, nv_imm(1));
    if (has_jump)
        e_mov(c, c->esc_reg, nv_imm(0xffffffffu));
    /* Placeholder slots: which constants earn a register is only known after
     * the body is emitted, so the MOVs are patched in here afterwards.  Entry
     * dominates every use, which is what makes the cache safe across paths. */
    for (int i = 0; i < c->cc_cap; i++) {
        nv_nop(w, ct_alu());
        c->cc_slot[i] = nv_asm_emit(c->out, w);
    }
    for (unsigned b = 0; b < NV_MAX_SSBO; b++) {
        if (!c->ssbo_used[b])
            continue;
        nv_uldc(w, NV_GLOBAL_UR, 0, NV_CB0_GLOBAL_BASE, NV_MT_B64, 1, ct_alu());
        emit(c, w);
        break;
    }
    emit_cf_list(c, &impl->body);
    nv_exit(w, ct_branch());
    emit(c, w);
    for (int i = 0; i < c->ncc; i++) {
        uint32_t mw[4];
        nv_mov(mw, (uint8_t)(c->cc_base + i), nv_imm(c->cc_imm[i]), ct_alu());
        memcpy(c->out->w[c->cc_slot[i]], mw, 16);
    }
}

/* ---- dependency-aware scoreboard scheduling ------------------------------ */
   /* nvcc IMAD.WIDE -> IADD3(high) chain mode */

static int sched_cf(unsigned op) {
    /* opcodes verified against the nv_sass.c encoders: BCLEAR/BMOV (0x155/
     * 0x156) are barrier bookkeeping, not control flow, so they must not split
     * a region.  BAR is 0x11d, SHFL 0x189, LDS 0x184, STS 0x188. */
    return op == 0x147 || op == 0x14d || op == 0x141 || op == 0x142 ||
           op == 0x145 || op == 0x11d || op == 0x148 || op == 0x192;
}
#define SCHED_MAX_SRC 16
static void sched_srcs(const uint32_t w[4], unsigned op, unsigned form,
                       int* out, int* nout) {
    int n = 0;
    unsigned r;
    if (op == 0x186) {                    /* STG: address pair then data */
        r = (unsigned)nv_get_field(w, 24, 32);
        if (r != 255) {
            out[n++] = (int)r;
            /* addr64 (bit 90): the store reads the high half too.  Missing it
             * lets a store issue against a stale address half -> MMU trap. */
            if (nv_get_field(w, 90, 91) && r + 1 < 255) out[n++] = (int)r + 1;
        }
        r = (unsigned)nv_get_field(w, 32, 40);
        unsigned mt = (unsigned)nv_get_field(w, 73, 76);
        unsigned count = mt == 6 ? 4 : mt == 5 ? 2 : 1;
        if (r != 255)
            for (unsigned i = 0; i < count && r + i < 255; i++) out[n++] = (int)(r + i);
        *nout = n;
        return;
    }
    if (op == 0x184 || op == 0x188) {
        r = (unsigned)nv_get_field(w, 24, 32);
        if (r != 255) out[n++] = (int)r;
        if (op == 0x188) {
            r = (unsigned)nv_get_field(w, 32, 40);
            unsigned mt = (unsigned)nv_get_field(w, 73, 76);
            unsigned count = mt == 6 ? 4 : mt == 5 ? 2 : 1;
            if (r != 255)
                for (unsigned i = 0; i < count && r + i < 255; i++) out[n++] = (int)(r + i);
        }
        *nout = n;
        return;
    }
    if (op == 0x189) {                    /* SHFL: src, delta (clamp is IMM) */
        r = (unsigned)nv_get_field(w, 24, 32); if (r != 255) out[n++] = (int)r;
        /* bits 40..48 are the clamp IMMEDIATE, not a register: taking them as
         * one invents a register index whose live dependency then gets cleared.
         * bits 32..40 hold delta only for IDX or a register delta; an immediate
         * BFLY/UP/DOWN leaves them zero. */
        r = (unsigned)nv_get_field(w, 32, 40);
        if (r != 255 && r != 0) out[n++] = (int)r;
        *nout = n;
        return;
    }
    if (op == 0x037) {                    /* IMMA: A 4 regs, B 2, C 4 */
        r = (unsigned)nv_get_field(w, 24, 32);
        if (r != 255) for (int k = 0; k < 4 && r + k < 255; k++) out[n++] = (int)r + k;
        r = (unsigned)nv_get_field(w, 32, 40);
        if (r != 255) for (int k = 0; k < 2 && r + k < 255; k++) out[n++] = (int)r + k;
        r = (unsigned)nv_get_field(w, 64, 72);
        if (r != 255) for (int k = 0; k < 4 && r + k < 255; k++) out[n++] = (int)r + k;
        *nout = n;
        return;
    }
    if (op == 0x181) {                    /* LDG: address only (base is uniform) */
        r = (unsigned)nv_get_field(w, 24, 32);
        if (r != 255) {
            out[n++] = (int)r;
            if (nv_get_field(w, 90, 91) && r + 1 < 255) out[n++] = (int)r + 1;
        }
        *nout = n;
        return;
    }
    r = (unsigned)nv_get_field(w, 24, 32); if (r != 255) out[n++] = (int)r;
    if (form == 1) {
        r = (unsigned)nv_get_field(w, 32, 40); if (r != 255) out[n++] = (int)r;
        r = (unsigned)nv_get_field(w, 64, 72); if (r != 255) out[n++] = (int)r;
    } else if (form >= 2 && form <= 5) {
        r = (unsigned)nv_get_field(w, 64, 72); if (r != 255) out[n++] = (int)r;
    } else {
        r = (unsigned)nv_get_field(w, 32, 40); if (r != 255) out[n++] = (int)r;
        r = (unsigned)nv_get_field(w, 64, 72); if (r != 255) out[n++] = (int)r;
    }
    *nout = n;
}

/* Per-register scoreboard tracking.  ct_* marks a variable-latency producer
 * with wr_bar != 7 and a store with rd_bar != 7, but the sticky g_mem_pending
 * flag only makes the *next* instruction wait, so once loads no longer wait on
 * themselves a distant consumer would read a stale register.  Add the wait each
 * real register dependency needs.
 *
 * This only ever ADDS to the wait mask the emitter already chose: removing a
 * conservative wait is what broke the shared-memory reductions. */
#define SB_BATCH 12

static void sched_scoreboards(nv_asm* a) {
    unsigned reg_bar[256], wr_wait[256];
    memset(reg_bar, 0, sizeof reg_bar);
    memset(wr_wait, 0, sizeof wr_wait);
    unsigned outstanding = 0;
    unsigned pending_stores = 0;
    unsigned pending_reads = 0;
    unsigned cnt[8] = {0};
    for (unsigned k = 0; k < a->n; k++) {
        uint32_t* w = a->w[k];
        unsigned op = (unsigned)nv_get_field(w, 0, 9);
        unsigned form = (unsigned)nv_get_field(w, 9, 12);
        if (op == 0x155 || op == 0x156)
            continue;
        unsigned wr = (unsigned)nv_get_field(w, 110, 113);
        unsigned rd = (unsigned)nv_get_field(w, 113, 116);
        int srcs[SCHED_MAX_SRC], ns = 0;
        sched_srcs(w, op, form, srcs, &ns);
        unsigned need = (unsigned)nv_get_field(w, 116, 122);
        for (int t = 0; t < ns; t++)
            if (srcs[t] >= 0 && srcs[t] < 256)
                need |= reg_bar[srcs[t]];
        int dst = (int)nv_get_field(w, 16, 24);
        if (op == 0x186 || op == 0x187) dst = -1;
        unsigned dw = 1;
        if (op == 0x025 || op == 0x0b9) dw = 2;
        if (op == 0x181 || op == 0x184) {
            unsigned mt = (unsigned)nv_get_field(w, 73, 76);
            dw = mt == 6 ? 4 : mt == 5 ? 2 : 1;
        }
        if (op == 0x037 || op == 0x038) dw = 4;         /* IMMA D window */
        if (dst >= 0 && dst < 256)
            for (unsigned e = 0; e < dw && dst + (int)e < 256; e++)
                need |= wr_wait[dst + (int)e] | reg_bar[dst + (int)e];
        bool prod = wr != 7;
        bool store = wr == 7 && rd != 7;
        if (op == 0x184) need |= pending_stores;
        bool drain = sched_cf(op) || store || op == 0x1a8;
        if (drain) {
            need |= outstanding;
            outstanding = 0;
            memset(cnt, 0, sizeof cnt);
            memset(reg_bar, 0, sizeof reg_bar);
        }
        if (prod && wr < 8) need |= pending_reads & (1u << wr);
        if (prod && wr < 8 && cnt[wr] >= SB_BATCH)
            need |= 1u << wr;
        if (rd != 7 && rd < 8 && cnt[rd] >= SB_BATCH)
            need |= 1u << rd;
        for (int b = 0; b < 8; b++)
            if ((need >> b) & 1) cnt[b] = 0;
        for (unsigned r = 0; r < 256; r++) {
            reg_bar[r] &= ~need;
            wr_wait[r] &= ~need;
        }
        outstanding &= ~need;
        pending_stores &= ~need;
        pending_reads &= ~need;
        if (rd != 7) {
            for (int t = 0; t < ns; t++)
                if (srcs[t] >= 0 && srcs[t] < 256)
                    wr_wait[srcs[t]] |= 1u << rd;
            outstanding |= 1u << rd;
            pending_reads |= 1u << rd;
            if (rd < 8) cnt[rd]++;
        }
        nv_set_field(w, 116, 122, need);
        if (store && rd < 8) pending_stores |= 1u << rd;
        if (prod) {
            if (dst >= 0 && dst < 256)
                for (unsigned e = 0; e < dw && dst + (int)e < 256; e++)
                    reg_bar[dst + (int)e] |= 1u << wr;
            outstanding |= 1u << wr;
            if (wr < 8) cnt[wr]++;
        }
    }
}

bool nv_be_compile_compute(nir_shader* cs, struct nv_be_result* res,
                           uint32_t tex_ssbo_base, char* log, size_t logsz) {
    if (!cs || !res) return false;
    memset(res, 0, sizeof(*res));

    nir_shader* nir = nir_shader_clone(NULL, cs);
    if (!nv_lower_tex(nir, &res->tex_mask, tex_ssbo_base, log, logsz)) {
        ralloc_free(nir);
        return false;
    }
    if (!lower(nir)) {
        snprintf(log, logsz, "shared %u exceeds the 48KB sm_87 cap",
                 nir->info.shared_size);
        res->skipped = 1;
        ralloc_free(nir);
        return true;
    }
    nv_ctx* c = calloc(1, sizeof(*c));
    c->store_guard = -1;
    c->bp_cap = 8;
    nv_asm* asmb = malloc(sizeof(*asmb));
    nv_asm_init(asmb);
    c->out = asmb;

    unsigned nimpl = 0;
    nir_foreach_function_impl(impl, nir) {
        if (nimpl++ == 0)
            compile_impl(c, impl);
        else
            fail(c, "more than one function survived inlining");
    }
    if (nimpl == 0)
        fail(c, "shader has no entry point");
    if (!c->failed) {
        nv_schedule_runs(asmb);
        nv_retime_straight(asmb);
    }
    if (!c->failed && nv_asm_finish(asmb) != 0)
        fail(c, "assembler: unbound label %d at instr %u (%u instrs, %u labels)",
             asmb->bad_label, asmb->bad_instr, asmb->n, asmb->nlabel);
    if (!c->failed) {
        sched_scoreboards(asmb);
        nv_fill_imma_slots(asmb);
    }

    bool ok = !c->failed;
    if (ok) {
        res->bin_words = asmb->n * 4;
        res->bin = malloc(res->bin_words * sizeof(uint32_t));
        memcpy(res->bin, asmb->w, res->bin_words * sizeof(uint32_t));
        /* GA10B SM allocates GPRs per warp in granules with a minimum; a
         * declaration below the floor stalls CTA launch (SKED pc=0).  Round
         * up to a multiple of 8, minimum 32 (nvcc kernels never declare less). */
        uint32_t ng = (uint32_t)c->max_reg + 2;
        ng = (ng + 7u) & ~7u;
        if (ng < 32u) ng = 32u;
        res->meta.num_gprs = ng;
        res->meta.shared_bytes = nir->info.shared_size;
        res->meta.local_bytes = nir->scratch_size;
        res->meta.local_size[0] = nir->info.workgroup_size[0];
        res->meta.local_size[1] = nir->info.workgroup_size[1];
        res->meta.local_size[2] = nir->info.workgroup_size[2];
        if (s_test_hook)
            s_test_hook(nir, res, s_test_hook_user);
    } else if (log) {
        snprintf(log, logsz, "%s", c->log);
    }

    free(c->block_end);
    free(c->loop_start);
    free(c->loop_end);
    free(c->iv);
    free(c->def_reg);
    free(c->mov_alias);
    free(c->fold);
    free(c);
    free(asmb);
    ralloc_free(nir);
    return ok;
}

void nv_be_result_free(struct nv_be_result* res) {
    if (!res) return;
    free(res->bin);
    memset(res, 0, sizeof(*res));
}
