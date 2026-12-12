/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT A100 IME2 (Xsmti8i32mm / Xsmtfp16fp32mm) Raw Instruction Encodings
 *
 * Verified bit-for-bit against SpacemiT clang v1.1.2 (-march=...xsmtvdotii)
 * and llvm-objdump, and against SpacemiT IME2 Architecture Spec (v6):
 *   - All IME2 instructions require VLEN=1024 (vlenb == 128), LMUL=1,
 *     even vd (0, 2, ..., 30), and {vd, vd+1} disjoint from vs1 and vs2.
 *   - Output tile (vd, vd+1) holds 64 x 32-bit elements in exact row-major
 *     8 x 8 layout: element p = row*8 + col accumulates dot(vs1[row], vs2[col]).
 *   - vmadot* i8: M=8, N=8, K=16 (2,048 OPS/insn), vs1=A[8][16], vs2=B^T[8][16]
 *   - vfwmadot  : M=8, N=8, K=8  (1,024 FLOPs/insn, FP16 when UCPM.BF16==0)
 *
 * Using raw .4byte encodings allows standard upstream GCC 15.2 bare-metal
 * toolchains to emit verified SpacemiT A100 IME2 machine code directly.
 */

#ifndef K3AI_IME2_H
#define K3AI_IME2_H

#include "k3ai_internal.h"

#define K3_STR_INNER(x) #x
#define K3_STR(x)       K3_STR_INNER(x)

/* R-type custom-1 (opcode = 0x2b) encoder (GNU as expression, no C casts/suffixes) */
#define K3_IME2_INSN(funct7, vs2, vs1, funct3, vd) \
	(((funct7) << 25) | ((vs2) << 20) | ((vs1) << 15) | \
	 ((funct3) << 12) | ((vd) << 7) | 0x2b)

/* Signed int8 vs1 x Signed int8 vs2 -> int32 (vd, vd+1) */
#define K3_VMADOT_I8(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x71, vs2, vs1, 3, vd)) "\n\t"

/* Signed int8 vs1 x Unsigned uint8 vs2 -> int32 (vd, vd+1) */
#define K3_VMADOTSU_I8(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x71, vs2, vs1, 2, vd)) "\n\t"

/* Unsigned uint8 vs1 x Signed int8 vs2 -> int32 (vd, vd+1) */
#define K3_VMADOTUS_I8(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x71, vs2, vs1, 1, vd)) "\n\t"

/* Unsigned uint8 vs1 x Unsigned uint8 vs2 -> int32 (vd, vd+1) */
#define K3_VMADOTU_I8(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x71, vs2, vs1, 0, vd)) "\n\t"

/* FP16 vs1 x FP16 vs2 -> FP32 (vd, vd+1) [when UCPM.BF16 == 0] */
#define K3_VFWMADOT(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x4F, vs2, vs1, 4, vd)) "\n\t"

/* Native Int4 K=32 matrix multiply (verified against SpacemiT 20260612 toolchain) */
#define K3_VMADOT_I4(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x61, vs2, vs1, 3, vd)) "\n\t"

#define K3_VMADOTSU_I4(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x61, vs2, vs1, 2, vd)) "\n\t"

#define K3_VMADOTUS_I4(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x61, vs2, vs1, 1, vd)) "\n\t"

#define K3_VMADOTU_I4(vd, vs1, vs2) \
	".4byte " K3_STR(K3_IME2_INSN(0x61, vs2, vs1, 0, vd)) "\n\t"

/* Block-quantized FP16-scaled Int4/Int8 matrix multiply (v0 scale register, imm3=0..7).
 * Verified bit-for-bit against SpacemiT 20260612 as (-march=...xsmtvdotii1p0):
 *   vd[8x8 FP16] += (vs1[8xK] * vs2^T[8xK]) * v0[imm3*8 + col]
 *   Note: vd is a SINGLE register (64 x FP16 = 1024 bits), so vd may be odd or even! */
#define K3_VMADOT_HP_I4(vd, vs1, vs2, imm3) \
	".4byte " K3_STR(K3_IME2_INSN(0x68, vs2, vs1, (imm3), vd)) "\n\t"

#define K3_VMADOTUS_HP_I4(vd, vs1, vs2, imm3) \
	".4byte " K3_STR(K3_IME2_INSN(0x6c, vs2, vs1, (imm3), vd)) "\n\t"

#define K3_VMADOTSU_HP_I4(vd, vs1, vs2, imm3) \
	".4byte " K3_STR(K3_IME2_INSN(0x6a, vs2, vs1, (imm3), vd)) "\n\t"

#define K3_VMADOTU_HP_I4(vd, vs1, vs2, imm3) \
	".4byte " K3_STR(K3_IME2_INSN(0x66, vs2, vs1, (imm3), vd)) "\n\t"

#define K3_VMADOT_HP_I8(vd, vs1, vs2, imm3) \
	".4byte " K3_STR(K3_IME2_INSN(0x78, vs2, vs1, (imm3), vd)) "\n\t"

/* Data layout transform instructions (verified against SpacemiT 20260612 toolchain) */
#define K3_VNPACK4(vd, vs1, vs2, imm2) \
	".4byte " K3_STR(K3_IME2_INSN(0x21, vs2, vs1, (imm2), vd)) "\n\t"

#define K3_VPACK(vd, vs1, vs2, imm2) \
	".4byte " K3_STR(K3_IME2_INSN(0x33, vs2, vs1, (imm2), vd)) "\n\t"

#define K3_VUPACK(vd, vs1, vs2, imm2) \
	".4byte " K3_STR(K3_IME2_INSN(0x33, vs2, vs1, (4 + (imm2)), vd)) "\n\t"

/* Internal IME2 prefill GEMM worker-range entry points (called ON A100 workers) */
#ifdef __riscv_vector
void k3ai_ime2_f16_16x32_vfwmadot(const uint16_t *a_pack,
				  const uint16_t *b_pack,
				  float *out_tiles,
				  int kt_cnt);
void k3ai_ime2_f16_16x32_vfwmadot_acc(const uint16_t *a_pack,
				      const uint16_t *b_pack,
				      float *acc_tiles,
				      int kt_cnt,
				      int do_acc);
void k3ai_ime2_f16_8x32_vfwmadot_acc(const uint16_t *a_pack,
				     const uint16_t *b_pack,
				     float *acc_tiles,
				     int kt_cnt,
				     int do_acc);
#endif
void k3ai_q4k_gemm_q8k_ime2_range(const k3ai_block_q4_k_t *w,
				  const k3ai_block_q8_k_t *x,
				  float *y, int batch, int out_dim, int nb,
				  int n0, int n1);

void k3ai_q8_0_gemm_q8_0_ime2_range(const k3ai_block_q8_0_t *w,
				    const k3ai_block_q8_0_t *x,
				    float *y, int batch, int out_dim, int nb,
				    int n0, int n1);

#endif /* K3AI_IME2_H */
