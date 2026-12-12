/* SPDX-License-Identifier: Apache-2.0 */
#ifndef K3AI_INTERNAL_H
#define K3AI_INTERNAL_H

#include "k3ai.h"

#ifdef __riscv_vector
#include <riscv_vector.h>
#endif

/* Parallel execution dispatch (defined in k3ai_norm_act.c) */
void k3ai_parallel_for(int total, int grain, k3ai_task_fn fn, void *ctx);

/* Serial range helpers for fused 3-way QKV dispatch (defined in k3ai_quant.c) */
void k3ai_q4k_gemv_q8k_range(const k3ai_block_q4_k_t *w, const k3ai_block_q8_k_t *x,
			     float *y, int r0, int r1, int nb);
void k3ai_q6k_gemv_q8k_range(const k3ai_block_q6_k_t *w, const k3ai_block_q8_k_t *x,
			     float *y, int r0, int r1, int nb);

/* Hardware Zicbop read prefetch hint (no-op on platforms without Zicbop) */
static inline void k3ai_prefetch_r(const void *addr)
{
#if defined(__riscv_zicbop)
	__asm__ volatile("prefetch.r 0(%0)" :: "r"(addr));
#else
	__builtin_prefetch(addr, 0, 1);
#endif
}

/*
 * Fast FP16 -> FP32 conversion:
 * Uses hardware Zfh (flh + fcvt.s.h) on SpacemiT K3 X100, with exact
 * IEEE-754 software fallback for baseline RV64GCV toolchains.
 */
static inline float k3ai_fp16_to_fp32(uint16_t h)
{
#if defined(__riscv_zfh) || defined(__riscv_zfhmin)
	float f;
	__asm__ volatile(
		"fmv.h.x  %0, %1\n\t"
		"fcvt.s.h %0, %0\n\t"
		: "=&f"(f)
		: "r"((uint64_t)h)
	);
	return f;
#else
	uint32_t sign = ((uint32_t)(h & 0x8000u)) << 16;
	uint32_t exp  = (h >> 10) & 0x1fu;
	uint32_t mant = h & 0x03ffu;
	uint32_t bits;

	if (exp == 0) {
		if (mant == 0) {
			bits = sign;
		} else {
			/* Subnormal FP16 -> normal FP32 */
			exp = 1;
			while ((mant & 0x0400u) == 0) {
				mant <<= 1;
				exp--;
			}
			mant &= 0x03ffu;
			bits = sign | ((exp + 112u) << 23) | (mant << 13);
		}
	} else if (exp == 31u) {
		bits = sign | 0x7f800000u | (mant << 13);
	} else {
		bits = sign | ((exp + 112u) << 23) | (mant << 13);
	}

	union {
		uint32_t u;
		float    f;
	} cvt;
	cvt.u = bits;
	return cvt.f;
#endif
}

/* Fast FP32 -> FP16 conversion (hardware Zfh fcvt.h.s + IEEE-754 fallback) */
static inline uint16_t k3ai_fp32_to_fp16(float f)
{
#if defined(__riscv_zfh) || defined(__riscv_zfhmin)
	uint64_t h;
	__asm__ volatile(
		"fcvt.h.s %1, %1\n\t"
		"fmv.x.h  %0, %1\n\t"
		: "=r"(h), "+f"(f)
	);
	return (uint16_t)h;
#else
	union { float f; uint32_t u; } u;
	u.f = f;
	uint32_t sign = (u.u >> 16) & 0x8000u;
	int32_t exp = (int32_t)((u.u >> 23) & 0xffu) - 127 + 15;
	uint32_t mant = u.u & 0x007fffffu;
	if (exp <= 0) return (uint16_t)sign;
	if (exp >= 31) return (uint16_t)(sign | 0x7c00u);
	return (uint16_t)(sign | ((uint32_t)exp << 10) | ((mant + 0x1000u) >> 13));
#endif
}

/* Freestanding FP64 sqrt using hardware RV64D fsqrt.d (zero libm dependency) */
static inline double k3ai_sqrt_f64(double x)
{
#if defined(__riscv_flen) && (__riscv_flen >= 64)
	double r;
	__asm__ volatile("fsqrt.d %0, %1" : "=f"(r) : "f"(x));
	return r;
#else
	if (x <= 0.0)
		return 0.0;
	double r = x;
	for (int i = 0; i < 16; i++)
		r = 0.5 * (r + x / r);
	return r;
#endif
}

static inline float k3ai_sqrt_f32(float x)
{
#if defined(__riscv_flen) && (__riscv_flen >= 32)
	float r;
	__asm__ volatile("fsqrt.s %0, %1" : "=f"(r) : "f"(x));
	return r;
#else
	return (float)k3ai_sqrt_f64((double)x);
#endif
}

static inline float k3ai_rsqrt_f32_hp(float x)
{
	return (float)(1.0 / k3ai_sqrt_f64((double)x));
}

/*
 * Fast RVV 1.0 FP32 vector exp(x) at LMUL=4.
 * Polynomial and range-reduction constants adapted from SpacemiT spine-kernel
 * (_spe_unary_f32f32_exp_hp in src/rvv/asm/spe_unary_inner_kernel.h).
 * Max relative error < 2e-7 across [-85.0f, 85.0f].
 */
#ifdef __riscv_vector
static inline vfloat32m4_t k3ai_rvv_exp_f32m4(vfloat32m4_t x, size_t vl)
{
	const float lower_range   = -85.0f;
	const float upper_range   =  85.0f;
	const float rounding_bias = 12582912.0f;            /* 1.5 * 2^23 */
	const float log2e         = 1.44269504088896341f;
	const float ln2_hi        = -6.93145752e-1f;
	const float ln2_lo        = -1.42860677e-6f;
	const float c5            = 0x1.694000p-10f;
	const float c4            = 0x1.125edcp-7f;
	const float c3            = 0x1.555b5ap-5f;
	const float c2            = 0x1.555450p-3f;
	const float c1            = 0x1.fffff6p-2f;
	const int32_t min_exp     = (int32_t)0xC1000000u; /* -126 << 23 */
	const int32_t max_exp     = (int32_t)0x3F800000u; /* +127 << 23 */

	x = __riscv_vfmax_vf_f32m4(x, lower_range, vl);
	x = __riscv_vfmin_vf_f32m4(x, upper_range, vl);

	vfloat32m4_t z = __riscv_vfmacc_vf_f32m4(
		__riscv_vfmv_v_f_f32m4(rounding_bias, vl), log2e, x, vl);
	vfloat32m4_t n = __riscv_vfsub_vf_f32m4(z, rounding_bias, vl);

	vfloat32m4_t r = __riscv_vfmacc_vf_f32m4(x, ln2_hi, n, vl);
	r = __riscv_vfmacc_vf_f32m4(r, ln2_lo, n, vl);

	vfloat32m4_t p = __riscv_vfmv_v_f_f32m4(c5, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, r, vl), c4, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, r, vl), c3, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, r, vl), c2, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, r, vl), c1, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, r, vl), 1.0f, vl);

	/* Reconstruct 2^n as two safe IEEE-754 scale factors s1 * s2 */
	vint32m4_t e  = __riscv_vsll_vx_i32m4(__riscv_vreinterpret_v_f32m4_i32m4(z), 23, vl);
	vint32m4_t e2 = __riscv_vmin_vx_i32m4(e, max_exp, vl);
	e2 = __riscv_vmax_vx_i32m4(e2, min_exp, vl);
	vint32m4_t e1 = __riscv_vsub_vv_i32m4(e, e2, vl);
	e1 = __riscv_vadd_vx_i32m4(e1, max_exp, vl);
	e2 = __riscv_vadd_vx_i32m4(e2, max_exp, vl);

	vfloat32m4_t s1 = __riscv_vreinterpret_v_i32m4_f32m4(e1);
	vfloat32m4_t s2 = __riscv_vreinterpret_v_i32m4_f32m4(e2);

	vfloat32m4_t rs1 = __riscv_vfmul_vv_f32m4(r, s1, vl);
	vfloat32m4_t res = __riscv_vfmacc_vv_f32m4(s1, p, rs1, vl);
	return __riscv_vfmul_vv_f32m4(res, s2, vl);
}

/* Fast RVV 1.0 FP32 reciprocal 1/x with vfrec7 + 2 Newton-Raphson iterations (< 1 ULP) */
static inline vfloat32m4_t k3ai_rvv_rcp_f32m4(vfloat32m4_t d, size_t vl)
{
	vfloat32m4_t two = __riscv_vfmv_v_f_f32m4(2.0f, vl);
	vfloat32m4_t r = __riscv_vfrec7_v_f32m4(d, vl);
	r = __riscv_vfmul_vv_f32m4(r, __riscv_vfnmsac_vv_f32m4(two, d, r, vl), vl);
	r = __riscv_vfmul_vv_f32m4(r, __riscv_vfnmsac_vv_f32m4(two, d, r, vl), vl);
	return r;
}

/* Fast RVV 1.0 FP32 Pade [13/6] tanh(x) at LMUL=4 (spine-kernel constants) */
static inline vfloat32m4_t k3ai_rvv_tanh_f32m4(vfloat32m4_t z, size_t vl)
{
	const float alpha_13 = -2.76076847742355e-16f;
	const float alpha_11 =  2.00018790482477e-13f;
	const float alpha_9  = -8.60467152213735e-11f;
	const float alpha_7  =  5.12229709037114e-08f;
	const float alpha_5  =  1.48572235717979e-05f;
	const float alpha_3  =  6.37261928875436e-04f;
	const float alpha_1  =  4.89352455891786e-03f;
	const float beta_6   =  1.19825839466702e-06f;
	const float beta_4   =  1.18534705686654e-04f;
	const float beta_2   =  2.26843463243900e-03f;
	const float beta_0   =  4.89352518554385e-03f;

	z = __riscv_vfmax_vf_f32m4(z, -9.0f, vl);
	z = __riscv_vfmin_vf_f32m4(z,  9.0f, vl);
	vfloat32m4_t z2 = __riscv_vfmul_vv_f32m4(z, z, vl);

	vfloat32m4_t p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vf_f32m4(z2, alpha_13, vl), alpha_11, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, z2, vl), alpha_9, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, z2, vl), alpha_7, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, z2, vl), alpha_5, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, z2, vl), alpha_3, vl);
	p = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(p, z2, vl), alpha_1, vl);
	p = __riscv_vfmul_vv_f32m4(p, z, vl);

	vfloat32m4_t q = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vf_f32m4(z2, beta_6, vl), beta_4, vl);
	q = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(q, z2, vl), beta_2, vl);
	q = __riscv_vfadd_vf_f32m4(__riscv_vfmul_vv_f32m4(q, z2, vl), beta_0, vl);

	return __riscv_vfmul_vv_f32m4(p, k3ai_rvv_rcp_f32m4(q, vl), vl);
}

/*
 * Fast tree-folded e32m4 horizontal sum (ported from llama.cpp spacemit
 * rvv_kernels.cpp::forward_rms_norm_f32): folds 4 m1 sub-registers before
 * a single m1 vfredusum, avoiding long m4 reduction latency!
 */
static inline float k3ai_rvv_sum_f32m4(vfloat32m4_t vacc)
{
	size_t vl1 = __riscv_vsetvlmax_e32m1();
	vfloat32m1_t s01 = __riscv_vfadd_vv_f32m1(
		__riscv_vget_v_f32m4_f32m1(vacc, 0),
		__riscv_vget_v_f32m4_f32m1(vacc, 1), vl1);
	vfloat32m1_t s23 = __riscv_vfadd_vv_f32m1(
		__riscv_vget_v_f32m4_f32m1(vacc, 2),
		__riscv_vget_v_f32m4_f32m1(vacc, 3), vl1);
	vfloat32m1_t s = __riscv_vfadd_vv_f32m1(s01, s23, vl1);
	vfloat32m1_t vz = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	return __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(s, vz, vl1));
}
#endif /* __riscv_vector */

#endif /* K3AI_INTERNAL_H */
