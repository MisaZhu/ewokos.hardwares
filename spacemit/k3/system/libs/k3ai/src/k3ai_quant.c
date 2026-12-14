/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 X100 RVV 1.0 Quantized K-Quant Operators (Q4_K, Q5_K, Q6_K, Q8_K)
 *
 * Implements the primary LLM decode hot path (~85-90% of decode latency):
 *   - 4-row register-blocked Q4_K x FP32 GEMV (reuses x[] loads & sub-block sums)
 *   - Fused dual Q4_K GEMV (Gate + Up sharing x[])
 *   - 4-row register-blocked Q6_K x FP32 GEMV
 *   - Q8_K activation quantization + integer widening dot (Q4_K x Q8_K, Q6_K x Q8_K)
 *   - Vectorized row dequantization (Q4_K, Q5_K, Q6_K)
 */

#include "k3ai_internal.h"

/*
 * Fast SWAR unpack of 8x 6-bit scales & 8x 6-bit mins from Q4_K / Q5_K header
 * (ported from llama.cpp ggml/src/ggml-cpu/arch/riscv/quants.c).
 */
static inline void qk_unpack_scales_mins(const uint8_t s[12],
					 uint8_t sc[8], uint8_t mn[8])
{
	uint32_t u0 = (uint32_t)s[0] | ((uint32_t)s[1] << 8) | ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24);
	uint32_t u1 = (uint32_t)s[4] | ((uint32_t)s[5] << 8) | ((uint32_t)s[6] << 16) | ((uint32_t)s[7] << 24);
	uint32_t u2 = (uint32_t)s[8] | ((uint32_t)s[9] << 8) | ((uint32_t)s[10] << 16) | ((uint32_t)s[11] << 24);

	uint32_t sc_lo = u0 & 0x3f3f3f3fu;
	uint32_t mn_lo = u1 & 0x3f3f3f3fu;
	uint32_t sc_hi = (u2 & 0x0f0f0f0fu) | (((u0 >> 6) & 0x03030303u) << 4);
	uint32_t mn_hi = ((u2 >> 4) & 0x0f0f0f0fu) | (((u1 >> 6) & 0x03030303u) << 4);

	sc[0] = (uint8_t)(sc_lo);       sc[1] = (uint8_t)(sc_lo >> 8);
	sc[2] = (uint8_t)(sc_lo >> 16); sc[3] = (uint8_t)(sc_lo >> 24);
	sc[4] = (uint8_t)(sc_hi);       sc[5] = (uint8_t)(sc_hi >> 8);
	sc[6] = (uint8_t)(sc_hi >> 16); sc[7] = (uint8_t)(sc_hi >> 24);

	mn[0] = (uint8_t)(mn_lo);       mn[1] = (uint8_t)(mn_lo >> 8);
	mn[2] = (uint8_t)(mn_lo >> 16); mn[3] = (uint8_t)(mn_lo >> 24);
	mn[4] = (uint8_t)(mn_hi);       mn[5] = (uint8_t)(mn_hi >> 8);
	mn[6] = (uint8_t)(mn_hi >> 16); mn[7] = (uint8_t)(mn_hi >> 24);
}

/* ==================== Q4_K x FP32 GEMV ==================== */

typedef struct {
	const k3ai_block_q4_k_t *w;
	const float             *x;
	float                   *y;
	int                      nb;
} q4k_gemv_ctx_t;

#ifdef __riscv_vector
/*
 * X100 VLEN=256 specialized 4-row Q4_K x FP32 kernel:
 *   - vl=32 fits one entire 32-element sub-block in e8m1 (qs) and e32m4 (fp32)!
 *   - x_lo, x_hi and their sums sx_lo, sx_hi are computed ONCE and reused across
 *     all 4 output rows (4x reduction in x bandwidth and reduction ops).
 *   - Zero horizontal reductions for the FMA accumulators inside the K loop!
 */
static void q4k_gemv_4rows_vlen256(const k3ai_block_q4_k_t *r0,
				   const k3ai_block_q4_k_t *r1,
				   const k3ai_block_q4_k_t *r2,
				   const k3ai_block_q4_k_t *r3,
				   const float *x, int nb,
				   float out[4])
{
	const size_t vl = 32;
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m4_t acc0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
	vfloat32m4_t acc1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
	vfloat32m4_t acc2 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
	vfloat32m4_t acc3 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
	float min0 = 0.0f, min1 = 0.0f, min2 = 0.0f, min3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
			k3ai_prefetch_r(r2 + b + 2);
			k3ai_prefetch_r(r3 + b + 2);
		}

		const k3ai_block_q4_k_t *b0 = r0 + b;
		const k3ai_block_q4_k_t *b1 = r1 + b;
		const k3ai_block_q4_k_t *b2 = r2 + b;
		const k3ai_block_q4_k_t *b3 = r3 + b;

		float d0 = k3ai_fp16_to_fp32(b0->d), dm0 = k3ai_fp16_to_fp32(b0->dmin);
		float d1 = k3ai_fp16_to_fp32(b1->d), dm1 = k3ai_fp16_to_fp32(b1->dmin);
		float d2 = k3ai_fp16_to_fp32(b2->d), dm2 = k3ai_fp16_to_fp32(b2->dmin);
		float d3 = k3ai_fp16_to_fp32(b3->d), dm3 = k3ai_fp16_to_fp32(b3->dmin);

		uint8_t s0[8], m0[8], s1[8], m1[8], s2[8], m2[8], s3[8], m3[8];
		qk_unpack_scales_mins(b0->scales, s0, m0);
		qk_unpack_scales_mins(b1->scales, s1, m1);
		qk_unpack_scales_mins(b2->scales, s2, m2);
		qk_unpack_scales_mins(b3->scales, s3, m3);

		const float *xb = x + (size_t)b * 256u;

		for (int g = 0; g < 4; g++) {
			const int j0 = g * 2;
			const int j1 = j0 + 1;
			const int qoff = g * 32;

			vfloat32m4_t xlo = __riscv_vle32_v_f32m4(xb + g * 64, vl);
			vfloat32m4_t xhi = __riscv_vle32_v_f32m4(xb + g * 64 + 32, vl);

			float sxlo = __riscv_vfmv_f_s_f32m1_f32(
				__riscv_vfredusum_vs_f32m4_f32m1(xlo, vzero, vl));
			float sxhi = __riscv_vfmv_f_s_f32m1_f32(
				__riscv_vfredusum_vs_f32m4_f32m1(xhi, vzero, vl));

			/* Row 0 */
			{
				vuint8m1_t q = __riscv_vle8_v_u8m1(b0->qs + qoff, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				acc0 = __riscv_vfmacc_vf_f32m4(acc0, d0 * (float)s0[j0],
					__riscv_vfmul_vv_f32m4(fl, xlo, vl), vl);
				acc0 = __riscv_vfmacc_vf_f32m4(acc0, d0 * (float)s0[j1],
					__riscv_vfmul_vv_f32m4(fh, xhi, vl), vl);
				min0 += dm0 * ((float)m0[j0] * sxlo + (float)m0[j1] * sxhi);
			}
			/* Row 1 */
			{
				vuint8m1_t q = __riscv_vle8_v_u8m1(b1->qs + qoff, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				acc1 = __riscv_vfmacc_vf_f32m4(acc1, d1 * (float)s1[j0],
					__riscv_vfmul_vv_f32m4(fl, xlo, vl), vl);
				acc1 = __riscv_vfmacc_vf_f32m4(acc1, d1 * (float)s1[j1],
					__riscv_vfmul_vv_f32m4(fh, xhi, vl), vl);
				min1 += dm1 * ((float)m1[j0] * sxlo + (float)m1[j1] * sxhi);
			}
			/* Row 2 */
			{
				vuint8m1_t q = __riscv_vle8_v_u8m1(b2->qs + qoff, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				acc2 = __riscv_vfmacc_vf_f32m4(acc2, d2 * (float)s2[j0],
					__riscv_vfmul_vv_f32m4(fl, xlo, vl), vl);
				acc2 = __riscv_vfmacc_vf_f32m4(acc2, d2 * (float)s2[j1],
					__riscv_vfmul_vv_f32m4(fh, xhi, vl), vl);
				min2 += dm2 * ((float)m2[j0] * sxlo + (float)m2[j1] * sxhi);
			}
			/* Row 3 */
			{
				vuint8m1_t q = __riscv_vle8_v_u8m1(b3->qs + qoff, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				acc3 = __riscv_vfmacc_vf_f32m4(acc3, d3 * (float)s3[j0],
					__riscv_vfmul_vv_f32m4(fl, xlo, vl), vl);
				acc3 = __riscv_vfmacc_vf_f32m4(acc3, d3 * (float)s3[j1],
					__riscv_vfmul_vv_f32m4(fh, xhi, vl), vl);
				min3 += dm3 * ((float)m3[j0] * sxlo + (float)m3[j1] * sxhi);
			}
		}
	}

	out[0] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc0, vzero, vl)) - min0;
	out[1] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc1, vzero, vl)) - min1;
	out[2] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc2, vzero, vl)) - min2;
	out[3] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc3, vzero, vl)) - min3;
}
#endif

static float q4k_dot_f32_generic(const k3ai_block_q4_k_t *row, const float *x, int nb)
{
#ifdef __riscv_vector
	size_t vlmax = __riscv_vsetvlmax_e32m4();
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
	float min_acc = 0.0f;

	for (int b = 0; b < nb; b++) {
		const k3ai_block_q4_k_t *blk = row + b;
		float d = k3ai_fp16_to_fp32(blk->d);
		float dm = k3ai_fp16_to_fp32(blk->dmin);
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins(blk->scales, sc, mn);

		const float *xb = x + (size_t)b * 256u;
		for (int g = 0; g < 4; g++) {
			float ds0 = d * (float)sc[g * 2];
			float ds1 = d * (float)sc[g * 2 + 1];
			float dm0 = dm * (float)mn[g * 2];
			float dm1 = dm * (float)mn[g * 2 + 1];
			const uint8_t *qp = blk->qs + g * 32;
			const float *x0 = xb + g * 64;
			const float *x1 = x0 + 32;

			int rem = 32;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vuint8m1_t q = __riscv_vle8_v_u8m1(qp, vl);
				vfloat32m4_t vx0 = __riscv_vle32_v_f32m4(x0, vl);
				vfloat32m4_t vx1 = __riscv_vle32_v_f32m4(x1, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				vacc = __riscv_vfmacc_vf_f32m4_tu(vacc, ds0,
					__riscv_vfmul_vv_f32m4(fl, vx0, vl), vl);
				vacc = __riscv_vfmacc_vf_f32m4_tu(vacc, ds1,
					__riscv_vfmul_vv_f32m4(fh, vx1, vl), vl);
				float s0 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vx0, vzero, vl));
				float s1 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vx1, vzero, vl));
				min_acc += dm0 * s0 + dm1 * s1;
				qp += vl; x0 += vl; x1 += vl; rem -= (int)vl;
			}
		}
	}
	return __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vacc, vzero, vlmax)) - min_acc;
#else
	float acc = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q4_k_t *blk = row + b;
		float d = k3ai_fp16_to_fp32(blk->d);
		float dm = k3ai_fp16_to_fp32(blk->dmin);
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins(blk->scales, sc, mn);
		const float *xb = x + (size_t)b * 256u;
		for (int g = 0; g < 4; g++) {
			float ds0 = d * sc[g * 2], ds1 = d * sc[g * 2 + 1];
			float dm0 = dm * mn[g * 2], dm1 = dm * mn[g * 2 + 1];
			const uint8_t *qp = blk->qs + g * 32;
			const float *x0 = xb + g * 64;
			const float *x1 = x0 + 32;
			float t0 = 0.0f, t1 = 0.0f, s0 = 0.0f, s1 = 0.0f;
			for (int i = 0; i < 32; i++) {
				t0 += (float)(qp[i] & 0x0fu) * x0[i];
				s0 += x0[i];
				t1 += (float)(qp[i] >> 4) * x1[i];
				s1 += x1[i];
			}
			acc += ds0 * t0 - dm0 * s0 + ds1 * t1 - dm1 * s1;
		}
	}
	return acc;
#endif
}

static void q4k_gemv_worker(void *arg, int r0, int r1)
{
	const q4k_gemv_ctx_t *c = (const q4k_gemv_ctx_t *)arg;
	const int nb = c->nb;
	const float *x = c->x;
	float *y = c->y;
	int r = r0;

#ifdef __riscv_vector
	if (__riscv_vlenb() >= 32) {
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q4_k_t *base = c->w + (size_t)r * (size_t)nb;
			q4k_gemv_4rows_vlen256(
				base, base + nb, base + 2 * nb, base + 3 * nb,
				x, nb, y + r);
		}
	}
#endif
	for (; r < r1; r++) {
		y[r] = q4k_dot_f32_generic(c->w + (size_t)r * (size_t)nb, x, nb);
	}
}

void k3ai_q4k_gemv_f32(const void *w_q4k, const float *x, float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q4k_gemv_ctx_t ctx = { (const k3ai_block_q4_k_t *)w_q4k, x, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q4k_gemv_worker, &ctx);
}

/* Fused dual Q4_K GEMV (Gate + Up): shares x[] across 2 rows of W0 + 2 rows of W1 */
typedef struct {
	const k3ai_block_q4_k_t *w0;
	const k3ai_block_q4_k_t *w1;
	const float             *x;
	float                   *y0;
	float                   *y1;
	int                      nb;
} q4k_dual_ctx_t;

static void q4k_dual_worker(void *arg, int r0, int r1)
{
	const q4k_dual_ctx_t *c = (const q4k_dual_ctx_t *)arg;
	const int nb = c->nb;
	int r = r0;
#ifdef __riscv_vector
	if (__riscv_vlenb() >= 32) {
		for (; r + 2 <= r1; r += 2) {
			float tmp[4];
			const k3ai_block_q4_k_t *a0 = c->w0 + (size_t)r * (size_t)nb;
			const k3ai_block_q4_k_t *b0 = c->w1 + (size_t)r * (size_t)nb;
			q4k_gemv_4rows_vlen256(a0, a0 + nb, b0, b0 + nb, c->x, nb, tmp);
			c->y0[r]     = tmp[0];
			c->y0[r + 1] = tmp[1];
			c->y1[r]     = tmp[2];
			c->y1[r + 1] = tmp[3];
		}
	}
#endif
	for (; r < r1; r++) {
		c->y0[r] = q4k_dot_f32_generic(c->w0 + (size_t)r * (size_t)nb, c->x, nb);
		c->y1[r] = q4k_dot_f32_generic(c->w1 + (size_t)r * (size_t)nb, c->x, nb);
	}
}

void k3ai_q4k_gemv_dual_f32(const void *w0_q4k, const void *w1_q4k,
			    const float *x, float *y0, float *y1, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q4k_dual_ctx_t ctx = {
		(const k3ai_block_q4_k_t *)w0_q4k,
		(const k3ai_block_q4_k_t *)w1_q4k,
		x, y0, y1, k / K3AI_QK_K
	};
	k3ai_parallel_for(m, 32, q4k_dual_worker, &ctx);
}

/* ==================== Q6_K x FP32 GEMV ==================== */

typedef struct {
	const k3ai_block_q6_k_t *w;
	const float             *x;
	float                   *y;
	int                      nb;
} q6k_gemv_ctx_t;

#ifdef __riscv_vector
/*
 * X100 VLEN=256 specialized 4-row Q6_K x FP32 kernel:
 * Each 16-element sub-block matches e8mf2 (16 bytes) -> vsext.vf4 -> e32m2 (16 floats).
 * Sharing x0..x3 (4 x 16 floats) across 4 output rows keeps all 4 accumulators
 * in just 8 vector registers (4 x e32m2) with zero spills!
 */
static void q6k_gemv_4rows_vlen256(const k3ai_block_q6_k_t *r0,
				   const k3ai_block_q6_k_t *r1,
				   const k3ai_block_q6_k_t *r2,
				   const k3ai_block_q6_k_t *r3,
				   const float *x, int nb,
				   float out[4])
{
	const size_t vl16 = 16;
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m2_t acc0 = __riscv_vfmv_v_f_f32m2(0.0f, vl16);
	vfloat32m2_t acc1 = __riscv_vfmv_v_f_f32m2(0.0f, vl16);
	vfloat32m2_t acc2 = __riscv_vfmv_v_f_f32m2(0.0f, vl16);
	vfloat32m2_t acc3 = __riscv_vfmv_v_f_f32m2(0.0f, vl16);

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
			k3ai_prefetch_r(r2 + b + 2);
			k3ai_prefetch_r(r3 + b + 2);
		}

		const k3ai_block_q6_k_t *blks[4] = { r0 + b, r1 + b, r2 + b, r3 + b };
		float ds[4] = {
			k3ai_fp16_to_fp32(blks[0]->d),
			k3ai_fp16_to_fp32(blks[1]->d),
			k3ai_fp16_to_fp32(blks[2]->d),
			k3ai_fp16_to_fp32(blks[3]->d),
		};

		const float *xb = x + (size_t)b * 256u;

		for (int hf = 0; hf < 2; hf++) {
			const float *xh = xb + hf * 128;
			const int qlo = hf * 64;
			const int qho = hf * 32;
			const int sco = hf * 8;

			for (int is = 0; is < 2; is++) {
				const int loff = is * 16;
				vfloat32m2_t vx0 = __riscv_vle32_v_f32m2(xh + loff +  0, vl16);
				vfloat32m2_t vx1 = __riscv_vle32_v_f32m2(xh + loff + 32, vl16);
				vfloat32m2_t vx2 = __riscv_vle32_v_f32m2(xh + loff + 64, vl16);
				vfloat32m2_t vx3 = __riscv_vle32_v_f32m2(xh + loff + 96, vl16);

				#define Q6K_ROW_STEP(IDX, ACC) do { \
					const k3ai_block_q6_k_t *bk = blks[IDX]; \
					float d = ds[IDX]; \
					const int8_t *sc = bk->scales + sco + is; \
					vuint8mf2_t qa = __riscv_vle8_v_u8mf2(bk->ql + qlo + loff, vl16); \
					vuint8mf2_t qb = __riscv_vle8_v_u8mf2(bk->ql + qlo + 32 + loff, vl16); \
					vuint8mf2_t qh = __riscv_vle8_v_u8mf2(bk->qh + qho + loff, vl16); \
					vint8mf2_t q0 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qa, 0x0fu, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(qh, 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q1 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qb, 0x0fu, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 2, vl16), 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q2 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qa, 4, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 4, vl16), 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q3 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qb, 4, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 6, vl16), 4, vl16), vl16)), 32, vl16); \
					ACC = __riscv_vfmacc_vf_f32m2(ACC, d * (float)sc[0], \
						__riscv_vfmul_vv_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q0, vl16), vl16), vx0, vl16), vl16); \
					ACC = __riscv_vfmacc_vf_f32m2(ACC, d * (float)sc[2], \
						__riscv_vfmul_vv_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q1, vl16), vl16), vx1, vl16), vl16); \
					ACC = __riscv_vfmacc_vf_f32m2(ACC, d * (float)sc[4], \
						__riscv_vfmul_vv_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q2, vl16), vl16), vx2, vl16), vl16); \
					ACC = __riscv_vfmacc_vf_f32m2(ACC, d * (float)sc[6], \
						__riscv_vfmul_vv_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q3, vl16), vl16), vx3, vl16), vl16); \
				} while (0)

				Q6K_ROW_STEP(0, acc0);
				Q6K_ROW_STEP(1, acc1);
				Q6K_ROW_STEP(2, acc2);
				Q6K_ROW_STEP(3, acc3);

				#undef Q6K_ROW_STEP
			}
		}
	}

	out[0] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc0, vzero, vl16));
	out[1] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc1, vzero, vl16));
	out[2] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc2, vzero, vl16));
	out[3] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc3, vzero, vl16));
}
#endif

static float q6k_dot_f32_generic(const k3ai_block_q6_k_t *row, const float *x, int nb)
{
	float acc = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q6_k_t *blk = row + b;
		float d = k3ai_fp16_to_fp32(blk->d);
		const float *xb = x + (size_t)b * 256u;
		for (int hf = 0; hf < 2; hf++) {
			const uint8_t *ql = blk->ql + hf * 64;
			const uint8_t *qh = blk->qh + hf * 32;
			const int8_t  *sc = blk->scales + hf * 8;
			const float   *xh = xb + hf * 128;
			for (int l = 0; l < 32; l++) {
				int is = l / 16;
				int q1 = (int)((ql[l]      & 0x0fu) | (((qh[l] >> 0) & 3u) << 4)) - 32;
				int q2 = (int)((ql[l + 32] & 0x0fu) | (((qh[l] >> 2) & 3u) << 4)) - 32;
				int q3 = (int)((ql[l]      >> 4)    | (((qh[l] >> 4) & 3u) << 4)) - 32;
				int q4 = (int)((ql[l + 32] >> 4)    | (((qh[l] >> 6) & 3u) << 4)) - 32;
				acc += d * (float)sc[is + 0] * (float)q1 * xh[l +  0];
				acc += d * (float)sc[is + 2] * (float)q2 * xh[l + 32];
				acc += d * (float)sc[is + 4] * (float)q3 * xh[l + 64];
				acc += d * (float)sc[is + 6] * (float)q4 * xh[l + 96];
			}
		}
	}
	return acc;
}

static void q6k_gemv_worker(void *arg, int r0, int r1)
{
	const q6k_gemv_ctx_t *c = (const q6k_gemv_ctx_t *)arg;
	const int nb = c->nb;
	int r = r0;
#ifdef __riscv_vector
	if (__riscv_vlenb() >= 32) {
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q6_k_t *base = c->w + (size_t)r * (size_t)nb;
			q6k_gemv_4rows_vlen256(
				base, base + nb, base + 2 * nb, base + 3 * nb,
				c->x, nb, c->y + r);
		}
	}
#endif
	for (; r < r1; r++) {
		c->y[r] = q6k_dot_f32_generic(c->w + (size_t)r * (size_t)nb, c->x, nb);
	}
}

void k3ai_q6k_gemv_f32(const void *w_q6k, const float *x, float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q6k_gemv_ctx_t ctx = { (const k3ai_block_q6_k_t *)w_q6k, x, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q6k_gemv_worker, &ctx);
}

/* ==================== Q8_K Quantize + Integer Widening GEMV ==================== */

void k3ai_quantize_q8k_f32(const float *x, k3ai_block_q8_k_t *out, int k)
{
	const int nb = k / K3AI_QK_K;
	for (int b = 0; b < nb; b++) {
		const float *xb = x + (size_t)b * 256u;
		k3ai_block_q8_k_t *dst = out + b;
#ifdef __riscv_vector
		if (__riscv_vlenb() == 128) {
			/* A100 VLEN=1024 fast path: load all 256 floats ONCE in e32m8, quantize in 3 insns! */
			const size_t vl256 = 256;
			vfloat32m8_t vx = __riscv_vle32_v_f32m8(xb, vl256);
			vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
			float amax = __riscv_vfmv_f_s_f32m1_f32(
				__riscv_vfredmax_vs_f32m8_f32m1(__riscv_vfabs_v_f32m8(vx, vl256), vzero, vl256));
			if (amax == 0.0f) {
				dst->d = 0.0f;
				__riscv_vse8_v_i8m2(dst->qs, __riscv_vmv_v_x_i8m2(0, vl256), vl256);
				__riscv_vse16_v_i16mf4(dst->bsums, __riscv_vmv_v_x_i16mf4(0, 16), 16);
				continue;
			}
			float iscale = 127.0f / amax;
			dst->d = amax / 127.0f;
			vint16m4_t vi16 = __riscv_vfncvt_x_f_w_i16m4(__riscv_vfmul_vf_f32m8(vx, iscale, vl256), vl256);
			vint8m2_t vi8 = __riscv_vncvt_x_x_w_i8m2(vi16, vl256);
			__riscv_vse8_v_i8m2(dst->qs, vi8, vl256);

			vint16m1_t vizero = __riscv_vmv_v_x_i16m1(0, 1);
			const size_t vl16 = 16;
			for (int s = 0; s < 16; s += 4) {
				vint8mf8_t q0 = __riscv_vle8_v_i8mf8(dst->qs + (s + 0) * 16, vl16);
				vint8mf8_t q1 = __riscv_vle8_v_i8mf8(dst->qs + (s + 1) * 16, vl16);
				vint8mf8_t q2 = __riscv_vle8_v_i8mf8(dst->qs + (s + 2) * 16, vl16);
				vint8mf8_t q3 = __riscv_vle8_v_i8mf8(dst->qs + (s + 3) * 16, vl16);
				vint16m1_t r0 = __riscv_vwredsum_vs_i8mf8_i16m1(q0, vizero, vl16);
				vint16m1_t r1 = __riscv_vwredsum_vs_i8mf8_i16m1(q1, vizero, vl16);
				vint16m1_t r2 = __riscv_vwredsum_vs_i8mf8_i16m1(q2, vizero, vl16);
				vint16m1_t r3 = __riscv_vwredsum_vs_i8mf8_i16m1(q3, vizero, vl16);
				dst->bsums[s + 0] = __riscv_vmv_x_s_i16m1_i16(r0);
				dst->bsums[s + 1] = __riscv_vmv_x_s_i16m1_i16(r1);
				dst->bsums[s + 2] = __riscv_vmv_x_s_i16m1_i16(r2);
				dst->bsums[s + 3] = __riscv_vmv_x_s_i16m1_i16(r3);
			}
			continue;
		}
		/* Find absmax (preserving sign of extreme element like llama.cpp quantize_row_q8_K) */
		size_t vlmax = __riscv_vsetvlmax_e32m8();
		vfloat32m8_t vmax = __riscv_vfmv_v_f_f32m8(0.0f, vlmax);
		int rem = 256;
		const float *p = xb;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m8((size_t)rem);
			vfloat32m8_t vx = __riscv_vfabs_v_f32m8(__riscv_vle32_v_f32m8(p, vl), vl);
			vmax = __riscv_vfmax_vv_f32m8_tu(vmax, vmax, vx, vl);
			p += vl; rem -= (int)vl;
		}
		vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
		float amax = __riscv_vfmv_f_s_f32m1_f32(
			__riscv_vfredmax_vs_f32m8_f32m1(vmax, vzero, vlmax));
		if (amax == 0.0f) {
			dst->d = 0.0f;
			for (int i = 0; i < 256; i++) dst->qs[i] = 0;
			for (int i = 0; i < 16; i++) dst->bsums[i] = 0;
			continue;
		}
		float iscale = 127.0f / amax;
		dst->d = amax / 127.0f;

		vint16m1_t vizero = __riscv_vmv_v_x_i16m1(0, 1);
		if (__riscv_vlenb() >= 32) {
			/* Ported from llama.cpp spacemit/rvv_kernels.cpp::quantize_a_row_i8k (vlenb>=32) */
			const size_t vl16 = 16;
			for (int s = 0; s < 16; s++) {
				vfloat32m2_t vx = __riscv_vfmul_vf_f32m2(__riscv_vle32_v_f32m2(xb + s * 16, vl16), iscale, vl16);
				vint16m1_t vi16 = __riscv_vfncvt_x_f_w_i16m1(vx, vl16);
				vint8mf2_t vi8  = __riscv_vncvt_x_x_w_i8mf2(vi16, vl16);
				__riscv_vse8_v_i8mf2(dst->qs + s * 16, vi8, vl16);
				dst->bsums[s] = __riscv_vmv_x_s_i16m1_i16(
					__riscv_vwredsum_vs_i8mf2_i16m1(vi8, vizero, vl16));
			}
		} else {
			for (int s = 0; s < 16; s++) {
				int n = 16;
				const float *sp = xb + s * 16;
				int8_t *qp = dst->qs + s * 16;
				int16_t bsum = 0;
				while (n > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)n);
					vfloat32m4_t vx = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(sp, vl), iscale, vl);
					vint16m2_t vi16 = __riscv_vfncvt_x_f_w_i16m2(vx, vl);
					vint8m1_t vi8 = __riscv_vncvt_x_x_w_i8m1(vi16, vl);
					__riscv_vse8_v_i8m1(qp, vi8, vl);
					bsum += __riscv_vmv_x_s_i16m1_i16(__riscv_vwredsum_vs_i8m1_i16m1(vi8, vizero, vl));
					sp += vl; qp += vl; n -= (int)vl;
				}
				dst->bsums[s] = bsum;
			}
		}
#else
		float amax = 0.0f;
		for (int i = 0; i < 256; i++) {
			float a = xb[i] < 0.0f ? -xb[i] : xb[i];
			if (a > amax) amax = a;
		}
		if (amax == 0.0f) {
			dst->d = 0.0f;
			for (int i = 0; i < 256; i++) dst->qs[i] = 0;
			for (int i = 0; i < 16; i++) dst->bsums[i] = 0;
			continue;
		}
		float iscale = 127.0f / amax;
		dst->d = amax / 127.0f;
		for (int s = 0; s < 16; s++) {
			int bsum = 0;
			for (int i = 0; i < 16; i++) {
				float vf = xb[s * 16 + i] * iscale;
				int v = (int)(vf + (vf >= 0.0f ? 0.5f : -0.5f));
				if (v > 127) v = 127;
				if (v < -127) v = -127;
				dst->qs[s * 16 + i] = (int8_t)v;
				bsum += v;
			}
			dst->bsums[s] = (int16_t)bsum;
		}
#endif
	}
}

typedef struct {
	const float       *x;
	k3ai_block_q8_k_t *out;
	int                k;
	int                nb;
} quant_q8k_batch_ctx_t;

static void quant_q8k_batch_worker(void *arg, int t0, int t1)
{
	const quant_q8k_batch_ctx_t *c = (const quant_q8k_batch_ctx_t *)arg;
	for (int t = t0; t < t1; t++)
		k3ai_quantize_q8k_f32(c->x + (size_t)t * (size_t)c->k,
				      c->out + (size_t)t * (size_t)c->nb, c->k);
}

void k3ai_quantize_q8k_batch_f32(const float *x, k3ai_block_q8_k_t *out, int batch, int k)
{
	if (batch <= 0 || k <= 0)
		return;
	quant_q8k_batch_ctx_t ctx = { x, out, k, k / K3AI_QK_K };
	k3ai_parallel_for(batch, 1, quant_q8k_batch_worker, &ctx);
}

typedef struct {
	const k3ai_block_q4_k_t *w;
	const k3ai_block_q8_k_t *x;
	float                   *y;
	int                      nb;
} q4k_q8k_ctx_t;

#ifdef __riscv_vector
/*
 * X100 VLEN=256 zero-spill SEW-batched inline RVV 1.0 Q4_K x Q8_K kernel (4 rows):
 *   - acc0..acc3 live permanently in v0..v15 (e32m4)
 *   - p0..p3 (e16m2) live in v16..v23
 *   - q0..q3 (e8m1) live in v24..v27, tmp0..tmp1 in v28..v29, x in v30
 *   - Batches all 4 rows' e8m1 unpack + vwmulsu before switching SEW once to
 *     e16m2 for all 4 vwmacc.vx -> ZERO vector register spills and minimal vsetivli!
 */
static void q4k_q8k_4rows_vlen256(const k3ai_block_q4_k_t *r0,
				  const k3ai_block_q4_k_t *r1,
				  const k3ai_block_q4_k_t *r2,
				  const k3ai_block_q4_k_t *r3,
				  const k3ai_block_q8_k_t *x, int nb,
				  float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
			k3ai_prefetch_r(r2 + b + 2);
			k3ai_prefetch_r(r3 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const float dx = xb->d;

		int32_t bs[8];
		for (int j = 0; j < 8; j++)
			bs[j] = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];

		const k3ai_block_q4_k_t *b0 = r0 + b;
		const k3ai_block_q4_k_t *b1 = r1 + b;
		const k3ai_block_q4_k_t *b2 = r2 + b;
		const k3ai_block_q4_k_t *b3 = r3 + b;

		uint8_t s0[8], m0[8], s1[8], m1[8], s2[8], m2[8], s3[8], m3[8];
		qk_unpack_scales_mins(b0->scales, s0, m0);
		qk_unpack_scales_mins(b1->scales, s1, m1);
		qk_unpack_scales_mins(b2->scales, s2, m2);
		qk_unpack_scales_mins(b3->scales, s3, m3);

		int32_t msum0 = 0, msum1 = 0, msum2 = 0, msum3 = 0;
		for (int j = 0; j < 8; j++) {
			msum0 += (int32_t)m0[j] * bs[j];
			msum1 += (int32_t)m1[j] * bs[j];
			msum2 += (int32_t)m2[j] * bs[j];
			msum3 += (int32_t)m3[j] * bs[j];
		}

		int32_t res0, res1, res2, res3;
		const uint8_t *q0p = b0->qs;
		const uint8_t *q1p = b1->qs;
		const uint8_t *q2p = b2->qs;
		const uint8_t *q3p = b3->qs;
		const int8_t  *xp  = xb->qs;
		const uint8_t *sc0p = s0, *sc1p = s1, *sc2p = s2, *sc3p = s3;
		int gcnt = 4;

		__asm__ volatile(
			"li         t4, 32                         \n\t"
			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v0, 0                          \n\t"
			"vmv.v.i    v4, 0                          \n\t"
			"vmv.v.i    v8, 0                          \n\t"
			"vmv.v.i    v12, 0                         \n\t"

			"1:                                        \n\t"
			/* SEW = e8, m1: load 4 rows qs + x_lo, unpack low nibbles & vwmulsu */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v30, (%[xp])                   \n\t"
			"vle8.v     v24, (%[q0])                   \n\t"
			"vle8.v     v25, (%[q1])                   \n\t"
			"vle8.v     v26, (%[q2])                   \n\t"
			"vle8.v     v27, (%[q3])                   \n\t"
			"vand.vi    v28, v24, 15                   \n\t"
			"vand.vi    v29, v25, 15                   \n\t"
			"vwmulsu.vv v16, v30, v28                  \n\t"
			"vwmulsu.vv v18, v30, v29                  \n\t"
			"vand.vi    v28, v26, 15                   \n\t"
			"vand.vi    v29, v27, 15                   \n\t"
			"vwmulsu.vv v20, v30, v28                  \n\t"
			"vwmulsu.vv v22, v30, v29                  \n\t"

			/* SEW = e16, m2: accumulate all 4 rows' low sub-blocks */
			"lbu        t0, 0(%[sc0])                  \n\t"
			"lbu        t1, 0(%[sc1])                  \n\t"
			"lbu        t2, 0(%[sc2])                  \n\t"
			"lbu        t3, 0(%[sc3])                  \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vx  v0, t0, v16                    \n\t"
			"vwmacc.vx  v4, t1, v18                    \n\t"
			"vwmacc.vx  v8, t2, v20                    \n\t"
			"vwmacc.vx  v12, t3, v22                   \n\t"

			/* SEW = e8, m1: load x_hi, unpack high nibbles from v24..v27 & vwmulsu */
			"addi       %[xp], %[xp], 32               \n\t"
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v30, (%[xp])                   \n\t"
			"vsrl.vi    v28, v24, 4                    \n\t"
			"vsrl.vi    v29, v25, 4                    \n\t"
			"vwmulsu.vv v16, v30, v28                  \n\t"
			"vwmulsu.vv v18, v30, v29                  \n\t"
			"vsrl.vi    v28, v26, 4                    \n\t"
			"vsrl.vi    v29, v27, 4                    \n\t"
			"vwmulsu.vv v20, v30, v28                  \n\t"
			"vwmulsu.vv v22, v30, v29                  \n\t"

			/* SEW = e16, m2: accumulate all 4 rows' high sub-blocks */
			"lbu        t0, 1(%[sc0])                  \n\t"
			"lbu        t1, 1(%[sc1])                  \n\t"
			"lbu        t2, 1(%[sc2])                  \n\t"
			"lbu        t3, 1(%[sc3])                  \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vx  v0, t0, v16                    \n\t"
			"vwmacc.vx  v4, t1, v18                    \n\t"
			"vwmacc.vx  v8, t2, v20                    \n\t"
			"vwmacc.vx  v12, t3, v22                   \n\t"

			"addi       %[xp], %[xp], 32               \n\t"
			"addi       %[q0], %[q0], 32               \n\t"
			"addi       %[q1], %[q1], 32               \n\t"
			"addi       %[q2], %[q2], 32               \n\t"
			"addi       %[q3], %[q3], 32               \n\t"
			"addi       %[sc0], %[sc0], 2              \n\t"
			"addi       %[sc1], %[sc1], 2              \n\t"
			"addi       %[sc2], %[sc2], 2              \n\t"
			"addi       %[sc3], %[sc3], 2              \n\t"
			"addi       %[gcnt], %[gcnt], -1           \n\t"
			"bnez       %[gcnt], 1b                    \n\t"

			/* Final horizontal reductions (1 per row per 256-weight block) */
			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v16, 0                         \n\t"
			"vredsum.vs v20, v0, v16                   \n\t"
			"vredsum.vs v21, v4, v16                   \n\t"
			"vredsum.vs v22, v8, v16                   \n\t"
			"vredsum.vs v23, v12, v16                  \n\t"
			"vmv.x.s    %[r0], v20                     \n\t"
			"vmv.x.s    %[r1], v21                     \n\t"
			"vmv.x.s    %[r2], v22                     \n\t"
			"vmv.x.s    %[r3], v23                     \n\t"
			: [q0] "+r"(q0p), [q1] "+r"(q1p), [q2] "+r"(q2p), [q3] "+r"(q3p),
			  [xp] "+r"(xp),
			  [sc0] "+r"(sc0p), [sc1] "+r"(sc1p), [sc2] "+r"(sc2p), [sc3] "+r"(sc3p),
			  [gcnt] "+r"(gcnt),
			  [r0] "=r"(res0), [r1] "=r"(res1), [r2] "=r"(res2), [r3] "=r"(res3)
			:
			: "t0", "t1", "t2", "t3", "t4", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
			  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
			  "v24", "v25", "v26", "v27", "v28", "v29", "v30"
		);

		sum0 += dx * (k3ai_fp16_to_fp32(b0->d) * (float)res0 - k3ai_fp16_to_fp32(b0->dmin) * (float)msum0);
		sum1 += dx * (k3ai_fp16_to_fp32(b1->d) * (float)res1 - k3ai_fp16_to_fp32(b1->dmin) * (float)msum1);
		sum2 += dx * (k3ai_fp16_to_fp32(b2->d) * (float)res2 - k3ai_fp16_to_fp32(b2->dmin) * (float)msum2);
		sum3 += dx * (k3ai_fp16_to_fp32(b3->d) * (float)res3 - k3ai_fp16_to_fp32(b3->dmin) * (float)msum3);
	}

	out[0] = sum0;
	out[1] = sum1;
	out[2] = sum2;
	out[3] = sum3;
}

/*
 * SpacemiT A100 VLEN=1024 (vlenb==128) full-width 4-row Q4_K x Q8_K kernel:
 *   - Loads all 128 bytes of each block's qs[] in ONE e8m1 vle8.v (vl=128).
 *   - Packs x_lo[128] / x_hi[128] ONCE per superblock and shares across 4 rows.
 *   - Builds 128-lane e16m2 scale vectors in 4 instructions via tail-undisturbed
 *     (tu) vmv.v.x (vl=64 ta -> vl=32 tu) — zero inner g=0..3 loop!
 *   - Tree-folds e32m4 -> e32m1 (32 lanes) before vredsum.vs.
 */
static void q4k_q8k_4rows_vlen1024(const k3ai_block_q4_k_t *r0,
				   const k3ai_block_q4_k_t *r1,
				   const k3ai_block_q4_k_t *r2,
				   const k3ai_block_q4_k_t *r3,
				   const k3ai_block_q8_k_t *x, int nb,
				   float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
			k3ai_prefetch_r(r2 + b + 2);
			k3ai_prefetch_r(r3 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const float dx = xb->d;

		int32_t bs[8];
		for (int j = 0; j < 8; j++)
			bs[j] = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];

		/* De-interleave 256-byte x.qs into xlo[128] (even sub-blocks) & xhi[128] (odd) */
		uint64_t xlo_u[16], xhi_u[16];
		const uint64_t *xsrc = (const uint64_t *)xb->qs;
		for (int g = 0; g < 4; g++) {
			xlo_u[g * 4 + 0] = xsrc[g * 8 + 0];
			xlo_u[g * 4 + 1] = xsrc[g * 8 + 1];
			xlo_u[g * 4 + 2] = xsrc[g * 8 + 2];
			xlo_u[g * 4 + 3] = xsrc[g * 8 + 3];
			xhi_u[g * 4 + 0] = xsrc[g * 8 + 4];
			xhi_u[g * 4 + 1] = xsrc[g * 8 + 5];
			xhi_u[g * 4 + 2] = xsrc[g * 8 + 6];
			xhi_u[g * 4 + 3] = xsrc[g * 8 + 7];
		}

		const k3ai_block_q4_k_t *b0 = r0 + b;
		const k3ai_block_q4_k_t *b1 = r1 + b;
		const k3ai_block_q4_k_t *b2 = r2 + b;
		const k3ai_block_q4_k_t *b3 = r3 + b;

		uint8_t s0[8], m0[8], s1[8], m1[8], s2[8], m2[8], s3[8], m3[8];
		qk_unpack_scales_mins(b0->scales, s0, m0);
		qk_unpack_scales_mins(b1->scales, s1, m1);
		qk_unpack_scales_mins(b2->scales, s2, m2);
		qk_unpack_scales_mins(b3->scales, s3, m3);

		int32_t msum0 = 0, msum1 = 0, msum2 = 0, msum3 = 0;
		for (int j = 0; j < 8; j++) {
			msum0 += (int32_t)m0[j] * bs[j];
			msum1 += (int32_t)m1[j] * bs[j];
			msum2 += (int32_t)m2[j] * bs[j];
			msum3 += (int32_t)m3[j] * bs[j];
		}

		int32_t res0, res1, res2, res3;

		#define Q4K_V1024_SCALE_OP(OP, ACC, PROD, SCP, OFF) \
			"lbu        t0, " #OFF "+0(" SCP ")        \n\t" \
			"lbu        t1, " #OFF "+2(" SCP ")        \n\t" \
			"lbu        t2, " #OFF "+4(" SCP ")        \n\t" \
			"lbu        t3, " #OFF "+6(" SCP ")        \n\t" \
			"vsetvli    zero, t5, e16, m1, ta, ma      \n\t" \
			"vmv.v.x    v28, t1                        \n\t" \
			"vmv.v.x    v29, t3                        \n\t" \
			"vsetvli    zero, t6, e16, m1, tu, ma      \n\t" \
			"vmv.v.x    v28, t0                        \n\t" \
			"vmv.v.x    v29, t2                        \n\t" \
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t" \
			OP "        " ACC ", v28, " PROD "         \n\t"

		__asm__ volatile(
			"li         t4, 128                        \n\t"
			"li         t5, 64                         \n\t"
			"li         t6, 32                         \n\t"

			/* Load all 128B of xlo, xhi, and 4 rows of qs in ONE shot each */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v30, (%[xlo])                  \n\t"
			"vle8.v     v31, (%[xhi])                  \n\t"
			"vle8.v     v24, (%[q0])                   \n\t"
			"vle8.v     v25, (%[q1])                   \n\t"
			"vle8.v     v26, (%[q2])                   \n\t"
			"vle8.v     v27, (%[q3])                   \n\t"

			/* Low nibbles: 4 x 128-wide vwmulsu.vv (512 MACs) */
			"vand.vi    v28, v24, 15                   \n\t"
			"vand.vi    v29, v25, 15                   \n\t"
			"vwmulsu.vv v16, v30, v28                  \n\t"
			"vwmulsu.vv v18, v30, v29                  \n\t"
			"vand.vi    v28, v26, 15                   \n\t"
			"vand.vi    v29, v27, 15                   \n\t"
			"vwmulsu.vv v20, v30, v28                  \n\t"
			"vwmulsu.vv v22, v30, v29                  \n\t"

			/* Scale low nibbles directly into v0, v4, v8, v12 */
			Q4K_V1024_SCALE_OP("vwmul.vv", "v0",  "v16", "%[sc0]", 0)
			Q4K_V1024_SCALE_OP("vwmul.vv", "v4",  "v18", "%[sc1]", 0)
			Q4K_V1024_SCALE_OP("vwmul.vv", "v8",  "v20", "%[sc2]", 0)
			Q4K_V1024_SCALE_OP("vwmul.vv", "v12", "v22", "%[sc3]", 0)

			/* High nibbles: 4 x 128-wide vwmulsu.vv (512 MACs) */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vsrl.vi    v28, v24, 4                    \n\t"
			"vsrl.vi    v29, v25, 4                    \n\t"
			"vwmulsu.vv v16, v31, v28                  \n\t"
			"vwmulsu.vv v18, v31, v29                  \n\t"
			"vsrl.vi    v28, v26, 4                    \n\t"
			"vsrl.vi    v29, v27, 4                    \n\t"
			"vwmulsu.vv v20, v31, v28                  \n\t"
			"vwmulsu.vv v22, v31, v29                  \n\t"

			/* Scale-accumulate high nibbles into v0, v4, v8, v12 */
			Q4K_V1024_SCALE_OP("vwmacc.vv", "v0",  "v16", "%[sc0]", 1)
			Q4K_V1024_SCALE_OP("vwmacc.vv", "v4",  "v18", "%[sc1]", 1)
			Q4K_V1024_SCALE_OP("vwmacc.vv", "v8",  "v20", "%[sc2]", 1)
			Q4K_V1024_SCALE_OP("vwmacc.vv", "v12", "v22", "%[sc3]", 1)

			/* Tree-fold e32m4 -> e32m1 (32 lanes) then vredsum.vs */
			"vsetvli    zero, t6, e32, m1, ta, ma      \n\t"
			"vadd.vv    v0,  v0,  v1                   \n\t"
			"vadd.vv    v2,  v2,  v3                   \n\t"
			"vadd.vv    v0,  v0,  v2                   \n\t"
			"vadd.vv    v4,  v4,  v5                   \n\t"
			"vadd.vv    v6,  v6,  v7                   \n\t"
			"vadd.vv    v4,  v4,  v6                   \n\t"
			"vadd.vv    v8,  v8,  v9                   \n\t"
			"vadd.vv    v10, v10, v11                  \n\t"
			"vadd.vv    v8,  v8,  v10                  \n\t"
			"vadd.vv    v12, v12, v13                  \n\t"
			"vadd.vv    v14, v14, v15                  \n\t"
			"vadd.vv    v12, v12, v14                  \n\t"
			"vmv.v.i    v16, 0                         \n\t"
			"vredsum.vs v20, v0,  v16                  \n\t"
			"vredsum.vs v21, v4,  v16                  \n\t"
			"vredsum.vs v22, v8,  v16                  \n\t"
			"vredsum.vs v23, v12, v16                  \n\t"
			"vmv.x.s    %[r0], v20                     \n\t"
			"vmv.x.s    %[r1], v21                     \n\t"
			"vmv.x.s    %[r2], v22                     \n\t"
			"vmv.x.s    %[r3], v23                     \n\t"
			: [r0] "=r"(res0), [r1] "=r"(res1), [r2] "=r"(res2), [r3] "=r"(res3)
			: [q0] "r"(b0->qs), [q1] "r"(b1->qs), [q2] "r"(b2->qs), [q3] "r"(b3->qs),
			  [xlo] "r"(xlo_u), [xhi] "r"(xhi_u),
			  [sc0] "r"(s0), [sc1] "r"(s1), [sc2] "r"(s2), [sc3] "r"(s3)
			: "t0", "t1", "t2", "t3", "t4", "t5", "t6", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
			  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
			  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
		);

		#undef Q4K_V1024_SCALE_OP

		sum0 += dx * (k3ai_fp16_to_fp32(b0->d) * (float)res0 - k3ai_fp16_to_fp32(b0->dmin) * (float)msum0);
		sum1 += dx * (k3ai_fp16_to_fp32(b1->d) * (float)res1 - k3ai_fp16_to_fp32(b1->dmin) * (float)msum1);
		sum2 += dx * (k3ai_fp16_to_fp32(b2->d) * (float)res2 - k3ai_fp16_to_fp32(b2->dmin) * (float)msum2);
		sum3 += dx * (k3ai_fp16_to_fp32(b3->d) * (float)res3 - k3ai_fp16_to_fp32(b3->dmin) * (float)msum3);
	}

	out[0] = sum0;
	out[1] = sum1;
	out[2] = sum2;
	out[3] = sum3;
}
#endif

static float q4k_q8k_dot_generic(const k3ai_block_q4_k_t *row,
				 const k3ai_block_q8_k_t *x, int nb)
{
	float acc = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q4_k_t *bk = row + b;
		const k3ai_block_q8_k_t *xb = x + b;
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins(bk->scales, sc, mn);
		int32_t sumi = 0, msum = 0;
		for (int j = 0; j < 8; j++)
			msum += (int32_t)mn[j] * ((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
		for (int g = 0; g < 4; g++) {
			const uint8_t *qp = bk->qs + g * 32;
			const int8_t *x0 = xb->qs + g * 64;
			const int8_t *x1 = x0 + 32;
			int32_t t0 = 0, t1 = 0;
			for (int i = 0; i < 32; i++) {
				t0 += (int32_t)(qp[i] & 0x0fu) * (int32_t)x0[i];
				t1 += (int32_t)(qp[i] >> 4)    * (int32_t)x1[i];
			}
			sumi += (int32_t)sc[g * 2] * t0 + (int32_t)sc[g * 2 + 1] * t1;
		}
		acc += xb->d * (k3ai_fp16_to_fp32(bk->d) * (float)sumi -
				k3ai_fp16_to_fp32(bk->dmin) * (float)msum);
	}
	return acc;
}

void k3ai_q4k_gemv_q8k_range(const k3ai_block_q4_k_t *w, const k3ai_block_q8_k_t *x,
			     float *y, int r0, int r1, int nb)
{
	int r = r0;
#ifdef __riscv_vector
	if (__riscv_vlenb() == 128) {
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q4_k_t *base = w + (size_t)r * (size_t)nb;
			q4k_q8k_4rows_vlen1024(
				base, base + nb, base + 2 * nb, base + 3 * nb,
				x, nb, y + r);
		}
	} else if (__riscv_vlenb() >= 32) {
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q4_k_t *base = w + (size_t)r * (size_t)nb;
			q4k_q8k_4rows_vlen256(
				base, base + nb, base + 2 * nb, base + 3 * nb,
				x, nb, y + r);
		}
	}
#endif
	for (; r < r1; r++)
		y[r] = q4k_q8k_dot_generic(w + (size_t)r * (size_t)nb, x, nb);
}

static void q4k_q8k_worker(void *arg, int r0, int r1)
{
	const q4k_q8k_ctx_t *c = (const q4k_q8k_ctx_t *)arg;
	k3ai_q4k_gemv_q8k_range(c->w, c->x, c->y, r0, r1, c->nb);
}

void k3ai_q4k_gemv_q8k(const void *w_q4k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q4k_q8k_ctx_t ctx = { (const k3ai_block_q4_k_t *)w_q4k, x_q8k, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q4k_q8k_worker, &ctx);
}

/* ==================== Q6_K x Q8_K Integer Widening GEMV ==================== */

typedef struct {
	const k3ai_block_q6_k_t *w;
	const k3ai_block_q8_k_t *x;
	float                   *y;
	int                      nb;
} q6k_q8k_ctx_t;

#ifdef __riscv_vector
/*
 * X100 VLEN=256 vl=32 zero-spill Q6_K x Q8_K kernel (2 rows simultaneously):
 *   Exploits VLEN=256 geometry where an e16m2 register pair (v26, v27) holds
 *   exactly 16 int16 lanes in v26 (sc[0]) and 16 int16 lanes in v27 (sc[1])!
 *   Processes all 32 elements of (qa, qb, qh) per half in ONE e8m1 pass
 *   (halving loads, bit-unpacks, vwmul, and vwmacc vs vl=16!) with ZERO spills.
 */
static void q6k_q8k_2rows_vlen256(const k3ai_block_q6_k_t *r0,
				  const k3ai_block_q6_k_t *r1,
				  const k3ai_block_q8_k_t *x, int nb,
				  float out[2])
{
	float sum0 = 0.0f, sum1 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const k3ai_block_q6_k_t *b0 = r0 + b;
		const k3ai_block_q6_k_t *b1 = r1 + b;
		const float dx = xb->d;

		const uint8_t *ql0 = b0->ql, *qh0 = b0->qh;
		const int8_t  *sc0 = b0->scales;
		const uint8_t *ql1 = b1->ql, *qh1 = b1->qh;
		const int8_t  *sc1 = b1->scales;
		const int8_t  *xp  = xb->qs;
		int hfcnt = 2;
		int32_t res0, res1;

		__asm__ volatile(
			"li         t4, 32                         \n\t"
			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v0, 0                          \n\t"
			"vmv.v.i    v4, 0                          \n\t"

			"1:                                        \n\t"
			/* Load 128 bytes of x_q8 (4 x 32 bytes) once for both rows */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v8,  0(%[xp])                  \n\t"
			"addi       t0, %[xp], 32                  \n\t"
			"vle8.v     v9,  0(t0)                     \n\t"
			"addi       t0, %[xp], 64                  \n\t"
			"vle8.v     v10, 0(t0)                     \n\t"
			"addi       t0, %[xp], 96                  \n\t"
			"vle8.v     v11, 0(t0)                     \n\t"

			/* ---- Row 0: unpack 128 weights (4 x 32) & 4x vwmul.vv ---- */
			"vle8.v     v12, 0(%[ql0])                 \n\t"
			"addi       t0, %[ql0], 32                 \n\t"
			"vle8.v     v13, 0(t0)                     \n\t"
			"vle8.v     v14, 0(%[qh0])                 \n\t"

			"vand.vi    v15, v12, 15                   \n\t"
			"vand.vi    v16, v14, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v18, v15, v8                   \n\t"

			"vand.vi    v15, v13, 15                   \n\t"
			"vsrl.vi    v16, v14, 2                    \n\t"
			"vand.vi    v16, v16, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v20, v15, v9                   \n\t"

			"vsrl.vi    v15, v12, 4                    \n\t"
			"vsrl.vi    v16, v14, 4                    \n\t"
			"vand.vi    v16, v16, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v22, v15, v10                  \n\t"

			"vsrl.vi    v15, v13, 4                    \n\t"
			"vsrl.vi    v16, v14, 6                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v24, v15, v11                  \n\t"

			/* Build 4 split-scale e16m2 vectors (v26/27, v28/29) & vwmacc.vv into v0 */
			"lb         t0, 0(%[sc0])                  \n\t"
			"lb         t1, 1(%[sc0])                  \n\t"
			"lb         t2, 2(%[sc0])                  \n\t"
			"lb         t3, 3(%[sc0])                  \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v26, t0                        \n\t"
			"vmv.v.x    v27, t1                        \n\t"
			"vmv.v.x    v28, t2                        \n\t"
			"vmv.v.x    v29, t3                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0, v26, v18                   \n\t"
			"vwmacc.vv  v0, v28, v20                   \n\t"

			"lb         t0, 4(%[sc0])                  \n\t"
			"lb         t1, 5(%[sc0])                  \n\t"
			"lb         t2, 6(%[sc0])                  \n\t"
			"lb         t3, 7(%[sc0])                  \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v26, t0                        \n\t"
			"vmv.v.x    v27, t1                        \n\t"
			"vmv.v.x    v28, t2                        \n\t"
			"vmv.v.x    v29, t3                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0, v26, v22                   \n\t"
			"vwmacc.vv  v0, v28, v24                   \n\t"

			/* ---- Row 1: unpack 128 weights (4 x 32) & 4x vwmul.vv ---- */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v12, 0(%[ql1])                 \n\t"
			"addi       t0, %[ql1], 32                 \n\t"
			"vle8.v     v13, 0(t0)                     \n\t"
			"vle8.v     v14, 0(%[qh1])                 \n\t"

			"vand.vi    v15, v12, 15                   \n\t"
			"vand.vi    v16, v14, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v18, v15, v8                   \n\t"

			"vand.vi    v15, v13, 15                   \n\t"
			"vsrl.vi    v16, v14, 2                    \n\t"
			"vand.vi    v16, v16, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v20, v15, v9                   \n\t"

			"vsrl.vi    v15, v12, 4                    \n\t"
			"vsrl.vi    v16, v14, 4                    \n\t"
			"vand.vi    v16, v16, 3                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v22, v15, v10                  \n\t"

			"vsrl.vi    v15, v13, 4                    \n\t"
			"vsrl.vi    v16, v14, 6                    \n\t"
			"vsll.vi    v16, v16, 4                    \n\t"
			"vor.vv     v15, v15, v16                  \n\t"
			"vsub.vx    v15, v15, t4                   \n\t"
			"vwmul.vv   v24, v15, v11                  \n\t"

			"lb         t0, 0(%[sc1])                  \n\t"
			"lb         t1, 1(%[sc1])                  \n\t"
			"lb         t2, 2(%[sc1])                  \n\t"
			"lb         t3, 3(%[sc1])                  \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v26, t0                        \n\t"
			"vmv.v.x    v27, t1                        \n\t"
			"vmv.v.x    v28, t2                        \n\t"
			"vmv.v.x    v29, t3                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v4, v26, v18                   \n\t"
			"vwmacc.vv  v4, v28, v20                   \n\t"

			"lb         t0, 4(%[sc1])                  \n\t"
			"lb         t1, 5(%[sc1])                  \n\t"
			"lb         t2, 6(%[sc1])                  \n\t"
			"lb         t3, 7(%[sc1])                  \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v26, t0                        \n\t"
			"vmv.v.x    v27, t1                        \n\t"
			"vmv.v.x    v28, t2                        \n\t"
			"vmv.v.x    v29, t3                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v4, v26, v22                   \n\t"
			"vwmacc.vv  v4, v28, v24                   \n\t"

			"addi       %[xp],  %[xp],  128            \n\t"
			"addi       %[ql0], %[ql0], 64             \n\t"
			"addi       %[qh0], %[qh0], 32             \n\t"
			"addi       %[sc0], %[sc0], 8              \n\t"
			"addi       %[ql1], %[ql1], 64             \n\t"
			"addi       %[qh1], %[qh1], 32             \n\t"
			"addi       %[sc1], %[sc1], 8              \n\t"
			"addi       %[hf],  %[hf],  -1             \n\t"
			"bnez       %[hf],  1b                     \n\t"

			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v16, 0                         \n\t"
			"vredsum.vs v20, v0, v16                   \n\t"
			"vredsum.vs v21, v4, v16                   \n\t"
			"vmv.x.s    %[r0], v20                     \n\t"
			"vmv.x.s    %[r1], v21                     \n\t"
			: [xp] "+r"(xp),
			  [ql0] "+r"(ql0), [qh0] "+r"(qh0), [sc0] "+r"(sc0),
			  [ql1] "+r"(ql1), [qh1] "+r"(qh1), [sc1] "+r"(sc1),
			  [hf] "+r"(hfcnt),
			  [r0] "=r"(res0), [r1] "=r"(res1)
			:
			: "t0", "t1", "t2", "t3", "t4", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
			  "v16", "v18", "v19", "v20", "v21", "v22", "v23",
			  "v24", "v25", "v26", "v27", "v28", "v29"
		);

		sum0 += dx * k3ai_fp16_to_fp32(b0->d) * (float)res0;
		sum1 += dx * k3ai_fp16_to_fp32(b1->d) * (float)res1;
	}

	out[0] = sum0;
	out[1] = sum1;
}
#endif

static float q6k_q8k_dot_generic(const k3ai_block_q6_k_t *row,
				 const k3ai_block_q8_k_t *x, int nb)
{
	float acc = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q6_k_t *bk = row + b;
		const k3ai_block_q8_k_t *xb = x + b;
		int32_t sumi = 0;
		for (int hf = 0; hf < 2; hf++) {
			const uint8_t *ql = bk->ql + hf * 64;
			const uint8_t *qh = bk->qh + hf * 32;
			const int8_t  *sc = bk->scales + hf * 8;
			const int8_t  *xh = xb->qs + hf * 128;
			for (int l = 0; l < 32; l++) {
				int is = l / 16;
				int q1 = (int)((ql[l]      & 0x0fu) | (((qh[l] >> 0) & 3u) << 4)) - 32;
				int q2 = (int)((ql[l + 32] & 0x0fu) | (((qh[l] >> 2) & 3u) << 4)) - 32;
				int q3 = (int)((ql[l]      >> 4)    | (((qh[l] >> 4) & 3u) << 4)) - 32;
				int q4 = (int)((ql[l + 32] >> 4)    | (((qh[l] >> 6) & 3u) << 4)) - 32;
				sumi += (int32_t)sc[is + 0] * q1 * (int32_t)xh[l +  0];
				sumi += (int32_t)sc[is + 2] * q2 * (int32_t)xh[l + 32];
				sumi += (int32_t)sc[is + 4] * q3 * (int32_t)xh[l + 64];
				sumi += (int32_t)sc[is + 6] * q4 * (int32_t)xh[l + 96];
			}
		}
		acc += xb->d * k3ai_fp16_to_fp32(bk->d) * (float)sumi;
	}
	return acc;
}

#ifdef __riscv_vector
/* VLEN >= 512 (e.g. SpacemiT A100 VLEN=1024, vlenb==128) RVV 1.0 Q6_K x Q8_K
 * 2-row kernel using clean vl=16 e8mf2/e16m1/e32m2 without VLEN=256 pair split. */
static void q6k_q8k_2rows_vlen_wide(const k3ai_block_q6_k_t *r0,
				    const k3ai_block_q6_k_t *r1,
				    const k3ai_block_q8_k_t *x, int nb,
				    float out[2])
{
	const size_t vl16 = 16;
	vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
	float sum0 = 0.0f, sum1 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const k3ai_block_q6_k_t *b0 = r0 + b;
		const k3ai_block_q6_k_t *b1 = r1 + b;
		vint32m2_t acc0 = __riscv_vmv_v_x_i32m2(0, vl16);
		vint32m2_t acc1 = __riscv_vmv_v_x_i32m2(0, vl16);

		for (int hf = 0; hf < 2; hf++) {
			const int8_t *xh = xb->qs + hf * 128;
			const int qlo = hf * 64;
			const int qho = hf * 32;
			const int sco = hf * 8;
			for (int is = 0; is < 2; is++) {
				const int loff = is * 16;
				vint8mf2_t vx0 = __riscv_vle8_v_i8mf2(xh + loff +  0, vl16);
				vint8mf2_t vx1 = __riscv_vle8_v_i8mf2(xh + loff + 32, vl16);
				vint8mf2_t vx2 = __riscv_vle8_v_i8mf2(xh + loff + 64, vl16);
				vint8mf2_t vx3 = __riscv_vle8_v_i8mf2(xh + loff + 96, vl16);

				#define Q6K_Q8K_WIDE_STEP(BK, ACC) do { \
					const int8_t *sc = (BK)->scales + sco + is; \
					vuint8mf2_t qa = __riscv_vle8_v_u8mf2((BK)->ql + qlo + loff, vl16); \
					vuint8mf2_t qb = __riscv_vle8_v_u8mf2((BK)->ql + qlo + 32 + loff, vl16); \
					vuint8mf2_t qh = __riscv_vle8_v_u8mf2((BK)->qh + qho + loff, vl16); \
					vint8mf2_t q0 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qa, 0x0fu, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(qh, 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q1 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qb, 0x0fu, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 2, vl16), 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q2 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qa, 4, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 4, vl16), 0x03u, vl16), 4, vl16), vl16)), 32, vl16); \
					vint8mf2_t q3 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2( \
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qb, 4, vl16), \
							__riscv_vsll_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qh, 6, vl16), 4, vl16), vl16)), 32, vl16); \
					ACC = __riscv_vwmacc_vx_i32m2(ACC, (int16_t)sc[0], __riscv_vwmul_vv_i16m1(q0, vx0, vl16), vl16); \
					ACC = __riscv_vwmacc_vx_i32m2(ACC, (int16_t)sc[2], __riscv_vwmul_vv_i16m1(q1, vx1, vl16), vl16); \
					ACC = __riscv_vwmacc_vx_i32m2(ACC, (int16_t)sc[4], __riscv_vwmul_vv_i16m1(q2, vx2, vl16), vl16); \
					ACC = __riscv_vwmacc_vx_i32m2(ACC, (int16_t)sc[6], __riscv_vwmul_vv_i16m1(q3, vx3, vl16), vl16); \
				} while (0)

				Q6K_Q8K_WIDE_STEP(b0, acc0);
				Q6K_Q8K_WIDE_STEP(b1, acc1);
				#undef Q6K_Q8K_WIDE_STEP
			}
		}
		int32_t s0 = __riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m2_i32m1(acc0, vzero, vl16));
		int32_t s1 = __riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m2_i32m1(acc1, vzero, vl16));
		sum0 += xb->d * k3ai_fp16_to_fp32(b0->d) * (float)s0;
		sum1 += xb->d * k3ai_fp16_to_fp32(b1->d) * (float)s1;
	}
	out[0] = sum0;
	out[1] = sum1;
}

/*
 * SpacemiT A100 VLEN=1024 (vlenb==128) 4-row vl=64 Q6_K x Q8_K kernel:
 *   - Uses e8mf2 (64B) -> e16m1 (64 int16) -> e32m2 (64 int32): 4x wider than
 *     vl=16 and half the LMUL pressure, fitting 4 row accumulators in v0..v7!
 *   - Loads all 64B of ql[0..63] in ONE vle8.v and combines 32B qh pairs via
 *     vslideup.vx by 32 into 64-lane unpacks.
 *   - Builds 64-lane 4-scale e16m1 vectors in 4 instructions via tail-undisturbed
 *     vmv.v.x (vl=64 -> vl=48 tu -> vl=32 tu -> vl=16 tu).
 */
static void q6k_q8k_4rows_vlen1024(const k3ai_block_q6_k_t *r0,
				   const k3ai_block_q6_k_t *r1,
				   const k3ai_block_q6_k_t *r2,
				   const k3ai_block_q6_k_t *r3,
				   const k3ai_block_q8_k_t *x, int nb,
				   float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
			k3ai_prefetch_r(r2 + b + 2);
			k3ai_prefetch_r(r3 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const k3ai_block_q6_k_t *b0 = r0 + b;
		const k3ai_block_q6_k_t *b1 = r1 + b;
		const k3ai_block_q6_k_t *b2 = r2 + b;
		const k3ai_block_q6_k_t *b3 = r3 + b;
		const float dx = xb->d;

		const k3ai_block_q6_k_t *blks[4] = { b0, b1, b2, b3 };
		int32_t res[4] = { 0, 0, 0, 0 };

		for (int hf = 0; hf < 2; hf++) {
			const int8_t *xh = xb->qs + hf * 128;
			const uint8_t *ql0 = blks[0]->ql + hf * 64, *qh0 = blks[0]->qh + hf * 32;
			const int8_t  *sc0 = blks[0]->scales + hf * 8;
			const uint8_t *ql1 = blks[1]->ql + hf * 64, *qh1 = blks[1]->qh + hf * 32;
			const int8_t  *sc1 = blks[1]->scales + hf * 8;
			const uint8_t *ql2 = blks[2]->ql + hf * 64, *qh2 = blks[2]->qh + hf * 32;
			const int8_t  *sc2 = blks[2]->scales + hf * 8;
			const uint8_t *ql3 = blks[3]->ql + hf * 64, *qh3 = blks[3]->qh + hf * 32;
			const int8_t  *sc3 = blks[3]->scales + hf * 8;
			int32_t h0, h1, h2, h3;

			#define Q6K_V1024_ROW(ACC, QLP, QHP, SCP) \
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t" \
				"vle8.v     v12, 0(" QLP ")                \n\t" \
				"vsetvli    zero, t6, e8, mf2, ta, ma      \n\t" \
				"vle8.v     v14, 0(" QHP ")                \n\t" \
				/* Low 64 weights (q0, q1) */ \
				"vand.vi    v15, v14, 3                    \n\t" \
				"vsrl.vi    v16, v14, 2                    \n\t" \
				"vand.vi    v16, v16, 3                    \n\t" \
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t" \
				"vslideup.vx v15, v16, t6                  \n\t" \
				"vand.vi    v17, v12, 15                   \n\t" \
				"vsll.vi    v15, v15, 4                    \n\t" \
				"vor.vv     v17, v17, v15                  \n\t" \
				"vsub.vx    v17, v17, t6                   \n\t" \
				"vwmul.vv   v18, v17, v8                   \n\t" \
				/* High 64 weights (q2, q3) */ \
				"vsetvli    zero, t6, e8, mf2, ta, ma      \n\t" \
				"vsrl.vi    v15, v14, 4                    \n\t" \
				"vand.vi    v15, v15, 3                    \n\t" \
				"vsrl.vi    v16, v14, 6                    \n\t" \
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t" \
				"vslideup.vx v15, v16, t6                  \n\t" \
				"vsrl.vi    v17, v12, 4                    \n\t" \
				"vsll.vi    v15, v15, 4                    \n\t" \
				"vor.vv     v17, v17, v15                  \n\t" \
				"vsub.vx    v17, v17, t6                   \n\t" \
				"vwmul.vv   v19, v17, v9                   \n\t" \
				/* Build 64-lane scale vectors v20 (sc[0..3]) & v21 (sc[4..7]) */ \
				"lb         t0, 0(" SCP ")                 \n\t" \
				"lb         t1, 1(" SCP ")                 \n\t" \
				"lb         t2, 2(" SCP ")                 \n\t" \
				"lb         t3, 3(" SCP ")                 \n\t" \
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t" \
				"vmv.v.x    v20, t3                        \n\t" \
				"vsetvli    zero, t5, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v20, t2                        \n\t" \
				"vsetvli    zero, t6, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v20, t1                        \n\t" \
				"vsetivli   zero, 16, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v20, t0                        \n\t" \
				"lb         t0, 4(" SCP ")                 \n\t" \
				"lb         t1, 5(" SCP ")                 \n\t" \
				"lb         t2, 6(" SCP ")                 \n\t" \
				"lb         t3, 7(" SCP ")                 \n\t" \
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t" \
				"vmv.v.x    v21, t3                        \n\t" \
				"vsetvli    zero, t5, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v21, t2                        \n\t" \
				"vsetvli    zero, t6, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v21, t1                        \n\t" \
				"vsetivli   zero, 16, e16, m1, tu, ma      \n\t" \
				"vmv.v.x    v21, t0                        \n\t" \
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t" \
				"vwmul.vv   " ACC ", v20, v18              \n\t" \
				"vwmacc.vv  " ACC ", v21, v19              \n\t"

			__asm__ volatile(
				"li         t4, 64                         \n\t"
				"li         t5, 48                         \n\t"
				"li         t6, 32                         \n\t"
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t"
				"vle8.v     v8, 0(%[xh])                   \n\t"
				"addi       t0, %[xh], 64                  \n\t"
				"vle8.v     v9, 0(t0)                      \n\t"

				Q6K_V1024_ROW("v0", "%[ql0]", "%[qh0]", "%[sc0]")
				Q6K_V1024_ROW("v2", "%[ql1]", "%[qh1]", "%[sc1]")
				Q6K_V1024_ROW("v4", "%[ql2]", "%[qh2]", "%[sc2]")
				Q6K_V1024_ROW("v6", "%[ql3]", "%[qh3]", "%[sc3]")

				/* Fold e32m2 -> e32m1 (32 lanes) then vredsum.vs */
				"vsetvli    zero, t6, e32, m1, ta, ma      \n\t"
				"vadd.vv    v0, v0, v1                     \n\t"
				"vadd.vv    v2, v2, v3                     \n\t"
				"vadd.vv    v4, v4, v5                     \n\t"
				"vadd.vv    v6, v6, v7                     \n\t"
				"vmv.v.i    v16, 0                         \n\t"
				"vredsum.vs v24, v0, v16                   \n\t"
				"vredsum.vs v25, v2, v16                   \n\t"
				"vredsum.vs v26, v4, v16                   \n\t"
				"vredsum.vs v27, v6, v16                   \n\t"
				"vmv.x.s    %[r0], v24                     \n\t"
				"vmv.x.s    %[r1], v25                     \n\t"
				"vmv.x.s    %[r2], v26                     \n\t"
				"vmv.x.s    %[r3], v27                     \n\t"
				: [r0] "=r"(h0), [r1] "=r"(h1), [r2] "=r"(h2), [r3] "=r"(h3)
				: [xh] "r"(xh),
				  [ql0] "r"(ql0), [qh0] "r"(qh0), [sc0] "r"(sc0),
				  [ql1] "r"(ql1), [qh1] "r"(qh1), [sc1] "r"(sc1),
				  [ql2] "r"(ql2), [qh2] "r"(qh2), [sc2] "r"(sc2),
				  [ql3] "r"(ql3), [qh3] "r"(qh3), [sc3] "r"(sc3)
				: "t0", "t1", "t2", "t3", "t4", "t5", "t6", "memory",
				  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
				  "v8", "v9", "v12", "v14", "v15", "v16", "v17",
				  "v18", "v19", "v20", "v21", "v24", "v25", "v26", "v27"
			);

			#undef Q6K_V1024_ROW

			res[0] += h0; res[1] += h1; res[2] += h2; res[3] += h3;
		}

		sum0 += dx * k3ai_fp16_to_fp32(b0->d) * (float)res[0];
		sum1 += dx * k3ai_fp16_to_fp32(b1->d) * (float)res[1];
		sum2 += dx * k3ai_fp16_to_fp32(b2->d) * (float)res[2];
		sum3 += dx * k3ai_fp16_to_fp32(b3->d) * (float)res[3];
	}
	out[0] = sum0;
	out[1] = sum1;
	out[2] = sum2;
	out[3] = sum3;
}
#endif

void k3ai_q6k_gemv_q8k_range(const k3ai_block_q6_k_t *w, const k3ai_block_q8_k_t *x,
			     float *y, int r0, int r1, int nb)
{
	int r = r0;
#ifdef __riscv_vector
	if (__riscv_vlenb() == 128) {
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q6_k_t *base = w + (size_t)r * (size_t)nb;
			q6k_q8k_4rows_vlen1024(base, base + nb, base + 2 * nb, base + 3 * nb,
					       x, nb, y + r);
		}
		for (; r + 2 <= r1; r += 2) {
			const k3ai_block_q6_k_t *base = w + (size_t)r * (size_t)nb;
			q6k_q8k_2rows_vlen_wide(base, base + nb, x, nb, y + r);
		}
	} else if (__riscv_vlenb() == 32) {
		for (; r + 2 <= r1; r += 2) {
			const k3ai_block_q6_k_t *base = w + (size_t)r * (size_t)nb;
			q6k_q8k_2rows_vlen256(base, base + nb, x, nb, y + r);
		}
	} else if (__riscv_vlenb() >= 64) {
		for (; r + 2 <= r1; r += 2) {
			const k3ai_block_q6_k_t *base = w + (size_t)r * (size_t)nb;
			q6k_q8k_2rows_vlen_wide(base, base + nb, x, nb, y + r);
		}
	}
#endif
	for (; r < r1; r++)
		y[r] = q6k_q8k_dot_generic(w + (size_t)r * (size_t)nb, x, nb);
}

static void q6k_q8k_worker(void *arg, int r0, int r1)
{
	const q6k_q8k_ctx_t *c = (const q6k_q8k_ctx_t *)arg;
	k3ai_q6k_gemv_q8k_range(c->w, c->x, c->y, r0, r1, c->nb);
}

void k3ai_q6k_gemv_q8k(const void *w_q6k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q6k_q8k_ctx_t ctx = { (const k3ai_block_q6_k_t *)w_q6k, x_q8k, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q6k_q8k_worker, &ctx);
}

/* ==================== Row Dequantization (Embedding Lookup) ==================== */

void k3ai_q4k_dequant_row(const void *w_q4k, int row, float *y, int k)
{
	const int nb = k / K3AI_QK_K;
	const k3ai_block_q4_k_t *src = (const k3ai_block_q4_k_t *)w_q4k + (size_t)row * (size_t)nb;

	for (int b = 0; b < nb; b++) {
		const k3ai_block_q4_k_t *bk = src + b;
		float d = k3ai_fp16_to_fp32(bk->d);
		float dm = k3ai_fp16_to_fp32(bk->dmin);
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins(bk->scales, sc, mn);
		float *yb = y + (size_t)b * 256u;

		for (int g = 0; g < 4; g++) {
			float ds0 = d * (float)sc[g * 2],     dm0 = dm * (float)mn[g * 2];
			float ds1 = d * (float)sc[g * 2 + 1], dm1 = dm * (float)mn[g * 2 + 1];
			const uint8_t *qp = bk->qs + g * 32;
			float *y0 = yb + g * 64;
			float *y1 = y0 + 32;
#ifdef __riscv_vector
			int rem = 32;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vuint8m1_t q = __riscv_vle8_v_u8m1(qp, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vand_vx_u8m1(q, 0x0fu, vl), vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(
					__riscv_vzext_vf4_u32m4(__riscv_vsrl_vx_u8m1(q, 4, vl), vl), vl);
				__riscv_vse32_v_f32m4(y0, __riscv_vfsub_vf_f32m4(__riscv_vfmul_vf_f32m4(fl, ds0, vl), dm0, vl), vl);
				__riscv_vse32_v_f32m4(y1, __riscv_vfsub_vf_f32m4(__riscv_vfmul_vf_f32m4(fh, ds1, vl), dm1, vl), vl);
				qp += vl; y0 += vl; y1 += vl; rem -= (int)vl;
			}
#else
			for (int i = 0; i < 32; i++) {
				y0[i] = ds0 * (float)(qp[i] & 0x0fu) - dm0;
				y1[i] = ds1 * (float)(qp[i] >> 4)    - dm1;
			}
#endif
		}
	}
}

void k3ai_q5k_dequant_row(const void *w_q5k, int row, float *y, int k)
{
	const int nb = k / K3AI_QK_K;
	const k3ai_block_q5_k_t *src = (const k3ai_block_q5_k_t *)w_q5k + (size_t)row * (size_t)nb;

	for (int b = 0; b < nb; b++) {
		const k3ai_block_q5_k_t *bk = src + b;
		float d = k3ai_fp16_to_fp32(bk->d);
		float dm = k3ai_fp16_to_fp32(bk->dmin);
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins(bk->scales, sc, mn);
		float *yb = y + (size_t)b * 256u;

		for (int g = 0; g < 4; g++) {
			float ds0 = d * (float)sc[g * 2],     dm0 = dm * (float)mn[g * 2];
			float ds1 = d * (float)sc[g * 2 + 1], dm1 = dm * (float)mn[g * 2 + 1];
			const uint8_t *qp = bk->qs + g * 32;
			const uint8_t *hp = bk->qh;
			uint8_t sh0 = (uint8_t)(g * 2);
			uint8_t sh1 = (uint8_t)(g * 2 + 1);
			float *y0 = yb + g * 64;
			float *y1 = y0 + 32;
#ifdef __riscv_vector
			int rem = 32;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vuint8m1_t q = __riscv_vle8_v_u8m1(qp, vl);
				vuint8m1_t h = __riscv_vle8_v_u8m1(hp, vl);
				vuint8m1_t h0 = __riscv_vsll_vx_u8m1(__riscv_vand_vx_u8m1(__riscv_vsrl_vx_u8m1(h, sh0, vl), 1u, vl), 4, vl);
				vuint8m1_t h1 = __riscv_vsll_vx_u8m1(__riscv_vand_vx_u8m1(__riscv_vsrl_vx_u8m1(h, sh1, vl), 1u, vl), 4, vl);
				vuint8m1_t v0 = __riscv_vor_vv_u8m1(__riscv_vand_vx_u8m1(q, 0x0fu, vl), h0, vl);
				vuint8m1_t v1 = __riscv_vor_vv_u8m1(__riscv_vsrl_vx_u8m1(q, 4, vl), h1, vl);
				vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(__riscv_vzext_vf4_u32m4(v0, vl), vl);
				vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(__riscv_vzext_vf4_u32m4(v1, vl), vl);
				__riscv_vse32_v_f32m4(y0, __riscv_vfsub_vf_f32m4(__riscv_vfmul_vf_f32m4(fl, ds0, vl), dm0, vl), vl);
				__riscv_vse32_v_f32m4(y1, __riscv_vfsub_vf_f32m4(__riscv_vfmul_vf_f32m4(fh, ds1, vl), dm1, vl), vl);
				qp += vl; hp += vl; y0 += vl; y1 += vl; rem -= (int)vl;
			}
#else
			for (int i = 0; i < 32; i++) {
				uint8_t v0 = (qp[i] & 0x0fu) | (((hp[i] >> sh0) & 1u) << 4);
				uint8_t v1 = (qp[i] >> 4)    | (((hp[i] >> sh1) & 1u) << 4);
				y0[i] = ds0 * (float)v0 - dm0;
				y1[i] = ds1 * (float)v1 - dm1;
			}
#endif
		}
	}
}

void k3ai_q6k_dequant_row(const void *w_q6k, int row, float *y, int k)
{
	const int nb = k / K3AI_QK_K;
	const k3ai_block_q6_k_t *src = (const k3ai_block_q6_k_t *)w_q6k + (size_t)row * (size_t)nb;

	for (int b = 0; b < nb; b++) {
		const k3ai_block_q6_k_t *bk = src + b;
		float d = k3ai_fp16_to_fp32(bk->d);
		float *yb = y + (size_t)b * 256u;

		for (int hf = 0; hf < 2; hf++) {
			const uint8_t *ql = bk->ql + hf * 64;
			const uint8_t *qh = bk->qh + hf * 32;
			const int8_t  *sc = bk->scales + hf * 8;
			float *yh = yb + hf * 128;

			for (int is = 0; is < 2; is++) {
				int off = is * 16;
#ifdef __riscv_vector
				int rem = 16;
				const uint8_t *pa = ql + off;
				const uint8_t *pb = ql + 32 + off;
				const uint8_t *ph = qh + off;
				float *y0 = yh + off;
				float *y1 = y0 + 32;
				float *y2 = y0 + 64;
				float *y3 = y0 + 96;
				float f0 = d * (float)sc[is + 0];
				float f1 = d * (float)sc[is + 2];
				float f2 = d * (float)sc[is + 4];
				float f3 = d * (float)sc[is + 6];
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m2((size_t)rem);
					vuint8mf2_t qa = __riscv_vle8_v_u8mf2(pa, vl);
					vuint8mf2_t qb = __riscv_vle8_v_u8mf2(pb, vl);
					vuint8mf2_t qhv = __riscv_vle8_v_u8mf2(ph, vl);
					vint8mf2_t q0 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qa, 0x0fu, vl),
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(qhv, 0x03u, vl), 4, vl), vl)), 32, vl);
					vint8mf2_t q1 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(
						__riscv_vor_vv_u8mf2(__riscv_vand_vx_u8mf2(qb, 0x0fu, vl),
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qhv, 2, vl), 0x03u, vl), 4, vl), vl)), 32, vl);
					vint8mf2_t q2 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qa, 4, vl),
							__riscv_vsll_vx_u8mf2(__riscv_vand_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qhv, 4, vl), 0x03u, vl), 4, vl), vl)), 32, vl);
					vint8mf2_t q3 = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(
						__riscv_vor_vv_u8mf2(__riscv_vsrl_vx_u8mf2(qb, 4, vl),
							__riscv_vsll_vx_u8mf2(__riscv_vsrl_vx_u8mf2(qhv, 6, vl), 4, vl), vl)), 32, vl);
					__riscv_vse32_v_f32m2(y0, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q0, vl), vl), f0, vl), vl);
					__riscv_vse32_v_f32m2(y1, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q1, vl), vl), f1, vl), vl);
					__riscv_vse32_v_f32m2(y2, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q2, vl), vl), f2, vl), vl);
					__riscv_vse32_v_f32m2(y3, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(q3, vl), vl), f3, vl), vl);
					pa += vl; pb += vl; ph += vl;
					y0 += vl; y1 += vl; y2 += vl; y3 += vl;
					rem -= (int)vl;
				}
#else
				for (int i = 0; i < 16; i++) {
					int l = off + i;
					int q1 = (int)((ql[l]      & 0x0fu) | (((qh[l] >> 0) & 3u) << 4)) - 32;
					int q2 = (int)((ql[l + 32] & 0x0fu) | (((qh[l] >> 2) & 3u) << 4)) - 32;
					int q3 = (int)((ql[l]      >> 4)    | (((qh[l] >> 4) & 3u) << 4)) - 32;
					int q4 = (int)((ql[l + 32] >> 4)    | (((qh[l] >> 6) & 3u) << 4)) - 32;
					yh[l +  0] = d * (float)sc[is + 0] * (float)q1;
					yh[l + 32] = d * (float)sc[is + 2] * (float)q2;
					yh[l + 64] = d * (float)sc[is + 4] * (float)q3;
					yh[l + 96] = d * (float)sc[is + 6] * (float)q4;
				}
#endif
			}
		}
	}
}
