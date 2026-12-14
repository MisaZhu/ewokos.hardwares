/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 X100 RVV 1.0 Extended Quantized Operators for <=7B LLMs
 *
 * Ported & adapted from ggml-org/llama.cpp:
 *   - ggml/src/ggml-cpu/arch/riscv/quants.c (Q5_K, Q8_0, Q4_0, Q8_0 quantizer)
 *   - ggml/src/ggml-cpu/spacemit/rvv_kernels.cpp (X100 vlenb==32 idioms)
 *
 * Covers all remaining quantized operators for <=7B GGUF models:
 *   - Q8_0 activation quantizer (k3ai_quantize_q8_0_f32)
 *   - Q5_K GEMV (FP32 & Q8_K, masked high-bit trick + 4-row X100 VLEN=256)
 *   - Q8_0 & Q4_0 GEMV + Row Dequantization (4-row X100 VLEN=256)
 *   - 3-way Fused QKV GEMV (Q4_K & Q6_K)
 *   - Quantized Prefill GEMM (Q4_K, Q5_K, Q6_K, Q8_0, Q4_0):
 *     4-token M-tiling reuses each loaded & unpacked weight block 4x!
 */

#include "k3ai_internal.h"
#include "k3ai_ime2.h"

static inline void qk_unpack_scales_mins_swar(const uint8_t s[12],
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

/* ==================== Q8_0 Activation Quantizer (from llama.cpp) ==================== */

void k3ai_quantize_q8_0_f32(const float *x, k3ai_block_q8_0_t *out, int k)
{
	const int nb = k / K3AI_QK8_0;
	for (int b = 0; b < nb; b++) {
		const float *xb = x + (size_t)b * 32u;
		k3ai_block_q8_0_t *dst = out + b;
#ifdef __riscv_vector
		if (__riscv_vlenb() >= 32) {
			/* VLEN>=256: e32m4 holds >=32 floats in ONE vector */
			const size_t vl = 32;
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(xb, vl);
			vfloat32m4_t vabs = __riscv_vfabs_v_f32m4(vx, vl);
			vfloat32m1_t vz = __riscv_vfmv_v_f_f32m1(0.0f, 1);
			float amax = __riscv_vfmv_f_s_f32m1_f32(
				__riscv_vfredmax_vs_f32m4_f32m1(vabs, vz, vl));
			float d = amax / 127.0f;
			float id = d ? (1.0f / d) : 0.0f;
			dst->d = k3ai_fp32_to_fp16(d);
			vint16m2_t vi16 = __riscv_vfncvt_x_f_w_i16m2(__riscv_vfmul_vf_f32m4(vx, id, vl), vl);
			__riscv_vse8_v_i8m1(dst->qs, __riscv_vncvt_x_x_w_i8m1(vi16, vl), vl);
			continue;
		}
		float amax = 0.0f;
		int rem = 32;
		const float *p = xb;
		vfloat32m1_t vz = __riscv_vfmv_v_f_f32m1(0.0f, 1);
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			float m = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredmax_vs_f32m4_f32m1(
				__riscv_vfabs_v_f32m4(__riscv_vle32_v_f32m4(p, vl), vl), vz, vl));
			if (m > amax) amax = m;
			p += vl; rem -= (int)vl;
		}
		float d = amax / 127.0f;
		float id = d ? (1.0f / d) : 0.0f;
		dst->d = k3ai_fp32_to_fp16(d);
		rem = 32;
		p = xb;
		int8_t *qp = dst->qs;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			vint16m2_t vi16 = __riscv_vfncvt_x_f_w_i16m2(
				__riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(p, vl), id, vl), vl);
			__riscv_vse8_v_i8m1(qp, __riscv_vncvt_x_x_w_i8m1(vi16, vl), vl);
			p += vl; qp += vl; rem -= (int)vl;
		}
#else
		float amax = 0.0f;
		for (int i = 0; i < 32; i++) {
			float a = xb[i] < 0.0f ? -xb[i] : xb[i];
			if (a > amax) amax = a;
		}
		float d = amax / 127.0f;
		float id = d ? (1.0f / d) : 0.0f;
		dst->d = k3ai_fp32_to_fp16(d);
		for (int i = 0; i < 32; i++) {
			float vf = xb[i] * id;
			int v = (int)(vf + (vf >= 0.0f ? 0.5f : -0.5f));
			if (v > 127) v = 127;
			if (v < -127) v = -127;
			dst->qs[i] = (int8_t)v;
		}
#endif
	}
}

/* ==================== Q5_K x Q8_K & Q5_K x FP32 GEMV ==================== */

typedef struct {
	const k3ai_block_q5_k_t *w;
	const k3ai_block_q8_k_t *x;
	float                   *y;
	int                      nb;
} q5k_q8k_ctx_t;

#ifdef __riscv_vector
/*
 * X100 VLEN=256 2-row Q5_K x Q8_K kernel (zero spills):
 * Ported masked high-bit trick from llama.cpp ggml_vec_dot_q5_K_q8_K:
 *   q5 = (q_nibble) + ((qh & bit) ? 16 : 0) via vmsne.vx + vadd.vi_mu(16)!
 *   wait: 16 doesn't fit in 5-bit signed imm (-16..15), so use vadd.vx_mu(..., 16)!
 */
static void q5k_q8k_2rows_vlen256(const k3ai_block_q5_k_t *r0,
				  const k3ai_block_q5_k_t *r1,
				  const k3ai_block_q8_k_t *x, int nb,
				  float out[2])
{
	const size_t vl = 32;
	vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
	float sum0 = 0.0f, sum1 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) {
			k3ai_prefetch_r(r0 + b + 2);
			k3ai_prefetch_r(r1 + b + 2);
		}
		const k3ai_block_q8_k_t *xb = x + b;
		const k3ai_block_q5_k_t *b0 = r0 + b;
		const k3ai_block_q5_k_t *b1 = r1 + b;
		const float dx = xb->d;

		uint8_t s0[8], m0[8], s1[8], m1[8];
		qk_unpack_scales_mins_swar(b0->scales, s0, m0);
		qk_unpack_scales_mins_swar(b1->scales, s1, m1);

		int32_t msum0 = 0, msum1 = 0;
		for (int j = 0; j < 8; j++) {
			int32_t bs = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];
			msum0 += (int32_t)m0[j] * bs;
			msum1 += (int32_t)m1[j] * bs;
		}

		vuint8m1_t qh0 = __riscv_vle8_v_u8m1(b0->qh, vl);
		vuint8m1_t qh1 = __riscv_vle8_v_u8m1(b1->qh, vl);
		vint32m4_t acc0 = __riscv_vmv_v_x_i32m4(0, vl);
		vint32m4_t acc1 = __riscv_vmv_v_x_i32m4(0, vl);

		uint8_t bit = 1;
		for (int g = 0; g < 4; g++) {
			vint8m1_t xlo = __riscv_vle8_v_i8m1(xb->qs + g * 64, vl);
			vint8m1_t xhi = __riscv_vle8_v_i8m1(xb->qs + g * 64 + 32, vl);

			vuint8m1_t q0 = __riscv_vle8_v_u8m1(b0->qs + g * 32, vl);
			vuint8m1_t q1 = __riscv_vle8_v_u8m1(b1->qs + g * 32, vl);

			/* Low nibbles + high bit `bit` */
			vuint8m1_t lo0 = __riscv_vand_vx_u8m1(q0, 0x0fu, vl);
			vbool8_t mk0 = __riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh0, bit, vl), 0, vl);
			lo0 = __riscv_vadd_vx_u8m1_mu(mk0, lo0, lo0, 16u, vl);

			vuint8m1_t lo1 = __riscv_vand_vx_u8m1(q1, 0x0fu, vl);
			vbool8_t mk1 = __riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh1, bit, vl), 0, vl);
			lo1 = __riscv_vadd_vx_u8m1_mu(mk1, lo1, lo1, 16u, vl);

			vint16m2_t p0l = __riscv_vwmulsu_vv_i16m2(xlo, lo0, vl);
			vint16m2_t p1l = __riscv_vwmulsu_vv_i16m2(xlo, lo1, vl);
			acc0 = __riscv_vwmacc_vx_i32m4(acc0, (int16_t)s0[g * 2], p0l, vl);
			acc1 = __riscv_vwmacc_vx_i32m4(acc1, (int16_t)s1[g * 2], p1l, vl);
			bit <<= 1;

			/* High nibbles + high bit `bit` */
			vuint8m1_t hi0 = __riscv_vsrl_vx_u8m1(q0, 4, vl);
			mk0 = __riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh0, bit, vl), 0, vl);
			hi0 = __riscv_vadd_vx_u8m1_mu(mk0, hi0, hi0, 16u, vl);

			vuint8m1_t hi1 = __riscv_vsrl_vx_u8m1(q1, 4, vl);
			mk1 = __riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh1, bit, vl), 0, vl);
			hi1 = __riscv_vadd_vx_u8m1_mu(mk1, hi1, hi1, 16u, vl);

			vint16m2_t p0h = __riscv_vwmulsu_vv_i16m2(xhi, hi0, vl);
			vint16m2_t p1h = __riscv_vwmulsu_vv_i16m2(xhi, hi1, vl);
			acc0 = __riscv_vwmacc_vx_i32m4(acc0, (int16_t)s0[g * 2 + 1], p0h, vl);
			acc1 = __riscv_vwmacc_vx_i32m4(acc1, (int16_t)s1[g * 2 + 1], p1h, vl);
			bit <<= 1;
		}

		int32_t res0 = __riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(acc0, vzero, vl));
		int32_t res1 = __riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(acc1, vzero, vl));
		sum0 += dx * (k3ai_fp16_to_fp32(b0->d) * (float)res0 - k3ai_fp16_to_fp32(b0->dmin) * (float)msum0);
		sum1 += dx * (k3ai_fp16_to_fp32(b1->d) * (float)res1 - k3ai_fp16_to_fp32(b1->dmin) * (float)msum1);
	}
	out[0] = sum0;
	out[1] = sum1;
}
#endif

static float q5k_q8k_dot_generic(const k3ai_block_q5_k_t *row,
				 const k3ai_block_q8_k_t *x, int nb)
{
	float acc = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q5_k_t *bk = row + b;
		const k3ai_block_q8_k_t *xb = x + b;
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins_swar(bk->scales, sc, mn);
		int32_t sumi = 0, msum = 0;
		for (int j = 0; j < 8; j++)
			msum += (int32_t)mn[j] * ((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
		uint8_t bit = 1;
		for (int g = 0; g < 4; g++) {
			const uint8_t *qp = bk->qs + g * 32;
			const int8_t *x0 = xb->qs + g * 64;
			const int8_t *x1 = x0 + 32;
			int32_t t0 = 0, t1 = 0;
			uint8_t b0 = bit, b1 = (uint8_t)(bit << 1);
			for (int i = 0; i < 32; i++) {
				int v0 = (qp[i] & 0x0fu) + ((bk->qh[i] & b0) ? 16 : 0);
				int v1 = (qp[i] >> 4)    + ((bk->qh[i] & b1) ? 16 : 0);
				t0 += v0 * (int32_t)x0[i];
				t1 += v1 * (int32_t)x1[i];
			}
			sumi += (int32_t)sc[g * 2] * t0 + (int32_t)sc[g * 2 + 1] * t1;
			bit <<= 2;
		}
		acc += xb->d * (k3ai_fp16_to_fp32(bk->d) * (float)sumi -
				k3ai_fp16_to_fp32(bk->dmin) * (float)msum);
	}
	return acc;
}

static void q5k_q8k_worker(void *arg, int r0, int r1)
{
	const q5k_q8k_ctx_t *c = (const q5k_q8k_ctx_t *)arg;
	const int nb = c->nb;
	int r = r0;
#ifdef __riscv_vector
	if (__riscv_vlenb() >= 32) {
		for (; r + 2 <= r1; r += 2) {
			const k3ai_block_q5_k_t *base = c->w + (size_t)r * (size_t)nb;
			q5k_q8k_2rows_vlen256(base, base + nb, c->x, nb, c->y + r);
		}
	}
#endif
	for (; r < r1; r++)
		c->y[r] = q5k_q8k_dot_generic(c->w + (size_t)r * (size_t)nb, c->x, nb);
}

void k3ai_q5k_gemv_q8k(const void *w_q5k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q5k_q8k_ctx_t ctx = { (const k3ai_block_q5_k_t *)w_q5k, x_q8k, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q5k_q8k_worker, &ctx);
}

typedef struct {
	const k3ai_block_q5_k_t *w;
	const float             *x;
	float                   *y;
	int                      nb;
} q5k_f32_ctx_t;

static void q5k_f32_worker(void *arg, int r0, int r1)
{
	const q5k_f32_ctx_t *c = (const q5k_f32_ctx_t *)arg;
	const int nb = c->nb;
	for (int r = r0; r < r1; r++) {
		const k3ai_block_q5_k_t *row = c->w + (size_t)r * (size_t)nb;
#ifdef __riscv_vector
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		float min_acc = 0.0f;
		vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);

		for (int b = 0; b < nb; b++) {
			const k3ai_block_q5_k_t *bk = row + b;
			float d = k3ai_fp16_to_fp32(bk->d);
			float dm = k3ai_fp16_to_fp32(bk->dmin);
			uint8_t sc[8], mn[8];
			qk_unpack_scales_mins_swar(bk->scales, sc, mn);
			const float *xb = c->x + (size_t)b * 256u;
			uint8_t bit = 1;
			for (int g = 0; g < 4; g++) {
				float ds0 = d * (float)sc[g * 2],     ds1 = d * (float)sc[g * 2 + 1];
				float dm0 = dm * (float)mn[g * 2],    dm1 = dm * (float)mn[g * 2 + 1];
				const uint8_t *qp = bk->qs + g * 32;
				const uint8_t *hp = bk->qh;
				const float *x0 = xb + g * 64, *x1 = x0 + 32;
				uint8_t b0 = bit, b1 = (uint8_t)(bit << 1);
				int rem = 32;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					vuint8m1_t q = __riscv_vle8_v_u8m1(qp, vl);
					vuint8m1_t h = __riscv_vle8_v_u8m1(hp, vl);
					vuint8m1_t lo = __riscv_vand_vx_u8m1(q, 0x0fu, vl);
					lo = __riscv_vadd_vx_u8m1_mu(__riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(h, b0, vl), 0, vl), lo, lo, 16u, vl);
					vuint8m1_t hi = __riscv_vsrl_vx_u8m1(q, 4, vl);
					hi = __riscv_vadd_vx_u8m1_mu(__riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(h, b1, vl), 0, vl), hi, hi, 16u, vl);
					vfloat32m4_t vx0 = __riscv_vle32_v_f32m4(x0, vl);
					vfloat32m4_t vx1 = __riscv_vle32_v_f32m4(x1, vl);
					vfloat32m4_t fl = __riscv_vfcvt_f_xu_v_f32m4(__riscv_vzext_vf4_u32m4(lo, vl), vl);
					vfloat32m4_t fh = __riscv_vfcvt_f_xu_v_f32m4(__riscv_vzext_vf4_u32m4(hi, vl), vl);
					vacc = __riscv_vfmacc_vf_f32m4_tu(vacc, ds0, __riscv_vfmul_vv_f32m4(fl, vx0, vl), vl);
					vacc = __riscv_vfmacc_vf_f32m4_tu(vacc, ds1, __riscv_vfmul_vv_f32m4(fh, vx1, vl), vl);
					min_acc += dm0 * __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vx0, vzero, vl));
					min_acc += dm1 * __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vx1, vzero, vl));
					qp += vl; hp += vl; x0 += vl; x1 += vl; rem -= (int)vl;
				}
				bit <<= 2;
			}
		}
		c->y[r] = k3ai_rvv_sum_f32m4(vacc) - min_acc;
#else
		float acc = 0.0f;
		for (int b = 0; b < nb; b++) {
			const k3ai_block_q5_k_t *bk = row + b;
			float d = k3ai_fp16_to_fp32(bk->d), dm = k3ai_fp16_to_fp32(bk->dmin);
			uint8_t sc[8], mn[8];
			qk_unpack_scales_mins_swar(bk->scales, sc, mn);
			const float *xb = c->x + (size_t)b * 256u;
			uint8_t bit = 1;
			for (int g = 0; g < 4; g++) {
				const uint8_t *qp = bk->qs + g * 32;
				uint8_t b0 = bit, b1 = (uint8_t)(bit << 1);
				for (int i = 0; i < 32; i++) {
					int v0 = (qp[i] & 0x0fu) + ((bk->qh[i] & b0) ? 16 : 0);
					int v1 = (qp[i] >> 4)    + ((bk->qh[i] & b1) ? 16 : 0);
					acc += (d * sc[g * 2]     * v0 - dm * mn[g * 2])     * xb[g * 64 + i];
					acc += (d * sc[g * 2 + 1] * v1 - dm * mn[g * 2 + 1]) * xb[g * 64 + 32 + i];
				}
				bit <<= 2;
			}
		}
		c->y[r] = acc;
#endif
	}
}

void k3ai_q5k_gemv_f32(const void *w_q5k, const float *x, float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q5k_f32_ctx_t ctx = { (const k3ai_block_q5_k_t *)w_q5k, x, y, k / K3AI_QK_K };
	k3ai_parallel_for(m, 32, q5k_f32_worker, &ctx);
}

/* ==================== Q8_0 x Q8_0 GEMV & Dequant (4-row X100 VLEN=256) ==================== */

typedef struct {
	const k3ai_block_q8_0_t *w;
	const k3ai_block_q8_0_t *x;
	float                   *y;
	int                      nb;
} q8_0_gemv_ctx_t;

static void q8_0_gemv_worker(void *arg, int r0, int r1)
{
	const q8_0_gemv_ctx_t *c = (const q8_0_gemv_ctx_t *)arg;
	const int nb = c->nb;
	const k3ai_block_q8_0_t *x = c->x;
	int r = r0;

#ifdef __riscv_vector
	if (__riscv_vlenb() == 128) {
		/* A100 VLEN=1024: e8mf4 (32B) -> e16mf2 (32 int16), single-uop LMUL<1! */
		const size_t vl = 32;
		vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q8_0_t *w0 = c->w + (size_t)(r + 0) * (size_t)nb;
			const k3ai_block_q8_0_t *w1 = c->w + (size_t)(r + 1) * (size_t)nb;
			const k3ai_block_q8_0_t *w2 = c->w + (size_t)(r + 2) * (size_t)nb;
			const k3ai_block_q8_0_t *w3 = c->w + (size_t)(r + 3) * (size_t)nb;
			float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;

			for (int b = 0; b < nb; b++) {
				if (b + 4 < nb) {
					k3ai_prefetch_r(w0 + b + 4);
					k3ai_prefetch_r(w1 + b + 4);
					k3ai_prefetch_r(w2 + b + 4);
					k3ai_prefetch_r(w3 + b + 4);
				}
				vint8mf4_t vx = __riscv_vle8_v_i8mf4(x[b].qs, vl);
				float dx = k3ai_fp16_to_fp32(x[b].d);

				vint16mf2_t p0 = __riscv_vwmul_vv_i16mf2(__riscv_vle8_v_i8mf4(w0[b].qs, vl), vx, vl);
				vint16mf2_t p1 = __riscv_vwmul_vv_i16mf2(__riscv_vle8_v_i8mf4(w1[b].qs, vl), vx, vl);
				vint16mf2_t p2 = __riscv_vwmul_vv_i16mf2(__riscv_vle8_v_i8mf4(w2[b].qs, vl), vx, vl);
				vint16mf2_t p3 = __riscv_vwmul_vv_i16mf2(__riscv_vle8_v_i8mf4(w3[b].qs, vl), vx, vl);

				int32_t d0 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16mf2_i32m1(p0, vzero, vl));
				int32_t d1 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16mf2_i32m1(p1, vzero, vl));
				int32_t d2 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16mf2_i32m1(p2, vzero, vl));
				int32_t d3 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16mf2_i32m1(p3, vzero, vl));

				s0 += (dx * k3ai_fp16_to_fp32(w0[b].d)) * (float)d0;
				s1 += (dx * k3ai_fp16_to_fp32(w1[b].d)) * (float)d1;
				s2 += (dx * k3ai_fp16_to_fp32(w2[b].d)) * (float)d2;
				s3 += (dx * k3ai_fp16_to_fp32(w3[b].d)) * (float)d3;
			}
			c->y[r + 0] = s0; c->y[r + 1] = s1;
			c->y[r + 2] = s2; c->y[r + 3] = s3;
		}
	} else if (__riscv_vlenb() >= 32) {
		const size_t vl = 32;
		vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q8_0_t *w0 = c->w + (size_t)(r + 0) * (size_t)nb;
			const k3ai_block_q8_0_t *w1 = c->w + (size_t)(r + 1) * (size_t)nb;
			const k3ai_block_q8_0_t *w2 = c->w + (size_t)(r + 2) * (size_t)nb;
			const k3ai_block_q8_0_t *w3 = c->w + (size_t)(r + 3) * (size_t)nb;
			float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;

			for (int b = 0; b < nb; b++) {
				if (b + 4 < nb) {
					k3ai_prefetch_r(w0 + b + 4);
					k3ai_prefetch_r(w1 + b + 4);
					k3ai_prefetch_r(w2 + b + 4);
					k3ai_prefetch_r(w3 + b + 4);
				}
				vint8m1_t vx = __riscv_vle8_v_i8m1(x[b].qs, vl);
				float dx = k3ai_fp16_to_fp32(x[b].d);

				int32_t d0 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(
					__riscv_vwmul_vv_i16m2(__riscv_vle8_v_i8m1(w0[b].qs, vl), vx, vl), vzero, vl));
				int32_t d1 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(
					__riscv_vwmul_vv_i16m2(__riscv_vle8_v_i8m1(w1[b].qs, vl), vx, vl), vzero, vl));
				int32_t d2 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(
					__riscv_vwmul_vv_i16m2(__riscv_vle8_v_i8m1(w2[b].qs, vl), vx, vl), vzero, vl));
				int32_t d3 = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(
					__riscv_vwmul_vv_i16m2(__riscv_vle8_v_i8m1(w3[b].qs, vl), vx, vl), vzero, vl));

				s0 += (dx * k3ai_fp16_to_fp32(w0[b].d)) * (float)d0;
				s1 += (dx * k3ai_fp16_to_fp32(w1[b].d)) * (float)d1;
				s2 += (dx * k3ai_fp16_to_fp32(w2[b].d)) * (float)d2;
				s3 += (dx * k3ai_fp16_to_fp32(w3[b].d)) * (float)d3;
			}
			c->y[r + 0] = s0; c->y[r + 1] = s1;
			c->y[r + 2] = s2; c->y[r + 3] = s3;
		}
	}
#endif
	for (; r < r1; r++) {
		const k3ai_block_q8_0_t *wr = c->w + (size_t)r * (size_t)nb;
		float sum = 0.0f;
		for (int b = 0; b < nb; b++) {
			int32_t s = 0;
			for (int i = 0; i < 32; i++) s += (int32_t)wr[b].qs[i] * (int32_t)x[b].qs[i];
			sum += (k3ai_fp16_to_fp32(wr[b].d) * k3ai_fp16_to_fp32(x[b].d)) * (float)s;
		}
		c->y[r] = sum;
	}
}

void k3ai_q8_0_gemv_q8_0(const void *w_q8_0, const k3ai_block_q8_0_t *x_q8_0,
			 float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q8_0_gemv_ctx_t ctx = { (const k3ai_block_q8_0_t *)w_q8_0, x_q8_0, y, k / K3AI_QK8_0 };
	k3ai_parallel_for(m, 32, q8_0_gemv_worker, &ctx);
}

void k3ai_q8_0_dequant_row(const void *w_q8_0, int row, float *y, int k)
{
	const int nb = k / K3AI_QK8_0;
	const k3ai_block_q8_0_t *src = (const k3ai_block_q8_0_t *)w_q8_0 + (size_t)row * (size_t)nb;
	for (int b = 0; b < nb; b++) {
		float d = k3ai_fp16_to_fp32(src[b].d);
		float *yb = y + (size_t)b * 32u;
#ifdef __riscv_vector
		int rem = 32;
		const int8_t *qp = src[b].qs;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			vfloat32m4_t vf = __riscv_vfcvt_f_x_v_f32m4(
				__riscv_vsext_vf4_i32m4(__riscv_vle8_v_i8m1(qp, vl), vl), vl);
			__riscv_vse32_v_f32m4(yb, __riscv_vfmul_vf_f32m4(vf, d, vl), vl);
			qp += vl; yb += vl; rem -= (int)vl;
		}
#else
		for (int i = 0; i < 32; i++) yb[i] = d * (float)src[b].qs[i];
#endif
	}
}

/* ==================== Q4_0 x Q8_0 GEMV & Dequant (4-row X100 VLEN=256) ==================== */

typedef struct {
	const k3ai_block_q4_0_t *w;
	const k3ai_block_q8_0_t *x;
	float                   *y;
	int                      nb;
} q4_0_gemv_ctx_t;

static void q4_0_gemv_worker(void *arg, int r0, int r1)
{
	const q4_0_gemv_ctx_t *c = (const q4_0_gemv_ctx_t *)arg;
	const int nb = c->nb;
	const k3ai_block_q8_0_t *x = c->x;
	int r = r0;

#ifdef __riscv_vector
	if (__riscv_vlenb() == 128) {
		/* A100 VLEN=1024: e8mf8 (16B) -> e16mf4 (16 int16), minimal LMUL */
		const size_t vl = 16;
		vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q4_0_t *w0 = c->w + (size_t)(r + 0) * (size_t)nb;
			const k3ai_block_q4_0_t *w1 = c->w + (size_t)(r + 1) * (size_t)nb;
			const k3ai_block_q4_0_t *w2 = c->w + (size_t)(r + 2) * (size_t)nb;
			const k3ai_block_q4_0_t *w3 = c->w + (size_t)(r + 3) * (size_t)nb;
			float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;

			for (int b = 0; b < nb; b++) {
				if (b + 4 < nb) {
					k3ai_prefetch_r(w0 + b + 4);
					k3ai_prefetch_r(w1 + b + 4);
					k3ai_prefetch_r(w2 + b + 4);
					k3ai_prefetch_r(w3 + b + 4);
				}
				vint8mf8_t xlo = __riscv_vle8_v_i8mf8(x[b].qs, vl);
				vint8mf8_t xhi = __riscv_vle8_v_i8mf8(x[b].qs + 16, vl);
				float dx = k3ai_fp16_to_fp32(x[b].d);

				#define Q4_0_ROW_V1024(WP, SACC) do { \
					vuint8mf8_t q = __riscv_vle8_v_u8mf8((WP)[b].qs, vl); \
					vint8mf8_t ql = __riscv_vsub_vx_i8mf8(__riscv_vreinterpret_v_u8mf8_i8mf8(__riscv_vand_vx_u8mf8(q, 0x0fu, vl)), 8, vl); \
					vint8mf8_t qh = __riscv_vsub_vx_i8mf8(__riscv_vreinterpret_v_u8mf8_i8mf8(__riscv_vsrl_vx_u8mf8(q, 4, vl)), 8, vl); \
					vint16mf4_t prod = __riscv_vwmacc_vv_i16mf4(__riscv_vwmul_vv_i16mf4(ql, xlo, vl), qh, xhi, vl); \
					int32_t dsum = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16mf4_i32m1(prod, vzero, vl)); \
					(SACC) += (dx * k3ai_fp16_to_fp32((WP)[b].d)) * (float)dsum; \
				} while (0)

				Q4_0_ROW_V1024(w0, s0);
				Q4_0_ROW_V1024(w1, s1);
				Q4_0_ROW_V1024(w2, s2);
				Q4_0_ROW_V1024(w3, s3);

				#undef Q4_0_ROW_V1024
			}
			c->y[r + 0] = s0; c->y[r + 1] = s1;
			c->y[r + 2] = s2; c->y[r + 3] = s3;
		}
	} else if (__riscv_vlenb() >= 32) {
		const size_t vl = 16;
		vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
		for (; r + 4 <= r1; r += 4) {
			const k3ai_block_q4_0_t *w0 = c->w + (size_t)(r + 0) * (size_t)nb;
			const k3ai_block_q4_0_t *w1 = c->w + (size_t)(r + 1) * (size_t)nb;
			const k3ai_block_q4_0_t *w2 = c->w + (size_t)(r + 2) * (size_t)nb;
			const k3ai_block_q4_0_t *w3 = c->w + (size_t)(r + 3) * (size_t)nb;
			float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;

			for (int b = 0; b < nb; b++) {
				if (b + 4 < nb) {
					k3ai_prefetch_r(w0 + b + 4);
					k3ai_prefetch_r(w1 + b + 4);
					k3ai_prefetch_r(w2 + b + 4);
					k3ai_prefetch_r(w3 + b + 4);
				}
				vint8mf2_t xlo = __riscv_vle8_v_i8mf2(x[b].qs, vl);
				vint8mf2_t xhi = __riscv_vle8_v_i8mf2(x[b].qs + 16, vl);
				float dx = k3ai_fp16_to_fp32(x[b].d);

				#define Q4_0_ROW_ACC(WP, SACC) do { \
					vuint8mf2_t q = __riscv_vle8_v_u8mf2((WP)[b].qs, vl); \
					vint8mf2_t ql = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vand_vx_u8mf2(q, 0x0fu, vl)), 8, vl); \
					vint8mf2_t qh = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vsrl_vx_u8mf2(q, 4, vl)), 8, vl); \
					vint16m1_t prod = __riscv_vwmacc_vv_i16m1(__riscv_vwmul_vv_i16m1(ql, xlo, vl), qh, xhi, vl); \
					int32_t dsum = __riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m1_i32m1(prod, vzero, vl)); \
					(SACC) += (dx * k3ai_fp16_to_fp32((WP)[b].d)) * (float)dsum; \
				} while (0)

				Q4_0_ROW_ACC(w0, s0);
				Q4_0_ROW_ACC(w1, s1);
				Q4_0_ROW_ACC(w2, s2);
				Q4_0_ROW_ACC(w3, s3);

				#undef Q4_0_ROW_ACC
			}
			c->y[r + 0] = s0; c->y[r + 1] = s1;
			c->y[r + 2] = s2; c->y[r + 3] = s3;
		}
	}
#endif
	for (; r < r1; r++) {
		const k3ai_block_q4_0_t *wr = c->w + (size_t)r * (size_t)nb;
		float sum = 0.0f;
		for (int b = 0; b < nb; b++) {
			int32_t s = 0;
			for (int i = 0; i < 16; i++) {
				int v0 = (int)(wr[b].qs[i] & 0x0fu) - 8;
				int v1 = (int)(wr[b].qs[i] >> 4)    - 8;
				s += v0 * (int32_t)x[b].qs[i] + v1 * (int32_t)x[b].qs[i + 16];
			}
			sum += (k3ai_fp16_to_fp32(wr[b].d) * k3ai_fp16_to_fp32(x[b].d)) * (float)s;
		}
		c->y[r] = sum;
	}
}

void k3ai_q4_0_gemv_q8_0(const void *w_q4_0, const k3ai_block_q8_0_t *x_q8_0,
			 float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q4_0_gemv_ctx_t ctx = { (const k3ai_block_q4_0_t *)w_q4_0, x_q8_0, y, k / K3AI_QK4_0 };
	k3ai_parallel_for(m, 32, q4_0_gemv_worker, &ctx);
}

typedef struct {
	const k3ai_block_q4_1_t *w;
	const float             *x;
	float                   *y;
	int                      nb;
} q4_1_gemv_f32_ctx_t;

static void q4_1_gemv_f32_worker(void *arg, int r0, int r1)
{
	const q4_1_gemv_f32_ctx_t *c = (const q4_1_gemv_f32_ctx_t *)arg;
	const int nb = c->nb;
	for (int r = r0; r < r1; r++) {
		const k3ai_block_q4_1_t *wr = c->w + (size_t)r * (size_t)nb;
		float sum = 0.0f;
		for (int b = 0; b < nb; b++) {
			const float d = k3ai_fp16_to_fp32(wr[b].d);
			const float m = k3ai_fp16_to_fp32(wr[b].m);
			const float *xb = c->x + (size_t)b * 32u;
			float s0 = 0.0f, s1 = 0.0f, sx = 0.0f;
			for (int i = 0; i < 16; i++) {
				uint8_t q = wr[b].qs[i];
				s0 += (float)(q & 0x0Fu) * xb[i];
				s1 += (float)(q >> 4)    * xb[i + 16];
				sx += xb[i] + xb[i + 16];
			}
			sum += d * (s0 + s1) + m * sx;
		}
		c->y[r] = sum;
	}
}

void k3ai_q4_1_gemv_f32(const void *w_q4_1, const float *x, float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	q4_1_gemv_f32_ctx_t ctx = { (const k3ai_block_q4_1_t *)w_q4_1, x, y, k / K3AI_QK4_0 };
	k3ai_parallel_for(m, 32, q4_1_gemv_f32_worker, &ctx);
}

void k3ai_q4_0_dequant_row(const void *w_q4_0, int row, float *y, int k)
{
	const int nb = k / K3AI_QK4_0;
	const k3ai_block_q4_0_t *src = (const k3ai_block_q4_0_t *)w_q4_0 + (size_t)row * (size_t)nb;
	for (int b = 0; b < nb; b++) {
		float d = k3ai_fp16_to_fp32(src[b].d);
		float *y0 = y + (size_t)b * 32u;
		float *y1 = y0 + 16;
#ifdef __riscv_vector
		int rem = 16;
		const uint8_t *qp = src[b].qs;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m2((size_t)rem);
			vuint8mf2_t q = __riscv_vle8_v_u8mf2(qp, vl);
			vint8mf2_t ql = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vand_vx_u8mf2(q, 0x0fu, vl)), 8, vl);
			vint8mf2_t qh = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vsrl_vx_u8mf2(q, 4, vl)), 8, vl);
			__riscv_vse32_v_f32m2(y0, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(ql, vl), vl), d, vl), vl);
			__riscv_vse32_v_f32m2(y1, __riscv_vfmul_vf_f32m2(__riscv_vfcvt_f_x_v_f32m2(__riscv_vsext_vf4_i32m2(qh, vl), vl), d, vl), vl);
			qp += vl; y0 += vl; y1 += vl; rem -= (int)vl;
		}
#else
		for (int i = 0; i < 16; i++) {
			y0[i] = d * (float)((int)(src[b].qs[i] & 0x0fu) - 8);
			y1[i] = d * (float)((int)(src[b].qs[i] >> 4)    - 8);
		}
#endif
	}
}

/* ==================== 3-Way Fused QKV GEMV (Q4_K & Q6_K) ==================== */

typedef struct {
	const void              *w[3];
	float                   *y[3];
	int                      m[3];
	int                      off[3];
	const k3ai_block_q8_k_t *x;
	int                      k;
	int                      is_q6k;
} gemv3_q8k_ctx_t;

static void gemv3_q8k_worker(void *arg, int r0, int r1)
{
	const gemv3_q8k_ctx_t *c = (const gemv3_q8k_ctx_t *)arg;
	const int nb = c->k / K3AI_QK_K;
	/* Dispatch contiguous segments belonging to W0/W1/W2 inside ONE parallel_for! */
	for (int p = 0; p < 3; p++) {
		int lo = r0 > c->off[p] ? r0 : c->off[p];
		int hi = r1 < (c->off[p] + c->m[p]) ? r1 : (c->off[p] + c->m[p]);
		if (lo >= hi)
			continue;
		int lr0 = lo - c->off[p];
		int lr1 = hi - c->off[p];
		if (c->is_q6k) {
			k3ai_q6k_gemv_q8k_range((const k3ai_block_q6_k_t *)c->w[p],
						c->x, c->y[p], lr0, lr1, nb);
		} else {
			k3ai_q4k_gemv_q8k_range((const k3ai_block_q4_k_t *)c->w[p],
						c->x, c->y[p], lr0, lr1, nb);
		}
	}
}

void k3ai_q4k_gemv3_q8k(const void *w0_q4k, int m0, float *y0,
			const void *w1_q4k, int m1, float *y1,
			const void *w2_q4k, int m2, float *y2,
			const k3ai_block_q8_k_t *x_q8k, int k)
{
	int total = m0 + m1 + m2;
	if (total <= 0 || k <= 0)
		return;
	gemv3_q8k_ctx_t ctx = {
		{ w0_q4k, w1_q4k, w2_q4k },
		{ y0, y1, y2 },
		{ m0, m1, m2 },
		{ 0, m0, m0 + m1 },
		x_q8k, k, 0
	};
	k3ai_parallel_for(total, 32, gemv3_q8k_worker, &ctx);
}

void k3ai_q6k_gemv3_q8k(const void *w0_q6k, int m0, float *y0,
			const void *w1_q6k, int m1, float *y1,
			const void *w2_q6k, int m2, float *y2,
			const k3ai_block_q8_k_t *x_q8k, int k)
{
	int total = m0 + m1 + m2;
	if (total <= 0 || k <= 0)
		return;
	gemv3_q8k_ctx_t ctx = {
		{ w0_q6k, w1_q6k, w2_q6k },
		{ y0, y1, y2 },
		{ m0, m1, m2 },
		{ 0, m0, m0 + m1 },
		x_q8k, k, 1
	};
	k3ai_parallel_for(total, 32, gemv3_q8k_worker, &ctx);
}

/* ==================== Quantized Prefill GEMM (4-Token Weight Reuse!) ==================== */

/*
 * Q4_K x Q8_K Prefill GEMM:
 *   Loads & unpacks each W[n, b] block ONCE, multiplies against 4 input tokens
 *   simultaneously in zero-spill inline RVV 1.0 asm -> 4x less weight bandwidth
 *   and 4x less nibble/scale unpacking than calling GEMV per token!
 */
typedef struct {
	const k3ai_block_q4_k_t *w;
	const k3ai_block_q8_k_t *x;
	float                   *y;
	int                      batch;
	int                      out_dim;
	int                      nb;
} q4k_gemm_ctx_t;

#ifdef __riscv_vector
static void q4k_gemm_4tok_vlen256(const k3ai_block_q4_k_t *w_row,
				  const k3ai_block_q8_k_t *x0,
				  const k3ai_block_q8_k_t *x1,
				  const k3ai_block_q8_k_t *x2,
				  const k3ai_block_q8_k_t *x3,
				  int nb, float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) k3ai_prefetch_r(w_row + b + 2);
		const k3ai_block_q4_k_t *bw = w_row + b;
		const k3ai_block_q8_k_t *bx0 = x0 + b, *bx1 = x1 + b, *bx2 = x2 + b, *bx3 = x3 + b;

		float dw = k3ai_fp16_to_fp32(bw->d);
		float dmw = k3ai_fp16_to_fp32(bw->dmin);
		uint8_t sc[8], mn[8];
		qk_unpack_scales_mins_swar(bw->scales, sc, mn);

		int32_t ms0 = 0, ms1 = 0, ms2 = 0, ms3 = 0;
		for (int j = 0; j < 8; j++) {
			int32_t mv = (int32_t)mn[j];
			ms0 += mv * ((int32_t)bx0->bsums[2 * j] + (int32_t)bx0->bsums[2 * j + 1]);
			ms1 += mv * ((int32_t)bx1->bsums[2 * j] + (int32_t)bx1->bsums[2 * j + 1]);
			ms2 += mv * ((int32_t)bx2->bsums[2 * j] + (int32_t)bx2->bsums[2 * j + 1]);
			ms3 += mv * ((int32_t)bx3->bsums[2 * j] + (int32_t)bx3->bsums[2 * j + 1]);
		}

		const uint8_t *qp = bw->qs;
		const uint8_t *scp = sc;
		const int8_t *xp0 = bx0->qs, *xp1 = bx1->qs, *xp2 = bx2->qs, *xp3 = bx3->qs;
		int gcnt = 4;
		int32_t res0, res1, res2, res3;

		__asm__ volatile(
			"li         t4, 32                         \n\t"
			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v0, 0                          \n\t"
			"vmv.v.i    v4, 0                          \n\t"
			"vmv.v.i    v8, 0                          \n\t"
			"vmv.v.i    v12, 0                         \n\t"

			"1:                                        \n\t"
			/* Load W qs ONCE, unpack low nibbles ONCE, dot with 4 tokens */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v24, (%[qp])                   \n\t"
			"vand.vi    v25, v24, 15                   \n\t"
			"vle8.v     v26, (%[x0])                   \n\t"
			"vle8.v     v27, (%[x1])                   \n\t"
			"vle8.v     v28, (%[x2])                   \n\t"
			"vle8.v     v29, (%[x3])                   \n\t"
			"vwmulsu.vv v16, v26, v25                  \n\t"
			"vwmulsu.vv v18, v27, v25                  \n\t"
			"vwmulsu.vv v20, v28, v25                  \n\t"
			"vwmulsu.vv v22, v29, v25                  \n\t"

			"lbu        t0, 0(%[sc])                   \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vx  v0, t0, v16                    \n\t"
			"vwmacc.vx  v4, t0, v18                    \n\t"
			"vwmacc.vx  v8, t0, v20                    \n\t"
			"vwmacc.vx  v12, t0, v22                   \n\t"

			/* High nibbles ONCE, dot with 4 tokens */
			"addi       %[x0], %[x0], 32               \n\t"
			"addi       %[x1], %[x1], 32               \n\t"
			"addi       %[x2], %[x2], 32               \n\t"
			"addi       %[x3], %[x3], 32               \n\t"
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vsrl.vi    v25, v24, 4                    \n\t"
			"vle8.v     v26, (%[x0])                   \n\t"
			"vle8.v     v27, (%[x1])                   \n\t"
			"vle8.v     v28, (%[x2])                   \n\t"
			"vle8.v     v29, (%[x3])                   \n\t"
			"vwmulsu.vv v16, v26, v25                  \n\t"
			"vwmulsu.vv v18, v27, v25                  \n\t"
			"vwmulsu.vv v20, v28, v25                  \n\t"
			"vwmulsu.vv v22, v29, v25                  \n\t"

			"lbu        t0, 1(%[sc])                   \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vx  v0, t0, v16                    \n\t"
			"vwmacc.vx  v4, t0, v18                    \n\t"
			"vwmacc.vx  v8, t0, v20                    \n\t"
			"vwmacc.vx  v12, t0, v22                   \n\t"

			"addi       %[qp], %[qp], 32               \n\t"
			"addi       %[x0], %[x0], 32               \n\t"
			"addi       %[x1], %[x1], 32               \n\t"
			"addi       %[x2], %[x2], 32               \n\t"
			"addi       %[x3], %[x3], 32               \n\t"
			"addi       %[sc], %[sc], 2                \n\t"
			"addi       %[gcnt], %[gcnt], -1           \n\t"
			"bnez       %[gcnt], 1b                    \n\t"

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
			: [qp] "+r"(qp), [sc] "+r"(scp),
			  [x0] "+r"(xp0), [x1] "+r"(xp1), [x2] "+r"(xp2), [x3] "+r"(xp3),
			  [gcnt] "+r"(gcnt),
			  [r0] "=r"(res0), [r1] "=r"(res1), [r2] "=r"(res2), [r3] "=r"(res3)
			:
			: "t0", "t4", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
			  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
			  "v24", "v25", "v26", "v27", "v28", "v29"
		);

		sum0 += bx0->d * (dw * (float)res0 - dmw * (float)ms0);
		sum1 += bx1->d * (dw * (float)res1 - dmw * (float)ms1);
		sum2 += bx2->d * (dw * (float)res2 - dmw * (float)ms2);
		sum3 += bx3->d * (dw * (float)res3 - dmw * (float)ms3);
	}
	out[0] = sum0; out[1] = sum1; out[2] = sum2; out[3] = sum3;
}
#endif

static void q4k_gemm_worker(void *arg, int n0, int n1)
{
	const q4k_gemm_ctx_t *c = (const q4k_gemm_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && batch >= 8 && (n1 - n0) >= 8) {
		k3ai_q4k_gemm_q8k_ime2_range(c->w, c->x, c->y, batch, out_dim, nb, n0, n1);
		return;
	}
#endif

	for (int n = n0; n < n1; n++) {
		const k3ai_block_q4_k_t *w_row = c->w + (size_t)n * (size_t)nb;
		int m = 0;
#ifdef __riscv_vector
		if (__riscv_vlenb() >= 32) {
			for (; m + 4 <= batch; m += 4) {
				float tmp[4];
				q4k_gemm_4tok_vlen256(w_row,
					c->x + (size_t)(m + 0) * (size_t)nb,
					c->x + (size_t)(m + 1) * (size_t)nb,
					c->x + (size_t)(m + 2) * (size_t)nb,
					c->x + (size_t)(m + 3) * (size_t)nb,
					nb, tmp);
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = tmp[0];
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = tmp[1];
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = tmp[2];
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = tmp[3];
			}
		}
#endif
		for (; m < batch; m++) {
			const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
			float acc = 0.0f;
			for (int b = 0; b < nb; b++) {
				uint8_t sc[8], mn[8];
				qk_unpack_scales_mins_swar(w_row[b].scales, sc, mn);
				int32_t sumi = 0, msum = 0;
				for (int j = 0; j < 8; j++)
					msum += (int32_t)mn[j] * ((int32_t)xm[b].bsums[2 * j] + (int32_t)xm[b].bsums[2 * j + 1]);
				for (int g = 0; g < 4; g++) {
					const uint8_t *qp = w_row[b].qs + g * 32;
					const int8_t *x0 = xm[b].qs + g * 64, *x1 = x0 + 32;
					int32_t t0 = 0, t1 = 0;
					for (int i = 0; i < 32; i++) {
						t0 += (int32_t)(qp[i] & 0x0fu) * (int32_t)x0[i];
						t1 += (int32_t)(qp[i] >> 4)    * (int32_t)x1[i];
					}
					sumi += (int32_t)sc[g * 2] * t0 + (int32_t)sc[g * 2 + 1] * t1;
				}
				acc += xm[b].d * (k3ai_fp16_to_fp32(w_row[b].d) * (float)sumi -
						  k3ai_fp16_to_fp32(w_row[b].dmin) * (float)msum);
			}
			c->y[(size_t)m * (size_t)out_dim + n] = acc;
		}
	}
}

void k3ai_q4k_gemm_q8k(const void *w_q4k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k)
{
	if (batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4k_gemv_q8k(w_q4k, x_q8k_rows, y, out_dim, k);
		return;
	}
	q4k_gemm_ctx_t ctx = { (const k3ai_block_q4_k_t *)w_q4k, x_q8k_rows, y, batch, out_dim, k / K3AI_QK_K };
	k3ai_parallel_for(out_dim, 16, q4k_gemm_worker, &ctx);
}

/* Q6_K x Q8_K Prefill GEMM (4-token weight & 6-bit unpack reuse!) */
typedef struct {
	const k3ai_block_q6_k_t *w;
	const k3ai_block_q8_k_t *x;
	float                   *y;
	int                      batch;
	int                      out_dim;
	int                      nb;
} q6k_gemm_ctx_t;

#ifdef __riscv_vector
static void q6k_gemm_4tok_vlen256(const k3ai_block_q6_k_t *w_row,
				  const k3ai_block_q8_k_t *x0,
				  const k3ai_block_q8_k_t *x1,
				  const k3ai_block_q8_k_t *x2,
				  const k3ai_block_q8_k_t *x3,
				  int nb, float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) k3ai_prefetch_r(w_row + b + 2);
		const k3ai_block_q6_k_t *bw = w_row + b;
		const k3ai_block_q8_k_t *bx0 = x0 + b, *bx1 = x1 + b, *bx2 = x2 + b, *bx3 = x3 + b;
		float dw = k3ai_fp16_to_fp32(bw->d);

		const uint8_t *ql = bw->ql, *qh = bw->qh;
		const int8_t *sc = bw->scales;
		const int8_t *xp0 = bx0->qs, *xp1 = bx1->qs, *xp2 = bx2->qs, *xp3 = bx3->qs;
		int hfcnt = 2;
		int32_t res0, res1, res2, res3;

		__asm__ volatile(
			"li         t4, 32                         \n\t"
			"vsetvli    zero, t4, e32, m4, ta, ma      \n\t"
			"vmv.v.i    v0, 0                          \n\t"
			"vmv.v.i    v4, 0                          \n\t"
			"vmv.v.i    v8, 0                          \n\t"
			"vmv.v.i    v12, 0                         \n\t"

			"1:                                        \n\t"
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vle8.v     v24, 0(%[ql])                  \n\t"
			"addi       t0, %[ql], 32                  \n\t"
			"vle8.v     v25, 0(t0)                     \n\t"
			"vle8.v     v26, 0(%[qh])                  \n\t"

			/* Macro-like 4 phases: q0 (off=0), q1 (off=32), q2 (off=64), q3 (off=96) */
			/* Phase 0: q0 = ((ql[0..31]&15) | ((qh&3)<<4)) - 32 */
			"vand.vi    v27, v24, 15                   \n\t"
			"vand.vi    v28, v26, 3                    \n\t"
			"vsll.vi    v28, v28, 4                    \n\t"
			"vor.vv     v27, v27, v28                  \n\t"
			"vsub.vx    v27, v27, t4                   \n\t"
			"vle8.v     v28, 0(%[x0])                  \n\t"
			"vle8.v     v29, 0(%[x1])                  \n\t"
			"vwmul.vv   v16, v27, v28                  \n\t"
			"vwmul.vv   v18, v27, v29                  \n\t"
			"vle8.v     v28, 0(%[x2])                  \n\t"
			"vle8.v     v29, 0(%[x3])                  \n\t"
			"vwmul.vv   v20, v27, v28                  \n\t"
			"vwmul.vv   v22, v27, v29                  \n\t"
			"lb         t0, 0(%[sc])                   \n\t"
			"lb         t1, 1(%[sc])                   \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v30, t0                        \n\t"
			"vmv.v.x    v31, t1                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0,  v30, v16                  \n\t"
			"vwmacc.vv  v4,  v30, v18                  \n\t"
			"vwmacc.vv  v8,  v30, v20                  \n\t"
			"vwmacc.vv  v12, v30, v22                  \n\t"

			/* Phase 1: q1 = ((ql[32..63]&15) | (((qh>>2)&3)<<4)) - 32 */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vand.vi    v27, v25, 15                   \n\t"
			"vsrl.vi    v28, v26, 2                    \n\t"
			"vand.vi    v28, v28, 3                    \n\t"
			"vsll.vi    v28, v28, 4                    \n\t"
			"vor.vv     v27, v27, v28                  \n\t"
			"vsub.vx    v27, v27, t4                   \n\t"
			"addi       t2, %[x0], 32                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x1], 32                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v16, v27, v28                  \n\t"
			"vwmul.vv   v18, v27, v29                  \n\t"
			"addi       t2, %[x2], 32                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x3], 32                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v20, v27, v28                  \n\t"
			"vwmul.vv   v22, v27, v29                  \n\t"
			"lb         t0, 2(%[sc])                   \n\t"
			"lb         t1, 3(%[sc])                   \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v30, t0                        \n\t"
			"vmv.v.x    v31, t1                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0,  v30, v16                  \n\t"
			"vwmacc.vv  v4,  v30, v18                  \n\t"
			"vwmacc.vv  v8,  v30, v20                  \n\t"
			"vwmacc.vv  v12, v30, v22                  \n\t"

			/* Phase 2: q2 = ((ql[0..31]>>4) | (((qh>>4)&3)<<4)) - 32 */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vsrl.vi    v27, v24, 4                    \n\t"
			"vsrl.vi    v28, v26, 4                    \n\t"
			"vand.vi    v28, v28, 3                    \n\t"
			"vsll.vi    v28, v28, 4                    \n\t"
			"vor.vv     v27, v27, v28                  \n\t"
			"vsub.vx    v27, v27, t4                   \n\t"
			"addi       t2, %[x0], 64                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x1], 64                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v16, v27, v28                  \n\t"
			"vwmul.vv   v18, v27, v29                  \n\t"
			"addi       t2, %[x2], 64                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x3], 64                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v20, v27, v28                  \n\t"
			"vwmul.vv   v22, v27, v29                  \n\t"
			"lb         t0, 4(%[sc])                   \n\t"
			"lb         t1, 5(%[sc])                   \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v30, t0                        \n\t"
			"vmv.v.x    v31, t1                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0,  v30, v16                  \n\t"
			"vwmacc.vv  v4,  v30, v18                  \n\t"
			"vwmacc.vv  v8,  v30, v20                  \n\t"
			"vwmacc.vv  v12, v30, v22                  \n\t"

			/* Phase 3: q3 = ((ql[32..63]>>4) | ((qh>>6)<<4)) - 32 */
			"vsetvli    zero, t4, e8, m1, ta, ma       \n\t"
			"vsrl.vi    v27, v25, 4                    \n\t"
			"vsrl.vi    v28, v26, 6                    \n\t"
			"vsll.vi    v28, v28, 4                    \n\t"
			"vor.vv     v27, v27, v28                  \n\t"
			"vsub.vx    v27, v27, t4                   \n\t"
			"addi       t2, %[x0], 96                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x1], 96                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v16, v27, v28                  \n\t"
			"vwmul.vv   v18, v27, v29                  \n\t"
			"addi       t2, %[x2], 96                  \n\t"
			"vle8.v     v28, 0(t2)                     \n\t"
			"addi       t2, %[x3], 96                  \n\t"
			"vle8.v     v29, 0(t2)                     \n\t"
			"vwmul.vv   v20, v27, v28                  \n\t"
			"vwmul.vv   v22, v27, v29                  \n\t"
			"lb         t0, 6(%[sc])                   \n\t"
			"lb         t1, 7(%[sc])                   \n\t"
			"vsetivli   zero, 16, e16, m1, ta, ma      \n\t"
			"vmv.v.x    v30, t0                        \n\t"
			"vmv.v.x    v31, t1                        \n\t"
			"vsetvli    zero, t4, e16, m2, ta, ma      \n\t"
			"vwmacc.vv  v0,  v30, v16                  \n\t"
			"vwmacc.vv  v4,  v30, v18                  \n\t"
			"vwmacc.vv  v8,  v30, v20                  \n\t"
			"vwmacc.vv  v12, v30, v22                  \n\t"

			"addi       %[ql], %[ql], 64               \n\t"
			"addi       %[qh], %[qh], 32               \n\t"
			"addi       %[sc], %[sc], 8                \n\t"
			"addi       %[x0], %[x0], 128              \n\t"
			"addi       %[x1], %[x1], 128              \n\t"
			"addi       %[x2], %[x2], 128              \n\t"
			"addi       %[x3], %[x3], 128              \n\t"
			"addi       %[hf], %[hf], -1               \n\t"
			"bnez       %[hf], 1b                      \n\t"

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
			: [ql] "+r"(ql), [qh] "+r"(qh), [sc] "+r"(sc),
			  [x0] "+r"(xp0), [x1] "+r"(xp1), [x2] "+r"(xp2), [x3] "+r"(xp3),
			  [hf] "+r"(hfcnt),
			  [r0] "=r"(res0), [r1] "=r"(res1), [r2] "=r"(res2), [r3] "=r"(res3)
			:
			: "t0", "t1", "t2", "t4", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
			  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
			  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
			  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
		);

		sum0 += bx0->d * dw * (float)res0;
		sum1 += bx1->d * dw * (float)res1;
		sum2 += bx2->d * dw * (float)res2;
		sum3 += bx3->d * dw * (float)res3;
	}
	out[0] = sum0; out[1] = sum1; out[2] = sum2; out[3] = sum3;
}
static void q6k_gemm_4tok_vlen1024(const k3ai_block_q6_k_t *w_row,
				   const k3ai_block_q8_k_t *x0,
				   const k3ai_block_q8_k_t *x1,
				   const k3ai_block_q8_k_t *x2,
				   const k3ai_block_q8_k_t *x3,
				   int nb, float out[4])
{
	float sum0 = 0.0f, sum1 = 0.0f, sum2 = 0.0f, sum3 = 0.0f;

	for (int b = 0; b < nb; b++) {
		if (b + 2 < nb) k3ai_prefetch_r(w_row + b + 2);
		const k3ai_block_q6_k_t *bw = w_row + b;
		const k3ai_block_q8_k_t *bx0 = x0 + b, *bx1 = x1 + b, *bx2 = x2 + b, *bx3 = x3 + b;
		float dw = k3ai_fp16_to_fp32(bw->d);

		int32_t res0 = 0, res1 = 0, res2 = 0, res3 = 0;
		for (int hf = 0; hf < 2; hf++) {
			const uint8_t *ql = bw->ql + hf * 64;
			const uint8_t *qh = bw->qh + hf * 32;
			const int8_t  *sc = bw->scales + hf * 8;
			const int8_t  *xp0 = bx0->qs + hf * 128;
			const int8_t  *xp1 = bx1->qs + hf * 128;
			const int8_t  *xp2 = bx2->qs + hf * 128;
			const int8_t  *xp3 = bx3->qs + hf * 128;
			int32_t h0, h1, h2, h3;

			__asm__ volatile(
				"li         t4, 64                         \n\t"
				"li         t5, 48                         \n\t"
				"li         t6, 32                         \n\t"
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t"
				"vle8.v     v24, 0(%[ql])                  \n\t"
				"vsetvli    zero, t6, e8, mf2, ta, ma      \n\t"
				"vle8.v     v25, 0(%[qh])                  \n\t"

				/* Low 64 weights (q0, q1) unpacked ONCE, dotted with 4 tokens */
				"vand.vi    v26, v25, 3                    \n\t"
				"vsrl.vi    v27, v25, 2                    \n\t"
				"vand.vi    v27, v27, 3                    \n\t"
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t"
				"vslideup.vx v26, v27, t6                  \n\t"
				"vand.vi    v28, v24, 15                   \n\t"
				"vsll.vi    v26, v26, 4                    \n\t"
				"vor.vv     v28, v28, v26                  \n\t"
				"vsub.vx    v28, v28, t6                   \n\t"
				"vle8.v     v12, 0(%[x0])                  \n\t"
				"vle8.v     v13, 0(%[x1])                  \n\t"
				"vle8.v     v14, 0(%[x2])                  \n\t"
				"vle8.v     v15, 0(%[x3])                  \n\t"
				"vwmul.vv   v16, v28, v12                  \n\t"
				"vwmul.vv   v17, v28, v13                  \n\t"
				"vwmul.vv   v18, v28, v14                  \n\t"
				"vwmul.vv   v19, v28, v15                  \n\t"

				"lb         t0, 0(%[sc])                   \n\t"
				"lb         t1, 1(%[sc])                   \n\t"
				"lb         t2, 2(%[sc])                   \n\t"
				"lb         t3, 3(%[sc])                   \n\t"
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t"
				"vmv.v.x    v29, t3                        \n\t"
				"vsetvli    zero, t5, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t2                        \n\t"
				"vsetvli    zero, t6, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t1                        \n\t"
				"vsetivli   zero, 16, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t0                        \n\t"
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t"
				"vwmul.vv   v0, v29, v16                   \n\t"
				"vwmul.vv   v2, v29, v17                   \n\t"
				"vwmul.vv   v4, v29, v18                   \n\t"
				"vwmul.vv   v6, v29, v19                   \n\t"

				/* High 64 weights (q2, q3) unpacked ONCE, dotted with 4 tokens */
				"vsetvli    zero, t6, e8, mf2, ta, ma      \n\t"
				"vsrl.vi    v26, v25, 4                    \n\t"
				"vand.vi    v26, v26, 3                    \n\t"
				"vsrl.vi    v27, v25, 6                    \n\t"
				"vsetvli    zero, t4, e8, mf2, ta, ma      \n\t"
				"vslideup.vx v26, v27, t6                  \n\t"
				"vsrl.vi    v28, v24, 4                    \n\t"
				"vsll.vi    v26, v26, 4                    \n\t"
				"vor.vv     v28, v28, v26                  \n\t"
				"vsub.vx    v28, v28, t6                   \n\t"
				"addi       t0, %[x0], 64                  \n\t"
				"vle8.v     v12, 0(t0)                     \n\t"
				"addi       t0, %[x1], 64                  \n\t"
				"vle8.v     v13, 0(t0)                     \n\t"
				"addi       t0, %[x2], 64                  \n\t"
				"vle8.v     v14, 0(t0)                     \n\t"
				"addi       t0, %[x3], 64                  \n\t"
				"vle8.v     v15, 0(t0)                     \n\t"
				"vwmul.vv   v16, v28, v12                  \n\t"
				"vwmul.vv   v17, v28, v13                  \n\t"
				"vwmul.vv   v18, v28, v14                  \n\t"
				"vwmul.vv   v19, v28, v15                  \n\t"

				"lb         t0, 4(%[sc])                   \n\t"
				"lb         t1, 5(%[sc])                   \n\t"
				"lb         t2, 6(%[sc])                   \n\t"
				"lb         t3, 7(%[sc])                   \n\t"
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t"
				"vmv.v.x    v29, t3                        \n\t"
				"vsetvli    zero, t5, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t2                        \n\t"
				"vsetvli    zero, t6, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t1                        \n\t"
				"vsetivli   zero, 16, e16, m1, tu, ma      \n\t"
				"vmv.v.x    v29, t0                        \n\t"
				"vsetvli    zero, t4, e16, m1, ta, ma      \n\t"
				"vwmacc.vv  v0, v29, v16                   \n\t"
				"vwmacc.vv  v2, v29, v17                   \n\t"
				"vwmacc.vv  v4, v29, v18                   \n\t"
				"vwmacc.vv  v6, v29, v19                   \n\t"

				"vsetvli    zero, t6, e32, m1, ta, ma      \n\t"
				"vadd.vv    v0, v0, v1                     \n\t"
				"vadd.vv    v2, v2, v3                     \n\t"
				"vadd.vv    v4, v4, v5                     \n\t"
				"vadd.vv    v6, v6, v7                     \n\t"
				"vmv.v.i    v16, 0                         \n\t"
				"vredsum.vs v20, v0, v16                   \n\t"
				"vredsum.vs v21, v2, v16                   \n\t"
				"vredsum.vs v22, v4, v16                   \n\t"
				"vredsum.vs v23, v6, v16                   \n\t"
				"vmv.x.s    %[r0], v20                     \n\t"
				"vmv.x.s    %[r1], v21                     \n\t"
				"vmv.x.s    %[r2], v22                     \n\t"
				"vmv.x.s    %[r3], v23                     \n\t"
				: [r0] "=r"(h0), [r1] "=r"(h1), [r2] "=r"(h2), [r3] "=r"(h3)
				: [ql] "r"(ql), [qh] "r"(qh), [sc] "r"(sc),
				  [x0] "r"(xp0), [x1] "r"(xp1), [x2] "r"(xp2), [x3] "r"(xp3)
				: "t0", "t1", "t2", "t3", "t4", "t5", "t6", "memory",
				  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
				  "v12", "v13", "v14", "v15", "v16", "v17", "v18", "v19",
				  "v20", "v21", "v22", "v23", "v24", "v25", "v26", "v27",
				  "v28", "v29"
			);
			res0 += h0; res1 += h1; res2 += h2; res3 += h3;
		}
		sum0 += bx0->d * dw * (float)res0;
		sum1 += bx1->d * dw * (float)res1;
		sum2 += bx2->d * dw * (float)res2;
		sum3 += bx3->d * dw * (float)res3;
	}
	out[0] = sum0; out[1] = sum1; out[2] = sum2; out[3] = sum3;
}
#endif

static void q6k_gemm_worker(void *arg, int n0, int n1)
{
	const q6k_gemm_ctx_t *c = (const q6k_gemm_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;

	for (int n = n0; n < n1; n++) {
		const k3ai_block_q6_k_t *w_row = c->w + (size_t)n * (size_t)nb;
		int m = 0;
#ifdef __riscv_vector
		if (__riscv_vlenb() == 128) {
			for (; m + 4 <= batch; m += 4) {
				float tmp[4];
				q6k_gemm_4tok_vlen1024(w_row,
					c->x + (size_t)(m + 0) * (size_t)nb,
					c->x + (size_t)(m + 1) * (size_t)nb,
					c->x + (size_t)(m + 2) * (size_t)nb,
					c->x + (size_t)(m + 3) * (size_t)nb,
					nb, tmp);
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = tmp[0];
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = tmp[1];
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = tmp[2];
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = tmp[3];
			}
		} else if (__riscv_vlenb() == 32) {
			for (; m + 4 <= batch; m += 4) {
				float tmp[4];
				q6k_gemm_4tok_vlen256(w_row,
					c->x + (size_t)(m + 0) * (size_t)nb,
					c->x + (size_t)(m + 1) * (size_t)nb,
					c->x + (size_t)(m + 2) * (size_t)nb,
					c->x + (size_t)(m + 3) * (size_t)nb,
					nb, tmp);
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = tmp[0];
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = tmp[1];
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = tmp[2];
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = tmp[3];
			}
		}
#endif
		for (; m < batch; m++) {
			const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
			float acc = 0.0f;
			for (int b = 0; b < nb; b++) {
				int32_t sumi = 0;
				for (int hf = 0; hf < 2; hf++) {
					const uint8_t *ql = w_row[b].ql + hf * 64;
					const uint8_t *qh = w_row[b].qh + hf * 32;
					const int8_t  *sc = w_row[b].scales + hf * 8;
					const int8_t  *xh = xm[b].qs + hf * 128;
					for (int l = 0; l < 32; l++) {
						int is = l / 16;
						int q1 = (int)((ql[l]      & 15u) | (((qh[l] >> 0) & 3u) << 4)) - 32;
						int q2 = (int)((ql[l + 32] & 15u) | (((qh[l] >> 2) & 3u) << 4)) - 32;
						int q3 = (int)((ql[l]      >> 4)  | (((qh[l] >> 4) & 3u) << 4)) - 32;
						int q4 = (int)((ql[l + 32] >> 4)  | (((qh[l] >> 6) & 3u) << 4)) - 32;
						sumi += (int32_t)sc[is + 0] * q1 * xh[l +  0];
						sumi += (int32_t)sc[is + 2] * q2 * xh[l + 32];
						sumi += (int32_t)sc[is + 4] * q3 * xh[l + 64];
						sumi += (int32_t)sc[is + 6] * q4 * xh[l + 96];
					}
				}
				acc += xm[b].d * k3ai_fp16_to_fp32(w_row[b].d) * (float)sumi;
			}
			c->y[(size_t)m * (size_t)out_dim + n] = acc;
		}
	}
}

void k3ai_q6k_gemm_q8k(const void *w_q6k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k)
{
	if (batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q6k_gemv_q8k(w_q6k, x_q8k_rows, y, out_dim, k);
		return;
	}
	q6k_gemm_ctx_t ctx = { (const k3ai_block_q6_k_t *)w_q6k, x_q8k_rows, y, batch, out_dim, k / K3AI_QK_K };
	k3ai_parallel_for(out_dim, 16, q6k_gemm_worker, &ctx);
}

/* Q5_K, Q8_0, Q4_0 Prefill GEMM (4-token weight reuse) */
typedef struct {
	const void *w;
	const void *x;
	float      *y;
	int         batch;
	int         out_dim;
	int         nb;
} q_gemm_ctx_t;

static void q5k_gemm_worker(void *arg, int n0, int n1)
{
	const q_gemm_ctx_t *c = (const q_gemm_ctx_t *)arg;
	const k3ai_block_q5_k_t *w = (const k3ai_block_q5_k_t *)c->w;
	const k3ai_block_q8_k_t *x = (const k3ai_block_q8_k_t *)c->x;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;

	for (int n = n0; n < n1; n++) {
		const k3ai_block_q5_k_t *w_row = w + (size_t)n * (size_t)nb;
		int m = 0;
#ifdef __riscv_vector
		if (__riscv_vlenb() >= 32) {
			const size_t vl = 32;
			vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
			for (; m + 4 <= batch; m += 4) {
				float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
				const k3ai_block_q8_k_t *x0 = x + (size_t)(m + 0) * (size_t)nb;
				const k3ai_block_q8_k_t *x1 = x + (size_t)(m + 1) * (size_t)nb;
				const k3ai_block_q8_k_t *x2 = x + (size_t)(m + 2) * (size_t)nb;
				const k3ai_block_q8_k_t *x3 = x + (size_t)(m + 3) * (size_t)nb;
				for (int b = 0; b < nb; b++) {
					const k3ai_block_q5_k_t *bk = w_row + b;
					float dw = k3ai_fp16_to_fp32(bk->d), dmw = k3ai_fp16_to_fp32(bk->dmin);
					uint8_t sc[8], mn[8];
					qk_unpack_scales_mins_swar(bk->scales, sc, mn);
					int32_t ms0 = 0, ms1 = 0, ms2 = 0, ms3 = 0;
					for (int j = 0; j < 8; j++) {
						int32_t mv = mn[j];
						ms0 += mv * ((int32_t)x0[b].bsums[2*j] + x0[b].bsums[2*j+1]);
						ms1 += mv * ((int32_t)x1[b].bsums[2*j] + x1[b].bsums[2*j+1]);
						ms2 += mv * ((int32_t)x2[b].bsums[2*j] + x2[b].bsums[2*j+1]);
						ms3 += mv * ((int32_t)x3[b].bsums[2*j] + x3[b].bsums[2*j+1]);
					}
					vuint8m1_t qh = __riscv_vle8_v_u8m1(bk->qh, vl);
					vint32m4_t a0 = __riscv_vmv_v_x_i32m4(0, vl);
					vint32m4_t a1 = __riscv_vmv_v_x_i32m4(0, vl);
					vint32m4_t a2 = __riscv_vmv_v_x_i32m4(0, vl);
					vint32m4_t a3 = __riscv_vmv_v_x_i32m4(0, vl);
					uint8_t bit = 1;
					for (int g = 0; g < 4; g++) {
						vuint8m1_t q = __riscv_vle8_v_u8m1(bk->qs + g * 32, vl);
						vuint8m1_t lo = __riscv_vand_vx_u8m1(q, 0x0fu, vl);
						lo = __riscv_vadd_vx_u8m1_mu(__riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh, bit, vl), 0, vl), lo, lo, 16u, vl);
						int16_t s_lo = (int16_t)sc[g * 2];
						a0 = __riscv_vwmacc_vx_i32m4(a0, s_lo, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x0[b].qs + g * 64, vl), lo, vl), vl);
						a1 = __riscv_vwmacc_vx_i32m4(a1, s_lo, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x1[b].qs + g * 64, vl), lo, vl), vl);
						a2 = __riscv_vwmacc_vx_i32m4(a2, s_lo, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x2[b].qs + g * 64, vl), lo, vl), vl);
						a3 = __riscv_vwmacc_vx_i32m4(a3, s_lo, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x3[b].qs + g * 64, vl), lo, vl), vl);
						bit <<= 1;

						vuint8m1_t hi = __riscv_vsrl_vx_u8m1(q, 4, vl);
						hi = __riscv_vadd_vx_u8m1_mu(__riscv_vmsne_vx_u8m1_b8(__riscv_vand_vx_u8m1(qh, bit, vl), 0, vl), hi, hi, 16u, vl);
						int16_t s_hi = (int16_t)sc[g * 2 + 1];
						a0 = __riscv_vwmacc_vx_i32m4(a0, s_hi, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x0[b].qs + g * 64 + 32, vl), hi, vl), vl);
						a1 = __riscv_vwmacc_vx_i32m4(a1, s_hi, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x1[b].qs + g * 64 + 32, vl), hi, vl), vl);
						a2 = __riscv_vwmacc_vx_i32m4(a2, s_hi, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x2[b].qs + g * 64 + 32, vl), hi, vl), vl);
						a3 = __riscv_vwmacc_vx_i32m4(a3, s_hi, __riscv_vwmulsu_vv_i16m2(__riscv_vle8_v_i8m1(x3[b].qs + g * 64 + 32, vl), hi, vl), vl);
						bit <<= 1;
					}
					s0 += x0[b].d * (dw * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(a0, vzero, vl)) - dmw * (float)ms0);
					s1 += x1[b].d * (dw * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(a1, vzero, vl)) - dmw * (float)ms1);
					s2 += x2[b].d * (dw * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(a2, vzero, vl)) - dmw * (float)ms2);
					s3 += x3[b].d * (dw * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vredsum_vs_i32m4_i32m1(a3, vzero, vl)) - dmw * (float)ms3);
				}
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = s0;
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = s1;
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = s2;
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = s3;
			}
		}
#endif
		for (; m < batch; m++)
			c->y[(size_t)m * (size_t)out_dim + n] = q5k_q8k_dot_generic(w_row, x + (size_t)m * (size_t)nb, nb);
	}
}

void k3ai_q5k_gemm_q8k(const void *w_q5k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k)
{
	if (batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q5k_gemv_q8k(w_q5k, x_q8k_rows, y, out_dim, k);
		return;
	}
	q_gemm_ctx_t ctx = { w_q5k, x_q8k_rows, y, batch, out_dim, k / K3AI_QK_K };
	k3ai_parallel_for(out_dim, 16, q5k_gemm_worker, &ctx);
}

static void q8_0_gemm_worker(void *arg, int n0, int n1)
{
	const q_gemm_ctx_t *c = (const q_gemm_ctx_t *)arg;
	const k3ai_block_q8_0_t *w = (const k3ai_block_q8_0_t *)c->w;
	const k3ai_block_q8_0_t *x = (const k3ai_block_q8_0_t *)c->x;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && batch >= 8 && (n1 - n0) >= 8) {
		k3ai_q8_0_gemm_q8_0_ime2_range(w, x, c->y, batch, out_dim, nb, n0, n1);
		return;
	}
#endif

	for (int n = n0; n < n1; n++) {
		const k3ai_block_q8_0_t *w_row = w + (size_t)n * (size_t)nb;
		int m = 0;
#ifdef __riscv_vector
		if (__riscv_vlenb() >= 32) {
			const size_t vl = 32;
			vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
			for (; m + 4 <= batch; m += 4) {
				const k3ai_block_q8_0_t *x0 = x + (size_t)(m + 0) * (size_t)nb;
				const k3ai_block_q8_0_t *x1 = x + (size_t)(m + 1) * (size_t)nb;
				const k3ai_block_q8_0_t *x2 = x + (size_t)(m + 2) * (size_t)nb;
				const k3ai_block_q8_0_t *x3 = x + (size_t)(m + 3) * (size_t)nb;
				float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
				for (int b = 0; b < nb; b++) {
					vint8m1_t vw = __riscv_vle8_v_i8m1(w_row[b].qs, vl);
					float dw = k3ai_fp16_to_fp32(w_row[b].d);
					s0 += (dw * k3ai_fp16_to_fp32(x0[b].d)) * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(__riscv_vwmul_vv_i16m2(vw, __riscv_vle8_v_i8m1(x0[b].qs, vl), vl), vzero, vl));
					s1 += (dw * k3ai_fp16_to_fp32(x1[b].d)) * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(__riscv_vwmul_vv_i16m2(vw, __riscv_vle8_v_i8m1(x1[b].qs, vl), vl), vzero, vl));
					s2 += (dw * k3ai_fp16_to_fp32(x2[b].d)) * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(__riscv_vwmul_vv_i16m2(vw, __riscv_vle8_v_i8m1(x2[b].qs, vl), vl), vzero, vl));
					s3 += (dw * k3ai_fp16_to_fp32(x3[b].d)) * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m2_i32m1(__riscv_vwmul_vv_i16m2(vw, __riscv_vle8_v_i8m1(x3[b].qs, vl), vl), vzero, vl));
				}
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = s0;
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = s1;
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = s2;
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = s3;
			}
		}
#endif
		for (; m < batch; m++) {
			const k3ai_block_q8_0_t *xm = x + (size_t)m * (size_t)nb;
			float sum = 0.0f;
			for (int b = 0; b < nb; b++) {
				int32_t s = 0;
				for (int i = 0; i < 32; i++) s += (int32_t)w_row[b].qs[i] * (int32_t)xm[b].qs[i];
				sum += (k3ai_fp16_to_fp32(w_row[b].d) * k3ai_fp16_to_fp32(xm[b].d)) * (float)s;
			}
			c->y[(size_t)m * (size_t)out_dim + n] = sum;
		}
	}
}

void k3ai_q8_0_gemm_q8_0(const void *w_q8_0, const k3ai_block_q8_0_t *x_q8_0_rows,
			 float *y, int batch, int out_dim, int k)
{
	if (batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q8_0_gemv_q8_0(w_q8_0, x_q8_0_rows, y, out_dim, k);
		return;
	}
	q_gemm_ctx_t ctx = { w_q8_0, x_q8_0_rows, y, batch, out_dim, k / K3AI_QK8_0 };
	k3ai_parallel_for(out_dim, 16, q8_0_gemm_worker, &ctx);
}

static void q4_0_gemm_worker(void *arg, int n0, int n1)
{
	const q_gemm_ctx_t *c = (const q_gemm_ctx_t *)arg;
	const k3ai_block_q4_0_t *w = (const k3ai_block_q4_0_t *)c->w;
	const k3ai_block_q8_0_t *x = (const k3ai_block_q8_0_t *)c->x;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;

	for (int n = n0; n < n1; n++) {
		const k3ai_block_q4_0_t *w_row = w + (size_t)n * (size_t)nb;
		int m = 0;
#ifdef __riscv_vector
		if (__riscv_vlenb() >= 32) {
			const size_t vl = 16;
			vint32m1_t vzero = __riscv_vmv_v_x_i32m1(0, 1);
			for (; m + 4 <= batch; m += 4) {
				const k3ai_block_q8_0_t *x0 = x + (size_t)(m + 0) * (size_t)nb;
				const k3ai_block_q8_0_t *x1 = x + (size_t)(m + 1) * (size_t)nb;
				const k3ai_block_q8_0_t *x2 = x + (size_t)(m + 2) * (size_t)nb;
				const k3ai_block_q8_0_t *x3 = x + (size_t)(m + 3) * (size_t)nb;
				float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
				for (int b = 0; b < nb; b++) {
					vuint8mf2_t q = __riscv_vle8_v_u8mf2(w_row[b].qs, vl);
					vint8mf2_t ql = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vand_vx_u8mf2(q, 0x0fu, vl)), 8, vl);
					vint8mf2_t qh = __riscv_vsub_vx_i8mf2(__riscv_vreinterpret_v_u8mf2_i8mf2(__riscv_vsrl_vx_u8mf2(q, 4, vl)), 8, vl);
					float dw = k3ai_fp16_to_fp32(w_row[b].d);

					#define Q4_0_TOK_ACC(XP, SACC) do { \
						vint16m1_t pr = __riscv_vwmacc_vv_i16m1( \
							__riscv_vwmul_vv_i16m1(ql, __riscv_vle8_v_i8mf2((XP)[b].qs, vl), vl), \
							qh, __riscv_vle8_v_i8mf2((XP)[b].qs + 16, vl), vl); \
						(SACC) += (dw * k3ai_fp16_to_fp32((XP)[b].d)) * (float)__riscv_vmv_x_s_i32m1_i32(__riscv_vwredsum_vs_i16m1_i32m1(pr, vzero, vl)); \
					} while (0)

					Q4_0_TOK_ACC(x0, s0);
					Q4_0_TOK_ACC(x1, s1);
					Q4_0_TOK_ACC(x2, s2);
					Q4_0_TOK_ACC(x3, s3);

					#undef Q4_0_TOK_ACC
				}
				c->y[(size_t)(m + 0) * (size_t)out_dim + n] = s0;
				c->y[(size_t)(m + 1) * (size_t)out_dim + n] = s1;
				c->y[(size_t)(m + 2) * (size_t)out_dim + n] = s2;
				c->y[(size_t)(m + 3) * (size_t)out_dim + n] = s3;
			}
		}
#endif
		for (; m < batch; m++) {
			const k3ai_block_q8_0_t *xm = x + (size_t)m * (size_t)nb;
			float sum = 0.0f;
			for (int b = 0; b < nb; b++) {
				int32_t s = 0;
				for (int i = 0; i < 16; i++) {
					int v0 = (int)(w_row[b].qs[i] & 0x0fu) - 8;
					int v1 = (int)(w_row[b].qs[i] >> 4)    - 8;
					s += v0 * (int32_t)xm[b].qs[i] + v1 * (int32_t)xm[b].qs[i + 16];
				}
				sum += (k3ai_fp16_to_fp32(w_row[b].d) * k3ai_fp16_to_fp32(xm[b].d)) * (float)s;
			}
			c->y[(size_t)m * (size_t)out_dim + n] = sum;
		}
	}
}

void k3ai_q4_0_gemm_q8_0(const void *w_q4_0, const k3ai_block_q8_0_t *x_q8_0_rows,
			 float *y, int batch, int out_dim, int k)
{
	if (batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4_0_gemv_q8_0(w_q4_0, x_q8_0_rows, y, out_dim, k);
		return;
	}
	q_gemm_ctx_t ctx = { w_q4_0, x_q8_0_rows, y, batch, out_dim, k / K3AI_QK4_0 };
	k3ai_parallel_for(out_dim, 16, q4_0_gemm_worker, &ctx);
}
