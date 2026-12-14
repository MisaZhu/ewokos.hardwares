/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 X100 RVV 1.0 Dense GEMV & GEMM Kernels (FP32 & FP16-weight Zvfh)
 *
 * Micro-kernel design inspired by SpacemiT spine-kernel
 * (src/rvv/asm/spe_mmt4d_transb_asm.h):
 *   - GEMV: 4-row register-blocked e32m4 dot product sharing x[] loads.
 *   - GEMM: 6 x VL(e32m4) (6 x 32 on X100 VLEN=256) register-blocked FMA kernel
 *           with K-unroll x2 and L1/L2 K-blocking (KC=256), parallelized across
 *           N-strips so small-M LLM prefill (e.g. M=16..64) saturates all 8 cores.
 */

#include "k3ai_internal.h"

/* ==================== Dense FP32 GEMV ==================== */

typedef struct {
	const float *w;
	const float *x;
	const float *bias;
	float       *y;
	int          k;
} gemv_f32_ctx_t;

static void gemv_f32_worker(void *arg, int r0, int r1)
{
	const gemv_f32_ctx_t *c = (const gemv_f32_ctx_t *)arg;
	const int k = c->k;
	const float *x = c->x;
	const float *bias = c->bias;
	int r = r0;

#ifdef __riscv_vector
	size_t vlmax = __riscv_vsetvlmax_e32m4();

	/* 4-row register-blocked loop sharing x[] across 4 rows */
	for (; r + 4 <= r1; r += 4) {
		const float *w0 = c->w + (size_t)(r + 0) * (size_t)k;
		const float *w1 = c->w + (size_t)(r + 1) * (size_t)k;
		const float *w2 = c->w + (size_t)(r + 2) * (size_t)k;
		const float *w3 = c->w + (size_t)(r + 3) * (size_t)k;
		const float *xp = x;

		vfloat32m4_t a0 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a1 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a2 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a3 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);

		int rem = k;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			if (rem > (int)(vl * 2)) {
				k3ai_prefetch_r(w0 + vl * 2);
				k3ai_prefetch_r(w1 + vl * 2);
				k3ai_prefetch_r(w2 + vl * 2);
				k3ai_prefetch_r(w3 + vl * 2);
			}
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(xp, vl);
			a0 = __riscv_vfmacc_vv_f32m4_tu(a0, __riscv_vle32_v_f32m4(w0, vl), vx, vl);
			a1 = __riscv_vfmacc_vv_f32m4_tu(a1, __riscv_vle32_v_f32m4(w1, vl), vx, vl);
			a2 = __riscv_vfmacc_vv_f32m4_tu(a2, __riscv_vle32_v_f32m4(w2, vl), vx, vl);
			a3 = __riscv_vfmacc_vv_f32m4_tu(a3, __riscv_vle32_v_f32m4(w3, vl), vx, vl);
			w0 += vl; w1 += vl; w2 += vl; w3 += vl; xp += vl;
			rem -= (int)vl;
		}
		float s0 = k3ai_rvv_sum_f32m4(a0);
		float s1 = k3ai_rvv_sum_f32m4(a1);
		float s2 = k3ai_rvv_sum_f32m4(a2);
		float s3 = k3ai_rvv_sum_f32m4(a3);
		if (bias) {
			s0 += bias[r + 0]; s1 += bias[r + 1];
			s2 += bias[r + 2]; s3 += bias[r + 3];
		}
		c->y[r + 0] = s0; c->y[r + 1] = s1;
		c->y[r + 2] = s2; c->y[r + 3] = s3;
	}

	for (; r < r1; r++) {
		const float *wr = c->w + (size_t)r * (size_t)k;
		const float *xp = x;
		vfloat32m4_t a0 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int rem = k;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			a0 = __riscv_vfmacc_vv_f32m4_tu(a0, __riscv_vle32_v_f32m4(wr, vl),
							__riscv_vle32_v_f32m4(xp, vl), vl);
			wr += vl; xp += vl; rem -= (int)vl;
		}
		float s = k3ai_rvv_sum_f32m4(a0);
		c->y[r] = bias ? (s + bias[r]) : s;
	}
#else
	for (; r < r1; r++) {
		const float *wr = c->w + (size_t)r * (size_t)k;
		float acc = 0.0f;
		for (int i = 0; i < k; i++)
			acc += wr[i] * x[i];
		c->y[r] = bias ? (acc + bias[r]) : acc;
	}
#endif
}

void k3ai_gemv_f32_bias(const float *w, const float *x, const float *bias,
			float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	gemv_f32_ctx_t ctx = { w, x, bias, y, k };
	k3ai_parallel_for(m, 4, gemv_f32_worker, &ctx);
}

void k3ai_gemv_f32(const float *w, const float *x, float *y, int m, int k)
{
	k3ai_gemv_f32_bias(w, x, NULL, y, m, k);
}

/* ==================== FP16-Weight GEMV (Zvfh accelerated) ==================== */

typedef struct {
	const uint16_t *w;
	const float    *x;
	const float    *bias;
	float          *y;
	int             k;
} gemv_f16_ctx_t;

static void gemv_f16_worker(void *arg, int r0, int r1)
{
	const gemv_f16_ctx_t *c = (const gemv_f16_ctx_t *)arg;
	const int k = c->k;
	const float *x = c->x;
	const float *bias = c->bias;
	int r = r0;

#if defined(__riscv_vector) && defined(__riscv_zvfh)
	size_t vlmax = __riscv_vsetvlmax_e32m4();
	for (; r + 4 <= r1; r += 4) {
		const _Float16 *w0 = (const _Float16 *)(c->w + (size_t)(r + 0) * (size_t)k);
		const _Float16 *w1 = (const _Float16 *)(c->w + (size_t)(r + 1) * (size_t)k);
		const _Float16 *w2 = (const _Float16 *)(c->w + (size_t)(r + 2) * (size_t)k);
		const _Float16 *w3 = (const _Float16 *)(c->w + (size_t)(r + 3) * (size_t)k);
		const float *xp = x;

		vfloat32m4_t a0 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a1 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a2 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t a3 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);

		int rem = k;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			if (rem > (int)(vl * 2)) {
				k3ai_prefetch_r(w0 + vl * 2);
				k3ai_prefetch_r(w1 + vl * 2);
				k3ai_prefetch_r(w2 + vl * 2);
				k3ai_prefetch_r(w3 + vl * 2);
			}
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(xp, vl);
			a0 = __riscv_vfmacc_vv_f32m4_tu(a0, __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(w0, vl), vl), vx, vl);
			a1 = __riscv_vfmacc_vv_f32m4_tu(a1, __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(w1, vl), vl), vx, vl);
			a2 = __riscv_vfmacc_vv_f32m4_tu(a2, __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(w2, vl), vl), vx, vl);
			a3 = __riscv_vfmacc_vv_f32m4_tu(a3, __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(w3, vl), vl), vx, vl);
			w0 += vl; w1 += vl; w2 += vl; w3 += vl; xp += vl;
			rem -= (int)vl;
		}
		float s0 = k3ai_rvv_sum_f32m4(a0);
		float s1 = k3ai_rvv_sum_f32m4(a1);
		float s2 = k3ai_rvv_sum_f32m4(a2);
		float s3 = k3ai_rvv_sum_f32m4(a3);
		if (bias) {
			s0 += bias[r + 0]; s1 += bias[r + 1];
			s2 += bias[r + 2]; s3 += bias[r + 3];
		}
		c->y[r + 0] = s0; c->y[r + 1] = s1;
		c->y[r + 2] = s2; c->y[r + 3] = s3;
	}
	for (; r < r1; r++) {
		const _Float16 *wr = (const _Float16 *)(c->w + (size_t)r * (size_t)k);
		const float *xp = x;
		vfloat32m4_t a0 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int rem = k;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			a0 = __riscv_vfmacc_vv_f32m4_tu(a0,
				__riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(wr, vl), vl),
				__riscv_vle32_v_f32m4(xp, vl), vl);
			wr += vl; xp += vl; rem -= (int)vl;
		}
		float s = k3ai_rvv_sum_f32m4(a0);
		c->y[r] = bias ? (s + bias[r]) : s;
	}
#else
	for (; r < r1; r++) {
		const uint16_t *wr = c->w + (size_t)r * (size_t)k;
		float acc = 0.0f;
		for (int i = 0; i < k; i++)
			acc += k3ai_fp16_to_fp32(wr[i]) * x[i];
		c->y[r] = bias ? (acc + bias[r]) : acc;
	}
#endif
}

void k3ai_gemv_f16_f32(const uint16_t *w_f16, const float *x, const float *bias,
		       float *y, int m, int k)
{
	if (m <= 0 || k <= 0)
		return;
	gemv_f16_ctx_t ctx = { w_f16, x, bias, y, k };
	k3ai_parallel_for(m, 32, gemv_f16_worker, &ctx);
}

/* Broadcast row bias: y[r, j] += bias[j] */
void k3ai_add_bias_f32(float *y, const float *bias, int rows, int cols)
{
	if (!bias || rows <= 0 || cols <= 0)
		return;
	for (int r = 0; r < rows; r++) {
		float *yr = y + (size_t)r * (size_t)cols;
		const float *bp = bias;
		int n = cols;
#ifdef __riscv_vector
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m8((size_t)n);
			__riscv_vse32_v_f32m8(yr, __riscv_vfadd_vv_f32m8(
				__riscv_vle32_v_f32m8(yr, vl),
				__riscv_vle32_v_f32m8(bp, vl), vl), vl);
			yr += vl; bp += vl; n -= (int)vl;
		}
#else
		for (int j = 0; j < n; j++) yr[j] += bp[j];
#endif
	}
}

/* ==================== Dense FP32 GEMM (6 x e32m4 micro-kernel) ==================== */

#define K3AI_GEMM_KC 128

typedef struct {
	const float *a;
	const float *b;
	float       *c;
	int          m;
	int          n;
	int          k;
	int          accumulate;
	int          n_step;
} gemm_f32_ctx_t;

static void gemm_f32_nstrip_worker(void *arg, int t0, int t1)
{
	const gemm_f32_ctx_t *g = (const gemm_f32_ctx_t *)arg;
	const int m = g->m, n = g->n, k = g->k;
	const int n_step = g->n_step;

	for (int t = t0; t < t1; t++) {
		const int j0 = t * n_step;
		const int jb = (j0 + n_step <= n) ? n_step : (n - j0);
#ifdef __riscv_vector
		/* L1D-resident contiguous B micro-panel (eliminates power-of-2 stride L1 aliasing) */
		float b_pack[K3AI_GEMM_KC * 32] __attribute__((aligned(64)));

		if (__riscv_vlenb() == 128 && jb <= 32) {
			/* SpacemiT A100 VLEN=1024: 12 x 32 e32m1 micro-kernel (single-uop LMUL=1!) */
			const size_t vl = (size_t)jb;
			for (int k0 = 0; k0 < k; k0 += K3AI_GEMM_KC) {
				const int kb = (k0 + K3AI_GEMM_KC <= k) ? K3AI_GEMM_KC : (k - k0);
				const int load_c = (k0 > 0) || g->accumulate;
				if (m >= 6) {
					const float *bs = g->b + (size_t)k0 * (size_t)n + j0;
					float *bd = b_pack;
					for (int p = 0; p < kb; p++) {
						__riscv_vse32_v_f32m1(bd, __riscv_vle32_v_f32m1(bs, vl), vl);
						bs += n;
						bd += vl;
					}
				}
				const float *bbase = (m >= 6) ? b_pack : (g->b + (size_t)k0 * (size_t)n + j0);
				const size_t bstride = (m >= 6) ? vl : (size_t)n;
				int i = 0;
				for (; i + 12 <= m; i += 12) {
					float *cp[12];
					vfloat32m1_t c0, c1, c2, c3, c4, c5, c6, c7, c8, c9, c10, c11;
					for (int r = 0; r < 12; r++)
						cp[r] = g->c + (size_t)(i + r) * (size_t)n + j0;
					if (load_c) {
						c0  = __riscv_vle32_v_f32m1(cp[0],  vl); c1  = __riscv_vle32_v_f32m1(cp[1],  vl);
						c2  = __riscv_vle32_v_f32m1(cp[2],  vl); c3  = __riscv_vle32_v_f32m1(cp[3],  vl);
						c4  = __riscv_vle32_v_f32m1(cp[4],  vl); c5  = __riscv_vle32_v_f32m1(cp[5],  vl);
						c6  = __riscv_vle32_v_f32m1(cp[6],  vl); c7  = __riscv_vle32_v_f32m1(cp[7],  vl);
						c8  = __riscv_vle32_v_f32m1(cp[8],  vl); c9  = __riscv_vle32_v_f32m1(cp[9],  vl);
						c10 = __riscv_vle32_v_f32m1(cp[10], vl); c11 = __riscv_vle32_v_f32m1(cp[11], vl);
					} else {
						c0  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c1  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c2  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c3  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c4  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c5  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c6  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c7  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c8  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c9  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c10 = __riscv_vfmv_v_f_f32m1(0.0f, vl); c11 = __riscv_vfmv_v_f_f32m1(0.0f, vl);
					}
					const float *a0  = g->a + (size_t)(i +  0) * (size_t)k + k0;
					const float *a1  = g->a + (size_t)(i +  1) * (size_t)k + k0;
					const float *a2  = g->a + (size_t)(i +  2) * (size_t)k + k0;
					const float *a3  = g->a + (size_t)(i +  3) * (size_t)k + k0;
					const float *a4  = g->a + (size_t)(i +  4) * (size_t)k + k0;
					const float *a5  = g->a + (size_t)(i +  5) * (size_t)k + k0;
					const float *a6  = g->a + (size_t)(i +  6) * (size_t)k + k0;
					const float *a7  = g->a + (size_t)(i +  7) * (size_t)k + k0;
					const float *a8  = g->a + (size_t)(i +  8) * (size_t)k + k0;
					const float *a9  = g->a + (size_t)(i +  9) * (size_t)k + k0;
					const float *a10 = g->a + (size_t)(i + 10) * (size_t)k + k0;
					const float *a11 = g->a + (size_t)(i + 11) * (size_t)k + k0;
					const float *bp = bbase;
					int p = 0;
					for (; p + 2 <= kb; p += 2) {
						vfloat32m1_t vb0 = __riscv_vle32_v_f32m1(bp, vl);
						vfloat32m1_t vb1 = __riscv_vle32_v_f32m1(bp + bstride, vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p],  vb0, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p],  vb0, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p],  vb0, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p],  vb0, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p],  vb0, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p],  vb0, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p],  vb0, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p],  vb0, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p],  vb0, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p],  vb0, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p], vb0, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p], vb0, vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p + 1],  vb1, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p + 1],  vb1, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p + 1],  vb1, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p + 1],  vb1, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p + 1],  vb1, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p + 1],  vb1, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p + 1],  vb1, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p + 1],  vb1, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p + 1],  vb1, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p + 1],  vb1, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p + 1], vb1, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p + 1], vb1, vl);
						bp += 2 * bstride;
					}
					for (; p < kb; p++) {
						vfloat32m1_t vb0 = __riscv_vle32_v_f32m1(bp, vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p],  vb0, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p],  vb0, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p],  vb0, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p],  vb0, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p],  vb0, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p],  vb0, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p],  vb0, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p],  vb0, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p],  vb0, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p],  vb0, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p], vb0, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p], vb0, vl);
						bp += bstride;
					}
					__riscv_vse32_v_f32m1(cp[0],  c0,  vl); __riscv_vse32_v_f32m1(cp[1],  c1,  vl);
					__riscv_vse32_v_f32m1(cp[2],  c2,  vl); __riscv_vse32_v_f32m1(cp[3],  c3,  vl);
					__riscv_vse32_v_f32m1(cp[4],  c4,  vl); __riscv_vse32_v_f32m1(cp[5],  c5,  vl);
					__riscv_vse32_v_f32m1(cp[6],  c6,  vl); __riscv_vse32_v_f32m1(cp[7],  c7,  vl);
					__riscv_vse32_v_f32m1(cp[8],  c8,  vl); __riscv_vse32_v_f32m1(cp[9],  c9,  vl);
					__riscv_vse32_v_f32m1(cp[10], c10, vl); __riscv_vse32_v_f32m1(cp[11], c11, vl);
				}
				for (; i < m; i++) {
					float *cp = g->c + (size_t)i * (size_t)n + j0;
					vfloat32m1_t c0 = load_c ? __riscv_vle32_v_f32m1(cp, vl)
								 : __riscv_vfmv_v_f_f32m1(0.0f, vl);
					const float *ap = g->a + (size_t)i * (size_t)k + k0;
					const float *bp = bbase;
					for (int p = 0; p < kb; p++) {
						c0 = __riscv_vfmacc_vf_f32m1(c0, ap[p], __riscv_vle32_v_f32m1(bp, vl), vl);
						bp += bstride;
					}
					__riscv_vse32_v_f32m1(cp, c0, vl);
				}
			}
			continue;
		}

		const size_t vl = __riscv_vsetvl_e32m4((size_t)jb);

		for (int k0 = 0; k0 < k; k0 += K3AI_GEMM_KC) {
			const int kb = (k0 + K3AI_GEMM_KC <= k) ? K3AI_GEMM_KC : (k - k0);
			const int load_c = (k0 > 0) || g->accumulate;

			/* Pack B[k0..k0+kb, j0..j0+vl] contiguously into L1D */
			if (vl <= 32 && m >= 6) {
				const float *bs = g->b + (size_t)k0 * (size_t)n + j0;
				float *bd = b_pack;
				for (int p = 0; p < kb; p++) {
					__riscv_vse32_v_f32m4(bd, __riscv_vle32_v_f32m4(bs, vl), vl);
					bs += n;
					bd += vl;
				}
			}

			int i = 0;

			/* 6 x VL(e32m4) micro-kernel: 24 acc regs + 8 B regs = 32 regs, zero spill */
			for (; i + 6 <= m; i += 6) {
				float *c0p = g->c + (size_t)(i + 0) * (size_t)n + j0;
				float *c1p = g->c + (size_t)(i + 1) * (size_t)n + j0;
				float *c2p = g->c + (size_t)(i + 2) * (size_t)n + j0;
				float *c3p = g->c + (size_t)(i + 3) * (size_t)n + j0;
				float *c4p = g->c + (size_t)(i + 4) * (size_t)n + j0;
				float *c5p = g->c + (size_t)(i + 5) * (size_t)n + j0;

				vfloat32m4_t c0, c1, c2, c3, c4, c5;
				if (load_c) {
					c0 = __riscv_vle32_v_f32m4(c0p, vl);
					c1 = __riscv_vle32_v_f32m4(c1p, vl);
					c2 = __riscv_vle32_v_f32m4(c2p, vl);
					c3 = __riscv_vle32_v_f32m4(c3p, vl);
					c4 = __riscv_vle32_v_f32m4(c4p, vl);
					c5 = __riscv_vle32_v_f32m4(c5p, vl);
				} else {
					c0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c2 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c3 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c4 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c5 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
				}

				const float *a0 = g->a + (size_t)(i + 0) * (size_t)k + k0;
				const float *a1 = g->a + (size_t)(i + 1) * (size_t)k + k0;
				const float *a2 = g->a + (size_t)(i + 2) * (size_t)k + k0;
				const float *a3 = g->a + (size_t)(i + 3) * (size_t)k + k0;
				const float *a4 = g->a + (size_t)(i + 4) * (size_t)k + k0;
				const float *a5 = g->a + (size_t)(i + 5) * (size_t)k + k0;
				const float *bp = (vl <= 32) ? b_pack : (g->b + (size_t)k0 * (size_t)n + j0);
				const size_t bstride = (vl <= 32) ? vl : (size_t)n;

				int p = 0;
				for (; p + 2 <= kb; p += 2) {
					vfloat32m4_t vb0 = __riscv_vle32_v_f32m4(bp, vl);
					vfloat32m4_t vb1 = __riscv_vle32_v_f32m4(bp + bstride, vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p], vb0, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p], vb0, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p], vb0, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p], vb0, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p], vb0, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p], vb0, vl);

					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p + 1], vb1, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p + 1], vb1, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p + 1], vb1, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p + 1], vb1, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p + 1], vb1, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p + 1], vb1, vl);
					bp += 2 * bstride;
				}
				for (; p < kb; p++) {
					vfloat32m4_t vb0 = __riscv_vle32_v_f32m4(bp, vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p], vb0, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p], vb0, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p], vb0, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p], vb0, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p], vb0, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p], vb0, vl);
					bp += bstride;
				}

				__riscv_vse32_v_f32m4(c0p, c0, vl);
				__riscv_vse32_v_f32m4(c1p, c1, vl);
				__riscv_vse32_v_f32m4(c2p, c2, vl);
				__riscv_vse32_v_f32m4(c3p, c3, vl);
				__riscv_vse32_v_f32m4(c4p, c4, vl);
				__riscv_vse32_v_f32m4(c5p, c5, vl);
			}

			/* Tail rows (< 6) */
			for (; i < m; i++) {
				float *cp = g->c + (size_t)i * (size_t)n + j0;
				vfloat32m4_t c0 = load_c ? __riscv_vle32_v_f32m4(cp, vl)
							 : __riscv_vfmv_v_f_f32m4(0.0f, vl);
				const float *ap = g->a + (size_t)i * (size_t)k + k0;
				const float *bp = g->b + (size_t)k0 * (size_t)n + j0;
				for (int p = 0; p < kb; p++) {
					c0 = __riscv_vfmacc_vf_f32m4(c0, ap[p], __riscv_vle32_v_f32m4(bp, vl), vl);
					bp += n;
				}
				__riscv_vse32_v_f32m4(cp, c0, vl);
			}
		}
#else
		for (int i = 0; i < m; i++) {
			float *cp = g->c + (size_t)i * (size_t)n + j0;
			if (!g->accumulate)
				for (int j = 0; j < jb; j++) cp[j] = 0.0f;
			const float *ap = g->a + (size_t)i * (size_t)k;
			for (int p = 0; p < k; p++) {
				float av = ap[p];
				const float *bp = g->b + (size_t)p * (size_t)n + j0;
				for (int j = 0; j < jb; j++)
					cp[j] += av * bp[j];
			}
		}
#endif
	}
}

void k3ai_gemm_f32(const float *a, const float *b, float *c,
		   int m, int n, int k, int accumulate)
{
	if (m <= 0 || n <= 0 || k <= 0)
		return;
	/* Fixed 32-col strips match e32m4 on X100 (VLEN=256) and e32m1 on A100 (VLEN=1024),
	 * ensuring 16 strips for N=512 across all 8 cores without starving any hart. */
	const int n_step = 32;
	int n_tiles = (n + n_step - 1) / n_step;
	gemm_f32_ctx_t ctx = { a, b, c, m, n, k, accumulate, n_step };
	k3ai_parallel_for(n_tiles, 1, gemm_f32_nstrip_worker, &ctx);
}

/* ==================== Mixed FP32 x FP16 GEMM (Zvfh accelerated) ==================== */

typedef struct {
	const float    *a;
	const uint16_t *b;
	float          *c;
	int             m;
	int             n;
	int             k;
	int             accumulate;
	int             n_step;
} gemm_f16_ctx_t;

static void gemm_f32_f16_nstrip_worker(void *arg, int t0, int t1)
{
	const gemm_f16_ctx_t *g = (const gemm_f16_ctx_t *)arg;
	const int m = g->m, n = g->n, k = g->k;
	const int n_step = g->n_step;

	for (int t = t0; t < t1; t++) {
		const int j0 = t * n_step;
		const int jb = (j0 + n_step <= n) ? n_step : (n - j0);
#if defined(__riscv_vector) && defined(__riscv_zvfh)
		if (__riscv_vlenb() == 128 && jb <= 32) {
			/* SpacemiT A100 VLEN=1024: 12 x 32 e16mf2->e32m1 Zvfh micro-kernel */
			const size_t vl = (size_t)jb;
			for (int k0 = 0; k0 < k; k0 += K3AI_GEMM_KC) {
				const int kb = (k0 + K3AI_GEMM_KC <= k) ? K3AI_GEMM_KC : (k - k0);
				const int load_c = (k0 > 0) || g->accumulate;
				int i = 0;
				for (; i + 12 <= m; i += 12) {
					float *cp[12];
					vfloat32m1_t c0, c1, c2, c3, c4, c5, c6, c7, c8, c9, c10, c11;
					for (int r = 0; r < 12; r++)
						cp[r] = g->c + (size_t)(i + r) * (size_t)n + j0;
					if (load_c) {
						c0  = __riscv_vle32_v_f32m1(cp[0],  vl); c1  = __riscv_vle32_v_f32m1(cp[1],  vl);
						c2  = __riscv_vle32_v_f32m1(cp[2],  vl); c3  = __riscv_vle32_v_f32m1(cp[3],  vl);
						c4  = __riscv_vle32_v_f32m1(cp[4],  vl); c5  = __riscv_vle32_v_f32m1(cp[5],  vl);
						c6  = __riscv_vle32_v_f32m1(cp[6],  vl); c7  = __riscv_vle32_v_f32m1(cp[7],  vl);
						c8  = __riscv_vle32_v_f32m1(cp[8],  vl); c9  = __riscv_vle32_v_f32m1(cp[9],  vl);
						c10 = __riscv_vle32_v_f32m1(cp[10], vl); c11 = __riscv_vle32_v_f32m1(cp[11], vl);
					} else {
						c0  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c1  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c2  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c3  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c4  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c5  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c6  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c7  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c8  = __riscv_vfmv_v_f_f32m1(0.0f, vl); c9  = __riscv_vfmv_v_f_f32m1(0.0f, vl);
						c10 = __riscv_vfmv_v_f_f32m1(0.0f, vl); c11 = __riscv_vfmv_v_f_f32m1(0.0f, vl);
					}
					const float *a0  = g->a + (size_t)(i +  0) * (size_t)k + k0;
					const float *a1  = g->a + (size_t)(i +  1) * (size_t)k + k0;
					const float *a2  = g->a + (size_t)(i +  2) * (size_t)k + k0;
					const float *a3  = g->a + (size_t)(i +  3) * (size_t)k + k0;
					const float *a4  = g->a + (size_t)(i +  4) * (size_t)k + k0;
					const float *a5  = g->a + (size_t)(i +  5) * (size_t)k + k0;
					const float *a6  = g->a + (size_t)(i +  6) * (size_t)k + k0;
					const float *a7  = g->a + (size_t)(i +  7) * (size_t)k + k0;
					const float *a8  = g->a + (size_t)(i +  8) * (size_t)k + k0;
					const float *a9  = g->a + (size_t)(i +  9) * (size_t)k + k0;
					const float *a10 = g->a + (size_t)(i + 10) * (size_t)k + k0;
					const float *a11 = g->a + (size_t)(i + 11) * (size_t)k + k0;
					const _Float16 *bp = (const _Float16 *)(g->b + (size_t)k0 * (size_t)n + j0);
					int p = 0;
					for (; p + 2 <= kb; p += 2) {
						vfloat32m1_t vb0 = __riscv_vfwcvt_f_f_v_f32m1(__riscv_vle16_v_f16mf2(bp, vl), vl);
						vfloat32m1_t vb1 = __riscv_vfwcvt_f_f_v_f32m1(__riscv_vle16_v_f16mf2(bp + n, vl), vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p],  vb0, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p],  vb0, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p],  vb0, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p],  vb0, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p],  vb0, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p],  vb0, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p],  vb0, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p],  vb0, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p],  vb0, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p],  vb0, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p], vb0, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p], vb0, vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p + 1],  vb1, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p + 1],  vb1, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p + 1],  vb1, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p + 1],  vb1, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p + 1],  vb1, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p + 1],  vb1, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p + 1],  vb1, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p + 1],  vb1, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p + 1],  vb1, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p + 1],  vb1, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p + 1], vb1, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p + 1], vb1, vl);
						bp += (size_t)2 * (size_t)n;
					}
					for (; p < kb; p++) {
						vfloat32m1_t vb = __riscv_vfwcvt_f_f_v_f32m1(__riscv_vle16_v_f16mf2(bp, vl), vl);
						c0  = __riscv_vfmacc_vf_f32m1(c0,  a0[p],  vb, vl);
						c1  = __riscv_vfmacc_vf_f32m1(c1,  a1[p],  vb, vl);
						c2  = __riscv_vfmacc_vf_f32m1(c2,  a2[p],  vb, vl);
						c3  = __riscv_vfmacc_vf_f32m1(c3,  a3[p],  vb, vl);
						c4  = __riscv_vfmacc_vf_f32m1(c4,  a4[p],  vb, vl);
						c5  = __riscv_vfmacc_vf_f32m1(c5,  a5[p],  vb, vl);
						c6  = __riscv_vfmacc_vf_f32m1(c6,  a6[p],  vb, vl);
						c7  = __riscv_vfmacc_vf_f32m1(c7,  a7[p],  vb, vl);
						c8  = __riscv_vfmacc_vf_f32m1(c8,  a8[p],  vb, vl);
						c9  = __riscv_vfmacc_vf_f32m1(c9,  a9[p],  vb, vl);
						c10 = __riscv_vfmacc_vf_f32m1(c10, a10[p], vb, vl);
						c11 = __riscv_vfmacc_vf_f32m1(c11, a11[p], vb, vl);
						bp += n;
					}
					__riscv_vse32_v_f32m1(cp[0],  c0,  vl); __riscv_vse32_v_f32m1(cp[1],  c1,  vl);
					__riscv_vse32_v_f32m1(cp[2],  c2,  vl); __riscv_vse32_v_f32m1(cp[3],  c3,  vl);
					__riscv_vse32_v_f32m1(cp[4],  c4,  vl); __riscv_vse32_v_f32m1(cp[5],  c5,  vl);
					__riscv_vse32_v_f32m1(cp[6],  c6,  vl); __riscv_vse32_v_f32m1(cp[7],  c7,  vl);
					__riscv_vse32_v_f32m1(cp[8],  c8,  vl); __riscv_vse32_v_f32m1(cp[9],  c9,  vl);
					__riscv_vse32_v_f32m1(cp[10], c10, vl); __riscv_vse32_v_f32m1(cp[11], c11, vl);
				}
				for (; i < m; i++) {
					float *cp = g->c + (size_t)i * (size_t)n + j0;
					vfloat32m1_t c0 = load_c ? __riscv_vle32_v_f32m1(cp, vl)
								 : __riscv_vfmv_v_f_f32m1(0.0f, vl);
					const float *ap = g->a + (size_t)i * (size_t)k + k0;
					const _Float16 *bp = (const _Float16 *)(g->b + (size_t)k0 * (size_t)n + j0);
					for (int p = 0; p < kb; p++) {
						vfloat32m1_t vb = __riscv_vfwcvt_f_f_v_f32m1(__riscv_vle16_v_f16mf2(bp, vl), vl);
						c0 = __riscv_vfmacc_vf_f32m1(c0, ap[p], vb, vl);
						bp += n;
					}
					__riscv_vse32_v_f32m1(cp, c0, vl);
				}
			}
			continue;
		}
		const size_t vl = __riscv_vsetvl_e32m4((size_t)jb);

		for (int k0 = 0; k0 < k; k0 += K3AI_GEMM_KC) {
			const int kb = (k0 + K3AI_GEMM_KC <= k) ? K3AI_GEMM_KC : (k - k0);
			const int load_c = (k0 > 0) || g->accumulate;
			int i = 0;

			for (; i + 6 <= m; i += 6) {
				float *c0p = g->c + (size_t)(i + 0) * (size_t)n + j0;
				float *c1p = g->c + (size_t)(i + 1) * (size_t)n + j0;
				float *c2p = g->c + (size_t)(i + 2) * (size_t)n + j0;
				float *c3p = g->c + (size_t)(i + 3) * (size_t)n + j0;
				float *c4p = g->c + (size_t)(i + 4) * (size_t)n + j0;
				float *c5p = g->c + (size_t)(i + 5) * (size_t)n + j0;

				vfloat32m4_t c0, c1, c2, c3, c4, c5;
				if (load_c) {
					c0 = __riscv_vle32_v_f32m4(c0p, vl);
					c1 = __riscv_vle32_v_f32m4(c1p, vl);
					c2 = __riscv_vle32_v_f32m4(c2p, vl);
					c3 = __riscv_vle32_v_f32m4(c3p, vl);
					c4 = __riscv_vle32_v_f32m4(c4p, vl);
					c5 = __riscv_vle32_v_f32m4(c5p, vl);
				} else {
					c0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c2 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c3 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c4 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
					c5 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
				}

				const float *a0 = g->a + (size_t)(i + 0) * (size_t)k + k0;
				const float *a1 = g->a + (size_t)(i + 1) * (size_t)k + k0;
				const float *a2 = g->a + (size_t)(i + 2) * (size_t)k + k0;
				const float *a3 = g->a + (size_t)(i + 3) * (size_t)k + k0;
				const float *a4 = g->a + (size_t)(i + 4) * (size_t)k + k0;
				const float *a5 = g->a + (size_t)(i + 5) * (size_t)k + k0;
				const _Float16 *bp = (const _Float16 *)(g->b + (size_t)k0 * (size_t)n + j0);

				int p = 0;
				for (; p + 2 <= kb; p += 2) {
					vfloat32m4_t vb0 = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp, vl), vl);
					vfloat32m4_t vb1 = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp + n, vl), vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p], vb0, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p], vb0, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p], vb0, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p], vb0, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p], vb0, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p], vb0, vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p + 1], vb1, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p + 1], vb1, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p + 1], vb1, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p + 1], vb1, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p + 1], vb1, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p + 1], vb1, vl);
					bp += (size_t)2 * (size_t)n;
				}
				for (; p < kb; p++) {
					vfloat32m4_t vb = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp, vl), vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, a0[p], vb, vl);
					c1 = __riscv_vfmacc_vf_f32m4(c1, a1[p], vb, vl);
					c2 = __riscv_vfmacc_vf_f32m4(c2, a2[p], vb, vl);
					c3 = __riscv_vfmacc_vf_f32m4(c3, a3[p], vb, vl);
					c4 = __riscv_vfmacc_vf_f32m4(c4, a4[p], vb, vl);
					c5 = __riscv_vfmacc_vf_f32m4(c5, a5[p], vb, vl);
					bp += n;
				}

				__riscv_vse32_v_f32m4(c0p, c0, vl);
				__riscv_vse32_v_f32m4(c1p, c1, vl);
				__riscv_vse32_v_f32m4(c2p, c2, vl);
				__riscv_vse32_v_f32m4(c3p, c3, vl);
				__riscv_vse32_v_f32m4(c4p, c4, vl);
				__riscv_vse32_v_f32m4(c5p, c5, vl);
			}

			for (; i < m; i++) {
				float *cp = g->c + (size_t)i * (size_t)n + j0;
				vfloat32m4_t c0 = load_c ? __riscv_vle32_v_f32m4(cp, vl)
							 : __riscv_vfmv_v_f_f32m4(0.0f, vl);
				const float *ap = g->a + (size_t)i * (size_t)k + k0;
				const _Float16 *bp = (const _Float16 *)(g->b + (size_t)k0 * (size_t)n + j0);
				for (int p = 0; p < kb; p++) {
					vfloat32m4_t vb = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp, vl), vl);
					c0 = __riscv_vfmacc_vf_f32m4(c0, ap[p], vb, vl);
					bp += n;
				}
				__riscv_vse32_v_f32m4(cp, c0, vl);
			}
		}
#else
		for (int i = 0; i < m; i++) {
			float *cp = g->c + (size_t)i * (size_t)n + j0;
			if (!g->accumulate)
				for (int j = 0; j < jb; j++) cp[j] = 0.0f;
			const float *ap = g->a + (size_t)i * (size_t)k;
			for (int p = 0; p < k; p++) {
				float av = ap[p];
				const uint16_t *bp = g->b + (size_t)p * (size_t)n + j0;
				for (int j = 0; j < jb; j++)
					cp[j] += av * k3ai_fp16_to_fp32(bp[j]);
			}
		}
#endif
	}
}

void k3ai_gemm_f32_f16(const float *a, const uint16_t *b_f16, float *c,
		       int m, int n, int k, int accumulate)
{
	if (m <= 0 || n <= 0 || k <= 0)
		return;
	const int n_step = 32;
	int n_tiles = (n + n_step - 1) / n_step;
	gemm_f16_ctx_t ctx = { a, b_f16, c, m, n, k, accumulate, n_step };
	k3ai_parallel_for(n_tiles, 1, gemm_f32_f16_nstrip_worker, &ctx);
}
