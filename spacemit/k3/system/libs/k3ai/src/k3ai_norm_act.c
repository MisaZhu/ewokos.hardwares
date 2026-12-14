/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 X100 RVV 1.0 Normalization, Activation, Softmax & Elementwise Ops.
 * Adapted from SpacemiT spine-kernel RVV idioms (spe_layernorm_inner_kernel.h,
 * spe_unary_inner_kernel.h, spe_softmax_cn_inner_kernel.h) with full FP32
 * precision refinements for LLM inference.
 */

#include "k3ai_internal.h"
#include "k3ai_ime2.h"

static k3ai_exec_t g_k3ai_exec = { NULL, NULL };

void k3ai_set_executor(const k3ai_exec_t *exec)
{
	if (exec && exec->parallel_for) {
		g_k3ai_exec = *exec;
	} else {
		g_k3ai_exec.parallel_for = NULL;
		g_k3ai_exec.pool_ctx = NULL;
	}
}

const k3ai_exec_t *k3ai_get_executor(void)
{
	return &g_k3ai_exec;
}

void k3ai_parallel_for(int total, int grain, k3ai_task_fn fn, void *ctx)
{
	if (total <= 0)
		return;
	if (g_k3ai_exec.parallel_for) {
		g_k3ai_exec.parallel_for(total, grain, fn, ctx, g_k3ai_exec.pool_ctx);
	} else {
		fn(ctx, 0, total);
	}
}

/* ==================== RMSNorm & Fused Add + RMSNorm ==================== */

typedef struct {
	const float *x;
	const float *gamma;
	float       *y;
	int          cols;
	float        eps;
} rmsnorm_ctx_t;

static void rmsnorm_rows_worker(void *arg, int r0, int r1)
{
	const rmsnorm_ctx_t *c = (const rmsnorm_ctx_t *)arg;
	const float *gamma = c->gamma;
	const int cols = c->cols;
	const float eps = c->eps;
	const double inv_cols = 1.0 / (double)cols;

	for (int r = r0; r < r1; r++) {
		const float *xr = c->x + (size_t)r * (size_t)cols;
		float *yr = c->y + (size_t)r * (size_t)cols;
#ifdef __riscv_vector
		/* Pass 1: sum of squares in e32m4 (spine-kernel layernorm idiom) */
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vacc = __riscv_vfmacc_vv_f32m4_tu(vacc, vx, vx, vl);
			p += vl;
			n -= (int)vl;
		}
		float ss = k3ai_rvv_sum_f32m4(vacc);
		float inv = (float)(1.0 / k3ai_sqrt_f64((double)ss * inv_cols + (double)eps));

		/* Pass 2: y = (x * inv) * gamma */
		n = cols;
		p = xr;
		const float *gp = gamma;
		float *yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vfloat32m4_t vg = __riscv_vle32_v_f32m4(gp, vl);
			vfloat32m4_t vy = __riscv_vfmul_vv_f32m4(
				__riscv_vfmul_vf_f32m4(vx, inv, vl), vg, vl);
			__riscv_vse32_v_f32m4(yp, vy, vl);
			p += vl;
			gp += vl;
			yp += vl;
			n -= (int)vl;
		}
#else
		double ss = 0.0;
		for (int i = 0; i < cols; i++) {
			double v = (double)xr[i];
			ss += v * v;
		}
		float inv = (float)(1.0 / k3ai_sqrt_f64(ss * inv_cols + (double)eps));
		for (int i = 0; i < cols; i++)
			yr[i] = xr[i] * inv * gamma[i];
#endif
	}
}

void k3ai_rmsnorm_f32(const float *x, const float *gamma, float *y,
		      int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	rmsnorm_ctx_t ctx = { x, gamma, y, cols, eps };
	int grain = (cols <= 256) ? (4096 / cols) : 1;
	k3ai_parallel_for(rows, grain, rmsnorm_rows_worker, &ctx);
}

static void add_rmsnorm_1row_f32(const float *a, const float *b, float *s,
				 const float *gamma, float *y, int n, float eps)
{
	if (n <= 0)
		return;
#ifdef __riscv_vector
	/*
	 * Fused residual add + sum-of-squares + normalize.
	 * Mirrors spine-kernel _spe_skip_layernorm_f32_simplified.
	 */
	size_t vlmax = __riscv_vsetvlmax_e32m4();
	vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
	int rem = n;
	const float *pa = a;
	const float *pb = b;
	float *ps = s;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
		vfloat32m4_t va = __riscv_vle32_v_f32m4(pa, vl);
		vfloat32m4_t vb = __riscv_vle32_v_f32m4(pb, vl);
		vfloat32m4_t vs = __riscv_vfadd_vv_f32m4(va, vb, vl);
		__riscv_vse32_v_f32m4(ps, vs, vl);
		vacc = __riscv_vfmacc_vv_f32m4_tu(vacc, vs, vs, vl);
		pa += vl;
		pb += vl;
		ps += vl;
		rem -= (int)vl;
	}
	float ss = k3ai_rvv_sum_f32m4(vacc);
	float inv = (float)(1.0 / k3ai_sqrt_f64((double)ss / (double)n + (double)eps));

	rem = n;
	const float *sr = s;
	const float *gp = gamma;
	float *yp = y;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
		vfloat32m4_t vs = __riscv_vle32_v_f32m4(sr, vl);
		vfloat32m4_t vg = __riscv_vle32_v_f32m4(gp, vl);
		vfloat32m4_t vy = __riscv_vfmul_vv_f32m4(
			__riscv_vfmul_vf_f32m4(vs, inv, vl), vg, vl);
		__riscv_vse32_v_f32m4(yp, vy, vl);
		sr += vl;
		gp += vl;
		yp += vl;
		rem -= (int)vl;
	}
#else
	double ss = 0.0;
	for (int i = 0; i < n; i++) {
		float v = a[i] + b[i];
		s[i] = v;
		ss += (double)v * (double)v;
	}
	float inv = (float)(1.0 / k3ai_sqrt_f64(ss / (double)n + (double)eps));
	for (int i = 0; i < n; i++)
		y[i] = s[i] * inv * gamma[i];
#endif
}

typedef struct {
	const float *a;
	const float *b;
	float       *s;
	const float *gamma;
	float       *y;
	int          cols;
	float        eps;
} add_rmsnorm_rows_ctx_t;

static void add_rmsnorm_rows_worker(void *arg, int r0, int r1)
{
	const add_rmsnorm_rows_ctx_t *c = (const add_rmsnorm_rows_ctx_t *)arg;
	const size_t cols = (size_t)c->cols;
	for (int r = r0; r < r1; r++) {
		size_t off = (size_t)r * cols;
		add_rmsnorm_1row_f32(c->a + off, c->b + off, c->s + off,
				     c->gamma, c->y + off, c->cols, c->eps);
	}
}

void k3ai_add_rmsnorm_f32(const float *a, const float *b, float *s,
			  const float *gamma, float *y, int n, float eps)
{
	if (n <= 0)
		return;
	add_rmsnorm_rows_ctx_t ctx = { a, b, s, gamma, y, n, eps };
	k3ai_parallel_for(1, 1, add_rmsnorm_rows_worker, &ctx);
}

void k3ai_add_rmsnorm_rows_f32(const float *a, const float *b, float *s,
			       const float *gamma, float *y,
			       int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	add_rmsnorm_rows_ctx_t ctx = { a, b, s, gamma, y, cols, eps };
	k3ai_parallel_for(rows, 1, add_rmsnorm_rows_worker, &ctx);
}

/* Standard LayerNorm (ported from llama.cpp spacemit/rvv_kernels.cpp::forward_norm_f32) */
typedef struct {
	const float *x;
	const float *gamma;
	const float *beta;
	float       *y;
	int          cols;
	float        eps;
} layernorm_ctx_t;

static void layernorm_rows_worker(void *arg, int r0, int r1)
{
	const layernorm_ctx_t *c = (const layernorm_ctx_t *)arg;
	const int cols = c->cols;
	const double inv_cols = 1.0 / (double)cols;

	for (int r = r0; r < r1; r++) {
		const float *xr = c->x + (size_t)r * (size_t)cols;
		float *yr = c->y + (size_t)r * (size_t)cols;
#ifdef __riscv_vector
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t vss  = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, vx, vl);
			vss  = __riscv_vfmacc_vv_f32m4_tu(vss, vx, vx, vl);
			p += vl; n -= (int)vl;
		}
		double mean = (double)k3ai_rvv_sum_f32m4(vsum) * inv_cols;
		double var  = (double)k3ai_rvv_sum_f32m4(vss) * inv_cols - mean * mean;
		if (var < 0.0) var = 0.0;
		float fmean = (float)mean;
		float inv_std = (float)(1.0 / k3ai_sqrt_f64(var + (double)c->eps));

		n = cols;
		p = xr;
		float *yp = yr;
		const float *gp = c->gamma;
		const float *bp = c->beta;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vfloat32m4_t vy = __riscv_vfmul_vf_f32m4(
				__riscv_vfsub_vf_f32m4(vx, fmean, vl), inv_std, vl);
			if (gp) {
				vy = __riscv_vfmul_vv_f32m4(vy, __riscv_vle32_v_f32m4(gp, vl), vl);
				gp += vl;
			}
			if (bp) {
				vy = __riscv_vfadd_vv_f32m4(vy, __riscv_vle32_v_f32m4(bp, vl), vl);
				bp += vl;
			}
			__riscv_vse32_v_f32m4(yp, vy, vl);
			p += vl; yp += vl; n -= (int)vl;
		}
#else
		double sum = 0.0, ss = 0.0;
		for (int i = 0; i < cols; i++) {
			double v = (double)xr[i];
			sum += v; ss += v * v;
		}
		double mean = sum * inv_cols;
		double var = ss * inv_cols - mean * mean;
		if (var < 0.0) var = 0.0;
		float fmean = (float)mean;
		float inv_std = (float)(1.0 / k3ai_sqrt_f64(var + (double)c->eps));
		for (int i = 0; i < cols; i++) {
			float v = (xr[i] - fmean) * inv_std;
			if (c->gamma) v *= c->gamma[i];
			if (c->beta)  v += c->beta[i];
			yr[i] = v;
		}
#endif
	}
}

void k3ai_layernorm_f32(const float *x, const float *gamma, const float *beta,
			float *y, int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	layernorm_ctx_t ctx = { x, gamma, beta, y, cols, eps };
	k3ai_parallel_for(rows, 1, layernorm_rows_worker, &ctx);
}

/* Gemma-2 post-norm residual: y = res + gamma * rmsnorm(x) */
typedef struct {
	const float *x;
	const float *gamma;
	const float *res;
	float        scale;
	float       *y;
	const float *g2;
	float       *y2;
	int          cols;
	float        eps;
} rms_add_ctx_t;

static void rms_add_rows_worker(void *arg, int r0, int r1)
{
	const rms_add_ctx_t *c = (const rms_add_ctx_t *)arg;
	const int cols = c->cols;
	const double inv_cols = 1.0 / (double)cols;

	for (int r = r0; r < r1; r++) {
		size_t off = (size_t)r * (size_t)cols;
		const float *xr = c->x + off;
		const float *rr = c->res + off;
		float *yr = c->y + off;
#ifdef __riscv_vector
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vacc = __riscv_vfmacc_vv_f32m4_tu(vacc, vx, vx, vl);
			p += vl; n -= (int)vl;
		}
		float inv = (float)(1.0 / k3ai_sqrt_f64((double)k3ai_rvv_sum_f32m4(vacc) * inv_cols + (double)c->eps));

		n = cols;
		p = xr;
		const float *gp = c->gamma;
		const float *rp = rr;
		float *yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(p, vl), inv, vl);
			vfloat32m4_t vr = __riscv_vle32_v_f32m4(rp, vl);
			vfloat32m4_t vg = __riscv_vle32_v_f32m4(gp, vl);
			vfloat32m4_t vy = __riscv_vfmacc_vv_f32m4(vr, vg, vx, vl);
			__riscv_vse32_v_f32m4(yp, vy, vl);
			p += vl; gp += vl; rp += vl; yp += vl; n -= (int)vl;
		}
#else
		double ss = 0.0;
		for (int i = 0; i < cols; i++) ss += (double)xr[i] * (double)xr[i];
		float inv = (float)(1.0 / k3ai_sqrt_f64(ss * inv_cols + (double)c->eps));
		for (int i = 0; i < cols; i++)
			yr[i] = rr[i] + c->gamma[i] * xr[i] * inv;
#endif
	}
}

void k3ai_rms_add_f32(const float *x, const float *gamma, const float *res,
		      float *y, int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	rms_add_ctx_t ctx = { x, gamma, res, 1.0f, y, NULL, NULL, cols, eps };
	k3ai_parallel_for(rows, 1, rms_add_rows_worker, &ctx);
}

static void rms_add_scale_norm_worker(void *arg, int r0, int r1)
{
	const rms_add_ctx_t *c = (const rms_add_ctx_t *)arg;
	const int cols = c->cols;
	const double inv_cols = 1.0 / (double)cols;
	const float sc = c->scale;

	for (int r = r0; r < r1; r++) {
		size_t off = (size_t)r * (size_t)cols;
		const float *xr = c->x + off;
		const float *rr = c->res + off;
		float *yr = c->y + off;
		float *y2r = c->y2 + off;
#ifdef __riscv_vector
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vacc1 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vacc1 = __riscv_vfmacc_vv_f32m4_tu(vacc1, vx, vx, vl);
			p += vl; n -= (int)vl;
		}
		float inv1 = (float)(1.0 / k3ai_sqrt_f64((double)k3ai_rvv_sum_f32m4(vacc1) * inv_cols + (double)c->eps));

		vfloat32m4_t vacc2 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		n = cols;
		p = xr;
		const float *gp = c->gamma;
		const float *rp = rr;
		float *yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(p, vl), inv1, vl);
			vfloat32m4_t vw = __riscv_vfmul_vf_f32m4(
				__riscv_vfmacc_vv_f32m4(__riscv_vle32_v_f32m4(rp, vl),
							__riscv_vle32_v_f32m4(gp, vl), vx, vl), sc, vl);
			__riscv_vse32_v_f32m4(yp, vw, vl);
			vacc2 = __riscv_vfmacc_vv_f32m4_tu(vacc2, vw, vw, vl);
			p += vl; gp += vl; rp += vl; yp += vl; n -= (int)vl;
		}
		float inv2 = (float)(1.0 / k3ai_sqrt_f64((double)k3ai_rvv_sum_f32m4(vacc2) * inv_cols + (double)c->eps));

		n = cols;
		const float *ys = yr;
		const float *g2p = c->g2;
		float *y2p = y2r;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vw = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(ys, vl), inv2, vl);
			__riscv_vse32_v_f32m4(y2p, __riscv_vfmul_vv_f32m4(vw, __riscv_vle32_v_f32m4(g2p, vl), vl), vl);
			ys += vl; g2p += vl; y2p += vl; n -= (int)vl;
		}
#else
		double ss1 = 0.0, ss2 = 0.0;
		for (int i = 0; i < cols; i++) ss1 += (double)xr[i] * (double)xr[i];
		float inv1 = (float)(1.0 / k3ai_sqrt_f64(ss1 * inv_cols + (double)c->eps));
		for (int i = 0; i < cols; i++) {
			float w = (rr[i] + c->gamma[i] * xr[i] * inv1) * sc;
			yr[i] = w;
			ss2 += (double)w * (double)w;
		}
		float inv2 = (float)(1.0 / k3ai_sqrt_f64(ss2 * inv_cols + (double)c->eps));
		for (int i = 0; i < cols; i++)
			y2r[i] = c->g2[i] * yr[i] * inv2;
#endif
	}
}

void k3ai_rms_add_scale_norm_f32(const float *x, const float *gamma,
				 const float *res, float scale,
				 float *y, const float *g2, float *y2,
				 int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	rms_add_ctx_t ctx = { x, gamma, res, scale, y, g2, y2, cols, eps };
	k3ai_parallel_for(rows, 1, rms_add_scale_norm_worker, &ctx);
}

/* ==================== Activations: Exp / SiLU / SwiGLU / GELU / GeGLU ==================== */

static inline float scalar_exp_f32(float x)
{
	if (x < -85.0f) x = -85.0f;
	if (x >  85.0f) x =  85.0f;
	float z = x * 1.44269504088896341f + 12582912.0f;
	float n = z - 12582912.0f;
	float r = x + n * (-6.93145752e-1f) + n * (-1.42860677e-6f);
	float p = 0x1.694000p-10f;
	p = p * r + 0x1.125edcp-7f;
	p = p * r + 0x1.555b5ap-5f;
	p = p * r + 0x1.555450p-3f;
	p = p * r + 0x1.fffff6p-2f;
	p = p * r + 1.0f;
	union { float f; int32_t i; } u, s1, s2;
	u.f = z;
	int32_t e = u.i << 23;
	int32_t e2 = e > 0x3F800000 ? 0x3F800000 : (e < (int32_t)0xC1000000u ? (int32_t)0xC1000000u : e);
	s1.i = (e - e2) + 0x3F800000;
	s2.i = e2 + 0x3F800000;
	return (s1.f + p * (r * s1.f)) * s2.f;
}

typedef struct {
	const float *a;
	const float *b;
	float       *y;
} elem_ctx_t;

static void exp_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *x = c->a + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vx = __riscv_vle32_v_f32m4(x, vl);
		vfloat32m4_t vy = k3ai_rvv_exp_f32m4(vx, vl);
		__riscv_vse32_v_f32m4(y, vy, vl);
		x += vl;
		y += vl;
		n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++)
		y[i] = scalar_exp_f32(x[i]);
#endif
}

void k3ai_exp_f32(const float *x, float *y, int n)
{
	elem_ctx_t ctx = { x, NULL, y };
	k3ai_parallel_for(n, 2048, exp_worker, &ctx);
}

static void silu_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *x = c->a + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vx = __riscv_vle32_v_f32m4(x, vl);
		vfloat32m4_t vnx = __riscv_vfneg_v_f32m4(vx, vl);
		vfloat32m4_t ve = k3ai_rvv_exp_f32m4(vnx, vl);
		vfloat32m4_t vden = __riscv_vfadd_vf_f32m4(ve, 1.0f, vl);
		vfloat32m4_t vsig = k3ai_rvv_rcp_f32m4(vden, vl);
		vfloat32m4_t vy = __riscv_vfmul_vv_f32m4(vx, vsig, vl);
		__riscv_vse32_v_f32m4(y, vy, vl);
		x += vl;
		y += vl;
		n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) {
		float v = x[i];
		y[i] = v / (1.0f + scalar_exp_f32(-v));
	}
#endif
}

void k3ai_silu_f32(const float *x, float *y, int n)
{
	elem_ctx_t ctx = { x, NULL, y };
	k3ai_parallel_for(n, 4096, silu_worker, &ctx);
}

static void silu_mul_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *g = c->a + i0;
	const float *u = c->b + i0;
	float *h = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vg = __riscv_vle32_v_f32m4(g, vl);
		vfloat32m4_t vu = __riscv_vle32_v_f32m4(u, vl);
		vfloat32m4_t vng = __riscv_vfneg_v_f32m4(vg, vl);
		vfloat32m4_t ve = k3ai_rvv_exp_f32m4(vng, vl);
		vfloat32m4_t vden = __riscv_vfadd_vf_f32m4(ve, 1.0f, vl);
		vfloat32m4_t vsig = k3ai_rvv_rcp_f32m4(vden, vl);
		vfloat32m4_t vh = __riscv_vfmul_vv_f32m4(
			__riscv_vfmul_vv_f32m4(vg, vsig, vl), vu, vl);
		__riscv_vse32_v_f32m4(h, vh, vl);
		g += vl;
		u += vl;
		h += vl;
		n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) {
		float v = g[i];
		h[i] = (v / (1.0f + scalar_exp_f32(-v))) * u[i];
	}
#endif
}

void k3ai_silu_mul_f32(const float *g, const float *u, float *h, int n)
{
	elem_ctx_t ctx = { g, u, h };
	int grain = (n >= 4096) ? 1024 : 4096;
	k3ai_parallel_for(n, grain, silu_mul_worker, &ctx);
}

#ifdef __riscv_vector
/*
 * Rational Pade [13/6] tanh approximation from spine-kernel SpeGeluTanhConstants,
 * upgraded to e32m4 + vfrec7/NR reciprocal for 4x throughput on X100.
 */
static inline vfloat32m4_t k3ai_rvv_gelu_f32m4(vfloat32m4_t x, size_t vl)
{
	const float coef_a   = 0.044715f;
	const float sqrt_2pi = 0.79788456080286535588f;

	/* z = sqrt(2/pi) * x * (1 + 0.044715 * x^2) */
	vfloat32m4_t x2 = __riscv_vfmul_vv_f32m4(x, x, vl);
	vfloat32m4_t inner = __riscv_vfadd_vf_f32m4(
		__riscv_vfmul_vf_f32m4(x2, coef_a, vl), 1.0f, vl);
	vfloat32m4_t z = __riscv_vfmul_vf_f32m4(
		__riscv_vfmul_vv_f32m4(inner, x, vl), sqrt_2pi, vl);

	vfloat32m4_t t = k3ai_rvv_tanh_f32m4(z, vl);
	vfloat32m4_t half_x = __riscv_vfmul_vf_f32m4(x, 0.5f, vl);
	return __riscv_vfmul_vv_f32m4(half_x, __riscv_vfadd_vf_f32m4(t, 1.0f, vl), vl);
}
#endif

static void gelu_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *x = c->a + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vx = __riscv_vle32_v_f32m4(x, vl);
		vfloat32m4_t vy = k3ai_rvv_gelu_f32m4(vx, vl);
		__riscv_vse32_v_f32m4(y, vy, vl);
		x += vl;
		y += vl;
		n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) {
		float v = x[i];
		float z = 0.7978845608f * (v + 0.044715f * v * v * v);
		float e = scalar_exp_f32(-2.0f * z);
		float t = (1.0f - e) / (1.0f + e);
		y[i] = 0.5f * v * (1.0f + t);
	}
#endif
}

void k3ai_gelu_f32(const float *x, float *y, int n)
{
	elem_ctx_t ctx = { x, NULL, y };
	k3ai_parallel_for(n, 2048, gelu_worker, &ctx);
}

static void gelu_mul_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *g = c->a + i0;
	const float *u = c->b + i0;
	float *h = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vg = __riscv_vle32_v_f32m4(g, vl);
		vfloat32m4_t vu = __riscv_vle32_v_f32m4(u, vl);
		vfloat32m4_t vh = __riscv_vfmul_vv_f32m4(k3ai_rvv_gelu_f32m4(vg, vl), vu, vl);
		__riscv_vse32_v_f32m4(h, vh, vl);
		g += vl;
		u += vl;
		h += vl;
		n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) {
		float v = g[i];
		float z = 0.7978845608f * (v + 0.044715f * v * v * v);
		float e = scalar_exp_f32(-2.0f * z);
		float t = (1.0f - e) / (1.0f + e);
		h[i] = 0.5f * v * (1.0f + t) * u[i];
	}
#endif
}

void k3ai_gelu_mul_f32(const float *g, const float *u, float *h, int n)
{
	elem_ctx_t ctx = { g, u, h };
	k3ai_parallel_for(n, 2048, gelu_mul_worker, &ctx);
}

/* Gemma-2 logit soft-capping: y[i] = cap * tanh(x[i] / cap) */
typedef struct {
	const float *x;
	float       *y;
	float        cap;
	float        inv_cap;
} softcap_ctx_t;

static void softcap_worker(void *arg, int i0, int i1)
{
	const softcap_ctx_t *c = (const softcap_ctx_t *)arg;
	const float *x = c->x + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vx = __riscv_vle32_v_f32m4(x, vl);
		vfloat32m4_t vz = __riscv_vfmul_vf_f32m4(vx, c->inv_cap, vl);
		vfloat32m4_t vy = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vz, vl), c->cap, vl);
		__riscv_vse32_v_f32m4(y, vy, vl);
		x += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) {
		float z = x[i] * c->inv_cap;
		float e = scalar_exp_f32(-2.0f * z);
		y[i] = c->cap * ((1.0f - e) / (1.0f + e));
	}
#endif
}

void k3ai_softcap_f32(const float *x, float *y, int n, float cap)
{
	if (n <= 0 || cap <= 0.0f)
		return;
	softcap_ctx_t ctx = { x, y, cap, 1.0f / cap };
	k3ai_parallel_for(n, 2048, softcap_worker, &ctx);
}

/* ==================== Softmax ==================== */

typedef struct {
	const float *x;
	float       *y;
	int          cols;
} softmax_ctx_t;

static void softmax_rows_worker(void *arg, int r0, int r1)
{
	const softmax_ctx_t *c = (const softmax_ctx_t *)arg;
	const int cols = c->cols;

	for (int r = r0; r < r1; r++) {
		const float *xr = c->x + (size_t)r * (size_t)cols;
		float *yr = c->y + (size_t)r * (size_t)cols;
#ifdef __riscv_vector
		/* Pass 1: find row max */
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vmax = __riscv_vfmv_v_f_f32m4(-3.402823466e38f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vmax = __riscv_vfmax_vv_f32m4_tu(vmax, vmax, vx, vl);
			p += vl;
			n -= (int)vl;
		}
		vfloat32m1_t vneg_inf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);
		float row_max = __riscv_vfmv_f_s_f32m1_f32(
			__riscv_vfredmax_vs_f32m4_f32m1(vmax, vneg_inf, vlmax));

		/* Pass 2: exp(x - row_max) + sum */
		vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		n = cols;
		p = xr;
		float *yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
				__riscv_vfsub_vf_f32m4(vx, row_max, vl), vl);
			__riscv_vse32_v_f32m4(yp, ve, vl);
			vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, ve, vl);
			p += vl;
			yp += vl;
			n -= (int)vl;
		}
		vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
		float sum = __riscv_vfmv_f_s_f32m1_f32(
			__riscv_vfredusum_vs_f32m4_f32m1(vsum, vzero, vlmax));
		float inv_sum = 1.0f / sum;

		/* Pass 3: normalize */
		n = cols;
		yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m8((size_t)n);
			vfloat32m8_t vy = __riscv_vle32_v_f32m8(yp, vl);
			vy = __riscv_vfmul_vf_f32m8(vy, inv_sum, vl);
			__riscv_vse32_v_f32m8(yp, vy, vl);
			yp += vl;
			n -= (int)vl;
		}
#else
		float m = xr[0];
		for (int i = 1; i < cols; i++)
			if (xr[i] > m) m = xr[i];
		float sum = 0.0f;
		for (int i = 0; i < cols; i++) {
			float e = scalar_exp_f32(xr[i] - m);
			yr[i] = e;
			sum += e;
		}
		float inv = 1.0f / sum;
		for (int i = 0; i < cols; i++)
			yr[i] *= inv;
#endif
	}
}

void k3ai_softmax_f32(const float *x, float *y, int rows, int cols)
{
	if (rows <= 0 || cols <= 0)
		return;
	softmax_ctx_t ctx = { x, y, cols };
	k3ai_parallel_for(rows, 1, softmax_rows_worker, &ctx);
}

/* ==================== Streaming Elementwise & Argmax ==================== */

static void vec_add_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *a = c->a + i0;
	const float *b = c->b + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)n);
		vfloat32m8_t va = __riscv_vle32_v_f32m8(a, vl);
		vfloat32m8_t vb = __riscv_vle32_v_f32m8(b, vl);
		__riscv_vse32_v_f32m8(y, __riscv_vfadd_vv_f32m8(va, vb, vl), vl);
		a += vl; b += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) y[i] = a[i] + b[i];
#endif
}

void k3ai_vec_add_f32(const float *a, const float *b, float *y, int n)
{
	elem_ctx_t ctx = { a, b, y };
	k3ai_parallel_for(n, 16384, vec_add_worker, &ctx);
}

static void vec_mul_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *a = c->a + i0;
	const float *b = c->b + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)n);
		vfloat32m8_t va = __riscv_vle32_v_f32m8(a, vl);
		vfloat32m8_t vb = __riscv_vle32_v_f32m8(b, vl);
		__riscv_vse32_v_f32m8(y, __riscv_vfmul_vv_f32m8(va, vb, vl), vl);
		a += vl; b += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) y[i] = a[i] * b[i];
#endif
}

void k3ai_vec_mul_f32(const float *a, const float *b, float *y, int n)
{
	elem_ctx_t ctx = { a, b, y };
	k3ai_parallel_for(n, 16384, vec_mul_worker, &ctx);
}

typedef struct {
	const float *x;
	float       *y;
	float        scale;
} scale_ctx_t;

static void scale_worker(void *arg, int i0, int i1)
{
	const scale_ctx_t *c = (const scale_ctx_t *)arg;
	const float *x = c->x + i0;
	float *y = c->y + i0;
	const float s = c->scale;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)n);
		vfloat32m8_t vx = __riscv_vle32_v_f32m8(x, vl);
		__riscv_vse32_v_f32m8(y, __riscv_vfmul_vf_f32m8(vx, s, vl), vl);
		x += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++) y[i] = x[i] * s;
#endif
}

void k3ai_scale_f32(const float *x, float scale, float *y, int n)
{
	scale_ctx_t ctx = { x, y, scale };
	k3ai_parallel_for(n, 16384, scale_worker, &ctx);
}

/* Vectorized FP32 <-> FP16 cast using hardware Zvfh (for FP16 KV cache) */
void k3ai_f32_to_f16(const float *x, uint16_t *y, int n)
{
#if defined(__riscv_vector) && defined(__riscv_zvfh)
	_Float16 *dst = (_Float16 *)y;
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)n);
		vfloat32m8_t vf = __riscv_vle32_v_f32m8(x, vl);
		__riscv_vse16_v_f16m4(dst, __riscv_vfncvt_f_f_w_f16m4(vf, vl), vl);
		x += vl; dst += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++)
		y[i] = k3ai_fp32_to_fp16(x[i]);
#endif
}

void k3ai_f16_to_f32(const uint16_t *x, float *y, int n)
{
#if defined(__riscv_vector) && defined(__riscv_zvfh)
	const _Float16 *src = (const _Float16 *)x;
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)n);
		vfloat16m4_t vh = __riscv_vle16_v_f16m4(src, vl);
		__riscv_vse32_v_f32m8(y, __riscv_vfwcvt_f_f_v_f32m8(vh, vl), vl);
		src += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++)
		y[i] = k3ai_fp16_to_fp32(x[i]);
#endif
}

static int argmax_range_f32(const float *x, int n, float *best_val_out)
{
#ifdef __riscv_vector
	size_t vlmax = __riscv_vsetvlmax_e32m8();
	vfloat32m8_t vmax = __riscv_vfmv_v_f_f32m8(-3.402823466e38f, vlmax);
	int rem = n;
	const float *p = x;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)rem);
		vfloat32m8_t vx = __riscv_vle32_v_f32m8(p, vl);
		vmax = __riscv_vfmax_vv_f32m8_tu(vmax, vmax, vx, vl);
		p += vl;
		rem -= (int)vl;
	}
	vfloat32m1_t vneg_inf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);
	float max_val = __riscv_vfmv_f_s_f32m1_f32(
		__riscv_vfredmax_vs_f32m8_f32m1(vmax, vneg_inf, vlmax));
	*best_val_out = max_val;

	int idx = 0;
	rem = n;
	p = x;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m8((size_t)rem);
		vfloat32m8_t vx = __riscv_vle32_v_f32m8(p, vl);
		vbool4_t m = __riscv_vmfeq_vf_f32m8_b4(vx, max_val, vl);
		long first = __riscv_vfirst_m_b4(m, vl);
		if (first >= 0)
			return idx + (int)first;
		p += vl;
		idx += (int)vl;
		rem -= (int)vl;
	}
	return 0;
#else
	int best = 0;
	float best_v = x[0];
	for (int i = 1; i < n; i++) {
		if (x[i] > best_v) {
			best_v = x[i];
			best = i;
		}
	}
	*best_val_out = best_v;
	return best;
#endif
}

typedef struct {
	const float *x;
	int          n;
	int          n_chunks;
	int          chunk_sz;
	float        val[16];
	int          idx[16];
} argmax_ctx_t;

static void argmax_worker(void *arg, int c0, int c1)
{
	argmax_ctx_t *p = (argmax_ctx_t *)arg;
	for (int c = c0; c < c1; c++) {
		int i0 = c * p->chunk_sz;
		int i1 = i0 + p->chunk_sz;
		if (i1 > p->n)
			i1 = p->n;
		float v = -3.402823466e38f;
		int rel = (i1 > i0) ? argmax_range_f32(p->x + i0, i1 - i0, &v) : 0;
		p->val[c] = v;
		p->idx[c] = i0 + rel;
	}
}

int k3ai_argmax_f32(const float *x, int n)
{
	if (n <= 0)
		return 0;
	argmax_ctx_t ctx;
	ctx.x = x;
	ctx.n = n;
	ctx.n_chunks = (n >= 32768) ? 8 : 1;
	ctx.chunk_sz = (n + ctx.n_chunks - 1) / ctx.n_chunks;
	k3ai_parallel_for(ctx.n_chunks, 1, argmax_worker, &ctx);
	int best_i = ctx.idx[0];
	float best_v = ctx.val[0];
	for (int c = 1; c < ctx.n_chunks; c++) {
		if (ctx.val[c] > best_v) {
			best_v = ctx.val[c];
			best_i = ctx.idx[c];
		}
	}
	return best_i;
}

/* ==================== Gemma-4 rms_add_scale & Qwen3.5 SSM / GDN ==================== */

typedef struct {
	const float *x;
	const float *gamma;
	const float *res;
	float        scale;
	float       *y;
	int          cols;
	float        eps;
} rms_add_scale_ctx_t;

static void rms_add_scale_worker(void *arg, int r0, int r1)
{
	const rms_add_scale_ctx_t *c = (const rms_add_scale_ctx_t *)arg;
	const int cols = c->cols;
	const float eps = c->eps;
	const float sc = c->scale;

	for (int r = r0; r < r1; r++) {
		const float *xr = c->x + (size_t)r * (size_t)cols;
		const float *rr = c->res + (size_t)r * (size_t)cols;
		float *yr = c->y + (size_t)r * (size_t)cols;
		float ss = 0.0f;
#ifdef __riscv_vector
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int n = cols;
		const float *p = xr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vacc = __riscv_vfmacc_vv_f32m4_tu(vacc, vx, vx, vl);
			p += vl;
			n -= (int)vl;
		}
		ss = k3ai_rvv_sum_f32m4(vacc);
		float inv = k3ai_rsqrt_f32_hp(ss / (float)cols + eps);
		n = cols;
		const float *gp = c->gamma;
		const float *rp = rr;
		p = xr;
		float *yp = yr;
		while (n > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)n);
			vfloat32m4_t vx = __riscv_vle32_v_f32m4(p, vl);
			vfloat32m4_t vg = __riscv_vle32_v_f32m4(gp, vl);
			vfloat32m4_t vr = __riscv_vle32_v_f32m4(rp, vl);
			vfloat32m4_t vn = __riscv_vfmul_vf_f32m4(__riscv_vfmul_vv_f32m4(vx, vg, vl), inv, vl);
			vfloat32m4_t vy = __riscv_vfmul_vf_f32m4(__riscv_vfadd_vv_f32m4(vr, vn, vl), sc, vl);
			__riscv_vse32_v_f32m4(yp, vy, vl);
			p += vl; gp += vl; rp += vl; yp += vl; n -= (int)vl;
		}
#else
		for (int i = 0; i < cols; i++) ss += xr[i] * xr[i];
		float inv = k3ai_rsqrt_f32_hp(ss / (float)cols + eps);
		for (int i = 0; i < cols; i++)
			yr[i] = (rr[i] + c->gamma[i] * xr[i] * inv) * sc;
#endif
	}
}

void k3ai_rms_add_scale_f32(const float *x, const float *gamma,
			    const float *res, float scale,
			    float *y, int rows, int cols, float eps)
{
	if (rows <= 0 || cols <= 0)
		return;
	rms_add_scale_ctx_t ctx = { x, gamma, res, scale, y, cols, eps };
	k3ai_parallel_for(rows, 1, rms_add_scale_worker, &ctx);
}

static void sigmoid_mul_worker(void *arg, int i0, int i1)
{
	const elem_ctx_t *c = (const elem_ctx_t *)arg;
	const float *x = c->a + i0;
	const float *g = c->b + i0;
	float *y = c->y + i0;
	int n = i1 - i0;
#ifdef __riscv_vector
	while (n > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)n);
		vfloat32m4_t vx = __riscv_vle32_v_f32m4(x, vl);
		vfloat32m4_t vg = __riscv_vle32_v_f32m4(g, vl);
		vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vg, vl), vl);
		vfloat32m4_t sig = k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl), vl);
		__riscv_vse32_v_f32m4(y, __riscv_vfmul_vv_f32m4(vx, sig, vl), vl);
		x += vl; g += vl; y += vl; n -= (int)vl;
	}
#else
	for (int i = 0; i < n; i++)
		y[i] = x[i] / (1.0f + scalar_exp_f32(-g[i]));
#endif
}

void k3ai_sigmoid_mul_f32(const float *x, const float *g, float *y, int n)
{
	if (n <= 0)
		return;
	elem_ctx_t ctx = { x, g, y };
	k3ai_parallel_for(n, 2048, sigmoid_mul_worker, &ctx);
}

typedef struct {
	const float *x;
	float       *state;
	const float *w;
	float       *y;
	float       *snap;
	int          T;
	int          C;
	int          K;
} ssm_conv_ctx_t;

static void ssm_conv_silu_worker(void *arg, int c0, int c1)
{
	const ssm_conv_ctx_t *p = (const ssm_conv_ctx_t *)arg;
	const int T = p->T, C = p->C, K = p->K, km = K - 1;

#ifdef __riscv_vector
	/* Fast RVV path for K == 4 (Qwen3.5): keep w[0..3] & state[0..2] in registers
	 * across ALL T tokens via vlseg4e32/vlseg3e32/vsseg3e32, and batch SiLU 4 tokens
	 * at a time in e32m4! 100% safe when y aliases x! */
	if (K == 4) {
		float sbuf[128] __attribute__((aligned(64)));
		if (T == 1 && !p->snap && __riscv_vlenb() == 128) {
			/* Fast M=1 decode path: gather 4 x 32 = 128 channels -> ONE full e32m4 SiLU! */
			int base = c0;
			while (base < c1) {
				int blk = (base + 128 <= c1) ? 128 : (c1 - base);
				int off = 0;
				while (off < blk) {
					size_t vl = __riscv_vsetvl_e32m1((size_t)(blk - off));
					int c = base + off;
					vfloat32m1x4_t wt = __riscv_vlseg4e32_v_f32m1x4(p->w + (size_t)c * 4u, vl);
					vfloat32m1x3_t st = __riscv_vlseg3e32_v_f32m1x3(p->state + (size_t)c * 3u, vl);
					vfloat32m1_t s0 = __riscv_vget_v_f32m1x3_f32m1(st, 0);
					vfloat32m1_t s1 = __riscv_vget_v_f32m1x3_f32m1(st, 1);
					vfloat32m1_t s2 = __riscv_vget_v_f32m1x3_f32m1(st, 2);
					vfloat32m1_t vx = __riscv_vle32_v_f32m1(p->x + c, vl);
					vfloat32m1_t acc = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(
							__riscv_vfmul_vv_f32m1(s0, __riscv_vget_v_f32m1x4_f32m1(wt, 0), vl),
							s1, __riscv_vget_v_f32m1x4_f32m1(wt, 1), vl),
						s2, __riscv_vget_v_f32m1x4_f32m1(wt, 2), vl),
						vx, __riscv_vget_v_f32m1x4_f32m1(wt, 3), vl);
					__riscv_vse32_v_f32m1(sbuf + off, acc, vl);
					__riscv_vsseg3e32_v_f32m1x3(p->state + (size_t)c * 3u,
								    __riscv_vcreate_v_f32m1x3(s1, s2, vx), vl);
					off += (int)vl;
				}
				size_t vl4 = (size_t)blk;
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sbuf, vl4);
				vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vs, vl4), vl4);
				vfloat32m4_t out = __riscv_vfmul_vv_f32m4(
					vs, k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl4), vl4), vl4);
				__riscv_vse32_v_f32m4(p->y + base, out, vl4);
				base += blk;
			}
			return;
		}
		int base = c0;
		while (base < c1) {
			size_t vl = __riscv_vsetvl_e32m1((size_t)(c1 - base));
			vfloat32m1x4_t wt = __riscv_vlseg4e32_v_f32m1x4(p->w + (size_t)base * 4u, vl);
			vfloat32m1_t w0 = __riscv_vget_v_f32m1x4_f32m1(wt, 0);
			vfloat32m1_t w1 = __riscv_vget_v_f32m1x4_f32m1(wt, 1);
			vfloat32m1_t w2 = __riscv_vget_v_f32m1x4_f32m1(wt, 2);
			vfloat32m1_t w3 = __riscv_vget_v_f32m1x4_f32m1(wt, 3);

			vfloat32m1x3_t st = __riscv_vlseg3e32_v_f32m1x3(p->state + (size_t)base * 3u, vl);
			vfloat32m1_t s0 = __riscv_vget_v_f32m1x3_f32m1(st, 0);
			vfloat32m1_t s1 = __riscv_vget_v_f32m1x3_f32m1(st, 1);
			vfloat32m1_t s2 = __riscv_vget_v_f32m1x3_f32m1(st, 2);

			int t = 0;
			if (!p->snap) {
				for (; t + 4 <= T; t += 4) {
					vfloat32m1_t x0 = __riscv_vle32_v_f32m1(p->x + (size_t)(t + 0) * (size_t)C + base, vl);
					vfloat32m1_t x1 = __riscv_vle32_v_f32m1(p->x + (size_t)(t + 1) * (size_t)C + base, vl);
					vfloat32m1_t x2 = __riscv_vle32_v_f32m1(p->x + (size_t)(t + 2) * (size_t)C + base, vl);
					vfloat32m1_t x3 = __riscv_vle32_v_f32m1(p->x + (size_t)(t + 3) * (size_t)C + base, vl);

					vfloat32m1_t a0 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(s0, w0, vl), s1, w1, vl),
						s2, w2, vl), x0, w3, vl);
					vfloat32m1_t a1 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(s1, w0, vl), s2, w1, vl),
						x0, w2, vl), x1, w3, vl);
					vfloat32m1_t a2 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(s2, w0, vl), x0, w1, vl),
						x1, w2, vl), x2, w3, vl);
					vfloat32m1_t a3 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(x0, w0, vl), x1, w1, vl),
						x2, w2, vl), x3, w3, vl);
					s0 = x1; s1 = x2; s2 = x3;

					__riscv_vse32_v_f32m1(sbuf + 0 * vl, a0, vl);
					__riscv_vse32_v_f32m1(sbuf + 1 * vl, a1, vl);
					__riscv_vse32_v_f32m1(sbuf + 2 * vl, a2, vl);
					__riscv_vse32_v_f32m1(sbuf + 3 * vl, a3, vl);

					size_t vl4 = 4 * vl;
					vfloat32m4_t vs = __riscv_vle32_v_f32m4(sbuf, vl4);
					vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vs, vl4), vl4);
					vfloat32m4_t out = __riscv_vfmul_vv_f32m4(
						vs, k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl4), vl4), vl4);
					__riscv_vse32_v_f32m4(sbuf, out, vl4);

					__riscv_vse32_v_f32m1(p->y + (size_t)(t + 0) * (size_t)C + base, __riscv_vle32_v_f32m1(sbuf + 0 * vl, vl), vl);
					__riscv_vse32_v_f32m1(p->y + (size_t)(t + 1) * (size_t)C + base, __riscv_vle32_v_f32m1(sbuf + 1 * vl, vl), vl);
					__riscv_vse32_v_f32m1(p->y + (size_t)(t + 2) * (size_t)C + base, __riscv_vle32_v_f32m1(sbuf + 2 * vl, vl), vl);
					__riscv_vse32_v_f32m1(p->y + (size_t)(t + 3) * (size_t)C + base, __riscv_vle32_v_f32m1(sbuf + 3 * vl, vl), vl);
				}
			}
			for (; t < T; t++) {
				vfloat32m1_t vx = __riscv_vle32_v_f32m1(p->x + (size_t)t * (size_t)C + base, vl);
				vfloat32m1_t acc = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
					__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(s0, w0, vl), s1, w1, vl),
					s2, w2, vl), vx, w3, vl);
				s0 = s1; s1 = s2; s2 = vx;
				if (p->snap && t + 1 < T) {
					vfloat32m1x3_t tup = __riscv_vcreate_v_f32m1x3(s0, s1, s2);
					__riscv_vsseg3e32_v_f32m1x3(
						p->snap + ((size_t)t * (size_t)C + (size_t)base) * 3u, tup, vl);
				}
				__riscv_vse32_v_f32m1(sbuf, acc, vl);
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sbuf, vl);
				vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vs, vl), vl);
				vfloat32m4_t out = __riscv_vfmul_vv_f32m4(
					vs, k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl), vl), vl);
				__riscv_vse32_v_f32m4(p->y + (size_t)t * (size_t)C + base, out, vl);
			}
			vfloat32m1x3_t st_out = __riscv_vcreate_v_f32m1x3(s0, s1, s2);
			__riscv_vsseg3e32_v_f32m1x3(p->state + (size_t)base * 3u, st_out, vl);
			base += (int)vl;
		}
		return;
	}
#endif

	/* Vectorize SiLU over small chunks of channels (64) to reuse k3ai_rvv_exp_f32m4 */
	float sbuf[64];
	if (T == 1) {
		for (int base = c0; base < c1; base += 64) {
			int cnt = (base + 64 <= c1) ? 64 : (c1 - base);
			for (int j = 0; j < cnt; j++) {
				int c = base + j;
				float *st = p->state + (size_t)c * (size_t)km;
				const float *wc = p->w + (size_t)c * (size_t)K;
				float x0 = p->x[c];
				float acc = 0.0f;
				for (int k = 0; k < km; k++)
					acc += st[k] * wc[k];
				acc += x0 * wc[km];
				sbuf[j] = acc;
				for (int k = 0; k < km - 1; k++)
					st[k] = st[k + 1];
				if (km > 0)
					st[km - 1] = x0;
			}
#ifdef __riscv_vector
			int rem = cnt, off = 0;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sbuf + off, vl);
				vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vs, vl), vl);
				vfloat32m4_t out = __riscv_vfmul_vv_f32m4(
					vs, k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl), vl), vl);
				__riscv_vse32_v_f32m4(p->y + base + off, out, vl);
				off += (int)vl;
				rem -= (int)vl;
			}
#else
			for (int j = 0; j < cnt; j++)
				p->y[base + j] = sbuf[j] / (1.0f + scalar_exp_f32(-sbuf[j]));
#endif
		}
		return;
	}

	/* General T > 1 (arbitrary T >= 2): O(1) stack, safe when y aliases x! */
	for (int base = c0; base < c1; base += 64) {
		int cnt = (base + 64 <= c1) ? 64 : (c1 - base);
		for (int t = 0; t < T; t++) {
			const float *xt = p->x + (size_t)t * (size_t)C + base;
			float *yt = p->y + (size_t)t * (size_t)C + base;
			for (int j = 0; j < cnt; j++) {
				int c = base + j;
				float *st = p->state + (size_t)c * (size_t)km;
				const float *wc = p->w + (size_t)c * (size_t)K;
				float x0 = xt[j];
				float acc = 0.0f;
				for (int k = 0; k < km; k++)
					acc += st[k] * wc[k];
				acc += x0 * wc[km];
				sbuf[j] = acc;
				for (int k = 0; k < km - 1; k++)
					st[k] = st[k + 1];
				if (km > 0)
					st[km - 1] = x0;
				if (p->snap && t + 1 < T) {
					float *sn = p->snap + ((size_t)t * (size_t)C + (size_t)c) * (size_t)km;
					for (int k = 0; k < km; k++)
						sn[k] = st[k];
				}
			}
#ifdef __riscv_vector
			int rem = cnt, off = 0;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sbuf + off, vl);
				vfloat32m4_t eneg = k3ai_rvv_exp_f32m4(__riscv_vfneg_v_f32m4(vs, vl), vl);
				vfloat32m4_t out = __riscv_vfmul_vv_f32m4(
					vs, k3ai_rvv_rcp_f32m4(__riscv_vfadd_vf_f32m4(eneg, 1.0f, vl), vl), vl);
				__riscv_vse32_v_f32m4(yt + off, out, vl);
				off += (int)vl;
				rem -= (int)vl;
			}
#else
			for (int j = 0; j < cnt; j++)
				yt[j] = sbuf[j] / (1.0f + scalar_exp_f32(-sbuf[j]));
#endif
		}
	}
}

void k3ai_ssm_conv_silu_f32(const float *x, float *state, const float *w,
			    float *y, float *snap, int T, int C, int K)
{
	if (T <= 0 || C <= 0 || K <= 0 || K > 8)
		return;
	ssm_conv_ctx_t ctx = { x, state, w, y, snap, T, C, K };
	k3ai_parallel_for(C, 256, ssm_conv_silu_worker, &ctx);
}

/* Freestanding natural log(y) for y >= 1.0f (accurate to < 1e-7) */
static inline float scalar_log_f32(float y)
{
	union { float f; uint32_t u; } v;
	v.f = y;
	int32_t e = (int32_t)((v.u >> 23) & 0xffu) - 127;
	v.u = (v.u & 0x007fffffu) | 0x3f800000u;
	float m = v.f;
	if (m > 1.41421356237f) {
		m *= 0.5f;
		e += 1;
	}
	float u = (m - 1.0f) / (m + 1.0f);
	float u2 = u * u;
	float ln_m = 2.0f * u * (1.0f + u2 * (0.3333333333f + u2 * (0.2f + u2 * (0.1428571429f + u2 * 0.1111111111f))));
	return (float)e * 0.6931471805599453f + ln_m;
}

typedef struct {
	const float *qkv;
	const float *alpha;
	const float *beta;
	const float *dt;
	const float *a;
	float       *state;
	float       *out;
	float       *snap;
	int          T;
	int          Hk;
	int          Hv;
	int          S;
	float        eps;
} gdn_step_ctx_t;

#if defined(__riscv_vector) && defined(__riscv_zvfh)
typedef struct {
	float    q_n[32][128];
	float    k_n[32][128];
	float    W_init[32][128];
	float    Y_init[32][128];
	float    U[32][128];
	uint16_t a_kq[4][16 * 128];  /* 16 KB: K[0..15], K[16..31], Q[0..15], Q[16..31] */
	uint16_t b_s[16 * 256];      /*  8 KB: 32 cols of S_init */
	uint16_t u16[32][128];       /*  8 KB: scaled FP16 U */
	uint16_t kt16[32][128];      /*  8 KB: decayed FP16 K_tilde */
	uint16_t a_u[8][4 * 128];    /*  8 KB: packed U^T for GEMM 2 */
	uint16_t b_kt[4][4 * 256];   /*  8 KB: packed K_tilde^T for GEMM 2 */
	float    out_t[512];         /*  2 KB: 16x32 vfwmadot output tiles */
	float    M[32][32];          /*  4 KB: strict lower-triangular recurrence matrix */
	float    A[32][32];          /*  4 KB: lower-triangular intra-chunk output matrix */
	uint16_t tmp16[128];
} gdn_ime2_ws_t;

static gdn_ime2_ws_t g_gdn_ime2_ws[8] __attribute__((aligned(64)));
static int g_gdn_ime2_ws_busy[8];

static inline int gdn_ime2_claim_ws(void)
{
	for (;;) {
		for (int i = 0; i < 8; i++) {
			if (!__atomic_exchange_n(&g_gdn_ime2_ws_busy[i], 1, __ATOMIC_ACQUIRE))
				return i;
		}
		__asm__ volatile("" ::: "memory");
	}
}

static inline void gdn_ime2_release_ws(int slot)
{
	__atomic_store_n(&g_gdn_ime2_ws_busy[slot], 0, __ATOMIC_RELEASE);
}

static inline void gdn_copy16b(void *dst, const void *src)
{
	const uint64_t *s = (const uint64_t *)src;
	uint64_t *d = (uint64_t *)dst;
	d[0] = s[0];
	d[1] = s[1];
}

static inline float gdn_dot128_rvv(const float *a, const float *b)
{
	const size_t vl1 = 32;
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t acc = __riscv_vfmul_vv_f32m1(__riscv_vle32_v_f32m1(a +  0, vl1), __riscv_vle32_v_f32m1(b +  0, vl1), vl1);
	acc = __riscv_vfmacc_vv_f32m1(acc, __riscv_vle32_v_f32m1(a + 32, vl1), __riscv_vle32_v_f32m1(b + 32, vl1), vl1);
	acc = __riscv_vfmacc_vv_f32m1(acc, __riscv_vle32_v_f32m1(a + 64, vl1), __riscv_vle32_v_f32m1(b + 64, vl1), vl1);
	acc = __riscv_vfmacc_vv_f32m1(acc, __riscv_vle32_v_f32m1(a + 96, vl1), __riscv_vle32_v_f32m1(b + 96, vl1), vl1);
	return __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(acc, vzero, vl1));
}

/*
 * Chunkwise WY-Representation GDN Prefill on A100 IME2 vfwmadot (chunk=32, S=128):
 *   Replaces 128x serial token recurrence with 2 IME2 FP16->FP32 GEMMs + tiny 32x32
 *   FP32 forward substitution. Exact FP32 state retention + dynamic absmax scaling
 *   prevents FP16 underflow/overflow across arbitrary context lengths.
 */
static void gdn_step_chunk_ime2_head(const gdn_step_ctx_t *p, int h, float *h_state,
				     float scale, gdn_ime2_ws_t *ws)
{
	const int T = p->T, Hk = p->Hk, Hv = p->Hv;
	const int C = (2 * Hk + Hv) * 128;
	const int hk = h % Hk;
	const float eps = p->eps;
	const size_t vl1 = 32;
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);

	for (int t0 = 0; t0 < T; t0 += 32) {
		const int tb = (t0 + 32 <= T) ? 32 : (T - t0);
		float g_cum[32], gam_cum[32], bet[32];

		/* 1. Normalize Q, K + cumulative log-decay + pack a_kq[0..3] */
		for (int dt = 0; dt < tb; dt++) {
			const int t = t0 + dt;
			const float *q = p->qkv + (size_t)t * (size_t)C + (size_t)hk * 128u;
			const float *k = q + (size_t)Hk * 128u;
			float x = p->alpha[t * Hv + h] + p->dt[h];
			float sp = x > 20.0f ? x : scalar_log_f32(1.0f + scalar_exp_f32(x));
			float lg = sp * p->a[h];
			g_cum[dt] = (dt == 0) ? lg : (g_cum[dt - 1] + lg);
			gam_cum[dt] = scalar_exp_f32(g_cum[dt]);
			bet[dt] = 1.0f / (1.0f + scalar_exp_f32(-p->beta[t * Hv + h]));

			vfloat32m4_t vq = __riscv_vle32_v_f32m4(q, 128);
			vfloat32m4_t vk = __riscv_vle32_v_f32m4(k, 128);
			float qn = k3ai_rsqrt_f32_hp(k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(vq, vq, 128)) + eps);
			float kn = k3ai_rsqrt_f32_hp(k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(vk, vk, 128)) + eps);
			vq = __riscv_vfmul_vf_f32m4(vq, qn, 128);
			vk = __riscv_vfmul_vf_f32m4(vk, kn, 128);
			__riscv_vse32_v_f32m4(ws->q_n[dt], vq, 128);
			__riscv_vse32_v_f32m4(ws->k_n[dt], vk, 128);

			const int mb = dt >> 4, r = dt & 15;
			__riscv_vse16_v_f16m2((_Float16 *)ws->tmp16, __riscv_vfncvt_f_f_w_f16m2(vk, 128), 128);
			for (int kt = 0; kt < 16; kt++)
				gdn_copy16b(ws->a_kq[mb] + (size_t)kt * 128u + (size_t)r * 8u, ws->tmp16 + kt * 8);

			__riscv_vse16_v_f16m2((_Float16 *)ws->tmp16, __riscv_vfncvt_f_f_w_f16m2(vq, 128), 128);
			for (int kt = 0; kt < 16; kt++)
				gdn_copy16b(ws->a_kq[2 + mb] + (size_t)kt * 128u + (size_t)r * 8u, ws->tmp16 + kt * 8);
		}
		for (int dt = tb; dt < 32; dt++) {
			const int mb = dt >> 4, r = dt & 15;
			for (int kt = 0; kt < 16; kt++) {
				uint64_t *zk = (uint64_t *)(ws->a_kq[mb] + (size_t)kt * 128u + (size_t)r * 8u);
				uint64_t *zq = (uint64_t *)(ws->a_kq[2 + mb] + (size_t)kt * 128u + (size_t)r * 8u);
				zk[0] = 0; zk[1] = 0;
				zq[0] = 0; zq[1] = 0;
			}
		}

		/* 2. Dynamic absmax of S_init + GEMM 1: W_init = K*S, Y_init = Q*S */
		vfloat32m4_t vsmax = __riscv_vfmv_v_f_f32m4(0.0f, 128);
		for (int j = 0; j < 128; j++) {
			vfloat32m4_t col = __riscv_vle32_v_f32m4(h_state + (size_t)j * 128u, 128);
			vsmax = __riscv_vfmax_vv_f32m4(vsmax, __riscv_vfabs_v_f32m4(col, 128), 128);
		}
		float s_absmax = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredmax_vs_f32m4_f32m1(vsmax, vzero, 128));

		if (s_absmax > 0.0f) {
			const float inv_s = 1.0f / s_absmax;
			for (int jb = 0; jb < 4; jb++) {
				const int j0 = jb * 32;
				for (int c = 0; c < 32; c++) {
					vfloat32m4_t col = __riscv_vfmul_vf_f32m4(
						__riscv_vle32_v_f32m4(h_state + (size_t)(j0 + c) * 128u, 128), inv_s, 128);
					__riscv_vse16_v_f16m2((_Float16 *)ws->tmp16, __riscv_vfncvt_f_f_w_f16m2(col, 128), 128);
					for (int kt = 0; kt < 16; kt++)
						gdn_copy16b(ws->b_s + (size_t)kt * 256u + (size_t)c * 8u, ws->tmp16 + kt * 8);
				}
				for (int mb = 0; mb < 4; mb++) {
					const int row0 = (mb & 1) * 16;
					if (row0 >= tb)
						continue;
					const int nr = (row0 + 16 <= tb) ? 16 : (tb - row0);
					k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_kq[mb], ws->b_s, ws->out_t, 16, 0);
					float (*dst_mat)[128] = (mb < 2) ? ws->W_init : ws->Y_init;
					for (int r = 0; r < nr; r++) {
						const int mr = r >> 3, r8 = r & 7;
						float *dp = dst_mat[row0 + r] + j0;
						for (int sub = 0; sub < 4; sub++) {
							const float *sp = ws->out_t + (size_t)(mr * 4 + sub) * 64u + (size_t)r8 * 8u;
							__riscv_vse32_v_f32m1(dp + sub * 8,
								__riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(sp, 8), s_absmax, 8), 8);
						}
					}
				}
			}
		} else {
			vfloat32m4_t vz4 = __riscv_vfmv_v_f_f32m4(0.0f, 128);
			for (int dt = 0; dt < tb; dt++) {
				__riscv_vse32_v_f32m4(ws->W_init[dt], vz4, 128);
				__riscv_vse32_v_f32m4(ws->Y_init[dt], vz4, 128);
			}
		}

		/* 3. Build 32x32 lower-triangular M and A + exact FP32 forward substitution for U */
		vfloat32m4_t vumax = __riscv_vfmv_v_f_f32m4(0.0f, 128);
		for (int dt = 0; dt < tb; dt++) {
			const float *vt = p->qkv + (size_t)(t0 + dt) * (size_t)C + (size_t)(2 * Hk + h) * 128u;
			vfloat32m4_t vu = __riscv_vfnmsac_vf_f32m4(__riscv_vle32_v_f32m4(vt, 128),
								   gam_cum[dt], __riscv_vle32_v_f32m4(ws->W_init[dt], 128), 128);
			vu = __riscv_vfmul_vf_f32m4(vu, bet[dt], 128);
			for (int r = 0; r < dt; r++) {
				float dec_r = scalar_exp_f32(g_cum[dt] - g_cum[r]);
				float kk = gdn_dot128_rvv(ws->k_n[dt], ws->k_n[r]);
				float qk = gdn_dot128_rvv(ws->q_n[dt], ws->k_n[r]);
				float m_tr = bet[dt] * dec_r * kk;
				ws->A[dt][r] = dec_r * qk;
				vu = __riscv_vfnmsac_vf_f32m4(vu, m_tr, __riscv_vle32_v_f32m4(ws->U[r], 128), 128);
			}
			ws->A[dt][dt] = gdn_dot128_rvv(ws->q_n[dt], ws->k_n[dt]);
			__riscv_vse32_v_f32m4(ws->U[dt], vu, 128);
			vumax = __riscv_vfmax_vv_f32m4(vumax, __riscv_vfabs_v_f32m4(vu, 128), 128);
		}
		float u_absmax = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredmax_vs_f32m4_f32m1(vumax, vzero, 128));

		/* 4. Exact FP32 chunk output O = scale * (Gamma * Y_init + A * U) */
		for (int dt = 0; dt < tb; dt++) {
			vfloat32m4_t vo = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(ws->Y_init[dt], 128), gam_cum[dt], 128);
			for (int r = 0; r <= dt; r++)
				vo = __riscv_vfmacc_vf_f32m4(vo, ws->A[dt][r], __riscv_vle32_v_f32m4(ws->U[r], 128), 128);
			float *oh = p->out + ((size_t)(t0 + dt) * (size_t)Hv + (size_t)h) * 128u;
			__riscv_vse32_v_f32m4(oh, __riscv_vfmul_vf_f32m4(vo, scale, 128), 128);
		}

		/* 5. State update: h_state = Gamma_{tb-1} * h_state + U^T * K_tilde (IME2 GEMM 2!) */
		const float gam_tot = gam_cum[tb - 1];
		if (u_absmax > 0.0f) {
			const float inv_u = 1.0f / u_absmax;
			for (int dt = 0; dt < tb; dt++) {
				vfloat32m4_t vu = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(ws->U[dt], 128), inv_u, 128);
				__riscv_vse16_v_f16m2((_Float16 *)ws->u16[dt], __riscv_vfncvt_f_f_w_f16m2(vu, 128), 128);
				float dec_end = scalar_exp_f32(g_cum[tb - 1] - g_cum[dt]);
				vfloat32m4_t vk = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(ws->k_n[dt], 128), dec_end, 128);
				__riscv_vse16_v_f16m2((_Float16 *)ws->kt16[dt], __riscv_vfncvt_f_f_w_f16m2(vk, 128), 128);
			}
			for (int dt = tb; dt < 32; dt++) {
				vuint16m2_t vz16 = __riscv_vmv_v_x_u16m2(0, 128);
				__riscv_vse16_v_u16m2(ws->u16[dt], vz16, 128);
				__riscv_vse16_v_u16m2(ws->kt16[dt], vz16, 128);
			}

			/* Pack a_u[8][4*128] (16 cols j per jb) & b_kt[4][4*256] (32 dims i per ib) */
			for (int jb = 0; jb < 8; jb++) {
				const int j0 = jb * 16;
				for (int kt = 0; kt < 4; kt++) {
					uint16_t *adst = ws->a_u[jb] + (size_t)kt * 128u;
					for (int r = 0; r < 8; r++) {
						const uint16_t *us = ws->u16[kt * 8 + r] + j0;
						for (int j16 = 0; j16 < 16; j16++)
							adst[j16 * 8 + r] = us[j16];
					}
				}
			}
			for (int ib = 0; ib < 4; ib++) {
				const int i0 = ib * 32;
				for (int kt = 0; kt < 4; kt++) {
					uint16_t *bdst = ws->b_kt[ib] + (size_t)kt * 256u;
					for (int r = 0; r < 8; r++) {
						const uint16_t *ks = ws->kt16[kt * 8 + r] + i0;
						for (int sub = 0; sub < 4; sub++) {
							uint16_t *tile = bdst + (size_t)sub * 64u;
							const uint16_t *s = ks + sub * 8;
							tile[0 * 8 + r] = s[0]; tile[1 * 8 + r] = s[1];
							tile[2 * 8 + r] = s[2]; tile[3 * 8 + r] = s[3];
							tile[4 * 8 + r] = s[4]; tile[5 * 8 + r] = s[5];
							tile[6 * 8 + r] = s[6]; tile[7 * 8 + r] = s[7];
						}
					}
				}
			}

			for (int jb = 0; jb < 8; jb++) {
				const int j0 = jb * 16;
				for (int ib = 0; ib < 4; ib++) {
					const int i0 = ib * 32;
					k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_u[jb], ws->b_kt[ib], ws->out_t, 4, 0);
					for (int r16 = 0; r16 < 16; r16++) {
						const int mr = r16 >> 3, r8 = r16 & 7;
						float *hp = h_state + (size_t)(j0 + r16) * 128u + i0;
						for (int sub = 0; sub < 4; sub++) {
							const float *sp = ws->out_t + (size_t)(mr * 4 + sub) * 64u + (size_t)r8 * 8u;
							vfloat32m1_t vh = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(hp + sub * 8, 8), gam_tot, 8);
							vfloat32m1_t vd = __riscv_vle32_v_f32m1(sp, 8);
							__riscv_vse32_v_f32m1(hp + sub * 8, __riscv_vfmacc_vf_f32m1(vh, u_absmax, vd, 8), 8);
						}
					}
				}
			}
		} else {
			for (int j = 0; j < 128; j++) {
				float *hp = h_state + (size_t)j * 128u;
				__riscv_vse32_v_f32m4(hp, __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(hp, 128), gam_tot, 128), 128);
			}
		}
	}
	(void)vl1;
}
#endif

static void gdn_step_worker(void *arg, int h0, int h1)
{
	const gdn_step_ctx_t *p = (const gdn_step_ctx_t *)arg;
	const int T = p->T, Hk = p->Hk, Hv = p->Hv, S = p->S;
	const int C = (2 * Hk + Hv) * S;
	const float scale = 1.0f / k3ai_sqrt_f32((float)S);
	const float eps = p->eps;

#if defined(__riscv_vector) && defined(__riscv_zvfh)
	if (T >= 32 && !p->snap && S == 128 && __riscv_vlenb() == 128 &&
	    k3ai_get_ime2()) {
		const int ws_slot = gdn_ime2_claim_ws();
		gdn_ime2_ws_t *ws = &g_gdn_ime2_ws[ws_slot];
		for (int h = h0; h < h1; h++)
			gdn_step_chunk_ime2_head(p, h, p->state + (size_t)h * 128u * 128u, scale, ws);
		gdn_ime2_release_ws(ws_slot);
		return;
	}
#endif

	for (int h = h0; h < h1; h++) {
		const int hk = h % Hk;
		float *h_state = p->state + (size_t)h * (size_t)S * (size_t)S;

#ifdef __riscv_vector
		if (T >= 4 && !p->snap && S == 128 && __riscv_vlenb() == 128) {
			/* A100 VLEN=1024 prefill fast path:
			 *   32-token L1-blocked, register-resident j-outer / dt-inner loop!
			 *   Loads & stores each 64 KB h_state column ONCE per 32 tokens
			 *   (32x less memory traffic than token-outer loop!). */
			const size_t vl1 = 32;
			vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
			float qn_blk[32][128] __attribute__((aligned(64)));
			float kn_blk[32][128] __attribute__((aligned(64)));
			float dec_blk[32], bet_blk[32], kq_blk[32];

			for (int t0 = 0; t0 < T; t0 += 32) {
				const int tb = (t0 + 32 <= T) ? 32 : (T - t0);
				for (int dt = 0; dt < tb; dt++) {
					const int t = t0 + dt;
					const float *q = p->qkv + (size_t)t * (size_t)C + (size_t)hk * 128u;
					const float *k = q + (size_t)Hk * 128u;
					float x = p->alpha[t * Hv + h] + p->dt[h];
					float sp = x > 20.0f ? x : scalar_log_f32(1.0f + scalar_exp_f32(x));
					dec_blk[dt] = scalar_exp_f32(sp * p->a[h]);
					bet_blk[dt] = 1.0f / (1.0f + scalar_exp_f32(-p->beta[t * Hv + h]));

					vfloat32m1_t q0 = __riscv_vle32_v_f32m1(q +  0, vl1);
					vfloat32m1_t q1 = __riscv_vle32_v_f32m1(q + 32, vl1);
					vfloat32m1_t q2 = __riscv_vle32_v_f32m1(q + 64, vl1);
					vfloat32m1_t q3 = __riscv_vle32_v_f32m1(q + 96, vl1);
					vfloat32m1_t k0 = __riscv_vle32_v_f32m1(k +  0, vl1);
					vfloat32m1_t k1 = __riscv_vle32_v_f32m1(k + 32, vl1);
					vfloat32m1_t k2 = __riscv_vle32_v_f32m1(k + 64, vl1);
					vfloat32m1_t k3 = __riscv_vle32_v_f32m1(k + 96, vl1);

					vfloat32m1_t sq = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(q0, q0, vl1), q1, q1, vl1),
						q2, q2, vl1), q3, q3, vl1);
					vfloat32m1_t sk0 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(k0, k0, vl1), k1, k1, vl1),
						k2, k2, vl1), k3, k3, vl1);
					float qn = k3ai_rsqrt_f32_hp(__riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(sq, vzero, vl1)) + eps);
					float kn = k3ai_rsqrt_f32_hp(__riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(sk0, vzero, vl1)) + eps);
					q0 = __riscv_vfmul_vf_f32m1(q0, qn, vl1); q1 = __riscv_vfmul_vf_f32m1(q1, qn, vl1);
					q2 = __riscv_vfmul_vf_f32m1(q2, qn, vl1); q3 = __riscv_vfmul_vf_f32m1(q3, qn, vl1);
					k0 = __riscv_vfmul_vf_f32m1(k0, kn, vl1); k1 = __riscv_vfmul_vf_f32m1(k1, kn, vl1);
					k2 = __riscv_vfmul_vf_f32m1(k2, kn, vl1); k3 = __riscv_vfmul_vf_f32m1(k3, kn, vl1);

					__riscv_vse32_v_f32m1(qn_blk[dt] +  0, q0, vl1);
					__riscv_vse32_v_f32m1(qn_blk[dt] + 32, q1, vl1);
					__riscv_vse32_v_f32m1(qn_blk[dt] + 64, q2, vl1);
					__riscv_vse32_v_f32m1(qn_blk[dt] + 96, q3, vl1);
					__riscv_vse32_v_f32m1(kn_blk[dt] +  0, k0, vl1);
					__riscv_vse32_v_f32m1(kn_blk[dt] + 32, k1, vl1);
					__riscv_vse32_v_f32m1(kn_blk[dt] + 64, k2, vl1);
					__riscv_vse32_v_f32m1(kn_blk[dt] + 96, k3, vl1);

					vfloat32m1_t vkq = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(k0, q0, vl1), k1, q1, vl1),
						k2, q2, vl1), k3, q3, vl1);
					kq_blk[dt] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(vkq, vzero, vl1));
				}

				const float *v_base = p->qkv + (size_t)t0 * (size_t)C + (size_t)(2 * Hk + h) * 128u;
				float *o_base = p->out + ((size_t)t0 * (size_t)Hv + (size_t)h) * 128u;
				const size_t o_stride = (size_t)Hv * 128u;

				for (int j = 0; j < 128; j += 2) {
					float *colA = h_state + (size_t)j * 128u;
					float *colB = colA + 128u;
					vfloat32m1_t c0A = __riscv_vle32_v_f32m1(colA +  0, vl1);
					vfloat32m1_t c1A = __riscv_vle32_v_f32m1(colA + 32, vl1);
					vfloat32m1_t c2A = __riscv_vle32_v_f32m1(colA + 64, vl1);
					vfloat32m1_t c3A = __riscv_vle32_v_f32m1(colA + 96, vl1);
					vfloat32m1_t c0B = __riscv_vle32_v_f32m1(colB +  0, vl1);
					vfloat32m1_t c1B = __riscv_vle32_v_f32m1(colB + 32, vl1);
					vfloat32m1_t c2B = __riscv_vle32_v_f32m1(colB + 64, vl1);
					vfloat32m1_t c3B = __riscv_vle32_v_f32m1(colB + 96, vl1);

					const float *vp = v_base + j;
					float *op = o_base + j;
					for (int dt = 0; dt < tb; dt++) {
						const float decay = dec_blk[dt];
						const float b = bet_blk[dt];
						const float kq = kq_blk[dt];
						const float *knp = kn_blk[dt];
						const float *qnp = qn_blk[dt];

						c0A = __riscv_vfmul_vf_f32m1(c0A, decay, vl1);
						c1A = __riscv_vfmul_vf_f32m1(c1A, decay, vl1);
						c2A = __riscv_vfmul_vf_f32m1(c2A, decay, vl1);
						c3A = __riscv_vfmul_vf_f32m1(c3A, decay, vl1);
						c0B = __riscv_vfmul_vf_f32m1(c0B, decay, vl1);
						c1B = __riscv_vfmul_vf_f32m1(c1B, decay, vl1);
						c2B = __riscv_vfmul_vf_f32m1(c2B, decay, vl1);
						c3B = __riscv_vfmul_vf_f32m1(c3B, decay, vl1);

						vfloat32m1_t k0 = __riscv_vle32_v_f32m1(knp +  0, vl1);
						vfloat32m1_t k1 = __riscv_vle32_v_f32m1(knp + 32, vl1);
						vfloat32m1_t k2 = __riscv_vle32_v_f32m1(knp + 64, vl1);
						vfloat32m1_t k3 = __riscv_vle32_v_f32m1(knp + 96, vl1);
						vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qnp +  0, vl1);
						vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qnp + 32, vl1);
						vfloat32m1_t q2 = __riscv_vle32_v_f32m1(qnp + 64, vl1);
						vfloat32m1_t q3 = __riscv_vle32_v_f32m1(qnp + 96, vl1);

						vfloat32m1_t akA = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
							__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0A, k0, vl1), c1A, k1, vl1),
							c2A, k2, vl1), c3A, k3, vl1);
						vfloat32m1_t aqA = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
							__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0A, q0, vl1), c1A, q1, vl1),
							c2A, q2, vl1), c3A, q3, vl1);
						vfloat32m1_t akB = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
							__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0B, k0, vl1), c1B, k1, vl1),
							c2B, k2, vl1), c3B, k3, vl1);
						vfloat32m1_t aqB = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
							__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0B, q0, vl1), c1B, q1, vl1),
							c2B, q2, vl1), c3B, q3, vl1);

						float skA = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(akA, vzero, vl1));
						float oqA = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(aqA, vzero, vl1));
						float skB = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(akB, vzero, vl1));
						float oqB = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(aqB, vzero, vl1));
						float dA = (vp[0] - skA) * b;
						float dB = (vp[1] - skB) * b;

						c0A = __riscv_vfmacc_vf_f32m1(c0A, dA, k0, vl1);
						c1A = __riscv_vfmacc_vf_f32m1(c1A, dA, k1, vl1);
						c2A = __riscv_vfmacc_vf_f32m1(c2A, dA, k2, vl1);
						c3A = __riscv_vfmacc_vf_f32m1(c3A, dA, k3, vl1);
						c0B = __riscv_vfmacc_vf_f32m1(c0B, dB, k0, vl1);
						c1B = __riscv_vfmacc_vf_f32m1(c1B, dB, k1, vl1);
						c2B = __riscv_vfmacc_vf_f32m1(c2B, dB, k2, vl1);
						c3B = __riscv_vfmacc_vf_f32m1(c3B, dB, k3, vl1);

						op[0] = (oqA + dA * kq) * scale;
						op[1] = (oqB + dB * kq) * scale;
						vp += C;
						op += o_stride;
					}

					__riscv_vse32_v_f32m1(colA +  0, c0A, vl1);
					__riscv_vse32_v_f32m1(colA + 32, c1A, vl1);
					__riscv_vse32_v_f32m1(colA + 64, c2A, vl1);
					__riscv_vse32_v_f32m1(colA + 96, c3A, vl1);
					__riscv_vse32_v_f32m1(colB +  0, c0B, vl1);
					__riscv_vse32_v_f32m1(colB + 32, c1B, vl1);
					__riscv_vse32_v_f32m1(colB + 64, c2B, vl1);
					__riscv_vse32_v_f32m1(colB + 96, c3B, vl1);
				}
			}
			continue;
		}
#endif

		for (int t = 0; t < T; t++) {
			const float *q = p->qkv + (size_t)t * (size_t)C + (size_t)hk * (size_t)S;
			const float *k = q + (size_t)Hk * (size_t)S;
			const float *v = p->qkv + (size_t)t * (size_t)C + (size_t)(2 * Hk + h) * (size_t)S;
			float *out_h = p->out + ((size_t)t * (size_t)Hv + (size_t)h) * (size_t)S;
			float *snap_h = (p->snap && t + 1 < T)
				? (p->snap + ((size_t)t * (size_t)Hv + (size_t)h) * (size_t)S * (size_t)S)
				: NULL;

			float x = p->alpha[t * Hv + h] + p->dt[h];
			float sp = x > 20.0f ? x : scalar_log_f32(1.0f + scalar_exp_f32(x));
			float decay = scalar_exp_f32(sp * p->a[h]);
			float b = 1.0f / (1.0f + scalar_exp_f32(-p->beta[t * Hv + h]));

#ifdef __riscv_vector
			size_t vlmax = __riscv_vsetvlmax_e32m4();
			if (S == 128 && __riscv_vlenb() == 128) {
				/* A100 VLEN=1024 fast path:
				 *   - 4x e32m1 (32-lane vfredusum instead of 128-lane LMUL=4!)
				 *   - Algebraic identity: dot(c + d*k, q) = dot(c, q) + d * dot(k, q)
				 *     breaks the serial vfredusum -> d -> vfmacc -> vfredusum dependency! */
				const size_t vl1 = 32;
				vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
				vfloat32m1_t q0 = __riscv_vle32_v_f32m1(q +  0, vl1);
				vfloat32m1_t q1 = __riscv_vle32_v_f32m1(q + 32, vl1);
				vfloat32m1_t q2 = __riscv_vle32_v_f32m1(q + 64, vl1);
				vfloat32m1_t q3 = __riscv_vle32_v_f32m1(q + 96, vl1);
				vfloat32m1_t k0 = __riscv_vle32_v_f32m1(k +  0, vl1);
				vfloat32m1_t k1 = __riscv_vle32_v_f32m1(k + 32, vl1);
				vfloat32m1_t k2 = __riscv_vle32_v_f32m1(k + 64, vl1);
				vfloat32m1_t k3 = __riscv_vle32_v_f32m1(k + 96, vl1);

				vfloat32m1_t sq = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
					__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(q0, q0, vl1), q1, q1, vl1),
					q2, q2, vl1), q3, q3, vl1);
				vfloat32m1_t sk0 = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
					__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(k0, k0, vl1), k1, k1, vl1),
					k2, k2, vl1), k3, k3, vl1);
				float qn = k3ai_rsqrt_f32_hp(__riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(sq, vzero, vl1)) + eps);
				float kn = k3ai_rsqrt_f32_hp(__riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(sk0, vzero, vl1)) + eps);
				q0 = __riscv_vfmul_vf_f32m1(q0, qn, vl1); q1 = __riscv_vfmul_vf_f32m1(q1, qn, vl1);
				q2 = __riscv_vfmul_vf_f32m1(q2, qn, vl1); q3 = __riscv_vfmul_vf_f32m1(q3, qn, vl1);
				k0 = __riscv_vfmul_vf_f32m1(k0, kn, vl1); k1 = __riscv_vfmul_vf_f32m1(k1, kn, vl1);
				k2 = __riscv_vfmul_vf_f32m1(k2, kn, vl1); k3 = __riscv_vfmul_vf_f32m1(k3, kn, vl1);

				vfloat32m1_t vkq = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
					__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(k0, q0, vl1), k1, q1, vl1),
					k2, q2, vl1), k3, q3, vl1);
				float kq = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(vkq, vzero, vl1));

				for (int j = 0; j < 128; j += 2) {
					float *colA = h_state + (size_t)j * 128u;
					float *colB = colA + 128u;
					if (j + 4 < 128) {
						const float *pf = colA + 512u;
						k3ai_prefetch_r(pf +   0); k3ai_prefetch_r(pf +  64);
						k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
					}
					vfloat32m1_t c0A = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colA +  0, vl1), decay, vl1);
					vfloat32m1_t c1A = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colA + 32, vl1), decay, vl1);
					vfloat32m1_t c2A = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colA + 64, vl1), decay, vl1);
					vfloat32m1_t c3A = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colA + 96, vl1), decay, vl1);
					vfloat32m1_t c0B = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colB +  0, vl1), decay, vl1);
					vfloat32m1_t c1B = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colB + 32, vl1), decay, vl1);
					vfloat32m1_t c2B = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colB + 64, vl1), decay, vl1);
					vfloat32m1_t c3B = __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(colB + 96, vl1), decay, vl1);

					vfloat32m1_t akA = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0A, k0, vl1), c1A, k1, vl1),
						c2A, k2, vl1), c3A, k3, vl1);
					vfloat32m1_t aqA = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0A, q0, vl1), c1A, q1, vl1),
						c2A, q2, vl1), c3A, q3, vl1);
					vfloat32m1_t akB = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0B, k0, vl1), c1B, k1, vl1),
						c2B, k2, vl1), c3B, k3, vl1);
					vfloat32m1_t aqB = __riscv_vfmacc_vv_f32m1(__riscv_vfmacc_vv_f32m1(
						__riscv_vfmacc_vv_f32m1(__riscv_vfmul_vv_f32m1(c0B, q0, vl1), c1B, q1, vl1),
						c2B, q2, vl1), c3B, q3, vl1);

					vfloat32m1_t r_skA = __riscv_vfredusum_vs_f32m1_f32m1(akA, vzero, vl1);
					vfloat32m1_t r_oqA = __riscv_vfredusum_vs_f32m1_f32m1(aqA, vzero, vl1);
					vfloat32m1_t r_skB = __riscv_vfredusum_vs_f32m1_f32m1(akB, vzero, vl1);
					vfloat32m1_t r_oqB = __riscv_vfredusum_vs_f32m1_f32m1(aqB, vzero, vl1);
					float skA = __riscv_vfmv_f_s_f32m1_f32(r_skA);
					float oqA = __riscv_vfmv_f_s_f32m1_f32(r_oqA);
					float skB = __riscv_vfmv_f_s_f32m1_f32(r_skB);
					float oqB = __riscv_vfmv_f_s_f32m1_f32(r_oqB);
					float dA = (v[j]     - skA) * b;
					float dB = (v[j + 1] - skB) * b;

					c0A = __riscv_vfmacc_vf_f32m1(c0A, dA, k0, vl1);
					c1A = __riscv_vfmacc_vf_f32m1(c1A, dA, k1, vl1);
					c2A = __riscv_vfmacc_vf_f32m1(c2A, dA, k2, vl1);
					c3A = __riscv_vfmacc_vf_f32m1(c3A, dA, k3, vl1);
					c0B = __riscv_vfmacc_vf_f32m1(c0B, dB, k0, vl1);
					c1B = __riscv_vfmacc_vf_f32m1(c1B, dB, k1, vl1);
					c2B = __riscv_vfmacc_vf_f32m1(c2B, dB, k2, vl1);
					c3B = __riscv_vfmacc_vf_f32m1(c3B, dB, k3, vl1);
					__riscv_vse32_v_f32m1(colA +  0, c0A, vl1);
					__riscv_vse32_v_f32m1(colA + 32, c1A, vl1);
					__riscv_vse32_v_f32m1(colA + 64, c2A, vl1);
					__riscv_vse32_v_f32m1(colA + 96, c3A, vl1);
					__riscv_vse32_v_f32m1(colB +  0, c0B, vl1);
					__riscv_vse32_v_f32m1(colB + 32, c1B, vl1);
					__riscv_vse32_v_f32m1(colB + 64, c2B, vl1);
					__riscv_vse32_v_f32m1(colB + 96, c3B, vl1);
					out_h[j]     = (oqA + dA * kq) * scale;
					out_h[j + 1] = (oqB + dB * kq) * scale;
					if (snap_h) {
						float *scA = snap_h + (size_t)j * 128u;
						float *scB = scA + 128u;
						__riscv_vse32_v_f32m1(scA +  0, c0A, vl1);
						__riscv_vse32_v_f32m1(scA + 32, c1A, vl1);
						__riscv_vse32_v_f32m1(scA + 64, c2A, vl1);
						__riscv_vse32_v_f32m1(scA + 96, c3A, vl1);
						__riscv_vse32_v_f32m1(scB +  0, c0B, vl1);
						__riscv_vse32_v_f32m1(scB + 32, c1B, vl1);
						__riscv_vse32_v_f32m1(scB + 64, c2B, vl1);
						__riscv_vse32_v_f32m1(scB + 96, c3B, vl1);
					}
				}
				continue;
			}
			/* General RVV path (works for any S and any VLEN including QEMU VLEN=256) */
			float qn_buf[512], kn_buf[512];
			if (S <= 512) {
				vfloat32m4_t vqq = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				vfloat32m4_t vkk = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				for (int i = 0; i < S; ) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)(S - i));
					vfloat32m4_t vq = __riscv_vle32_v_f32m4(q + i, vl);
					vfloat32m4_t vk = __riscv_vle32_v_f32m4(k + i, vl);
					vqq = __riscv_vfmacc_vv_f32m4_tu(vqq, vq, vq, vl);
					vkk = __riscv_vfmacc_vv_f32m4_tu(vkk, vk, vk, vl);
					i += (int)vl;
				}
				float qn = k3ai_rsqrt_f32_hp(k3ai_rvv_sum_f32m4(vqq) + eps);
				float kn = k3ai_rsqrt_f32_hp(k3ai_rvv_sum_f32m4(vkk) + eps);
				for (int i = 0; i < S; ) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)(S - i));
					__riscv_vse32_v_f32m4(qn_buf + i, __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(q + i, vl), qn, vl), vl);
					__riscv_vse32_v_f32m4(kn_buf + i, __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(k + i, vl), kn, vl), vl);
					i += (int)vl;
				}
				for (int j = 0; j < S; j++) {
					float *col = h_state + (size_t)j * (size_t)S;
					vfloat32m4_t vsk = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
					for (int i = 0; i < S; ) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(S - i));
						vfloat32m4_t vc = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(col + i, vl), decay, vl);
						__riscv_vse32_v_f32m4(col + i, vc, vl);
						vsk = __riscv_vfmacc_vv_f32m4_tu(vsk, vc, __riscv_vle32_v_f32m4(kn_buf + i, vl), vl);
						i += (int)vl;
					}
					float d = (v[j] - k3ai_rvv_sum_f32m4(vsk)) * b;
					vfloat32m4_t vo = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
					float *scol = snap_h ? (snap_h + (size_t)j * (size_t)S) : NULL;
					for (int i = 0; i < S; ) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(S - i));
						vfloat32m4_t vc = __riscv_vle32_v_f32m4(col + i, vl);
						vc = __riscv_vfmacc_vf_f32m4(vc, d, __riscv_vle32_v_f32m4(kn_buf + i, vl), vl);
						__riscv_vse32_v_f32m4(col + i, vc, vl);
						if (scol)
							__riscv_vse32_v_f32m4(scol + i, vc, vl);
						vo = __riscv_vfmacc_vv_f32m4_tu(vo, vc, __riscv_vle32_v_f32m4(qn_buf + i, vl), vl);
						i += (int)vl;
					}
					out_h[j] = k3ai_rvv_sum_f32m4(vo) * scale;
				}
				continue;
			}
#endif
			float qq = 0.0f, kk = 0.0f;
			for (int i = 0; i < S; i++) {
				qq += q[i] * q[i];
				kk += k[i] * k[i];
			}
			float qn = k3ai_rsqrt_f32_hp(qq + eps);
			float kn = k3ai_rsqrt_f32_hp(kk + eps);
			for (int j = 0; j < S; j++) {
				float *col = h_state + (size_t)j * (size_t)S;
				float sk = 0.0f;
				for (int i = 0; i < S; i++) {
					col[i] *= decay;
					sk += col[i] * (k[i] * kn);
				}
				float d = (v[j] - sk) * b;
				float o = 0.0f;
				for (int i = 0; i < S; i++) {
					col[i] += (k[i] * kn) * d;
					o += col[i] * (q[i] * qn);
				}
				out_h[j] = o * scale;
				if (snap_h) {
					float *scol = snap_h + (size_t)j * (size_t)S;
					for (int i = 0; i < S; i++)
						scol[i] = col[i];
				}
			}
		}
	}
}

void k3ai_gdn_step_f32(const float *qkv, const float *alpha, const float *beta,
		       const float *dt, const float *a, float *state,
		       float *out, float *snap,
		       int T, int Hk, int Hv, int S, float eps)
{
	if (T <= 0 || Hk <= 0 || Hv <= 0 || S <= 0)
		return;
	gdn_step_ctx_t ctx = { qkv, alpha, beta, dt, a, state, out, snap, T, Hk, Hv, S, eps };
	k3ai_parallel_for(Hv, 1, gdn_step_worker, &ctx);
}
