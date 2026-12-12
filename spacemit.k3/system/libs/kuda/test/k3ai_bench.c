/* SPDX-License-Identifier: Apache-2.0 */
/*
 * /bin/k3ai_bench - Native EwokOS AI Operator Self-Test & SMP Benchmark
 *                   for SpacemiT K3 (8x X100, RVV 1.0 + Zfh/Zvfh)
 *
 * Usage:
 *   k3ai_bench [threads] [--quick]
 *     threads : worker count for SMP benchmark (default: 4, max: 8)
 *     --quick : smaller shapes for fast QEMU TCG verification
 */

#include <k3ai.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <pthread.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* ---------------- Timing ---------------- */

static uint64_t now_nsec(void)
{
	uint64_t ns = 0;
	if (kernel_tic_nsec(&ns) == 0)
		return ns;
	uint32_t sec = 0;
	uint64_t usec = 0;
	kernel_tic(&sec, &usec);
	return usec * 1000ULL;
}

/* ---------------- Lock-Free Atomic Persistent Worker Pool ---------------- */

#define POOL_MAX_THREADS 8

typedef struct k3_pool k3_pool_t;

typedef struct {
	k3_pool_t *pool;
	int        tid;
	int        bind_core;
} pool_arg_t;

struct k3_pool {
	int              nthreads;
	int              active_limit; /* 0 = all nthreads; >0 = cap active workers (e.g. 1 for 1c) */
	int              offload_all;  /* 1: workers [0..nthreads-1] live on A100 AI cores */
	pthread_t        workers[POOL_MAX_THREADS];
	pool_arg_t       worker_args[POOL_MAX_THREADS];
	k3ai_task_fn     fn;
	void            *ctx;
	int              total;
	int              grain;
	int              work_threads;
	volatile int32_t ready_count;
	volatile int32_t worker_vlenb;
	char             pad0[64];
	volatile uint64_t gen;
	char             pad1[64];
	volatile int32_t  remaining;
	char             pad2[64];
	volatile int32_t  shutdown_tid;
};

static int read_vlenb(void)
{
#ifdef __riscv_vector
	unsigned long v = 0;
	__asm__ volatile("csrr %0, vlenb" : "=r"(v));
	return (int)v;
#else
	return 0;
#endif
}

static uint64_t read_cycle_csr(void)
{
#ifdef __riscv
	uint64_t c = 0;
	__asm__ volatile("rdcycle %0" : "=r"(c));
	return c;
#else
	return 0;
#endif
}

static uint32_t measure_core_mhz(void)
{
	uint64_t t0 = now_nsec();
	uint64_t c0 = read_cycle_csr();
	volatile uint64_t acc = 1;
	uint64_t t1;
	do {
		for (int i = 0; i < 4096; i++)
			acc = acc * 1664525ULL + 1013904223ULL;
		t1 = now_nsec();
	} while (t1 - t0 < 15000000ULL); /* ~15 ms window */
	uint64_t c1 = read_cycle_csr();
	(void)acc;
	if (t1 <= t0 || c1 <= c0)
		return 0;
	return (uint32_t)(((c1 - c0) * 1000ULL) / (t1 - t0)); /* cycles / nsec * 1000 = MHz */
}

static void pool_run_chunk(const k3_pool_t *p, int tid)
{
	int nt = p->work_threads;
	if (tid >= nt)
		return;
	int chunks = (p->total + p->grain - 1) / p->grain;
	int c0 = (chunks * tid) / nt;
	int c1 = (chunks * (tid + 1)) / nt;
	int s = c0 * p->grain;
	int e = c1 * p->grain;
	if (e > p->total)
		e = p->total;
	if (s < e)
		p->fn(p->ctx, s, e);
}

static void *pool_worker(void *arg)
{
	const pool_arg_t *a = (const pool_arg_t *)arg;
	k3_pool_t *p = a->pool;
	int tid = a->tid;
	int bind_core = a->bind_core;

	if (bind_core >= 0)
		(void)syscall1(SYS_BIND_CORE, (ewokos_addr_t)(uint32_t)bind_core);
	if (tid == 0 || (tid == 1 && !p->offload_all))
		__atomic_store_n(&p->worker_vlenb, read_vlenb(), __ATOMIC_RELEASE);
	__atomic_fetch_add(&p->ready_count, 1, __ATOMIC_ACQ_REL);

	uint64_t my_gen = 0;
	for (;;) {
		uint64_t g;
		int spins = 0;
		for (;;) {
			g = __atomic_load_n(&p->gen, __ATOMIC_ACQUIRE);
			if (g != my_gen)
				break;
			if (__atomic_load_n(&p->shutdown_tid, __ATOMIC_ACQUIRE) == tid)
				return NULL;
			if (++spins < 100000) {
				__asm__ volatile("" ::: "memory");
			} else if (spins < 102000) {
				syscall0(SYS_YIELD);
			} else {
				usleep(1000);
			}
		}

		pool_run_chunk(p, tid);

		my_gen = g;
		__atomic_fetch_sub(&p->remaining, 1, __ATOMIC_ACQ_REL);
	}
}

static int query_ai_cores(int out_cores[POOL_MAX_THREADS], uint32_t *total_cores_out,
			  uint32_t *ai_mask_out)
{
	sys_info_t info;
	memset(&info, 0, sizeof(info));
	if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info) != 0) {
		if (total_cores_out) *total_cores_out = 0;
		if (ai_mask_out) *ai_mask_out = 0;
		return 0;
	}
	uint32_t nc = info.cores;
	if (nc > MAX_CORE_NUM)
		nc = MAX_CORE_NUM;
	uint32_t ai_mask = info.core_ai_mask;
	const char *env_mask = getenv("K3_AI_MASK");
	if (env_mask && *env_mask)
		ai_mask = (uint32_t)strtoul(env_mask, NULL, 0);
	if (total_cores_out) *total_cores_out = nc;
	if (ai_mask_out) *ai_mask_out = ai_mask;
	int n_ai = 0;
	for (uint32_t i = 0; i < nc; i++) {
		if ((ai_mask & (1U << i)) != 0U && n_ai < POOL_MAX_THREADS)
			out_cores[n_ai++] = (int)i;
	}
	return n_ai;
}

static int pool_init(k3_pool_t *p, int nthreads, int use_ai)
{
	memset(p, 0, sizeof(*p));
	p->shutdown_tid = -1;
	int ai_cores[POOL_MAX_THREADS];
	int n_ai = use_ai ? query_ai_cores(ai_cores, NULL, NULL) : 0;

	if (n_ai > 0) {
		if (nthreads < 1 || nthreads > n_ai)
			nthreads = n_ai;
		p->offload_all = 1;
		p->nthreads = nthreads;
		int spawned = 0;
		for (int i = 0; i < nthreads; i++) {
			pool_arg_t *a = &p->worker_args[i];
			a->pool = p;
			a->tid = i;
			a->bind_core = ai_cores[i];
			if (pthread_create(&p->workers[i], NULL, pool_worker, a) != 0)
				break;
			spawned++;
			int waits = 0;
			while (__atomic_load_n(&p->ready_count, __ATOMIC_ACQUIRE) < spawned) {
				if (++waits < 8192)
					syscall0(SYS_YIELD);
				else
					usleep(1000);
			}
		}
		p->nthreads = spawned;
		if (spawned == 0) {
			p->offload_all = 0;
			p->nthreads = 1;
			return -1;
		}
		return 0;
	}

	if (nthreads < 1)
		nthreads = 1;
	if (nthreads > POOL_MAX_THREADS)
		nthreads = POOL_MAX_THREADS;
	p->offload_all = 0;
	p->nthreads = nthreads;
	p->worker_vlenb = read_vlenb();
	if (nthreads == 1)
		return 0;
	int spawned = 0;
	for (int i = 1; i < nthreads; i++) {
		pool_arg_t *a = &p->worker_args[i];
		a->pool = p;
		a->tid = i;
		a->bind_core = -1;
		if (pthread_create(&p->workers[i], NULL, pool_worker, a) != 0) {
			p->nthreads = i;
			break;
		}
		spawned++;
		int waits = 0;
		while (__atomic_load_n(&p->ready_count, __ATOMIC_ACQUIRE) < spawned) {
			if (++waits < 8192)
				syscall0(SYS_YIELD);
			else
				usleep(1000);
		}
	}
	return 0;
}

static void pool_destroy(k3_pool_t *p)
{
	int start = p->offload_all ? 0 : 1;
	if (p->nthreads <= start) {
		p->nthreads = 0;
		p->offload_all = 0;
		return;
	}
	for (int i = start; i < p->nthreads; i++) {
		__atomic_store_n(&p->shutdown_tid, i, __ATOMIC_RELEASE);
		pthread_join(p->workers[i], NULL);
	}
	p->nthreads = 0;
	p->offload_all = 0;
}

static void pool_parallel_for(int total, int grain, k3ai_task_fn fn,
			      void *ctx, void *pool_ctx)
{
	k3_pool_t *p = (k3_pool_t *)pool_ctx;
	if (!p || p->nthreads <= 0) {
		fn(ctx, 0, total);
		return;
	}
	if (!p->offload_all && (p->nthreads <= 1 || total <= grain)) {
		fn(ctx, 0, total);
		return;
	}
	int max_t = p->nthreads;
	if (p->active_limit > 0 && p->active_limit < max_t)
		max_t = p->active_limit;
	if (!p->offload_all && max_t <= 1) {
		fn(ctx, 0, total);
		return;
	}
	if (grain < 1)
		grain = 1;
	int chunks = (total + grain - 1) / grain;
	int wt = (chunks < max_t) ? chunks : max_t;
	if (wt < 1)
		wt = 1;
	p->fn = fn;
	p->ctx = ctx;
	p->total = total;
	p->grain = grain;
	p->work_threads = wt;
	int remote = p->offload_all ? p->nthreads : (p->nthreads - 1);
	__atomic_store_n(&p->remaining, remote, __ATOMIC_RELAXED);
	uint64_t next_gen = __atomic_load_n(&p->gen, __ATOMIC_RELAXED) + 1;
	__atomic_store_n(&p->gen, next_gen, __ATOMIC_RELEASE);

	if (!p->offload_all)
		pool_run_chunk(p, 0);

	int spins = 0;
	while (__atomic_load_n(&p->remaining, __ATOMIC_ACQUIRE) > 0) {
		if (++spins < 8192) {
			__asm__ volatile("" ::: "memory");
		} else if (spins < 16384) {
			syscall0(SYS_YIELD);
		} else {
			usleep(1000);
			spins = 0;
		}
	}
}

/* ---------------- Deterministic Helpers ---------------- */

static uint32_t rng_s = 0x12345678u;

static uint32_t xorshift32(void)
{
	uint32_t x = rng_s;
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng_s = x;
	return x;
}

static float randf(void)
{
	return ((float)(xorshift32() & 0xFFFFu) / 32768.0f) - 1.0f;
}

static uint16_t f32_to_fp16_sw(float f)
{
	uint32_t x;
	memcpy(&x, &f, 4);
	uint32_t sign = (x >> 16) & 0x8000u;
	int exp = (int)((x >> 23) & 0xFFu) - 127 + 15;
	uint32_t mant = x & 0x7FFFFFu;
	if (exp <= 0)
		return (uint16_t)sign;
	if (exp >= 31)
		return (uint16_t)(sign | 0x7C00u);
	return (uint16_t)(sign | ((uint32_t)exp << 10) | (mant >> 13));
}

static float fp16_to_f32_sw(uint16_t h)
{
	uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
	uint32_t exp  = (h >> 10) & 0x1Fu;
	uint32_t mant = h & 0x3FFu;
	uint32_t bits;
	if (exp == 0) {
		if (mant == 0)
			bits = sign;
		else {
			exp = 1;
			while ((mant & 0x400u) == 0) {
				mant <<= 1;
				exp--;
			}
			mant &= 0x3FFu;
			bits = sign | ((exp + 127 - 15) << 23) | (mant << 13);
		}
	} else if (exp == 31) {
		bits = sign | 0x7F800000u | (mant << 13);
	} else {
		bits = sign | ((exp + 127 - 15) << 23) | (mant << 13);
	}
	float f;
	memcpy(&f, &bits, 4);
	return f;
}

static void fill_f32(float *p, int n, float scale)
{
	for (int i = 0; i < n; i++)
		p[i] = randf() * scale;
}

static void fill_q4k(k3ai_block_q4_k_t *b, int nblocks)
{
	for (int i = 0; i < nblocks; i++) {
		b[i].d = f32_to_fp16_sw(0.02f + 0.01f * (float)(i & 7));
		b[i].dmin = f32_to_fp16_sw(0.01f + 0.005f * (float)(i & 3));
		for (int j = 0; j < 12; j++)
			b[i].scales[j] = (uint8_t)(xorshift32() & 0x3Fu);
		for (int j = 0; j < 128; j++)
			b[i].qs[j] = (uint8_t)(xorshift32() & 0xFFu);
	}
}

static void fill_q5k(k3ai_block_q5_k_t *b, int nblocks)
{
	for (int i = 0; i < nblocks; i++) {
		b[i].d = f32_to_fp16_sw(0.015f + 0.005f * (float)(i & 7));
		b[i].dmin = f32_to_fp16_sw(0.008f + 0.004f * (float)(i & 3));
		for (int j = 0; j < 12; j++)
			b[i].scales[j] = (uint8_t)(xorshift32() & 0x3Fu);
		for (int j = 0; j < 32; j++)
			b[i].qh[j] = (uint8_t)(xorshift32() & 0xFFu);
		for (int j = 0; j < 128; j++)
			b[i].qs[j] = (uint8_t)(xorshift32() & 0xFFu);
	}
}

static void fill_q6k(k3ai_block_q6_k_t *b, int nblocks)
{
	for (int i = 0; i < nblocks; i++) {
		b[i].d = f32_to_fp16_sw(0.01f + 0.004f * (float)(i & 7));
		for (int j = 0; j < 16; j++)
			b[i].scales[j] = (int8_t)((int)(xorshift32() & 31u) - 16);
		for (int j = 0; j < 128; j++)
			b[i].ql[j] = (uint8_t)(xorshift32() & 0xFFu);
		for (int j = 0; j < 64; j++)
			b[i].qh[j] = (uint8_t)(xorshift32() & 0xFFu);
	}
}

static void fill_q8_0(k3ai_block_q8_0_t *b, int nblocks)
{
	for (int i = 0; i < nblocks; i++) {
		b[i].d = f32_to_fp16_sw(0.01f + 0.002f * (float)(i & 7));
		for (int j = 0; j < 32; j++)
			b[i].qs[j] = (int8_t)((int)(xorshift32() % 255u) - 127);
	}
}

static void fill_q4_0(k3ai_block_q4_0_t *b, int nblocks)
{
	for (int i = 0; i < nblocks; i++) {
		b[i].d = f32_to_fp16_sw(0.02f + 0.005f * (float)(i & 7));
		for (int j = 0; j < 16; j++)
			b[i].qs[j] = (uint8_t)(xorshift32() & 0xFFu);
	}
}

static float max_abs_diff(const float *a, const float *b, int n)
{
	float m = 0.0f;
	for (int i = 0; i < n; i++) {
		float d = fabsf(a[i] - b[i]);
		if (d > m)
			m = d;
	}
	return m;
}

static float rel_l2_err(const float *a, const float *b, int n)
{
	double num = 0.0, den = 0.0;
	for (int i = 0; i < n; i++) {
		double d = (double)a[i] - (double)b[i];
		num += d * d;
		den += (double)b[i] * (double)b[i];
	}
	return (den > 0.0) ? (float)sqrt(num / den) : (float)sqrt(num);
}

/* ---------------- Self-Tests ---------------- */

static int n_pass = 0, n_fail = 0;

static void check_tol(const char *name, float err, float tol)
{
	int ok = (err <= tol) && !isnan(err);
	printf("  [%s] %-28s err=%.3e (tol=%.1e)\n",
	       ok ? "PASS" : "FAIL", name, (double)err, (double)tol);
	if (ok)
		n_pass++;
	else
		n_fail++;
}

static void run_selftests(void)
{
	printf("=== 1. Numerical Self-Tests (RVV 1.0 + Zvfh) ===\n");

	/* 1.1 RMSNorm & Add+RMSNorm */
	{
		const int rows = 4, cols = 257;
		float x[4 * 257], b[4 * 257], g[257], s[4 * 257], y[4 * 257], ref[4 * 257];
		fill_f32(x, rows * cols, 2.0f);
		fill_f32(b, rows * cols, 1.5f);
		fill_f32(g, cols, 1.2f);
		k3ai_rmsnorm_f32(x, g, y, rows, cols, 1e-5f);
		for (int r = 0; r < rows; r++) {
			double ss = 0.0;
			for (int j = 0; j < cols; j++) {
				double v = x[r * cols + j];
				ss += v * v;
			}
			float inv = (float)(1.0 / sqrt(ss / cols + 1e-5));
			for (int j = 0; j < cols; j++)
				ref[r * cols + j] = x[r * cols + j] * inv * g[j];
		}
		check_tol("rmsnorm_f32", max_abs_diff(y, ref, rows * cols), 1e-5f);

		k3ai_add_rmsnorm_rows_f32(x, b, s, g, y, rows, cols, 1e-5f);
		for (int r = 0; r < rows; r++) {
			double ss = 0.0;
			for (int j = 0; j < cols; j++) {
				double v = (double)x[r * cols + j] + (double)b[r * cols + j];
				ss += v * v;
			}
			float inv = (float)(1.0 / sqrt(ss / cols + 1e-5));
			for (int j = 0; j < cols; j++)
				ref[r * cols + j] = (x[r * cols + j] + b[r * cols + j]) * inv * g[j];
		}
		check_tol("add_rmsnorm_rows_f32", max_abs_diff(y, ref, rows * cols), 1e-5f);
	}

	/* 1.2 Activations, Softmax, FP16 Zvfh Cast, Argmax */
	{
		const int n = 259;
		float x[259], u[259], y[259], ref[259];
		uint16_t h[259];
		fill_f32(x, n, 3.0f);
		fill_f32(u, n, 2.0f);

		k3ai_silu_mul_f32(x, u, y, n);
		for (int i = 0; i < n; i++)
			ref[i] = (x[i] / (1.0f + expf(-x[i]))) * u[i];
		check_tol("silu_mul_f32", max_abs_diff(y, ref, n), 1e-4f);

		k3ai_gelu_mul_f32(x, u, y, n);
		for (int i = 0; i < n; i++) {
			float v = x[i];
			float t = tanhf(0.7978845608f * (v + 0.044715f * v * v * v));
			ref[i] = 0.5f * v * (1.0f + t) * u[i];
		}
		check_tol("gelu_mul_f32", max_abs_diff(y, ref, n), 1e-4f);

		k3ai_softmax_f32(x, y, 1, n);
		float mx = x[0];
		for (int i = 1; i < n; i++)
			if (x[i] > mx) mx = x[i];
		double sum = 0.0;
		for (int i = 0; i < n; i++) {
			ref[i] = expf(x[i] - mx);
			sum += ref[i];
		}
		for (int i = 0; i < n; i++)
			ref[i] /= (float)sum;
		check_tol("softmax_f32", max_abs_diff(y, ref, n), 1e-5f);

		k3ai_f32_to_f16(x, h, n);
		k3ai_f16_to_f32(h, y, n);
		for (int i = 0; i < n; i++)
			ref[i] = fp16_to_f32_sw(f32_to_fp16_sw(x[i]));
		check_tol("f32<->f16 (Zvfh)", max_abs_diff(y, ref, n), 4e-3f);

		int am = k3ai_argmax_f32(x, n);
		int am_ref = 0;
		for (int i = 1; i < n; i++)
			if (x[i] > x[am_ref]) am_ref = i;
		check_tol("argmax_f32", (float)abs(am - am_ref), 0.0f);
	}

	/* 1.3 Dense GEMV / GEMM (FP32 + FP16 Zvfh + FP16xFP16 IME2) */
	{
		const int M = 18, N = 67, K = 64;
		float *A = (float *)malloc((size_t)M * K * 4);
		uint16_t *A16 = (uint16_t *)malloc((size_t)M * K * 2);
		float *B = (float *)malloc((size_t)K * N * 4);
		uint16_t *B16 = (uint16_t *)malloc((size_t)K * N * 2);
		float *C = (float *)malloc((size_t)M * N * 4);
		float *Ref = (float *)malloc((size_t)M * N * 4);
		fill_f32(A, M * K, 1.0f);
		fill_f32(B, K * N, 1.0f);
		k3ai_f32_to_f16(A, A16, M * K);
		k3ai_f32_to_f16(B, B16, K * N);

		k3ai_gemm_f32(A, B, C, M, N, K, 0);
		for (int m = 0; m < M; m++) {
			for (int n = 0; n < N; n++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += A[m * K + k] * B[k * N + n];
				Ref[m * N + n] = acc;
			}
		}
		check_tol("gemm_f32", max_abs_diff(C, Ref, M * N), 1e-4f);

		k3ai_gemm_f32_f16(A, B16, C, M, N, K, 0);
		for (int m = 0; m < M; m++) {
			for (int n = 0; n < N; n++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += A[m * K + k] * fp16_to_f32_sw(B16[k * N + n]);
				Ref[m * N + n] = acc;
			}
		}
		check_tol("gemm_f32_f16 (Zvfh)", max_abs_diff(C, Ref, M * N), 2e-4f);

		k3ai_gemm_f16(A16, B16, C, M, N, K, 0);
		for (int m = 0; m < M; m++) {
			for (int n = 0; n < N; n++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += fp16_to_f32_sw(A16[m * K + k]) * fp16_to_f32_sw(B16[k * N + n]);
				Ref[m * N + n] = acc;
			}
		}
		check_tol("gemm_f16 (IME2 vfwmadot)", max_abs_diff(C, Ref, M * N), 5e-4f);

		uint16_t *Bp = (uint16_t *)malloc(k3ai_gemm_f16_pack_b_bytes(N, K));
		k3ai_gemm_f16_pack_b(B16, Bp, N, K);
		memset(C, 0, (size_t)M * N * 4);
		k3ai_gemm_f16_packed(A16, Bp, C, M, N, K, 0);
		check_tol("gemm_f16_packed (vpack)", max_abs_diff(C, Ref, M * N), 5e-4f);
		free(Bp);

		free(A); free(A16); free(B); free(B16); free(C); free(Ref);
	}

	/* 1.4 Quantized Q4_K / Q5_K / Q6_K / Q8_0 / Q4_0 GEMV & Prefill GEMM */
	{
		const int M = 32, K = 512, BATCH = 10;
		const int nb_k = K / 256;
		const int nb_32 = K / 32;
		float *X = (float *)malloc((size_t)BATCH * K * 4);
		float *row_f32 = (float *)malloc((size_t)K * 4);
		float *Y = (float *)malloc((size_t)BATCH * M * 4);
		float *Ref = (float *)malloc((size_t)BATCH * M * 4);
		k3ai_block_q8_k_t *Xq8k = (k3ai_block_q8_k_t *)malloc((size_t)BATCH * nb_k * sizeof(*Xq8k));
		k3ai_block_q8_0_t *Xq80 = (k3ai_block_q8_0_t *)malloc((size_t)BATCH * nb_32 * sizeof(*Xq80));
		k3ai_block_q4_k_t *W4k = (k3ai_block_q4_k_t *)malloc((size_t)M * nb_k * sizeof(*W4k));
		k3ai_block_q5_k_t *W5k = (k3ai_block_q5_k_t *)malloc((size_t)M * nb_k * sizeof(*W5k));
		k3ai_block_q6_k_t *W6k = (k3ai_block_q6_k_t *)malloc((size_t)M * nb_k * sizeof(*W6k));
		k3ai_block_q8_0_t *W80 = (k3ai_block_q8_0_t *)malloc((size_t)M * nb_32 * sizeof(*W80));
		k3ai_block_q4_0_t *W40 = (k3ai_block_q4_0_t *)malloc((size_t)M * nb_32 * sizeof(*W40));

		fill_f32(X, BATCH * K, 1.0f);
		for (int t = 0; t < BATCH; t++) {
			k3ai_quantize_q8k_f32(X + t * K, Xq8k + t * nb_k, K);
			k3ai_quantize_q8_0_f32(X + t * K, Xq80 + t * nb_32, K);
		}
		fill_q4k(W4k, M * nb_k);
		fill_q5k(W5k, M * nb_k);
		fill_q6k(W6k, M * nb_k);
		fill_q8_0(W80, M * nb_32);
		fill_q4_0(W40, M * nb_32);

		/* Q4_K */
		for (int r = 0; r < M; r++) {
			k3ai_q4k_dequant_row(W4k, r, row_f32, K);
			for (int t = 0; t < BATCH; t++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += row_f32[k] * X[t * K + k];
				Ref[t * M + r] = acc;
			}
		}
		k3ai_q4k_gemv_f32(W4k, X, Y, M, K);
		check_tol("q4k_gemv_f32", max_abs_diff(Y, Ref, M), 5e-4f);
		k3ai_q4k_gemv_q8k(W4k, Xq8k, Y, M, K);
		check_tol("q4k_gemv_q8k (rel L2)", rel_l2_err(Y, Ref, M), 2e-2f);
		k3ai_q4k_gemm_q8k(W4k, Xq8k, Y, BATCH, M, K);
		check_tol("q4k_gemm_q8k (rel L2)", rel_l2_err(Y, Ref, BATCH * M), 2e-2f);

		/* Repacked Q4_K IME2 i4 (M1 Decode + M4 Prefill) */
		{
			void *W4k_rp = malloc(k3ai_q4k_repack_ime2_bytes(M, K));
			k3ai_q4k_repack_ime2(W4k, W4k_rp, M, K);
			k3ai_q4k_gemv_repacked_ime2(W4k_rp, Xq8k, Y, M, K);
			check_tol("q4k_gemv_repack (IME2 i4)", rel_l2_err(Y, Ref, M), 2e-2f);
			k3ai_q4k_gemm_repacked_ime2(W4k_rp, Xq8k, Y, BATCH, M, K);
			check_tol("q4k_gemm_repack (IME2 i4)", rel_l2_err(Y, Ref, BATCH * M), 2e-2f);
			free(W4k_rp);
		}

		/* Q5_K */
		for (int r = 0; r < M; r++) {
			k3ai_q5k_dequant_row(W5k, r, row_f32, K);
			float acc = 0.0f;
			for (int k = 0; k < K; k++) acc += row_f32[k] * X[k];
			Ref[r] = acc;
		}
		k3ai_q5k_gemv_q8k(W5k, Xq8k, Y, M, K);
		check_tol("q5k_gemv_q8k (rel L2)", rel_l2_err(Y, Ref, M), 2e-2f);

		/* Q6_K */
		for (int r = 0; r < M; r++) {
			k3ai_q6k_dequant_row(W6k, r, row_f32, K);
			for (int t = 0; t < BATCH; t++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += row_f32[k] * X[t * K + k];
				Ref[t * M + r] = acc;
			}
		}
		k3ai_q6k_gemv_f32(W6k, X, Y, M, K);
		check_tol("q6k_gemv_f32", max_abs_diff(Y, Ref, M), 1e-4f);
		k3ai_q6k_gemv_q8k(W6k, Xq8k, Y, M, K);
		check_tol("q6k_gemv_q8k (rel L2)", rel_l2_err(Y, Ref, M), 2e-2f);
		k3ai_q6k_gemm_q8k(W6k, Xq8k, Y, BATCH, M, K);
		check_tol("q6k_gemm_q8k (rel L2)", rel_l2_err(Y, Ref, BATCH * M), 2e-2f);

		/* Q8_0 & Q4_0 */
		for (int r = 0; r < M; r++) {
			k3ai_q8_0_dequant_row(W80, r, row_f32, K);
			for (int t = 0; t < BATCH; t++) {
				float acc = 0.0f;
				for (int k = 0; k < K; k++)
					acc += row_f32[k] * X[t * K + k];
				Ref[t * M + r] = acc;
			}
		}
		k3ai_q8_0_gemv_q8_0(W80, Xq80, Y, M, K);
		check_tol("q8_0_gemv_q8_0 (rel L2)", rel_l2_err(Y, Ref, M), 2e-2f);
		k3ai_q8_0_gemm_q8_0(W80, Xq80, Y, BATCH, M, K);
		check_tol("q8_0_gemm_q8_0 (rel L2)", rel_l2_err(Y, Ref, BATCH * M), 2e-2f);

		for (int r = 0; r < M; r++) {
			k3ai_q4_0_dequant_row(W40, r, row_f32, K);
			float acc = 0.0f;
			for (int k = 0; k < K; k++) acc += row_f32[k] * X[k];
			Ref[r] = acc;
		}
		k3ai_q4_0_gemv_q8_0(W40, Xq80, Y, M, K);
		check_tol("q4_0_gemv_q8_0 (rel L2)", rel_l2_err(Y, Ref, M), 2e-2f);

		{
			size_t rbytes = k3ai_q4k_repack_ime2_bytes(M, K);
			void *Wrep = malloc(rbytes + 64);
			size_t r40_bytes = k3ai_q4_0_repack_ime2_bytes(M, K);
			void *Wrep40 = malloc(r40_bytes + 64);
			void *Wrep40_a = (void *)(((uintptr_t)Wrep40 + 63) & ~(uintptr_t)63);
			k3ai_q4_0_repack_ime2(W40, Wrep40_a, M, K);
			k3ai_q4_0_gemv_repacked_ime2(Wrep40_a, Xq8k, Y, M, K);
			check_tol("q4_0_gemv_repack (576B i4)", rel_l2_err(Y, Ref, M), 2e-2f);
			float *Y3_0 = (float *)malloc((size_t)M * 4);
			float *Y3_1 = (float *)malloc((size_t)M * 4);
			k3ai_q4_0_gemv3_repacked_ime2(Wrep40_a, M, Y3_0, Wrep40_a, M, Y3_1, NULL, 0, NULL, Xq8k, K);
			check_tol("q4_0_gemv3_repack (1-bar)", max_abs_diff(Y3_0, Y, M) + max_abs_diff(Y3_1, Y, M), 1e-6f);
			{
				const int B25 = 25;
				float *Xb = (float *)malloc((size_t)B25 * K * 4);
				float *Yb = (float *)malloc((size_t)B25 * M * 4);
				float *Rb = (float *)malloc((size_t)B25 * M * 4);
				k3ai_block_q8_k_t *Xq = (k3ai_block_q8_k_t *)malloc((size_t)B25 * (K / 256) * sizeof(*Xq));
				fill_f32(Xb, B25 * K, 1.0f);
				k3ai_quantize_q8k_batch_f32(Xb, Xq, B25, K);
				for (int b = 0; b < B25; b++)
					k3ai_q4_0_gemv_repacked_ime2(Wrep40_a, Xq + (size_t)b * (K / 256), Rb + (size_t)b * M, M, K);
				k3ai_q4_0_gemm_repacked_ime2(Wrep40_a, Xq, Yb, 8, M, K);
				check_tol("q4_0_gemm_hp (M=8)", rel_l2_err(Yb, Rb, 8 * M), 5e-3f);
				size_t ahp_sz = k3ai_q4_0_pack_a_hp_bytes(B25, K);
				void *ahp_raw = malloc(ahp_sz + 64);
				void *ahp = (void *)(((uintptr_t)ahp_raw + 63) & ~(uintptr_t)63);
				k3ai_q4_0_pack_a_hp_q8k(Xq, ahp, B25, K);
				k3ai_q4_0_gemm_repacked_hp_ime2(Wrep40_a, ahp, Xq, Yb, B25, M, K);
				check_tol("q4_0_gemm_hp (M=25 m16+m8)", rel_l2_err(Yb, Rb, B25 * M), 5e-3f);
				free(ahp_raw);
				free(Xb); free(Yb); free(Rb); free(Xq);
			}
			free(Y3_0); free(Y3_1); free(Wrep40);

			void *Wrep_a = (void *)(((uintptr_t)Wrep + 63) & ~(uintptr_t)63);

			const int nb32 = K / 32;
			k3ai_block_q4_1_t *W41 = (k3ai_block_q4_1_t *)malloc((size_t)M * nb32 * sizeof(*W41));
			for (int i = 0; i < M * nb32; i++) {
				W41[i].d = f32_to_fp16_sw(0.05f + 0.05f * fabsf(randf()));
				W41[i].m = f32_to_fp16_sw(0.25f * randf());
				for (int j = 0; j < 16; j++)
					W41[i].qs[j] = (uint8_t)(xorshift32() & 0xFFu);
			}
			k3ai_q4_1_gemv_f32(W41, X, Ref, M, K);
			k3ai_q4_1_repack_ime2(W41, Wrep_a, M, K);
			k3ai_q4k_gemv_repacked_ime2(Wrep_a, Xq8k, Y, M, K);
			check_tol("q4_1_gemv_repack (IME2 i4)", rel_l2_err(Y, Ref, M), 2e-2f);
			free(W41);
			free(Wrep);
		}

		/* Unified IME2 i8 repacked Q6_K, Q5_K, Q8_0 (GEMV + GEMM B=4) */
		{
			size_t r8_bytes = k3ai_q8_repack_ime2_bytes(M, K);
			void *Wrep8 = malloc(r8_bytes + 64);
			void *Wrep8_a = (void *)(((uintptr_t)Wrep8 + 63) & ~(uintptr_t)63);
			const int B = 4;
			float *Xb = (float *)malloc((size_t)B * K * 4);
			float *Yb = (float *)malloc((size_t)B * M * 4);
			float *Refb = (float *)malloc((size_t)B * M * 4);
			k3ai_block_q8_k_t *Xb_q8 = (k3ai_block_q8_k_t *)malloc((size_t)B * (K / 256) * sizeof(*Xb_q8));
			fill_f32(Xb, B * K, 1.0f);
			for (int b = 0; b < B; b++)
				k3ai_quantize_q8k_f32(Xb + (size_t)b * K, Xb_q8 + (size_t)b * (K / 256), K);

			/* Q6_K (8-bit tile + compact 6-bit tile!) */
			k3ai_q6k_gemv_f32(W6k, X, Ref, M, K);
			k3ai_q6k_repack_ime2(W6k, Wrep8_a, M, K);
			k3ai_q8_gemv_repacked_ime2(Wrep8_a, Xq8k, Y, M, K, 0);
			check_tol("q6k_gemv_repack (IME2 i8)", rel_l2_err(Y, Ref, M), 2e-2f);
			for (int b = 0; b < B; b++)
				k3ai_q6k_gemv_f32(W6k, Xb + (size_t)b * K, Refb + (size_t)b * M, M, K);
			k3ai_q8_gemm_repacked_ime2(Wrep8_a, Xb_q8, Yb, B, M, K, 0);
			check_tol("q6k_gemm_repack (IME2 i8)", rel_l2_err(Yb, Refb, B * M), 2e-2f);

			void *Wrep6c = malloc(k3ai_q6k_compact_repack_bytes(M, K) + 64);
			void *Wrep6c_a = (void *)(((uintptr_t)Wrep6c + 63) & ~(uintptr_t)63);
			k3ai_q6k_compact_repack_ime2(W6k, Wrep6c_a, M, K);
			k3ai_q6k_gemv_q8k(W6k, Xq8k, Ref, M, K);
			k3ai_q6k_gemv_compact_ime2(Wrep6c_a, Xq8k, Y, M, K);
			check_tol("q6k_gemv_compact (IME2 6b)", rel_l2_err(Y, Ref, M), 1e-4f);
			k3ai_q6k_gemm_compact_ime2(Wrep6c_a, Xb_q8, Yb, B, M, K);
			check_tol("q6k_gemm_compact (IME2 6b)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
			free(Wrep6c);

			/* Q4_K vmadot.hp M=8 */
			{
				void *Wrep4k = malloc(k3ai_q4k_repack_ime2_bytes(M, K) + 64);
				void *Wrep4k_a = (void *)(((uintptr_t)Wrep4k + 63) & ~(uintptr_t)63);
				void *Ahp4k = malloc(k3ai_q4k_pack_a_hp_bytes(B, K) + 64);
				void *Ahp4k_a = (void *)(((uintptr_t)Ahp4k + 63) & ~(uintptr_t)63);
				k3ai_q4k_repack_ime2(W4k, Wrep4k_a, M, K);
				k3ai_q4k_pack_a_hp_q8k(Xb_q8, Ahp4k_a, B, K);
				for (int b = 0; b < B; b++)
					k3ai_q4k_gemv_f32(W4k, Xb + (size_t)b * K, Refb + (size_t)b * M, M, K);
				k3ai_q4k_gemm_repacked_hp_ime2(Wrep4k_a, Ahp4k_a, Xb_q8, Yb, B, M, K);
				check_tol("q4k_gemm_hp (IME2 hp)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
				free(Wrep4k); free(Ahp4k);
			}

			/* Q5_K (int32 + vmadot.hp) */
			void *Ahp8 = malloc(k3ai_q8_pack_a_hp_bytes(B, K) + 64);
			void *Ahp8_a = (void *)(((uintptr_t)Ahp8 + 63) & ~(uintptr_t)63);
			k3ai_q8_pack_a_hp_q8k(Xb_q8, Ahp8_a, B, K);
			k3ai_q5k_gemv_f32(W5k, X, Ref, M, K);
			k3ai_q5k_repack_ime2(W5k, Wrep8_a, M, K);
			k3ai_q8_gemv_repacked_ime2(Wrep8_a, Xq8k, Y, M, K, 1);
			check_tol("q5k_gemv_repack (IME2 i8)", rel_l2_err(Y, Ref, M), 2e-2f);
			for (int b = 0; b < B; b++)
				k3ai_q5k_gemv_f32(W5k, Xb + (size_t)b * K, Refb + (size_t)b * M, M, K);
			k3ai_q8_gemm_repacked_ime2(Wrep8_a, Xb_q8, Yb, B, M, K, 1);
			check_tol("q5k_gemm_repack (IME2 i8)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
			k3ai_q8_gemm_repacked_hp_ime2(Wrep8_a, Ahp8_a, Xb_q8, Yb, B, M, K, 1);
			check_tol("q5k_gemm_hp (IME2 hp)", rel_l2_err(Yb, Refb, B * M), 2e-2f);

			/* Compact 5-bit Q5_K (GEMV + GEMM) */
			{
				void *Wrep5c = malloc(k3ai_q5k_compact_repack_bytes(M, K) + 64);
				void *Wrep5c_a = (void *)(((uintptr_t)Wrep5c + 63) & ~(uintptr_t)63);
				void *A5c = malloc(k3ai_q5k_compact_pack_a_bytes(B, K) + 64);
				void *A5c_a = (void *)(((uintptr_t)A5c + 63) & ~(uintptr_t)63);
				k3ai_q5k_compact_repack_ime2(W5k, Wrep5c_a, M, K);
				k3ai_q5k_gemv_q8k(W5k, Xq8k, Ref, M, K);
				k3ai_q5k_gemv_compact_ime2(Wrep5c_a, Xq8k, Y, M, K);
				check_tol("q5k_gemv_compact (IME2 5b)", rel_l2_err(Y, Ref, M), 1e-4f);
				k3ai_q5k_compact_pack_a_q8k(Xb_q8, A5c_a, B, K);
				k3ai_q5k_gemm_compact_a_ime2(Wrep5c_a, A5c_a, Xb_q8, Yb, B, M, K);
				check_tol("q5k_gemm_compact (IME2 5b)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
				free(Wrep5c); free(A5c);
			}

			/* Q8_0 (int32 + vmadot.hp + narrow M=16 K-split) */
			k3ai_q8_0_gemv_q8_0(W80, Xq80, Ref, M, K);
			k3ai_q8_0_repack_ime2(W80, Wrep8_a, M, K);
			k3ai_q8_gemv_repacked_ime2(Wrep8_a, Xq8k, Y, M, K, 1);
			check_tol("q8_0_gemv_repack (IME2 i8)", rel_l2_err(Y, Ref, M), 2e-2f);
			{
				const int Mn = 16, Kn = 1024;
				k3ai_block_q8_0_t *W8n = (k3ai_block_q8_0_t *)malloc((size_t)Mn * (Kn / 32) * sizeof(*W8n));
				float *Xn = (float *)malloc((size_t)Kn * 4);
				float *Yn = (float *)malloc((size_t)Mn * 4);
				float *Rn = (float *)malloc((size_t)Mn * 4);
				k3ai_block_q8_k_t *Xq8kn = (k3ai_block_q8_k_t *)malloc((size_t)(Kn / 256) * sizeof(*Xq8kn));
				k3ai_block_q8_0_t *Xq80n = (k3ai_block_q8_0_t *)malloc((size_t)(Kn / 32) * sizeof(*Xq80n));
				void *Wrep8n = malloc(k3ai_q8_repack_ime2_bytes(Mn, Kn) + 64);
				void *Wrep8n_a = (void *)(((uintptr_t)Wrep8n + 63) & ~(uintptr_t)63);
				fill_f32(Xn, Kn, 1.0f);
				for (int i = 0; i < Mn * (Kn / 32); i++) {
					float dv = 0.05f + 0.01f * (float)(i & 7);
					uint16_t d16;
					k3ai_f32_to_f16(&dv, &d16, 1);
					W8n[i].d = d16;
					for (int j = 0; j < 32; j++)
						W8n[i].qs[j] = (int8_t)((int)(xorshift32() & 0x7Fu) - 64);
				}
				k3ai_quantize_q8k_f32(Xn, Xq8kn, Kn);
				k3ai_quantize_q8_0_f32(Xn, Xq80n, Kn);
				k3ai_q8_0_gemv_q8_0(W8n, Xq80n, Rn, Mn, Kn);
				k3ai_q8_0_repack_ime2(W8n, Wrep8n_a, Mn, Kn);
				k3ai_q8_gemv_repacked_ime2(Wrep8n_a, Xq8kn, Yn, Mn, Kn, 1);
				check_tol("q8_0_gemv_ksplit (M=16)", rel_l2_err(Yn, Rn, Mn), 2e-2f);
				free(W8n); free(Xn); free(Yn); free(Rn); free(Xq8kn); free(Xq80n); free(Wrep8n);
			}
			for (int b = 0; b < B; b++) {
				k3ai_block_q8_0_t *tmp80 = (k3ai_block_q8_0_t *)malloc((size_t)(K / 32) * sizeof(*tmp80));
				k3ai_quantize_q8_0_f32(Xb + (size_t)b * K, tmp80, K);
				k3ai_q8_0_gemv_q8_0(W80, tmp80, Refb + (size_t)b * M, M, K);
				free(tmp80);
			}
			k3ai_q8_gemm_repacked_ime2(Wrep8_a, Xb_q8, Yb, B, M, K, 1);
			check_tol("q8_0_gemm_repack (IME2 i8)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
			k3ai_q8_gemm_repacked_hp_ime2(Wrep8_a, Ahp8_a, Xb_q8, Yb, B, M, K, 0);
			check_tol("q8_0_gemm_hp (IME2 hp)", rel_l2_err(Yb, Refb, B * M), 2e-2f);
			free(Ahp8);

			free(Xb); free(Yb); free(Refb); free(Xb_q8);
			free(Wrep8);
		}

		free(X); free(row_f32); free(Y); free(Ref);
		free(Xq8k); free(Xq80);
		free(W4k); free(W5k); free(W6k); free(W80); free(W40);
	}

	/* 1.5 GQA Attention (FP32 + FP16-KV Zvfh + Softcap + Sliding Window) */
	{
		const int H = 8, KV = 2, D = 64, SEQ = 64;
		float *Q = (float *)malloc((size_t)H * D * 4);
		float *K = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *V = (float *)malloc((size_t)SEQ * KV * D * 4);
		uint16_t *K16 = (uint16_t *)malloc((size_t)SEQ * KV * D * 2);
		uint16_t *V16 = (uint16_t *)malloc((size_t)SEQ * KV * D * 2);
		float *O32 = (float *)malloc((size_t)H * D * 4);
		float *O16 = (float *)malloc((size_t)H * D * 4);
		fill_f32(Q, H * D, 0.5f);
		fill_f32(K, SEQ * KV * D, 0.5f);
		fill_f32(V, SEQ * KV * D, 0.5f);
		k3ai_f32_to_f16(K, K16, SEQ * KV * D);
		k3ai_f32_to_f16(V, V16, SEQ * KV * D);
		float scale = 1.0f / sqrtf((float)D);

		k3ai_attention_gqa_rows_f32(Q, K, V, O32, 1, H, KV, D, SEQ - 1, scale, 50.0f, 32);
		k3ai_attention_decode_gqa_f16kv(Q, K16, V16, O16, H, KV, D, SEQ, scale, 50.0f, 32);
		check_tol("gqa_f16kv vs f32 (cap+win)", max_abs_diff(O16, O32, H * D), 3e-3f);

		free(Q); free(K); free(V); free(K16); free(V16); free(O32); free(O16);
	}
	{
		const int T = 45, H = 16, KV = 8, D = 128, pos0 = 7, SEQ = pos0 + T;
		float *Q = (float *)malloc((size_t)T * H * D * 4);
		float *K = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *V = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *O_tiled = (float *)malloc((size_t)T * H * D * 4);
		float *O_ref   = (float *)malloc((size_t)T * H * D * 4);
		fill_f32(Q, T * H * D, 0.5f);
		fill_f32(K, SEQ * KV * D, 0.5f);
		fill_f32(V, SEQ * KV * D, 0.5f);
		float scale = 1.0f / sqrtf((float)D);
		k3ai_attention_gqa_rows_f32(Q, K, V, O_tiled, T, H, KV, D, pos0, scale, 0.0f, 0);
		for (int t = 0; t < T; t++)
			k3ai_attention_gqa_rows_f32(Q + (size_t)t * H * D, K, V,
						    O_ref + (size_t)t * H * D, 1, H, KV, D, pos0 + t, scale, 0.0f, 0);
		check_tol("gqa_rows_tiled (T=45 hd=128)", max_abs_diff(O_tiled, O_ref, T * H * D),
			  k3ai_get_ime2() ? 5e-3f : 5e-4f);
		/* Also check decode M=1 (attn_gqa2_hd128_worker) against independent scalar reference! */
		{
			float *O_dec = O_ref + (size_t)(T - 1) * H * D;
			const float *q_last = Q + (size_t)(T - 1) * H * D;
			float *O_sc = (float *)malloc((size_t)H * D * 4);
			float *sc = (float *)malloc((size_t)SEQ * 4);
			for (int h = 0; h < H; h++) {
				int kvh = (h * KV) / H;
				float mx = -1e30f;
				for (int p = 0; p < SEQ; p++) {
					float s = 0.0f;
					for (int d = 0; d < D; d++)
						s += q_last[h * D + d] * K[(p * KV + kvh) * D + d];
					sc[p] = s * scale;
					if (sc[p] > mx) mx = sc[p];
				}
				float sum = 0.0f;
				for (int p = 0; p < SEQ; p++) { sc[p] = expf(sc[p] - mx); sum += sc[p]; }
				for (int d = 0; d < D; d++) {
					float o = 0.0f;
					for (int p = 0; p < SEQ; p++) o += sc[p] * V[(p * KV + kvh) * D + d];
					O_sc[h * D + d] = o / sum;
				}
			}
			check_tol("gqa2_hd128_decode vs scalar", max_abs_diff(O_dec, O_sc, H * D), 5e-4f);
			free(O_sc); free(sc);
		}
		free(Q); free(K); free(V); free(O_tiled); free(O_ref);
	}
	/* 1.5b FlashDecoding (8-core GQA split-K) + Qwen3.5-2B IME2 FlashAttention Prefill (cap+win) */
	{
		const int H = 8, KV = 2, D = 256, SEQ = 517;
		float *Q = (float *)malloc((size_t)H * D * 4);
		float *K = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *V = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *O_fd = (float *)malloc((size_t)H * D * 4);
		float *O_sc = (float *)malloc((size_t)H * D * 4);
		float *sc = (float *)malloc((size_t)SEQ * 4);
		fill_f32(Q, H * D, 0.5f);
		fill_f32(K, SEQ * KV * D, 0.5f);
		fill_f32(V, SEQ * KV * D, 0.5f);
		float scale = 1.0f / sqrtf((float)D);
		k3ai_attention_gqa_rows_f32(Q, K, V, O_fd, 1, H, KV, D, SEQ - 1, scale, 0.0f, 0);
		for (int h = 0; h < H; h++) {
			int kvh = (h * KV) / H;
			float mx = -1e30f;
			for (int p = 0; p < SEQ; p++) {
				float s = 0.0f;
				for (int d = 0; d < D; d++)
					s += Q[h * D + d] * K[(p * KV + kvh) * D + d];
				sc[p] = s * scale;
				if (sc[p] > mx) mx = sc[p];
			}
			float sum = 0.0f;
			for (int p = 0; p < SEQ; p++) { sc[p] = expf(sc[p] - mx); sum += sc[p]; }
			for (int d = 0; d < D; d++) {
				float o = 0.0f;
				for (int p = 0; p < SEQ; p++) o += sc[p] * V[(p * KV + kvh) * D + d];
				O_sc[h * D + d] = o / sum;
			}
		}
		check_tol("gqa_flash_decode (H8/2 S517)", max_abs_diff(O_fd, O_sc, H * D), 5e-4f);

		/* Also verify Qwen3.5-2B prefill geometry (T=15, pos0=37, H=8/2, D=256, cap+win) */
		const int T = 15, pos0 = 37;
		float *Qp = (float *)malloc((size_t)T * H * D * 4);
		float *Op = (float *)malloc((size_t)T * H * D * 4);
		float *Or = (float *)malloc((size_t)T * H * D * 4);
		fill_f32(Qp, T * H * D, 0.5f);
		k3ai_attention_gqa_rows_f32(Qp, K, V, Op, T, H, KV, D, pos0, scale, 50.0f, 32);
		for (int t = 0; t < T; t++)
			k3ai_attention_gqa_rows_f32(Qp + (size_t)t * H * D, K, V,
						    Or + (size_t)t * H * D, 1, H, KV, D, pos0 + t, scale, 50.0f, 32);
		check_tol("gqa_prefill_gqa4 (D256 cap+w)", max_abs_diff(Op, Or, T * H * D),
			  k3ai_get_ime2() ? 5e-3f : 5e-4f);
		free(Qp); free(Op); free(Or);
		free(Q); free(K); free(V); free(O_fd); free(O_sc); free(sc);
	}
	/* 1.5c Long-context >4096 FlashDecoding (no 4096 stack cap!) */
	{
		const int H = 4, KV = 2, D = 128, SEQ = 4205;
		float *Q = (float *)malloc((size_t)H * D * 4);
		float *K = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *V = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *O_fd = (float *)malloc((size_t)H * D * 4);
		float *O_sc = (float *)malloc((size_t)H * D * 4);
		float *sc = (float *)malloc((size_t)SEQ * 4);
		fill_f32(Q, H * D, 0.4f);
		fill_f32(K, SEQ * KV * D, 0.4f);
		fill_f32(V, SEQ * KV * D, 0.4f);
		float scale = 1.0f / sqrtf((float)D);
		k3ai_attention_gqa_rows_f32(Q, K, V, O_fd, 1, H, KV, D, SEQ - 1, scale, 0.0f, 0);
		for (int h = 0; h < H; h++) {
			int kvh = (h * KV) / H;
			float mx = -1e30f;
			for (int p = 0; p < SEQ; p++) {
				float s = 0.0f;
				for (int d = 0; d < D; d++)
					s += Q[h * D + d] * K[(p * KV + kvh) * D + d];
				sc[p] = s * scale;
				if (sc[p] > mx) mx = sc[p];
			}
			float sum = 0.0f;
			for (int p = 0; p < SEQ; p++) { sc[p] = expf(sc[p] - mx); sum += sc[p]; }
			for (int d = 0; d < D; d++) {
				float o = 0.0f;
				for (int p = 0; p < SEQ; p++) o += sc[p] * V[(p * KV + kvh) * D + d];
				O_sc[h * D + d] = o / sum;
			}
		}
		check_tol("gqa_flash_decode (>4K S4205)", max_abs_diff(O_fd, O_sc, H * D), 5e-4f);
		free(Q); free(K); free(V); free(O_fd); free(O_sc); free(sc);
	}
	/* 1.5d FP16-KV FlashAttention-2 Prefill (8x Q-block IME2) + 8-core FP16-KV FlashDecoding */
	{
		const int T = 64, H = 8, KV = 2, D = 256, pos0 = 128, SEQ = pos0 + T;
		float *Q = (float *)malloc((size_t)T * H * D * 4);
		float *K = (float *)malloc((size_t)SEQ * KV * D * 4);
		float *V = (float *)malloc((size_t)SEQ * KV * D * 4);
		uint16_t *K16 = (uint16_t *)malloc((size_t)SEQ * KV * D * 2);
		uint16_t *V16 = (uint16_t *)malloc((size_t)SEQ * KV * D * 2);
		float *O_pre = (float *)malloc((size_t)T * H * D * 4);
		float *O_ref = (float *)malloc((size_t)T * H * D * 4);
		float *O_dec = (float *)malloc((size_t)H * D * 4);
		fill_f32(Q, T * H * D, 0.5f);
		fill_f32(K, SEQ * KV * D, 0.5f);
		fill_f32(V, SEQ * KV * D, 0.5f);
		k3ai_f32_to_f16(K, K16, SEQ * KV * D);
		k3ai_f32_to_f16(V, V16, SEQ * KV * D);
		float scale = 1.0f / sqrtf((float)D);
		k3ai_attention_gqa_rows_f16kv(Q, K16, V16, O_pre, T, H, KV, D, pos0, scale, 0.0f, 0);
		for (int t = 0; t < T; t++)
			k3ai_attention_gqa_rows_f32(Q + (size_t)t * H * D, K, V,
						    O_ref + (size_t)t * H * D, 1, H, KV, D, pos0 + t, scale, 0.0f, 0);
		check_tol("gqa_f16kv_prefill (T64 D256)", max_abs_diff(O_pre, O_ref, T * H * D), 3e-3f);
		k3ai_attention_gqa_rows_f16kv(Q + (size_t)(T - 1) * H * D, K16, V16, O_dec,
					      1, H, KV, D, pos0 + T - 1, scale, 0.0f, 0);
		check_tol("gqa_f16kv_flash_dec (D256)", max_abs_diff(O_dec, O_ref + (size_t)(T - 1) * H * D, H * D), 3e-3f);
		free(Q); free(K); free(V); free(K16); free(V16); free(O_pre); free(O_ref); free(O_dec);
	}

	/* 1.6 Qwen3.5 Native Ops (sigmoid_mul, ssm_conv_silu, gdn_step, rope_neox_part) */
	{
		const int T = 20, C = 128, K = 4, km = K - 1;
		float *x = (float *)malloc((size_t)T * C * 4);
		float *g = (float *)malloc((size_t)T * C * 4);
		float *y = (float *)malloc((size_t)T * C * 4);
		float *ref = (float *)malloc((size_t)T * C * 4);
		fill_f32(x, T * C, 1.0f);
		fill_f32(g, T * C, 1.0f);
		for (int i = 0; i < T * C; i++)
			ref[i] = x[i] / (1.0f + expf(-g[i]));
		k3ai_sigmoid_mul_f32(x, g, y, T * C);
		check_tol("sigmoid_mul_f32", max_abs_diff(y, ref, T * C), 1e-5f);

		float *st1 = (float *)malloc((size_t)C * km * 4);
		float *st2 = (float *)malloc((size_t)C * km * 4);
		float *wc = (float *)malloc((size_t)C * K * 4);
		fill_f32(st1, C * km, 0.5f);
		memcpy(st2, st1, (size_t)C * km * 4);
		fill_f32(wc, C * K, 0.5f);
		for (int t = 0; t < T; t++)
			k3ai_ssm_conv_silu_f32(x + t * C, st1, wc, ref + t * C, NULL, 1, C, K);
		memcpy(y, x, (size_t)T * C * 4);
		k3ai_ssm_conv_silu_f32(y, st2, wc, y, NULL, T, C, K); /* in-place alias test! */
		check_tol("ssm_conv_silu (T=20 in-place)", max_abs_diff(y, ref, T * C), 1e-5f);
		check_tol("ssm_conv_silu state", max_abs_diff(st2, st1, C * km), 1e-6f);
		free(x); free(g); free(y); free(ref); free(st1); free(st2); free(wc);

		const int Hk = 4, Hv = 8, S = 128;
		int qkv_d = (2 * Hk + Hv) * S;
		float *qkv = (float *)malloc((size_t)T * qkv_d * 4);
		float *al = (float *)malloc((size_t)T * Hv * 4);
		float *be = (float *)malloc((size_t)T * Hv * 4);
		float *dt = (float *)malloc((size_t)Hv * 4);
		float *aa = (float *)malloc((size_t)Hv * 4);
		float *gs1 = (float *)calloc((size_t)Hv * S * S, 4);
		float *gs2 = (float *)calloc((size_t)Hv * S * S, 4);
		float *go1 = (float *)malloc((size_t)T * Hv * S * 4);
		float *go2 = (float *)malloc((size_t)T * Hv * S * 4);
		fill_f32(qkv, T * qkv_d, 0.5f);
		fill_f32(al, T * Hv, 0.5f);
		fill_f32(be, T * Hv, 0.5f);
		fill_f32(dt, Hv, 0.5f);
		for (int h = 0; h < Hv; h++) aa[h] = -0.1f * (float)(h + 1);
		for (int t = 0; t < T; t++)
			k3ai_gdn_step_f32(qkv + (size_t)t * qkv_d, al + (size_t)t * Hv,
					  be + (size_t)t * Hv, dt, aa, gs1,
					  go1 + (size_t)t * Hv * S, NULL, 1, Hk, Hv, S, 1e-6f);
		k3ai_gdn_step_f32(qkv, al, be, dt, aa, gs2, go2, NULL, T, Hk, Hv, S, 1e-6f);
		check_tol("gdn_step (T=20 vs T=1)", max_abs_diff(go2, go1, T * Hv * S), 1e-5f);
		check_tol("gdn_step state", max_abs_diff(gs2, gs1, Hv * S * S), 1e-5f);
		/* Independent scalar check on head 0, step 0..T-1 */
		{
			float *gs_sc = (float *)calloc((size_t)S * S, 4);
			float *go_sc = (float *)malloc((size_t)T * S * 4);
			float sc_f = 1.0f / sqrtf((float)S);
			for (int t = 0; t < T; t++) {
				const float *qp = qkv + (size_t)t * qkv_d;
				const float *kp = qp + (size_t)Hk * S;
				const float *vp = qkv + (size_t)t * qkv_d + (size_t)(2 * Hk) * S;
				float x_a = al[t * Hv] + dt[0];
				float sp = x_a > 20.0f ? x_a : logf(1.0f + expf(x_a));
				float dec = expf(sp * aa[0]);
				float b_v = 1.0f / (1.0f + expf(-be[t * Hv]));
				float qq = 0.0f, kk = 0.0f;
				for (int i = 0; i < S; i++) { qq += qp[i]*qp[i]; kk += kp[i]*kp[i]; }
				float qn = 1.0f / sqrtf(qq + 1e-6f), kn = 1.0f / sqrtf(kk + 1e-6f);
				for (int j = 0; j < S; j++) {
					float *col = gs_sc + (size_t)j * S;
					float sk = 0.0f;
					for (int i = 0; i < S; i++) { col[i] *= dec; sk += col[i] * (kp[i] * kn); }
					float dv = (vp[j] - sk) * b_v, o = 0.0f;
					for (int i = 0; i < S; i++) { col[i] += dv * (kp[i] * kn); o += col[i] * (qp[i] * qn); }
					go_sc[t * S + j] = o * sc_f;
				}
			}
			float gdn_err = 0.0f;
			for (int t = 0; t < T; t++) {
				float e = max_abs_diff(go2 + (size_t)t * Hv * S, go_sc + t * S, S);
				if (e > gdn_err) gdn_err = e;
			}
			check_tol("gdn_step vs scalar (S=128)", gdn_err, 5e-5f);
			free(gs_sc); free(go_sc);
		}
		free(qkv); free(al); free(be); free(dt); free(aa);
		free(gs1); free(gs2); free(go1); free(go2);
	}

	/* Pre-packed 64-pos IME2 FP16-KV FlashAttention-2 self-test (full tiles + tail + window) */
	{
		const int H = 8, KV = 2, D = 256, pos0 = 140, n_rows = 48, seq = pos0 + n_rows;
		const int n_t64 = seq / 64;
		float *q = (float *)malloc((size_t)n_rows * H * D * 4);
		float *kf = (float *)malloc((size_t)seq * KV * D * 4);
		float *vf = (float *)malloc((size_t)seq * KV * D * 4);
		uint16_t *k16 = (uint16_t *)malloc((size_t)seq * KV * D * 2);
		uint16_t *v16 = (uint16_t *)malloc((size_t)seq * KV * D * 2);
		uint16_t *kpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		uint16_t *vpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		float *o_ref = (float *)malloc((size_t)n_rows * H * D * 4);
		float *o_pk  = (float *)malloc((size_t)n_rows * H * D * 4);
		float *o_win = (float *)malloc((size_t)n_rows * H * D * 4);
		float *o_wr  = (float *)malloc((size_t)n_rows * H * D * 4);
		if (q && kf && vf && k16 && v16 && kpk && vpk && o_ref && o_pk && o_win && o_wr) {
			fill_f32(q, n_rows * H * D, 0.5f);
			fill_f32(kf, seq * KV * D, 0.5f);
			fill_f32(vf, seq * KV * D, 0.5f);
			k3ai_f32_to_f16(kf, k16, seq * KV * D);
			k3ai_f32_to_f16(vf, v16, seq * KV * D);
			k3ai_kv_pack_ime2_tiles64(k16, v16, kpk, vpk, 0, n_t64, KV, D);
			float sc = 1.0f / sqrtf((float)D);
			k3ai_attention_gqa_rows_f16kv(q, k16, v16, o_ref, n_rows, H, KV, D, pos0, sc, 0.0f, 0);
			k3ai_attention_gqa_rows_f16kv_packed(q, k16, v16, kpk, vpk, n_t64, o_pk, n_rows, H, KV, D, pos0, sc, 0.0f, 0);
			check_tol("gqa_f16kv_packed (T48)", max_abs_diff(o_pk, o_ref, n_rows * H * D), 5e-4f);
			k3ai_attention_gqa_rows_f16kv(q, k16, v16, o_wr, n_rows, H, KV, D, pos0, sc, 0.0f, 110);
			k3ai_attention_gqa_rows_f16kv_packed(q, k16, v16, kpk, vpk, n_t64, o_win, n_rows, H, KV, D, pos0, sc, 0.0f, 110);
			check_tol("gqa_f16kv_packed (win=110)", max_abs_diff(o_win, o_wr, n_rows * H * D), 5e-4f);
		}
		free(q); free(kf); free(vf); free(k16); free(v16); free(kpk); free(vpk);
		free(o_ref); free(o_pk); free(o_win); free(o_wr);
	}

	/* Self-Tests: IME2 8x32 Pre-Packed FlashDecode + Chunkwise WY GDN + M=16 Q8_0 / A-pack Q6K/Q5K */
	{
		const int H = 8, KV = 2, D = 256, S = 333, n_t64 = S / 64;
		float *q = (float *)malloc((size_t)H * D * 4);
		float *kf = (float *)malloc((size_t)S * KV * D * 4);
		float *vf = (float *)malloc((size_t)S * KV * D * 4);
		uint16_t *k16 = (uint16_t *)malloc((size_t)S * KV * D * 2);
		uint16_t *v16 = (uint16_t *)malloc((size_t)S * KV * D * 2);
		uint16_t *kpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		uint16_t *vpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		float *o_ref = (float *)malloc((size_t)H * D * 4);
		float *o_pk  = (float *)malloc((size_t)H * D * 4);
		if (q && kf && vf && k16 && v16 && kpk && vpk && o_ref && o_pk) {
			fill_f32(q, H * D, 0.5f);
			fill_f32(kf, S * KV * D, 0.5f);
			fill_f32(vf, S * KV * D, 0.5f);
			k3ai_f32_to_f16(kf, k16, S * KV * D);
			k3ai_f32_to_f16(vf, v16, S * KV * D);
			k3ai_kv_pack_ime2_tiles64(k16, v16, kpk, vpk, 0, n_t64, KV, D);
			float sc = 1.0f / sqrtf((float)D);
			k3ai_attention_gqa_rows_f16kv(q, k16, v16, o_ref, 1, H, KV, D, S - 1, sc, 0.0f, 0);
			k3ai_attention_gqa_rows_f16kv_packed(q, k16, v16, kpk, vpk, n_t64, o_pk, 1, H, KV, D, S - 1, sc, 0.0f, 0);
			check_tol("gqa_f16kv_dec_pk (H8/2 S333)", max_abs_diff(o_pk, o_ref, H * D), 5e-4f);
		}
		free(q); free(kf); free(vf); free(k16); free(v16); free(kpk); free(vpk);
		free(o_ref); free(o_pk);
	}
	{
		const int T = 127, Hk = 4, Hv = 4, S = 128;
		int qkv_d = (2 * Hk + Hv) * S;
		float *qkv = (float *)malloc((size_t)T * qkv_d * 4);
		float *al = (float *)malloc((size_t)T * Hv * 4);
		float *be = (float *)malloc((size_t)T * Hv * 4);
		float *dt = (float *)malloc((size_t)Hv * 4);
		float *aa = (float *)malloc((size_t)Hv * 4);
		float *gs1 = (float *)calloc((size_t)Hv * S * S, 4);
		float *gs2 = (float *)calloc((size_t)Hv * S * S, 4);
		float *go1 = (float *)malloc((size_t)T * Hv * S * 4);
		float *go2 = (float *)malloc((size_t)T * Hv * S * 4);
		if (qkv && al && be && dt && aa && gs1 && gs2 && go1 && go2) {
			fill_f32(qkv, T * qkv_d, 0.5f);
			fill_f32(al, T * Hv, 0.5f);
			fill_f32(be, T * Hv, 0.5f);
			fill_f32(dt, Hv, 0.5f);
			for (int h = 0; h < Hv; h++) aa[h] = -0.1f * (float)(h + 1);
			fill_f32(gs1, Hv * S * S, 0.2f);
			memcpy(gs2, gs1, (size_t)Hv * S * S * 4);
			for (int t = 0; t < T; t++)
				k3ai_gdn_step_f32(qkv + (size_t)t * qkv_d, al + (size_t)t * Hv,
						  be + (size_t)t * Hv, dt, aa, gs1,
						  go1 + (size_t)t * Hv * S, NULL, 1, Hk, Hv, S, 1e-6f);
			k3ai_gdn_step_f32(qkv, al, be, dt, aa, gs2, go2, NULL, T, Hk, Hv, S, 1e-6f);
			check_tol("gdn_step_ime2 (T=127 vs T=1)", max_abs_diff(go2, go1, T * Hv * S), 1e-3f);
			check_tol("gdn_step_ime2 state (T=127)", max_abs_diff(gs2, gs1, Hv * S * S), 1e-3f);
		}
		free(qkv); free(al); free(be); free(dt); free(aa);
		free(gs1); free(gs2); free(go1); free(go2);
	}
	{
		const int M = 25, N = 64, K = 512, nb = K / K3AI_QK_K;
		float *xf = (float *)malloc((size_t)M * K * 4);
		k3ai_block_q8_k_t *xq = (k3ai_block_q8_k_t *)malloc((size_t)M * nb * sizeof(*xq));
		float *y_ref = (float *)malloc((size_t)M * N * 4);
		float *y_m16 = (float *)malloc((size_t)M * N * 4);
		if (xf && xq && y_ref && y_m16) {
			fill_f32(xf, M * K, 1.0f);
			k3ai_quantize_q8k_batch_f32(xf, xq, M, K);
			/* Q6_K compact M=16+M=8 vs M=1 */
			k3ai_block_q6_k_t *w6 = (k3ai_block_q6_k_t *)calloc((size_t)N * nb, sizeof(*w6));
			void *r6 = malloc(k3ai_q6k_compact_repack_bytes(N, K));
			void *a6 = malloc(k3ai_q6k_compact_pack_a_bytes(M, K));
			if (w6 && r6 && a6) {
				for (int i = 0; i < N * nb; i++) {
					float dv = 0.05f;
					uint16_t d16;
					k3ai_f32_to_f16(&dv, &d16, 1);
					w6[i].d = d16;
					for (int j = 0; j < 128; j++) w6[i].ql[j] = (uint8_t)((i * 7 + j * 13) & 0xff);
					for (int j = 0; j < 64; j++) w6[i].qh[j] = (uint8_t)((i * 3 + j * 5) & 0xff);
					for (int j = 0; j < 16; j++) w6[i].scales[j] = (int8_t)((j - 8) * 3);
				}
				k3ai_q6k_compact_repack_ime2(w6, r6, N, K);
				k3ai_q6k_compact_pack_a_q8k(xq, a6, M, K);
				for (int m = 0; m < M; m++)
					k3ai_q6k_gemv_compact_ime2(r6, xq + (size_t)m * nb, y_ref + (size_t)m * N, N, K);
				k3ai_q6k_gemm_compact_a_ime2(r6, a6, xq, y_m16, M, N, K);
				check_tol("q6k_gemm_compact (M=25 a-pack)", max_abs_diff(y_m16, y_ref, M * N), 5e-3f);
			}
			free(w6); free(r6); free(a6);
			/* Q5_K compact M=16+M=8 vs M=1 */
			k3ai_block_q5_k_t *w5 = (k3ai_block_q5_k_t *)calloc((size_t)N * nb, sizeof(*w5));
			void *r5 = malloc(k3ai_q5k_compact_repack_bytes(N, K));
			void *a5 = malloc(k3ai_q5k_compact_pack_a_bytes(M, K));
			if (w5 && r5 && a5) {
				for (int i = 0; i < N * nb; i++) {
					float dv = 0.05f, dm = 0.02f;
					uint16_t d16, dm16;
					k3ai_f32_to_f16(&dv, &d16, 1);
					k3ai_f32_to_f16(&dm, &dm16, 1);
					w5[i].d = d16;
					w5[i].dmin = dm16;
					for (int j = 0; j < 12; j++) w5[i].scales[j] = (uint8_t)((i + j * 5) & 0x3f);
					for (int j = 0; j < 128; j++) w5[i].qs[j] = (uint8_t)((i * 11 + j * 3) & 0xff);
					for (int j = 0; j < 32; j++) w5[i].qh[j] = (uint8_t)((i * 5 + j) & 0xff);
				}
				k3ai_q5k_compact_repack_ime2(w5, r5, N, K);
				k3ai_q5k_compact_pack_a_q8k(xq, a5, M, K);
				for (int m = 0; m < M; m++)
					k3ai_q5k_gemv_compact_ime2(r5, xq + (size_t)m * nb, y_ref + (size_t)m * N, N, K);
				k3ai_q5k_gemm_compact_a_ime2(r5, a5, xq, y_m16, M, N, K);
				check_tol("q5k_gemm_compact (M=25 a-pack)", max_abs_diff(y_m16, y_ref, M * N), 5e-3f);
			}
			free(w5); free(r5); free(a5);
			/* Q8_0 hp M=16+M=8 vs M=1 */
			k3ai_block_q8_0_t *w8 = (k3ai_block_q8_0_t *)calloc((size_t)N * (K / 32), sizeof(*w8));
			void *r8 = malloc(k3ai_q8_repack_ime2_bytes(N, K));
			void *a8 = malloc(k3ai_q8_pack_a_hp_bytes(M, K));
			if (w8 && r8 && a8) {
				for (int i = 0; i < N * (K / 32); i++) {
					float dv = 0.02f;
					uint16_t d16;
					k3ai_f32_to_f16(&dv, &d16, 1);
					w8[i].d = d16;
					for (int j = 0; j < 32; j++) w8[i].qs[j] = (int8_t)(((i * 7 + j * 13) & 127) - 64);
				}
				k3ai_q8_0_repack_ime2(w8, r8, N, K);
				k3ai_q8_pack_a_hp_q8k(xq, a8, M, K);
				for (int m = 0; m < M; m++)
					k3ai_q8_gemv_repacked_ime2(r8, xq + (size_t)m * nb, y_ref + (size_t)m * N, N, K, 1);
				k3ai_q8_gemm_repacked_hp_ime2(r8, a8, xq, y_m16, M, N, K, 0);
				check_tol("q8_0_gemm_hp (M=25 m16+m8)", rel_l2_err(y_m16, y_ref, M * N), 2e-2f);
			}
			free(w8); free(r8); free(a8);
		}
		free(xf); free(xq); free(y_ref); free(y_m16);
	}

	printf("Self-tests: %d passed, %d failed\n\n", n_pass, n_fail);
}

/* ---------------- Benchmarks (1c vs Nc) ---------------- */

typedef struct {
	const char *name;
	double      ms_1c;
	double      ms_nc;
	double      metric_1c;
	double      metric_nc;
	const char *unit;
} bench_res_t;

static void print_bench(const bench_res_t *r, int nthreads)
{
	double sp = (r->ms_nc > 0.0) ? (r->ms_1c / r->ms_nc) : 0.0;
	printf("  %-26s 1c: %7.2f ms (%6.2f %s) | %dc: %7.2f ms (%6.2f %s) | %.2fx\n",
	       r->name, r->ms_1c, r->metric_1c, r->unit,
	       nthreads, r->ms_nc, r->metric_nc, r->unit, sp);
}

typedef struct {
	const uint8_t *buf;
	volatile uint64_t sink;
} dram_bw_ctx_t;

static void dram_bw_worker(void *arg, int c0, int c1)
{
	dram_bw_ctx_t *ctx = (dram_bw_ctx_t *)arg;
	const uint8_t *p = ctx->buf + (size_t)c0 * 4096u;
	size_t nbytes = (size_t)(c1 - c0) * 4096u;
	uint64_t acc = 0;
#ifdef __riscv_vector
	const uint8_t *end = p + nbytes;
	__asm__ volatile(
		"vsetvli    t0, zero, e8, m8, ta, ma       \n\t"
		"vmv.v.i    v0, 0                          \n\t"
		"1:                                        \n\t"
		"vle8.v     v8, 0(%[p])                    \n\t"
		"add        %[p], %[p], t0                 \n\t"
		"vxor.vv    v0, v0, v8                     \n\t"
		"bltu       %[p], %[end], 1b               \n\t"
		"vmv.x.s    %[acc], v0                     \n\t"
		: [p] "+r"(p), [acc] "=r"(acc)
		: [end] "r"(end)
		: "t0", "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15"
	);
#else
	const uint64_t *q = (const uint64_t *)p;
	for (size_t i = 0; i < nbytes / 8; i++)
		acc ^= q[i];
#endif
	ctx->sink ^= acc;
}

static void run_benchmarks(k3_pool_t *pool, int quick)
{
	k3ai_exec_t exec = { pool_parallel_for, pool };

	const int iters = quick ? 2 : 5;
	const int warm  = 1;

	/* Shapes: full 7B-class on real K3 silicon, 4x smaller with --quick */
	const int q_m = quick ? 512 : 4096;
	const int q_k = quick ? 1024 : 4096;
	const int nb_k = q_k / 256;
	const int nb_32 = q_k / 32;
	const int pre_b = quick ? 8 : 16;
	const int gemm_m = quick ? 32 : 128;
	const int gemm_n = quick ? 128 : 512;
	const int gemm_k = quick ? 128 : 512;
	const int att_h = quick ? 8 : 32;
	const int att_kv = quick ? 2 : 8;
	const int att_d = 128;
	const int att_s = quick ? 128 : 512;

	const char *dom = pool->offload_all ? "A100 AI" : "X100";
	printf("=== 2. Native EwokOS Performance (%s, vlenb=%d VLEN=%d, ime2=%s, 1c vs %dc%s) ===\n",
	       dom, pool->worker_vlenb, pool->worker_vlenb * 8,
	       (k3ai_get_ime2() && pool->worker_vlenb == 128) ? "ON" : "OFF",
	       pool->nthreads, quick ? ", --quick" : "");

	/* Allocate buffers */
	float *X = (float *)malloc((size_t)pre_b * q_k * 4);
	float *Y = (float *)malloc((size_t)pre_b * q_m * 4);
	k3ai_block_q8_k_t *Xq8k = (k3ai_block_q8_k_t *)malloc((size_t)pre_b * nb_k * sizeof(*Xq8k));
	k3ai_block_q8_0_t *Xq80 = (k3ai_block_q8_0_t *)malloc((size_t)pre_b * nb_32 * sizeof(*Xq80));
	k3ai_block_q4_k_t *W4k = (k3ai_block_q4_k_t *)malloc((size_t)q_m * nb_k * sizeof(*W4k));
	k3ai_block_q6_k_t *W6k = (k3ai_block_q6_k_t *)malloc((size_t)q_m * nb_k * sizeof(*W6k));
	k3ai_block_q8_0_t *W80 = (k3ai_block_q8_0_t *)malloc((size_t)q_m * nb_32 * sizeof(*W80));

	if (!X || !Y || !Xq8k || !Xq80 || !W4k || !W6k || !W80) {
		printf("ERROR: out of memory allocating quantized benchmark buffers\n");
		return;
	}

	fill_f32(X, pre_b * q_k, 1.0f);
	for (int t = 0; t < pre_b; t++) {
		k3ai_quantize_q8k_f32(X + t * q_k, Xq8k + t * nb_k, q_k);
		k3ai_quantize_q8_0_f32(X + t * q_k, Xq80 + t * nb_32, q_k);
	}
	fill_q4k(W4k, q_m * nb_k);
	fill_q6k(W6k, q_m * nb_k);
	fill_q8_0(W80, q_m * nb_32);

#define RUN_PAIR(LABEL, UNIT, WORK_AMOUNT, CALL_EXPR) do { \
	bench_res_t r; \
	r.name = (LABEL); r.unit = (UNIT); \
	pool->active_limit = 1; \
	k3ai_set_executor(pool->offload_all ? &exec : NULL); \
	for (int _w = 0; _w < warm; _w++) { CALL_EXPR; } \
	uint64_t _t0 = now_nsec(); \
	for (int _i = 0; _i < iters; _i++) { CALL_EXPR; } \
	uint64_t _t1 = now_nsec(); \
	r.ms_1c = (double)(_t1 - _t0) / (1e6 * (double)iters); \
	r.metric_1c = (r.ms_1c > 0.0) ? ((double)(WORK_AMOUNT) / (r.ms_1c * 1e6)) : 0.0; \
	pool->active_limit = pool->nthreads; \
	k3ai_set_executor(&exec); \
	for (int _w = 0; _w < warm; _w++) { CALL_EXPR; } \
	_t0 = now_nsec(); \
	for (int _i = 0; _i < iters; _i++) { CALL_EXPR; } \
	_t1 = now_nsec(); \
	r.ms_nc = (double)(_t1 - _t0) / (1e6 * (double)iters); \
	r.metric_nc = (r.ms_nc > 0.0) ? ((double)(WORK_AMOUNT) / (r.ms_nc * 1e6)) : 0.0; \
	k3ai_set_executor(NULL); \
	print_bench(&r, pool->nthreads); \
} while (0)

	/* 2.0 Pure DRAM Streaming Read Bandwidth ceiling (vle8.v m8) */
	{
		const int bw_pages = quick ? 1024 : 4096; /* 4 MiB quick / 16 MiB full */
		const size_t bw_bytes = (size_t)bw_pages * 4096u;
		uint8_t *buf = (uint8_t *)malloc(bw_bytes);
		if (buf) {
			memset(buf, 0x5A, bw_bytes);
			dram_bw_ctx_t bctx = { buf, 0 };
			RUN_PAIR("dram_read_bw (vle8 m8)", "GB/s",
				 (double)bw_bytes,
				 pool_parallel_for(bw_pages, 16, dram_bw_worker, &bctx,
						   k3ai_get_executor() ? k3ai_get_executor()->pool_ctx : NULL));
			free(buf);
		}
	}

	/* 2.1 Q4_K / Q6_K / Q8_0 Decode GEMV (GB/s) */
	RUN_PAIR("q4k_gemv_q8k", "GB/s",
		 (size_t)q_m * nb_k * sizeof(*W4k),
		 k3ai_q4k_gemv_q8k(W4k, Xq8k, Y, q_m, q_k));
	{
		size_t rp_bytes = k3ai_q4k_repack_ime2_bytes(q_m, q_k);
		void *W4k_rp = malloc(rp_bytes);
		if (W4k_rp) {
			k3ai_q4k_repack_ime2(W4k, W4k_rp, q_m, q_k);
			RUN_PAIR("q4k_gemv_repack (IME2 i4)", "GB/s",
				 (double)rp_bytes,
				 k3ai_q4k_gemv_repacked_ime2(W4k_rp, Xq8k, Y, q_m, q_k));
			RUN_PAIR("q4k_gemm_repack (IME2 i4)", "GOPS",
				 2.0 * (double)pre_b * q_m * q_k,
				 k3ai_q4k_gemm_repacked_ime2(W4k_rp, Xq8k, Y, pre_b, q_m, q_k));
			free(W4k_rp);
		}
	}
	{
		size_t r40_bytes = k3ai_q4_0_repack_ime2_bytes(q_m, q_k);
		size_t ahp_bytes = k3ai_q4_0_pack_a_hp_bytes(pre_b, q_k);
		void *W40_raw = malloc(r40_bytes + 64);
		void *Ahp_raw = malloc(ahp_bytes + 64);
		if (W40_raw && Ahp_raw) {
			void *W40_rp = (void *)(((uintptr_t)W40_raw + 63) & ~(uintptr_t)63);
			void *Ahp = (void *)(((uintptr_t)Ahp_raw + 63) & ~(uintptr_t)63);
			memset(W40_rp, 0x23, r40_bytes);
			k3ai_q4_0_pack_a_hp_q8k(Xq8k, Ahp, pre_b, q_k);
			RUN_PAIR("q4_0_gemv_hp (576B i4)", "GB/s",
				 (double)r40_bytes,
				 k3ai_q4_0_gemv_repacked_ime2(W40_rp, Xq8k, Y, q_m, q_k));
			RUN_PAIR("q4_0_gemm_hp (IME2 .hp)", "GOPS",
				 2.0 * (double)pre_b * q_m * q_k,
				 k3ai_q4_0_gemm_repacked_hp_ime2(W40_rp, Ahp, Xq8k, Y, pre_b, q_m, q_k));
		}
		free(W40_raw); free(Ahp_raw);
	}
	RUN_PAIR("q6k_gemv_q8k", "GB/s",
		 (size_t)q_m * nb_k * sizeof(*W6k),
		 k3ai_q6k_gemv_q8k(W6k, Xq8k, Y, q_m, q_k));
	{
		size_t r6c_bytes = k3ai_q6k_compact_repack_bytes(q_m, q_k);
		void *W6c_rp = malloc(r6c_bytes + 64);
		if (W6c_rp) {
			void *W6c_a = (void *)(((uintptr_t)W6c_rp + 63) & ~(uintptr_t)63);
			k3ai_q6k_compact_repack_ime2(W6k, W6c_a, q_m, q_k);
			RUN_PAIR("q6k_gemv_compact (IME2 6b)", "GB/s",
				 (double)r6c_bytes,
				 k3ai_q6k_gemv_compact_ime2(W6c_a, Xq8k, Y, q_m, q_k));
			free(W6c_rp);
		}
		size_t r5c_bytes = k3ai_q5k_compact_repack_bytes(q_m, q_k);
		void *W5c_rp = malloc(r5c_bytes + 64);
		if (W5c_rp) {
			void *W5c_a = (void *)(((uintptr_t)W5c_rp + 63) & ~(uintptr_t)63);
			memset(W5c_a, 0x11, r5c_bytes);
			RUN_PAIR("q5k_gemv_compact (IME2 5b)", "GB/s",
				 (double)r5c_bytes,
				 k3ai_q5k_gemv_compact_ime2(W5c_a, Xq8k, Y, q_m, q_k));
			free(W5c_rp);
		}
	}
	RUN_PAIR("q8_0_gemv_q8_0", "GB/s",
		 (size_t)q_m * nb_32 * sizeof(*W80),
		 k3ai_q8_0_gemv_q8_0(W80, Xq80, Y, q_m, q_k));

	/* 2.2 Quantized Prefill GEMM (GOPS; IME2 vmadotsu/vmadot on A100) */
	RUN_PAIR("q4k_gemm_q8k (prefill)", "GOPS",
		 2.0 * (double)pre_b * q_m * q_k,
		 k3ai_q4k_gemm_q8k(W4k, Xq8k, Y, pre_b, q_m, q_k));
	RUN_PAIR("q8_0_gemm_q8_0 (prefill)", "GOPS",
		 2.0 * (double)pre_b * q_m * q_k,
		 k3ai_q8_0_gemm_q8_0(W80, Xq80, Y, pre_b, q_m, q_k));

	free(X); free(Y); free(Xq8k); free(Xq80);
	free(W4k); free(W6k); free(W80);

	/* 2.3 Dense GEMM FP32, FP32xFP16 Zvfh & FP16xFP16 IME2 (GFLOPS) */
	{
		float *A = (float *)malloc((size_t)gemm_m * gemm_k * 4);
		uint16_t *A16 = (uint16_t *)malloc((size_t)gemm_m * gemm_k * 2);
		float *B = (float *)malloc((size_t)gemm_k * gemm_n * 4);
		uint16_t *B16 = (uint16_t *)malloc((size_t)gemm_k * gemm_n * 2);
		float *C = (float *)malloc((size_t)gemm_m * gemm_n * 4);
		if (A && A16 && B && B16 && C) {
			fill_f32(A, gemm_m * gemm_k, 1.0f);
			fill_f32(B, gemm_k * gemm_n, 1.0f);
			k3ai_f32_to_f16(A, A16, gemm_m * gemm_k);
			k3ai_f32_to_f16(B, B16, gemm_k * gemm_n);
			RUN_PAIR("gemm_f32", "GFLOPS",
				 2.0 * (double)gemm_m * gemm_n * gemm_k,
				 k3ai_gemm_f32(A, B, C, gemm_m, gemm_n, gemm_k, 0));
			RUN_PAIR("gemm_f32_f16 (Zvfh)", "GFLOPS",
				 2.0 * (double)gemm_m * gemm_n * gemm_k,
				 k3ai_gemm_f32_f16(A, B16, C, gemm_m, gemm_n, gemm_k, 0));
			RUN_PAIR("gemm_f16 (IME2)", "GFLOPS",
				 2.0 * (double)gemm_m * gemm_n * gemm_k,
				 k3ai_gemm_f16(A16, B16, C, gemm_m, gemm_n, gemm_k, 0));
			uint16_t *Bp = (uint16_t *)malloc(k3ai_gemm_f16_pack_b_bytes(gemm_n, gemm_k));
			if (Bp) {
				k3ai_gemm_f16_pack_b(B16, Bp, gemm_n, gemm_k);
				RUN_PAIR("gemm_f16_packed (IME2)", "GFLOPS",
					 2.0 * (double)gemm_m * gemm_n * gemm_k,
					 k3ai_gemm_f16_packed(A16, Bp, C, gemm_m, gemm_n, gemm_k, 0));
				free(Bp);
			}
		}
		free(A); free(A16); free(B); free(B16); free(C);
	}

	/* 2.4 GQA Decode Attention FP32 vs FP16-KV Zvfh (GB/s of KV read) */
	{
		float *Q = (float *)malloc((size_t)att_h * att_d * 4);
		float *K = (float *)malloc((size_t)att_s * att_kv * att_d * 4);
		float *V = (float *)malloc((size_t)att_s * att_kv * att_d * 4);
		uint16_t *K16 = (uint16_t *)malloc((size_t)att_s * att_kv * att_d * 2);
		uint16_t *V16 = (uint16_t *)malloc((size_t)att_s * att_kv * att_d * 2);
		float *O = (float *)malloc((size_t)att_h * att_d * 4);
		if (Q && K && V && K16 && V16 && O) {
			fill_f32(Q, att_h * att_d, 0.5f);
			fill_f32(K, att_s * att_kv * att_d, 0.5f);
			fill_f32(V, att_s * att_kv * att_d, 0.5f);
			k3ai_f32_to_f16(K, K16, att_s * att_kv * att_d);
			k3ai_f32_to_f16(V, V16, att_s * att_kv * att_d);
			float scale = 1.0f / sqrtf((float)att_d);
			RUN_PAIR("gqa_decode_f32", "GB/s",
				 2.0 * (double)att_s * att_kv * att_d * 4.0,
				 k3ai_attention_gqa_rows_f32(Q, K, V, O, 1, att_h, att_kv, att_d, att_s - 1, scale, 0.0f, 0));
			RUN_PAIR("gqa_decode_f16kv (Zvfh)", "GB/s",
				 2.0 * (double)att_s * att_kv * att_d * 2.0,
				 k3ai_attention_decode_gqa_f16kv(Q, K16, V16, O, att_h, att_kv, att_d, att_s, scale, 0.0f, 0));
		}
		free(Q); free(K); free(V); free(K16); free(V16); free(O);
	}
	/* 2.5 Exact Qwen3.5-2B 10K Attention & GDN Microbenchmarks (H=8/2, D=256, FP16 KV) */
	{
		const int H = 8, KV = 2, D = 256, T = 128, S10K = 10240;
		const int n_t64 = S10K / 64;
		float *Q = (float *)malloc((size_t)T * H * D * 4);
		float *O = (float *)malloc((size_t)T * H * D * 4);
		uint16_t *K16 = (uint16_t *)malloc((size_t)S10K * KV * D * 2);
		uint16_t *V16 = (uint16_t *)malloc((size_t)S10K * KV * D * 2);
		uint16_t *Kpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		uint16_t *Vpk = (uint16_t *)malloc((size_t)n_t64 * 64 * KV * D * 2);
		if (Q && O && K16 && V16 && Kpk && Vpk) {
			fill_f32(Q, T * H * D, 0.5f);
			memset(K16, 0x38, (size_t)S10K * KV * D * 2); /* ~0.5 in FP16 */
			memset(V16, 0x38, (size_t)S10K * KV * D * 2);
			k3ai_kv_pack_ime2_tiles64(K16, V16, Kpk, Vpk, 0, n_t64, KV, D);
			float scale = 1.0f / sqrtf((float)D);
			/* Mid-10K prefill chunk: pos0=5120, T=128 -> 4 * H * T * 5184 * D FLOPs */
			RUN_PAIR("attn_f16kv_pre (5K T128)", "GFLOPS",
				 4.0 * (double)H * T * 5184.0 * D,
				 k3ai_attention_gqa_rows_f16kv(Q, K16, V16, O, T, H, KV, D, 5120, scale, 0.0f, 0));
			RUN_PAIR("attn_f16kv_pk  (5K T128)", "GFLOPS",
				 4.0 * (double)H * T * 5184.0 * D,
				 k3ai_attention_gqa_rows_f16kv_packed(Q, K16, V16, Kpk, Vpk, n_t64, O, T, H, KV, D, 5120, scale, 0.0f, 0));
			RUN_PAIR("attn_f16kv_dec (10K M1)", "GB/s",
				 2.0 * (double)S10K * KV * D * 2.0,
				 k3ai_attention_gqa_rows_f16kv(Q, K16, V16, O, 1, H, KV, D, S10K - 1, scale, 0.0f, 0));
			RUN_PAIR("attn_f16kv_dpk (10K M1)", "GB/s",
				 2.0 * (double)S10K * KV * D * 2.0,
				 k3ai_attention_gqa_rows_f16kv_packed(Q, K16, V16, Kpk, Vpk, n_t64, O, 1, H, KV, D, S10K - 1, scale, 0.0f, 0));
		}
		free(Q); free(O); free(K16); free(V16); free(Kpk); free(Vpk);
	}
	{
		const int T = 128, Hk = 4, Hv = 16, S = 128;
		int qkv_d = (2 * Hk + Hv) * S;
		float *qkv = (float *)malloc((size_t)T * qkv_d * 4);
		float *al = (float *)malloc((size_t)T * Hv * 4);
		float *be = (float *)malloc((size_t)T * Hv * 4);
		float *dt = (float *)malloc((size_t)Hv * 4);
		float *aa = (float *)malloc((size_t)Hv * 4);
		float *st = (float *)calloc((size_t)Hv * S * S, 4);
		float *out = (float *)malloc((size_t)T * Hv * S * 4);
		if (qkv && al && be && dt && aa && st && out) {
			fill_f32(qkv, T * qkv_d, 0.5f);
			fill_f32(al, T * Hv, 0.5f);
			fill_f32(be, T * Hv, 0.5f);
			fill_f32(dt, Hv, 0.5f);
			for (int h = 0; h < Hv; h++) aa[h] = -0.1f;
			RUN_PAIR("gdn_step (16H T128)", "GFLOPS",
				 7.0 * (double)T * Hv * S * S,
				 k3ai_gdn_step_f32(qkv, al, be, dt, aa, st, out, NULL, T, Hk, Hv, S, 1e-6f));
		}
		free(qkv); free(al); free(be); free(dt); free(aa); free(st); free(out);
	}

#undef RUN_PAIR
}

typedef struct {
	int      target;
	int      vlenb;
	uint32_t mhz;
	int      ok;
} bind_probe_t;

static void *bind_probe_worker(void *arg)
{
	bind_probe_t *p = (bind_probe_t *)arg;
	int r0 = (int)syscall1(SYS_BIND_CORE, (ewokos_addr_t)(uint32_t)p->target);
	p->vlenb = read_vlenb();
	p->mhz = measure_core_mhz();
	int r1 = (int)syscall1(SYS_BIND_CORE, (ewokos_addr_t)(uint32_t)0);
	p->ok = (r0 == p->target && r1 == 0) ? 1 : 0;
	return NULL;
}

int main(int argc, char **argv)
{
	int nthreads = 8;
	int quick = 0;
	int use_ai = 1;
	int use_ime2 = 1;

	const char *env_ai = getenv("K3_AI_CORES");
	if (env_ai && *env_ai && atoi(env_ai) == 0)
		use_ai = 0;
	const char *env_ime2 = getenv("K3_IME2");
	if (env_ime2 && *env_ime2 && atoi(env_ime2) == 0)
		use_ime2 = 0;

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--quick") == 0) {
			quick = 1;
		} else if (strcmp(argv[i], "--x100") == 0) {
			use_ai = 0;
		} else if (strcmp(argv[i], "--a100") == 0) {
			use_ai = 1;
		} else if (strcmp(argv[i], "--no-ime2") == 0) {
			use_ime2 = 0;
		} else if (strcmp(argv[i], "--ime2") == 0) {
			use_ime2 = 1;
		} else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
			printf("usage: k3ai_bench [threads] [--quick] [--a100|--x100] [--ime2|--no-ime2]\n");
			return 0;
		} else {
			int t = atoi(argv[i]);
			if (t >= 1 && t <= POOL_MAX_THREADS)
				nthreads = t;
		}
	}

	int ai_cores[POOL_MAX_THREADS];
	uint32_t total_cores = 0, ai_mask = 0;
	int n_ai = query_ai_cores(ai_cores, &total_cores, &ai_mask);
	uint32_t x100_mhz = measure_core_mhz();
	int active_ime2 = (use_ai && n_ai > 0 && use_ime2) ? 1 : 0;
	k3ai_set_ime2(active_ime2);

	printf("EwokOS SpacemiT K3 AI Benchmark (libk3ai, RVV 1.0 + IME2 + Zfh/Zvfh)\n");
	printf("  cores=%u (x100=%u a100=%d ai_mask=0x%x) fine_clock=%d fine_hz=%u Hz threads=%d target=%s ime2=%s\n",
	       total_cores, total_cores - (uint32_t)n_ai, n_ai, ai_mask,
	       kernel_tic_fine_available(), kernel_tic_fine_hz(), nthreads,
	       (use_ai && n_ai > 0) ? "A100" : "X100",
	       active_ime2 ? "ON" : "OFF");
	if (total_cores >= 2) {
		bind_probe_t probe;
		memset(&probe, 0, sizeof(probe));
		probe.target = (n_ai > 0) ? ai_cores[0] : (int)(total_cores - 1);
		pthread_t pt;
		if (pthread_create(&pt, NULL, bind_probe_worker, &probe) == 0) {
			pthread_join(pt, NULL);
			printf("  SYS_BIND_CORE(core %d -> 0): %s (vlenb=%d, VLEN=%d) | clk: core0=%u MHz core%d=%u MHz\n\n",
			       probe.target, probe.ok ? "PASS" : "FAIL",
			       probe.vlenb, probe.vlenb * 8,
			       x100_mhz, probe.target, probe.mhz);
		}
	} else {
		printf("  clk: core0=%u MHz\n\n", x100_mhz);
	}

	k3_pool_t pool;
	pool_init(&pool, nthreads, use_ai);
	k3ai_exec_t exec = { pool_parallel_for, &pool };
	if (pool.offload_all) {
		pool.active_limit = 1;
		printf("  selftest domain: A100 (vlenb=%d, VLEN=%d, ime2=%s)\n",
		       pool.worker_vlenb, pool.worker_vlenb * 8,
		       active_ime2 ? "ON" : "OFF");
		k3ai_set_executor(&exec);
		run_selftests();
		k3ai_set_executor(NULL);
	} else {
		run_selftests();
	}
	run_benchmarks(&pool, quick);
	pool_destroy(&pool);

	return (n_fail == 0) ? 0 : 1;
}
