/* SPDX-License-Identifier: Apache-2.0 */
/*
 * k3_kuda_backend.c - SpacemiT K3 (X100 + A100 HMP, RVV 1.0 + Zfh/Zvfh) KUDA BSP.
 *
 * Implements the EwokOS KUDA Driver API backend (`libkudabsp.a`) accelerated by
 * `libk3ai.a`. On SpacemiT K3 silicon (core_ai_mask != 0), mirrors llama.cpp's
 * spacemit/ime.cpp + ime_env.cpp by binding dedicated AI worker threads 1-to-1
 * onto the A100 AI cores (harts 8..15, VLEN=1024) via SYS_BIND_CORE while the
 * main/control thread stays safely on X100 (VLEN=256).
 *
 * Environment controls:
 *   K3_AI_CORES=0|1    0 forces X100 cores; 1 (default) uses A100 AI cores when present
 *   K3_KUDA_THREADS=N  override worker thread count (default: AI core count or X100 cores, 1..8)
 *   K3_KUDA_Q8K=1      use Q8_K integer-dot RVV asm for Q4_K/Q6_K GEMV (max speed;
 *                      default 0 uses exact RVV FP32 dequant to pass --selftest 1e-5)
 */

#include "internal.h"
#include <kuda_sim.h>
#include "kuda_sim_shim.h"
#include <k3ai.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>
#include <sysinfo.h>
#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* ---------------- Lock-Free Atomic Persistent Worker Pool ---------------- */
/*
 * Uses a monotonic 64-bit generation counter + atomic remaining count with
 * RVWMO acquire/release ordering instead of pthread_cond_broadcast(), which
 * avoids both kernel semaphore contention on microsecond LLM ops and any
 * permit-stealing race between back-to-back generations across 8 X100 cores.
 */

#define K3_POOL_MAX_THREADS 8

typedef struct k3_pool k3_pool_t;

typedef struct {
	k3_pool_t *pool;
	int        tid;
	int        bind_core;
} k3_pool_arg_t;

struct k3_pool {
	int             nthreads;
	int             offload_all; /* 1: all workers [0..nthreads-1] live on A100 AI cores */
	int             target_cores[K3_POOL_MAX_THREADS];
	pthread_t       workers[K3_POOL_MAX_THREADS];
	k3_pool_arg_t   worker_args[K3_POOL_MAX_THREADS];
	k3ai_task_fn    fn;
	void           *ctx;
	int             total;
	int             grain;
	int             work_threads;
	volatile int32_t ready_count;
	volatile int32_t worker_vlenb;
	char            pad0[64];
	volatile uint64_t gen;
	char            pad1[64];
	volatile int32_t  remaining;
	char            pad2[64];
	volatile uint64_t single_gen;
	char            pad3[64];
	volatile int32_t  single_done;
	char            pad4[64];
	volatile int32_t  shutdown_tid;
};

static int k3_read_vlenb(void)
{
#ifdef __riscv_vector
	unsigned long v = 0;
	__asm__ volatile("csrr %0, vlenb" : "=r"(v));
	return (int)v;
#else
	return 0;
#endif
}

static void k3_pool_run_chunk(const k3_pool_t *p, int tid)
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

static void *k3_pool_worker(void *arg)
{
	const k3_pool_arg_t *a = (const k3_pool_arg_t *)arg;
	k3_pool_t *p = a->pool;
	int tid = a->tid;
	int bind_core = a->bind_core;

	/* Switch to target A100/X100 core BEFORE executing any RVV instruction. */
	if (bind_core >= 0)
		(void)syscall1(SYS_BIND_CORE, (ewokos_addr_t)(uint32_t)bind_core);
	if (tid == 0 || (tid == 1 && !p->offload_all))
		__atomic_store_n(&p->worker_vlenb, k3_read_vlenb(), __ATOMIC_RELEASE);
	__atomic_fetch_add(&p->ready_count, 1, __ATOMIC_ACQ_REL);

	uint64_t my_gen = 0;
	uint64_t my_sgen = 0;
	for (;;) {
		uint64_t g;
		int spins = 0;
		for (;;) {
			if (tid == 0) {
				uint64_t sg = __atomic_load_n(&p->single_gen, __ATOMIC_ACQUIRE);
				if (sg != my_sgen) {
					p->fn(p->ctx, 0, p->total);
					my_sgen = sg;
					__atomic_store_n(&p->single_done, 1, __ATOMIC_RELEASE);
					spins = 0;
					continue;
				}
			}
			g = __atomic_load_n(&p->gen, __ATOMIC_ACQUIRE);
			if (g != my_gen)
				break;
			if (__atomic_load_n(&p->shutdown_tid, __ATOMIC_ACQUIRE) == tid)
				return NULL;
			if (++spins < 20000000) {
				__asm__ volatile("" ::: "memory");
			} else if (spins < 20010000) {
				syscall0(SYS_YIELD);
			} else {
				usleep(1000);
			}
		}

		k3_pool_run_chunk(p, tid);

		my_gen = g;
		__atomic_fetch_sub(&p->remaining, 1, __ATOMIC_ACQ_REL);
	}
}

static int k3_collect_ai_cores(int out_cores[K3_POOL_MAX_THREADS], int *total_x100_out)
{
	sys_info_t info;
	memset(&info, 0, sizeof(info));
	if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info) != 0 || info.cores == 0) {
		if (total_x100_out)
			*total_x100_out = 4;
		return 0;
	}
	uint32_t nc = info.cores;
	if (nc > MAX_CORE_NUM)
		nc = MAX_CORE_NUM;
	uint32_t ai_mask = info.core_ai_mask;
	const char *env_mask = getenv("K3_AI_MASK");
	if (env_mask && *env_mask)
		ai_mask = (uint32_t)strtoul(env_mask, NULL, 0);
	int n_ai = 0;
	int n_reg = 0;
	for (uint32_t i = 0; i < nc; i++) {
		if ((ai_mask & (1U << i)) != 0U) {
			if (n_ai < K3_POOL_MAX_THREADS)
				out_cores[n_ai++] = (int)i;
		} else {
			n_reg++;
		}
	}
	if (total_x100_out)
		*total_x100_out = (n_reg > 0) ? n_reg : 1;
	return n_ai;
}

static int k3_want_ai_cores(void)
{
	const char *env = getenv("K3_AI_CORES");
	if (env && *env && atoi(env) == 0)
		return 0;
	return 1;
}

static int k3_want_ime2(void)
{
	const char *env = getenv("K3_IME2");
	if (env && *env && atoi(env) == 0)
		return 0;
	return 1;
}

static void k3_pool_init(k3_pool_t *p, int nthreads, int use_ai)
{
	memset(p, 0, sizeof(*p));
	p->shutdown_tid = -1;
	int ai_cores[K3_POOL_MAX_THREADS];
	int n_x100 = 4;
	int n_ai = use_ai ? k3_collect_ai_cores(ai_cores, &n_x100) : 0;

	if (n_ai > 0) {
		if (nthreads < 1 || nthreads > n_ai)
			nthreads = n_ai;
		p->offload_all = 1;
		p->nthreads = nthreads;
		int spawned = 0;
		for (int i = 0; i < nthreads; i++) {
			p->target_cores[i] = ai_cores[i];
			k3_pool_arg_t *a = &p->worker_args[i];
			a->pool = p;
			a->tid = i;
			a->bind_core = ai_cores[i];
			if (pthread_create(&p->workers[i], NULL, k3_pool_worker, a) != 0)
				break;
			spawned++;
			/* Wait for each worker to finish pthread_create trampoline
			 * & core binding before spawning the next thread. */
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
			return;
		}
		return;
	}

	if (nthreads < 1)
		nthreads = 1;
	if (nthreads > K3_POOL_MAX_THREADS)
		nthreads = K3_POOL_MAX_THREADS;
	p->offload_all = 0;
	p->nthreads = nthreads;
	p->worker_vlenb = k3_read_vlenb();
	if (nthreads == 1)
		return;
	int spawned = 0;
	for (int i = 1; i < nthreads; i++) {
		k3_pool_arg_t *a = &p->worker_args[i];
		a->pool = p;
		a->tid = i;
		a->bind_core = -1; /* keep on X100 via core_fetch() */
		if (pthread_create(&p->workers[i], NULL, k3_pool_worker, a) != 0) {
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
}

static void k3_pool_destroy(k3_pool_t *p)
{
	int start = p->offload_all ? 0 : 1;
	if (p->nthreads <= start) {
		p->nthreads = 0;
		p->offload_all = 0;
		return;
	}
	/* Tear down workers sequentially so TLS free() never races across threads. */
	for (int i = start; i < p->nthreads; i++) {
		__atomic_store_n(&p->shutdown_tid, i, __ATOMIC_RELEASE);
		pthread_join(p->workers[i], NULL);
	}
	p->nthreads = 0;
	p->offload_all = 0;
}

static void k3_pool_parallel_for(int total, int grain, k3ai_task_fn fn,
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
	if (grain < 1)
		grain = 1;
	int chunks = (total + grain - 1) / grain;
	int wt = (chunks < p->nthreads) ? chunks : p->nthreads;
	if (wt < 1)
		wt = 1;
	p->fn = fn;
	p->ctx = ctx;
	p->total = total;
	p->grain = grain;
	p->work_threads = wt;
	if (p->offload_all && wt == 1) {
		__atomic_store_n(&p->single_done, 0, __ATOMIC_RELAXED);
		uint64_t next_sg = __atomic_load_n(&p->single_gen, __ATOMIC_RELAXED) + 1;
		__atomic_store_n(&p->single_gen, next_sg, __ATOMIC_RELEASE);
		int spins = 0;
		while (!__atomic_load_n(&p->single_done, __ATOMIC_ACQUIRE)) {
			if (++spins < 200000) {
				__asm__ volatile("" ::: "memory");
			} else {
				syscall0(SYS_YIELD);
			}
		}
		return;
	}
	int remote = p->offload_all ? p->nthreads : (p->nthreads - 1);
	__atomic_store_n(&p->remaining, remote, __ATOMIC_RELAXED);
	uint64_t next_gen = __atomic_load_n(&p->gen, __ATOMIC_RELAXED) + 1;
	__atomic_store_n(&p->gen, next_gen, __ATOMIC_RELEASE);

	if (!p->offload_all)
		k3_pool_run_chunk(p, 0);

	int spins = 0;
	while (__atomic_load_n(&p->remaining, __ATOMIC_ACQUIRE) > 0) {
		if (++spins < 200000) {
			__asm__ volatile("" ::: "memory");
		} else {
			syscall0(SYS_YIELD);
		}
	}
}

/* ---------------- Device State & Unified Host Allocator ---------------- */

#define K3_ALLOC_HDR 64 /* 64-byte cache-line alignment for RVV loads/stores */

struct k3_alloc {
	struct k3_alloc *next;
	void            *raw;
	size_t           size;
};

#define K3_REPACK_BUCKETS 512

enum {
	K3_WTYPE_Q4_K = 0,
	K3_WTYPE_Q4_0 = 1,
	K3_WTYPE_Q4_1 = 2,
	K3_WTYPE_Q6_K = 3,
	K3_WTYPE_Q5_K = 4,
	K3_WTYPE_Q8_0 = 5,
};

struct k3_repack_entry {
	struct k3_repack_entry *next;
	const void             *src_w;
	int                     out_dim;
	int                     k;
	int                     wtype;
	void                   *raw;
	void                   *repacked;
};

#define K3_KV16_MAX 64

struct k3_kv16_entry {
	const float *k_src;
	const float *v_src;
	void        *k16_raw;
	void        *v16_raw;
	uint16_t    *k16;
	uint16_t    *v16;
	void        *kp_raw;
	void        *vp_raw;
	uint16_t    *kp;
	uint16_t    *vp;
	int          kv_stride;
	int          cap_pos;
	int          synced_pos;
	int          packed_cap_t64;
	int          packed_t64;
};

struct k3_ctx {
	struct k3_alloc        *allocs;
	size_t                  used;
	k3_pool_t               pool;
	k3ai_exec_t             exec;
	int                     use_q8k;     /* -1: auto (real models >= 1024), 0: F32, 1: Q8K/IME2 */
	int                     use_repack;  /* 1: lazy offline Q4_K/Q4_0/Q4_1 IME2 i4 repack cache */
	int                     use_f16_kv;  /* 1: transparent FP16 KV shadow cache (2x less KV BW!) */
	k3ai_block_q8_k_t      *q8k_scratch;
	int                     q8k_cap_blocks;
	k3ai_block_q8_0_t      *q8_0_scratch;
	int                     q8_0_cap_blocks;
	void                   *q4_0_a_hp_raw;
	void                   *q4_0_a_hp_scratch;
	size_t                  q4_0_a_hp_cap_bytes;
	void                   *a_hp2_raw;
	void                   *a_hp2_scratch;
	size_t                  a_hp2_cap_bytes;
	const float            *q8k_cache_x;
	int                     q8k_cache_T;
	int                     q8k_cache_K;
	int                     q8k_cache_valid;
	int                     a_hp_cache_kind;  /* slot 0: 0:none, 1:q4_0, 2:q4k/q4_1 */
	int                     a_hp2_cache_kind; /* slot 1: 0:none, 3:q8_0, 4:q5k, 5:q6k */
	struct k3_repack_entry *repack_ht[K3_REPACK_BUCKETS];
	struct k3_kv16_entry    kv16[K3_KV16_MAX];
	int                     n_kv16;
};

static int k3_query_cores(void)
{
	const char *env = getenv("K3_KUDA_THREADS");
	if (env && *env) {
		int t = atoi(env);
		if (t >= 1 && t <= K3_POOL_MAX_THREADS)
			return t;
	}
	int ai_cores[K3_POOL_MAX_THREADS];
	int n_x100 = 4;
	int n_ai = k3_want_ai_cores() ? k3_collect_ai_cores(ai_cores, &n_x100) : 0;
	int c = (n_ai > 0) ? n_ai : n_x100;
	return (c > K3_POOL_MAX_THREADS) ? K3_POOL_MAX_THREADS : c;
}

static size_t k3_total_mem(void)
{
	sys_info_t info;
	memset(&info, 0, sizeof(info));
	if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info) == 0 &&
	    info.total_usable_mem_size > 0)
		return (size_t)info.total_usable_mem_size;
	return (size_t)1024 << 20;
}

static uintptr_t k3_alloc_base(const struct k3_alloc *a)
{
	return (uintptr_t)a + K3_ALLOC_HDR;
}

static void *k3_range(CUcontext ctx, CUdeviceptr dptr, size_t n)
{
	const struct k3_ctx *kc = (const struct k3_ctx *)ctx->be_priv;
	for (const struct k3_alloc *a = kc->allocs; a; a = a->next) {
		uintptr_t base = k3_alloc_base(a);
		if (dptr >= base && dptr - base <= a->size &&
		    n <= a->size - (size_t)(dptr - base))
			return (void *)(uintptr_t)dptr;
	}
	return NULL;
}

static k3ai_block_q8_k_t *k3_get_q8k_scratch(struct k3_ctx *kc, int k, int rows)
{
	int nb = (k / K3AI_QK_K) * rows;
	if (nb <= 0)
		return NULL;
	if (nb > kc->q8k_cap_blocks) {
		k3ai_block_q8_k_t *p = (k3ai_block_q8_k_t *)realloc(
			kc->q8k_scratch, (size_t)nb * sizeof(*p));
		if (!p)
			return NULL;
		kc->q8k_scratch = p;
		kc->q8k_cap_blocks = nb;
	}
	return kc->q8k_scratch;
}

static k3ai_block_q8_0_t *k3_get_q8_0_scratch(struct k3_ctx *kc, int k, int rows)
{
	int nb = (k / K3AI_QK8_0) * rows;
	if (nb <= 0)
		return NULL;
	if (nb > kc->q8_0_cap_blocks) {
		k3ai_block_q8_0_t *p = (k3ai_block_q8_0_t *)realloc(
			kc->q8_0_scratch, (size_t)nb * sizeof(*p));
		if (!p)
			return NULL;
		kc->q8_0_scratch = p;
		kc->q8_0_cap_blocks = nb;
	}
	return kc->q8_0_scratch;
}

static void *k3_get_a_hp_scratch(struct k3_ctx *kc, size_t need)
{
	if (need == 0)
		return NULL;
	if (need > kc->q4_0_a_hp_cap_bytes) {
		void *raw = malloc(need + 64);
		if (!raw)
			return NULL;
		free(kc->q4_0_a_hp_raw);
		kc->q4_0_a_hp_raw = raw;
		kc->q4_0_a_hp_scratch = (void *)(((uintptr_t)raw + 63) & ~(uintptr_t)63);
		kc->q4_0_a_hp_cap_bytes = need;
		kc->a_hp_cache_kind = 0;
	}
	return kc->q4_0_a_hp_scratch;
}

static void *k3_get_a_hp2_scratch(struct k3_ctx *kc, size_t need)
{
	if (need == 0)
		return NULL;
	if (need > kc->a_hp2_cap_bytes) {
		void *raw = malloc(need + 64);
		if (!raw)
			return NULL;
		free(kc->a_hp2_raw);
		kc->a_hp2_raw = raw;
		kc->a_hp2_scratch = (void *)(((uintptr_t)raw + 63) & ~(uintptr_t)63);
		kc->a_hp2_cap_bytes = need;
		kc->a_hp2_cache_kind = 0;
	}
	return kc->a_hp2_scratch;
}

static inline void k3_invalidate_a_cache(struct k3_ctx *kc)
{
	kc->q8k_cache_valid = 0;
	kc->a_hp_cache_kind = 0;
	kc->a_hp2_cache_kind = 0;
}

static inline k3ai_block_q8_k_t *k3_quantize_q8k_cached(struct k3_ctx *kc,
							const float *x, int T, int K)
{
	k3ai_block_q8_k_t *q8 = k3_get_q8k_scratch(kc, K, T);
	if (!q8)
		return NULL;
	if (!kc->q8k_cache_valid || kc->q8k_cache_x != x ||
	    kc->q8k_cache_T != T || kc->q8k_cache_K != K) {
		k3ai_quantize_q8k_batch_f32(x, q8, T, K);
		kc->q8k_cache_x = x;
		kc->q8k_cache_T = T;
		kc->q8k_cache_K = K;
		kc->q8k_cache_valid = 1;
		kc->a_hp_cache_kind = 0;
		kc->a_hp2_cache_kind = 0;
	}
	return q8;
}

static unsigned k3_repack_hash(const void *p)
{
	uintptr_t v = (uintptr_t)p;
	v ^= v >> 13;
	v ^= v >> 27;
	return (unsigned)(v & (K3_REPACK_BUCKETS - 1));
}

static void k3_repack_invalidate_range(struct k3_ctx *kc, uintptr_t start, size_t len)
{
	if (!kc || len == 0)
		return;
	uintptr_t end = start + len;
	for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
		struct k3_repack_entry **pp = &kc->repack_ht[b];
		while (*pp) {
			struct k3_repack_entry *e = *pp;
			uintptr_t p = (uintptr_t)e->src_w;
			if (p >= start && p < end) {
				*pp = e->next;
				free(e->raw);
				free(e);
			} else {
				pp = &e->next;
			}
		}
	}
}

static void k3_repack_clear_all(struct k3_ctx *kc)
{
	if (!kc)
		return;
	for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
		struct k3_repack_entry *e = kc->repack_ht[b];
		kc->repack_ht[b] = NULL;
		while (e) {
			struct k3_repack_entry *nx = e->next;
			free(e->raw);
			free(e);
			e = nx;
		}
	}
}

static void k3_kv16_clear_all(struct k3_ctx *kc)
{
	if (!kc)
		return;
	for (int i = 0; i < kc->n_kv16; i++) {
		free(kc->kv16[i].k16_raw);
		free(kc->kv16[i].v16_raw);
		free(kc->kv16[i].kp_raw);
		free(kc->kv16[i].vp_raw);
	}
	kc->n_kv16 = 0;
}

static void k3_kv16_invalidate_range(struct k3_ctx *kc, uintptr_t start, size_t len, int do_free)
{
	if (!kc || len == 0 || kc->n_kv16 == 0)
		return;
	uintptr_t end = start + len;
	int i = 0;
	while (i < kc->n_kv16) {
		struct k3_kv16_entry *e = &kc->kv16[i];
		uintptr_t kp = (uintptr_t)e->k_src;
		uintptr_t vp = (uintptr_t)e->v_src;
		size_t span = (size_t)e->cap_pos * (size_t)e->kv_stride * sizeof(float);
		int hit = (kp >= start && kp < end) || (vp >= start && vp < end) ||
			  (span > 0 && start >= kp && start < kp + span) ||
			  (span > 0 && start >= vp && start < vp + span);
		if (hit) {
			if (do_free) {
				free(e->k16_raw);
				free(e->v16_raw);
				free(e->kp_raw);
				free(e->vp_raw);
				kc->kv16[i] = kc->kv16[--kc->n_kv16];
				continue;
			}
			e->synced_pos = 0;
			e->packed_t64 = 0;
		}
		i++;
	}
}

static int k3_kv16_run_attn(struct k3_ctx *kc, const float *q,
			    const float *Kc, const float *Vc, float *out,
			    int rows, int heads, int kv, int hd,
			    int pos0, float scale, float softcap, int window)
{
	if (!kc || !k3ai_get_ime2() || kc->use_f16_kv == 0)
		return 0;
	if (kc->use_f16_kv < 0 && heads * hd < 1024 && (pos0 + rows) <= 128)
		return 0;
	if (!(hd == 64 || hd == 128 || hd == 256))
		return 0;
	if (kv <= 0 || (heads % kv) != 0 || (heads / kv) > 8 || heads > 32)
		return 0;

	const int kv_stride = kv * hd;
	const int need_pos = pos0 + rows;
	struct k3_kv16_entry *e = NULL;
	for (int i = 0; i < kc->n_kv16; i++) {
		if (kc->kv16[i].k_src == Kc && kc->kv16[i].v_src == Vc) {
			e = &kc->kv16[i];
			break;
		}
	}
	if (!e) {
		if (kc->n_kv16 >= K3_KV16_MAX)
			return 0;
		e = &kc->kv16[kc->n_kv16++];
		memset(e, 0, sizeof(*e));
		e->k_src = Kc;
		e->v_src = Vc;
		e->kv_stride = kv_stride;
	} else if (e->kv_stride != kv_stride) {
		free(e->k16_raw);
		free(e->v16_raw);
		free(e->kp_raw);
		free(e->vp_raw);
		e->k16_raw = e->v16_raw = NULL;
		e->k16 = e->v16 = NULL;
		e->kp_raw = e->vp_raw = NULL;
		e->kp = e->vp = NULL;
		e->kv_stride = kv_stride;
		e->cap_pos = 0;
		e->synced_pos = 0;
		e->packed_cap_t64 = 0;
		e->packed_t64 = 0;
	}

	if (need_pos > e->cap_pos) {
		int new_cap = (e->cap_pos > 0) ? (e->cap_pos * 2) : 1024;
		while (new_cap < need_pos)
			new_cap *= 2;
		size_t bytes = (size_t)new_cap * (size_t)kv_stride * sizeof(uint16_t);
		void *kr = malloc(bytes + 64u);
		void *vr = malloc(bytes + 64u);
		if (!kr || !vr) {
			free(kr);
			free(vr);
			return 0;
		}
		uint16_t *k16 = (uint16_t *)(((uintptr_t)kr + 63u) & ~(uintptr_t)63u);
		uint16_t *v16 = (uint16_t *)(((uintptr_t)vr + 63u) & ~(uintptr_t)63u);
		if (e->synced_pos > 0 && e->k16 && e->v16) {
			size_t copy_b = (size_t)e->synced_pos * (size_t)kv_stride * sizeof(uint16_t);
			memcpy(k16, e->k16, copy_b);
			memcpy(v16, e->v16, copy_b);
		}
		free(e->k16_raw);
		free(e->v16_raw);
		e->k16_raw = kr;
		e->v16_raw = vr;
		e->k16 = k16;
		e->v16 = v16;
		e->cap_pos = new_cap;
	}

	/* Sync newly written FP32 KV rows [s0 .. need_pos-1] into FP16 shadow */
	int s0 = (pos0 > e->synced_pos) ? e->synced_pos : pos0;
	int n_sync = need_pos - s0;
	if (n_sync > 0) {
		size_t off = (size_t)s0 * (size_t)kv_stride;
		int cnt = n_sync * kv_stride;
		k3ai_f32_to_f16(Kc + off, e->k16 + off, cnt);
		k3ai_f32_to_f16(Vc + off, e->v16 + off, cnt);
	}
	e->synced_pos = need_pos;
	if (s0 < e->packed_t64 * 64)
		e->packed_t64 = s0 / 64;

	/* Incrementally pre-pack full 64-pos IME2 KV tiles (prefill + every 64th decode tok) */
	if (need_pos >= 64) {
		int want_t64 = need_pos / 64;
		if (want_t64 > e->packed_cap_t64) {
			int new_t64 = (e->packed_cap_t64 > 0) ? (e->packed_cap_t64 * 2) : 16;
			while (new_t64 < want_t64)
				new_t64 *= 2;
			size_t pbytes = (size_t)new_t64 * 64u * (size_t)kv_stride * sizeof(uint16_t);
			void *kpr = malloc(pbytes + 64u);
			void *vpr = malloc(pbytes + 64u);
			if (kpr && vpr) {
				uint16_t *kp = (uint16_t *)(((uintptr_t)kpr + 63u) & ~(uintptr_t)63u);
				uint16_t *vp = (uint16_t *)(((uintptr_t)vpr + 63u) & ~(uintptr_t)63u);
				if (e->packed_t64 > 0 && e->kp && e->vp) {
					size_t cp = (size_t)e->packed_t64 * 64u * (size_t)kv_stride * sizeof(uint16_t);
					memcpy(kp, e->kp, cp);
					memcpy(vp, e->vp, cp);
				}
				free(e->kp_raw);
				free(e->vp_raw);
				e->kp_raw = kpr;
				e->vp_raw = vpr;
				e->kp = kp;
				e->vp = vp;
				e->packed_cap_t64 = new_t64;
			} else {
				free(kpr);
				free(vpr);
			}
		}
		if (e->kp && e->vp && want_t64 <= e->packed_cap_t64 && want_t64 > e->packed_t64) {
			k3ai_kv_pack_ime2_tiles64(e->k16, e->v16, e->kp, e->vp,
						  e->packed_t64, want_t64, kv, hd);
			e->packed_t64 = want_t64;
		}
	}

	k3ai_attention_gqa_rows_f16kv_packed(q, e->k16, e->v16,
					     e->kp, e->vp, e->packed_t64, out,
					     rows, heads, kv, hd, pos0,
					     scale, softcap, window);
	return 1;
}

static int k3_should_use_q8k(const struct k3_ctx *kc, int n, int k)
{
	(void)n;
	if (kc->use_q8k >= 0)
		return kc->use_q8k;
	/* Auto: keep exact F32 dequant for tiny --selftest (K <= 512),
	 * enable Q8_K + IME2 fast path automatically on all real LLMs (K >= 896). */
	return (k >= 768) ? 1 : 0;
}

static const void *k3_get_repacked(struct k3_ctx *kc, const void *w,
				   int out_dim, int k, int wtype)
{
	if (!kc->use_repack || !k3ai_get_ime2() || !w || out_dim <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return NULL;
	unsigned h = k3_repack_hash(w);
	for (struct k3_repack_entry *e = kc->repack_ht[h]; e; e = e->next) {
		if (e->src_w == w && e->out_dim == out_dim && e->k == k && e->wtype == wtype)
			return e->repacked;
	}
	size_t bytes = (wtype == K3_WTYPE_Q6_K)
		? k3ai_q6k_compact_repack_bytes(out_dim, k)
		: (wtype == K3_WTYPE_Q5_K)
		? k3ai_q5k_compact_repack_bytes(out_dim, k)
		: (wtype > K3_WTYPE_Q6_K)
		? k3ai_q8_repack_ime2_bytes(out_dim, k)
		: (wtype == K3_WTYPE_Q4_0)
		? k3ai_q4_0_repack_ime2_bytes(out_dim, k)
		: k3ai_q4k_repack_ime2_bytes(out_dim, k);
	if (bytes == 0)
		return NULL;
	void *raw = malloc(bytes + 64);
	if (!raw)
		return NULL;
	void *aligned = (void *)(((uintptr_t)raw + 63) & ~(uintptr_t)63);
	if (wtype == K3_WTYPE_Q4_0)
		k3ai_q4_0_repack_ime2(w, aligned, out_dim, k);
	else if (wtype == K3_WTYPE_Q4_1)
		k3ai_q4_1_repack_ime2(w, aligned, out_dim, k);
	else if (wtype == K3_WTYPE_Q6_K)
		k3ai_q6k_compact_repack_ime2(w, aligned, out_dim, k);
	else if (wtype == K3_WTYPE_Q5_K)
		k3ai_q5k_compact_repack_ime2(w, aligned, out_dim, k);
	else if (wtype == K3_WTYPE_Q8_0)
		k3ai_q8_0_repack_ime2(w, aligned, out_dim, k);
	else
		k3ai_q4k_repack_ime2(w, aligned, out_dim, k);
	struct k3_repack_entry *e = (struct k3_repack_entry *)malloc(sizeof(*e));
	if (!e) {
		free(raw);
		return NULL;
	}
	e->src_w = w;
	e->out_dim = out_dim;
	e->k = k;
	e->wtype = wtype;
	e->raw = raw;
	e->repacked = aligned;
	e->next = kc->repack_ht[h];
	kc->repack_ht[h] = e;
	return aligned;
}

static const void *k3_get_q4k_repacked(struct k3_ctx *kc, const void *w, int out_dim, int k)
{
	return k3_get_repacked(kc, w, out_dim, k, K3_WTYPE_Q4_K);
}

static void k3_run_q4_01_gemv_batch(struct k3_ctx *kc, const void *W,
				    const float *x, float *y, int T, int N, int K,
				    int wtype)
{
	if ((K % K3AI_QK_K) == 0 && k3ai_get_ime2() && k3_should_use_q8k(kc, N, K)) {
		const void *rep = k3_get_repacked(kc, W, N, K, wtype);
		k3ai_block_q8_k_t *q8 = rep ? k3_quantize_q8k_cached(kc, x, T, K) : NULL;
		if (rep && q8) {
			if (wtype == K3_WTYPE_Q4_0) {
				if (T == 1) {
					k3ai_q4_0_gemv_repacked_ime2(rep, q8, y, N, K);
				} else if (T >= 5) {
					void *a_hp = k3_get_a_hp_scratch(kc, k3ai_q4_0_pack_a_hp_bytes(T, K));
					if (a_hp) {
						if (kc->a_hp_cache_kind != 1) {
							k3ai_q4_0_pack_a_hp_q8k(q8, a_hp, T, K);
							kc->a_hp_cache_kind = 1;
						}
						k3ai_q4_0_gemm_repacked_hp_ime2(rep, a_hp, q8, y, T, N, K);
					} else {
						k3ai_q4_0_gemm_repacked_ime2(rep, q8, y, T, N, K);
					}
				} else {
					k3ai_q4_0_gemm_repacked_ime2(rep, q8, y, T, N, K);
				}
			} else {
				if (T == 1) {
					k3ai_q4k_gemv_repacked_ime2(rep, q8, y, N, K);
				} else if (T >= 5) {
					void *a_hp = k3_get_a_hp_scratch(kc, k3ai_q4k_pack_a_hp_bytes(T, K));
					if (a_hp) {
						if (kc->a_hp_cache_kind != 2) {
							k3ai_q4k_pack_a_hp_q8k(q8, a_hp, T, K);
							kc->a_hp_cache_kind = 2;
						}
						k3ai_q4k_gemm_repacked_hp_ime2(rep, a_hp, q8, y, T, N, K);
					} else {
						k3ai_q4k_gemm_repacked_ime2(rep, q8, y, T, N, K);
					}
				} else {
					k3ai_q4k_gemm_repacked_ime2(rep, q8, y, T, N, K);
				}
			}
			if (y == kc->q8k_cache_x)
				k3_invalidate_a_cache(kc);
			return;
		}
	}
	if (wtype == K3_WTYPE_Q4_0) {
		k3ai_block_q8_0_t *q80 = k3_get_q8_0_scratch(kc, K, T);
		if (q80) {
			int nb = K / K3AI_QK8_0;
			for (int t = 0; t < T; t++)
				k3ai_quantize_q8_0_f32(x + (size_t)t * K, q80 + (size_t)t * nb, K);
			if (T == 1)
				k3ai_q4_0_gemv_q8_0(W, q80, y, N, K);
			else
				k3ai_q4_0_gemm_q8_0(W, q80, y, T, N, K);
			return;
		}
	}
	for (int t = 0; t < T; t++)
		k3ai_q4_1_gemv_f32(W, x + (size_t)t * K, y + (size_t)t * N, N, K);
}

static void k3_run_q4k_gemv_batch(struct k3_ctx *kc, const void *W,
				  const float *x, float *y, int T, int N, int K)
{
	if (k3_should_use_q8k(kc, N, K)) {
		k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, T, K);
		if (q8) {
			const void *rep = k3_get_q4k_repacked(kc, W, N, K);
			if (rep) {
				if (T == 1) {
					k3ai_q4k_gemv_repacked_ime2(rep, q8, y, N, K);
				} else if (T >= 5) {
					void *a_hp = k3_get_a_hp_scratch(kc, k3ai_q4k_pack_a_hp_bytes(T, K));
					if (a_hp) {
						if (kc->a_hp_cache_kind != 2) {
							k3ai_q4k_pack_a_hp_q8k(q8, a_hp, T, K);
							kc->a_hp_cache_kind = 2;
						}
						k3ai_q4k_gemm_repacked_hp_ime2(rep, a_hp, q8, y, T, N, K);
					} else {
						k3ai_q4k_gemm_repacked_ime2(rep, q8, y, T, N, K);
					}
				} else {
					k3ai_q4k_gemm_repacked_ime2(rep, q8, y, T, N, K);
				}
				if (y == kc->q8k_cache_x)
					k3_invalidate_a_cache(kc);
				return;
			}
			if (T == 1)
				k3ai_q4k_gemv_q8k(W, q8, y, N, K);
			else
				k3ai_q4k_gemm_q8k(W, q8, y, T, N, K);
			if (y == kc->q8k_cache_x)
				k3_invalidate_a_cache(kc);
			return;
		}
	}
	for (int t = 0; t < T; t++)
		k3ai_q4k_gemv_f32(W, x + (size_t)t * K, y + (size_t)t * N, N, K);
}

static void k3_run_q6k_gemv_batch(struct k3_ctx *kc, const void *W,
				  const float *x, float *y, int T, int N, int K)
{
	if (k3_should_use_q8k(kc, N, K)) {
		k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, T, K);
		if (q8) {
			const void *rep = k3_get_repacked(kc, W, N, K, K3_WTYPE_Q6_K);
			if (rep) {
				if (T == 1) {
					k3ai_q6k_gemv_compact_ime2(rep, q8, y, N, K);
				} else {
					void *a_hp2 = k3_get_a_hp2_scratch(kc, k3ai_q6k_compact_pack_a_bytes(T, K));
					if (a_hp2) {
						if (kc->a_hp2_cache_kind != 5) {
							k3ai_q6k_compact_pack_a_q8k(q8, a_hp2, T, K);
							kc->a_hp2_cache_kind = 5;
						}
						k3ai_q6k_gemm_compact_a_ime2(rep, a_hp2, q8, y, T, N, K);
					} else {
						k3ai_q6k_gemm_compact_ime2(rep, q8, y, T, N, K);
					}
				}
				if (y == kc->q8k_cache_x)
					k3_invalidate_a_cache(kc);
				return;
			}
			if (T == 1)
				k3ai_q6k_gemv_q8k(W, q8, y, N, K);
			else
				k3ai_q6k_gemm_q8k(W, q8, y, T, N, K);
			if (y == kc->q8k_cache_x)
				k3_invalidate_a_cache(kc);
			return;
		}
	}
	for (int t = 0; t < T; t++)
		k3ai_q6k_gemv_f32(W, x + (size_t)t * K, y + (size_t)t * N, N, K);
}

static void k3_run_q5k_gemv_batch(struct k3_ctx *kc, const void *W,
				  const float *x, float *y, int T, int N, int K)
{
	if ((K % K3AI_QK_K) == 0 && k3_should_use_q8k(kc, N, K)) {
		k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, T, K);
		if (q8) {
			const void *rep = k3_get_repacked(kc, W, N, K, K3_WTYPE_Q5_K);
			if (rep) {
				if (T == 1) {
					k3ai_q5k_gemv_compact_ime2(rep, q8, y, N, K);
				} else {
					void *a_hp2 = k3_get_a_hp2_scratch(kc, k3ai_q5k_compact_pack_a_bytes(T, K));
					if (a_hp2) {
						if (kc->a_hp2_cache_kind != 4) {
							k3ai_q5k_compact_pack_a_q8k(q8, a_hp2, T, K);
							kc->a_hp2_cache_kind = 4;
						}
						k3ai_q5k_gemm_compact_a_ime2(rep, a_hp2, q8, y, T, N, K);
					} else {
						k3ai_q5k_gemm_compact_ime2(rep, q8, y, T, N, K);
					}
				}
				if (y == kc->q8k_cache_x)
					k3_invalidate_a_cache(kc);
				return;
			}
			if (T == 1)
				k3ai_q5k_gemv_q8k(W, q8, y, N, K);
			else
				k3ai_q5k_gemm_q8k(W, q8, y, T, N, K);
			if (y == kc->q8k_cache_x)
				k3_invalidate_a_cache(kc);
			return;
		}
	}
	for (int t = 0; t < T; t++)
		k3ai_q5k_gemv_f32(W, x + (size_t)t * K, y + (size_t)t * N, N, K);
}

static void k3_run_q8_0_gemv_batch(struct k3_ctx *kc, const void *W,
				   const float *x, float *y, int T, int N, int K)
{
	if ((K % K3AI_QK_K) == 0 && k3ai_get_ime2() && k3_should_use_q8k(kc, N, K)) {
		const void *rep = k3_get_repacked(kc, W, N, K, K3_WTYPE_Q8_0);
		k3ai_block_q8_k_t *q8 = rep ? k3_quantize_q8k_cached(kc, x, T, K) : NULL;
		if (rep && q8) {
			if (T == 1) {
				k3ai_q8_gemv_repacked_ime2(rep, q8, y, N, K, 1);
			} else if (T >= 5) {
				void *a_hp2 = k3_get_a_hp2_scratch(kc, k3ai_q8_pack_a_hp_bytes(T, K));
				if (a_hp2) {
					if (kc->a_hp2_cache_kind != 3) {
						k3ai_q8_pack_a_hp_q8k(q8, a_hp2, T, K);
						kc->a_hp2_cache_kind = 3;
					}
					k3ai_q8_gemm_repacked_hp_ime2(rep, a_hp2, q8, y, T, N, K, 0);
				} else {
					k3ai_q8_gemm_repacked_ime2(rep, q8, y, T, N, K, 1);
				}
			} else {
				k3ai_q8_gemm_repacked_ime2(rep, q8, y, T, N, K, 1);
			}
			if (y == kc->q8k_cache_x)
				k3_invalidate_a_cache(kc);
			return;
		}
	}
	if (!k3_should_use_q8k(kc, N, K) && K <= 512) {
		float wrow[512];
		for (int n = 0; n < N; n++) {
			k3ai_q8_0_dequant_row(W, n, wrow, K);
			for (int t = 0; t < T; t++) {
				const float *xt = x + (size_t)t * (size_t)K;
				float s = 0.0f;
				for (int j = 0; j < K; j++)
					s += wrow[j] * xt[j];
				y[(size_t)t * (size_t)N + (size_t)n] = s;
			}
		}
		return;
	}
	k3ai_block_q8_0_t *q80 = k3_get_q8_0_scratch(kc, K, T);
	if (q80) {
		int nb = K / K3AI_QK8_0;
		for (int t = 0; t < T; t++)
			k3ai_quantize_q8_0_f32(x + (size_t)t * K, q80 + (size_t)t * nb, K);
		if (T == 1)
			k3ai_q8_0_gemv_q8_0(W, q80, y, N, K);
		else
			k3ai_q8_0_gemm_q8_0(W, q80, y, T, N, K);
	}
}

/* ---------------- Kernel Dispatch IDs & Parameter Helpers ---------------- */

enum k3_op_id {
	K3_OP_SIM_FALLBACK = 0,
	K3_OP_VEC_ADD,
	K3_OP_VEC_MUL,
	K3_OP_SCALE_F32,
	K3_OP_SILU,
	K3_OP_SILU_MUL,
	K3_OP_GELU,
	K3_OP_GELU_MUL,
	K3_OP_GELU_MUL_ROWS,
	K3_OP_SOFTMAX,
	K3_OP_RMSNORM,
	K3_OP_ADD_RMSNORM,
	K3_OP_ADD_RMSNORM_ROWS,
	K3_OP_LAYERNORM,
	K3_OP_RMS_ADD,
	K3_OP_RMS_ADD_SCALE,
	K3_OP_RMS_ADD_SCALE_NORM,
	K3_OP_SIGMOID_MUL,
	K3_OP_SSM_CONV_SILU,
	K3_OP_GDN_STEP,
	K3_OP_ROPE_NEOX_PART,
	K3_OP_ARGMAX_F32,
	K3_OP_GEMV,
	K3_OP_GEMM,
	K3_OP_Q4K_GEMV,
	K3_OP_Q6K_GEMV,
	K3_OP_Q5K_GEMV,
	K3_OP_Q8_0_GEMV,
	K3_OP_Q4K_GEMM,
	K3_OP_Q5K_GEMM,
	K3_OP_Q6K_GEMM,
	K3_OP_Q8_0_GEMM,
	K3_OP_Q4_0_GEMM,
	K3_OP_Q4_1_GEMM,
	K3_OP_Q4K_GEMV2,
	K3_OP_Q4K_GEMVC3,
	K3_OP_Q6K_GEMV2,
	K3_OP_Q6K_GEMVC3,
	K3_OP_Q4K_GEMV3,
	K3_OP_Q4K_GEMV3X2,
	K3_OP_Q6K_GEMV3,
	K3_OP_Q4_0_GEMV,
	K3_OP_Q4_0_GEMV2,
	K3_OP_Q4_0_GEMVC3,
	K3_OP_Q4_0_GEMV3,
	K3_OP_Q4_0_GEMV3X2,
	K3_OP_Q4_0_ROW,
	K3_OP_Q4_1_GEMV,
	K3_OP_Q4_1_GEMV2,
	K3_OP_Q4_1_GEMVC3,
	K3_OP_Q4K_ROW,
	K3_OP_Q5K_ROW,
	K3_OP_Q6K_ROW,
	K3_OP_Q8_0_ROW,
	K3_OP_ATTN_DECODE,
	K3_OP_ATTN_GQA,
	K3_OP_ATTN_GQA_SC,
	K3_OP_ATTN_GQA_ROWS,
	K3_OP_ROPE,
	K3_OP_ROPE_NEOX,
	K3_OP_ROPE_SCALED,
	K3_OP_ROPE_NEOX_SCALED,
	K3_OP_ROPE_QK,
	K3_OP_PREPACK,
};

static int k3_resolve_op(const char *name)
{
	if (!strcmp(name, "q4k_gemv")) return K3_OP_Q4K_GEMV;
	if (!strcmp(name, "q6k_gemv")) return K3_OP_Q6K_GEMV;
	if (!strcmp(name, "q5k_gemv")) return K3_OP_Q5K_GEMV;
	if (!strcmp(name, "q8_0_gemv")) return K3_OP_Q8_0_GEMV;
	if (!strcmp(name, "q4k_gemm")) return K3_OP_Q4K_GEMM;
	if (!strcmp(name, "q5k_gemm")) return K3_OP_Q5K_GEMM;
	if (!strcmp(name, "q6k_gemm")) return K3_OP_Q6K_GEMM;
	if (!strcmp(name, "q8_0_gemm")) return K3_OP_Q8_0_GEMM;
	if (!strcmp(name, "q4_0_gemm")) return K3_OP_Q4_0_GEMM;
	if (!strcmp(name, "q4_1_gemm")) return K3_OP_Q4_1_GEMM;
	if (!strcmp(name, "q4k_gemv2")) return K3_OP_Q4K_GEMV2;
	if (!strcmp(name, "q4k_gemvc3") || !strcmp(name, "q4k_gemvc3s1")) return K3_OP_Q4K_GEMVC3;
	if (!strcmp(name, "q6k_gemv2")) return K3_OP_Q6K_GEMV2;
	if (!strcmp(name, "q6k_gemvc3")) return K3_OP_Q6K_GEMVC3;
	if (!strcmp(name, "q4k_gemv3")) return K3_OP_Q4K_GEMV3;
	if (!strcmp(name, "q4k_gemv3x2")) return K3_OP_Q4K_GEMV3X2;
	if (!strcmp(name, "q6k_gemv3")) return K3_OP_Q6K_GEMV3;
	if (!strcmp(name, "q4_0_gemv")) return K3_OP_Q4_0_GEMV;
	if (!strcmp(name, "q4_0_gemv2")) return K3_OP_Q4_0_GEMV2;
	if (!strcmp(name, "q4_0_gemvc3")) return K3_OP_Q4_0_GEMVC3;
	if (!strcmp(name, "q4_0_gemv3")) return K3_OP_Q4_0_GEMV3;
	if (!strcmp(name, "q4_0_gemv3x2")) return K3_OP_Q4_0_GEMV3X2;
	if (!strcmp(name, "q4_0_row")) return K3_OP_Q4_0_ROW;
	if (!strcmp(name, "q4_1_gemv")) return K3_OP_Q4_1_GEMV;
	if (!strcmp(name, "q4_1_gemv2")) return K3_OP_Q4_1_GEMV2;
	if (!strcmp(name, "q4_1_gemvc3")) return K3_OP_Q4_1_GEMVC3;
	if (!strcmp(name, "q4k_row")) return K3_OP_Q4K_ROW;
	if (!strcmp(name, "q5k_row")) return K3_OP_Q5K_ROW;
	if (!strcmp(name, "q6k_row")) return K3_OP_Q6K_ROW;
	if (!strcmp(name, "q8_0_row")) return K3_OP_Q8_0_ROW;
	if (!strcmp(name, "gemv")) return K3_OP_GEMV;
	if (!strcmp(name, "gemm") || !strcmp(name, "tiled_gemm")) return K3_OP_GEMM;
	if (!strcmp(name, "rmsnorm")) return K3_OP_RMSNORM;
	if (!strcmp(name, "add_rmsnorm")) return K3_OP_ADD_RMSNORM;
	if (!strcmp(name, "add_rmsnorm_rows")) return K3_OP_ADD_RMSNORM_ROWS;
	if (!strcmp(name, "layernorm")) return K3_OP_LAYERNORM;
	if (!strcmp(name, "rms_add")) return K3_OP_RMS_ADD;
	if (!strcmp(name, "rms_add_scale")) return K3_OP_RMS_ADD_SCALE;
	if (!strcmp(name, "rms_add_scale_norm")) return K3_OP_RMS_ADD_SCALE_NORM;
	if (!strcmp(name, "silu")) return K3_OP_SILU;
	if (!strcmp(name, "silu_mul")) return K3_OP_SILU_MUL;
	if (!strcmp(name, "sigmoid_mul")) return K3_OP_SIGMOID_MUL;
	if (!strcmp(name, "ssm_conv_silu")) return K3_OP_SSM_CONV_SILU;
	if (!strcmp(name, "gdn_step")) return K3_OP_GDN_STEP;
	if (!strcmp(name, "rope_neox_part")) return K3_OP_ROPE_NEOX_PART;
	if (!strcmp(name, "gelu")) return K3_OP_GELU;
	if (!strcmp(name, "gelu_mul")) return K3_OP_GELU_MUL;
	if (!strcmp(name, "gelu_mul_rows")) return K3_OP_GELU_MUL_ROWS;
	if (!strcmp(name, "softmax")) return K3_OP_SOFTMAX;
	if (!strcmp(name, "vec_add")) return K3_OP_VEC_ADD;
	if (!strcmp(name, "vec_mul")) return K3_OP_VEC_MUL;
	if (!strcmp(name, "scale_f32")) return K3_OP_SCALE_F32;
	if (!strcmp(name, "argmax_f32")) return K3_OP_ARGMAX_F32;
	if (!strcmp(name, "attention_decode")) return K3_OP_ATTN_DECODE;
	if (!strcmp(name, "attention_decode_gqa") ||
	    !strcmp(name, "attention_decode_gqa2") ||
	    !strcmp(name, "attention_decode_gqa3")) return K3_OP_ATTN_GQA;
	if (!strcmp(name, "attention_decode_gqa_sc")) return K3_OP_ATTN_GQA_SC;
	if (!strcmp(name, "attention_decode_gqa_rows")) return K3_OP_ATTN_GQA_ROWS;
	if (!strcmp(name, "rope")) return K3_OP_ROPE;
	if (!strcmp(name, "rope_neox")) return K3_OP_ROPE_NEOX;
	if (!strcmp(name, "rope_scaled")) return K3_OP_ROPE_SCALED;
	if (!strcmp(name, "rope_neox_scaled")) return K3_OP_ROPE_NEOX_SCALED;
	if (!strcmp(name, "rope_qk")) return K3_OP_ROPE_QK;
	if (!strcmp(name, "k3_prepack")) return K3_OP_PREPACK;
	return K3_OP_SIM_FALLBACK;
}

/* Skip NVIDIA GPU-repacked 16-row '*r' and Orin-specific '*_an*' kernels so
 * libllm keeps weights in standard GGUF row-major Q4_K/Q6_K layout for libk3ai. */
static int k3_skip_kernel(const char *name)
{
	if (strstr(name, "_an") != NULL)
		return 1;
	if (!strcmp(name, "q4k_gemvr") || !strcmp(name, "q4k_gemv3r") ||
	    !strcmp(name, "q4k_gemv3r_rope") || !strcmp(name, "q4k_rowr") ||
	    !strcmp(name, "q4k_gemv2r") || !strcmp(name, "q4k_gemvc3r") ||
	    !strcmp(name, "q4k_gemvc6r") || !strcmp(name, "q4k_gemvc7r") ||
	    !strcmp(name, "q4k_gemvc8r") ||
	    !strcmp(name, "q6k_gemvr") || !strcmp(name, "q6k_gemv3r") ||
	    !strcmp(name, "q6k_rowr") ||
	    !strcmp(name, "q6k_gemv2r") || !strcmp(name, "q6k_gemvc3r") ||
	    !strcmp(name, "q6k_gemvc6r") || !strcmp(name, "q6k_gemvc7r") ||
	    !strcmp(name, "q6k_gemvc8r") ||
	    !strcmp(name, "q4q6k_gemv3r") || !strcmp(name, "q4q6k_gemv3r_rope"))
		return 1;
	return 0;
}

static inline uint64_t rd64(const uint8_t *p)
{
	uint64_t v;
	memcpy(&v, p, 8);
	return v;
}

static inline int32_t rd32(const uint8_t *p)
{
	int32_t v;
	memcpy(&v, p, 4);
	return v;
}

static inline float rdflt(const uint8_t *p)
{
	float v;
	memcpy(&v, p, 4);
	return v;
}

#define K3_PTR(b, off, T) ((T)(uintptr_t)rd64((b) + (off)))
#define K3_INT(b, off)    ((int)rd32((b) + (off)))

/* Fallback execution through compiled sim_kernels.c C twins */
static CUresult k3_launch_sim_twin(CUfunction f, const struct kuda_launch_cfg *cfg)
{
	const struct kuda_sim_module *sm = &kuda_sim_module_ops;
	if (!f->mod->image_copy && f->mod->be_priv)
		sm = (const struct kuda_sim_module *)f->mod->be_priv;

	const struct kuda_sim_kernel *sk = NULL;
	for (unsigned i = 0; i < sm->nkernels; i++) {
		if (strcmp(sm->kernels[i].name, f->kernel->name) == 0) {
			sk = &sm->kernels[i];
			break;
		}
	}
	if (!sk)
		return KUDA_ERROR_NOT_FOUND;

	kuda_sim_gridDim.x = cfg->grid[0];
	kuda_sim_gridDim.y = cfg->grid[1];
	kuda_sim_gridDim.z = cfg->grid[2];
	kuda_sim_blockDim.x = cfg->block[0];
	kuda_sim_blockDim.y = cfg->block[1];
	kuda_sim_blockDim.z = cfg->block[2];

	if (sk->flags & KUDA_SIM_KERNEL_WHOLE_LAUNCH) {
		kuda_sim_blockIdx.x = kuda_sim_blockIdx.y = kuda_sim_blockIdx.z = 0;
		kuda_sim_threadIdx.x = kuda_sim_threadIdx.y = kuda_sim_threadIdx.z = 0;
		sk->invoke(cfg->params);
		return KUDA_SUCCESS;
	}

	for (unsigned bz = 0; bz < cfg->grid[2]; bz++)
		for (unsigned by = 0; by < cfg->grid[1]; by++)
			for (unsigned bx = 0; bx < cfg->grid[0]; bx++) {
				kuda_sim_blockIdx.x = bx;
				kuda_sim_blockIdx.y = by;
				kuda_sim_blockIdx.z = bz;
				for (unsigned tz = 0; tz < cfg->block[2]; tz++)
					for (unsigned ty = 0; ty < cfg->block[1]; ty++)
						for (unsigned tx = 0; tx < cfg->block[0]; tx++) {
							kuda_sim_threadIdx.x = tx;
							kuda_sim_threadIdx.y = ty;
							kuda_sim_threadIdx.z = tz;
							sk->invoke(cfg->params);
						}
			}
	return KUDA_SUCCESS;
}

/* ---------------- KUDA Backend Operations ---------------- */

static int k3_probe(void)
{
	return 1;
}

static CUresult k3_device_name(CUdevice dev, char *name, int len)
{
	(void)dev;
	int ai_cores[K3_POOL_MAX_THREADS];
	int n_x100 = 4;
	int n_ai = k3_want_ai_cores() ? k3_collect_ai_cores(ai_cores, &n_x100) : 0;
	const char *desc = (n_ai > 0)
		? (k3_want_ime2()
			? "SpacemiT K3 8x A100 AI (RVV 1.0 VLEN=1024 + IME2 + Zvfh)"
			: "SpacemiT K3 8x A100 AI (RVV 1.0 VLEN=1024 + Zvfh)")
		: "SpacemiT K3 8x X100 (RVV 1.0 VLEN=256 + Zvfh)";
	strncpy(name, desc, (size_t)len - 1);
	name[len - 1] = '\0';
	return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
	switch (attrib) {
	case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:          *pi = 1024; break;
	case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:                *pi = 1024; break;
	case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:                *pi = 1024; break;
	case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:                *pi = 64; break;
	case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_X:                 *pi = 0x7fffffff; break;
	case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Y:                 *pi = 65535; break;
	case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Z:                 *pi = 65535; break;
	case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK:    *pi = 48 * 1024; break;
	case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:          *pi = 64 * 1024; break;
	case KU_DEVICE_ATTRIBUTE_WARP_SIZE:                      *pi = 32; break;
	case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_BLOCK:        *pi = 65536; break;
	case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:                     *pi = 2200000; break;
	case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:           *pi = k3_query_cores(); break;
	case KU_DEVICE_ATTRIBUTE_INTEGRATED:                     *pi = 1; break;
	case KU_DEVICE_ATTRIBUTE_CAN_MAP_HOST_MEMORY:            *pi = 1; break;
	case KU_DEVICE_ATTRIBUTE_CONCURRENT_KERNELS:             *pi = 0; break;
	case KU_DEVICE_ATTRIBUTE_MEMORY_CLOCK_RATE:              *pi = 3200000; break;
	case KU_DEVICE_ATTRIBUTE_GLOBAL_MEMORY_BUS_WIDTH:        *pi = 128; break;
	case KU_DEVICE_ATTRIBUTE_L2_CACHE_SIZE:                  *pi = 4 * 1024 * 1024; break;
	case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_MULTIPROCESSOR: *pi = 1024; break;
	case KU_DEVICE_ATTRIBUTE_ASYNC_ENGINE_COUNT:             *pi = 0; break;
	case KU_DEVICE_ATTRIBUTE_UNIFIED_ADDRESSING:             *pi = 1; break;
	case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:       *pi = 8; break;
	case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:       *pi = 7; break;
	case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_MULTIPROCESSOR:
		*pi = 48 * 1024;
		break;
	case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR: *pi = 65536; break;
	case KU_DEVICE_ATTRIBUTE_COOPERATIVE_LAUNCH:             *pi = 0; break;
	case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK_OPTIN:
		*pi = 48 * 1024;
		break;
	case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:  *pi = 16; break;
	case KU_DEVICE_ATTRIBUTE_RESERVED_SHARED_MEMORY_PER_BLOCK: *pi = 0; break;
	default:
		return KUDA_ERROR_INVALID_VALUE;
	}
	return KUDA_SUCCESS;
}

int kuda_sim_arch_ok(int arch)
{
	(void)arch;
	return 1;
}

static CUresult k3_device_attr(CUdevice dev, CUdevice_attribute attrib, int *pi)
{
	(void)dev;
	return kuda_sim_device_attr(attrib, pi);
}

static CUresult k3_device_total_mem(CUdevice dev, size_t *bytes)
{
	(void)dev;
	*bytes = k3_total_mem();
	return KUDA_SUCCESS;
}

static CUresult k3_ctx_create(CUcontext ctx)
{
	struct k3_ctx *kc = (struct k3_ctx *)calloc(1, sizeof(*kc));
	if (!kc)
		return KUDA_ERROR_OUT_OF_MEMORY;
	int nthreads = k3_query_cores();
	k3_pool_init(&kc->pool, nthreads, k3_want_ai_cores());
	k3ai_set_ime2(kc->pool.offload_all && kc->pool.worker_vlenb == 128 && k3_want_ime2());
	kc->exec.parallel_for = k3_pool_parallel_for;
	kc->exec.pool_ctx = &kc->pool;
	const char *q8k_env = getenv("K3_KUDA_Q8K");
	kc->use_q8k = (q8k_env && *q8k_env) ? (atoi(q8k_env) != 0 ? 1 : 0) : -1;
	const char *rep_env = getenv("K3_KUDA_REPACK");
	kc->use_repack = (rep_env && *rep_env) ? (atoi(rep_env) != 0 ? 1 : 0) : 1;
	const char *f16kv_env = getenv("K3_F16_KV");
	kc->use_f16_kv = (f16kv_env && *f16kv_env) ? (atoi(f16kv_env) != 0 ? 1 : 0) : -1;
	k3ai_set_executor(&kc->exec);
	ctx->be_priv = kc;
	return KUDA_SUCCESS;
}

static CUresult k3_ctx_destroy(CUcontext ctx)
{
	struct k3_ctx *kc = (struct k3_ctx *)ctx->be_priv;
	if (!kc)
		return KUDA_SUCCESS;
	k3ai_set_executor(NULL);
	k3_pool_destroy(&kc->pool);
	k3_repack_clear_all(kc);
	k3_kv16_clear_all(kc);
	free(kc->q8k_scratch);
	free(kc->q8_0_scratch);
	free(kc->q4_0_a_hp_raw);
	free(kc->a_hp2_raw);
	while (kc->allocs) {
		struct k3_alloc *a = kc->allocs;
		kc->allocs = a->next;
		free(a->raw);
	}
	free(kc);
	ctx->be_priv = NULL;
	return KUDA_SUCCESS;
}

static CUresult k3_ctx_sync(CUcontext ctx)
{
	(void)ctx;
	return KUDA_SUCCESS;
}

static unsigned k3_align(unsigned off, unsigned sz)
{
	return (off + sz - 1) & ~(sz - 1);
}

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image, size_t size_hint)
{
	if (!image || size_hint == 0)
		return KUDA_ERROR_INVALID_IMAGE;

	const struct kuda_sim_module *sm = &kuda_sim_module_ops;
	int out = 0;
	for (unsigned i = 0; i < sm->nkernels && out < KUDA_MAX_KERNELS; i++) {
		const struct kuda_sim_kernel *sk = &sm->kernels[i];
		if (k3_skip_kernel(sk->name))
			continue;
		struct kuda_kernel_info *k = &mod->kernels[out++];
		strncpy(k->name, sk->name, KUDA_NAME_MAX - 1);
		k->name[KUDA_NAME_MAX - 1] = '\0';
		k->nparams = (uint16_t)sk->nparams;
		k->param_base = 0x160;
		unsigned off = 0;
		for (unsigned p = 0; p < sk->nparams; p++) {
			unsigned sz = sk->param_size[p];
			off = k3_align(off, sz);
			k->params[p].ordinal = (uint16_t)p;
			k->params[p].offset = (uint16_t)off;
			k->params[p].size = (uint16_t)sz;
			off += sz;
		}
		k->param_total = (uint16_t)k3_align(off, 4);
	}
	static const struct {
		const char *name;
		unsigned    nparams;
		uint8_t     psz[12];
	} k3_extra_kernels[] = {
		{ "q4_0_gemv",   5,  { 8, 8, 8, 4, 4 } },
		{ "q4_0_gemv2",  5,  { 8, 8, 8, 4, 4 } },
		{ "q4_0_gemvc3", 5,  { 8, 8, 8, 4, 4 } },
		{ "q4_0_gemv3",  11, { 8, 8, 4, 8, 8, 4, 8, 8, 4, 8, 4 } },
		{ "q4_0_gemv3x2",11, { 8, 8, 4, 8, 8, 4, 8, 8, 4, 8, 4 } },
		{ "q4_0_row",    4,  { 8, 8, 4, 4 } },
		{ "q4_1_gemv",   5,  { 8, 8, 8, 4, 4 } },
		{ "q4_1_gemv2",  5,  { 8, 8, 8, 4, 4 } },
		{ "q4_1_gemvc3", 5,  { 8, 8, 8, 4, 4 } },
		{ "q5k_gemv",    5,  { 8, 8, 8, 4, 4 } },
		{ "q8_0_gemv",   5,  { 8, 8, 8, 4, 4 } },
		{ "q8_0_row",    4,  { 8, 8, 4, 4 } },
		{ "q4_0_gemm",   6,  { 8, 8, 8, 4, 4, 4 } },
		{ "q4_1_gemm",   6,  { 8, 8, 8, 4, 4, 4 } },
		{ "q4k_gemm",    6,  { 8, 8, 8, 4, 4, 4 } },
		{ "q5k_gemm",    6,  { 8, 8, 8, 4, 4, 4 } },
		{ "q6k_gemm",    6,  { 8, 8, 8, 4, 4, 4 } },
		{ "q8_0_gemm",   6,  { 8, 8, 8, 4, 4, 4 } },
		{ "k3_prepack",  4,  { 8, 4, 4, 4 } },
	};
	for (unsigned i = 0; i < sizeof(k3_extra_kernels) / sizeof(k3_extra_kernels[0]) && out < KUDA_MAX_KERNELS; i++) {
		struct kuda_kernel_info *k = &mod->kernels[out++];
		strncpy(k->name, k3_extra_kernels[i].name, KUDA_NAME_MAX - 1);
		k->name[KUDA_NAME_MAX - 1] = '\0';
		k->nparams = (uint16_t)k3_extra_kernels[i].nparams;
		k->param_base = 0x160;
		unsigned off = 0;
		for (unsigned p = 0; p < k3_extra_kernels[i].nparams; p++) {
			unsigned sz = k3_extra_kernels[i].psz[p];
			off = k3_align(off, sz);
			k->params[p].ordinal = (uint16_t)p;
			k->params[p].offset = (uint16_t)off;
			k->params[p].size = (uint16_t)sz;
			off += sz;
		}
		k->param_total = (uint16_t)k3_align(off, 4);
	}
	mod->nkernels = out;
	mod->arch = 87;
	mod->image_copy = malloc(1); /* non-NULL marks image-loaded module */
	if (!mod->image_copy)
		return KUDA_ERROR_OUT_OF_MEMORY;
	mod->be_priv = NULL;
	return KUDA_SUCCESS;
}

static CUresult k3_module_load(CUmodule mod)
{
	(void)mod;
	return KUDA_SUCCESS;
}

static CUresult k3_module_unload(CUmodule mod)
{
	mod->be_priv = NULL;
	return KUDA_SUCCESS;
}

static CUresult k3_mem_alloc(CUcontext ctx, CUdeviceptr *dptr, size_t bytes)
{
	struct k3_ctx *kc = (struct k3_ctx *)ctx->be_priv;
	size_t total = k3_total_mem();
	if (bytes > total - kc->used)
		return KUDA_ERROR_OUT_OF_MEMORY;
	/* Over-allocate by 64 bytes to guarantee 64-byte alignment of returned CUdeviceptr */
	void *raw = malloc(bytes + K3_ALLOC_HDR + 64);
	if (!raw)
		return KUDA_ERROR_OUT_OF_MEMORY;
	uintptr_t aligned = ((uintptr_t)raw + K3_ALLOC_HDR + 63) & ~(uintptr_t)63;
	struct k3_alloc *a = (struct k3_alloc *)(aligned - K3_ALLOC_HDR);
	a->raw = raw;
	a->size = bytes;
	a->next = kc->allocs;
	kc->allocs = a;
	kc->used += bytes;
	*dptr = (CUdeviceptr)aligned;
	return KUDA_SUCCESS;
}

static CUresult k3_mem_free(CUcontext ctx, CUdeviceptr dptr)
{
	struct k3_ctx *kc = (struct k3_ctx *)ctx->be_priv;
	for (struct k3_alloc **pp = &kc->allocs; *pp; pp = &(*pp)->next) {
		struct k3_alloc *a = *pp;
		if (k3_alloc_base(a) == dptr) {
			k3_repack_invalidate_range(kc, (uintptr_t)dptr, a->size);
			k3_kv16_invalidate_range(kc, (uintptr_t)dptr, a->size, 1);
			k3_invalidate_a_cache(kc);
			*pp = a->next;
			kc->used -= a->size;
			free(a->raw);
			return KUDA_SUCCESS;
		}
	}
	return KUDA_ERROR_INVALID_VALUE;
}

static CUresult k3_mem_info(CUcontext ctx, size_t *free_b, size_t *total_b)
{
	struct k3_ctx *kc = (struct k3_ctx *)ctx->be_priv;
	*total_b = k3_total_mem();
	*free_b = (*total_b > kc->used) ? (*total_b - kc->used) : 0;
	return KUDA_SUCCESS;
}

static CUresult k3_memcpy_h2d(CUcontext ctx, CUdeviceptr dst, const void *src, size_t n)
{
	void *d = k3_range(ctx, dst, n);
	if (!d)
		return KUDA_ERROR_INVALID_VALUE;
	k3_repack_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n);
	k3_kv16_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n, 0);
	k3_invalidate_a_cache((struct k3_ctx *)ctx->be_priv);
	memcpy(d, src, n);
	return KUDA_SUCCESS;
}

static CUresult k3_memcpy_d2h(CUcontext ctx, void *dst, CUdeviceptr src, size_t n)
{
	const void *s = k3_range(ctx, src, n);
	if (!s)
		return KUDA_ERROR_INVALID_VALUE;
	memcpy(dst, s, n);
	return KUDA_SUCCESS;
}

static CUresult k3_memcpy_d2d(CUcontext ctx, CUdeviceptr dst, CUdeviceptr src, size_t n)
{
	void *d = k3_range(ctx, dst, n);
	const void *s = k3_range(ctx, src, n);
	if (!d || !s)
		return KUDA_ERROR_INVALID_VALUE;
	k3_invalidate_a_cache((struct k3_ctx *)ctx->be_priv);
	memmove(d, s, n);
	return KUDA_SUCCESS;
}

static CUresult k3_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v, size_t n)
{
	void *d = k3_range(ctx, dst, n);
	if (!d)
		return KUDA_ERROR_INVALID_VALUE;
	k3_kv16_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n, 0);
	k3_invalidate_a_cache((struct k3_ctx *)ctx->be_priv);
	memset(d, v, n);
	return KUDA_SUCCESS;
}

static CUresult k3_memset_d32(CUcontext ctx, CUdeviceptr dst, unsigned int v, size_t n)
{
	if (n > SIZE_MAX / 4 || (dst & 3))
		return KUDA_ERROR_INVALID_VALUE;
	uint32_t *p = (uint32_t *)k3_range(ctx, dst, n * 4);
	if (!p)
		return KUDA_ERROR_INVALID_VALUE;
	k3_kv16_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)p, n * 4, 0);
	k3_invalidate_a_cache((struct k3_ctx *)ctx->be_priv);
	for (size_t i = 0; i < n; i++)
		p[i] = v;
	return KUDA_SUCCESS;
}

static CUresult k3_launch(CUcontext ctx, CUfunction f, const struct kuda_launch_cfg *cfg)
{
	struct k3_ctx *kc = (struct k3_ctx *)ctx->be_priv;
	const uint8_t *b = (const uint8_t *)cfg->params;

	if (f->be_id < 0)
		f->be_id = k3_resolve_op(f->kernel->name);

	/* Invalidate cached quantized/packed A on any non-quant-GEMM/GEMV op */
	switch (f->be_id) {
	case K3_OP_Q4K_GEMV:
	case K3_OP_Q6K_GEMV:
	case K3_OP_Q5K_GEMV:
	case K3_OP_Q8_0_GEMV:
	case K3_OP_Q4K_GEMM:
	case K3_OP_Q5K_GEMM:
	case K3_OP_Q6K_GEMM:
	case K3_OP_Q8_0_GEMM:
	case K3_OP_Q4_0_GEMM:
	case K3_OP_Q4_1_GEMM:
	case K3_OP_Q4_0_GEMV:
	case K3_OP_Q4_1_GEMV:
	case K3_OP_Q4K_GEMV3:
	case K3_OP_Q4K_GEMV3X2:
	case K3_OP_Q6K_GEMV3:
	case K3_OP_Q4_0_GEMV3:
	case K3_OP_Q4_0_GEMV3X2:
		break;
	default:
		k3_invalidate_a_cache(kc);
		break;
	}

	switch (f->be_id) {
	case K3_OP_VEC_ADD:
		k3ai_vec_add_f32(K3_PTR(b, 0, const float *),
				 K3_PTR(b, 8, const float *),
				 K3_PTR(b, 16, float *), K3_INT(b, 24));
		return KUDA_SUCCESS;

	case K3_OP_VEC_MUL:
		k3ai_vec_mul_f32(K3_PTR(b, 0, const float *),
				 K3_PTR(b, 8, const float *),
				 K3_PTR(b, 16, float *), K3_INT(b, 24));
		return KUDA_SUCCESS;

	case K3_OP_SCALE_F32: {
		float *x = K3_PTR(b, 0, float *);
		const float *sc = K3_PTR(b, 8, const float *);
		k3ai_scale_f32(x, sc[0], x, K3_INT(b, 16));
		return KUDA_SUCCESS;
	}

	case K3_OP_SILU: {
		float *x = K3_PTR(b, 0, float *);
		k3ai_silu_f32(x, x, K3_INT(b, 8));
		return KUDA_SUCCESS;
	}

	case K3_OP_SILU_MUL:
		k3ai_silu_mul_f32(K3_PTR(b, 0, const float *),
				  K3_PTR(b, 8, const float *),
				  K3_PTR(b, 16, float *), K3_INT(b, 24));
		return KUDA_SUCCESS;

	case K3_OP_GELU: {
		float *x = K3_PTR(b, 0, float *);
		k3ai_gelu_f32(x, x, K3_INT(b, 8));
		return KUDA_SUCCESS;
	}

	case K3_OP_GELU_MUL:
		k3ai_gelu_mul_f32(K3_PTR(b, 0, const float *),
				  K3_PTR(b, 8, const float *),
				  K3_PTR(b, 16, float *), K3_INT(b, 24));
		return KUDA_SUCCESS;

	case K3_OP_GELU_MUL_ROWS: {
		const float *a = K3_PTR(b, 0, const float *);
		const float *bv = K3_PTR(b, 8, const float *);
		float *y = K3_PTR(b, 16, float *);
		int rows = K3_INT(b, 24), cols = K3_INT(b, 28), bstride = K3_INT(b, 32);
		if (bstride == cols) {
			k3ai_gelu_mul_f32(a, bv, y, rows * cols);
		} else {
			for (int t = 0; t < rows; t++)
				k3ai_gelu_mul_f32(a + (size_t)t * cols,
						  bv + (size_t)t * bstride,
						  y + (size_t)t * cols, cols);
		}
		return KUDA_SUCCESS;
	}

	case K3_OP_SOFTMAX:
		k3ai_softmax_f32(K3_PTR(b, 0, const float *),
				 K3_PTR(b, 8, float *),
				 K3_INT(b, 16), K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_RMSNORM:
		k3ai_rmsnorm_f32(K3_PTR(b, 0, const float *),
				 K3_PTR(b, 8, const float *),
				 K3_PTR(b, 16, float *),
				 K3_INT(b, 24), K3_INT(b, 28), rdflt(b + 32));
		return KUDA_SUCCESS;

	case K3_OP_ADD_RMSNORM:
		k3ai_add_rmsnorm_f32(K3_PTR(b, 0, const float *),
				     K3_PTR(b, 8, const float *),
				     K3_PTR(b, 16, float *),
				     K3_PTR(b, 24, const float *),
				     K3_PTR(b, 32, float *),
				     K3_INT(b, 40), rdflt(b + 44));
		return KUDA_SUCCESS;

	case K3_OP_ADD_RMSNORM_ROWS:
		k3ai_add_rmsnorm_rows_f32(K3_PTR(b, 0, const float *),
					  K3_PTR(b, 8, const float *),
					  K3_PTR(b, 16, float *),
					  K3_PTR(b, 24, const float *),
					  K3_PTR(b, 32, float *),
					  (int)cfg->grid[0], K3_INT(b, 40),
					  rdflt(b + 44));
		return KUDA_SUCCESS;

	case K3_OP_LAYERNORM:
		k3ai_layernorm_f32(K3_PTR(b, 0, const float *),
				   K3_PTR(b, 8, const float *),
				   K3_PTR(b, 16, const float *),
				   K3_PTR(b, 24, float *),
				   K3_INT(b, 32), K3_INT(b, 36), rdflt(b + 40));
		return KUDA_SUCCESS;

	case K3_OP_RMS_ADD:
		k3ai_rms_add_f32(K3_PTR(b, 0, const float *),
				 K3_PTR(b, 8, const float *),
				 K3_PTR(b, 16, const float *),
				 K3_PTR(b, 24, float *),
				 K3_INT(b, 32), K3_INT(b, 36), rdflt(b + 40));
		return KUDA_SUCCESS;

	case K3_OP_RMS_ADD_SCALE: {
		const float *sc = K3_PTR(b, 24, const float *);
		k3ai_rms_add_scale_f32(K3_PTR(b, 0, const float *),
				       K3_PTR(b, 8, const float *),
				       K3_PTR(b, 16, const float *),
				       sc[0],
				       K3_PTR(b, 32, float *),
				       K3_INT(b, 40), K3_INT(b, 44), rdflt(b + 48));
		return KUDA_SUCCESS;
	}

	case K3_OP_SIGMOID_MUL:
		k3ai_sigmoid_mul_f32(K3_PTR(b, 0, const float *),
				     K3_PTR(b, 8, const float *),
				     K3_PTR(b, 16, float *), K3_INT(b, 24));
		return KUDA_SUCCESS;

	case K3_OP_SSM_CONV_SILU:
		k3ai_ssm_conv_silu_f32(K3_PTR(b, 0, const float *),
				       K3_PTR(b, 8, float *),
				       K3_PTR(b, 16, const float *),
				       K3_PTR(b, 24, float *),
				       K3_PTR(b, 32, float *),
				       K3_INT(b, 40), K3_INT(b, 44), K3_INT(b, 48));
		return KUDA_SUCCESS;

	case K3_OP_GDN_STEP:
		k3ai_gdn_step_f32(K3_PTR(b, 0, const float *),
				  K3_PTR(b, 8, const float *),
				  K3_PTR(b, 16, const float *),
				  K3_PTR(b, 24, const float *),
				  K3_PTR(b, 32, const float *),
				  K3_PTR(b, 40, float *),
				  K3_PTR(b, 48, float *),
				  K3_PTR(b, 56, float *),
				  K3_INT(b, 64), K3_INT(b, 68),
				  K3_INT(b, 72), K3_INT(b, 76), rdflt(b + 80));
		return KUDA_SUCCESS;

	case K3_OP_ROPE_NEOX_PART:
		k3ai_rope_neox_part_f32(K3_PTR(b, 0, float *),
					K3_INT(b, 8), K3_INT(b, 12), K3_INT(b, 16),
					K3_INT(b, 20), rdflt(b + 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_RMS_ADD_SCALE_NORM: {
		const float *sc = K3_PTR(b, 24, const float *);
		k3ai_rms_add_scale_norm_f32(K3_PTR(b, 0, const float *),
					    K3_PTR(b, 8, const float *),
					    K3_PTR(b, 16, const float *),
					    sc[0],
					    K3_PTR(b, 32, float *),
					    K3_PTR(b, 40, const float *),
					    K3_PTR(b, 48, float *),
					    K3_INT(b, 56), K3_INT(b, 60),
					    rdflt(b + 64));
		return KUDA_SUCCESS;
	}

	case K3_OP_ARGMAX_F32: {
		int *out = K3_PTR(b, 16, int *);
		*out = k3ai_argmax_f32(K3_PTR(b, 0, const float *), K3_INT(b, 8));
		return KUDA_SUCCESS;
	}

	case K3_OP_GEMV:
		k3ai_gemv_f32_bias(K3_PTR(b, 0, const float *),
				   K3_PTR(b, 8, const float *),
				   K3_PTR(b, 16, const float *),
				   K3_PTR(b, 24, float *),
				   K3_INT(b, 32), K3_INT(b, 36));
		return KUDA_SUCCESS;

	case K3_OP_GEMM: {
		const float *A = K3_PTR(b, 0, const float *);
		const float *B = K3_PTR(b, 8, const float *);
		const float *bias = K3_PTR(b, 16, const float *);
		float *C = K3_PTR(b, 24, float *);
		int M = K3_INT(b, 32), N = K3_INT(b, 36), K = K3_INT(b, 40);
		k3ai_gemm_f32(A, B, C, M, N, K, 0);
		if (bias)
			k3ai_add_bias_f32(C, bias, M, N);
		return KUDA_SUCCESS;
	}

	case K3_OP_Q4K_GEMV:
		k3_run_q4k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      1, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q4K_GEMV2:
		k3_run_q4k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      2, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q4K_GEMVC3:
		k3_run_q4k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      3, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q6K_GEMV:
		k3_run_q6k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      1, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q6K_GEMV2:
		k3_run_q6k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      2, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q6K_GEMVC3:
		k3_run_q6k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      3, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q4K_GEMV3:
	case K3_OP_Q4K_GEMV3X2: {
		const void *W0 = K3_PTR(b, 0, const void *);
		float *y0 = K3_PTR(b, 8, float *);
		int N0 = K3_INT(b, 16);
		const void *W1 = K3_PTR(b, 24, const void *);
		float *y1 = K3_PTR(b, 32, float *);
		int N1 = K3_INT(b, 40);
		const void *W2 = K3_PTR(b, 48, const void *);
		float *y2 = K3_PTR(b, 56, float *);
		int N2 = K3_INT(b, 64);
		const float *x = K3_PTR(b, 72, const float *);
		int K = K3_INT(b, 80);
		int T = (f->be_id == K3_OP_Q4K_GEMV3X2) ? 2 : 1;
		int max_n = N0;
		if (N1 > max_n) max_n = N1;
		if (N2 > max_n) max_n = N2;
		if (k3_should_use_q8k(kc, max_n, K)) {
			k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, T, K);
			if (q8) {
				const void *R0 = W0 && N0 > 0 ? k3_get_q4k_repacked(kc, W0, N0, K) : NULL;
				const void *R1 = W1 && N1 > 0 ? k3_get_q4k_repacked(kc, W1, N1, K) : NULL;
				const void *R2 = W2 && N2 > 0 ? k3_get_q4k_repacked(kc, W2, N2, K) : NULL;
				if (R0 || R1 || R2) {
					if (T == 1 && (!W0 || N0 <= 0 || R0) && (!W1 || N1 <= 0 || R1) && (!W2 || N2 <= 0 || R2)) {
						k3ai_q4k_gemv3_repacked_ime2(R0, N0, y0, R1, N1, y1, R2, N2, y2, q8, K);
						return KUDA_SUCCESS;
					}
					if (W0 && N0 > 0) {
						if (R0) { if (T == 1) k3ai_q4k_gemv_repacked_ime2(R0, q8, y0, N0, K); else k3ai_q4k_gemm_repacked_ime2(R0, q8, y0, T, N0, K); }
						else    { if (T == 1) k3ai_q4k_gemv_q8k(W0, q8, y0, N0, K); else k3ai_q4k_gemm_q8k(W0, q8, y0, T, N0, K); }
					}
					if (W1 && N1 > 0) {
						if (R1) { if (T == 1) k3ai_q4k_gemv_repacked_ime2(R1, q8, y1, N1, K); else k3ai_q4k_gemm_repacked_ime2(R1, q8, y1, T, N1, K); }
						else    { if (T == 1) k3ai_q4k_gemv_q8k(W1, q8, y1, N1, K); else k3ai_q4k_gemm_q8k(W1, q8, y1, T, N1, K); }
					}
					if (W2 && N2 > 0) {
						if (R2) { if (T == 1) k3ai_q4k_gemv_repacked_ime2(R2, q8, y2, N2, K); else k3ai_q4k_gemm_repacked_ime2(R2, q8, y2, T, N2, K); }
						else    { if (T == 1) k3ai_q4k_gemv_q8k(W2, q8, y2, N2, K); else k3ai_q4k_gemm_q8k(W2, q8, y2, T, N2, K); }
					}
					return KUDA_SUCCESS;
				}
				if (T == 1) {
					k3ai_q4k_gemv3_q8k(W0, N0, y0, W1, N1, y1, W2, N2, y2, q8, K);
					return KUDA_SUCCESS;
				}
				if (W0 && N0 > 0) k3ai_q4k_gemm_q8k(W0, q8, y0, T, N0, K);
				if (W1 && N1 > 0) k3ai_q4k_gemm_q8k(W1, q8, y1, T, N1, K);
				if (W2 && N2 > 0) k3ai_q4k_gemm_q8k(W2, q8, y2, T, N2, K);
				return KUDA_SUCCESS;
			}
		}
		for (int t = 0; t < T; t++) {
			if (W0 && N0 > 0) k3ai_q4k_gemv_f32(W0, x + (size_t)t * K, y0 + (size_t)t * N0, N0, K);
			if (W1 && N1 > 0) k3ai_q4k_gemv_f32(W1, x + (size_t)t * K, y1 + (size_t)t * N1, N1, K);
			if (W2 && N2 > 0) k3ai_q4k_gemv_f32(W2, x + (size_t)t * K, y2 + (size_t)t * N2, N2, K);
		}
		return KUDA_SUCCESS;
	}

	case K3_OP_Q6K_GEMV3: {
		const void *W0 = K3_PTR(b, 0, const void *);
		float *y0 = K3_PTR(b, 8, float *);
		int N0 = K3_INT(b, 16);
		const void *W1 = K3_PTR(b, 24, const void *);
		float *y1 = K3_PTR(b, 32, float *);
		int N1 = K3_INT(b, 40);
		const void *W2 = K3_PTR(b, 48, const void *);
		float *y2 = K3_PTR(b, 56, float *);
		int N2 = K3_INT(b, 64);
		const float *x = K3_PTR(b, 72, const float *);
		int K = K3_INT(b, 80);
		int max_n = N0;
		if (N1 > max_n) max_n = N1;
		if (N2 > max_n) max_n = N2;
		if (k3_should_use_q8k(kc, max_n, K)) {
			k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, 1, K);
			if (q8) {
				const void *R0 = W0 && N0 > 0 ? k3_get_repacked(kc, W0, N0, K, K3_WTYPE_Q6_K) : NULL;
				const void *R1 = W1 && N1 > 0 ? k3_get_repacked(kc, W1, N1, K, K3_WTYPE_Q6_K) : NULL;
				const void *R2 = W2 && N2 > 0 ? k3_get_repacked(kc, W2, N2, K, K3_WTYPE_Q6_K) : NULL;
				if (R0 || R1 || R2) {
					if (W0 && N0 > 0) {
						if (R0) k3ai_q6k_gemv_compact_ime2(R0, q8, y0, N0, K);
						else    k3ai_q6k_gemv_q8k(W0, q8, y0, N0, K);
					}
					if (W1 && N1 > 0) {
						if (R1) k3ai_q6k_gemv_compact_ime2(R1, q8, y1, N1, K);
						else    k3ai_q6k_gemv_q8k(W1, q8, y1, N1, K);
					}
					if (W2 && N2 > 0) {
						if (R2) k3ai_q6k_gemv_compact_ime2(R2, q8, y2, N2, K);
						else    k3ai_q6k_gemv_q8k(W2, q8, y2, N2, K);
					}
					return KUDA_SUCCESS;
				}
				k3ai_q6k_gemv3_q8k(W0, N0, y0, W1, N1, y1, W2, N2, y2, q8, K);
				return KUDA_SUCCESS;
			}
		}
		if (W0 && N0 > 0) k3ai_q6k_gemv_f32(W0, x, y0, N0, K);
		if (W1 && N1 > 0) k3ai_q6k_gemv_f32(W1, x, y1, N1, K);
		if (W2 && N2 > 0) k3ai_q6k_gemv_f32(W2, x, y2, N2, K);
		return KUDA_SUCCESS;
	}

	case K3_OP_Q4K_ROW:
		k3ai_q4k_dequant_row(K3_PTR(b, 0, const void *),
				     K3_INT(b, 16), K3_PTR(b, 8, float *),
				     K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_Q5K_ROW:
		k3ai_q5k_dequant_row(K3_PTR(b, 0, const void *),
				     K3_INT(b, 16), K3_PTR(b, 8, float *),
				     K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_Q6K_ROW:
		k3ai_q6k_dequant_row(K3_PTR(b, 0, const void *),
				     K3_INT(b, 16), K3_PTR(b, 8, float *),
				     K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_Q8_0_ROW:
		k3ai_q8_0_dequant_row(K3_PTR(b, 0, const void *),
				      K3_INT(b, 16), K3_PTR(b, 8, float *),
				      K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_ROW:
		k3ai_q4_0_dequant_row(K3_PTR(b, 0, const void *),
				      K3_INT(b, 16), K3_PTR(b, 8, float *),
				      K3_INT(b, 20));
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_GEMV:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					1, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_0);
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_GEMV2:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					2, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_0);
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_GEMVC3:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					3, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_0);
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_GEMV3:
	case K3_OP_Q4_0_GEMV3X2: {
		const void *W0 = K3_PTR(b, 0, const void *);
		float *y0 = K3_PTR(b, 8, float *);
		int N0 = K3_INT(b, 16);
		const void *W1 = K3_PTR(b, 24, const void *);
		float *y1 = K3_PTR(b, 32, float *);
		int N1 = K3_INT(b, 40);
		const void *W2 = K3_PTR(b, 48, const void *);
		float *y2 = K3_PTR(b, 56, float *);
		int N2 = K3_INT(b, 64);
		const float *x = K3_PTR(b, 72, const float *);
		int K = K3_INT(b, 80);
		int T = (f->be_id == K3_OP_Q4_0_GEMV3X2) ? 2 : 1;
		if ((K % K3AI_QK_K) == 0 && k3ai_get_ime2() && k3_should_use_q8k(kc, N0, K)) {
			k3ai_block_q8_k_t *q8 = k3_quantize_q8k_cached(kc, x, T, K);
			if (q8) {
				const void *R0 = W0 && N0 > 0 ? k3_get_repacked(kc, W0, N0, K, K3_WTYPE_Q4_0) : NULL;
				const void *R1 = W1 && N1 > 0 ? k3_get_repacked(kc, W1, N1, K, K3_WTYPE_Q4_0) : NULL;
				const void *R2 = W2 && N2 > 0 ? k3_get_repacked(kc, W2, N2, K, K3_WTYPE_Q4_0) : NULL;
				if (R0 || R1 || R2) {
					if (T == 1 && (!W0 || N0 <= 0 || R0) && (!W1 || N1 <= 0 || R1) && (!W2 || N2 <= 0 || R2)) {
						k3ai_q4_0_gemv3_repacked_ime2(R0, N0, y0, R1, N1, y1, R2, N2, y2, q8, K);
						return KUDA_SUCCESS;
					}
					if (W0 && N0 > 0) {
						if (R0) { if (T == 1) k3ai_q4_0_gemv_repacked_ime2(R0, q8, y0, N0, K); else k3ai_q4_0_gemm_repacked_ime2(R0, q8, y0, T, N0, K); }
						else    k3_run_q4_01_gemv_batch(kc, W0, x, y0, T, N0, K, K3_WTYPE_Q4_0);
					}
					if (W1 && N1 > 0) {
						if (R1) { if (T == 1) k3ai_q4_0_gemv_repacked_ime2(R1, q8, y1, N1, K); else k3ai_q4_0_gemm_repacked_ime2(R1, q8, y1, T, N1, K); }
						else    k3_run_q4_01_gemv_batch(kc, W1, x, y1, T, N1, K, K3_WTYPE_Q4_0);
					}
					if (W2 && N2 > 0) {
						if (R2) { if (T == 1) k3ai_q4_0_gemv_repacked_ime2(R2, q8, y2, N2, K); else k3ai_q4_0_gemm_repacked_ime2(R2, q8, y2, T, N2, K); }
						else    k3_run_q4_01_gemv_batch(kc, W2, x, y2, T, N2, K, K3_WTYPE_Q4_0);
					}
					return KUDA_SUCCESS;
				}
			}
		}
		if (W0 && N0 > 0) k3_run_q4_01_gemv_batch(kc, W0, x, y0, T, N0, K, K3_WTYPE_Q4_0);
		if (W1 && N1 > 0) k3_run_q4_01_gemv_batch(kc, W1, x, y1, T, N1, K, K3_WTYPE_Q4_0);
		if (W2 && N2 > 0) k3_run_q4_01_gemv_batch(kc, W2, x, y2, T, N2, K, K3_WTYPE_Q4_0);
		return KUDA_SUCCESS;
	}

	case K3_OP_Q4_1_GEMV:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					1, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_1);
		return KUDA_SUCCESS;

	case K3_OP_Q4_1_GEMV2:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					2, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_1);
		return KUDA_SUCCESS;

	case K3_OP_Q4_1_GEMVC3:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					3, K3_INT(b, 24), K3_INT(b, 28), K3_WTYPE_Q4_1);
		return KUDA_SUCCESS;

	case K3_OP_Q5K_GEMV:
		k3_run_q5k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      1, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q8_0_GEMV:
		k3_run_q8_0_gemv_batch(kc, K3_PTR(b, 0, const void *),
				       K3_PTR(b, 8, const float *),
				       K3_PTR(b, 16, float *),
				       1, K3_INT(b, 24), K3_INT(b, 28));
		return KUDA_SUCCESS;

	case K3_OP_Q4_0_GEMM:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32), K3_WTYPE_Q4_0);
		return KUDA_SUCCESS;

	case K3_OP_Q4_1_GEMM:
		k3_run_q4_01_gemv_batch(kc, K3_PTR(b, 0, const void *),
					K3_PTR(b, 8, const float *),
					K3_PTR(b, 16, float *),
					K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32), K3_WTYPE_Q4_1);
		return KUDA_SUCCESS;

	case K3_OP_Q4K_GEMM:
		k3_run_q4k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32));
		return KUDA_SUCCESS;

	case K3_OP_Q5K_GEMM:
		k3_run_q5k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32));
		return KUDA_SUCCESS;

	case K3_OP_Q6K_GEMM:
		k3_run_q6k_gemv_batch(kc, K3_PTR(b, 0, const void *),
				      K3_PTR(b, 8, const float *),
				      K3_PTR(b, 16, float *),
				      K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32));
		return KUDA_SUCCESS;

	case K3_OP_Q8_0_GEMM:
		k3_run_q8_0_gemv_batch(kc, K3_PTR(b, 0, const void *),
				       K3_PTR(b, 8, const float *),
				       K3_PTR(b, 16, float *),
				       K3_INT(b, 24), K3_INT(b, 28), K3_INT(b, 32));
		return KUDA_SUCCESS;

	case K3_OP_ATTN_DECODE: {
		int heads = K3_INT(b, 32), hd = K3_INT(b, 36), plen = K3_INT(b, 40);
		if (plen > 0) {
			const float *qp = K3_PTR(b, 0, const float *);
			const float *kp = K3_PTR(b, 8, const float *);
			const float *vp = K3_PTR(b, 16, const float *);
			float *op = K3_PTR(b, 24, float *);
			float sc = rdflt(b + 48);
			if (!k3_kv16_run_attn(kc, qp, kp, vp, op, 1, heads, heads, hd, plen - 1, sc, 0.0f, 0))
				k3ai_attention_gqa_rows_f32(qp, kp, vp, op, 1, heads, heads, hd, plen - 1, sc, 0.0f, 0);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_ATTN_GQA: {
		int heads = K3_INT(b, 32), kv = K3_INT(b, 36);
		int hd = K3_INT(b, 40), plen = K3_INT(b, 44);
		if (plen > 0) {
			const float *qp = K3_PTR(b, 0, const float *);
			const float *kp = K3_PTR(b, 8, const float *);
			const float *vp = K3_PTR(b, 16, const float *);
			float *op = K3_PTR(b, 24, float *);
			float sc = rdflt(b + 52);
			if (!k3_kv16_run_attn(kc, qp, kp, vp, op, 1, heads, kv, hd, plen - 1, sc, 0.0f, 0))
				k3ai_attention_gqa_rows_f32(qp, kp, vp, op, 1, heads, kv, hd, plen - 1, sc, 0.0f, 0);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_ATTN_GQA_SC: {
		int heads = K3_INT(b, 32), kv = K3_INT(b, 36);
		int hd = K3_INT(b, 40), plen = K3_INT(b, 44);
		if (plen > 0) {
			const float *qp = K3_PTR(b, 0, const float *);
			const float *kp = K3_PTR(b, 8, const float *);
			const float *vp = K3_PTR(b, 16, const float *);
			float *op = K3_PTR(b, 24, float *);
			float sc = rdflt(b + 52), cap = rdflt(b + 56);
			if (!k3_kv16_run_attn(kc, qp, kp, vp, op, 1, heads, kv, hd, plen - 1, sc, cap, 0))
				k3ai_attention_gqa_rows_f32(qp, kp, vp, op, 1, heads, kv, hd, plen - 1, sc, cap, 0);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_ATTN_GQA_ROWS: {
		int heads = K3_INT(b, 32), kv = K3_INT(b, 36);
		int hd = K3_INT(b, 40), plen = K3_INT(b, 44);
		int rows = (heads > 0) ? (int)(cfg->grid[0] / (unsigned)heads) : 0;
		if (rows < 1)
			rows = 1;
		if (plen > 0) {
			const float *qp = K3_PTR(b, 0, const float *);
			const float *kp = K3_PTR(b, 8, const float *);
			const float *vp = K3_PTR(b, 16, const float *);
			float *op = K3_PTR(b, 24, float *);
			float sc = rdflt(b + 52);
			if (!k3_kv16_run_attn(kc, qp, kp, vp, op, rows, heads, kv, hd, plen - 1, sc, 0.0f, 0))
				k3ai_attention_gqa_rows_f32(qp, kp, vp, op, rows, heads, kv, hd, plen - 1, sc, 0.0f, 0);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_ROPE:
	case K3_OP_ROPE_NEOX:
	case K3_OP_ROPE_SCALED:
	case K3_OP_ROPE_NEOX_SCALED: {
		float *x = K3_PTR(b, 0, float *);
		int rows = K3_INT(b, 8), cols = K3_INT(b, 12), heads = K3_INT(b, 16);
		int pos0 = K3_INT(b, 20);
		float base = rdflt(b + 24);
		const float *ff = (f->be_id == K3_OP_ROPE_SCALED ||
				   f->be_id == K3_OP_ROPE_NEOX_SCALED)
				  ? K3_PTR(b, 32, const float *) : NULL;
		int neox = (f->be_id == K3_OP_ROPE_NEOX ||
			    f->be_id == K3_OP_ROPE_NEOX_SCALED) ? 1 : 0;
		if (heads > 0 && (rows % heads) == 0 && cols <= 512) {
			k3ai_rope_qk_rows_f32(x, heads, NULL, 0, cols,
					      rows / heads, pos0, base, ff, neox);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_ROPE_QK: {
		float *xq = K3_PTR(b, 0, float *);
		int rows_q = K3_INT(b, 8), heads_q = K3_INT(b, 12);
		float *xk = K3_PTR(b, 16, float *);
		int rows_k = K3_INT(b, 24), heads_k = K3_INT(b, 28);
		int cols = K3_INT(b, 32), pos0 = K3_INT(b, 36);
		float base = rdflt(b + 40);
		const float *ff = K3_PTR(b, 48, const float *);
		int neox = K3_INT(b, 56);
		if (heads_q > 0 && heads_k > 0 &&
		    (rows_q % heads_q) == 0 && (rows_k % heads_k) == 0 &&
		    (rows_q / heads_q) == (rows_k / heads_k) && cols <= 512) {
			k3ai_rope_qk_rows_f32(xq, heads_q, xk, heads_k, cols,
					      rows_q / heads_q, pos0, base, ff, neox);
			return KUDA_SUCCESS;
		}
		break;
	}

	case K3_OP_PREPACK: {
		const void *W = K3_PTR(b, 0, const void *);
		int N = K3_INT(b, 8), K = K3_INT(b, 12), ggml_t = K3_INT(b, 16);
		int wtype = -1;
		if (ggml_t == 2)       wtype = K3_WTYPE_Q4_0;
		else if (ggml_t == 3)  wtype = K3_WTYPE_Q4_1;
		else if (ggml_t == 8)  wtype = K3_WTYPE_Q8_0;
		else if (ggml_t == 12) wtype = K3_WTYPE_Q4_K;
		else if (ggml_t == 13) wtype = K3_WTYPE_Q5_K;
		else if (ggml_t == 14) wtype = K3_WTYPE_Q6_K;
		if (wtype >= 0 && W && N > 0 && K > 0 && (K % K3AI_QK_K) == 0 &&
		    k3_should_use_q8k(kc, N, K)) {
			(void)k3_get_repacked(kc, W, N, K, wtype);
		}
		return KUDA_SUCCESS;
	}

	default:
		break;
	}

	return k3_launch_sim_twin(f, cfg);
}

static CUresult k3_stream_create(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult k3_stream_destroy(CUstream s) { (void)s; return KUDA_SUCCESS; }
static CUresult k3_stream_sync(CUcontext c, CUstream s) { (void)c; (void)s; return KUDA_SUCCESS; }
static CUresult k3_stream_query(CUcontext c, CUstream s) { (void)c; (void)s; return KUDA_SUCCESS; }
static CUresult k3_stream_wait_event(CUcontext c, CUstream s, CUevent ev, unsigned fl)
{
	(void)c; (void)s; (void)ev; (void)fl;
	return KUDA_SUCCESS;
}

static CUresult k3_event_create(CUevent ev)
{
	ev->be_priv = NULL;
	return KUDA_SUCCESS;
}

static CUresult k3_event_destroy(CUevent ev)
{
	free(ev->be_priv);
	ev->be_priv = NULL;
	return KUDA_SUCCESS;
}

static CUresult k3_event_record(CUevent ev, CUstream s)
{
	(void)s;
	uint64_t *ts = (uint64_t *)ev->be_priv;
	if (!ts) {
		ts = (uint64_t *)malloc(sizeof(*ts));
		if (!ts)
			return KUDA_ERROR_OUT_OF_MEMORY;
		ev->be_priv = ts;
	}
	uint64_t ns = 0;
	if (kernel_tic_nsec(&ns) != 0) {
		uint32_t sec = 0;
		uint64_t usec = 0;
		kernel_tic(&sec, &usec);
		ns = usec * 1000ULL;
	}
	*ts = ns;
	return KUDA_SUCCESS;
}

static CUresult k3_event_sync(CUevent ev) { (void)ev; return KUDA_SUCCESS; }
static CUresult k3_event_query(CUevent ev) { (void)ev; return KUDA_SUCCESS; }

static CUresult k3_event_elapsed(CUevent start, CUevent end, float *ms)
{
	const uint64_t *t0 = (const uint64_t *)start->be_priv;
	const uint64_t *t1 = (const uint64_t *)end->be_priv;
	if (!t0 || !t1)
		return KUDA_ERROR_INVALID_HANDLE;
	*ms = (float)((double)((int64_t)(*t1 - *t0)) * 1e-6);
	return KUDA_SUCCESS;
}

/* Graph batch: the RVV launch path is synchronous, so there is nothing to
 * pre-build at instantiate; exec replays the topologically ordered launches
 * through the same k3_launch dispatch (RVV ops or sim twin, empty nodes
 * carry no func).  Same contract as the CPU simulator: one kuGraphLaunch
 * runs the whole batch in order and returns when it is complete. */
static CUresult k3_graph_instantiate(CUcontext ctx, struct CUgraphExec_st *exec,
				     const struct kuda_launch_cfg *launches, size_t n)
{
	(void)ctx; (void)exec; (void)launches; (void)n;
	return KUDA_SUCCESS;
}

static CUresult k3_graph_exec(CUcontext ctx, struct CUgraphExec_st *exec,
			      const struct kuda_launch_cfg *launches, size_t n)
{
	(void)exec;
	for (size_t i = 0; i < n; i++) {
		if (!launches[i].func)
			continue; /* empty join node */
		CUresult r = k3_launch(ctx, launches[i].func, &launches[i]);
		if (r)
			return r;
	}
	return KUDA_SUCCESS;
}

static void k3_graph_exec_destroy(CUcontext ctx, struct CUgraphExec_st *exec)
{
	(void)ctx; (void)exec;
}

static const struct kuda_backend k3_backend = {
	.name = "spacemit-k3-rvv",
	.image_arch = 87,
	.probe = k3_probe,
	.device_name = k3_device_name,
	.device_attr = k3_device_attr,
	.device_total_mem = k3_device_total_mem,
	.ctx_create = k3_ctx_create,
	.ctx_destroy = k3_ctx_destroy,
	.ctx_sync = k3_ctx_sync,
	.module_load_image = kuda_sim_module_load_image,
	.module_load = k3_module_load,
	.module_unload = k3_module_unload,
	.mem_alloc = k3_mem_alloc,
	.mem_free = k3_mem_free,
	.mem_info = k3_mem_info,
	.memcpy_h2d = k3_memcpy_h2d,
	.memcpy_d2h = k3_memcpy_d2h,
	.memcpy_d2d = k3_memcpy_d2d,
	.memset_d8 = k3_memset_d8,
	.memset_d32 = k3_memset_d32,
	.launch = k3_launch,
	.stream_create = k3_stream_create,
	.stream_destroy = k3_stream_destroy,
	.stream_sync = k3_stream_sync,
	.stream_query = k3_stream_query,
	.stream_wait_event = k3_stream_wait_event,
	.event_create = k3_event_create,
	.event_destroy = k3_event_destroy,
	.event_record = k3_event_record,
	.event_sync = k3_event_sync,
	.event_query = k3_event_query,
	.event_elapsed = k3_event_elapsed,
	.graph_instantiate = k3_graph_instantiate,
	.graph_exec = k3_graph_exec,
	.graph_exec_destroy = k3_graph_exec_destroy,
};

const struct kuda_backend *kuda_backend_bsp(void)
{
	return &k3_backend;
}
