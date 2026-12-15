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
 *   K3_AI_CORES=0|1          0 forces X100 cores; 1 (default) uses A100 AI cores when present
 *   K3_KUDA_THREADS=N        override worker thread count (default: AI core count or X100-1, 1..8)
 *   K3_KUDA_Q8K=1            use Q8_K integer-dot RVV asm for Q4_K/Q6_K GEMV (max speed;
 *                            default 0 uses exact RVV FP32 dequant to pass --selftest 1e-5)
 *   K3_KUDA_FORCE_COMPILED=0|1|2
 *                            0 (default): libk3ai for known LLM ops + compiled RVK for custom ops
 *                            1: pure compiled RVK for every kernel in loaded .rvk/.kfatbin
 *                            2: hybrid mode — compiled RVK for elementwise/norm/rope/attn/custom,
 *                               K3 IME2/int-dot libk3ai microkernels for heavy GEMM/quant-GEMV
 *   K3_HMP_ROUTE=0|1         1 enables operator-level A100/X100 heterogeneous routing for RVK
 *   K3_HMP_X100_THREADS=N    X100 pool thread count when K3_HMP_ROUTE=1 (default: n_x100 - 1)
 *   K3_RVK_TCM=0|1           0 forces DRAM __shared__/_soa; 1/auto maps per-core A100 TCM
 *   K3_TCM_PHYS=0x...        optional TCM physical base override (when FDT lacks TCM node)
 *   K3_TCM_SIZE=N            optional TCM total size override in bytes (default: 8 * 384 KiB)
 *   K3_TCM_BLK_BYTES=N       optional per-core TCM block size in bytes (default: 384 KiB)
 */

#include "internal.h"
#include "kfatbin.h"
#include "rvk_image.h"
#include <kuda_sim.h>
#include "kuda_sim_shim.h"
#include <k3ai.h>
#include <k3_platform.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <sys/mman.h>
#include <sysinfo.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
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

typedef void (*k3_tid_task_fn)(void *ctx, int s, int e, int tid);

typedef struct {
	volatile uint64_t go_gen;
	char              pad0[56];
	volatile uint64_t done_gen;
	char              pad1[56];
} __attribute__((aligned(64))) k3_worker_slot_t;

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
	k3_tid_task_fn  fn_tid;
	void           *ctx;
	int             total;
	int             grain;
	int             work_threads;
	uint64_t        dispatch_gen;
	volatile int32_t ready_count;
	volatile int32_t worker_vlenb;
	char            pad0[64];
	k3_worker_slot_t slots[K3_POOL_MAX_THREADS];
	volatile int32_t  shutdown_tid;
};

static int k3_read_vlenb(void)
{
#ifdef __riscv
	unsigned long v = 0;
	/* CSR 0xc22 = vlenb (works even when this TU is compiled without -march=...v) */
	__asm__ volatile("csrr %0, 0xc22" : "=r"(v));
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
	if (s < e) {
		if (p->fn_tid)
			p->fn_tid(p->ctx, s, e, tid);
		else
			p->fn(p->ctx, s, e);
	}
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

	k3_worker_slot_t *slot = &p->slots[tid];
	uint64_t my_gen = 0;
	for (;;) {
		uint64_t g;
		int spins = 0;
		for (;;) {
			g = __atomic_load_n(&slot->go_gen, __ATOMIC_ACQUIRE);
			if (g != my_gen)
				break;
			if (__atomic_load_n(&p->shutdown_tid, __ATOMIC_ACQUIRE) == tid)
				return NULL;
			int max_spins = p->offload_all ? 20000000 : 2000000;
			int max_yields = p->offload_all ? 64 : 32;
			if (++spins < max_spins) {
				__asm__ volatile("" ::: "memory");
			} else if (spins < max_spins + max_yields) {
				syscall0(SYS_YIELD);
			} else {
				usleep(1000);
			}
		}

		if (p->work_threads == 1) {
			if (p->fn_tid)
				p->fn_tid(p->ctx, 0, p->total, 0);
			else
				p->fn(p->ctx, 0, p->total);
		} else {
			k3_pool_run_chunk(p, tid);
		}

		my_gen = g;
		__atomic_store_n(&slot->done_gen, g, __ATOMIC_RELEASE);
	}
}

static int k3_collect_cores(int ai_out[K3_POOL_MAX_THREADS],
			    int x100_out[K3_POOL_MAX_THREADS],
			    int *total_x100_out)
{
	sys_info_t info;
	memset(&info, 0, sizeof(info));
	if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info) != 0 || info.cores == 0) {
		if (x100_out) {
			for (int i = 0; i < 4; i++)
				x100_out[i] = i;
		}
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
			if (ai_out && n_ai < K3_POOL_MAX_THREADS)
				ai_out[n_ai] = (int)i;
			n_ai++;
		} else {
			if (x100_out && n_reg < K3_POOL_MAX_THREADS)
				x100_out[n_reg] = (int)i;
			n_reg++;
		}
	}
	if (n_ai > K3_POOL_MAX_THREADS)
		n_ai = K3_POOL_MAX_THREADS;
	if (total_x100_out)
		*total_x100_out = (n_reg > 0) ? n_reg : 1;
	return n_ai;
}

static int k3_collect_ai_cores(int out_cores[K3_POOL_MAX_THREADS], int *total_x100_out)
{
	return k3_collect_cores(out_cores, NULL, total_x100_out);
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
		/* Cluster-contiguous selection across K3's two 4-core A100 clusters:
		 *   T=1: [8], T=2: [8,12], T=4: [8,9, 12,13], T=8: [8,9,10,11, 12,13,14,15].
		 * Gives T=2/T=4 both 2MB L2 caches (4MB) while keeping tid=0..k0-1 on Cluster 2
		 * ([0..N/2)) and tid=k0..nt-1 on Cluster 3 ([N/2..N)) with zero cross-cluster snoop! */
		int sel_cores[K3_POOL_MAX_THREADS];
		if (n_ai > 4 && nthreads > 1) {
			int half = n_ai / 2;
			int k0 = (nthreads + 1) / 2;
			if (k0 > half) k0 = half;
			int k1 = nthreads - k0;
			int idx = 0;
			for (int i = 0; i < k0; i++)
				sel_cores[idx++] = ai_cores[i];
			for (int i = 0; i < k1; i++)
				sel_cores[idx++] = ai_cores[half + i];
		} else {
			for (int i = 0; i < nthreads; i++)
				sel_cores[i] = ai_cores[i];
		}
		p->offload_all = 1;
		p->nthreads = nthreads;
		int spawned = 0;
		for (int i = 0; i < nthreads; i++) {
			p->target_cores[i] = sel_cores[i];
			k3_pool_arg_t *a = &p->worker_args[i];
			a->pool = p;
			a->tid = i;
			a->bind_core = sel_cores[i];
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
		a->bind_core = -1; /* let EwokOS core_fetch() spread across X100 without colliding with main */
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

static void k3_pool_dispatch(int total, int grain, k3ai_task_fn fn,
			     k3_tid_task_fn fn_tid, void *ctx, k3_pool_t *p)
{
	if (!p || p->nthreads <= 0) {
		if (fn_tid) fn_tid(ctx, 0, total, 0);
		else fn(ctx, 0, total);
		return;
	}
	if (!p->offload_all && (p->nthreads <= 1 || total <= grain)) {
		if (fn_tid) fn_tid(ctx, 0, total, 0);
		else fn(ctx, 0, total);
		return;
	}
	if (grain < 1)
		grain = 1;
	int chunks = (total + grain - 1) / grain;
	int wt = (chunks < p->nthreads) ? chunks : p->nthreads;
	if (wt < 1)
		wt = 1;
	p->fn = fn;
	p->fn_tid = fn_tid;
	p->ctx = ctx;
	p->total = total;
	p->grain = grain;
	p->work_threads = wt;
	uint64_t g = ++p->dispatch_gen;
	int start = p->offload_all ? 0 : 1;

	/* Wake ONLY the [start .. wt-1] workers needed for this launch;
	 * idle workers never touch shared job state or any cache line. */
	for (int i = start; i < wt; i++)
		__atomic_store_n(&p->slots[i].go_gen, g, __ATOMIC_RELEASE);

	if (!p->offload_all)
		k3_pool_run_chunk(p, 0);

	/* Poll each active worker's private cache-line done_gen (zero atomic RMW contention). */
	for (int i = start; i < wt; i++) {
		int spins = 0;
		while (__atomic_load_n(&p->slots[i].done_gen, __ATOMIC_ACQUIRE) != g) {
			if (++spins < 200000) {
				__asm__ volatile("" ::: "memory");
			} else {
				syscall0(SYS_YIELD);
			}
		}
	}
}

static void k3_pool_parallel_for(int total, int grain, k3ai_task_fn fn,
				 void *ctx, void *pool_ctx)
{
	k3_pool_dispatch(total, grain, fn, NULL, ctx, (k3_pool_t *)pool_ctx);
}

static void k3_pool_parallel_for_tid(int total, int grain, k3_tid_task_fn fn_tid,
				     void *ctx, k3_pool_t *p)
{
	k3_pool_dispatch(total, grain, NULL, fn_tid, ctx, p);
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

/* Unified format-agnostic 32-row tile cache (kuda_rv_rt_t::get_tile_fn):
 *   - Multi-pointer keys (1..KUDA_RV_MAX_TILE_KEYS) for split weight/scale buffers
 *   - Compiler-emitted extract_strip_fn callback (zero format knowledge in runtime)
 *   - Automatic write-invalidation coherence on writable kernel args + memcpy/memset/free
 *   - Race-free synchronous LRU eviction bounded by K3_RVK_TILE_MAX_MB */
struct k3_tile_entry {
	struct k3_tile_entry *next;
	const void           *keys[KUDA_RV_MAX_TILE_KEYS];
	size_t                key_spans[KUDA_RV_MAX_TILE_KEYS];
	uint32_t              nkeys;
	int32_t               n_rows;
	int32_t               n_tiles;
	uint32_t              tile_bytes;
	uint64_t              tag;
	int32_t               n_strips;
	size_t                alloc_bytes;
	volatile uint64_t     last_use;
	void                 *raw;
	uint8_t              *tiles;  /* 64B-aligned: n_strips * n_tiles * tile_bytes */
	uint8_t              *ready;  /* per-strip state: 0=empty, 1=packing, 2=ready */
};

#define K3_TILE_ALLOC_TRACK 32
struct k3_tile_alloc_span {
	uintptr_t base;
	uintptr_t end;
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
	int                     force_compiled; /* 0: libk3ai, 1: pure RVK, 2: hybrid RVK + IME2 */
	int                     rvk_fast_quant; /* 1: allow A100 IME2 quantized-act fast path (K3_RVK_FAST_QUANT) */
	kuda_rv_rt_t            rv_rt;
	uint8_t                *rv_smem_raw; /* DRAM per-worker _smem fallback pool (lazy) */
	uint8_t                *rv_smem_base;
	uint8_t                *rv_tcm_base;      /* user VA of mapped A100 TCM (NULL = DRAM) */
	uint64_t                rv_tcm_paddr;     /* physical base of K3 A100 TCM */
	uint32_t                rv_tcm_map_bytes; /* mapped TCM size in bytes */
	uint32_t                rv_tcm_blk_bytes; /* per-core TCM block size (384 KiB on K3) */
	uint32_t                rv_tcm_blk_num;   /* number of TCM blocks (8 on K3) */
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
	struct k3_tile_entry   *tile_ht[K3_REPACK_BUCKETS];
	volatile int32_t        tile_lock;
	int32_t                 tile_count;
	size_t                  tile_mem_bytes;
	size_t                  tile_mem_cap;
	uint64_t                tile_lru_clock;
	struct k3_tile_alloc_span *tile_allocs;
	int                     n_tile_allocs;
	int                     cap_tile_allocs;
	uintptr_t               tile_clean_wptr[32];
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
	/* Reserve 1 X100 core for EwokOS kernel/eth0/sshd when running on X100 to prevent
	 * OS preemption tail latency; dedicated A100 AI cores (8..15) can all be used. */
	int c = (n_ai > 0) ? n_ai : (n_x100 > 1 ? n_x100 - 1 : 1);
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

static void k3_tile_track_span(struct k3_ctx *kc, uintptr_t ab, uintptr_t ae)
{
	if (!kc || ab >= ae)
		return;
	/* Clear clean-wptr cache whenever tracked cached spans change */
	memset(kc->tile_clean_wptr, 0, sizeof(kc->tile_clean_wptr));
	/* Binary search insertion point in sorted, merged [base, end) array */
	int lo = 0, hi = kc->n_tile_allocs;
	while (lo < hi) {
		int mid = lo + ((hi - lo) >> 1);
		if (kc->tile_allocs[mid].base < ab)
			lo = mid + 1;
		else
			hi = mid;
	}
	/* Check if already covered by previous or current span */
	if (lo > 0 && kc->tile_allocs[lo - 1].end >= ab) {
		if (ae <= kc->tile_allocs[lo - 1].end)
			return;
		kc->tile_allocs[lo - 1].end = ae;
		lo--;
	} else {
		if (kc->n_tile_allocs == kc->cap_tile_allocs) {
			int ncap = (kc->cap_tile_allocs > 0) ? (kc->cap_tile_allocs * 2) : 64;
			struct k3_tile_alloc_span *na = (struct k3_tile_alloc_span *)realloc(
				kc->tile_allocs, (size_t)ncap * sizeof(*na));
			if (!na)
				return;
			kc->tile_allocs = na;
			kc->cap_tile_allocs = ncap;
		}
		if (lo < kc->n_tile_allocs)
			memmove(&kc->tile_allocs[lo + 1], &kc->tile_allocs[lo],
				(size_t)(kc->n_tile_allocs - lo) * sizeof(*kc->tile_allocs));
		kc->tile_allocs[lo].base = ab;
		kc->tile_allocs[lo].end  = ae;
		kc->n_tile_allocs++;
	}
	/* Merge any subsequent overlapping or adjacent spans */
	while (lo + 1 < kc->n_tile_allocs && kc->tile_allocs[lo].end >= kc->tile_allocs[lo + 1].base) {
		if (kc->tile_allocs[lo + 1].end > kc->tile_allocs[lo].end)
			kc->tile_allocs[lo].end = kc->tile_allocs[lo + 1].end;
		if (lo + 2 < kc->n_tile_allocs)
			memmove(&kc->tile_allocs[lo + 1], &kc->tile_allocs[lo + 2],
				(size_t)(kc->n_tile_allocs - lo - 2) * sizeof(*kc->tile_allocs));
		kc->n_tile_allocs--;
	}
}

static void k3_tile_rebuild_allocs(struct k3_ctx *kc)
{
	kc->n_tile_allocs = 0;
	memset(kc->tile_clean_wptr, 0, sizeof(kc->tile_clean_wptr));
	for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
		for (struct k3_tile_entry *e = kc->tile_ht[b]; e; e = e->next) {
			for (uint32_t k = 0; k < e->nkeys; k++) {
				uintptr_t kp = (uintptr_t)e->keys[k];
				uintptr_t ab = kp, ae = kp + e->key_spans[k];
				for (const struct k3_alloc *a = kc->allocs; a; a = a->next) {
					uintptr_t base = k3_alloc_base(a);
					if (kp >= base && kp - base < a->size) {
						ab = base;
						ae = base + a->size;
						break;
					}
				}
				k3_tile_track_span(kc, ab, ae);
			}
		}
	}
}

static void k3_tile_invalidate_range(struct k3_ctx *kc, uintptr_t start, size_t len)
{
	if (!kc || len == 0 || kc->tile_count == 0)
		return;
	uintptr_t end = start + len;
	int removed = 0;
	for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
		struct k3_tile_entry **pp = &kc->tile_ht[b];
		while (*pp) {
			struct k3_tile_entry *e = *pp;
			int hit = 0;
			for (uint32_t k = 0; k < e->nkeys; k++) {
				uintptr_t p = (uintptr_t)e->keys[k];
				uintptr_t pe = p + e->key_spans[k];
				if ((p >= start && p < end) || (e->key_spans[k] > 0 && start >= p && start < pe)) {
					hit = 1;
					break;
				}
			}
			if (hit) {
				*pp = e->next;
				kc->tile_count--;
				kc->tile_mem_bytes -= e->alloc_bytes;
				free(e->raw);
				free(e->ready);
				free(e);
				removed = 1;
			} else {
				pp = &e->next;
			}
		}
	}
	if (removed)
		k3_tile_rebuild_allocs(kc);
}

static void k3_tile_invalidate_ptr(struct k3_ctx *kc, uintptr_t ptr)
{
	if (!kc || ptr == 0 || kc->tile_count == 0)
		return;
	/* O(1) fast path: recently checked non-aliasing writable pointer */
	unsigned cslot = (unsigned)((ptr >> 6) & 31u);
	if (kc->tile_clean_wptr[cslot] == ptr)
		return;
	/* O(log N) binary search over sorted merged cached allocation spans */
	int lo = 0, hi = kc->n_tile_allocs;
	while (lo < hi) {
		int mid = lo + ((hi - lo) >> 1);
		if (kc->tile_allocs[mid].end <= ptr)
			lo = mid + 1;
		else
			hi = mid;
	}
	if (lo >= kc->n_tile_allocs || ptr < kc->tile_allocs[lo].base) {
		kc->tile_clean_wptr[cslot] = ptr;
		return;
	}
	/* Resolve full containing allocation extent from ptr to alloc_end */
	size_t span = 0;
	for (const struct k3_alloc *a = kc->allocs; a; a = a->next) {
		uintptr_t base = k3_alloc_base(a);
		if (ptr >= base && ptr - base < a->size) {
			span = a->size - (size_t)(ptr - base);
			break;
		}
	}
	if (span == 0)
		span = 1;
	k3_tile_invalidate_range(kc, ptr, span);
}

static void k3_tile_evict_lru_if_needed(struct k3_ctx *kc)
{
	if (!kc || kc->tile_mem_cap == 0 || kc->tile_mem_bytes <= kc->tile_mem_cap)
		return;
	size_t target = (kc->tile_mem_cap * 3u) / 4u;
	int removed = 0;
	while (kc->tile_mem_bytes > target && kc->tile_count > 0) {
		struct k3_tile_entry **victim_pp = NULL;
		uint64_t oldest = UINT64_MAX;
		for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
			for (struct k3_tile_entry **pp = &kc->tile_ht[b]; *pp; pp = &(*pp)->next) {
				uint64_t lu = __atomic_load_n(&(*pp)->last_use, __ATOMIC_RELAXED);
				if (lu < oldest) {
					oldest = lu;
					victim_pp = pp;
				}
			}
		}
		if (!victim_pp)
			break;
		struct k3_tile_entry *v = *victim_pp;
		*victim_pp = v->next;
		kc->tile_count--;
		kc->tile_mem_bytes -= v->alloc_bytes;
		free(v->raw);
		free(v->ready);
		free(v);
		removed = 1;
	}
	if (removed)
		k3_tile_rebuild_allocs(kc);
}

static void k3_tile_clear_all(struct k3_ctx *kc)
{
	if (!kc)
		return;
	for (unsigned b = 0; b < K3_REPACK_BUCKETS; b++) {
		struct k3_tile_entry *e = kc->tile_ht[b];
		kc->tile_ht[b] = NULL;
		while (e) {
			struct k3_tile_entry *nx = e->next;
			free(e->raw);
			free(e->ready);
			free(e);
			e = nx;
		}
	}
	kc->tile_count = 0;
	kc->tile_mem_bytes = 0;
	free(kc->tile_allocs);
	kc->tile_allocs = NULL;
	kc->n_tile_allocs = 0;
	kc->cap_tile_allocs = 0;
	memset(kc->tile_clean_wptr, 0, sizeof(kc->tile_clean_wptr));
}

static inline int k3_tile_entry_match(const struct k3_tile_entry *cur,
				      const void *const *keys, uint32_t nkeys,
				      int32_t n_rows, int32_t n_tiles,
				      uint32_t tile_bytes, uint64_t tag)
{
	if (cur->nkeys != nkeys || cur->n_rows != n_rows ||
	    cur->n_tiles != n_tiles || cur->tile_bytes != tile_bytes ||
	    cur->tag != tag)
		return 0;
	for (uint32_t k = 0; k < nkeys; k++) {
		if (cur->keys[k] != keys[k])
			return 0;
	}
	return 1;
}

static const void *k3_rv_get_tile(void *rt_ctx,
				  const void *const *keys, const size_t *key_spans,
				  uint32_t nkeys,
				  int32_t n_rows, int32_t n_tiles, uint32_t tile_bytes,
				  uint64_t tag,
				  void (*extract_strip_fn)(const void *params, int32_t row0,
							   uint8_t *strip_dst),
				  const void *params,
				  int32_t r0, int32_t r1)
{
	struct k3_ctx *kc = (struct k3_ctx *)rt_ctx;
	if (!kc || !kc->use_repack || !keys || nkeys == 0 || nkeys > KUDA_RV_MAX_TILE_KEYS ||
	    !keys[0] || !extract_strip_fn || n_rows < 32 || n_tiles <= 0 || tile_bytes == 0)
		return NULL;

	int32_t n_strips = n_rows / 32;
	int32_t s0 = (r0 > 0) ? (r0 / 32) : 0;
	int32_t s1 = (r1 / 32);
	if (s1 > n_strips)
		s1 = n_strips;
	if (s0 >= s1)
		return NULL;

	unsigned h = k3_repack_hash(keys[0]);
	struct k3_tile_entry *e = NULL;
	for (struct k3_tile_entry *cur = __atomic_load_n(&kc->tile_ht[h], __ATOMIC_ACQUIRE);
	     cur; cur = cur->next) {
		if (k3_tile_entry_match(cur, keys, nkeys, n_rows, n_tiles, tile_bytes, tag)) {
			e = cur;
			break;
		}
	}

	if (!e) {
		while (__atomic_exchange_n(&kc->tile_lock, 1, __ATOMIC_ACQUIRE) != 0)
			__asm__ volatile("" ::: "memory");
		for (struct k3_tile_entry *cur = kc->tile_ht[h]; cur; cur = cur->next) {
			if (k3_tile_entry_match(cur, keys, nkeys, n_rows, n_tiles, tile_bytes, tag)) {
				e = cur;
				break;
			}
		}
		if (!e) {
			size_t total_bytes = (size_t)n_strips * (size_t)n_tiles * (size_t)tile_bytes;
			if (kc->tile_mem_cap > 0 && total_bytes > kc->tile_mem_cap) {
				__atomic_store_n(&kc->tile_lock, 0, __ATOMIC_RELEASE);
				return NULL;
			}
			struct k3_tile_entry *ne = (struct k3_tile_entry *)calloc(1, sizeof(*ne));
			void *raw = ne ? malloc(total_bytes + 64u) : NULL;
			uint8_t *ready = raw ? (uint8_t *)calloc((size_t)n_strips, 1u) : NULL;
			if (ne && raw && ready) {
				ne->nkeys       = nkeys;
				ne->n_rows      = n_rows;
				ne->n_tiles     = n_tiles;
				ne->tile_bytes  = tile_bytes;
				ne->tag         = tag;
				ne->n_strips    = n_strips;
				ne->alloc_bytes = total_bytes;
				ne->last_use    = kc->tile_lru_clock;
				ne->raw         = raw;
				ne->tiles       = (uint8_t *)(((uintptr_t)raw + 63u) & ~(uintptr_t)63u);
				ne->ready       = ready;
				for (uint32_t k = 0; k < nkeys; k++) {
					uintptr_t kp = (uintptr_t)keys[k];
					size_t sp = (key_spans && key_spans[k] > 0) ? key_spans[k] : 0;
					uintptr_t ab = kp, ae = kp + sp;
					for (const struct k3_alloc *a = kc->allocs; a; a = a->next) {
						uintptr_t base = k3_alloc_base(a);
						if (kp >= base && kp - base < a->size) {
							ab = base;
							ae = base + a->size;
							if (sp == 0)
								sp = (size_t)(ae - kp);
							break;
						}
					}
					if (sp == 0)
						sp = 1;
					ne->keys[k] = keys[k];
					ne->key_spans[k] = sp;
					k3_tile_track_span(kc, ab, ae);
				}
				ne->next = kc->tile_ht[h];
				kc->tile_count++;
				kc->tile_mem_bytes += total_bytes;
				__atomic_store_n(&kc->tile_ht[h], ne, __ATOMIC_RELEASE);
				e = ne;
			} else {
				free(ready);
				free(raw);
				free(ne);
			}
		}
		__atomic_store_n(&kc->tile_lock, 0, __ATOMIC_RELEASE);
		if (!e)
			return NULL;
	} else {
		__atomic_store_n(&e->last_use, kc->tile_lru_clock, __ATOMIC_RELAXED);
	}

	size_t strip_bytes = (size_t)n_tiles * (size_t)tile_bytes;
	for (int32_t s = s0; s < s1; s++) {
		uint8_t st = __atomic_load_n(&e->ready[s], __ATOMIC_ACQUIRE);
		if (st == 2u)
			continue;
		uint8_t expected = 0u;
		if (__atomic_compare_exchange_n(&e->ready[s], &expected, 1u, 0,
						__ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			extract_strip_fn(params, s * 32, e->tiles + (size_t)s * strip_bytes);
			__atomic_store_n(&e->ready[s], 2u, __ATOMIC_RELEASE);
		} else {
			while (__atomic_load_n(&e->ready[s], __ATOMIC_ACQUIRE) != 2u)
				__asm__ volatile("" ::: "memory");
		}
	}
	return e->tiles;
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

#define K3_TCM_DEFAULT_BLK_BYTES (384u * 1024u)
#define K3_TCM_DEFAULT_NUM_BLKS  8u

static void k3_tcm_init(struct k3_ctx *kc)
{
	const char *env_tcm = getenv("K3_RVK_TCM");
	if (env_tcm && *env_tcm && atoi(env_tcm) == 0)
		return;
	if (!kc->pool.offload_all)
		return;

	sys_info_t info;
	memset(&info, 0, sizeof(info));
	if (syscall1(SYS_GET_SYS_INFO, (ewokos_addr_t)&info) != 0)
		return;

	uint64_t pa = 0;
	uint32_t sz = 0;
	uint32_t blk = 0;
	k3_platform_data_t pd;
	memcpy(&pd, info.platform_data, sizeof(pd));
	if (pd.magic == K3_PLATFORM_DATA_MAGIC && pd.tcm_paddr != 0 && pd.tcm_size != 0) {
		pa = pd.tcm_paddr;
		sz = pd.tcm_size;
		blk = pd.tcm_block_size;
	}

	const char *env_pa = getenv("K3_TCM_PHYS");
	if (env_pa && *env_pa) {
		pa = strtoull(env_pa, NULL, 0);
		if (sz == 0)
			sz = K3_TCM_DEFAULT_BLK_BYTES * K3_TCM_DEFAULT_NUM_BLKS;
		if (blk == 0)
			blk = K3_TCM_DEFAULT_BLK_BYTES;
	}
	const char *env_sz = getenv("K3_TCM_SIZE");
	if (env_sz && *env_sz)
		sz = (uint32_t)strtoul(env_sz, NULL, 0);
	const char *env_blk = getenv("K3_TCM_BLK_BYTES");
	if (env_blk && *env_blk)
		blk = (uint32_t)strtoul(env_blk, NULL, 0);

	if (pa == 0 || sz < 4096u)
		return;
	if (blk == 0 || blk > sz)
		blk = (sz >= K3_TCM_DEFAULT_BLK_BYTES * K3_TCM_DEFAULT_NUM_BLKS)
		      ? K3_TCM_DEFAULT_BLK_BYTES : sz;
	uint32_t nblk = sz / blk;
	if (nblk == 0)
		return;

	/* Place TCM 32 MB below DL_WINDOW_BASE (kernel_base - 1440 MB) so it never
	 * overlaps heap (even multi-GB LLM weights), DL_WINDOW, SHM, or stack. */
	uint64_t tcm_va = 0x58000000ULL;
	if (info.kernel_base > (1536ULL << 20))
		tcm_va = (info.kernel_base - (1440ULL << 20)) & ~0xFFFFFULL;

	ewokos_addr_t mapped = syscall3(SYS_MEM_MAP_NOCACHE,
					(ewokos_addr_t)tcm_va,
					(ewokos_addr_t)pa,
					(ewokos_addr_t)sz);
	if (mapped != (ewokos_addr_t)tcm_va) {
		if (env_tcm && atoi(env_tcm) != 0)
			fprintf(stderr, "k3_kuda: TCM map failed (pa=0x%llx sz=0x%x), using DRAM fallback\n",
				(unsigned long long)pa, sz);
		return;
	}
	kc->rv_tcm_base      = (uint8_t *)(uintptr_t)tcm_va;
	kc->rv_tcm_paddr     = pa;
	kc->rv_tcm_map_bytes = sz;
	kc->rv_tcm_blk_bytes = blk;
	kc->rv_tcm_blk_num   = nblk;
	if (env_tcm && atoi(env_tcm) != 0)
		fprintf(stderr, "k3_kuda: A100 TCM enabled: va=%p pa=0x%llx %u x %u KiB\n",
			(void *)kc->rv_tcm_base, (unsigned long long)pa, nblk, blk / 1024u);
}

static void k3_tcm_fini(struct k3_ctx *kc)
{
	if (kc->rv_tcm_base && kc->rv_tcm_map_bytes) {
		(void)syscall3(SYS_MEM_UNMAP,
			       (ewokos_addr_t)(uintptr_t)kc->rv_tcm_base,
			       (ewokos_addr_t)kc->rv_tcm_map_bytes, 0);
	}
	kc->rv_tcm_base = NULL;
	kc->rv_tcm_paddr = 0;
	kc->rv_tcm_map_bytes = 0;
	kc->rv_tcm_blk_bytes = 0;
	kc->rv_tcm_blk_num = 0;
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
	const char *fc_env = getenv("K3_KUDA_FORCE_COMPILED");
	kc->force_compiled = (fc_env && *fc_env) ? atoi(fc_env) : 0;
	const char *fq_env = getenv("K3_RVK_FAST_QUANT");
	kc->rvk_fast_quant = (fq_env && *fq_env) ? (atoi(fq_env) != 0 ? 1 : 0) : 1;
	size_t tmem = k3_total_mem();
	size_t def_cap = tmem / 4u;
	if (def_cap > (size_t)1536u << 20)
		def_cap = (size_t)1536u << 20;
	const char *tm_env = getenv("K3_RVK_TILE_MAX_MB");
	kc->tile_mem_cap = (tm_env && *tm_env) ? ((size_t)strtoull(tm_env, NULL, 0) << 20) : def_cap;
	kc->rv_rt.version      = KUDA_RV_RT_VERSION;
	kc->rv_rt.expf_fn      = expf;
	kc->rv_rt.exp2f_fn     = exp2f;
	kc->rv_rt.logf_fn      = logf;
	kc->rv_rt.log2f_fn     = log2f;
	kc->rv_rt.log10f_fn    = log10f;
	kc->rv_rt.sinf_fn      = sinf;
	kc->rv_rt.cosf_fn      = cosf;
	kc->rv_rt.tanf_fn      = tanf;
	kc->rv_rt.asinf_fn     = asinf;
	kc->rv_rt.acosf_fn     = acosf;
	kc->rv_rt.atanf_fn     = atanf;
	kc->rv_rt.atan2f_fn    = atan2f;
	kc->rv_rt.sinhf_fn     = sinhf;
	kc->rv_rt.coshf_fn     = coshf;
	kc->rv_rt.tanhf_fn     = tanhf;
	kc->rv_rt.powf_fn      = powf;
	kc->rv_rt.erff_fn      = erff;
	kc->rv_rt.cbrtf_fn     = cbrtf;
	kc->rv_rt.hypotf_fn    = hypotf;
	kc->rv_rt.floorf_fn    = floorf;
	kc->rv_rt.ceilf_fn     = ceilf;
	kc->rv_rt.roundf_fn    = roundf;
	kc->rv_rt.truncf_fn    = truncf;
	kc->rv_rt.rintf_fn     = rintf;
	kc->rv_rt.fmodf_fn     = fmodf;
	kc->rv_rt.copysignf_fn = copysignf;
	kc->rv_rt.rt_ctx       = kc;
	kc->rv_rt.get_tile_fn  = k3_rv_get_tile;
	kc->rv_rt.hw_caps      = RVK_CAP_RVV10 | RVK_CAP_ZVFH | RVK_CAP_ZICBOP;
	k3_tcm_init(kc);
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
	k3_tile_clear_all(kc);
	k3_kv16_clear_all(kc);
	k3_tcm_fini(kc);
	free(kc->rv_smem_raw);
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

/* ---------------- Dynamic RVK (RV64+RVV PIC) Loader & Launcher ---------------- */

#define K3_RVK_MOD_MAGIC 0x52564B4Du /* "MKVR" */
#define K3_RVK_SMEM_SLOT_BYTES (1024u * 1024u)

struct k3_rvk_mod {
	uint32_t         magic;
	void            *exec_base;
	unsigned int     exec_size;
	int              used_mmap;
	uint32_t         isa_flags;
	uint32_t         nkernels;
	uint32_t         flags[KUDA_MAX_KERNELS];
	uint32_t         writable_ptr_mask[KUDA_MAX_KERNELS];
	kuda_rv_block_fn entry_fns[KUDA_MAX_KERNELS];
};

static CUresult k3_rvk_load_image(CUmodule mod, const void *image, size_t size_hint)
{
	const uint8_t *img = (const uint8_t *)image;
	struct rvk_header h;
	if (size_hint < sizeof(h))
		return KUDA_ERROR_INVALID_IMAGE;
	memcpy(&h, img, sizeof(h));
	if (h.magic != RVK_MAGIC || h.version != RVK_VERSION ||
	    h.header_bytes != sizeof(h) || h.kernel_count == 0 ||
	    h.kernel_count > KUDA_MAX_KERNELS || h.code_size == 0 ||
	    h.code_size > (32u << 20))
		return KUDA_ERROR_INVALID_IMAGE;
	if (size_hint != (size_t)-1 && h.total_bytes > size_hint)
		return KUDA_ERROR_INVALID_IMAGE;
	size_t recs_end = sizeof(h) + (size_t)h.kernel_count * sizeof(struct rvk_kernel_record);
	if (h.code_offset < recs_end ||
	    (uint64_t)h.code_offset + h.code_size > h.total_bytes)
		return KUDA_ERROR_INVALID_IMAGE;

	struct k3_rvk_mod *rm = (struct k3_rvk_mod *)calloc(1, sizeof(*rm));
	if (!rm)
		return KUDA_ERROR_OUT_OF_MEMORY;

	void *exec = sys_mmap_anon((unsigned int)h.code_size, PROT_READ | PROT_WRITE);
	int used_mmap = 1;
	if (!exec) {
		/* Older kernel without DL_WINDOW: fall back to RWX heap */
		exec = malloc(h.code_size);
		used_mmap = 0;
	}
	if (!exec) {
		free(rm);
		return KUDA_ERROR_OUT_OF_MEMORY;
	}
	memcpy(exec, img + h.code_offset, h.code_size);
	if (used_mmap) {
		if (sys_mprotect(exec, (unsigned int)h.code_size, PROT_READ | PROT_EXEC) != 0) {
			sys_munmap(exec, (unsigned int)h.code_size);
			free(rm);
			return KUDA_ERROR_INVALID_IMAGE;
		}
	}
	/* Publish newly written machine code across all 16 harts (X100 + A100) */
	sys_cache_sync(exec, (unsigned int)h.code_size);

	rm->magic     = K3_RVK_MOD_MAGIC;
	rm->exec_base = exec;
	rm->exec_size = (unsigned int)h.code_size;
	rm->used_mmap = used_mmap;
	rm->isa_flags = h.isa_flags;
	rm->nkernels  = h.kernel_count;

	for (uint32_t i = 0; i < h.kernel_count; i++) {
		struct rvk_kernel_record rec;
		struct kuda_kernel_info *k = &mod->kernels[i];
		memcpy(&rec, img + sizeof(h) + (size_t)i * sizeof(rec), sizeof(rec));
		if (rec.entry_offset >= h.code_size || (rec.entry_offset & 1u) ||
		    rec.nparams > KUDA_MAX_PARAMS) {
			if (used_mmap) sys_munmap(exec, (unsigned int)h.code_size);
			else free(exec);
			free(rm);
			return KUDA_ERROR_INVALID_IMAGE;
		}
		memcpy(k->name, rec.name, KUDA_NAME_MAX - 1);
		k->name[KUDA_NAME_MAX - 1] = '\0';
		k->nparams     = rec.nparams;
		k->param_base  = 0x160;
		k->param_total = rec.param_total;
		k->shared_size = rec.shared_size;
		uint32_t wmask = 0u;
		for (uint16_t p = 0; p < rec.nparams; p++) {
			k->params[p].ordinal = rec.params[p].ordinal;
			k->params[p].offset  = rec.params[p].offset;
			k->params[p].size    = rec.params[p].size;
			if ((rec.params[p].kind & 0xFFu) == RVK_ARG_POINTER &&
			    (rec.params[p].kind & RVK_ARG_WRITABLE) && p < 32u)
				wmask |= (1u << p);
		}
		rm->flags[i]             = rec.flags;
		rm->writable_ptr_mask[i] = wmask;
		rm->entry_fns[i]         = (kuda_rv_block_fn)((uintptr_t)exec + rec.entry_offset);
	}

	mod->nkernels   = (int)h.kernel_count;
	mod->arch       = (int)KUDA_ARCH_RV64;
	mod->image_copy = malloc(1);
	if (!mod->image_copy) {
		if (used_mmap) sys_munmap(exec, (unsigned int)h.code_size);
		else free(exec);
		free(rm);
		return KUDA_ERROR_OUT_OF_MEMORY;
	}
	mod->be_priv = rm;
	return KUDA_SUCCESS;
}

typedef struct {
	kuda_rv_block_fn     fn;
	const void          *params;
	kuda_rv_dim_t        dim;
	const kuda_rv_rt_t  *rt;
	struct k3_ctx       *kc;
	const k3_pool_t     *target;
	void                *shared_smem; /* non-NULL for RVK_FLAG_SPLIT_RED 2-phase reductions */
	uint32_t             gx;
	uint32_t             gxy;
	int                  need_smem;
	int                  use_tcm;
} k3_rvk_launch_ctx_t;

static void k3_rvk_worker_range(void *arg, int b0, int b1, int tid)
{
	const k3_rvk_launch_ctx_t *lc = (const k3_rvk_launch_ctx_t *)arg;
	void *smem = lc->shared_smem;
	if (!smem && lc->need_smem && tid >= 0 && tid < K3_POOL_MAX_THREADS) {
		if (lc->use_tcm && lc->kc->rv_tcm_base) {
			int core = lc->target->target_cores[tid];
			/* K3 A100 harts 8..15 map 1-to-1 to TCM blocks 0..7 */
			uint32_t blk_id = (core >= 8) ? (uint32_t)(core - 8) : (uint32_t)tid;
			if (blk_id < lc->kc->rv_tcm_blk_num)
				smem = lc->kc->rv_tcm_base + (size_t)blk_id * lc->kc->rv_tcm_blk_bytes;
		}
		if (!smem && lc->kc->rv_smem_base)
			smem = lc->kc->rv_smem_base + (size_t)tid * K3_RVK_SMEM_SLOT_BYTES;
	}
	for (int b = b0; b < b1; b++) {
		uint32_t bz = (uint32_t)b / lc->gxy;
		uint32_t rem = (uint32_t)b - bz * lc->gxy;
		uint32_t by = rem / lc->gx;
		uint32_t bx = rem - by * lc->gx;
		lc->fn(lc->params, &lc->dim, bx, by, bz, smem, lc->rt);
	}
}

static int k3_is_ime2_matrix_op(int be_id)
{
	switch (be_id) {
	case K3_OP_GEMM:
	case K3_OP_Q4K_GEMV:
	case K3_OP_Q4K_GEMV2:
	case K3_OP_Q4K_GEMVC3:
	case K3_OP_Q4K_GEMV3:
	case K3_OP_Q4K_GEMV3X2:
	case K3_OP_Q6K_GEMV:
	case K3_OP_Q6K_GEMV2:
	case K3_OP_Q6K_GEMVC3:
	case K3_OP_Q6K_GEMV3:
	case K3_OP_Q5K_GEMV:
	case K3_OP_Q8_0_GEMV:
	case K3_OP_Q4_0_GEMV:
	case K3_OP_Q4_0_GEMV2:
	case K3_OP_Q4_0_GEMVC3:
	case K3_OP_Q4_0_GEMV3:
	case K3_OP_Q4_0_GEMV3X2:
	case K3_OP_Q4_1_GEMV:
	case K3_OP_Q4_1_GEMV2:
	case K3_OP_Q4_1_GEMVC3:
	case K3_OP_Q4_0_GEMM:
	case K3_OP_Q4_1_GEMM:
	case K3_OP_Q4K_GEMM:
	case K3_OP_Q5K_GEMM:
	case K3_OP_Q6K_GEMM:
	case K3_OP_Q8_0_GEMM:
	case K3_OP_PREPACK:
		return 1;
	default:
		return 0;
	}
}

static CUresult k3_launch_rvk(struct k3_ctx *kc, kuda_rv_block_fn fn,
			      uint32_t kflags, uint32_t writable_ptr_mask,
			      const struct kuda_kernel_info *k,
			      const struct kuda_launch_cfg *cfg)
{
	uint64_t gxy = (uint64_t)cfg->grid[0] * (uint64_t)cfg->grid[1];
	uint64_t total = gxy * (uint64_t)cfg->grid[2];
	if (total == 0)
		return KUDA_SUCCESS;
	if (total > 0x7fffffffULL)
		return KUDA_ERROR_INVALID_VALUE;

	/* Synchronous cache maintenance before dispatching workers:
	 *   1. Invalidate any tile cache entry aliased by a writable kernel pointer arg
	 *   2. Advance LRU clock and evict oldest entries if over K3_RVK_TILE_MAX_MB */
	kc->tile_lru_clock++;
	if (kc->tile_count > 0 && writable_ptr_mask != 0u) {
		for (uint16_t p = 0; p < k->nparams && p < 32u; p++) {
			if ((writable_ptr_mask & (1u << p)) && k->params[p].size == 8u) {
				uintptr_t dptr = 0;
				memcpy(&dptr, (const uint8_t *)cfg->params + k->params[p].offset, sizeof(dptr));
				if (dptr)
					k3_tile_invalidate_ptr(kc, dptr);
			}
		}
	}
	k3_tile_evict_lru_if_needed(kc);

	k3_pool_t *target = &kc->pool;

	/* v5 explicit runtime hardware capability bitmap (vlenb stays pure byte count) */
	kuda_rv_rt_t launch_rt = kc->rv_rt;
	launch_rt.hw_caps = (target->worker_vlenb > 0 ? RVK_CAP_RVV10 : 0ULL) |
			    RVK_CAP_ZVFH | RVK_CAP_ZICBOP |
			    ((target->offload_all && target->worker_vlenb >= 128 &&
			      k3ai_get_ime2() && kc->rvk_fast_quant)
			     ? RVK_CAP_IME2 : 0ULL);

	/* Two-phase multi-core split-reduction for grid=1 associative reductions
	 * (e.g. argmax_f32): Phase 1 reduces N/wt slices across all wt A100 cores into
	 * cacheline-padded slots; Phase 2 merges the wt partial results on core 0. */
	if ((kflags & RVK_FLAG_SPLIT_RED) &&
	    cfg->grid[0] == 1 && cfg->grid[1] == 1 && cfg->grid[2] == 1 &&
	    target->nthreads > 1) {
		uint8_t split_buf[K3_POOL_MAX_THREADS * 64] __attribute__((aligned(64)));
		uint32_t wt = (uint32_t)target->nthreads;
		k3_rvk_launch_ctx_t lc;
		lc.fn                 = fn;
		lc.params             = cfg->params;
		lc.dim.grid[0]        = wt;
		lc.dim.grid[1]        = 1u;
		lc.dim.grid[2]        = RVK_SPLIT_RED_PHASE1;
		lc.dim.block[0]       = cfg->block[0];
		lc.dim.block[1]       = cfg->block[1];
		lc.dim.block[2]       = cfg->block[2];
		lc.dim.dyn_smem_bytes = cfg->smem;
		lc.dim.vlenb          = (uint32_t)target->worker_vlenb;
		lc.rt                 = &launch_rt;
		lc.kc                 = kc;
		lc.target             = target;
		lc.shared_smem        = split_buf;
		lc.gx                 = wt;
		lc.gxy                = wt;
		lc.need_smem          = 0;
		lc.use_tcm            = 0;
		k3_pool_parallel_for_tid((int)wt, 1, k3_rvk_worker_range, &lc, target);

		lc.dim.grid[2]        = RVK_SPLIT_RED_PHASE2;
		lc.gx                 = 1u;
		lc.gxy                = 1u;
		k3_pool_parallel_for_tid(1, 1, k3_rvk_worker_range, &lc, target);
		return KUDA_SUCCESS;
	}

	/* Coalesce 1D contiguous grid-stride kernels (RVK_FLAG_GRID_STRIDE) to exact
	 * worker count (e.g. 8 on 8x A100): eliminates idle A100 cores on small N
	 * (e.g. grid=4) and eliminates redundant per-block overhead on large N (lm_head). */
	uint32_t eff_gx = cfg->grid[0];
	uint32_t eff_bx = cfg->block[0];
	if ((kflags & RVK_FLAG_GRID_STRIDE) && cfg->grid[1] == 1 && cfg->grid[2] == 1 &&
	    target->nthreads > 1) {
		eff_gx = (uint32_t)target->nthreads;
		gxy    = eff_gx;
		total  = eff_gx;
	} else if ((kflags & RVK_FLAG_LINEAR_1D) &&
		   cfg->grid[1] == 1 && cfg->grid[2] == 1 &&
		   cfg->block[1] == 1 && cfg->block[2] == 1) {
		uint64_t total_thr = (uint64_t)cfg->grid[0] * (uint64_t)cfg->block[0];
		uint32_t wt = (uint32_t)((total_thr + 63ULL) / 64ULL);
		if (wt < 1u)
			wt = 1u;
		if ((int)wt > target->nthreads)
			wt = (uint32_t)target->nthreads;
		/* Pick largest divisor <= wt so eff_gx * eff_bx == total_thr exactly */
		while (wt > 1u && (total_thr % wt) != 0ULL)
			wt--;
		if (total_thr / wt <= 0x7fffffffULL) {
			eff_gx = wt;
			eff_bx = (uint32_t)(total_thr / wt);
			gxy    = eff_gx;
			total  = eff_gx;
		}
	}

	int need_smem = (cfg->smem > 0 || k->shared_size > 0 ||
			 (kflags & (RVK_FLAG_HAS_BARRIER | RVK_FLAG_HAS_SHUFFLE | RVK_FLAG_USES_SMEM)) != 0);
	int use_tcm = 0;
	if (need_smem && target->offload_all && kc->rv_tcm_base && kc->rv_tcm_blk_bytes > 0) {
		size_t req_smem = K3_RVK_SMEM_SLOT_BYTES;
		if (kflags & RVK_FLAG_COMPACT_SOA) {
			uint32_t nt = eff_bx * cfg->block[1] * cfg->block[2];
			uint32_t nt_pad = (nt + 63u) & ~63u;
			uint32_t bpt = (kflags >> RVK_FLAGS_SOA_SHIFT) & RVK_FLAGS_SOA_MASK;
			size_t sh_sz = ((size_t)k->shared_size + 63u) & ~(size_t)63u;
			size_t dyn_sz = ((size_t)cfg->smem + 63u) & ~(size_t)63u;
			/* 8 KiB headroom covers 64B alignment padding across SoA arrays */
			req_smem = sh_sz + dyn_sz + (size_t)nt_pad * (size_t)bpt + 8192u;
		}
		if (req_smem <= (size_t)kc->rv_tcm_blk_bytes) {
			use_tcm = 1;
			for (int i = 0; i < target->nthreads; i++) {
				int core = target->target_cores[i];
				uint32_t blk_id = (core >= 8) ? (uint32_t)(core - 8) : (uint32_t)i;
				if (blk_id >= kc->rv_tcm_blk_num) {
					use_tcm = 0;
					break;
				}
			}
		}
	}
	if (need_smem && !use_tcm && !kc->rv_smem_base) {
		size_t pool_sz = (size_t)K3_POOL_MAX_THREADS * K3_RVK_SMEM_SLOT_BYTES;
		kc->rv_smem_raw = (uint8_t *)malloc(pool_sz + 64);
		if (!kc->rv_smem_raw)
			return KUDA_ERROR_OUT_OF_MEMORY;
		kc->rv_smem_base = (uint8_t *)(((uintptr_t)kc->rv_smem_raw + 63u) & ~(uintptr_t)63u);
	}

	k3_rvk_launch_ctx_t lc;
	lc.fn                 = fn;
	lc.params             = cfg->params;
	lc.dim.grid[0]        = eff_gx;
	lc.dim.grid[1]        = cfg->grid[1];
	lc.dim.grid[2]        = cfg->grid[2];
	lc.dim.block[0]       = eff_bx;
	lc.dim.block[1]       = cfg->block[1];
	lc.dim.block[2]       = cfg->block[2];
	lc.dim.dyn_smem_bytes = cfg->smem;
	lc.dim.vlenb          = (uint32_t)target->worker_vlenb;
	lc.rt                 = &launch_rt;
	lc.kc                 = kc;
	lc.target             = target;
	lc.shared_smem        = NULL;
	lc.gx                 = eff_gx;
	lc.gxy                = (uint32_t)gxy;
	lc.need_smem          = need_smem;
	lc.use_tcm            = use_tcm;

	k3_pool_parallel_for_tid((int)total, 1, k3_rvk_worker_range, &lc, target);
	return KUDA_SUCCESS;
}

CUresult kuda_sim_module_load_image(CUmodule mod, const void *image, size_t size_hint)
{
	if (!image || size_hint == 0)
		return KUDA_ERROR_INVALID_IMAGE;

	/* Compiled RISC-V RV64+RVV PIC image (.rvk, or selected from .kfatbin) */
	if (size_hint >= sizeof(uint32_t)) {
		uint32_t magic = 0;
		memcpy(&magic, image, sizeof(magic));
		if (magic == RVK_MAGIC)
			return k3_rvk_load_image(mod, image, size_hint);
	}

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
	if (mod->be_priv) {
		struct k3_rvk_mod *rm = (struct k3_rvk_mod *)mod->be_priv;
		if (rm->magic == K3_RVK_MOD_MAGIC) {
			if (rm->exec_base) {
				if (rm->used_mmap)
					sys_munmap(rm->exec_base, rm->exec_size);
				else
					free(rm->exec_base);
			}
			free(rm);
		}
	}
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
			k3_tile_invalidate_range(kc, (uintptr_t)dptr, a->size);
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
	k3_tile_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n);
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
	k3_tile_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n);
	k3_invalidate_a_cache((struct k3_ctx *)ctx->be_priv);
	memmove(d, s, n);
	return KUDA_SUCCESS;
}

static CUresult k3_memset_d8(CUcontext ctx, CUdeviceptr dst, unsigned char v, size_t n)
{
	void *d = k3_range(ctx, dst, n);
	if (!d)
		return KUDA_ERROR_INVALID_VALUE;
	k3_tile_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)d, n);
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
	k3_tile_invalidate_range((struct k3_ctx *)ctx->be_priv, (uintptr_t)p, n * 4);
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

	/* Compiled RVK module dispatch:
	 *   - K3_OP_SIM_FALLBACK: always run compiled RVK (arbitrary user .cu kernels)
	 *   - force_compiled == 1: pure compiled RVK for all kernels in .rvk/.kfatbin
	 *   - force_compiled == 2: hybrid — compiled RVK for non-matrix ops, K3 IME2/int-dot
	 *                          libk3ai microkernels for heavy GEMM/quant-GEMV ops */
	if (f->mod->be_priv) {
		const struct k3_rvk_mod *rm = (const struct k3_rvk_mod *)f->mod->be_priv;
		int use_rvk = 0;
		if (f->be_id == K3_OP_SIM_FALLBACK)
			use_rvk = 1;
		else if (kc->force_compiled == 1)
			use_rvk = 1;
		else if (kc->force_compiled == 2 && !k3_is_ime2_matrix_op(f->be_id))
			use_rvk = 1;
		if (rm->magic == K3_RVK_MOD_MAGIC && use_rvk) {
			ptrdiff_t ki = f->kernel - f->mod->kernels;
			if (ki >= 0 && (uint32_t)ki < rm->nkernels && rm->entry_fns[ki]) {
				k3_invalidate_a_cache(kc);
				return k3_launch_rvk(kc, rm->entry_fns[ki], rm->flags[ki],
						     rm->writable_ptr_mask[ki], f->kernel, cfg);
			}
		}
	}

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
	.image_arch = KUDA_ARCH_RV64,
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
