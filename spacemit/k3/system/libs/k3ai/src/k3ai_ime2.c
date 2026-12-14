/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT A100 IME2 Matrix Extension Kernels (libk3ai)
 *
 * Implements high-throughput A100 IME2 matrix-multiply kernels (VLEN=1024):
 *   1. k3ai_gemm_f16            : FP16 x FP16 -> FP32 via vfwmadot (16x32x8, 8192 FLOPs/step)
 *                                 + clean Zvfh RVV 1.0 fallback on X100 / QEMU.
 *   2. k3ai_q4k_gemm_q8k_ime2   : Q4_K x Q8_K prefill GEMM via vmadotsu i8 (8x16x16, bit-exact)
 *   3. k3ai_q8_0_gemm_q8_0_ime2 : Q8_0 x Q8_0 prefill GEMM via vmadot i8 (8x16x16, bit-exact)
 *
 * Runtime safety:
 *   IME2 is gated by `k3ai_get_ime2() && __riscv_vlenb() == 128` checked INSIDE
 *   worker threads (so X100 main thread + A100 worker pool dispatches properly,
 *   and QEMU rva23s64 VLEN=1024 runs pure RVV 1.0 unless IME2 is enabled).
 */

#include "k3ai_ime2.h"

/* ==================== Runtime IME2 Gate ==================== */

static volatile int g_k3ai_ime2_enabled = 0;

void k3ai_set_ime2(int enable)
{
	__atomic_store_n(&g_k3ai_ime2_enabled, enable ? 1 : 0, __ATOMIC_RELEASE);
}

int k3ai_get_ime2(void)
{
	return __atomic_load_n(&g_k3ai_ime2_enabled, __ATOMIC_ACQUIRE);
}

/* ==================== Shared Helpers ==================== */

static inline void qk_unpack_scales_mins_ime2(const uint8_t s[12],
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

static inline void copy16_bytes(void *dst, const void *src)
{
	uint64_t *d = (uint64_t *)dst;
	const uint64_t *s = (const uint64_t *)src;
	d[0] = s[0];
	d[1] = s[1];
}

static inline void zero16_bytes(void *dst)
{
	uint64_t *d = (uint64_t *)dst;
	d[0] = 0;
	d[1] = 0;
}

/* ==================== 1. FP16 x FP16 -> FP32 GEMM (vfwmadot) ==================== */

#define IME2_F16_KC 128 /* 16 K-tiles of 8: b_pack=8KB, a_pack=4KB -> fits in 32KB L1D */

typedef struct {
	const uint16_t *a;
	const uint16_t *b;
	float          *c;
	int             m;
	int             n;
	int             k;
	int             accumulate;
} gemm_f16_ctx_t;

#ifdef __riscv_vector
/*
 * 16 x 32 x (8 * kt_cnt) vfwmadot microkernel (8,192 FLOPs per K=8 step!):
 *   - v16..v31 hold 8 x (8x8 FP32) accumulators (rows 0..15 x cols 0..31).
 *   - 2x K-unrolled double-buffering (v0..v3 for A, v8..v15 for B^T).
 *   - Writes 8 exact row-major 8x8 FP32 tiles to out[2][4][64].
 */
void k3ai_ime2_f16_16x32_vfwmadot_acc(const uint16_t *a_pack,
				      const uint16_t *b_pack,
				      float *acc_tiles,
				      int kt_cnt,
				      int do_acc)
{
	const uint16_t *ap = a_pack;
	const uint16_t *bp = b_pack;
	float *op = acc_tiles;
	int kt = kt_cnt;

	__asm__ volatile(
		"bnez       %[acc], 0f                     \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"j          4f                             \n\t"
		"0:                                        \n\t"
		"vsetvli    t0, zero, e32, m2, ta, ma      \n\t"
		"mv         t1, %[op]                      \n\t"
		"vle32.v    v16, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v18, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v20, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v22, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v24, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v26, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v28, 0(t1)                     \n\t"
		"addi       t1, t1, 256                    \n\t"
		"vle32.v    v30, 0(t1)                     \n\t"
		"4:                                        \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"

		"li         t2, 2                          \n\t"
		"blt        %[kt], t2, 2f                  \n\t"

		"1:                                        \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v1,  0(t1)                     \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"addi       %[ap], %[ap], 256              \n\t"
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 0, 8)
		"vle16.v    v2,  0(%[ap])                  \n\t"
		K3_VFWMADOT(24, 1, 8)
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v3,  0(t1)                     \n\t"
		K3_VFWMADOT(18, 0, 9)
		"vle16.v    v12, 0(%[bp])                  \n\t"
		K3_VFWMADOT(26, 1, 9)
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v13, 0(t1)                     \n\t"
		K3_VFWMADOT(20, 0, 10)
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v14, 0(t1)                     \n\t"
		K3_VFWMADOT(28, 1, 10)
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v15, 0(t1)                     \n\t"
		K3_VFWMADOT(22, 0, 11)
		"addi       %[ap], %[ap], 256              \n\t"
		K3_VFWMADOT(30, 1, 11)
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 2, 12)
		K3_VFWMADOT(24, 3, 12)
		K3_VFWMADOT(18, 2, 13)
		K3_VFWMADOT(26, 3, 13)
		K3_VFWMADOT(20, 2, 14)
		K3_VFWMADOT(28, 3, 14)
		K3_VFWMADOT(22, 2, 15)
		K3_VFWMADOT(30, 3, 15)

		"addi       %[kt], %[kt], -2               \n\t"
		"bge        %[kt], t2, 1b                  \n\t"

		"2:                                        \n\t"
		"blez       %[kt], 3f                      \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v1,  0(t1)                     \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		K3_VFWMADOT(16, 0, 8)
		K3_VFWMADOT(24, 1, 8)
		K3_VFWMADOT(18, 0, 9)
		K3_VFWMADOT(26, 1, 9)
		K3_VFWMADOT(20, 0, 10)
		K3_VFWMADOT(28, 1, 10)
		K3_VFWMADOT(22, 0, 11)
		K3_VFWMADOT(30, 1, 11)

		"3:                                        \n\t"
		"vsetvli    t0, zero, e32, m2, ta, ma      \n\t"
		"vse32.v    v16, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v18, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v20, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v22, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v24, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v26, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v28, 0(%[op])                  \n\t"
		"addi       %[op], %[op], 256              \n\t"
		"vse32.v    v30, 0(%[op])                  \n\t"
		: [ap] "+r"(ap), [bp] "+r"(bp), [op] "+r"(op), [kt] "+r"(kt)
		: [acc] "r"(do_acc)
		: "t0", "t1", "t2", "memory",
		  "v0", "v1", "v2", "v3",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}

void k3ai_ime2_f16_16x32_vfwmadot(const uint16_t *a_pack,
				  const uint16_t *b_pack,
				  float *out_tiles,
				  int kt_cnt)
{
	k3ai_ime2_f16_16x32_vfwmadot_acc(a_pack, b_pack, out_tiles, kt_cnt, 0);
}

/*
 * 8 x 32 x (8 * kt_cnt) vfwmadot microkernel (4,096 FLOPs per K=8 step):
 *   - Designed for GQA<=8 FlashDecode directly on pre-packed k_ime2 / v_ime2!
 *   - Single m8 vle32/vse32 for 4 x (8x8 FP32) accumulators in v16..v23.
 *   - 2x K-unrolled double-buffering (v0/v2 for A[8x8], v8..v15 for B^T[32x8]).
 */
void k3ai_ime2_f16_8x32_vfwmadot_acc(const uint16_t *a_pack,
				     const uint16_t *b_pack,
				     float *acc_tiles,
				     int kt_cnt,
				     int do_acc)
{
	const uint16_t *ap = a_pack;
	const uint16_t *bp = b_pack;
	float *op = acc_tiles;
	int kt = kt_cnt;

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"bnez       %[acc], 0f                     \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"j          4f                             \n\t"
		"0:                                        \n\t"
		"vle32.v    v16, 0(%[op])                  \n\t"
		"4:                                        \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"

		"li         t2, 2                          \n\t"
		"blt        %[kt], t2, 2f                  \n\t"

		"1:                                        \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"addi       %[ap], %[ap], 128              \n\t"
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 0, 8)
		"vle16.v    v2,  0(%[ap])                  \n\t"
		K3_VFWMADOT(18, 0, 9)
		"vle16.v    v12, 0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v13, 0(t1)                     \n\t"
		K3_VFWMADOT(20, 0, 10)
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v14, 0(t1)                     \n\t"
		K3_VFWMADOT(22, 0, 11)
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v15, 0(t1)                     \n\t"
		"addi       %[ap], %[ap], 128              \n\t"
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 2, 12)
		K3_VFWMADOT(18, 2, 13)
		K3_VFWMADOT(20, 2, 14)
		K3_VFWMADOT(22, 2, 15)

		"addi       %[kt], %[kt], -2               \n\t"
		"bge        %[kt], t2, 1b                  \n\t"

		"2:                                        \n\t"
		"blez       %[kt], 3f                      \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		K3_VFWMADOT(16, 0, 8)
		K3_VFWMADOT(18, 0, 9)
		K3_VFWMADOT(20, 0, 10)
		K3_VFWMADOT(22, 0, 11)

		"3:                                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v16, 0(%[op])                  \n\t"
		: [ap] "+r"(ap), [bp] "+r"(bp), [op] "+r"(op), [kt] "+r"(kt)
		: [acc] "r"(do_acc)
		: "t0", "t1", "t2", "memory",
		  "v0", "v2",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23"
	);
}

static void gemm_f16_ime2_strips(const gemm_f16_ctx_t *c, int t0, int t1)
{
	const int M = c->m, N = c->n, K = c->k;
	uint16_t b_pack[(IME2_F16_KC / 8) * 4 * 64] __attribute__((aligned(64)));
	uint16_t a_pack[(IME2_F16_KC / 8) * 2 * 64] __attribute__((aligned(64)));
	float    c_tile[8 * 64] __attribute__((aligned(64)));

	for (int t = t0; t < t1; t++) {
		const int nc = t * 32;
		const int nb_cur = (nc + 32 <= N) ? 32 : (N - nc);

		for (int k0 = 0; k0 < K; k0 += IME2_F16_KC) {
			const int kc_cur = (k0 + IME2_F16_KC <= K) ? IME2_F16_KC : (K - k0);
			const int kt_cnt = (kc_cur + 7) / 8;
			const int do_acc = (k0 > 0) || c->accumulate;

			/* Pack B[k0..k0+kc_cur-1, nc..nc+nb_cur-1] as transposed 8x8 tiles */
			for (int kt = 0; kt < kt_cnt; kt++) {
				const int kk = k0 + kt * 8;
				const int kl = (kk + 8 <= K) ? 8 : (K - kk);
				uint16_t *bdst = b_pack + (size_t)kt * 256u;

				for (int sub = 0; sub < 4; sub++) {
					uint16_t *tile = bdst + (size_t)sub * 64u;
					const int col0 = nc + sub * 8;
					const int cols = (col0 < N) ? ((col0 + 8 <= N) ? 8 : (N - col0)) : 0;

					if (cols == 8 && kl == 8) {
						/* Fast 8x8 transpose */
						for (int j = 0; j < 8; j++) {
							const uint16_t *bp = c->b + (size_t)(kk + j) * (size_t)N + col0;
							tile[0 * 8 + j] = bp[0];
							tile[1 * 8 + j] = bp[1];
							tile[2 * 8 + j] = bp[2];
							tile[3 * 8 + j] = bp[3];
							tile[4 * 8 + j] = bp[4];
							tile[5 * 8 + j] = bp[5];
							tile[6 * 8 + j] = bp[6];
							tile[7 * 8 + j] = bp[7];
						}
					} else {
						for (int i = 0; i < 64; i++)
							tile[i] = 0;
						for (int j = 0; j < kl; j++) {
							const uint16_t *bp = c->b + (size_t)(kk + j) * (size_t)N + col0;
							for (int col = 0; col < cols; col++)
								tile[col * 8 + j] = bp[col];
						}
					}
				}
			}

			/* Sweep all M rows in 16-row tiles reusing b_pack in L1D */
			for (int mc = 0; mc < M; mc += 16) {
				const int mb_cur = (mc + 16 <= M) ? 16 : (M - mc);

				for (int kt = 0; kt < kt_cnt; kt++) {
					const int kk = k0 + kt * 8;
					const int kl = (kk + 8 <= K) ? 8 : (K - kk);
					uint16_t *adst = a_pack + (size_t)kt * 128u;

					if (mb_cur == 16 && kl == 8) {
						for (int r = 0; r < 16; r++) {
							const uint16_t *ap = c->a + (size_t)(mc + r) * (size_t)K + kk;
							copy16_bytes(adst + r * 8, ap);
						}
					} else {
						for (int r = 0; r < 16; r++) {
							uint16_t *dst = adst + r * 8;
							if (r < mb_cur) {
								const uint16_t *ap = c->a + (size_t)(mc + r) * (size_t)K + kk;
								for (int j = 0; j < kl; j++) dst[j] = ap[j];
								for (int j = kl; j < 8; j++) dst[j] = 0;
							} else {
								zero16_bytes(dst);
							}
						}
					}
				}

				k3ai_ime2_f16_16x32_vfwmadot(a_pack, b_pack, c_tile, kt_cnt);

				/* Scatter 8 x (8x8) FP32 tiles into C[mc..mc+mb_cur, nc..nc+nb_cur] */
				if (mb_cur == 16 && nb_cur == 32) {
					for (int mr = 0; mr < 2; mr++) {
						for (int r = 0; r < 8; r++) {
							float *crow = c->c + (size_t)(mc + mr * 8 + r) * (size_t)N + nc;
							for (int sub = 0; sub < 4; sub++) {
								const float *src = c_tile + ((size_t)(mr * 4 + sub) * 64u) + (size_t)r * 8u;
								float *dst = crow + sub * 8;
								if (do_acc) {
									for (int col = 0; col < 8; col++) dst[col] += src[col];
								} else {
									for (int col = 0; col < 8; col++) dst[col] = src[col];
								}
							}
						}
					}
				} else {
					for (int mr = 0; mr < 2; mr++) {
						for (int r = 0; r < 8; r++) {
							int row = mc + mr * 8 + r;
							if (row >= M)
								break;
							float *crow = c->c + (size_t)row * (size_t)N + nc;
							for (int sub = 0; sub < 4; sub++) {
								int c0 = sub * 8;
								if (c0 >= nb_cur)
									break;
								int cl = (c0 + 8 <= nb_cur) ? 8 : (nb_cur - c0);
								const float *src = c_tile + ((size_t)(mr * 4 + sub) * 64u) + (size_t)r * 8u;
								if (do_acc) {
									for (int col = 0; col < cl; col++) crow[c0 + col] += src[col];
								} else {
									for (int col = 0; col < cl; col++) crow[c0 + col] = src[col];
								}
							}
						}
					}
				}
			}
		}
	}
}
#endif /* __riscv_vector */

static void gemm_f16_worker(void *arg, int t0, int t1)
{
	const gemm_f16_ctx_t *c = (const gemm_f16_ctx_t *)arg;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
		gemm_f16_ime2_strips(c, t0, t1);
		return;
	}
#endif

	const int M = c->m, N = c->n, K = c->k;
	const int n_start = t0 * 32;
	int n_end = t1 * 32;
	if (n_end > N)
		n_end = N;

#if defined(__riscv_vector) && defined(__riscv_zvfh)
	for (int n = n_start; n < n_end; ) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)(n_end - n));
		int m = 0;
		for (; m + 4 <= M; m += 4) {
			float *c0 = c->c + (size_t)(m + 0) * (size_t)N + n;
			float *c1 = c->c + (size_t)(m + 1) * (size_t)N + n;
			float *c2 = c->c + (size_t)(m + 2) * (size_t)N + n;
			float *c3 = c->c + (size_t)(m + 3) * (size_t)N + n;
			vfloat32m4_t v0 = c->accumulate ? __riscv_vle32_v_f32m4(c0, vl) : __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t v1 = c->accumulate ? __riscv_vle32_v_f32m4(c1, vl) : __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t v2 = c->accumulate ? __riscv_vle32_v_f32m4(c2, vl) : __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t v3 = c->accumulate ? __riscv_vle32_v_f32m4(c3, vl) : __riscv_vfmv_v_f_f32m4(0.0f, vl);
			const uint16_t *a0 = c->a + (size_t)(m + 0) * (size_t)K;
			const uint16_t *a1 = c->a + (size_t)(m + 1) * (size_t)K;
			const uint16_t *a2 = c->a + (size_t)(m + 2) * (size_t)K;
			const uint16_t *a3 = c->a + (size_t)(m + 3) * (size_t)K;
			const _Float16 *bp = (const _Float16 *)(c->b + n);

			for (int kk = 0; kk < K; kk++, bp += N) {
				vfloat32m4_t vb = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp, vl), vl);
				v0 = __riscv_vfmacc_vf_f32m4(v0, k3ai_fp16_to_fp32(a0[kk]), vb, vl);
				v1 = __riscv_vfmacc_vf_f32m4(v1, k3ai_fp16_to_fp32(a1[kk]), vb, vl);
				v2 = __riscv_vfmacc_vf_f32m4(v2, k3ai_fp16_to_fp32(a2[kk]), vb, vl);
				v3 = __riscv_vfmacc_vf_f32m4(v3, k3ai_fp16_to_fp32(a3[kk]), vb, vl);
			}
			__riscv_vse32_v_f32m4(c0, v0, vl);
			__riscv_vse32_v_f32m4(c1, v1, vl);
			__riscv_vse32_v_f32m4(c2, v2, vl);
			__riscv_vse32_v_f32m4(c3, v3, vl);
		}
		for (; m < M; m++) {
			float *cm = c->c + (size_t)m * (size_t)N + n;
			vfloat32m4_t v0 = c->accumulate ? __riscv_vle32_v_f32m4(cm, vl) : __riscv_vfmv_v_f_f32m4(0.0f, vl);
			const uint16_t *am = c->a + (size_t)m * (size_t)K;
			const _Float16 *bp = (const _Float16 *)(c->b + n);
			for (int kk = 0; kk < K; kk++, bp += N) {
				vfloat32m4_t vb = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(bp, vl), vl);
				v0 = __riscv_vfmacc_vf_f32m4(v0, k3ai_fp16_to_fp32(am[kk]), vb, vl);
			}
			__riscv_vse32_v_f32m4(cm, v0, vl);
		}
		n += (int)vl;
	}
#else
	for (int m = 0; m < M; m++) {
		for (int n = n_start; n < n_end; n++) {
			float acc = c->accumulate ? c->c[(size_t)m * (size_t)N + n] : 0.0f;
			for (int kk = 0; kk < K; kk++)
				acc += k3ai_fp16_to_fp32(c->a[(size_t)m * (size_t)K + kk]) *
				       k3ai_fp16_to_fp32(c->b[(size_t)kk * (size_t)N + n]);
			c->c[(size_t)m * (size_t)N + n] = acc;
		}
	}
#endif
}

void k3ai_gemm_f16(const uint16_t *a_f16, const uint16_t *b_f16, float *c,
		   int m, int n, int k, int accumulate)
{
	if (m <= 0 || n <= 0 || k <= 0)
		return;
	int n_tiles = (n + 31) / 32;
	gemm_f16_ctx_t ctx = { a_f16, b_f16, c, m, n, k, accumulate };
	k3ai_parallel_for(n_tiles, 1, gemm_f16_worker, &ctx);
}

/* ==================== 2. Q4_K x Q8_K Prefill GEMM (vmadotsu) ==================== */

#ifdef __riscv_vector
/*
 * Bit-exact 8-token x 16-row Q4_K x Q8_K superblock kernel via IME2 vmadotsu:
 *   - Issues 32 x vmadotsu i8 (65,536 INT8 OPS) per 256-weight superblock!
 *   - Scales sub-blocks in-register using e32m1 vmacc.vv (zero spill).
 *   - Outputs exact int32 sumi0[8][8] (cols 0..7) and sumi1[8][8] (cols 8..15).
 */
static void q4k_ime2_8x16_superblock(const int8_t  *x_tiles,   /* [4][4][128]: g, (j0_k0,j0_k1,j1_k0,j1_k1) */
				     const uint8_t *w0_qs,     /* [4][2][128] */
				     const uint8_t *w1_qs,     /* [4][2][128] */
				     const int32_t *sc0_rep,   /* [8][32] */
				     const int32_t *sc1_rep,   /* [8][32] */
				     int32_t sumi0[64],
				     int32_t sumi1[64])
{
	const int8_t  *xp  = x_tiles;
	const uint8_t *w0p = w0_qs;
	const uint8_t *w1p = w1_qs;
	const int32_t *s0p = sc0_rep;
	const int32_t *s1p = sc1_rep;
	int gcnt = 4;

	__asm__ volatile(
		/* Zero full-block int32 accumulators v16..v19 (cols 0..7 & 8..15) */
		"vsetvli    t0, zero, e32, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"

		"1:                                        \n\t"
		/* Zero 4 sub-block 8x8 accumulators v20..v23 & v24..v27 (m4-aligned!) */
		"vsetvli    t0, zero, e32, m4, ta, ma      \n\t"
		"vmv.v.i    v20, 0                         \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		/* LMUL=1, SEW=8: load X tiles & unpack W nibbles, 8 x vmadotsu */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vle8.v     v0, 0(%[xp])                   \n\t"
		"addi       t1, %[xp], 128                 \n\t"
		"vle8.v     v1, 0(t1)                      \n\t"
		"addi       t1, %[xp], 256                 \n\t"
		"vle8.v     v2, 0(t1)                      \n\t"
		"addi       t1, %[xp], 384                 \n\t"
		"vle8.v     v3, 0(t1)                      \n\t"

		/* Cols 0..7 */
		"vle8.v     v4, 0(%[w0])                   \n\t"
		"addi       t1, %[w0], 128                 \n\t"
		"vle8.v     v5, 0(t1)                      \n\t"
		"vand.vi    v6, v4, 15                     \n\t"
		"vand.vi    v7, v5, 15                     \n\t"
		"vsrl.vi    v8, v4, 4                      \n\t"
		"vsrl.vi    v9, v5, 4                      \n\t"
		K3_VMADOTSU_I8(20, 0, 6)
		K3_VMADOTSU_I8(20, 1, 7)
		K3_VMADOTSU_I8(22, 2, 8)
		K3_VMADOTSU_I8(22, 3, 9)

		/* Cols 8..15 */
		"vle8.v     v4, 0(%[w1])                   \n\t"
		"addi       t1, %[w1], 128                 \n\t"
		"vle8.v     v5, 0(t1)                      \n\t"
		"vand.vi    v6, v4, 15                     \n\t"
		"vand.vi    v7, v5, 15                     \n\t"
		"vsrl.vi    v8, v4, 4                      \n\t"
		"vsrl.vi    v9, v5, 4                      \n\t"
		K3_VMADOTSU_I8(24, 0, 6)
		K3_VMADOTSU_I8(24, 1, 7)
		K3_VMADOTSU_I8(26, 2, 8)
		K3_VMADOTSU_I8(26, 3, 9)

		/* Scale & accumulate sub-blocks into v16/17 (cols 0..7) & v18/19 (cols 8..15) */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vle32.v    v10, 0(%[s0])                  \n\t"
		"addi       t1, %[s0], 128                 \n\t"
		"vle32.v    v11, 0(t1)                     \n\t"
		"vle32.v    v12, 0(%[s1])                  \n\t"
		"addi       t1, %[s1], 128                 \n\t"
		"vle32.v    v13, 0(t1)                     \n\t"
		"vmacc.vv   v16, v20, v10                  \n\t"
		"vmacc.vv   v17, v21, v10                  \n\t"
		"vmacc.vv   v16, v22, v11                  \n\t"
		"vmacc.vv   v17, v23, v11                  \n\t"
		"vmacc.vv   v18, v24, v12                  \n\t"
		"vmacc.vv   v19, v25, v12                  \n\t"
		"vmacc.vv   v18, v26, v13                  \n\t"
		"vmacc.vv   v19, v27, v13                  \n\t"

		"addi       %[xp], %[xp], 512              \n\t"
		"addi       %[w0], %[w0], 256              \n\t"
		"addi       %[w1], %[w1], 256              \n\t"
		"addi       %[s0], %[s0], 256              \n\t"
		"addi       %[s1], %[s1], 256              \n\t"
		"addi       %[gc], %[gc], -1               \n\t"
		"bnez       %[gc], 1b                      \n\t"

		/* Store exact 8x8 int32 block totals */
		"vsetvli    t0, zero, e32, m2, ta, ma      \n\t"
		"vse32.v    v16, 0(%[o0])                  \n\t"
		"vse32.v    v18, 0(%[o1])                  \n\t"
		: [xp] "+r"(xp), [w0] "+r"(w0p), [w1] "+r"(w1p),
		  [s0] "+r"(s0p), [s1] "+r"(s1p), [gc] "+r"(gcnt)
		: [o0] "r"(sumi0), [o1] "r"(sumi1)
		: "t0", "t1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27"
	);
}

#define IME2_Q4K_KB 4 /* 4 superblocks = 1024 K elements: x_pack = 8KB in L1D */

void k3ai_q4k_gemm_q8k_ime2_range(const k3ai_block_q4_k_t *w,
				  const k3ai_block_q8_k_t *x,
				  float *y, int batch, int out_dim, int nb,
				  int n0, int n1)
{
	int8_t  x_pack[IME2_Q4K_KB][4 * 4 * 128] __attribute__((aligned(64)));
	int32_t x_bsum[IME2_Q4K_KB][8][8];
	float   x_d[IME2_Q4K_KB][8];

	uint8_t w0_qs[4 * 2 * 128] __attribute__((aligned(64)));
	uint8_t w1_qs[4 * 2 * 128] __attribute__((aligned(64)));
	int32_t sc0_rep[8 * 32] __attribute__((aligned(64)));
	int32_t sc1_rep[8 * 32] __attribute__((aligned(64)));
	int32_t sumi0[64] __attribute__((aligned(64)));
	int32_t sumi1[64] __attribute__((aligned(64)));

	for (int m0 = 0; m0 < batch; m0 += 8) {
		const int mb_cur = (m0 + 8 <= batch) ? 8 : (batch - m0);

		for (int b0 = 0; b0 < nb; b0 += IME2_Q4K_KB) {
			const int kb_cur = (b0 + IME2_Q4K_KB <= nb) ? IME2_Q4K_KB : (nb - b0);
			const int first_k = (b0 == 0);

			/* Pack X for kb_cur superblocks ONCE, reused across all N-tiles in [n0, n1) */
			for (int kb = 0; kb < kb_cur; kb++) {
				int8_t *xp = x_pack[kb];
				for (int r = 0; r < 8; r++) {
					if (r < mb_cur) {
						const k3ai_block_q8_k_t *xb = x + (size_t)(m0 + r) * (size_t)nb + (b0 + kb);
						x_d[kb][r] = xb->d;
						for (int j = 0; j < 8; j++)
							x_bsum[kb][r][j] = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];
						for (int g = 0; g < 4; g++) {
							const int8_t *qs = xb->qs + g * 64;
							copy16_bytes(xp + (g * 4 + 0) * 128 + r * 16, qs + 0);
							copy16_bytes(xp + (g * 4 + 1) * 128 + r * 16, qs + 16);
							copy16_bytes(xp + (g * 4 + 2) * 128 + r * 16, qs + 32);
							copy16_bytes(xp + (g * 4 + 3) * 128 + r * 16, qs + 48);
						}
					} else {
						x_d[kb][r] = 0.0f;
						for (int j = 0; j < 8; j++) x_bsum[kb][r][j] = 0;
						for (int g = 0; g < 4; g++) {
							zero16_bytes(xp + (g * 4 + 0) * 128 + r * 16);
							zero16_bytes(xp + (g * 4 + 1) * 128 + r * 16);
							zero16_bytes(xp + (g * 4 + 2) * 128 + r * 16);
							zero16_bytes(xp + (g * 4 + 3) * 128 + r * 16);
						}
					}
				}
			}

			/* Sweep output rows in 16-row tiles */
			for (int nc = n0; nc < n1; nc += 16) {
				const int nb_cur = (nc + 16 <= n1) ? 16 : (n1 - nc);
				float acc[8][16];

				if (first_k) {
					for (int r = 0; r < 8; r++)
						for (int c = 0; c < 16; c++)
							acc[r][c] = 0.0f;
				} else {
					for (int r = 0; r < mb_cur; r++) {
						const float *yrow = y + (size_t)(m0 + r) * (size_t)out_dim + nc;
						for (int c = 0; c < nb_cur; c++)
							acc[r][c] = yrow[c];
					}
				}

				for (int kb = 0; kb < kb_cur; kb++) {
					const int b = b0 + kb;
					float dw[16], dmw[16];
					uint8_t mn[16][8];

					/* Pack 16 weight rows' qs & scales */
					for (int c = 0; c < 16; c++) {
						if (c < nb_cur) {
							const k3ai_block_q4_k_t *bw = w + (size_t)(nc + c) * (size_t)nb + b;
							if (kb + 1 < kb_cur)
								k3ai_prefetch_r(bw + 1);
							dw[c] = k3ai_fp16_to_fp32(bw->d);
							dmw[c] = k3ai_fp16_to_fp32(bw->dmin);
							uint8_t sc[8];
							qk_unpack_scales_mins_ime2(bw->scales, sc, mn[c]);

							int32_t *srep = (c < 8) ? sc0_rep : sc1_rep;
							int lc = c & 7;
							for (int j = 0; j < 8; j++) {
								int32_t sv = (int32_t)sc[j];
								int32_t *dst = srep + j * 32 + lc;
								dst[0] = sv; dst[8] = sv; dst[16] = sv; dst[24] = sv;
							}

							uint8_t *wqs = (c < 8) ? w0_qs : w1_qs;
							for (int g = 0; g < 4; g++) {
								copy16_bytes(wqs + (g * 2 + 0) * 128 + lc * 16, bw->qs + g * 32);
								copy16_bytes(wqs + (g * 2 + 1) * 128 + lc * 16, bw->qs + g * 32 + 16);
							}
						} else {
							dw[c] = 0.0f; dmw[c] = 0.0f;
							for (int j = 0; j < 8; j++) mn[c][j] = 0;
							int32_t *srep = (c < 8) ? sc0_rep : sc1_rep;
							int lc = c & 7;
							for (int j = 0; j < 8; j++) {
								int32_t *dst = srep + j * 32 + lc;
								dst[0] = 0; dst[8] = 0; dst[16] = 0; dst[24] = 0;
							}
							uint8_t *wqs = (c < 8) ? w0_qs : w1_qs;
							for (int g = 0; g < 4; g++) {
								zero16_bytes(wqs + (g * 2 + 0) * 128 + lc * 16);
								zero16_bytes(wqs + (g * 2 + 1) * 128 + lc * 16);
							}
						}
					}

					q4k_ime2_8x16_superblock(x_pack[kb], w0_qs, w1_qs,
								 sc0_rep, sc1_rep, sumi0, sumi1);

					/* Bit-exact float epilogue */
					for (int r = 0; r < mb_cur; r++) {
						const float dx = x_d[kb][r];
						const int32_t *bs = x_bsum[kb][r];
						for (int c = 0; c < nb_cur; c++) {
							int32_t msum = 0;
							for (int j = 0; j < 8; j++)
								msum += (int32_t)mn[c][j] * bs[j];
							int32_t si = (c < 8) ? sumi0[r * 8 + c] : sumi1[r * 8 + (c - 8)];
							acc[r][c] += dx * (dw[c] * (float)si - dmw[c] * (float)msum);
						}
					}
				}

				for (int r = 0; r < mb_cur; r++) {
					float *yrow = y + (size_t)(m0 + r) * (size_t)out_dim + nc;
					for (int c = 0; c < nb_cur; c++)
						yrow[c] = acc[r][c];
				}
			}
		}
	}
}

/* ==================== 3. Q8_0 x Q8_0 Prefill GEMM (vmadot) ==================== */

#define IME2_Q8_0_KB 16 /* 16 blocks = 512 K elements: x_pack = 4KB in L1D */

static void q8_0_ime2_8x16_block(const int8_t *x_blk, /* [2][128] */
				 const int8_t *w0_blk, /* [2][128] */
				 const int8_t *w1_blk, /* [2][128] */
				 int32_t dot0[64],
				 int32_t dot1[64])
{
	__asm__ volatile(
		"vsetvli    t0, zero, e32, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vle8.v     v0, 0(%[xp])                   \n\t"
		"addi       t1, %[xp], 128                 \n\t"
		"vle8.v     v1, 0(t1)                      \n\t"
		"vle8.v     v2, 0(%[w0])                   \n\t"
		"addi       t1, %[w0], 128                 \n\t"
		"vle8.v     v3, 0(t1)                      \n\t"
		"vle8.v     v4, 0(%[w1])                   \n\t"
		"addi       t1, %[w1], 128                 \n\t"
		"vle8.v     v5, 0(t1)                      \n\t"
		K3_VMADOT_I8(16, 0, 2)
		K3_VMADOT_I8(16, 1, 3)
		K3_VMADOT_I8(18, 0, 4)
		K3_VMADOT_I8(18, 1, 5)
		"vsetvli    t0, zero, e32, m2, ta, ma      \n\t"
		"vse32.v    v16, 0(%[o0])                  \n\t"
		"vse32.v    v18, 0(%[o1])                  \n\t"
		:
		: [xp] "r"(x_blk), [w0] "r"(w0_blk), [w1] "r"(w1_blk),
		  [o0] "r"(dot0), [o1] "r"(dot1)
		: "t0", "t1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5",
		  "v16", "v17", "v18", "v19"
	);
}

void k3ai_q8_0_gemm_q8_0_ime2_range(const k3ai_block_q8_0_t *w,
				    const k3ai_block_q8_0_t *x,
				    float *y, int batch, int out_dim, int nb,
				    int n0, int n1)
{
	int8_t  x_pack[IME2_Q8_0_KB][2 * 128] __attribute__((aligned(64)));
	float   x_d[IME2_Q8_0_KB][8];
	int8_t  w0_blk[2 * 128] __attribute__((aligned(64)));
	int8_t  w1_blk[2 * 128] __attribute__((aligned(64)));
	int32_t dot0[64] __attribute__((aligned(64)));
	int32_t dot1[64] __attribute__((aligned(64)));

	for (int m0 = 0; m0 < batch; m0 += 8) {
		const int mb_cur = (m0 + 8 <= batch) ? 8 : (batch - m0);

		for (int b0 = 0; b0 < nb; b0 += IME2_Q8_0_KB) {
			const int kb_cur = (b0 + IME2_Q8_0_KB <= nb) ? IME2_Q8_0_KB : (nb - b0);
			const int first_k = (b0 == 0);

			for (int kb = 0; kb < kb_cur; kb++) {
				int8_t *xp = x_pack[kb];
				for (int r = 0; r < 8; r++) {
					if (r < mb_cur) {
						const k3ai_block_q8_0_t *xb = x + (size_t)(m0 + r) * (size_t)nb + (b0 + kb);
						x_d[kb][r] = k3ai_fp16_to_fp32(xb->d);
						copy16_bytes(xp + 0   + r * 16, xb->qs);
						copy16_bytes(xp + 128 + r * 16, xb->qs + 16);
					} else {
						x_d[kb][r] = 0.0f;
						zero16_bytes(xp + 0   + r * 16);
						zero16_bytes(xp + 128 + r * 16);
					}
				}
			}

			for (int nc = n0; nc < n1; nc += 16) {
				const int nb_cur = (nc + 16 <= n1) ? 16 : (n1 - nc);
				float acc[8][16];

				if (first_k) {
					for (int r = 0; r < 8; r++)
						for (int c = 0; c < 16; c++)
							acc[r][c] = 0.0f;
				} else {
					for (int r = 0; r < mb_cur; r++) {
						const float *yrow = y + (size_t)(m0 + r) * (size_t)out_dim + nc;
						for (int c = 0; c < nb_cur; c++)
							acc[r][c] = yrow[c];
					}
				}

				for (int kb = 0; kb < kb_cur; kb++) {
					const int b = b0 + kb;
					float dw[16];
					for (int c = 0; c < 16; c++) {
						int8_t *wblk = (c < 8) ? w0_blk : w1_blk;
						int lc = c & 7;
						if (c < nb_cur) {
							const k3ai_block_q8_0_t *bw = w + (size_t)(nc + c) * (size_t)nb + b;
							dw[c] = k3ai_fp16_to_fp32(bw->d);
							copy16_bytes(wblk + 0   + lc * 16, bw->qs);
							copy16_bytes(wblk + 128 + lc * 16, bw->qs + 16);
						} else {
							dw[c] = 0.0f;
							zero16_bytes(wblk + 0   + lc * 16);
							zero16_bytes(wblk + 128 + lc * 16);
						}
					}

					q8_0_ime2_8x16_block(x_pack[kb], w0_blk, w1_blk, dot0, dot1);

					for (int r = 0; r < mb_cur; r++) {
						const float dx = x_d[kb][r];
						for (int c = 0; c < nb_cur; c++) {
							int32_t d = (c < 8) ? dot0[r * 8 + c] : dot1[r * 8 + (c - 8)];
							acc[r][c] += (dx * dw[c]) * (float)d;
						}
					}
				}

				for (int r = 0; r < mb_cur; r++) {
					float *yrow = y + (size_t)(m0 + r) * (size_t)out_dim + nc;
					for (int c = 0; c < nb_cur; c++)
						yrow[c] = acc[r][c];
				}
			}
		}
	}
}
#endif /* __riscv_vector */

/* ==================== 4. Pre-Packed FP16 x FP16 -> FP32 (vfwmadot + vpack) ==================== */

size_t k3ai_gemm_f16_pack_b_bytes(int n, int k)
{
	if (n <= 0 || k <= 0)
		return 0;
	size_t n_tiles = (size_t)((n + 31) / 32);
	size_t k_tiles = (size_t)((k + 7) / 8);
	return n_tiles * k_tiles * 256u * sizeof(uint16_t);
}

void k3ai_gemm_f16_pack_b(const uint16_t *b_f16, uint16_t *b_packed, int n, int k)
{
	if (!b_f16 || !b_packed || n <= 0 || k <= 0)
		return;
	const int n_tiles = (n + 31) / 32;
	const int k_tiles = (k + 7) / 8;

	for (int t = 0; t < n_tiles; t++) {
		const int nc = t * 32;
		uint16_t *strip_dst = b_packed + (size_t)t * (size_t)k_tiles * 256u;
		for (int kt = 0; kt < k_tiles; kt++) {
			const int kk = kt * 8;
			const int kl = (kk + 8 <= k) ? 8 : (k - kk);
			uint16_t *bdst = strip_dst + (size_t)kt * 256u;
			for (int sub = 0; sub < 4; sub++) {
				uint16_t *tile = bdst + (size_t)sub * 64u;
				const int col0 = nc + sub * 8;
				const int cols = (col0 < n) ? ((col0 + 8 <= n) ? 8 : (n - col0)) : 0;
				if (cols == 8 && kl == 8) {
					for (int j = 0; j < 8; j++) {
						const uint16_t *bp = b_f16 + (size_t)(kk + j) * (size_t)n + col0;
						tile[0 * 8 + j] = bp[0]; tile[1 * 8 + j] = bp[1];
						tile[2 * 8 + j] = bp[2]; tile[3 * 8 + j] = bp[3];
						tile[4 * 8 + j] = bp[4]; tile[5 * 8 + j] = bp[5];
						tile[6 * 8 + j] = bp[6]; tile[7 * 8 + j] = bp[7];
					}
				} else {
					for (int i = 0; i < 64; i++) tile[i] = 0;
					for (int j = 0; j < kl; j++) {
						const uint16_t *bp = b_f16 + (size_t)(kk + j) * (size_t)n + col0;
						for (int col = 0; col < cols; col++)
							tile[col * 8 + j] = bp[col];
					}
				}
			}
		}
	}
}

#ifdef __riscv_vector
/*
 * Peak-TFLOPS 16x32 FP16 IME2 microkernel with vpack.vv 2-level vector store:
 *   - Runs the entire K dimension in v16..v31 with ZERO B-transpose overhead.
 *   - Unpacks 8 x (8x8) tiles into 16 contiguous 32-float rows via 16 x vpack.vv.
 *   - Stores directly to C[mc..mc+mb_cur-1, nc..nc+nb_cur-1] via vse32.v!
 */
static void gemm_f16_16x32_vfwmadot_vpack_store(const uint16_t *a_pack,
						const uint16_t *b_pack,
						float *c_dst,
						size_t c_stride_bytes,
						int kt_cnt,
						int mb_cur,
						int nb_cur,
						int do_acc)
{
	const uint16_t *ap = a_pack;
	const uint16_t *bp = b_pack;
	int kt = kt_cnt;

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"

		"li         t2, 2                          \n\t"
		"blt        %[kt], t2, 2f                  \n\t"

		"1:                                        \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v1,  0(t1)                     \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"addi       %[ap], %[ap], 256              \n\t"
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 0, 8)
		"vle16.v    v2,  0(%[ap])                  \n\t"
		K3_VFWMADOT(24, 1, 8)
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v3,  0(t1)                     \n\t"
		K3_VFWMADOT(18, 0, 9)
		"vle16.v    v12, 0(%[bp])                  \n\t"
		K3_VFWMADOT(26, 1, 9)
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v13, 0(t1)                     \n\t"
		K3_VFWMADOT(20, 0, 10)
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v14, 0(t1)                     \n\t"
		K3_VFWMADOT(28, 1, 10)
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v15, 0(t1)                     \n\t"
		K3_VFWMADOT(22, 0, 11)
		"addi       %[ap], %[ap], 256              \n\t"
		K3_VFWMADOT(30, 1, 11)
		"addi       %[bp], %[bp], 512              \n\t"

		K3_VFWMADOT(16, 2, 12)
		K3_VFWMADOT(24, 3, 12)
		K3_VFWMADOT(18, 2, 13)
		K3_VFWMADOT(26, 3, 13)
		K3_VFWMADOT(20, 2, 14)
		K3_VFWMADOT(28, 3, 14)
		K3_VFWMADOT(22, 2, 15)
		K3_VFWMADOT(30, 3, 15)

		"addi       %[kt], %[kt], -2               \n\t"
		"bge        %[kt], t2, 1b                  \n\t"

		"2:                                        \n\t"
		"blez       %[kt], 3f                      \n\t"
		"vle16.v    v0,  0(%[ap])                  \n\t"
		"addi       t1,  %[ap], 128                \n\t"
		"vle16.v    v1,  0(t1)                     \n\t"
		"vle16.v    v8,  0(%[bp])                  \n\t"
		"addi       t1,  %[bp], 128                \n\t"
		"vle16.v    v9,  0(t1)                     \n\t"
		"addi       t1,  %[bp], 256                \n\t"
		"vle16.v    v10, 0(t1)                     \n\t"
		"addi       t1,  %[bp], 384                \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		K3_VFWMADOT(16, 0, 8)
		K3_VFWMADOT(24, 1, 8)
		K3_VFWMADOT(18, 0, 9)
		K3_VFWMADOT(26, 1, 9)
		K3_VFWMADOT(20, 0, 10)
		K3_VFWMADOT(28, 1, 10)
		K3_VFWMADOT(22, 0, 11)
		K3_VFWMADOT(30, 1, 11)

		"3:                                        \n\t"
		/* 2-level vpack.vv butterfly -> v16..v31 = 16 contiguous 32-float rows */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(4,  17, 19, 2)
		K3_VPACK(6,  21, 23, 2)
		K3_VPACK(8,  24, 26, 2)
		K3_VPACK(10, 28, 30, 2)
		K3_VPACK(12, 25, 27, 2)
		K3_VPACK(14, 29, 31, 2)

		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)
		K3_VPACK(20, 4,  6,  3)
		K3_VPACK(22, 5,  7,  3)
		K3_VPACK(24, 8,  10, 3)
		K3_VPACK(26, 9,  11, 3)
		K3_VPACK(28, 12, 14, 3)
		K3_VPACK(30, 13, 15, 3)

		/* Store (or accumulate) up to 16 rows directly into C */
		"vsetvli    t0, %[nb], e32, m1, ta, ma     \n\t"
		"mv         t1, %[cp]                      \n\t"
		"mv         t2, %[mb]                      \n\t"
		"bnez       %[acc], 5f                     \n\t"

		/* Overwrite path */
		#define F16_VPACK_STORE_ROW(VR) \
			"vse32.v    " VR ", 0(t1)          \n\t" \
			"addi       t2, t2, -1             \n\t" \
			"blez       t2, 6f                 \n\t" \
			"add        t1, t1, %[cs]          \n\t"

		F16_VPACK_STORE_ROW("v16") F16_VPACK_STORE_ROW("v17")
		F16_VPACK_STORE_ROW("v18") F16_VPACK_STORE_ROW("v19")
		F16_VPACK_STORE_ROW("v20") F16_VPACK_STORE_ROW("v21")
		F16_VPACK_STORE_ROW("v22") F16_VPACK_STORE_ROW("v23")
		F16_VPACK_STORE_ROW("v24") F16_VPACK_STORE_ROW("v25")
		F16_VPACK_STORE_ROW("v26") F16_VPACK_STORE_ROW("v27")
		F16_VPACK_STORE_ROW("v28") F16_VPACK_STORE_ROW("v29")
		F16_VPACK_STORE_ROW("v30")
		"vse32.v    v31, 0(t1)                     \n\t"
		"j          6f                             \n\t"
		#undef F16_VPACK_STORE_ROW

		/* Accumulate path */
		"5:                                        \n\t"
		#define F16_VPACK_ACC_ROW(VR) \
			"vle32.v    v0, 0(t1)              \n\t" \
			"vfadd.vv   " VR ", " VR ", v0     \n\t" \
			"vse32.v    " VR ", 0(t1)          \n\t" \
			"addi       t2, t2, -1             \n\t" \
			"blez       t2, 6f                 \n\t" \
			"add        t1, t1, %[cs]          \n\t"

		F16_VPACK_ACC_ROW("v16") F16_VPACK_ACC_ROW("v17")
		F16_VPACK_ACC_ROW("v18") F16_VPACK_ACC_ROW("v19")
		F16_VPACK_ACC_ROW("v20") F16_VPACK_ACC_ROW("v21")
		F16_VPACK_ACC_ROW("v22") F16_VPACK_ACC_ROW("v23")
		F16_VPACK_ACC_ROW("v24") F16_VPACK_ACC_ROW("v25")
		F16_VPACK_ACC_ROW("v26") F16_VPACK_ACC_ROW("v27")
		F16_VPACK_ACC_ROW("v28") F16_VPACK_ACC_ROW("v29")
		F16_VPACK_ACC_ROW("v30")
		"vle32.v    v0, 0(t1)                      \n\t"
		"vfadd.vv   v31, v31, v0                   \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		#undef F16_VPACK_ACC_ROW

		"6:                                        \n\t"
		: [ap] "+r"(ap), [bp] "+r"(bp), [kt] "+r"(kt)
		: [cp] "r"(c_dst), [cs] "r"(c_stride_bytes),
		  [mb] "r"(mb_cur), [nb] "r"(nb_cur), [acc] "r"(do_acc)
		: "t0", "t1", "t2", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}
#endif

static void gemm_f16_packed_worker(void *arg, int t0, int t1)
{
	const gemm_f16_ctx_t *c = (const gemm_f16_ctx_t *)arg;
	const int M = c->m, N = c->n, K = c->k;
	const int k_tiles = (K + 7) / 8;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
		uint16_t a_pack[(IME2_F16_KC / 8) * 2 * 64] __attribute__((aligned(64)));
		const size_t c_stride_bytes = (size_t)N * sizeof(float);

		for (int mc = 0; mc < M; mc += 16) {
			const int mb_cur = (mc + 16 <= M) ? 16 : (M - mc);
			for (int k0 = 0; k0 < K; k0 += IME2_F16_KC) {
				const int kc_cur = (k0 + IME2_F16_KC <= K) ? IME2_F16_KC : (K - k0);
				const int kt_cnt = (kc_cur + 7) / 8;
				const int kt0 = k0 / 8;
				const int do_acc = (k0 > 0) || c->accumulate;

				/* Pack A[mc..mc+mb_cur, k0..k0+kc_cur] ONCE, reuse across all N-strips! */
				for (int kt = 0; kt < kt_cnt; kt++) {
					const int kk = k0 + kt * 8;
					const int kl = (kk + 8 <= K) ? 8 : (K - kk);
					uint16_t *adst = a_pack + (size_t)kt * 128u;
					if (mb_cur == 16 && kl == 8) {
						for (int r = 0; r < 16; r++)
							copy16_bytes(adst + r * 8, c->a + (size_t)(mc + r) * (size_t)K + kk);
					} else {
						for (int r = 0; r < 16; r++) {
							uint16_t *dst = adst + r * 8;
							if (r < mb_cur) {
								const uint16_t *ap = c->a + (size_t)(mc + r) * (size_t)K + kk;
								for (int j = 0; j < kl; j++) dst[j] = ap[j];
								for (int j = kl; j < 8; j++) dst[j] = 0;
							} else {
								zero16_bytes(dst);
							}
						}
					}
				}

				for (int t = t0; t < t1; t++) {
					const int nc = t * 32;
					const int nb_cur = (nc + 32 <= N) ? 32 : (N - nc);
					const uint16_t *bp = c->b + ((size_t)t * (size_t)k_tiles + (size_t)kt0) * 256u;
					float *cdst = c->c + (size_t)mc * (size_t)N + nc;
					gemm_f16_16x32_vfwmadot_vpack_store(
						a_pack, bp, cdst, c_stride_bytes,
						kt_cnt, mb_cur, nb_cur, do_acc);
				}
			}
		}
		return;
	}
#endif

	/* Portable fallback reading pre-packed B tiles (for QEMU / X100 verification) */
	for (int t = t0; t < t1; t++) {
		const int nc = t * 32;
		const int nb_cur = (nc + 32 <= N) ? 32 : (N - nc);
		const uint16_t *bstrip = c->b + (size_t)t * (size_t)k_tiles * 256u;
		for (int m = 0; m < M; m++) {
			float *crow = c->c + (size_t)m * (size_t)N + nc;
			for (int col = 0; col < nb_cur; col++) {
				float acc = c->accumulate ? crow[col] : 0.0f;
				int sub = col / 8, lc = col & 7;
				for (int kt = 0; kt < k_tiles; kt++) {
					const uint16_t *btile = bstrip + (size_t)kt * 256u + (size_t)sub * 64u + (size_t)lc * 8u;
					const int kk = kt * 8;
					const int kl = (kk + 8 <= K) ? 8 : (K - kk);
					const uint16_t *ap = c->a + (size_t)m * (size_t)K + kk;
					for (int j = 0; j < kl; j++)
						acc += k3ai_fp16_to_fp32(ap[j]) * k3ai_fp16_to_fp32(btile[j]);
				}
				crow[col] = acc;
			}
		}
	}
}

void k3ai_gemm_f16_packed(const uint16_t *a_f16, const uint16_t *b_packed, float *c,
			  int m, int n, int k, int accumulate)
{
	if (m <= 0 || n <= 0 || k <= 0)
		return;
	int n_tiles = (n + 31) / 32;
	gemm_f16_ctx_t ctx = { a_f16, b_packed, c, m, n, k, accumulate };
	k3ai_parallel_for(n_tiles, 1, gemm_f16_packed_worker, &ctx);
}

/* ==================== 5. llama.cpp Q4_K Offline 32x32 Repack + i4 IME2 (M1 & M4) ==================== */

_Static_assert(sizeof(k3ai_q4k_ime2_tile_t) == 640, "Q4_K IME2 tile must be 640 bytes");
_Static_assert(sizeof(k3ai_block_q8_k_t) == 292, "Q8_K block must be 292 bytes");

size_t k3ai_q4k_repack_ime2_bytes(int m, int k)
{
	if (m <= 0 || k <= 0)
		return 0;
	size_t n_strips = (size_t)((m + 31) / 32);
	size_t k_subblks = (size_t)(k / 32);
	return n_strips * k_subblks * sizeof(k3ai_q4k_ime2_tile_t);
}

typedef struct {
	const k3ai_block_q4_k_t *src;
	k3ai_q4k_ime2_tile_t    *dst;
	int                      m;
	int                      nb;
	int                      k_subblks;
} q4k_repack_ctx_t;

static void q4k_repack_worker(void *arg, int s0, int s1)
{
	const q4k_repack_ctx_t *c = (const q4k_repack_ctx_t *)arg;
	const k3ai_block_q4_k_t *src = c->src;
	k3ai_q4k_ime2_tile_t *dst = c->dst;
	const int m = c->m, nb = c->nb, k_subblks = c->k_subblks;

	for (int strip = s0; strip < s1; strip++) {
		k3ai_q4k_ime2_tile_t *strip_tiles = dst + (size_t)strip * (size_t)k_subblks;
		for (int b = 0; b < nb; b++) {
			for (int col = 0; col < 32; col++) {
				const int row = strip * 32 + col;
				const int grp = col / 8;
				const int lrow = col & 7;
				if (row < m) {
					const k3ai_block_q4_k_t *bk = src + (size_t)row * (size_t)nb + b;
					float d = k3ai_fp16_to_fp32(bk->d);
					float dm = k3ai_fp16_to_fp32(bk->dmin);
					uint8_t sc[8], mn[8];
					qk_unpack_scales_mins_ime2(bk->scales, sc, mn);

					for (int j = 0; j < 8; j++) {
						k3ai_q4k_ime2_tile_t *tile = strip_tiles + b * 8 + j;
						tile->d[col] = k3ai_fp32_to_fp16(d * (float)sc[j]);
						tile->m[col] = k3ai_fp32_to_fp16(dm * (float)mn[j]);
						const uint8_t *qsrc = bk->qs + (j / 2) * 32;
						uint8_t *qdst = tile->qs[grp] + lrow * 16;
						if ((j & 1) == 0) {
							for (int bi = 0; bi < 16; bi++) {
								uint8_t q0 = qsrc[2 * bi] & 0x0Fu;
								uint8_t q1 = qsrc[2 * bi + 1] & 0x0Fu;
								qdst[bi] = (uint8_t)(q0 | (q1 << 4));
							}
						} else {
							for (int bi = 0; bi < 16; bi++) {
								uint8_t q0 = qsrc[2 * bi] >> 4;
								uint8_t q1 = qsrc[2 * bi + 1] >> 4;
								qdst[bi] = (uint8_t)(q0 | (q1 << 4));
							}
						}
					}
				} else {
					for (int j = 0; j < 8; j++) {
						k3ai_q4k_ime2_tile_t *tile = strip_tiles + b * 8 + j;
						tile->d[col] = 0;
						tile->m[col] = 0;
						zero16_bytes(tile->qs[grp] + lrow * 16);
					}
				}
			}
		}
	}
}

void k3ai_q4k_repack_ime2(const void *w_q4k, void *w_repacked, int m, int k)
{
	if (!w_q4k || !w_repacked || m <= 0 || k <= 0)
		return;
	const int nb = k / K3AI_QK_K;
	const int n_strips = (m + 31) / 32;
	q4k_repack_ctx_t ctx = {
		(const k3ai_block_q4_k_t *)w_q4k,
		(k3ai_q4k_ime2_tile_t *)w_repacked,
		m, nb, nb * 8
	};
	k3ai_parallel_for(n_strips, 1, q4k_repack_worker, &ctx);
}

typedef struct {
	const uint8_t        *src;
	k3ai_q4k_ime2_tile_t *dst;
	int                   m;
	int                   k_subblks; /* k / 32 */
	int                   is_q4_1;
} q4_01_repack_ctx_t;

static void q4_01_repack_worker(void *arg, int s0, int s1)
{
	const q4_01_repack_ctx_t *c = (const q4_01_repack_ctx_t *)arg;
	const size_t blk_sz = c->is_q4_1 ? sizeof(k3ai_block_q4_1_t) : sizeof(k3ai_block_q4_0_t);
	const int m = c->m, k_subblks = c->k_subblks;

	for (int strip = s0; strip < s1; strip++) {
		k3ai_q4k_ime2_tile_t *strip_tiles = c->dst + (size_t)strip * (size_t)k_subblks;
		for (int kb = 0; kb < k_subblks; kb++) {
			k3ai_q4k_ime2_tile_t *tile = strip_tiles + kb;
			for (int col = 0; col < 32; col++) {
				const int row = strip * 32 + col;
				const int grp = col / 8;
				const int lrow = col & 7;
				uint8_t *qdst = tile->qs[grp] + lrow * 16;
				if (row < m) {
					const uint8_t *bp = c->src + ((size_t)row * (size_t)k_subblks + (size_t)kb) * blk_sz;
					const uint8_t *qs;
					if (c->is_q4_1) {
						const k3ai_block_q4_1_t *bk = (const k3ai_block_q4_1_t *)bp;
						tile->d[col] = bk->d;
						/* Q4_1: d*q + m == d*q - (-m); flip FP16 sign bit */
						tile->m[col] = (uint16_t)(bk->m ^ 0x8000u);
						qs = bk->qs;
					} else {
						const k3ai_block_q4_0_t *bk = (const k3ai_block_q4_0_t *)bp;
						tile->d[col] = bk->d;
						/* Q4_0: d*(q - 8) == d*q - (8*d) */
						tile->m[col] = k3ai_fp32_to_fp16(8.0f * k3ai_fp16_to_fp32(bk->d));
						qs = bk->qs;
					}
					/* Q4_0/Q4_1 layout: qs[0..15] lo=k[0..15], hi=k[16..31].
					 * IME2 tile layout: qdst[bi] lo=k[2*bi], hi=k[2*bi+1]. */
					for (int bi = 0; bi < 8; bi++) {
						uint8_t q0 = qs[2 * bi]     & 0x0Fu;
						uint8_t q1 = qs[2 * bi + 1] & 0x0Fu;
						qdst[bi] = (uint8_t)(q0 | (q1 << 4));
					}
					for (int bi = 0; bi < 8; bi++) {
						uint8_t q0 = qs[2 * bi]     >> 4;
						uint8_t q1 = qs[2 * bi + 1] >> 4;
						qdst[8 + bi] = (uint8_t)(q0 | (q1 << 4));
					}
				} else {
					tile->d[col] = 0;
					tile->m[col] = 0;
					zero16_bytes(qdst);
				}
			}
		}
	}
}

typedef struct {
	const k3ai_block_q4_0_t *src;
	k3ai_q4_0_ime2_tile_t   *dst;
	int                      m;
	int                      k_subblks;
} q4_0_repack576_ctx_t;

static void q4_0_repack576_worker(void *arg, int s0, int s1)
{
	const q4_0_repack576_ctx_t *c = (const q4_0_repack576_ctx_t *)arg;
	const int m = c->m, k_subblks = c->k_subblks;

	for (int strip = s0; strip < s1; strip++) {
		k3ai_q4_0_ime2_tile_t *strip_tiles = c->dst + (size_t)strip * (size_t)k_subblks;
		for (int kb = 0; kb < k_subblks; kb++) {
			k3ai_q4_0_ime2_tile_t *tile = strip_tiles + kb;
			for (int col = 0; col < 32; col++) {
				const int row = strip * 32 + col;
				const int grp = col / 8;
				const int lrow = col & 7;
				uint8_t *qdst = tile->qs[grp] + lrow * 16;
				if (row < m) {
					const k3ai_block_q4_0_t *bk = c->src + (size_t)row * (size_t)k_subblks + (size_t)kb;
					tile->d[col] = bk->d;
					const uint8_t *qs = bk->qs;
					/* Store signed int4 (q - 8 == q ^ 8) so Q4_0 needs ZERO xsum correction! */
					for (int bi = 0; bi < 8; bi++) {
						uint8_t q0 = (qs[2 * bi]     & 0x0Fu) ^ 8u;
						uint8_t q1 = (qs[2 * bi + 1] & 0x0Fu) ^ 8u;
						qdst[bi] = (uint8_t)(q0 | (q1 << 4));
					}
					for (int bi = 0; bi < 8; bi++) {
						uint8_t q0 = (qs[2 * bi]     >> 4) ^ 8u;
						uint8_t q1 = (qs[2 * bi + 1] >> 4) ^ 8u;
						qdst[8 + bi] = (uint8_t)(q0 | (q1 << 4));
					}
				} else {
					tile->d[col] = 0;
					zero16_bytes(qdst);
				}
			}
		}
	}
}

size_t k3ai_q4_0_repack_ime2_bytes(int m, int k)
{
	if (m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	size_t n_strips = (size_t)((m + 31) / 32);
	size_t k_subblks = (size_t)(k / 32);
	return n_strips * k_subblks * sizeof(k3ai_q4_0_ime2_tile_t);
}

void k3ai_q4_0_repack_ime2(const void *w_q4_0, void *w_repacked, int m, int k)
{
	if (!w_q4_0 || !w_repacked || m <= 0 || k <= 0)
		return;
	const int n_strips = (m + 31) / 32;
	q4_0_repack576_ctx_t ctx = {
		(const k3ai_block_q4_0_t *)w_q4_0, (k3ai_q4_0_ime2_tile_t *)w_repacked,
		m, k / K3AI_QK4_0
	};
	k3ai_parallel_for(n_strips, 1, q4_0_repack576_worker, &ctx);
}

void k3ai_q4_1_repack_ime2(const void *w_q4_1, void *w_repacked, int m, int k)
{
	if (!w_q4_1 || !w_repacked || m <= 0 || k <= 0)
		return;
	const int n_strips = (m + 31) / 32;
	q4_01_repack_ctx_t ctx = {
		(const uint8_t *)w_q4_1, (k3ai_q4k_ime2_tile_t *)w_repacked,
		m, k / K3AI_QK4_0, 1
	};
	k3ai_parallel_for(n_strips, 1, q4_01_repack_worker, &ctx);
}

typedef struct {
	const k3ai_q4k_ime2_tile_t *tiles;
	const k3ai_block_q8_k_t    *x;
	float                      *y;
	int                         m;
	int                         nb;
} q4k_repacked_m1_ctx_t;

#ifdef __riscv_vector
/*
 * SpacemiT A100 Decode (M=1) Q4_K x Q8_K via native i4 IME2 (llama.cpp design):
 *   - ZERO scalar unpack, ZERO vredsum.vs, ZERO vmv.x.s across all K!
 *   - 1x vl4r.v (512B weights) + 4x vmadotsu i4 + 4x vmadotu i4 + 3x vpack.vv
 *     computes 32 output rows x 32 K (=1,024 weights) per inner iteration.
 *   - Pure vector FP32 accumulator stays in v2 until final 1x vse32.v!
 */
static void q4k_repacked_m1_strip_ime2(const k3ai_q4k_ime2_tile_t *strip_tiles,
				       const k3ai_block_q8_k_t *x_q8k,
				       float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		/* Load Q8_K superblock scale d (offset 0), qs ptr (+4), bsums ptr (+260) */
		"flw        f0, 0(%[px])                   \n\t"
		"addi       t3, %[px], 4                   \n\t"
		"addi       t4, %[px], 260                 \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		/* Load 512B weights (32x32 i4) via vl4r.v, 64B d + 64B m, 32B x */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v1, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 640              \n\t"

		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t"
		"vle8.v     v3, 0(t3)                      \n\t"
		"addi       t3, t3, 32                     \n\t"

		/* Compute scalar float x_sum = (float)(bsums[2j] + bsums[2j+1]) */
		"lh         t1, 0(t4)                      \n\t"
		"lh         t2, 2(t4)                      \n\t"
		"add        t1, t1, t2                     \n\t"
		"fcvt.s.w   f1, t1                         \n\t"
		"addi       t4, t4, 4                      \n\t"

		/* Split int8 activation x into lo4 (v8) and hi4 (v10) via vnpack4.vv */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vsrl.vi    v24, v3, 4                     \n\t"
		K3_VNPACK4(8,  3,  3,  3)
		K3_VNPACK4(10, 24, 24, 3)

		/* Native i4 K=32 IME2: dot = (hi4 * w)<<4 + lo4 * w for 32 output rows */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOTSU_I4(16, 10, 4)
		K3_VMADOTSU_I4(18, 10, 5)
		K3_VMADOTSU_I4(20, 10, 6)
		K3_VMADOTSU_I4(22, 10, 7)
		"vsll.vi    v16, v16, 4                    \n\t"
		"vsll.vi    v18, v18, 4                    \n\t"
		"vsll.vi    v20, v20, 4                    \n\t"
		"vsll.vi    v22, v22, 4                    \n\t"
		K3_VMADOTU_I4(16, 8, 4)
		K3_VMADOTU_I4(18, 8, 5)
		K3_VMADOTU_I4(20, 8, 6)
		K3_VMADOTU_I4(22, 8, 7)

		/* Pack 4 x 8 int32 results -> single 32-lane e32m1 vector v16 */
		K3_VPACK(24, 16, 18, 2)
		K3_VPACK(26, 20, 22, 2)
		K3_VPACK(16, 24, 26, 3)

		/* Pure vector FP32 epilogue: acc += x_d * (d * dot - x_sum * m) */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vfwcvt.f.f.v v25, v1                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v26, v16                     \n\t"
		"vfmul.vv     v26, v26, v24                \n\t"
		"vfnmsac.vf   v26, f1, v25                 \n\t"
		"vfmacc.vf    v2,  f0, v26                 \n\t"

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		/* Single vector store of up to 32 output floats */
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid)
		: "t0", "t1", "t2", "t3", "t4", "t5", "f0", "f1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27"
	);
}
#endif

static void q4k_repacked_m1_strip_ref(const k3ai_q4k_ime2_tile_t *strip_tiles,
				      const k3ai_block_q8_k_t *x_q8k,
				      float *y_dst, int nb, int n_valid)
{
	float acc[32];
	for (int c = 0; c < n_valid; c++) acc[c] = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q8_k_t *xb = x_q8k + b;
		const float dx = xb->d;
		for (int j = 0; j < 8; j++) {
			const k3ai_q4k_ime2_tile_t *tile = strip_tiles + b * 8 + j;
			const int8_t *xq = xb->qs + j * 32;
			const float xsum = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
			for (int c = 0; c < n_valid; c++) {
				const uint8_t *qp = tile->qs[c / 8] + (c & 7) * 16;
				int32_t dot = 0;
				for (int bi = 0; bi < 16; bi++) {
					dot += (int32_t)(qp[bi] & 0x0Fu) * (int32_t)xq[2 * bi]
					     + (int32_t)(qp[bi] >> 4)    * (int32_t)xq[2 * bi + 1];
				}
				acc[c] += dx * (k3ai_fp16_to_fp32(tile->d[c]) * (float)dot
					      - k3ai_fp16_to_fp32(tile->m[c]) * xsum);
			}
		}
	}
	for (int c = 0; c < n_valid; c++) y_dst[c] = acc[c];
}

static void q4k_repacked_m1_worker(void *arg, int s0, int s1)
{
	const q4k_repacked_m1_ctx_t *c = (const q4k_repacked_m1_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		const int nv = (row0 + 32 <= c->m) ? 32 : (c->m - row0);
		const k3ai_q4k_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
#ifdef __riscv_vector
		if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
			q4k_repacked_m1_strip_ime2(st, c->x, c->y + row0, c->nb, nv);
			continue;
		}
#endif
		q4k_repacked_m1_strip_ref(st, c->x, c->y + row0, c->nb, nv);
	}
}

void k3ai_q4k_gemv_repacked_ime2(const void *w_repacked,
				 const k3ai_block_q8_k_t *x_q8k,
				 float *y, int m, int k)
{
	if (!w_repacked || !x_q8k || !y || m <= 0 || k <= 0)
		return;
	int n_strips = (m + 31) / 32;
	q4k_repacked_m1_ctx_t ctx = {
		(const k3ai_q4k_ime2_tile_t *)w_repacked, x_q8k, y, m, k / K3AI_QK_K
	};
	k3ai_parallel_for(n_strips, 1, q4k_repacked_m1_worker, &ctx);
}

/* ---- Prefill (M=4) Repacked Q4_K x Q8_K via native i4 IME2 ---- */

typedef struct __attribute__((aligned(64))) {
	float  d[4];
	float  xsum[4];
	uint8_t pad[32];
	int8_t qs[4][32]; /* 128B at offset 64 (cache-line aligned) */
} q4k_a4_step_t;          /* 192 bytes */

typedef struct {
	const k3ai_q4k_ime2_tile_t *tiles;
	const k3ai_block_q8_k_t    *x;
	float                      *y;
	int                         batch;
	int                         out_dim;
	int                         nb;
} q4k_repacked_m4_ctx_t;

#ifdef __riscv_vector
#define IME2_REPACK_M4_KB 32 /* 32 sub-blocks (4 superblocks = 1024 K): 6 KB in L1D */

static void q4k_repacked_m4_strip_ime2(const k3ai_q4k_ime2_tile_t *strip_tiles,
				       const q4k_a4_step_t *a4,
				       float *y0, float *y1, float *y2, float *y3,
				       int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a4;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"vle32.v    v28, 0(%[y0])                  \n\t"
		"vle32.v    v29, 0(%[y1])                  \n\t"
		"vle32.v    v30, 0(%[y2])                  \n\t"
		"vle32.v    v31, 0(%[y3])                  \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vmv.v.i    v28, 0                         \n\t"
		"vmv.v.i    v29, 0                         \n\t"
		"vmv.v.i    v30, 0                         \n\t"
		"vmv.v.i    v31, 0                         \n\t"

		"1:                                        \n\t"
		"prefetch.r 1280(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1536(%[pb])                    \n\t"
		"prefetch.r 1664(%[pb])                    \n\t"

		/* Load 4 tokens' x_d (f0..f3) & xsum (f4..f7) */
		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"

		/* Load 128B of 4 tokens x 32 int8 into v0, 512B weights into v4..v7 */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v0, 0(t1)                      \n\t"
		"addi       %[pa], %[pa], 192              \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		/* Load 32x FP16 d (v10) & m (v11), widen to FP32 in v14, v15 */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v10, 0(%[pb])                  \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"addi       %[pb], %[pb], 640              \n\t"
		"vfwcvt.f.f.v v14, v10                     \n\t"
		"vfwcvt.f.f.v v15, v11                     \n\t"

		/* Pack 4 tokens' lo4 -> v2 and hi4 -> v3 (llama.cpp production sequence) */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vsrl.vi    v1, v0, 4                      \n\t"
		K3_VNPACK4(12, 0, 1, 3)
		K3_VUPACK(2, 12, 12, 2)

		/* Native i4 K=32 IME2 for 4 tokens x 32 output rows = 8,192 OPS */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOTSU_I4(16, 3, 4)
		K3_VMADOTSU_I4(18, 3, 5)
		K3_VMADOTSU_I4(20, 3, 6)
		K3_VMADOTSU_I4(22, 3, 7)
		"vsll.vi    v16, v16, 4                    \n\t"
		"vsll.vi    v18, v18, 4                    \n\t"
		"vsll.vi    v20, v20, 4                    \n\t"
		"vsll.vi    v22, v22, 4                    \n\t"
		K3_VMADOTU_I4(16, 2, 4)
		K3_VMADOTU_I4(18, 2, 5)
		K3_VMADOTU_I4(20, 2, 6)
		K3_VMADOTU_I4(22, 2, 7)

		/* Unpack 4 tokens x 32 cols -> v16 (tok0), v17 (tok1), v18 (tok2), v19 (tok3) */
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)

		/* FP32 scale & min accumulation for all 4 tokens */
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vfcvt.f.x.v v17, v17                      \n\t"
		"vfcvt.f.x.v v18, v18                      \n\t"
		"vfcvt.f.x.v v19, v19                      \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfnmsac.vf  v16, f4,  v15                 \n\t"
		"vfnmsac.vf  v17, f5,  v15                 \n\t"
		"vfnmsac.vf  v18, f6,  v15                 \n\t"
		"vfnmsac.vf  v19, f7,  v15                 \n\t"
		"vfmacc.vf   v28, f0,  v16                 \n\t"
		"vfmacc.vf   v29, f1,  v17                 \n\t"
		"vfmacc.vf   v30, f2,  v18                 \n\t"
		"vfmacc.vf   v31, f3,  v19                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v28, 0(%[y0])                  \n\t"
		"vse32.v    v29, 0(%[y1])                  \n\t"
		"vse32.v    v30, 0(%[y2])                  \n\t"
		"vse32.v    v31, 0(%[y3])                  \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [y0] "r"(y0), [y1] "r"(y1), [y2] "r"(y2), [y3] "r"(y3),
		  [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v28", "v29", "v30", "v31"
	);
}
static inline void pack_x8_i4(const int8_t *xq, uint8_t *lo4_dst, uint8_t *hi4_dst)
{
	for (int bi = 0; bi < 16; bi++) {
		uint8_t a = (uint8_t)xq[2 * bi];
		uint8_t b = (uint8_t)xq[2 * bi + 1];
		lo4_dst[bi] = (uint8_t)((a & 0x0Fu) | ((b & 0x0Fu) << 4));
		hi4_dst[bi] = (uint8_t)((a >> 4) | (b & 0xF0u));
	}
}

typedef struct __attribute__((aligned(64))) {
	float   d[8];        /* offset   0: 32B */
	float   xsum[8];     /* offset  32: 32B */
	uint8_t lo4[8][16];  /* offset  64: 128B = 8 tokens x 32 lo4 nibbles */
	uint8_t hi4[8][16];  /* offset 192: 128B = 8 tokens x 32 hi4 signed nibbles */
} q4k_a8_step_t;             /* 320 bytes */

/* TRUE M=8 Q4_K/Q4_1 IME2 i4 microkernel (100% 8x8 hardware utilization: 16,384 OPS in 8 vmadots!) */
static void q4k_repacked_m8_true_ime2(const k3ai_q4k_ime2_tile_t *strip_tiles,
				      const q4k_a8_step_t *a8,
				      float *const y8[8],
				      int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a8;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vle32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vle32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vle32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vle32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vle32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vle32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vle32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vle32.v    v31, 0(t1)                     \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		"1:                                        \n\t"
		"prefetch.r 1280(%[pb])                    \n\t"
		"prefetch.r 1536(%[pb])                    \n\t"

		/* Load 128B lo4 (v2), 128B hi4 (v3), 512B weights (v4..v7), 64B d + 64B m -> v14, v15 */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v2, 0(t1)                      \n\t"
		"addi       t1, %[pa], 192                 \n\t"
		"vle8.v     v3, 0(t1)                      \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v10, 0(%[pb])                  \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"addi       %[pb], %[pb], 640              \n\t"
		"vfwcvt.f.f.v v14, v10                     \n\t"
		"vfwcvt.f.f.v v15, v11                     \n\t"

		/* TRUE 8x32x32 IME2 i4: 16,384 OPS in 8 instructions! */
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		K3_VMADOTSU_I4(16, 3, 4)
		K3_VMADOTSU_I4(18, 3, 5)
		K3_VMADOTSU_I4(20, 3, 6)
		K3_VMADOTSU_I4(22, 3, 7)
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vsll.vi    v16, v16, 4                    \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		K3_VMADOTU_I4(16, 2, 4)
		K3_VMADOTU_I4(18, 2, 5)
		K3_VMADOTU_I4(20, 2, 6)
		K3_VMADOTU_I4(22, 2, 7)

		/* Unpack all 8 tokens x 32 cols -> v16..v23 */
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(8,  17, 19, 2)
		K3_VPACK(10, 21, 23, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)
		K3_VPACK(20, 8,  10, 3)
		K3_VPACK(22, 9,  11, 3)

		/* Convert all 8 tokens int32 -> fp32 in ONE e32m8 instruction! */
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 32(%[pa])                  \n\t"
		"flw        f5, 36(%[pa])                  \n\t"
		"flw        f6, 40(%[pa])                  \n\t"
		"flw        f7, 44(%[pa])                  \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfnmsac.vf  v16, f4,  v15                 \n\t"
		"vfnmsac.vf  v17, f5,  v15                 \n\t"
		"vfnmsac.vf  v18, f6,  v15                 \n\t"
		"vfnmsac.vf  v19, f7,  v15                 \n\t"
		"vfmacc.vf   v24, f0,  v16                 \n\t"
		"vfmacc.vf   v25, f1,  v17                 \n\t"
		"vfmacc.vf   v26, f2,  v18                 \n\t"
		"vfmacc.vf   v27, f3,  v19                 \n\t"

		"flw        f0, 16(%[pa])                  \n\t"
		"flw        f1, 20(%[pa])                  \n\t"
		"flw        f2, 24(%[pa])                  \n\t"
		"flw        f3, 28(%[pa])                  \n\t"
		"flw        f4, 48(%[pa])                  \n\t"
		"flw        f5, 52(%[pa])                  \n\t"
		"flw        f6, 56(%[pa])                  \n\t"
		"flw        f7, 60(%[pa])                  \n\t"
		"addi       %[pa], %[pa], 320              \n\t"
		"vfmul.vv    v20, v20, v14                 \n\t"
		"vfmul.vv    v21, v21, v14                 \n\t"
		"vfmul.vv    v22, v22, v14                 \n\t"
		"vfmul.vv    v23, v23, v14                 \n\t"
		"vfnmsac.vf  v20, f4,  v15                 \n\t"
		"vfnmsac.vf  v21, f5,  v15                 \n\t"
		"vfnmsac.vf  v22, f6,  v15                 \n\t"
		"vfnmsac.vf  v23, f7,  v15                 \n\t"
		"vfmacc.vf   v28, f0,  v20                 \n\t"
		"vfmacc.vf   v29, f1,  v21                 \n\t"
		"vfmacc.vf   v30, f2,  v22                 \n\t"
		"vfmacc.vf   v31, f3,  v23                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [yp] "r"(y8), [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}
#endif

static void q4k_repacked_m4_worker(void *arg, int s0, int s1)
{
	const q4k_repacked_m4_ctx_t *c = (const q4k_repacked_m4_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
	const int k_subblks = nb * 8;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
		q4k_a8_step_t a8_all[4][16] __attribute__((aligned(64)));
		float dummy[32] __attribute__((aligned(64)));
		int m0 = 0;
		for (; m0 + 5 <= batch; m0 += 32) {
			const int mb = (m0 + 32 <= batch) ? 32 : (batch - m0);
			const int n8 = (mb + 7) / 8;
			for (int kb0 = 0; kb0 < k_subblks; kb0 += 16) {
				const int steps = (kb0 + 16 <= k_subblks) ? 16 : (k_subblks - kb0);
				const int do_acc = (kb0 > 0);
				for (int g = 0; g < n8; g++) {
					const int gm = m0 + g * 8;
					const int rem = (gm + 8 <= m0 + mb) ? 8 : (m0 + mb - gm);
					for (int st = 0; st < steps; st++) {
						const int kb = kb0 + st;
						const int b = kb / 8;
						const int j = kb & 7;
						for (int r = 0; r < 8; r++) {
							const int mr = (r < rem) ? (gm + r) : gm;
							const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
							a8_all[g][st].d[r] = xb->d;
							a8_all[g][st].xsum[r] = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
							pack_x8_i4(xb->qs + j * 32, a8_all[g][st].lo4[r], a8_all[g][st].hi4[r]);
						}
					}
				}
				for (int s = s0; s < s1; s++) {
					const int col0 = s * 32;
					const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
					const k3ai_q4k_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + kb0;
					for (int g = 0; g < n8; g++) {
						const int gm = m0 + g * 8;
						float *y8[8];
						for (int r = 0; r < 8; r++)
							y8[r] = (gm + r < m0 + mb)
								? (c->y + (size_t)(gm + r) * (size_t)out_dim + col0)
								: dummy;
						q4k_repacked_m8_true_ime2(st, a8_all[g], y8, steps, nv, do_acc);
					}
				}
			}
		}
		q4k_a4_step_t a4[16] __attribute__((aligned(64)));
		int m = m0;
		for (; m + 2 <= batch; m += 4) {
			const int rem = (m + 4 <= batch) ? 4 : (batch - m);
			for (int kb0 = 0; kb0 < k_subblks; kb0 += 16) {
				const int steps = (kb0 + 16 <= k_subblks) ? 16 : (k_subblks - kb0);
				const int do_acc = (kb0 > 0);
				for (int st = 0; st < steps; st++) {
					const int kb = kb0 + st;
					const int b = kb / 8;
					const int j = kb & 7;
					for (int r = 0; r < 4; r++) {
						const int mr = (r < rem) ? (m + r) : m;
						const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
						a4[st].d[r] = xb->d;
						a4[st].xsum[r] = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
						copy16_bytes(a4[st].qs[r],      xb->qs + j * 32);
						copy16_bytes(a4[st].qs[r] + 16, xb->qs + j * 32 + 16);
					}
				}
				for (int s = s0; s < s1; s++) {
					const int col0 = s * 32;
					const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
					const k3ai_q4k_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + kb0;
					float *y0 = c->y + (size_t)(m + 0) * (size_t)out_dim + col0;
					float *y1 = c->y + (size_t)(m + 1) * (size_t)out_dim + col0;
					float *y2 = (rem > 2) ? (c->y + (size_t)(m + 2) * (size_t)out_dim + col0) : dummy;
					float *y3 = (rem > 3) ? (c->y + (size_t)(m + 3) * (size_t)out_dim + col0) : dummy;
					q4k_repacked_m4_strip_ime2(st, a4, y0, y1, y2, y3, steps, nv, do_acc);
				}
			}
		}
		for (; m < batch; m++) {
			const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
			float *ym = c->y + (size_t)m * (size_t)out_dim;
			for (int s = s0; s < s1; s++) {
				const int col0 = s * 32;
				const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
				q4k_repacked_m1_strip_ime2(c->tiles + (size_t)s * (size_t)k_subblks,
							   xm, ym + col0, nb, nv);
			}
		}
		return;
	}
#endif

	for (int m = 0; m < batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
		float *ym = c->y + (size_t)m * (size_t)out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			q4k_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						  xm, ym + col0, nb, nv);
		}
	}
}

void k3ai_q4k_gemm_repacked_ime2(const void *w_repacked,
				 const k3ai_block_q8_k_t *x_q8k_rows,
				 float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !x_q8k_rows || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4k_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	q4k_repacked_m4_ctx_t ctx = {
		(const k3ai_q4k_ime2_tile_t *)w_repacked, x_q8k_rows, y,
		batch, out_dim, k / K3AI_QK_K
	};
	k3ai_parallel_for(n_strips, 1, q4k_repacked_m4_worker, &ctx);
}

/* ==================== 5. Unified IME2 i8 (vmadot) for Q6_K, Q5_K, Q8_0 ==================== */

size_t k3ai_q8_repack_ime2_bytes(int m, int k)
{
	if (m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	size_t n_strips = (size_t)((m + 31) / 32);
	size_t k_subblks = (size_t)(k / 32);
	return n_strips * k_subblks * sizeof(k3ai_q8_ime2_tile_t);
}

typedef struct {
	const void          *src;
	k3ai_q8_ime2_tile_t *dst;
	int                  m;
	int                  k;
} q8_repack_ctx_t;

static void q6k_repack_worker(void *arg, int s0, int s1)
{
	const q8_repack_ctx_t *c = (const q8_repack_ctx_t *)arg;
	const k3ai_block_q6_k_t *src = (const k3ai_block_q6_k_t *)c->src;
	const int nb = c->k / K3AI_QK_K;
	const int k_subblks = nb * 8;

	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		k3ai_q8_ime2_tile_t *strip = c->dst + (size_t)s * (size_t)k_subblks;
		for (int b = 0; b < nb; b++) {
			for (int j = 0; j < 8; j++) {
				k3ai_q8_ime2_tile_t *tile = strip + b * 8 + j;
				for (int i = 0; i < 32; i++) { tile->h0[i] = 0; tile->h1[i] = 0; }
				for (int g = 0; g < 4; g++) {
					for (int i = 0; i < 128; i++) {
						tile->qs0[g][i] = 0;
						tile->qs1[g][i] = 0;
					}
				}
			}
			for (int r = 0; r < 32; r++) {
				const int row = row0 + r;
				if (row >= c->m)
					break;
				const k3ai_block_q6_k_t *bk = src + (size_t)row * (size_t)nb + b;
				const float d = k3ai_fp16_to_fp32(bk->d);
				const int grp = r >> 3;
				const int in_g = r & 7;
				for (int hf = 0; hf < 2; hf++) {
					const uint8_t *ql = bk->ql + hf * 64;
					const uint8_t *qh = bk->qh + hf * 32;
					const int8_t  *sc = bk->scales + hf * 8;
					k3ai_q8_ime2_tile_t *t0 = strip + b * 8 + hf * 4 + 0;
					k3ai_q8_ime2_tile_t *t1 = strip + b * 8 + hf * 4 + 1;
					k3ai_q8_ime2_tile_t *t2 = strip + b * 8 + hf * 4 + 2;
					k3ai_q8_ime2_tile_t *t3 = strip + b * 8 + hf * 4 + 3;

					t0->h0[r] = k3ai_fp32_to_fp16(d * (float)sc[0]);
					t0->h1[r] = k3ai_fp32_to_fp16(d * (float)sc[1]);
					t1->h0[r] = k3ai_fp32_to_fp16(d * (float)sc[2]);
					t1->h1[r] = k3ai_fp32_to_fp16(d * (float)sc[3]);
					t2->h0[r] = k3ai_fp32_to_fp16(d * (float)sc[4]);
					t2->h1[r] = k3ai_fp32_to_fp16(d * (float)sc[5]);
					t3->h0[r] = k3ai_fp32_to_fp16(d * (float)sc[6]);
					t3->h1[r] = k3ai_fp32_to_fp16(d * (float)sc[7]);

					int8_t *d0a = t0->qs0[grp] + in_g * 16, *d0b = t0->qs1[grp] + in_g * 16;
					int8_t *d1a = t1->qs0[grp] + in_g * 16, *d1b = t1->qs1[grp] + in_g * 16;
					int8_t *d2a = t2->qs0[grp] + in_g * 16, *d2b = t2->qs1[grp] + in_g * 16;
					int8_t *d3a = t3->qs0[grp] + in_g * 16, *d3b = t3->qs1[grp] + in_g * 16;

					for (int l = 0; l < 16; l++) {
						uint8_t qa = ql[l], qb = ql[l + 32], h = qh[l];
						d0a[l] = (int8_t)((int)((qa & 0x0Fu) | (((h >> 0) & 3u) << 4)) - 32);
						d1a[l] = (int8_t)((int)((qb & 0x0Fu) | (((h >> 2) & 3u) << 4)) - 32);
						d2a[l] = (int8_t)((int)((qa >> 4)    | (((h >> 4) & 3u) << 4)) - 32);
						d3a[l] = (int8_t)((int)((qb >> 4)    | (((h >> 6) & 3u) << 4)) - 32);
					}
					for (int l = 0; l < 16; l++) {
						uint8_t qa = ql[16 + l], qb = ql[48 + l], h = qh[16 + l];
						d0b[l] = (int8_t)((int)((qa & 0x0Fu) | (((h >> 0) & 3u) << 4)) - 32);
						d1b[l] = (int8_t)((int)((qb & 0x0Fu) | (((h >> 2) & 3u) << 4)) - 32);
						d2b[l] = (int8_t)((int)((qa >> 4)    | (((h >> 4) & 3u) << 4)) - 32);
						d3b[l] = (int8_t)((int)((qb >> 4)    | (((h >> 6) & 3u) << 4)) - 32);
					}
				}
			}
		}
	}
}

void k3ai_q6k_repack_ime2(const void *w_q6k, void *w_repacked, int m, int k)
{
	if (!w_q6k || !w_repacked || m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n_strips = (m + 31) / 32;
	q8_repack_ctx_t ctx = { w_q6k, (k3ai_q8_ime2_tile_t *)w_repacked, m, k };
	k3ai_parallel_for(n_strips, 1, q6k_repack_worker, &ctx);
}

static void q5k_repack_worker(void *arg, int s0, int s1)
{
	const q8_repack_ctx_t *c = (const q8_repack_ctx_t *)arg;
	const k3ai_block_q5_k_t *src = (const k3ai_block_q5_k_t *)c->src;
	const int nb = c->k / K3AI_QK_K;
	const int k_subblks = nb * 8;

	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		k3ai_q8_ime2_tile_t *strip = c->dst + (size_t)s * (size_t)k_subblks;
		for (int b = 0; b < nb; b++) {
			for (int j = 0; j < 8; j++) {
				k3ai_q8_ime2_tile_t *tile = strip + b * 8 + j;
				for (int i = 0; i < 32; i++) { tile->h0[i] = 0; tile->h1[i] = 0; }
				for (int g = 0; g < 4; g++) {
					for (int i = 0; i < 128; i++) {
						tile->qs0[g][i] = 0;
						tile->qs1[g][i] = 0;
					}
				}
			}
			for (int r = 0; r < 32; r++) {
				const int row = row0 + r;
				if (row >= c->m)
					break;
				const k3ai_block_q5_k_t *bk = src + (size_t)row * (size_t)nb + b;
				const float d = k3ai_fp16_to_fp32(bk->d);
				const float dm = k3ai_fp16_to_fp32(bk->dmin);
				uint8_t sc[8], mn[8];
				qk_unpack_scales_mins_ime2(bk->scales, sc, mn);
				const int grp = r >> 3;
				const int in_g = r & 7;
				for (int g = 0; g < 4; g++) {
					const uint8_t *qp = bk->qs + g * 32;
					const uint8_t *hp = bk->qh;
					const uint8_t sh0 = (uint8_t)(g * 2);
					const uint8_t sh1 = (uint8_t)(g * 2 + 1);
					k3ai_q8_ime2_tile_t *t0 = strip + b * 8 + g * 2 + 0;
					k3ai_q8_ime2_tile_t *t1 = strip + b * 8 + g * 2 + 1;
					t0->h0[r] = k3ai_fp32_to_fp16(d  * (float)sc[g * 2]);
					t0->h1[r] = k3ai_fp32_to_fp16(dm * (float)mn[g * 2]);
					t1->h0[r] = k3ai_fp32_to_fp16(d  * (float)sc[g * 2 + 1]);
					t1->h1[r] = k3ai_fp32_to_fp16(dm * (float)mn[g * 2 + 1]);
					int8_t *d0a = t0->qs0[grp] + in_g * 16, *d0b = t0->qs1[grp] + in_g * 16;
					int8_t *d1a = t1->qs0[grp] + in_g * 16, *d1b = t1->qs1[grp] + in_g * 16;
					for (int l = 0; l < 16; l++) {
						uint8_t q = qp[l], h = hp[l];
						d0a[l] = (int8_t)((q & 0x0Fu) | (((h >> sh0) & 1u) << 4));
						d1a[l] = (int8_t)((q >> 4)    | (((h >> sh1) & 1u) << 4));
					}
					for (int l = 0; l < 16; l++) {
						uint8_t q = qp[16 + l], h = hp[16 + l];
						d0b[l] = (int8_t)((q & 0x0Fu) | (((h >> sh0) & 1u) << 4));
						d1b[l] = (int8_t)((q >> 4)    | (((h >> sh1) & 1u) << 4));
					}
				}
			}
		}
	}
}

void k3ai_q5k_repack_ime2(const void *w_q5k, void *w_repacked, int m, int k)
{
	if (!w_q5k || !w_repacked || m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n_strips = (m + 31) / 32;
	q8_repack_ctx_t ctx = { w_q5k, (k3ai_q8_ime2_tile_t *)w_repacked, m, k };
	k3ai_parallel_for(n_strips, 1, q5k_repack_worker, &ctx);
}

static void q8_0_repack_worker(void *arg, int s0, int s1)
{
	const q8_repack_ctx_t *c = (const q8_repack_ctx_t *)arg;
	const k3ai_block_q8_0_t *src = (const k3ai_block_q8_0_t *)c->src;
	const int k_subblks = c->k / 32;

	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		k3ai_q8_ime2_tile_t *strip = c->dst + (size_t)s * (size_t)k_subblks;
		for (int kb = 0; kb < k_subblks; kb++) {
			k3ai_q8_ime2_tile_t *tile = strip + kb;
			for (int i = 0; i < 32; i++) { tile->h0[i] = 0; tile->h1[i] = 0; }
			for (int g = 0; g < 4; g++) {
				for (int i = 0; i < 128; i++) {
					tile->qs0[g][i] = 0;
					tile->qs1[g][i] = 0;
				}
			}
			for (int r = 0; r < 32; r++) {
				const int row = row0 + r;
				if (row >= c->m)
					break;
				const k3ai_block_q8_0_t *bk = src + (size_t)row * (size_t)k_subblks + kb;
				tile->h0[r] = bk->d;
				tile->h1[r] = 0;
				copy16_bytes(tile->qs0[r >> 3] + (r & 7) * 16, bk->qs);
				copy16_bytes(tile->qs1[r >> 3] + (r & 7) * 16, bk->qs + 16);
			}
		}
	}
}

void k3ai_q8_0_repack_ime2(const void *w_q8_0, void *w_repacked, int m, int k)
{
	if (!w_q8_0 || !w_repacked || m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n_strips = (m + 31) / 32;
	q8_repack_ctx_t ctx = { w_q8_0, (k3ai_q8_ime2_tile_t *)w_repacked, m, k };
	k3ai_parallel_for(n_strips, 1, q8_0_repack_worker, &ctx);
}

#ifdef __riscv_vector
/* M=1 Decode GEMV on repacked k3ai_q8_ime2_tile_t (mode=0: Q6_K split-scale) */
static void q8_repacked_m1_split_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				      const k3ai_block_q8_k_t *x_q8k,
				      float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"addi       t3, %[px], 4                   \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		/* Prefetch 2 tiles ahead (2304 bytes = 36 cache lines, covering full tile t+2) */
		"addi       t2, %[pb], 1920                \n\t"
		"prefetch.r 384(t2)                        \n\t"
		"prefetch.r 512(t2)                        \n\t"
		"prefetch.r 640(t2)                        \n\t"
		"prefetch.r 768(t2)                        \n\t"
		"prefetch.r 896(t2)                        \n\t"
		"prefetch.r 1024(t2)                       \n\t"
		"prefetch.r 1152(t2)                       \n\t"
		"prefetch.r 1280(t2)                       \n\t"
		"prefetch.r 1408(t2)                       \n\t"

		/* Load first 512B qs0 (v4..v7), scales (v0, v1), and x (v3, v12) */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v1, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e8, mf8, ta, ma      \n\t"
		"vle8.v     v3,  0(t3)                     \n\t"
		"addi       t1, t3, 16                     \n\t"
		"vle8.v     v12, 0(t1)                     \n\t"
		"addi       t3, t3, 32                     \n\t"

		/* First K=16 half: dot0 = vmadot(x_lo, qs0) while loading qs1 (v8..v11)! */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 3, 4)
		"addi       t1, %[pb], 640                 \n\t"
		K3_VMADOT_I8(18, 3, 5)
		"addi       %[pb], %[pb], 1152             \n\t"
		K3_VMADOT_I8(20, 3, 6)
		"vl4r.v     v8, 0(t1)                      \n\t"
		K3_VMADOT_I8(22, 3, 7)
		K3_VPACK(24, 16, 18, 2)
		K3_VPACK(26, 20, 22, 2)
		K3_VPACK(14, 24, 26, 3)

		/* Second K=16 half: dot1 = vmadot(x_hi, qs1) */
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 12, 8)
		K3_VMADOT_I8(18, 12, 9)
		K3_VMADOT_I8(20, 12, 10)
		K3_VMADOT_I8(22, 12, 11)
		K3_VPACK(24, 16, 18, 2)
		K3_VPACK(26, 20, 22, 2)
		K3_VPACK(16, 24, 26, 3)

		/* Epilogue: v2 += x_d * (d_lo * (float)dot0 + d_hi * (float)dot1) */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vfwcvt.f.f.v v25, v1                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v14, v14                     \n\t"
		"vfcvt.f.x.v  v16, v16                     \n\t"
		"vfmul.vv     v26, v14, v24                \n\t"
		"vfmacc.vv    v26, v16, v25                \n\t"
		"vfmacc.vf    v2,  f0,  v26                \n\t"

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid)
		: "t0", "t1", "t2", "t3", "t5", "f0", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27"
	);
}

/* M=1 Decode GEMV on repacked k3ai_q8_ime2_tile_t (mode=1: Q5_K/Q8_0 shared scale + min) */
static void q8_repacked_m1_shared_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				       const k3ai_block_q8_k_t *x_q8k,
				       float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;

	if (n_valid <= 16) {
		/* Narrow strip (e.g. M=16 Qwen3.5 ssm_alpha/beta): read ONLY rows 0..15 (2x less BW & compute!) */
		__asm__ volatile(
			"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
			"vmv.v.i    v2, 0                          \n\t"

			"1:                                        \n\t"
			"flw        f0, 0(%[px])                   \n\t"
			"addi       t3, %[px], 4                   \n\t"
			"addi       t4, %[px], 260                 \n\t"
			"li         t5, 8                          \n\t"

			"2:                                        \n\t"
			"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
			"addi       t1, %[pb], 128                 \n\t"
			"vl2r.v     v4, 0(t1)                      \n\t"

			"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
			"vle16.v    v0, 0(%[pb])                   \n\t"
			"addi       t1, %[pb], 64                  \n\t"
			"vle16.v    v1, 0(t1)                      \n\t"

			"vsetvli    t0, zero, e8, mf8, ta, ma      \n\t"
			"vle8.v     v3,  0(t3)                     \n\t"
			"addi       t1, t3, 16                     \n\t"
			"vle8.v     v12, 0(t1)                     \n\t"
			"addi       t3, t3, 32                     \n\t"

			"lh         t1, 0(t4)                      \n\t"
			"lh         t2, 2(t4)                      \n\t"
			"add        t1, t1, t2                     \n\t"
			"fcvt.s.w   f1, t1                         \n\t"
			"addi       t4, t4, 4                      \n\t"

			"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
			"vxor.vv    v16, v16, v16                  \n\t"
			"vxor.vv    v18, v18, v18                  \n\t"
			K3_VMADOT_I8(16, 3, 4)
			"addi       t1, %[pb], 640                 \n\t"
			K3_VMADOT_I8(18, 3, 5)
			"addi       %[pb], %[pb], 1152             \n\t"
			"vl2r.v     v8, 0(t1)                      \n\t"
			K3_VMADOT_I8(16, 12, 8)
			K3_VMADOT_I8(18, 12, 9)
			K3_VPACK(20, 16, 18, 2)

			"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
			"vfwcvt.f.f.v v24, v0                      \n\t"
			"vfwcvt.f.f.v v25, v1                      \n\t"
			"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
			"vfcvt.f.x.v  v26, v20                     \n\t"
			"vfmul.vv     v26, v26, v24                \n\t"
			"vfnmsac.vf   v26, f1,  v25                \n\t"
			"vfmacc.vf    v2,  f0,  v26                \n\t"

			"addi       t5, t5, -1                     \n\t"
			"bnez       t5, 2b                         \n\t"

			"addi       %[px], %[px], 292              \n\t"
			"addi       %[bc], %[bc], -1               \n\t"
			"bnez       %[bc], 1b                      \n\t"

			"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
			"vse32.v    v2, 0(%[y])                    \n\t"
			: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
			: [y] "r"(y_dst), [nv] "r"(n_valid)
			: "t0", "t1", "t2", "t3", "t4", "t5", "f0", "f1", "memory",
			  "v0", "v1", "v2", "v3", "v4", "v5",
			  "v8", "v9", "v12",
			  "v16", "v17", "v18", "v19", "v20", "v21",
			  "v24", "v25", "v26", "v27"
		);
		return;
	}

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"addi       t3, %[px], 4                   \n\t"
		"addi       t4, %[px], 260                 \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v1, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e8, mf8, ta, ma      \n\t"
		"vle8.v     v3,  0(t3)                     \n\t"
		"addi       t1, t3, 16                     \n\t"
		"vle8.v     v12, 0(t1)                     \n\t"
		"addi       t3, t3, 32                     \n\t"

		"lh         t1, 0(t4)                      \n\t"
		"lh         t2, 2(t4)                      \n\t"
		"add        t1, t1, t2                     \n\t"
		"fcvt.s.w   f1, t1                         \n\t"
		"addi       t4, t4, 4                      \n\t"

		/* Accumulate both K=16 halves into same v16/18/20/22, overlapping vl4r.v v8 */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 3, 4)
		"addi       t1, %[pb], 640                 \n\t"
		K3_VMADOT_I8(18, 3, 5)
		"addi       %[pb], %[pb], 1152             \n\t"
		K3_VMADOT_I8(20, 3, 6)
		"vl4r.v     v8, 0(t1)                      \n\t"
		K3_VMADOT_I8(22, 3, 7)
		K3_VMADOT_I8(16, 12, 8)
		K3_VMADOT_I8(18, 12, 9)
		K3_VMADOT_I8(20, 12, 10)
		K3_VMADOT_I8(22, 12, 11)
		K3_VPACK(24, 16, 18, 2)
		K3_VPACK(26, 20, 22, 2)
		K3_VPACK(16, 24, 26, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vfwcvt.f.f.v v25, v1                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v26, v16                     \n\t"
		"vfmul.vv     v26, v26, v24                \n\t"
		"vfnmsac.vf   v26, f1,  v25                \n\t"
		"vfmacc.vf    v2,  f0,  v26                \n\t"

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid)
		: "t0", "t1", "t2", "t3", "t4", "t5", "f0", "f1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27"
	);
}

typedef struct __attribute__((aligned(64))) {
	float  d[4];
	float  xsum[4];
	uint8_t pad[32];
	int8_t qs0[4][16]; /* 64B at offset 64 */
	int8_t qs1[4][16]; /* 64B at offset 128 */
} q8_a4_step_t;        /* 192 bytes */

/* M=4 Prefill GEMM on repacked k3ai_q8_ime2_tile_t (mode=0: split-scale Q6_K) */
static void q8_repacked_m4_split_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				      const q8_a4_step_t *a4,
				      float *y0, float *y1, float *y2, float *y3,
				      int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a4;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"vle32.v    v28, 0(%[y0])                  \n\t"
		"vle32.v    v29, 0(%[y1])                  \n\t"
		"vle32.v    v30, 0(%[y2])                  \n\t"
		"vle32.v    v31, 0(%[y3])                  \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vmv.v.i    v28, 0                         \n\t"
		"vmv.v.i    v29, 0                         \n\t"
		"vmv.v.i    v30, 0                         \n\t"
		"vmv.v.i    v31, 0                         \n\t"

		"1:                                        \n\t"
		"prefetch.r 1152(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1664(%[pb])                    \n\t"
		"prefetch.r 1920(%[pb])                    \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"

		/* Load 64B qs0 into v24 and 64B qs1 into v25 (e8mf2 = 64B at VLEN=1024) */
		"vsetvli    t0, zero, e8, mf2, ta, ma      \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v24, 0(t1)                     \n\t"
		"addi       t1, %[pa], 128                 \n\t"
		"vle8.v     v25, 0(t1)                     \n\t"
		"addi       %[pa], %[pa], 192              \n\t"

		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       t1, %[pb], 640                 \n\t"
		"vl4r.v     v8, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v13, 0(t1)                     \n\t"
		"addi       %[pb], %[pb], 1152             \n\t"
		"vfwcvt.f.f.v v14, v12                     \n\t"
		"vfwcvt.f.f.v v15, v13                     \n\t"

		/* Half 0: dot0 = vmadot(qs0_x, qs0_w) */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 24, 4)
		K3_VMADOT_I8(18, 24, 5)
		K3_VMADOT_I8(20, 24, 6)
		K3_VMADOT_I8(22, 24, 7)
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vfcvt.f.x.v v17, v17                      \n\t"
		"vfcvt.f.x.v v18, v18                      \n\t"
		"vfcvt.f.x.v v19, v19                      \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfmacc.vf   v28, f0,  v16                 \n\t"
		"vfmacc.vf   v29, f1,  v17                 \n\t"
		"vfmacc.vf   v30, f2,  v18                 \n\t"
		"vfmacc.vf   v31, f3,  v19                 \n\t"

		/* Half 1: dot1 = vmadot(qs1_x, qs1_w) */
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 25, 8)
		K3_VMADOT_I8(18, 25, 9)
		K3_VMADOT_I8(20, 25, 10)
		K3_VMADOT_I8(22, 25, 11)
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vfcvt.f.x.v v17, v17                      \n\t"
		"vfcvt.f.x.v v18, v18                      \n\t"
		"vfcvt.f.x.v v19, v19                      \n\t"
		"vfmul.vv    v16, v16, v15                 \n\t"
		"vfmul.vv    v17, v17, v15                 \n\t"
		"vfmul.vv    v18, v18, v15                 \n\t"
		"vfmul.vv    v19, v19, v15                 \n\t"
		"vfmacc.vf   v28, f0,  v16                 \n\t"
		"vfmacc.vf   v29, f1,  v17                 \n\t"
		"vfmacc.vf   v30, f2,  v18                 \n\t"
		"vfmacc.vf   v31, f3,  v19                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v28, 0(%[y0])                  \n\t"
		"vse32.v    v29, 0(%[y1])                  \n\t"
		"vse32.v    v30, 0(%[y2])                  \n\t"
		"vse32.v    v31, 0(%[y3])                  \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [y0] "r"(y0), [y1] "r"(y1), [y2] "r"(y2), [y3] "r"(y3),
		  [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "f0", "f1", "f2", "f3", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v28", "v29", "v30", "v31"
	);
}

/* M=4 Prefill GEMM on repacked k3ai_q8_ime2_tile_t (mode=1: shared scale + min) */
static void q8_repacked_m4_shared_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				       const q8_a4_step_t *a4,
				       float *y0, float *y1, float *y2, float *y3,
				       int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a4;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"vle32.v    v28, 0(%[y0])                  \n\t"
		"vle32.v    v29, 0(%[y1])                  \n\t"
		"vle32.v    v30, 0(%[y2])                  \n\t"
		"vle32.v    v31, 0(%[y3])                  \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vmv.v.i    v28, 0                         \n\t"
		"vmv.v.i    v29, 0                         \n\t"
		"vmv.v.i    v30, 0                         \n\t"
		"vmv.v.i    v31, 0                         \n\t"

		"1:                                        \n\t"
		"prefetch.r 1152(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1664(%[pb])                    \n\t"
		"prefetch.r 1920(%[pb])                    \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"

		"vsetvli    t0, zero, e8, mf2, ta, ma      \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v24, 0(t1)                     \n\t"
		"addi       t1, %[pa], 128                 \n\t"
		"vle8.v     v25, 0(t1)                     \n\t"
		"addi       %[pa], %[pa], 192              \n\t"

		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       t1, %[pb], 640                 \n\t"
		"vl4r.v     v8, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v13, 0(t1)                     \n\t"
		"addi       %[pb], %[pb], 1152             \n\t"
		"vfwcvt.f.f.v v14, v12                     \n\t"
		"vfwcvt.f.f.v v15, v13                     \n\t"

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I8(16, 24, 4)
		K3_VMADOT_I8(18, 24, 5)
		K3_VMADOT_I8(20, 24, 6)
		K3_VMADOT_I8(22, 24, 7)
		K3_VMADOT_I8(16, 25, 8)
		K3_VMADOT_I8(18, 25, 9)
		K3_VMADOT_I8(20, 25, 10)
		K3_VMADOT_I8(22, 25, 11)
		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)

		"vfcvt.f.x.v v16, v16                      \n\t"
		"vfcvt.f.x.v v17, v17                      \n\t"
		"vfcvt.f.x.v v18, v18                      \n\t"
		"vfcvt.f.x.v v19, v19                      \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfnmsac.vf  v16, f4,  v15                 \n\t"
		"vfnmsac.vf  v17, f5,  v15                 \n\t"
		"vfnmsac.vf  v18, f6,  v15                 \n\t"
		"vfnmsac.vf  v19, f7,  v15                 \n\t"
		"vfmacc.vf   v28, f0,  v16                 \n\t"
		"vfmacc.vf   v29, f1,  v17                 \n\t"
		"vfmacc.vf   v30, f2,  v18                 \n\t"
		"vfmacc.vf   v31, f3,  v19                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v28, 0(%[y0])                  \n\t"
		"vse32.v    v29, 0(%[y1])                  \n\t"
		"vse32.v    v30, 0(%[y2])                  \n\t"
		"vse32.v    v31, 0(%[y3])                  \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [y0] "r"(y0), [y1] "r"(y1), [y2] "r"(y2), [y3] "r"(y3),
		  [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v28", "v29", "v30", "v31"
	);
}
typedef struct __attribute__((aligned(64))) {
	float  d[8];        /* offset   0: 32B */
	float  xsum[8];     /* offset  32: 32B */
	int8_t qs0[8][16];  /* offset  64: 128B */
	int8_t qs1[8][16];  /* offset 192: 128B */
} q8_a8_step_t;             /* 320 bytes */

/* TRUE M=8 Q5_K/Q8_0 IME2 i8 microkernel (100% 8x8 hardware utilization: 16,384 OPS in 8 vmadots!) */
static void q8_repacked_m8_shared_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				       const q8_a8_step_t *a8,
				       float *const y8[8],
				       int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a8;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vle32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vle32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vle32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vle32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vle32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vle32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vle32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vle32.v    v31, 0(t1)                     \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		"1:                                        \n\t"
		"addi       t2, %[pb], 1920                \n\t"
		"prefetch.r 384(t2)                        \n\t"
		"prefetch.r 640(t2)                        \n\t"
		"prefetch.r 896(t2)                        \n\t"
		"prefetch.r 1152(t2)                       \n\t"

		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v2, 0(t1)                      \n\t"
		"addi       t1, %[pa], 192                 \n\t"
		"vle8.v     v3, 0(t1)                      \n\t"
		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v10, 0(%[pb])                  \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v11, 0(t1)                     \n\t"
		"vfwcvt.f.f.v v14, v10                     \n\t"
		"vfwcvt.f.f.v v15, v11                     \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		K3_VMADOT_I8(16, 2, 4)
		K3_VMADOT_I8(18, 2, 5)
		K3_VMADOT_I8(20, 2, 6)
		K3_VMADOT_I8(22, 2, 7)
		"addi       t1, %[pb], 640                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 1152             \n\t"
		K3_VMADOT_I8(16, 3, 4)
		K3_VMADOT_I8(18, 3, 5)
		K3_VMADOT_I8(20, 3, 6)
		K3_VMADOT_I8(22, 3, 7)

		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(8,  17, 19, 2)
		K3_VPACK(10, 21, 23, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)
		K3_VPACK(20, 8,  10, 3)
		K3_VPACK(22, 9,  11, 3)

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 32(%[pa])                  \n\t"
		"flw        f5, 36(%[pa])                  \n\t"
		"flw        f6, 40(%[pa])                  \n\t"
		"flw        f7, 44(%[pa])                  \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfnmsac.vf  v16, f4,  v15                 \n\t"
		"vfnmsac.vf  v17, f5,  v15                 \n\t"
		"vfnmsac.vf  v18, f6,  v15                 \n\t"
		"vfnmsac.vf  v19, f7,  v15                 \n\t"
		"vfmacc.vf   v24, f0,  v16                 \n\t"
		"vfmacc.vf   v25, f1,  v17                 \n\t"
		"vfmacc.vf   v26, f2,  v18                 \n\t"
		"vfmacc.vf   v27, f3,  v19                 \n\t"

		"flw        f0, 16(%[pa])                  \n\t"
		"flw        f1, 20(%[pa])                  \n\t"
		"flw        f2, 24(%[pa])                  \n\t"
		"flw        f3, 28(%[pa])                  \n\t"
		"flw        f4, 48(%[pa])                  \n\t"
		"flw        f5, 52(%[pa])                  \n\t"
		"flw        f6, 56(%[pa])                  \n\t"
		"flw        f7, 60(%[pa])                  \n\t"
		"addi       %[pa], %[pa], 320              \n\t"
		"vfmul.vv    v20, v20, v14                 \n\t"
		"vfmul.vv    v21, v21, v14                 \n\t"
		"vfmul.vv    v22, v22, v14                 \n\t"
		"vfmul.vv    v23, v23, v14                 \n\t"
		"vfnmsac.vf  v20, f4,  v15                 \n\t"
		"vfnmsac.vf  v21, f5,  v15                 \n\t"
		"vfnmsac.vf  v22, f6,  v15                 \n\t"
		"vfnmsac.vf  v23, f7,  v15                 \n\t"
		"vfmacc.vf   v28, f0,  v20                 \n\t"
		"vfmacc.vf   v29, f1,  v21                 \n\t"
		"vfmacc.vf   v30, f2,  v22                 \n\t"
		"vfmacc.vf   v31, f3,  v23                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [yp] "r"(y8), [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "t2", "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}
#endif

static void q8_repacked_m1_strip_ref(const k3ai_q8_ime2_tile_t *strip_tiles,
				     const k3ai_block_q8_k_t *x_q8k,
				     float *y_dst, int nb, int n_valid, int mode)
{
	float acc[32];
	for (int c = 0; c < n_valid; c++) acc[c] = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q8_k_t *xb = x_q8k + b;
		const float dx = xb->d;
		for (int j = 0; j < 8; j++) {
			const k3ai_q8_ime2_tile_t *tile = strip_tiles + b * 8 + j;
			const int8_t *xq0 = xb->qs + j * 32;
			const int8_t *xq1 = xq0 + 16;
			const float xsum = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
			for (int c = 0; c < n_valid; c++) {
				const int8_t *w0 = tile->qs0[c >> 3] + (c & 7) * 16;
				const int8_t *w1 = tile->qs1[c >> 3] + (c & 7) * 16;
				int32_t dot0 = 0, dot1 = 0;
				for (int i = 0; i < 16; i++) {
					dot0 += (int32_t)w0[i] * (int32_t)xq0[i];
					dot1 += (int32_t)w1[i] * (int32_t)xq1[i];
				}
				if (mode == 0) {
					acc[c] += dx * (k3ai_fp16_to_fp32(tile->h0[c]) * (float)dot0
						      + k3ai_fp16_to_fp32(tile->h1[c]) * (float)dot1);
				} else {
					acc[c] += dx * (k3ai_fp16_to_fp32(tile->h0[c]) * (float)(dot0 + dot1)
						      - k3ai_fp16_to_fp32(tile->h1[c]) * xsum);
				}
			}
		}
	}
	for (int c = 0; c < n_valid; c++) y_dst[c] = acc[c];
}

typedef struct {
	const k3ai_q8_ime2_tile_t *tiles;
	const k3ai_block_q8_k_t   *x;
	float                     *y;
	int                        batch;
	int                        out_dim;
	int                        nb;
	int                        mode;
} q8_repacked_ctx_t;

static void q8_repacked_m1_worker(void *arg, int s0, int s1)
{
	const q8_repacked_ctx_t *c = (const q8_repacked_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		const int nv = (row0 + 32 <= c->out_dim) ? 32 : (c->out_dim - row0);
		const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
#ifdef __riscv_vector
		if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
			if (c->mode == 0)
				q8_repacked_m1_split_ime2(st, c->x, c->y + row0, c->nb, nv);
			else
				q8_repacked_m1_shared_ime2(st, c->x, c->y + row0, c->nb, nv);
			continue;
		}
#endif
		q8_repacked_m1_strip_ref(st, c->x, c->y + row0, c->nb, nv, c->mode);
	}
}

typedef struct {
	const k3ai_q8_ime2_tile_t *tiles;
	const k3ai_block_q8_k_t   *x;
	int                        out_dim;
	int                        nb;
	int                        n_strips;
	int                        mode;
	float                      partial[32][96];
	uint8_t                    used[32];
} q8_repacked_ksplit_ctx_t;

static void q8_repacked_m1_ksplit_worker(void *arg, int b0, int b1)
{
	q8_repacked_ksplit_ctx_t *c = (q8_repacked_ksplit_ctx_t *)arg;
	if (b0 >= b1)
		return;
	const int k_subblks = c->nb * 8;
	const int bcnt = b1 - b0;
	float *dst = c->partial[b0];
	c->used[b0] = 1;
	for (int s = 0; s < c->n_strips; s++) {
		const int row0 = s * 32;
		const int nv = (row0 + 32 <= c->out_dim) ? 32 : (c->out_dim - row0);
		const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + (size_t)b0 * 8u;
#ifdef __riscv_vector
		if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
			if (c->mode == 0)
				q8_repacked_m1_split_ime2(st, c->x + b0, dst + row0, bcnt, nv);
			else
				q8_repacked_m1_shared_ime2(st, c->x + b0, dst + row0, bcnt, nv);
			continue;
		}
#endif
		q8_repacked_m1_strip_ref(st, c->x + b0, dst + row0, bcnt, nv, c->mode);
	}
}

void k3ai_q8_gemv_repacked_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k, int mode)
{
	if (!w_repacked || !x_q8k || !y || m <= 0 || k <= 0)
		return;
	int n_strips = (m + 31) / 32;
	int nb = k / K3AI_QK_K;
	if (n_strips <= 3 && nb >= 4 && nb <= 32) {
		/* Narrow M (e.g. Qwen3.5 ssm_alpha/beta M=16, K=2048): parallelize across K superblocks on all 8 A100 cores! */
		q8_repacked_ksplit_ctx_t kctx;
		kctx.tiles = (const k3ai_q8_ime2_tile_t *)w_repacked;
		kctx.x = x_q8k;
		kctx.out_dim = m;
		kctx.nb = nb;
		kctx.n_strips = n_strips;
		kctx.mode = mode;
		for (int b = 0; b < nb; b++)
			kctx.used[b] = 0;
		k3ai_parallel_for(nb, 1, q8_repacked_m1_ksplit_worker, &kctx);
		for (int i = 0; i < m; i++)
			y[i] = 0.0f;
		for (int b = 0; b < nb; b++) {
			if (!kctx.used[b])
				continue;
			const float *p = kctx.partial[b];
			for (int i = 0; i < m; i++)
				y[i] += p[i];
		}
		return;
	}
	q8_repacked_ctx_t ctx = {
		(const k3ai_q8_ime2_tile_t *)w_repacked, x_q8k, y, 1, m, nb, mode
	};
	k3ai_parallel_for(n_strips, 1, q8_repacked_m1_worker, &ctx);
}

static void q8_repacked_m4_worker(void *arg, int s0, int s1)
{
	const q8_repacked_ctx_t *c = (const q8_repacked_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb, mode = c->mode;
	const int k_subblks = nb * 8;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
		float dummy[32] __attribute__((aligned(64)));
		int m = 0;
		if (mode == 1 && batch >= 5) {
			q8_a8_step_t a8_all[4][16] __attribute__((aligned(64)));
			for (; m + 5 <= batch; m += 32) {
				const int mb = (m + 32 <= batch) ? 32 : (batch - m);
				const int n8 = (mb + 7) / 8;
				for (int kb0 = 0; kb0 < k_subblks; kb0 += 16) {
					const int steps = (kb0 + 16 <= k_subblks) ? 16 : (k_subblks - kb0);
					const int do_acc = (kb0 > 0);
					for (int g = 0; g < n8; g++) {
						const int gm = m + g * 8;
						const int rem = (gm + 8 <= m + mb) ? 8 : (m + mb - gm);
						for (int st = 0; st < steps; st++) {
							const int kb = kb0 + st;
							const int b = kb / 8;
							const int j = kb & 7;
							for (int r = 0; r < 8; r++) {
								const int mr = (r < rem) ? (gm + r) : gm;
								const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
								a8_all[g][st].d[r] = xb->d;
								a8_all[g][st].xsum[r] = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
								copy16_bytes(a8_all[g][st].qs0[r], xb->qs + j * 32);
								copy16_bytes(a8_all[g][st].qs1[r], xb->qs + j * 32 + 16);
							}
						}
					}
					for (int s = s0; s < s1; s++) {
						const int col0 = s * 32;
						const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
						const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + kb0;
						for (int g = 0; g < n8; g++) {
							const int gm = m + g * 8;
							float *y8[8];
							for (int r = 0; r < 8; r++)
								y8[r] = (gm + r < m + mb)
									? (c->y + (size_t)(gm + r) * (size_t)out_dim + col0)
									: dummy;
							q8_repacked_m8_shared_ime2(st, a8_all[g], y8, steps, nv, do_acc);
						}
					}
				}
			}
		}
		q8_a4_step_t a4[16] __attribute__((aligned(64)));
		for (; m + 2 <= batch; m += 4) {
			const int rem = (m + 4 <= batch) ? 4 : (batch - m);
			for (int kb0 = 0; kb0 < k_subblks; kb0 += 16) {
				const int steps = (kb0 + 16 <= k_subblks)
					? 16 : (k_subblks - kb0);
				const int do_acc = (kb0 > 0);
				for (int st = 0; st < steps; st++) {
					const int kb = kb0 + st;
					const int b = kb / 8;
					const int j = kb & 7;
					for (int r = 0; r < 4; r++) {
						const int mr = (r < rem) ? (m + r) : m;
						const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
						a4[st].d[r] = xb->d;
						a4[st].xsum[r] = (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
						copy16_bytes(a4[st].qs0[r], xb->qs + j * 32);
						copy16_bytes(a4[st].qs1[r], xb->qs + j * 32 + 16);
					}
				}
				for (int s = s0; s < s1; s++) {
					const int col0 = s * 32;
					const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
					const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + kb0;
					float *y0 = c->y + (size_t)(m + 0) * (size_t)out_dim + col0;
					float *y1 = c->y + (size_t)(m + 1) * (size_t)out_dim + col0;
					float *y2 = (rem > 2) ? (c->y + (size_t)(m + 2) * (size_t)out_dim + col0) : dummy;
					float *y3 = (rem > 3) ? (c->y + (size_t)(m + 3) * (size_t)out_dim + col0) : dummy;
					if (mode == 0)
						q8_repacked_m4_split_ime2(st, a4, y0, y1, y2, y3, steps, nv, do_acc);
					else
						q8_repacked_m4_shared_ime2(st, a4, y0, y1, y2, y3, steps, nv, do_acc);
				}
			}
		}
		for (; m < batch; m++) {
			const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
			float *ym = c->y + (size_t)m * (size_t)out_dim;
			for (int s = s0; s < s1; s++) {
				const int col0 = s * 32;
				const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
				const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
				if (mode == 0)
					q8_repacked_m1_split_ime2(st, xm, ym + col0, nb, nv);
				else
					q8_repacked_m1_shared_ime2(st, xm, ym + col0, nb, nv);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
		float *ym = c->y + (size_t)m * (size_t)out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			q8_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						 xm, ym + col0, nb, nv, mode);
		}
	}
}

void k3ai_q8_gemm_repacked_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k, int mode)
{
	if (!w_repacked || !x_q8k_rows || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q8_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k, mode);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	q8_repacked_ctx_t ctx = {
		(const k3ai_q8_ime2_tile_t *)w_repacked, x_q8k_rows, y,
		batch, out_dim, k / K3AI_QK_K, mode
	};
	k3ai_parallel_for(n_strips, 1, q8_repacked_m4_worker, &ctx);
}

/* ==================== Dedicated 576B Signed Q4_0 IME2 i4 GEMV / vmadot.hp GEMM ==================== */

typedef struct __attribute__((aligned(64))) {
	uint8_t lo4[8][16];  /* 128B: 8 rows x 32 u4 */
	uint8_t hi4[8][16];  /* 128B: 8 rows x 32 i4 */
} q4_0_hp_a8_sub_t;          /* 256 bytes */

typedef struct __attribute__((aligned(64))) {
	float            d4[8];    /* offset  0: 4.0f * xb->d[0..7] */
	uint32_t         pad[8];   /* offset 32: pad to 64B */
	q4_0_hp_a8_sub_t sub[8];   /* offset 64: 8 x 256B = 2048B */
} q4_0_hp_a8_blk_t;                /* 2112 bytes per (8 rows x 256 K) */

_Static_assert(sizeof(q4_0_hp_a8_blk_t) == 2112, "q4_0_hp_a8_blk_t must be 2112 bytes");

#ifdef __riscv_vector
/* M=1 Decode Q4_0 vmadot.hp strip:
 *   - 2x double-buffered (v4..v7 & v20..v23) + Zicbop prefetch.r 1 pair (1152B) ahead!
 *   - Direct aligned 32B vle8.v + vnpack4 (ZERO X100 bounce, ZERO load-to-use stall!)
 *   - Accumulates 8 K32 subblocks in FP16 v16..v19, widens & FMA ONCE per K=256 superblock! */
static void q4_0_repacked_m1_hp_strip_ime2(const k3ai_q4_0_ime2_tile_t *strip_tiles,
					   const k3ai_block_q8_k_t *x_q8k,
					   float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;

	__asm__ volatile(
		"li         t0, 0x2c00                     \n\t" /* FP16 0.0625 (1/16) */
		"fmv.h.x    fa0, t0                        \n\t"
		"li         t0, 0x41800000                 \n\t" /* FP32 16.0f */
		"fmv.w.x    fa1, t0                        \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"fmul.s     f0, f0, fa1                    \n\t" /* 16.0f * xb->d */
		"addi       t3, %[px], 4                   \n\t"
		"vsetvli    t0, zero, e16, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t" /* zero v16..v19 */
		"li         t5, 4                          \n\t" /* 4 pairs = 8 tiles = K=256 */

		"2:                                        \n\t"
		/* Issue BOTH tiles' loads up front (1152B = 2 tiles) for max MLP! */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v8,  0(%[pb])                  \n\t" /* tile 2j   B.d */
		"addi       t1,  %[pb], 64                 \n\t"
		"vl4r.v     v4,  0(t1)                     \n\t" /* tile 2j   B.qs (512B) */
		"addi       t1,  %[pb], 576                \n\t"
		"vle16.v    v14, 0(t1)                     \n\t" /* tile 2j+1 B.d */
		"addi       t1,  %[pb], 640                \n\t"
		"vl4r.v     v20, 0(t1)                     \n\t" /* tile 2j+1 B.qs (512B) */
		"addi       %[pb], %[pb], 1152             \n\t"

		/* Prefetch next pair (tile 2j+2 and 2j+3, 1152B ahead) */
		"prefetch.r    0(%[pb])                    \n\t"
		"prefetch.r  128(%[pb])                    \n\t"
		"prefetch.r  256(%[pb])                    \n\t"
		"prefetch.r  384(%[pb])                    \n\t"
		"prefetch.r  512(%[pb])                    \n\t"
		"prefetch.r  640(%[pb])                    \n\t"
		"prefetch.r  768(%[pb])                    \n\t"
		"prefetch.r  896(%[pb])                    \n\t"
		"prefetch.r 1024(%[pb])                    \n\t"

		/* Pre-scale BOTH tiles' d by 0.0625 while vl4r.v completes */
		"vfmul.vf   v9,  v8,  fa0                  \n\t"
		"vfmul.vf   v15, v14, fa0                  \n\t"

		/* Load 64B of x->qs (2 x 32B aligned) */
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t"
		"vle8.v     v3,  0(t3)                     \n\t"
		"addi       t1,  t3, 32                    \n\t"
		"vle8.v     v12, 0(t1)                     \n\t"
		"addi       t3,  t3, 64                    \n\t"

		/* Unpack BOTH tiles' A lo4/hi4 + build tile 2j scale v0 */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vsrl.vi    v28, v3,  4                    \n\t"
		"vsrl.vi    v29, v12, 4                    \n\t"
		K3_VPACK(0, 8, 9, 3)                             /* v0 = tile 2j [d | 0.0625*d] */
		K3_VNPACK4(10, 3,  3,  3)                        /* tile 2j   lo4 */
		K3_VNPACK4(11, 28, 28, 3)                        /* tile 2j   hi4 */
		K3_VNPACK4(26, 12, 12, 3)                        /* tile 2j+1 lo4 */
		K3_VNPACK4(27, 29, 29, 3)                        /* tile 2j+1 hi4 */

		/* Tile 2j: 8x vmadot.hp (while vl4r.v v20..v23 finishes!) */
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VMADOT_HP_I4(16, 11, 4, 0)
		K3_VMADOT_HP_I4(17, 11, 5, 1)
		K3_VMADOT_HP_I4(18, 11, 6, 2)
		K3_VMADOT_HP_I4(19, 11, 7, 3)
		K3_VMADOTUS_HP_I4(16, 10, 4, 4)
		K3_VMADOTUS_HP_I4(17, 10, 5, 5)
		K3_VMADOTUS_HP_I4(18, 10, 6, 6)
		K3_VMADOTUS_HP_I4(19, 10, 7, 7)

		/* Tile 2j+1: build v0 from pre-computed v14,v15 + 8x vmadot.hp */
		K3_VPACK(0, 14, 15, 3)                           /* v0 = tile 2j+1 [d | 0.0625*d] */
		K3_VMADOT_HP_I4(16, 27, 20, 0)
		K3_VMADOT_HP_I4(17, 27, 21, 1)
		K3_VMADOT_HP_I4(18, 27, 22, 2)
		K3_VMADOT_HP_I4(19, 27, 23, 3)
		K3_VMADOTUS_HP_I4(16, 26, 20, 4)
		K3_VMADOTUS_HP_I4(17, 26, 21, 5)
		K3_VMADOTUS_HP_I4(18, 26, 22, 6)
		K3_VMADOTUS_HP_I4(19, 26, 23, 7)

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Once per K=256 superblock: extract row 0 (32 FP16s) -> widen -> FMA into v2 */
		K3_VPACK(8,  16, 17, 1)
		K3_VPACK(10, 18, 19, 1)
		K3_VPACK(12, 8,  10, 2)
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v24, v12                     \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v2, f0, v24                    \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid)
		: "t0", "t1", "t3", "t5", "f0", "fa0", "fa1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v26", "v27", "v28", "v29"
	);
}

/* 576B Signed Q4_0 M=1 strip fallback (large K > 16384) */
static void q4_0_repacked_m1_strip_ime2(const k3ai_q4_0_ime2_tile_t *strip_tiles,
					const k3ai_block_q8_k_t *x_q8k,
					float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"addi       t3, %[px], 4                   \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		/* Prefetch 2 tiles ahead (1152..1536 bytes = 18..24 cache lines) */
		"prefetch.r 1152(%[pb])                    \n\t"
		"prefetch.r 1280(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1536(%[pb])                    \n\t"

		/* Load 512B signed-i4 weights (offset +64) and 64B FP16 scales d (offset +0) */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 576              \n\t"

		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t"
		"vle8.v     v3, 0(t3)                      \n\t"
		"addi       t3, t3, 32                     \n\t"

		/* Split int8 activation x into lo4 (v8, u4) and hi4 (v10, i4) */
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vsrl.vi    v24, v3, 4                     \n\t"
		K3_VNPACK4(8,  3,  3,  3)
		K3_VNPACK4(10, 24, 24, 3)

		/* Native signed i4 K=32 IME2 (zero xsum!) */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I4(16, 10, 4)
		K3_VMADOT_I4(18, 10, 5)
		K3_VMADOT_I4(20, 10, 6)
		K3_VMADOT_I4(22, 10, 7)
		"vsll.vi    v16, v16, 4                    \n\t"
		"vsll.vi    v18, v18, 4                    \n\t"
		"vsll.vi    v20, v20, 4                    \n\t"
		"vsll.vi    v22, v22, 4                    \n\t"
		K3_VMADOTUS_I4(16, 8, 4)
		K3_VMADOTUS_I4(18, 8, 5)
		K3_VMADOTUS_I4(20, 8, 6)
		K3_VMADOTUS_I4(22, 8, 7)

		K3_VPACK(24, 16, 18, 2)
		K3_VPACK(26, 20, 22, 2)
		K3_VPACK(16, 24, 26, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v26, v16                     \n\t"
		"vfmul.vv     v26, v26, v24                \n\t"
		"vfmacc.vf    v2,  f0, v26                 \n\t"

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid)
		: "t0", "t1", "t3", "t5", "f0", "memory",
		  "v0", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27"
	);
}

typedef struct __attribute__((aligned(64))) {
	float   d[4];
	uint8_t pad[48];
	int8_t  qs[4][32];
} q4_0_a4_step_t; /* 192 bytes */

static void q4_0_repacked_m4_strip_ime2(const k3ai_q4_0_ime2_tile_t *strip_tiles,
					const q4_0_a4_step_t *a4,
					float *y0, float *y1, float *y2, float *y3,
					int steps, int n_valid, int do_acc)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a4;
	int scnt = steps;

	__asm__ volatile(
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"beqz       %[acc], 0f                     \n\t"
		"vle32.v    v28, 0(%[y0])                  \n\t"
		"vle32.v    v29, 0(%[y1])                  \n\t"
		"vle32.v    v30, 0(%[y2])                  \n\t"
		"vle32.v    v31, 0(%[y3])                  \n\t"
		"j          1f                             \n\t"
		"0:                                        \n\t"
		"vmv.v.i    v28, 0                         \n\t"
		"vmv.v.i    v29, 0                         \n\t"
		"vmv.v.i    v30, 0                         \n\t"
		"vmv.v.i    v31, 0                         \n\t"

		"1:                                        \n\t"
		"prefetch.r 1152(%[pb])                    \n\t"
		"prefetch.r 1280(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1536(%[pb])                    \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"

		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"addi       t1, %[pa], 64                  \n\t"
		"vle8.v     v0, 0(t1)                      \n\t"
		"addi       %[pa], %[pa], 192              \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v10, 0(%[pb])                  \n\t"
		"addi       %[pb], %[pb], 576              \n\t"
		"vfwcvt.f.f.v v14, v10                     \n\t"

		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vsrl.vi    v1, v0, 4                      \n\t"
		K3_VNPACK4(12, 0, 1, 3)
		K3_VUPACK(2, 12, 12, 2)

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vxor.vv    v16, v16, v16                  \n\t"
		"vxor.vv    v18, v18, v18                  \n\t"
		"vxor.vv    v20, v20, v20                  \n\t"
		"vxor.vv    v22, v22, v22                  \n\t"
		K3_VMADOT_I4(16, 3, 4)
		K3_VMADOT_I4(18, 3, 5)
		K3_VMADOT_I4(20, 3, 6)
		K3_VMADOT_I4(22, 3, 7)
		"vsll.vi    v16, v16, 4                    \n\t"
		"vsll.vi    v18, v18, 4                    \n\t"
		"vsll.vi    v20, v20, 4                    \n\t"
		"vsll.vi    v22, v22, 4                    \n\t"
		K3_VMADOTUS_I4(16, 2, 4)
		K3_VMADOTUS_I4(18, 2, 5)
		K3_VMADOTUS_I4(20, 2, 6)
		K3_VMADOTUS_I4(22, 2, 7)

		K3_VPACK(0,  16, 18, 2)
		K3_VPACK(2,  20, 22, 2)
		K3_VPACK(16, 0,  2,  3)
		K3_VPACK(18, 1,  3,  3)

		"vfcvt.f.x.v v16, v16                      \n\t"
		"vfcvt.f.x.v v17, v17                      \n\t"
		"vfcvt.f.x.v v18, v18                      \n\t"
		"vfcvt.f.x.v v19, v19                      \n\t"
		"vfmul.vv    v16, v16, v14                 \n\t"
		"vfmul.vv    v17, v17, v14                 \n\t"
		"vfmul.vv    v18, v18, v14                 \n\t"
		"vfmul.vv    v19, v19, v14                 \n\t"
		"vfmacc.vf   v28, f0,  v16                 \n\t"
		"vfmacc.vf   v29, f1,  v17                 \n\t"
		"vfmacc.vf   v30, f2,  v18                 \n\t"
		"vfmacc.vf   v31, f3,  v19                 \n\t"

		"addi       %[sc], %[sc], -1               \n\t"
		"bnez       %[sc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v28, 0(%[y0])                  \n\t"
		"vse32.v    v29, 0(%[y1])                  \n\t"
		"vse32.v    v30, 0(%[y2])                  \n\t"
		"vse32.v    v31, 0(%[y3])                  \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [sc] "+r"(scnt)
		: [y0] "r"(y0), [y1] "r"(y1), [y2] "r"(y2), [y3] "r"(y3),
		  [nv] "r"(n_valid), [acc] "r"(do_acc)
		: "t0", "t1", "f0", "f1", "f2", "f3", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v10", "v12", "v13", "v14",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v28", "v29", "v30", "v31"
	);
}

/* M=8 x N=32 Signed Q4_0 vmadot.hp microkernel:
 * Accumulates 8 K32 subblocks (K=256, 131,072 OPS!) in 4 FP16 registers (v16..v19)
 * with ZERO xsum, ZERO inner-loop vpack/vfcvt/vfmacc, and FP32 v24..v31 staying in regs! */
static void q4_0_repacked_m8_hp_ime2(const k3ai_q4_0_ime2_tile_t *strip_tiles,
				     const q4_0_hp_a8_blk_t *a8,
				     float *const y8[8],
				     int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a8;
	int bcnt = nb;

	__asm__ volatile(
		"li         t0, 0x2c00                     \n\t" /* FP16 0.0625 (1/16) */
		"fmv.h.x    fa0, t0                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		"1:                                        \n\t"
		"vsetvli    t0, zero, e16, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"addi       t3, %[pa], 64                  \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		/* Build v0 = [1.0*B_scale (imm3 0..3) | 0.0625*B_scale (imm3 4..7)] */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t"
		"vfmul.vf   v13, v12, fa0                  \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(0, 12, 13, 3)

		/* Load A (lo4=v2, hi4=v3) and B (512B -> v4..v7) */
		"vl1r.v     v2, 0(t3)                      \n\t"
		"addi       t1, t3, 128                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"
		"addi       t3, t3, 256                    \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 576              \n\t"

		/* 16,384 OPS in 8 vmadot.hp instructions -> FP16 v16..v19 */
		K3_VMADOT_HP_I4(16, 3, 4, 0)
		K3_VMADOT_HP_I4(17, 3, 5, 1)
		K3_VMADOT_HP_I4(18, 3, 6, 2)
		K3_VMADOT_HP_I4(19, 3, 7, 3)
		K3_VMADOTUS_HP_I4(16, 2, 4, 4)
		K3_VMADOTUS_HP_I4(17, 2, 5, 5)
		K3_VMADOTUS_HP_I4(18, 2, 6, 6)
		K3_VMADOTUS_HP_I4(19, 2, 7, 7)

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Once per K=256 superblock: transpose FP16 v16..v19 -> 8 rows, widen to FP32, FMA into v24..v31 */
		K3_VPACK(12, 16, 17, 1)
		K3_VPACK(14, 18, 19, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"
		"mv         %[pa], t3                      \n\t" /* pa += 64 + 8*256 = 2112 */

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v24, f0, v0                    \n\t"
		"vfmacc.vf  v25, f1, v1                    \n\t"
		"vfmacc.vf  v26, f2, v2                    \n\t"
		"vfmacc.vf  v27, f3, v3                    \n\t"
		"vfmacc.vf  v28, f4, v4                    \n\t"
		"vfmacc.vf  v29, f5, v5                    \n\t"
		"vfmacc.vf  v30, f6, v6                    \n\t"
		"vfmacc.vf  v31, f7, v7                    \n\t"

		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [bc] "+r"(bcnt)
		: [yp] "r"(y8), [nv] "r"(n_valid)
		: "t0", "t1", "t3", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fa0", "fa1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}

/* M=16 x N=32 Signed Q4_0 vmadot.hp microkernel:
 * 32,768 OPS per K32 step (262,144 OPS per K=256 superblock)!
 * Shares B_scale (v0) and B_qs (v4..v7) across ALL 16 rows and interleaves
 * independent FP16 accumulators v16..v19 (rows 0..7) & v20..v23 (rows 8..15)
 * to completely hide IME2 pipeline latency! Rows 0..7 stay in FP32 v24..v31;
 * rows 8..15 accumulate in L1D c_hi[8][32] ONCE per 256 K-elements. */
static void q4_0_repacked_m16_hp_ime2(const k3ai_q4_0_ime2_tile_t *strip_tiles,
				      const q4_0_hp_a8_blk_t *a0,
				      const q4_0_hp_a8_blk_t *a1,
				      float *const y16[16],
				      int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa0 = (const uint8_t *)a0;
	const uint8_t *pa1 = (const uint8_t *)a1;
	int bcnt = nb;
	float c_hi[8][32] __attribute__((aligned(64)));

	__asm__ volatile(
		"li         t0, 0x2c00                     \n\t" /* FP16 0.0625 (1/16) */
		"fmv.h.x    fa0, t0                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"vse32.v    v24, 0(%[chi])                 \n\t" /* zero c_hi[0..7][0..31] (1024B) */

		"1:                                        \n\t"
		"vsetvli    t0, zero, e16, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t" /* zero v16..v23 in ONE insn! */
		"addi       t3, %[pa0], 64                 \n\t"
		"addi       t4, %[pa1], 64                 \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		/* Shared B_scale -> v0 = [1.0*d (imm3 0..3) | 0.0625*d (imm3 4..7)] */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t"
		"vfmul.vf   v13, v12, fa0                  \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(0, 12, 13, 3)

		/* Shared B_qs (512B -> v4..v7) + A0 (v2,v3) + A1 (v8,v9) */
		"addi       t1, %[pb], 64                  \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 576              \n\t"
		"vl1r.v     v2, 0(t3)                      \n\t"
		"addi       t1, t3, 128                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"
		"addi       t3, t3, 256                    \n\t"
		"vl1r.v     v8, 0(t4)                      \n\t"
		"addi       t1, t4, 128                    \n\t"
		"vl1r.v     v9, 0(t1)                      \n\t"
		"addi       t4, t4, 256                    \n\t"

		/* 32,768 OPS in 16 interleaved vmadot.hp instructions! */
		K3_VMADOT_HP_I4(16, 3, 4, 0)
		K3_VMADOT_HP_I4(20, 9, 4, 0)
		K3_VMADOT_HP_I4(17, 3, 5, 1)
		K3_VMADOT_HP_I4(21, 9, 5, 1)
		K3_VMADOT_HP_I4(18, 3, 6, 2)
		K3_VMADOT_HP_I4(22, 9, 6, 2)
		K3_VMADOT_HP_I4(19, 3, 7, 3)
		K3_VMADOT_HP_I4(23, 9, 7, 3)
		K3_VMADOTUS_HP_I4(16, 2, 4, 4)
		K3_VMADOTUS_HP_I4(20, 8, 4, 4)
		K3_VMADOTUS_HP_I4(17, 2, 5, 5)
		K3_VMADOTUS_HP_I4(21, 8, 5, 5)
		K3_VMADOTUS_HP_I4(18, 2, 6, 6)
		K3_VMADOTUS_HP_I4(22, 8, 6, 6)
		K3_VMADOTUS_HP_I4(19, 2, 7, 7)
		K3_VMADOTUS_HP_I4(23, 8, 7, 7)

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Flush rows 0..7 (v16..v19) -> FP32 v24..v31 (v20..v23 untouched!) */
		K3_VPACK(12, 16, 17, 1)
		K3_VPACK(14, 18, 19, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa0])                 \n\t"
		"flw        f1,  4(%[pa0])                 \n\t"
		"flw        f2,  8(%[pa0])                 \n\t"
		"flw        f3, 12(%[pa0])                 \n\t"
		"flw        f4, 16(%[pa0])                 \n\t"
		"flw        f5, 20(%[pa0])                 \n\t"
		"flw        f6, 24(%[pa0])                 \n\t"
		"flw        f7, 28(%[pa0])                 \n\t"
		"mv         %[pa0], t3                     \n\t"

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v24, f0, v0                    \n\t"
		"vfmacc.vf  v25, f1, v1                    \n\t"
		"vfmacc.vf  v26, f2, v2                    \n\t"
		"vfmacc.vf  v27, f3, v3                    \n\t"
		"vfmacc.vf  v28, f4, v4                    \n\t"
		"vfmacc.vf  v29, f5, v5                    \n\t"
		"vfmacc.vf  v30, f6, v6                    \n\t"
		"vfmacc.vf  v31, f7, v7                    \n\t"

		/* Flush rows 8..15 (v20..v23) -> L1D c_hi[0..7] */
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(12, 20, 21, 1)
		K3_VPACK(14, 22, 23, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa1])                 \n\t"
		"flw        f1,  4(%[pa1])                 \n\t"
		"flw        f2,  8(%[pa1])                 \n\t"
		"flw        f3, 12(%[pa1])                 \n\t"
		"flw        f4, 16(%[pa1])                 \n\t"
		"flw        f5, 20(%[pa1])                 \n\t"
		"flw        f6, 24(%[pa1])                 \n\t"
		"flw        f7, 28(%[pa1])                 \n\t"
		"mv         %[pa1], t4                     \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v8, 0(%[chi])                  \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v8,  f0, v0                    \n\t"
		"vfmacc.vf  v9,  f1, v1                    \n\t"
		"vfmacc.vf  v10, f2, v2                    \n\t"
		"vfmacc.vf  v11, f3, v3                    \n\t"
		"vfmacc.vf  v12, f4, v4                    \n\t"
		"vfmacc.vf  v13, f5, v5                    \n\t"
		"vfmacc.vf  v14, f6, v6                    \n\t"
		"vfmacc.vf  v15, f7, v7                    \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v8, 0(%[chi])                  \n\t"

		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		/* Store all 16 output rows (vl = n_valid) */
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,   0(%[yp])                 \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,   8(%[yp])                 \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1,  16(%[yp])                 \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1,  24(%[yp])                 \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1,  32(%[yp])                 \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1,  40(%[yp])                 \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1,  48(%[yp])                 \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1,  56(%[yp])                 \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v8, 0(%[chi])                  \n\t"
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  64(%[yp])                 \n\t"
		"vse32.v    v8,  0(t1)                     \n\t"
		"ld         t1,  72(%[yp])                 \n\t"
		"vse32.v    v9,  0(t1)                     \n\t"
		"ld         t1,  80(%[yp])                 \n\t"
		"vse32.v    v10, 0(t1)                     \n\t"
		"ld         t1,  88(%[yp])                 \n\t"
		"vse32.v    v11, 0(t1)                     \n\t"
		"ld         t1,  96(%[yp])                 \n\t"
		"vse32.v    v12, 0(t1)                     \n\t"
		"ld         t1, 104(%[yp])                 \n\t"
		"vse32.v    v13, 0(t1)                     \n\t"
		"ld         t1, 112(%[yp])                 \n\t"
		"vse32.v    v14, 0(t1)                     \n\t"
		"ld         t1, 120(%[yp])                 \n\t"
		"vse32.v    v15, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa0] "+r"(pa0), [pa1] "+r"(pa1), [bc] "+r"(bcnt)
		: [yp] "r"(y16), [chi] "r"(c_hi), [nv] "r"(n_valid)
		: "t0", "t1", "t3", "t4", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fa0", "fa1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}

/* Pack 8x32 int8 into lo4[8][16] & hi4[8][16] in 5 IME2 instructions! */
static inline void pack_8x32_i4_ime2(const int8_t raw[8][32],
				     uint8_t lo4[8][16], uint8_t hi4[8][16])
{
	__asm__ volatile(
		"vsetvli    t0, zero, e8, m1, ta, ma       \n\t"
		"vl1r.v     v0, 0(%[src])                  \n\t"
		"addi       t1, %[src], 128                \n\t"
		"vl1r.v     v4, 0(t1)                      \n\t"
		"vsrl.vi    v1, v0, 4                      \n\t"
		"vsrl.vi    v5, v4, 4                      \n\t"
		K3_VNPACK4(12, 0, 1, 3)
		K3_VNPACK4(13, 4, 5, 3)
		K3_VUPACK(2, 12, 13, 2)
		"vs1r.v     v2, 0(%[lo])                   \n\t"
		"vs1r.v     v3, 0(%[hi])                   \n\t"
		:
		: [src] "r"(raw), [lo] "r"(lo4), [hi] "r"(hi4)
		: "t0", "t1", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v12", "v13"
	);
}
#endif

static void q4_0_repacked_m1_strip_ref(const k3ai_q4_0_ime2_tile_t *strip_tiles,
				       const k3ai_block_q8_k_t *x_q8k,
				       float *y_dst, int nb, int n_valid)
{
	float acc[32];
	for (int c = 0; c < n_valid; c++) acc[c] = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_block_q8_k_t *xb = x_q8k + b;
		const float dx = xb->d;
		for (int j = 0; j < 8; j++) {
			const k3ai_q4_0_ime2_tile_t *tile = strip_tiles + b * 8 + j;
			const int8_t *xq = xb->qs + j * 32;
			for (int c = 0; c < n_valid; c++) {
				const uint8_t *qw = tile->qs[c / 8] + (c & 7) * 16;
				int32_t dot = 0;
				for (int bi = 0; bi < 16; bi++) {
					int q0 = (int)((int8_t)((qw[bi] & 0x0Fu) << 4) >> 4);
					int q1 = (int)((int8_t)(qw[bi] & 0xF0u) >> 4);
					dot += (int32_t)xq[2 * bi] * q0 + (int32_t)xq[2 * bi + 1] * q1;
				}
				acc[c] += dx * k3ai_fp16_to_fp32(tile->d[c]) * (float)dot;
			}
		}
	}
	for (int c = 0; c < n_valid; c++) y_dst[c] = acc[c];
}

size_t k3ai_q4_0_pack_a_hp_bytes(int batch, int k)
{
	if (batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	return (size_t)n8 * (size_t)nb * sizeof(q4_0_hp_a8_blk_t);
}

typedef struct {
	const k3ai_block_q8_k_t *x;
	q4_0_hp_a8_blk_t        *dst;
	int                      batch;
	int                      nb;
	int                      n8;
} q4_0_pack_a_hp_ctx_t;

static void q4_0_pack_a_hp_worker(void *arg, int idx0, int idx1)
{
	const q4_0_pack_a_hp_ctx_t *c = (const q4_0_pack_a_hp_ctx_t *)arg;
	const int batch = c->batch, nb = c->nb;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
	int8_t raw[8][32] __attribute__((aligned(64)));
#endif
	for (int idx = idx0; idx < idx1; idx++) {
		const int g = idx / nb;
		const int b = idx - g * nb;
		const int gm = g * 8;
		const int rem = (gm + 8 <= batch) ? 8 : (batch - gm);
		q4_0_hp_a8_blk_t *blk = c->dst + (size_t)g * (size_t)nb + b;

		for (int r = 0; r < 8; r++) {
			const int mr = (r < rem) ? (gm + r) : gm;
			blk->d4[r] = 16.0f * c->x[(size_t)mr * (size_t)nb + b].d;
		}
		for (int j = 0; j < 8; j++) {
#ifdef __riscv_vector
			if (use_ime2) {
				for (int r = 0; r < 8; r++) {
					const int mr = (r < rem) ? (gm + r) : gm;
					const int8_t *qs = c->x[(size_t)mr * (size_t)nb + b].qs + j * 32;
					copy16_bytes(raw[r],      qs);
					copy16_bytes(raw[r] + 16, qs + 16);
				}
				pack_8x32_i4_ime2(raw, blk->sub[j].lo4, blk->sub[j].hi4);
				continue;
			}
#endif
			for (int r = 0; r < 8; r++) {
				const int mr = (r < rem) ? (gm + r) : gm;
				const int8_t *qs = c->x[(size_t)mr * (size_t)nb + b].qs + j * 32;
				pack_x8_i4(qs, blk->sub[j].lo4[r], blk->sub[j].hi4[r]);
			}
		}
	}
}

void k3ai_q4_0_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			     void *a_packed, int batch, int k)
{
	if (!x_q8k_rows || !a_packed || batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	q4_0_pack_a_hp_ctx_t ctx = {
		x_q8k_rows, (q4_0_hp_a8_blk_t *)a_packed, batch, nb, n8
	};
	k3ai_parallel_for(n8 * nb, 1, q4_0_pack_a_hp_worker, &ctx);
}

typedef struct {
	const k3ai_q4_0_ime2_tile_t *tiles;
	const q4_0_hp_a8_blk_t      *a_hp;
	const void                  *a1_hp;
	const k3ai_block_q8_k_t     *x;
	float                       *y;
	int                          batch;
	int                          out_dim;
	int                          nb;
	int                          n_strips;
	int                          n16;
} q4_0_repacked_ctx_t;

static void q4_0_repacked_m1_worker(void *arg, int s0, int s1)
{
	const q4_0_repacked_ctx_t *c = (const q4_0_repacked_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
#endif
	for (int s = s0; s < s1; s++) {
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
		const k3ai_q4_0_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
#ifdef __riscv_vector
		if (use_ime2)
			q4_0_repacked_m1_hp_strip_ime2(st, c->x, c->y + col0, c->nb, nv);
		else
#endif
			q4_0_repacked_m1_strip_ref(st, c->x, c->y + col0, c->nb, nv);
	}
}

void k3ai_q4_0_gemv_repacked_ime2(const void *w_repacked,
				  const k3ai_block_q8_k_t *x_q8k,
				  float *y, int m, int k)
{
	if (!w_repacked || !x_q8k || !y || m <= 0 || k <= 0)
		return;
	int n_strips = (m + 31) / 32;
	int nb = k / K3AI_QK_K;
	q4_0_repacked_ctx_t ctx = {
		(const k3ai_q4_0_ime2_tile_t *)w_repacked, NULL, NULL, x_q8k, y,
		1, m, nb, n_strips, 0
	};
	k3ai_parallel_for(n_strips, 1, q4_0_repacked_m1_worker, &ctx);
}

#ifdef __riscv_vector
static inline void q4_0_hp_run_mgroup(const q4_0_repacked_ctx_t *c, int s, int mg, float dummy[32])
{
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
	const int k_subblks = nb * 8;
	const int col0 = s * 32;
	const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
	const k3ai_q4_0_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
	const int m0 = mg * 16;
	const int rem = batch - m0;
	const int g0 = mg * 2;

	if (rem >= 9) {
		float *y16[16];
		for (int r = 0; r < 16; r++)
			y16[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
		q4_0_repacked_m16_hp_ime2(st,
					  c->a_hp + (size_t)g0 * (size_t)nb,
					  c->a_hp + (size_t)(g0 + 1) * (size_t)nb,
					  y16, nb, nv);
	} else {
		float *y8[8];
		for (int r = 0; r < 8; r++)
			y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
		q4_0_repacked_m8_hp_ime2(st, c->a_hp + (size_t)g0 * (size_t)nb, y8, nb, nv);
	}
}
#endif

static void q4_0_hp_1d_worker(void *arg, int s0, int s1)
{
	const q4_0_repacked_ctx_t *c = (const q4_0_repacked_ctx_t *)arg;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		/* Strip loop outside M-group loop: 18-55 KB strip stays hot in L1D/L2 across all tokens! */
		for (int s = s0; s < s1; s++) {
			for (int mg = 0; mg < c->n16; mg++)
				q4_0_hp_run_mgroup(c, s, mg, dummy);
		}
		return;
	}
#endif
	const int k_subblks = c->nb * 8;
	for (int m = 0; m < c->batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)c->nb;
		float *ym = c->y + (size_t)m * (size_t)c->out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			q4_0_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks, xm, ym + col0, c->nb, nv);
		}
	}
}

static void q4_0_hp_2d_worker(void *arg, int t0, int t1)
{
	const q4_0_repacked_ctx_t *c = (const q4_0_repacked_ctx_t *)arg;
	const int n16 = c->n16;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		for (int t = t0; t < t1; t++) {
			int s = t / n16;
			int mg = t - s * n16;
			q4_0_hp_run_mgroup(c, s, mg, dummy);
		}
		return;
	}
#endif
	const int k_subblks = c->nb * 8;
	for (int t = t0; t < t1; t++) {
		int s = t / n16;
		int mg = t - s * n16;
		int m0 = mg * 16;
		int m1 = (m0 + 16 <= c->batch) ? (m0 + 16) : c->batch;
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
		for (int m = m0; m < m1; m++) {
			q4_0_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						   c->x + (size_t)m * (size_t)c->nb,
						   c->y + (size_t)m * (size_t)c->out_dim + col0,
						   c->nb, nv);
		}
	}
}

static void q4_0_repacked_small_worker(void *arg, int s0, int s1)
{
	const q4_0_repacked_ctx_t *c = (const q4_0_repacked_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
	const int k_subblks = nb * 8;

#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128) {
		float dummy[32] __attribute__((aligned(64)));
		q4_0_a4_step_t a4[16] __attribute__((aligned(64)));
		int m = 0;
		for (; m + 2 <= batch; m += 4) {
			const int rem = (m + 4 <= batch) ? 4 : (batch - m);
			for (int kb0 = 0; kb0 < k_subblks; kb0 += 16) {
				const int steps = (kb0 + 16 <= k_subblks) ? 16 : (k_subblks - kb0);
				const int do_acc = (kb0 > 0);
				for (int st = 0; st < steps; st++) {
					const int kb = kb0 + st;
					const int b = kb / 8;
					const int j = kb & 7;
					for (int r = 0; r < 4; r++) {
						const int mr = (r < rem) ? (m + r) : m;
						const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
						a4[st].d[r] = xb->d;
						copy16_bytes(a4[st].qs[r],      xb->qs + j * 32);
						copy16_bytes(a4[st].qs[r] + 16, xb->qs + j * 32 + 16);
					}
				}
				for (int s = s0; s < s1; s++) {
					const int col0 = s * 32;
					const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
					const k3ai_q4_0_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks + kb0;
					float *y0 = c->y + (size_t)(m + 0) * (size_t)out_dim + col0;
					float *y1 = (rem > 1) ? (c->y + (size_t)(m + 1) * (size_t)out_dim + col0) : dummy;
					float *y2 = (rem > 2) ? (c->y + (size_t)(m + 2) * (size_t)out_dim + col0) : dummy;
					float *y3 = (rem > 3) ? (c->y + (size_t)(m + 3) * (size_t)out_dim + col0) : dummy;
					q4_0_repacked_m4_strip_ime2(st, a4, y0, y1, y2, y3, steps, nv, do_acc);
				}
			}
		}
		for (; m < batch; m++) {
			const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
			float *ym = c->y + (size_t)m * (size_t)out_dim;
			for (int s = s0; s < s1; s++) {
				const int col0 = s * 32;
				const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
				q4_0_repacked_m1_strip_ime2(c->tiles + (size_t)s * (size_t)k_subblks, xm, ym + col0, nb, nv);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
		float *ym = c->y + (size_t)m * (size_t)out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			q4_0_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks, xm, ym + col0, nb, nv);
		}
	}
}

void k3ai_q4_0_gemm_repacked_hp_ime2(const void *w_repacked,
				     const void *a_packed,
				     const k3ai_block_q8_k_t *x_q8k_rows,
				     float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4_0_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	int nb = k / K3AI_QK_K;
	int n16 = (batch + 15) / 16;
	q4_0_repacked_ctx_t ctx = {
		(const k3ai_q4_0_ime2_tile_t *)w_repacked,
		(const q4_0_hp_a8_blk_t *)a_packed, NULL,
		x_q8k_rows, y, batch, out_dim, nb, n_strips, n16
	};
	if (a_packed && batch >= 5) {
		if (n_strips < 8 && n16 > 1)
			k3ai_parallel_for(n_strips * n16, 1, q4_0_hp_2d_worker, &ctx);
		else
			k3ai_parallel_for(n_strips, 1, q4_0_hp_1d_worker, &ctx);
		return;
	}
	k3ai_parallel_for(n_strips, 1, q4_0_repacked_small_worker, &ctx);
}

void k3ai_q4_0_gemm_repacked_ime2(const void *w_repacked,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !x_q8k_rows || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4_0_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	if (batch >= 5 && k3ai_get_ime2() && (k % K3AI_QK_K) == 0) {
		/* Stack-backed fast path for standalone callers (e.g. k3ai_bench) up to 256 KB;
		 * k3_kuda_backend calls k3ai_q4_0_pack_a_hp_q8k + k3ai_q4_0_gemm_repacked_hp_ime2 directly! */
		size_t need = k3ai_q4_0_pack_a_hp_bytes(batch, k);
		if (need <= 64u * 1024u) {
			uint8_t tmp[64 * 1024] __attribute__((aligned(64)));
			k3ai_q4_0_pack_a_hp_q8k(x_q8k_rows, tmp, batch, k);
			k3ai_q4_0_gemm_repacked_hp_ime2(w_repacked, tmp, x_q8k_rows, y, batch, out_dim, k);
			return;
		}
	}
	int n_strips = (out_dim + 31) / 32;
	q4_0_repacked_ctx_t ctx = {
		(const k3ai_q4_0_ime2_tile_t *)w_repacked, NULL, NULL, x_q8k_rows, y,
		batch, out_dim, k / K3AI_QK_K, n_strips, 0
	};
	k3ai_parallel_for(n_strips, 1, q4_0_repacked_small_worker, &ctx);
}

/* Fused 1-barrier 3-way GEMV for Q/K/V and Gate/Up (cuts thread-pool barriers 2-3x!) */
typedef struct {
	const void              *r[3];
	float                   *y[3];
	int                      m[3];
	int                      s[3];
	const k3ai_block_q8_k_t *x;
	const void              *a1_hp;
	int                      nb;
	int                      is_q4_0;
} q4_gemv3_repacked_ctx_t;

static void q4_gemv3_repacked_worker(void *arg, int g0, int g1)
{
	const q4_gemv3_repacked_ctx_t *c = (const q4_gemv3_repacked_ctx_t *)arg;
	const int s0 = c->s[0], s01 = s0 + c->s[1];
	const int k_subblks = c->nb * 8;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
#endif
	for (int g = g0; g < g1; g++) {
		int idx, st;
		if (g < s0)        { idx = 0; st = g; }
		else if (g < s01)  { idx = 1; st = g - s0; }
		else               { idx = 2; st = g - s01; }
		const int col0 = st * 32;
		const int nv = (col0 + 32 <= c->m[idx]) ? 32 : (c->m[idx] - col0);
		if (c->is_q4_0) {
			const k3ai_q4_0_ime2_tile_t *tp =
				(const k3ai_q4_0_ime2_tile_t *)c->r[idx] + (size_t)st * (size_t)k_subblks;
#ifdef __riscv_vector
			if (use_ime2)
				q4_0_repacked_m1_hp_strip_ime2(tp, c->x, c->y[idx] + col0, c->nb, nv);
			else
#endif
				q4_0_repacked_m1_strip_ref(tp, c->x, c->y[idx] + col0, c->nb, nv);
		} else {
			const k3ai_q4k_ime2_tile_t *tp =
				(const k3ai_q4k_ime2_tile_t *)c->r[idx] + (size_t)st * (size_t)k_subblks;
#ifdef __riscv_vector
			if (use_ime2)
				q4k_repacked_m1_strip_ime2(tp, c->x, c->y[idx] + col0, c->nb, nv);
			else
#endif
				q4k_repacked_m1_strip_ref(tp, c->x, c->y[idx] + col0, c->nb, nv);
		}
	}
}

void k3ai_q4_0_gemv3_repacked_ime2(const void *r0, int m0, float *y0,
				   const void *r1, int m1, float *y1,
				   const void *r2, int m2, float *y2,
				   const k3ai_block_q8_k_t *x_q8k, int k)
{
	if (!x_q8k || k <= 0)
		return;
	int nb = k / K3AI_QK_K;
	q4_gemv3_repacked_ctx_t ctx = {
		{ r0, r1, r2 },
		{ y0, y1, y2 },
		{ (r0 && m0 > 0) ? m0 : 0, (r1 && m1 > 0) ? m1 : 0, (r2 && m2 > 0) ? m2 : 0 },
		{ (r0 && m0 > 0) ? (m0 + 31) / 32 : 0,
		  (r1 && m1 > 0) ? (m1 + 31) / 32 : 0,
		  (r2 && m2 > 0) ? (m2 + 31) / 32 : 0 },
		x_q8k, NULL, nb, 1
	};
	int tot = ctx.s[0] + ctx.s[1] + ctx.s[2];
	if (tot > 0)
		k3ai_parallel_for(tot, 1, q4_gemv3_repacked_worker, &ctx);
}

void k3ai_q4k_gemv3_repacked_ime2(const void *r0, int m0, float *y0,
				  const void *r1, int m1, float *y1,
				  const void *r2, int m2, float *y2,
				  const k3ai_block_q8_k_t *x_q8k, int k)
{
	if (!x_q8k || k <= 0)
		return;
	q4_gemv3_repacked_ctx_t ctx = {
		{ r0, r1, r2 },
		{ y0, y1, y2 },
		{ (r0 && m0 > 0) ? m0 : 0, (r1 && m1 > 0) ? m1 : 0, (r2 && m2 > 0) ? m2 : 0 },
		{ (r0 && m0 > 0) ? (m0 + 31) / 32 : 0,
		  (r1 && m1 > 0) ? (m1 + 31) / 32 : 0,
		  (r2 && m2 > 0) ? (m2 + 31) / 32 : 0 },
		x_q8k, NULL, k / K3AI_QK_K, 0
	};
	int tot = ctx.s[0] + ctx.s[1] + ctx.s[2];
	if (tot > 0)
		k3ai_parallel_for(tot, 1, q4_gemv3_repacked_worker, &ctx);
}

/* ==================== 6. Compact 6-bit Q6_K IME2 (6,720B = 100% Linear Stream!) ==================== */

typedef struct __attribute__((aligned(64))) {
	uint8_t qh[4][128];     /* offset    0: 512B — hi2: [5:4]=4q+0, [7:6]=4q+1, [3:2]=4q+2, [1:0]=4q+3 */
	uint8_t ql0[4][128];    /* offset  512: 512B — lo4 of (4q+0, 4q+1) */
	int8_t  sc01[2][32];    /* offset 1024:  64B — sc[4q+0], sc[4q+1] */
	uint8_t ql1[4][128];    /* offset 1088: 512B — lo4 of (4q+2, 4q+3) */
	int8_t  sc23[2][32];    /* offset 1600:  64B — sc[4q+2], sc[4q+3] */
} k3ai_q6k_quad_t;              /* 1,664B (26 cache lines) */

typedef struct __attribute__((aligned(64))) {
	k3ai_q6k_quad_t quad[4]; /* offset    0: 6,656B — strictly sequential 1-pointer stream! */
	uint16_t        d[32];   /* offset 6656:    64B — FP16 superblock scale for 32 rows */
} k3ai_q6k_sblk_t;               /* TOTAL: 6,720B = 32 * 210B (exact raw Q6_K size!) */

_Static_assert(sizeof(k3ai_q6k_sblk_t) == 6720, "k3ai_q6k_sblk_t must be 6720 bytes");

size_t k3ai_q6k_compact_repack_bytes(int m, int k)
{
	if (m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	size_t n_strips = (size_t)((m + 31) / 32);
	size_t nb = (size_t)(k / K3AI_QK_K);
	return n_strips * nb * sizeof(k3ai_q6k_sblk_t);
}

typedef struct {
	const k3ai_block_q6_k_t *src;
	k3ai_q6k_sblk_t         *dst;
	int                      m;
	int                      nb;
} q6k_compact_repack_ctx_t;

static void q6k_compact_repack_worker(void *arg, int s0, int s1)
{
	const q6k_compact_repack_ctx_t *c = (const q6k_compact_repack_ctx_t *)arg;
	const int m = c->m, nb = c->nb;

	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		k3ai_q6k_sblk_t *strip = c->dst + (size_t)s * (size_t)nb;
		for (int b = 0; b < nb; b++) {
			k3ai_q6k_sblk_t *sb = strip + b;
			if (row0 + 32 > m) {
				uint64_t *z = (uint64_t *)sb;
				for (size_t zi = 0; zi < sizeof(*sb) / 8; zi++)
					z[zi] = 0;
			}
			for (int r = 0; r < 32; r++) {
				const int row = row0 + r;
				if (row >= m)
					break;
				const k3ai_block_q6_k_t *bk = c->src + (size_t)row * (size_t)nb + b;
				const int grp = r >> 3;
				const int off = (r & 7) * 16;
				sb->d[r] = bk->d;

				uint8_t q6[16][16];
				for (int hf = 0; hf < 2; hf++) {
					const uint8_t *ql = bk->ql + hf * 64;
					const uint8_t *qh = bk->qh + hf * 32;
					const int j0 = hf * 8;
					for (int l = 0; l < 16; l++) {
						uint8_t qa = ql[l],      qb = ql[l + 32], h0 = qh[l];
						uint8_t qc = ql[l + 16], qd = ql[l + 48], h1 = qh[l + 16];
						q6[j0 + 0][l] = (uint8_t)((qa & 0x0Fu) | (((h0 >> 0) & 3u) << 4));
						q6[j0 + 1][l] = (uint8_t)((qc & 0x0Fu) | (((h1 >> 0) & 3u) << 4));
						q6[j0 + 2][l] = (uint8_t)((qb & 0x0Fu) | (((h0 >> 2) & 3u) << 4));
						q6[j0 + 3][l] = (uint8_t)((qd & 0x0Fu) | (((h1 >> 2) & 3u) << 4));
						q6[j0 + 4][l] = (uint8_t)((qa >> 4)    | (((h0 >> 4) & 3u) << 4));
						q6[j0 + 5][l] = (uint8_t)((qc >> 4)    | (((h1 >> 4) & 3u) << 4));
						q6[j0 + 6][l] = (uint8_t)((qb >> 4)    | (((h0 >> 6) & 3u) << 4));
						q6[j0 + 7][l] = (uint8_t)((qd >> 4)    | (((h1 >> 6) & 3u) << 4));
					}
				}
				for (int q = 0; q < 4; q++) {
					k3ai_q6k_quad_t *qd = &sb->quad[q];
					const uint8_t *a0 = q6[4 * q + 0];
					const uint8_t *a1 = q6[4 * q + 1];
					const uint8_t *a2 = q6[4 * q + 2];
					const uint8_t *a3 = q6[4 * q + 3];
					qd->sc01[0][r] = bk->scales[4 * q + 0];
					qd->sc01[1][r] = bk->scales[4 * q + 1];
					qd->sc23[0][r] = bk->scales[4 * q + 2];
					qd->sc23[1][r] = bk->scales[4 * q + 3];
					uint8_t *dst_h  = qd->qh[grp]  + off;
					uint8_t *dst_l0 = qd->ql0[grp] + off;
					uint8_t *dst_l1 = qd->ql1[grp] + off;
					for (int l = 0; l < 16; l++) {
						dst_l0[l] = (uint8_t)((a0[l] & 0x0Fu) | ((a1[l] & 0x0Fu) << 4));
						dst_l1[l] = (uint8_t)((a2[l] & 0x0Fu) | ((a3[l] & 0x0Fu) << 4));
						/* [5:4]=a0_hi2, [7:6]=a1_hi2, [3:2]=a2_hi2, [1:0]=a3_hi2 */
						dst_h[l]  = (uint8_t)(((a0[l] >> 4) << 4)
								    | ((a1[l] >> 4) << 6)
								    | ((a2[l] >> 4) << 2)
								    | ((a3[l] >> 4) << 0));
					}
				}
			}
		}
	}
}

void k3ai_q6k_compact_repack_ime2(const void *w_q6k, void *w_repacked, int m, int k)
{
	if (!w_q6k || !w_repacked || m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n_strips = (m + 31) / 32;
	q6k_compact_repack_ctx_t ctx = {
		(const k3ai_block_q6_k_t *)w_q6k,
		(k3ai_q6k_sblk_t *)w_repacked,
		m, k / K3AI_QK_K
	};
	k3ai_parallel_for(n_strips, 1, q6k_compact_repack_worker, &ctx);
}

#ifdef __riscv_vector
/* 100% Linear Sequential Compact 6-bit Q6_K M=1 Decode GEMV (lm_head):
 *   - ONE monotonically advancing pointer %[pb] (zero 4KB page jumps!)
 *   - Eliminates 16x e8m4 vadd(-32) via exact x_q8k->bsums[j]<<5 subtraction in e32m1!
 *   - Overlaps next ql1 vl4r.v load with vmadot of subblock 4q+1! */
static void q6k_compact_m1_strip_ime2(const k3ai_q6k_sblk_t *strip_sblks,
				      const k3ai_block_q8_k_t *x_q8k,
				      float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_sblks;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;
	long m30 = 0x30;

	#define Q6K_M1_SUB(LO_OP, HI_OP, PRELOAD_NEXT) \
		"vsetvli    t0, zero, e8, m4, ta, ma       \n\t" \
		LO_OP \
		HI_OP \
		"vor.vv     v12, v12, v16                  \n\t" \
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t" \
		"vle8.v     v3,  0(t3)                     \n\t" \
		"addi       t3,  t3, 16                    \n\t" \
		"vle8.v     v24, 0(%[pb])                  \n\t" \
		"addi       %[pb], %[pb], 32               \n\t" \
		PRELOAD_NEXT \
		"lh         t1,  0(t4)                     \n\t" \
		"addi       t4,  t4, 2                     \n\t" \
		"slli       t1,  t1, 5                     \n\t" \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		"vxor.vv    v16, v16, v16                  \n\t" \
		"vxor.vv    v18, v18, v18                  \n\t" \
		"vxor.vv    v20, v20, v20                  \n\t" \
		"vxor.vv    v22, v22, v22                  \n\t" \
		K3_VMADOT_I8(16, 3, 12) \
		K3_VMADOT_I8(18, 3, 13) \
		K3_VMADOT_I8(20, 3, 14) \
		K3_VMADOT_I8(22, 3, 15) \
		"vsext.vf4  v12, v24                       \n\t" \
		K3_VPACK(24, 16, 18, 2) \
		K3_VPACK(26, 20, 22, 2) \
		K3_VPACK(16, 24, 26, 3) \
		"vsub.vx    v16, v16, t1                   \n\t" \
		"vmacc.vv   v28, v12, v16                  \n\t"

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"addi       t3, %[px], 4                   \n\t" /* x->qs */
		"addi       t4, %[px], 260                 \n\t" /* x->bsums[0] */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v28, 0                         \n\t"
		"li         t5, 4                          \n\t"

		"2:                                        \n\t"
		"vl4r.v     v8, 0(%[pb])                   \n\t" /* quad.qh (512B) */
		"addi       %[pb], %[pb], 512              \n\t"
		"vl4r.v     v4, 0(%[pb])                   \n\t" /* quad.ql0 (512B) */
		"addi       %[pb], %[pb], 512              \n\t"
		/* Prefetch next quad's qh (+640..+1024) and ql0 (+1152..+1536) */
		"prefetch.r  640(%[pb])                    \n\t"
		"prefetch.r  768(%[pb])                    \n\t"
		"prefetch.r  896(%[pb])                    \n\t"
		"prefetch.r 1024(%[pb])                    \n\t"
		"prefetch.r 1152(%[pb])                    \n\t"
		"prefetch.r 1280(%[pb])                    \n\t"
		"prefetch.r 1408(%[pb])                    \n\t"
		"prefetch.r 1536(%[pb])                    \n\t"

		/* 4q+0: lo4(ql0), hi2 at [5:4] -> 1-op vand.vx! */
		Q6K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vand.vx v16, v8, %[m30] \n\t",
			   "")

		/* 4q+1: hi4(ql0), hi2 at [7:6] -> overlap ql1 vl4r.v + prefetch next quad's ql1! */
		Q6K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m30] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t"
			   "prefetch.r 1152(%[pb]) \n\t prefetch.r 1280(%[pb]) \n\t"
			   "prefetch.r 1408(%[pb]) \n\t prefetch.r 1536(%[pb]) \n\t")

		/* 4q+2: lo4(ql1), hi2 at [3:2] */
		Q6K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m30] \n\t",
			   "")

		/* 4q+3: hi4(ql1), hi2 at [1:0] */
		Q6K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 4 \n\t vand.vx v16, v16, %[m30] \n\t",
			   "")

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* %[pb] now points EXACTLY to sb->d[0..31] (offset 6656)! */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t" /* next superblock (6720)! */
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v26, v28                     \n\t"
		"vfmul.vv     v26, v26, v24                \n\t"
		"vfmacc.vf    v2,  f0,  v26                \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid), [m30] "r"(m30)
		: "t0", "t1", "t3", "t4", "t5", "f0", "memory",
		  "v0", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28"
	);
	#undef Q6K_M1_SUB
}

typedef struct __attribute__((aligned(64))) {
	float  d[8];             /* offset  0:   32B */
	uint32_t pad[8];         /* offset 32:   32B */
	int8_t qs[16][8][16];    /* offset 64: 2048B = 16 subblocks x 128B (8 rows x 16 K) */
} q6k_compact_a8_blk_t;          /* 2,112 bytes */

/* Compact 6-bit Q6_K M=8 Prefill GEMM: 100% linear stream, exact INT32 accumulation */
static void q6k_compact_m8_strip_ime2(const k3ai_q6k_sblk_t *strip_sblks,
				      const q6k_compact_a8_blk_t *a8,
				      float *const y8[8], int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_sblks;
	const uint8_t *pa = (const uint8_t *)a8;
	int bcnt = nb;
	long m30 = 0x30;
	long m32 = -32;
	float acc[8][32] __attribute__((aligned(64)));

	#define Q6K_M8_SUB(LO_OP, HI_OP) \
		"vsetvli    t0, zero, e8, m4, ta, ma       \n\t" \
		LO_OP \
		HI_OP \
		"vor.vv     v12, v12, v16                  \n\t" \
		"vadd.vx    v12, v12, %[m32]               \n\t" \
		"vl1r.v     v3, 0(t3)                      \n\t" \
		"addi       t3, t3, 128                    \n\t" \
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t" \
		"vmv.v.i    v16, 0                         \n\t" \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		K3_VMADOT_I8(16, 3, 12) \
		K3_VMADOT_I8(18, 3, 13) \
		K3_VMADOT_I8(20, 3, 14) \
		K3_VMADOT_I8(22, 3, 15) \
		K3_VPACK(0,  16, 18, 2) \
		K3_VPACK(2,  20, 22, 2) \
		K3_VPACK(12, 17, 19, 2) \
		K3_VPACK(14, 21, 23, 2) \
		K3_VPACK(16, 0,  2,  3) \
		K3_VPACK(18, 1,  3,  3) \
		K3_VPACK(20, 12, 14, 3) \
		K3_VPACK(22, 13, 15, 3) \
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t" \
		"vle8.v     v0, 0(%[pb])                   \n\t" \
		"addi       %[pb], %[pb], 32               \n\t" \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		"vsext.vf4  v1, v0                         \n\t" \
		"vmacc.vv   v24, v1, v16                   \n\t" \
		"vmacc.vv   v25, v1, v17                   \n\t" \
		"vmacc.vv   v26, v1, v18                   \n\t" \
		"vmacc.vv   v27, v1, v19                   \n\t" \
		"vmacc.vv   v28, v1, v20                   \n\t" \
		"vmacc.vv   v29, v1, v21                   \n\t" \
		"vmacc.vv   v30, v1, v22                   \n\t" \
		"vmacc.vv   v31, v1, v23                   \n\t"

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"vse32.v    v24, 0(%[acc])                 \n\t"

		"1:                                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"addi       t3, %[pa], 64                  \n\t"
		"li         t5, 4                          \n\t"

		"2:                                        \n\t"
		"vl4r.v     v8, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 512              \n\t"
		"vl4r.v     v4, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 512              \n\t"

		Q6K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vand.vx v16, v8, %[m30] \n\t")
		Q6K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m30] \n\t")

		"vl4r.v     v4, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 512              \n\t"

		Q6K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m30] \n\t")
		Q6K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 4 \n\t vand.vx v16, v16, %[m30] \n\t")

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Flush 8 int32 rows -> FP32 acc[0..7][0..31]; %[pb] points to sb->d */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t"
		"vfwcvt.f.f.v v1, v0                       \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vfcvt.f.x.v v24, v24                      \n\t"
		"vle32.v    v16, 0(%[acc])                 \n\t"
		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmul.vv   v24, v24, v1                   \n\t"
		"vfmul.vv   v25, v25, v1                   \n\t"
		"vfmul.vv   v26, v26, v1                   \n\t"
		"vfmul.vv   v27, v27, v1                   \n\t"
		"vfmul.vv   v28, v28, v1                   \n\t"
		"vfmul.vv   v29, v29, v1                   \n\t"
		"vfmul.vv   v30, v30, v1                   \n\t"
		"vfmul.vv   v31, v31, v1                   \n\t"
		"vfmacc.vf  v16, f0, v24                   \n\t"
		"vfmacc.vf  v17, f1, v25                   \n\t"
		"vfmacc.vf  v18, f2, v26                   \n\t"
		"vfmacc.vf  v19, f3, v27                   \n\t"
		"vfmacc.vf  v20, f4, v28                   \n\t"
		"vfmacc.vf  v21, f5, v29                   \n\t"
		"vfmacc.vf  v22, f6, v30                   \n\t"
		"vfmacc.vf  v23, f7, v31                   \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v16, 0(%[acc])                 \n\t"

		"mv         %[pa], t3                      \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v16, 0(%[acc])                 \n\t"
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v16, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v17, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v18, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v19, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v20, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v21, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v22, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v23, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [bc] "+r"(bcnt)
		: [yp] "r"(y8), [acc] "r"(acc), [nv] "r"(n_valid), [m30] "r"(m30), [m32] "r"(m32)
		: "t0", "t1", "t3", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
	#undef Q6K_M8_SUB
}
#endif /* __riscv_vector */

static void q6k_compact_m1_strip_ref(const k3ai_q6k_sblk_t *strip_sblks,
				     const k3ai_block_q8_k_t *x_q8k,
				     float *y_dst, int nb, int n_valid)
{
	float acc[32];
	static const int hi_sh[4] = { 4, 6, 2, 0 };
	for (int c = 0; c < n_valid; c++) acc[c] = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_q6k_sblk_t *sb = strip_sblks + b;
		const k3ai_block_q8_k_t *xb = x_q8k + b;
		const float dx = xb->d;
		int32_t bsum[32];
		for (int c = 0; c < n_valid; c++) bsum[c] = 0;
		for (int q = 0; q < 4; q++) {
			const k3ai_q6k_quad_t *qd = &sb->quad[q];
			for (int s = 0; s < 4; s++) {
				const int j = 4 * q + s;
				const int8_t *xq = xb->qs + j * 16;
				const int hi_n = s & 1;
				const int h_sh = hi_sh[s];
				const int8_t *sc_row = (s < 2) ? qd->sc01[s] : qd->sc23[s - 2];
				for (int c = 0; c < n_valid; c++) {
					const int grp = c >> 3;
					const int off = (c & 7) * 16;
					const uint8_t *pl = ((s < 2) ? qd->ql0[grp] : qd->ql1[grp]) + off;
					const uint8_t *ph = qd->qh[grp] + off;
					int32_t dot = 0;
					for (int l = 0; l < 16; l++) {
						uint8_t lo = hi_n ? (pl[l] >> 4) : (pl[l] & 0x0Fu);
						uint8_t hi = (ph[l] >> h_sh) & 3u;
						int w = (int)(lo | (hi << 4)) - 32;
						dot += w * (int)xq[l];
					}
					bsum[c] += (int32_t)sc_row[c] * dot;
				}
			}
		}
		for (int c = 0; c < n_valid; c++)
			acc[c] += dx * k3ai_fp16_to_fp32(sb->d[c]) * (float)bsum[c];
	}
	for (int c = 0; c < n_valid; c++) y_dst[c] = acc[c];
}

typedef struct {
	const k3ai_q6k_sblk_t      *sblks;
	const q6k_compact_a8_blk_t *a8;
	const k3ai_block_q8_k_t    *x;
	float                      *y;
	int                         batch;
	int                         out_dim;
	int                         nb;
	int                         n8;
} q6k_compact_ctx_t;

size_t k3ai_q6k_compact_pack_a_bytes(int batch, int k)
{
	if (batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	return (size_t)((batch + 7) / 8) * (size_t)(k / K3AI_QK_K) * sizeof(q6k_compact_a8_blk_t);
}

typedef struct {
	const k3ai_block_q8_k_t *x;
	q6k_compact_a8_blk_t    *a8;
	int                      batch;
	int                      nb;
} q6k_pack_a_ctx_t;

static void q6k_compact_pack_a_worker(void *arg, int idx0, int idx1)
{
	const q6k_pack_a_ctx_t *c = (const q6k_pack_a_ctx_t *)arg;
	const int nb = c->nb;
	for (int idx = idx0; idx < idx1; idx++) {
		int g = idx / nb;
		int b = idx - g * nb;
		int m0 = g * 8;
		int rem = (m0 + 8 <= c->batch) ? 8 : (c->batch - m0);
		q6k_compact_a8_blk_t *dst = c->a8 + (size_t)g * (size_t)nb + b;
		for (int r = 0; r < 8; r++) {
			const int mr = (r < rem) ? (m0 + r) : m0;
			const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
			dst->d[r] = xb->d;
			for (int j = 0; j < 16; j++)
				copy16_bytes(dst->qs[j][r], xb->qs + j * 16);
		}
	}
}

void k3ai_q6k_compact_pack_a_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
				 void *a_packed, int batch, int k)
{
	if (!x_q8k_rows || !a_packed || batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	q6k_pack_a_ctx_t ctx = { x_q8k_rows, (q6k_compact_a8_blk_t *)a_packed, batch, nb };
	k3ai_parallel_for(n8 * nb, 1, q6k_compact_pack_a_worker, &ctx);
}

static void q6k_compact_m1_worker(void *arg, int s0, int s1)
{
	const q6k_compact_ctx_t *c = (const q6k_compact_ctx_t *)arg;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
#endif
	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		const int nv = (row0 + 32 <= c->out_dim) ? 32 : (c->out_dim - row0);
		const k3ai_q6k_sblk_t *st = c->sblks + (size_t)s * (size_t)c->nb;
#ifdef __riscv_vector
		if (use_ime2)
			q6k_compact_m1_strip_ime2(st, c->x, c->y + row0, c->nb, nv);
		else
#endif
			q6k_compact_m1_strip_ref(st, c->x, c->y + row0, c->nb, nv);
	}
}

void k3ai_q6k_gemv_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k)
{
	if (!w_repacked || !x_q8k || !y || m <= 0 || k <= 0)
		return;
	int n_strips = (m + 31) / 32;
	q6k_compact_ctx_t ctx = {
		(const k3ai_q6k_sblk_t *)w_repacked, NULL, x_q8k, y, 1, m, k / K3AI_QK_K, 0
	};
	k3ai_parallel_for(n_strips, 1, q6k_compact_m1_worker, &ctx);
}

static void q6k_compact_gemm_1d_worker(void *arg, int s0, int s1)
{
	const q6k_compact_ctx_t *c = (const q6k_compact_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a8) {
		float dummy[32] __attribute__((aligned(64)));
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q6k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
			for (int g = 0; g < c->n8; g++) {
				const int m0 = g * 8;
				const int rem = batch - m0;
				float *y8[8];
				for (int r = 0; r < 8; r++)
					y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
				q6k_compact_m8_strip_ime2(st, c->a8 + (size_t)g * (size_t)nb, y8, nb, nv);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
		float *ym = c->y + (size_t)m * (size_t)out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q6k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
#ifdef __riscv_vector
			if (k3ai_get_ime2() && __riscv_vlenb() == 128)
				q6k_compact_m1_strip_ime2(st, xm, ym + col0, nb, nv);
			else
#endif
				q6k_compact_m1_strip_ref(st, xm, ym + col0, nb, nv);
		}
	}
}

static void q6k_compact_gemm_2d_worker(void *arg, int t0, int t1)
{
	const q6k_compact_ctx_t *c = (const q6k_compact_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
	const int n8 = c->n8;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a8) {
		float dummy[32] __attribute__((aligned(64)));
		for (int t = t0; t < t1; t++) {
			int s = t / n8;
			int g = t - s * n8;
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q6k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
			const int m0 = g * 8;
			const int rem = batch - m0;
			float *y8[8];
			for (int r = 0; r < 8; r++)
				y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
			q6k_compact_m8_strip_ime2(st, c->a8 + (size_t)g * (size_t)nb, y8, nb, nv);
		}
		return;
	}
#endif
	for (int t = t0; t < t1; t++) {
		int s = t / n8;
		int g = t - s * n8;
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
		int m0 = g * 8;
		int m1 = (m0 + 8 <= batch) ? (m0 + 8) : batch;
		for (int m = m0; m < m1; m++)
			q6k_compact_m1_strip_ref(c->sblks + (size_t)s * (size_t)nb,
						 c->x + (size_t)m * (size_t)nb,
						 c->y + (size_t)m * (size_t)out_dim + col0,
						 nb, nv);
	}
}

void k3ai_q6k_gemm_compact_a_ime2(const void *w_repacked,
				  const void *a_packed,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q6k_gemv_compact_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	int nb = k / K3AI_QK_K;
	int n8 = (batch + 7) / 8;
	q6k_compact_ctx_t ctx = {
		(const k3ai_q6k_sblk_t *)w_repacked,
		(const q6k_compact_a8_blk_t *)a_packed,
		x_q8k_rows, y, batch, out_dim, nb, n8
	};
	if (a_packed && n_strips < 8 && n8 > 1)
		k3ai_parallel_for(n_strips * n8, 1, q6k_compact_gemm_2d_worker, &ctx);
	else
		k3ai_parallel_for(n_strips, 1, q6k_compact_gemm_1d_worker, &ctx);
}

void k3ai_q6k_gemm_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !x_q8k_rows || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q6k_gemv_compact_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	if (batch >= 2 && k3ai_get_ime2() && (k % K3AI_QK_K) == 0) {
		size_t need = k3ai_q6k_compact_pack_a_bytes(batch, k);
		static uint8_t g_q6k_atmp[512 * 1024] __attribute__((aligned(64)));
		if (need <= sizeof(g_q6k_atmp)) {
			k3ai_q6k_compact_pack_a_q8k(x_q8k_rows, g_q6k_atmp, batch, k);
			k3ai_q6k_gemm_compact_a_ime2(w_repacked, g_q6k_atmp, x_q8k_rows, y, batch, out_dim, k);
			return;
		}
	}
	k3ai_q6k_gemm_compact_a_ime2(w_repacked, NULL, x_q8k_rows, y, batch, out_dim, k);
}

/* ==================== 7. Q4_K / Q4_1 vmadot.hp M=8 Prefill GEMM ==================== */

typedef struct __attribute__((aligned(64))) {
	float    dxsum[8];      /* offset   0:  32B = xb->d * (bsums[2j] + bsums[2j+1]) */
	uint32_t pad[8];        /* offset  32:  32B */
	uint8_t  lo4[8][16];    /* offset  64: 128B */
	uint8_t  hi4[8][16];    /* offset 192: 128B */
} q4k_hp_a8_sub_t;              /* 320 bytes */

typedef struct __attribute__((aligned(64))) {
	float           d16[8]; /* offset  0:   32B = 16.0f * xb->d[0..7] */
	uint32_t        pad[8]; /* offset 32:   32B */
	q4k_hp_a8_sub_t sub[8]; /* offset 64: 2560B */
} q4k_hp_a8_blk_t;              /* 2,624 bytes */

_Static_assert(sizeof(q4k_hp_a8_blk_t) == 2624, "q4k_hp_a8_blk_t must be 2624 bytes");

size_t k3ai_q4k_pack_a_hp_bytes(int batch, int k)
{
	if (batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	return (size_t)((batch + 7) / 8) * (size_t)(k / K3AI_QK_K) * sizeof(q4k_hp_a8_blk_t);
}

typedef struct {
	const k3ai_block_q8_k_t *x;
	q4k_hp_a8_blk_t         *dst;
	int                      batch;
	int                      nb;
} q4k_pack_a_hp_ctx_t;

static void q4k_pack_a_hp_worker(void *arg, int idx0, int idx1)
{
	const q4k_pack_a_hp_ctx_t *c = (const q4k_pack_a_hp_ctx_t *)arg;
	const int batch = c->batch, nb = c->nb;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
	int8_t raw[8][32] __attribute__((aligned(64)));
#endif
	for (int idx = idx0; idx < idx1; idx++) {
		const int g = idx / nb;
		const int b = idx - g * nb;
		const int gm = g * 8;
		const int rem = (gm + 8 <= batch) ? 8 : (batch - gm);
		q4k_hp_a8_blk_t *blk = c->dst + (size_t)g * (size_t)nb + b;

		for (int r = 0; r < 8; r++) {
			const int mr = (r < rem) ? (gm + r) : gm;
			blk->d16[r] = 16.0f * c->x[(size_t)mr * (size_t)nb + b].d;
		}
		for (int j = 0; j < 8; j++) {
			for (int r = 0; r < 8; r++) {
				const int mr = (r < rem) ? (gm + r) : gm;
				const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
				blk->sub[j].dxsum[r] = xb->d * (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
			}
#ifdef __riscv_vector
			if (use_ime2) {
				for (int r = 0; r < 8; r++) {
					const int mr = (r < rem) ? (gm + r) : gm;
					const int8_t *qs = c->x[(size_t)mr * (size_t)nb + b].qs + j * 32;
					copy16_bytes(raw[r],      qs);
					copy16_bytes(raw[r] + 16, qs + 16);
				}
				pack_8x32_i4_ime2(raw, blk->sub[j].lo4, blk->sub[j].hi4);
				continue;
			}
#endif
			for (int r = 0; r < 8; r++) {
				const int mr = (r < rem) ? (gm + r) : gm;
				const int8_t *qs = c->x[(size_t)mr * (size_t)nb + b].qs + j * 32;
				pack_x8_i4(qs, blk->sub[j].lo4[r], blk->sub[j].hi4[r]);
			}
		}
	}
}

void k3ai_q4k_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			    void *a_packed, int batch, int k)
{
	if (!x_q8k_rows || !a_packed || batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	q4k_pack_a_hp_ctx_t ctx = { x_q8k_rows, (q4k_hp_a8_blk_t *)a_packed, batch, nb };
	k3ai_parallel_for(n8 * nb, 1, q4k_pack_a_hp_worker, &ctx);
}

#ifdef __riscv_vector
static void q4k_repacked_m8_hp_ime2(const k3ai_q4k_ime2_tile_t *strip_tiles,
				    const q4k_hp_a8_blk_t *a8,
				    float *const y8[8], int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a8;
	int bcnt = nb;

	__asm__ volatile(
		"li         t0, 0x2c00                     \n\t" /* FP16 0.0625 */
		"fmv.h.x    fa0, t0                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		"1:                                        \n\t"
		"vsetvli    t0, zero, e16, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"addi       t3, %[pa], 64                  \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t" /* d[0..31] */
		"vfmul.vf   v13, v12, fa0                  \n\t" /* 0.0625 * d */
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v14, 0(t1)                     \n\t" /* m[0..31] */
		"vfwcvt.f.f.v v15, v14                     \n\t" /* (float)m */
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(0, 12, 13, 3)

		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 640              \n\t"
		"addi       t1, t3, 64                     \n\t"
		"vl1r.v     v2, 0(t1)                      \n\t"
		"addi       t1, t3, 192                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"

		K3_VMADOTSU_HP_I4(16, 3, 4, 0)
		K3_VMADOTSU_HP_I4(17, 3, 5, 1)
		K3_VMADOTSU_HP_I4(18, 3, 6, 2)
		K3_VMADOTSU_HP_I4(19, 3, 7, 3)
		K3_VMADOTU_HP_I4(16, 2, 4, 4)
		K3_VMADOTU_HP_I4(17, 2, 5, 5)
		K3_VMADOTU_HP_I4(18, 2, 6, 6)
		K3_VMADOTU_HP_I4(19, 2, 7, 7)

		"flw        f0,  0(t3)                     \n\t"
		"flw        f1,  4(t3)                     \n\t"
		"flw        f2,  8(t3)                     \n\t"
		"flw        f3, 12(t3)                     \n\t"
		"flw        f4, 16(t3)                     \n\t"
		"flw        f5, 20(t3)                     \n\t"
		"flw        f6, 24(t3)                     \n\t"
		"flw        f7, 28(t3)                     \n\t"
		"addi       t3, t3, 320                    \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfnmsac.vf v24, f0, v15                   \n\t"
		"vfnmsac.vf v25, f1, v15                   \n\t"
		"vfnmsac.vf v26, f2, v15                   \n\t"
		"vfnmsac.vf v27, f3, v15                   \n\t"
		"vfnmsac.vf v28, f4, v15                   \n\t"
		"vfnmsac.vf v29, f5, v15                   \n\t"
		"vfnmsac.vf v30, f6, v15                   \n\t"
		"vfnmsac.vf v31, f7, v15                   \n\t"

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(12, 16, 17, 1)
		K3_VPACK(14, 18, 19, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"
		"mv         %[pa], t3                      \n\t"

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v24, f0, v0                    \n\t"
		"vfmacc.vf  v25, f1, v1                    \n\t"
		"vfmacc.vf  v26, f2, v2                    \n\t"
		"vfmacc.vf  v27, f3, v3                    \n\t"
		"vfmacc.vf  v28, f4, v4                    \n\t"
		"vfmacc.vf  v29, f5, v5                    \n\t"
		"vfmacc.vf  v30, f6, v6                    \n\t"
		"vfmacc.vf  v31, f7, v7                    \n\t"

		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [bc] "+r"(bcnt)
		: [yp] "r"(y8), [nv] "r"(n_valid)
		: "t0", "t1", "t3", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fa0", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}
#endif

typedef struct {
	const k3ai_q4k_ime2_tile_t *tiles;
	const q4k_hp_a8_blk_t      *a_hp;
	const k3ai_block_q8_k_t    *x;
	float                      *y;
	int                         batch;
	int                         out_dim;
	int                         nb;
	int                         n8;
} q4k_hp_ctx_t;

static void q4k_hp_1d_worker(void *arg, int s0, int s1)
{
	const q4k_hp_ctx_t *c = (const q4k_hp_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			const k3ai_q4k_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
			for (int g = 0; g < c->n8; g++) {
				const int m0 = g * 8;
				const int rem = c->batch - m0;
				float *y8[8];
				for (int r = 0; r < 8; r++)
					y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
				q4k_repacked_m8_hp_ime2(st, c->a_hp + (size_t)g * (size_t)c->nb, y8, c->nb, nv);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < c->batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)c->nb;
		float *ym = c->y + (size_t)m * (size_t)c->out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			q4k_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks, xm, ym + col0, c->nb, nv);
		}
	}
}

static void q4k_hp_2d_worker(void *arg, int t0, int t1)
{
	const q4k_hp_ctx_t *c = (const q4k_hp_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
	const int n8 = c->n8;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		for (int t = t0; t < t1; t++) {
			int s = t / n8;
			int g = t - s * n8;
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			const int m0 = g * 8;
			const int rem = c->batch - m0;
			float *y8[8];
			for (int r = 0; r < 8; r++)
				y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
			q4k_repacked_m8_hp_ime2(c->tiles + (size_t)s * (size_t)k_subblks,
						c->a_hp + (size_t)g * (size_t)c->nb, y8, c->nb, nv);
		}
		return;
	}
#endif
	for (int t = t0; t < t1; t++) {
		int s = t / n8;
		int g = t - s * n8;
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
		int m0 = g * 8;
		int m1 = (m0 + 8 <= c->batch) ? (m0 + 8) : c->batch;
		for (int m = m0; m < m1; m++)
			q4k_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						  c->x + (size_t)m * (size_t)c->nb,
						  c->y + (size_t)m * (size_t)c->out_dim + col0,
						  c->nb, nv);
	}
}

void k3ai_q4k_gemm_repacked_hp_ime2(const void *w_repacked,
				    const void *a_packed,
				    const k3ai_block_q8_k_t *x_q8k_rows,
				    float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q4k_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	int nb = k / K3AI_QK_K;
	int n8 = (batch + 7) / 8;
	if (a_packed && batch >= 5) {
		q4k_hp_ctx_t ctx = {
			(const k3ai_q4k_ime2_tile_t *)w_repacked,
			(const q4k_hp_a8_blk_t *)a_packed,
			x_q8k_rows, y, batch, out_dim, nb, n8
		};
		if (n_strips < 8 && n8 > 1)
			k3ai_parallel_for(n_strips * n8, 1, q4k_hp_2d_worker, &ctx);
		else
			k3ai_parallel_for(n_strips, 1, q4k_hp_1d_worker, &ctx);
		return;
	}
	k3ai_q4k_gemm_repacked_ime2(w_repacked, x_q8k_rows, y, batch, out_dim, k);
}

/* ==================== 8. Q5_K / Q8_0 vmadot.hp i8 M=8 Prefill GEMM ==================== */

typedef struct __attribute__((aligned(64))) {
	float    dxsum[8];      /* offset   0:  32B = xb->d * (bsums[2j] + bsums[2j+1]) */
	uint32_t pad[8];        /* offset  32:  32B */
	int8_t   qs0[8][16];    /* offset  64: 128B */
	int8_t   qs1[8][16];    /* offset 192: 128B */
} q8_hp_a8_sub_t;               /* 320 bytes */

typedef struct __attribute__((aligned(64))) {
	float          d4[8];   /* offset  0:   32B = 4.0f * xb->d[0..7] */
	uint32_t       pad[8];  /* offset 32:   32B */
	q8_hp_a8_sub_t sub[8];  /* offset 64: 2560B */
} q8_hp_a8_blk_t;               /* 2,624 bytes */

_Static_assert(sizeof(q8_hp_a8_blk_t) == 2624, "q8_hp_a8_blk_t must be 2624 bytes");

size_t k3ai_q8_pack_a_hp_bytes(int batch, int k)
{
	if (batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	return (size_t)((batch + 7) / 8) * (size_t)(k / K3AI_QK_K) * sizeof(q8_hp_a8_blk_t);
}

typedef struct {
	const k3ai_block_q8_k_t *x;
	q8_hp_a8_blk_t          *dst;
	int                      batch;
	int                      nb;
} q8_pack_a_hp_ctx_t;

static void q8_pack_a_hp_worker(void *arg, int idx0, int idx1)
{
	const q8_pack_a_hp_ctx_t *c = (const q8_pack_a_hp_ctx_t *)arg;
	const int batch = c->batch, nb = c->nb;
	for (int idx = idx0; idx < idx1; idx++) {
		const int g = idx / nb;
		const int b = idx - g * nb;
		const int gm = g * 8;
		const int rem = (gm + 8 <= batch) ? 8 : (batch - gm);
		q8_hp_a8_blk_t *blk = c->dst + (size_t)g * (size_t)nb + b;

		for (int r = 0; r < 8; r++) {
			const int mr = (r < rem) ? (gm + r) : gm;
			blk->d4[r] = 4.0f * c->x[(size_t)mr * (size_t)nb + b].d;
		}
		for (int j = 0; j < 8; j++) {
			for (int r = 0; r < 8; r++) {
				const int mr = (r < rem) ? (gm + r) : gm;
				const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
				blk->sub[j].dxsum[r] = xb->d * (float)((int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1]);
				copy16_bytes(blk->sub[j].qs0[r], xb->qs + j * 32);
				copy16_bytes(blk->sub[j].qs1[r], xb->qs + j * 32 + 16);
			}
		}
	}
}

void k3ai_q8_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			   void *a_packed, int batch, int k)
{
	if (!x_q8k_rows || !a_packed || batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	q8_pack_a_hp_ctx_t ctx = { x_q8k_rows, (q8_hp_a8_blk_t *)a_packed, batch, nb };
	k3ai_parallel_for(n8 * nb, 1, q8_pack_a_hp_worker, &ctx);
}

#ifdef __riscv_vector
static void q8_repacked_m8_hp_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				   const q8_hp_a8_blk_t *a8,
				   float *const y8[8], int nb, int n_valid, int has_min)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa = (const uint8_t *)a8;
	int bcnt = nb;

	__asm__ volatile(
		"li         t0, 0x3400                     \n\t" /* FP16 0.25 */
		"fmv.h.x    fa0, t0                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"

		"1:                                        \n\t"
		"vsetvli    t0, zero, e16, m4, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"addi       t3, %[pa], 64                  \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t" /* h0 = d[0..31] */
		"vfmul.vf   v0,  v12, fa0                  \n\t" /* v0[0..31] = 0.25 * d */
		"beqz       %[hm], 3f                      \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v14, 0(t1)                     \n\t" /* h1 = m[0..31] */
		"vfwcvt.f.f.v v15, v14                     \n\t"
		"3:                                        \n\t"

		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       t1, %[pb], 640                 \n\t"
		"vl4r.v     v8, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 1152             \n\t"
		"addi       t1, t3, 64                     \n\t"
		"vl1r.v     v2, 0(t1)                      \n\t"
		"addi       t1, t3, 192                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"

		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VMADOT_HP_I8(16, 2, 4, 0)
		K3_VMADOT_HP_I8(17, 2, 5, 1)
		K3_VMADOT_HP_I8(18, 2, 6, 2)
		K3_VMADOT_HP_I8(19, 2, 7, 3)
		K3_VMADOT_HP_I8(16, 3, 8, 0)
		K3_VMADOT_HP_I8(17, 3, 9, 1)
		K3_VMADOT_HP_I8(18, 3, 10, 2)
		K3_VMADOT_HP_I8(19, 3, 11, 3)

		"beqz       %[hm], 4f                      \n\t"
		"flw        f0,  0(t3)                     \n\t"
		"flw        f1,  4(t3)                     \n\t"
		"flw        f2,  8(t3)                     \n\t"
		"flw        f3, 12(t3)                     \n\t"
		"flw        f4, 16(t3)                     \n\t"
		"flw        f5, 20(t3)                     \n\t"
		"flw        f6, 24(t3)                     \n\t"
		"flw        f7, 28(t3)                     \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfnmsac.vf v24, f0, v15                   \n\t"
		"vfnmsac.vf v25, f1, v15                   \n\t"
		"vfnmsac.vf v26, f2, v15                   \n\t"
		"vfnmsac.vf v27, f3, v15                   \n\t"
		"vfnmsac.vf v28, f4, v15                   \n\t"
		"vfnmsac.vf v29, f5, v15                   \n\t"
		"vfnmsac.vf v30, f6, v15                   \n\t"
		"vfnmsac.vf v31, f7, v15                   \n\t"
		"4:                                        \n\t"

		"addi       t3, t3, 320                    \n\t"
		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(12, 16, 17, 1)
		K3_VPACK(14, 18, 19, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"
		"mv         %[pa], t3                      \n\t"

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v24, f0, v0                    \n\t"
		"vfmacc.vf  v25, f1, v1                    \n\t"
		"vfmacc.vf  v26, f2, v2                    \n\t"
		"vfmacc.vf  v27, f3, v3                    \n\t"
		"vfmacc.vf  v28, f4, v4                    \n\t"
		"vfmacc.vf  v29, f5, v5                    \n\t"
		"vfmacc.vf  v30, f6, v6                    \n\t"
		"vfmacc.vf  v31, f7, v7                    \n\t"

		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [bc] "+r"(bcnt)
		: [yp] "r"(y8), [nv] "r"(n_valid), [hm] "r"(has_min)
		: "t0", "t1", "t3", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fa0", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}

/* Q8_0 / Q8-repacked M=16 vmadot.hp Prefill GEMM: 2x B reuse (1024B shared across 16 rows!) */
static void q8_repacked_m16_hp_ime2(const k3ai_q8_ime2_tile_t *strip_tiles,
				    const q8_hp_a8_blk_t *a0,
				    const q8_hp_a8_blk_t *a1,
				    float *const y16[16], int nb, int n_valid, int has_min)
{
	const uint8_t *pb = (const uint8_t *)strip_tiles;
	const uint8_t *pa0 = (const uint8_t *)a0;
	const uint8_t *pa1 = (const uint8_t *)a1;
	int bcnt = nb;
	float c_hi[8][32] __attribute__((aligned(64)));

	__asm__ volatile(
		"li         t0, 0x3400                     \n\t" /* FP16 0.25 */
		"fmv.h.x    fa0, t0                        \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"vse32.v    v24, 0(%[chi])                 \n\t"

		"1:                                        \n\t"
		"vsetvli    t0, zero, e16, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t" /* zero v16..v23 */
		"addi       t3, %[pa0], 64                 \n\t"
		"addi       t4, %[pa1], 64                 \n\t"
		"li         t5, 8                          \n\t"

		"2:                                        \n\t"
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v12, 0(%[pb])                  \n\t"
		"vfmul.vf   v0,  v12, fa0                  \n\t"
		"beqz       %[hm], 3f                      \n\t"
		"addi       t1, %[pb], 64                  \n\t"
		"vle16.v    v14, 0(t1)                     \n\t"
		"vfwcvt.f.f.v v15, v14                     \n\t"
		"3:                                        \n\t"

		"addi       t1, %[pb], 128                 \n\t"
		"vl4r.v     v4, 0(t1)                      \n\t"
		"addi       t1, %[pb], 640                 \n\t"
		"vl4r.v     v8, 0(t1)                      \n\t"
		"addi       %[pb], %[pb], 1152             \n\t"

		/* Rows 0..7 (a0) -> v16..v19 */
		"addi       t1, t3, 64                     \n\t"
		"vl1r.v     v2, 0(t1)                      \n\t"
		"addi       t1, t3, 192                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VMADOT_HP_I8(16, 2, 4, 0)
		K3_VMADOT_HP_I8(17, 2, 5, 1)
		K3_VMADOT_HP_I8(18, 2, 6, 2)
		K3_VMADOT_HP_I8(19, 2, 7, 3)
		K3_VMADOT_HP_I8(16, 3, 8, 0)
		K3_VMADOT_HP_I8(17, 3, 9, 1)
		K3_VMADOT_HP_I8(18, 3, 10, 2)
		K3_VMADOT_HP_I8(19, 3, 11, 3)

		/* Rows 8..15 (a1) -> v20..v23 reusing SAME v4..v11 & v0! */
		"addi       t1, t4, 64                     \n\t"
		"vl1r.v     v2, 0(t1)                      \n\t"
		"addi       t1, t4, 192                    \n\t"
		"vl1r.v     v3, 0(t1)                      \n\t"
		K3_VMADOT_HP_I8(20, 2, 4, 0)
		K3_VMADOT_HP_I8(21, 2, 5, 1)
		K3_VMADOT_HP_I8(22, 2, 6, 2)
		K3_VMADOT_HP_I8(23, 2, 7, 3)
		K3_VMADOT_HP_I8(20, 3, 8, 0)
		K3_VMADOT_HP_I8(21, 3, 9, 1)
		K3_VMADOT_HP_I8(22, 3, 10, 2)
		K3_VMADOT_HP_I8(23, 3, 11, 3)

		"beqz       %[hm], 4f                      \n\t"
		"flw        f0,  0(t3)                     \n\t"
		"flw        f1,  4(t3)                     \n\t"
		"flw        f2,  8(t3)                     \n\t"
		"flw        f3, 12(t3)                     \n\t"
		"flw        f4, 16(t3)                     \n\t"
		"flw        f5, 20(t3)                     \n\t"
		"flw        f6, 24(t3)                     \n\t"
		"flw        f7, 28(t3)                     \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfnmsac.vf v24, f0, v15                   \n\t"
		"vfnmsac.vf v25, f1, v15                   \n\t"
		"vfnmsac.vf v26, f2, v15                   \n\t"
		"vfnmsac.vf v27, f3, v15                   \n\t"
		"vfnmsac.vf v28, f4, v15                   \n\t"
		"vfnmsac.vf v29, f5, v15                   \n\t"
		"vfnmsac.vf v30, f6, v15                   \n\t"
		"vfnmsac.vf v31, f7, v15                   \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v4, 0(%[chi])                  \n\t"
		"flw        f0,  0(t4)                     \n\t"
		"flw        f1,  4(t4)                     \n\t"
		"flw        f2,  8(t4)                     \n\t"
		"flw        f3, 12(t4)                     \n\t"
		"flw        f4, 16(t4)                     \n\t"
		"flw        f5, 20(t4)                     \n\t"
		"flw        f6, 24(t4)                     \n\t"
		"flw        f7, 28(t4)                     \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfnmsac.vf v4,  f0, v15                   \n\t"
		"vfnmsac.vf v5,  f1, v15                   \n\t"
		"vfnmsac.vf v6,  f2, v15                   \n\t"
		"vfnmsac.vf v7,  f3, v15                   \n\t"
		"vfnmsac.vf v8,  f4, v15                   \n\t"
		"vfnmsac.vf v9,  f5, v15                   \n\t"
		"vfnmsac.vf v10, f6, v15                   \n\t"
		"vfnmsac.vf v11, f7, v15                   \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v4, 0(%[chi])                  \n\t"
		"4:                                        \n\t"

		"addi       t3, t3, 320                    \n\t"
		"addi       t4, t4, 320                    \n\t"
		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Flush rows 0..7 (v16..v19) -> v24..v31 */
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(12, 16, 17, 1)
		K3_VPACK(14, 18, 19, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa0])                 \n\t"
		"flw        f1,  4(%[pa0])                 \n\t"
		"flw        f2,  8(%[pa0])                 \n\t"
		"flw        f3, 12(%[pa0])                 \n\t"
		"flw        f4, 16(%[pa0])                 \n\t"
		"flw        f5, 20(%[pa0])                 \n\t"
		"flw        f6, 24(%[pa0])                 \n\t"
		"flw        f7, 28(%[pa0])                 \n\t"
		"mv         %[pa0], t3                     \n\t"

		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v24, f0, v0                    \n\t"
		"vfmacc.vf  v25, f1, v1                    \n\t"
		"vfmacc.vf  v26, f2, v2                    \n\t"
		"vfmacc.vf  v27, f3, v3                    \n\t"
		"vfmacc.vf  v28, f4, v4                    \n\t"
		"vfmacc.vf  v29, f5, v5                    \n\t"
		"vfmacc.vf  v30, f6, v6                    \n\t"
		"vfmacc.vf  v31, f7, v7                    \n\t"

		/* Flush rows 8..15 (v20..v23) -> c_hi */
		"vsetvli    t0, zero, e16, m1, ta, ma      \n\t"
		K3_VPACK(12, 20, 21, 1)
		K3_VPACK(14, 22, 23, 1)
		K3_VPACK(16, 12, 14, 2)
		K3_VPACK(18, 13, 15, 2)
		K3_VPACK(8,  16, 16, 3)
		K3_VPACK(10, 17, 17, 3)
		K3_VPACK(12, 18, 18, 3)
		K3_VPACK(14, 19, 19, 3)

		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vfwcvt.f.f.v v0, v8                       \n\t"
		"vfwcvt.f.f.v v1, v9                       \n\t"
		"vfwcvt.f.f.v v2, v10                      \n\t"
		"vfwcvt.f.f.v v3, v11                      \n\t"
		"vfwcvt.f.f.v v4, v12                      \n\t"
		"vfwcvt.f.f.v v5, v13                      \n\t"
		"vfwcvt.f.f.v v6, v14                      \n\t"
		"vfwcvt.f.f.v v7, v15                      \n\t"

		"flw        f0,  0(%[pa1])                 \n\t"
		"flw        f1,  4(%[pa1])                 \n\t"
		"flw        f2,  8(%[pa1])                 \n\t"
		"flw        f3, 12(%[pa1])                 \n\t"
		"flw        f4, 16(%[pa1])                 \n\t"
		"flw        f5, 20(%[pa1])                 \n\t"
		"flw        f6, 24(%[pa1])                 \n\t"
		"flw        f7, 28(%[pa1])                 \n\t"
		"mv         %[pa1], t4                     \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v8, 0(%[chi])                  \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v8,  f0, v0                    \n\t"
		"vfmacc.vf  v9,  f1, v1                    \n\t"
		"vfmacc.vf  v10, f2, v2                    \n\t"
		"vfmacc.vf  v11, f3, v3                    \n\t"
		"vfmacc.vf  v12, f4, v4                    \n\t"
		"vfmacc.vf  v13, f5, v5                    \n\t"
		"vfmacc.vf  v14, f6, v6                    \n\t"
		"vfmacc.vf  v15, f7, v7                    \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v8, 0(%[chi])                  \n\t"

		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,   0(%[yp])                 \n\t"
		"vse32.v    v24, 0(t1)                     \n\t"
		"ld         t1,   8(%[yp])                 \n\t"
		"vse32.v    v25, 0(t1)                     \n\t"
		"ld         t1,  16(%[yp])                 \n\t"
		"vse32.v    v26, 0(t1)                     \n\t"
		"ld         t1,  24(%[yp])                 \n\t"
		"vse32.v    v27, 0(t1)                     \n\t"
		"ld         t1,  32(%[yp])                 \n\t"
		"vse32.v    v28, 0(t1)                     \n\t"
		"ld         t1,  40(%[yp])                 \n\t"
		"vse32.v    v29, 0(t1)                     \n\t"
		"ld         t1,  48(%[yp])                 \n\t"
		"vse32.v    v30, 0(t1)                     \n\t"
		"ld         t1,  56(%[yp])                 \n\t"
		"vse32.v    v31, 0(t1)                     \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v8, 0(%[chi])                  \n\t"
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  64(%[yp])                 \n\t"
		"vse32.v    v8,  0(t1)                     \n\t"
		"ld         t1,  72(%[yp])                 \n\t"
		"vse32.v    v9,  0(t1)                     \n\t"
		"ld         t1,  80(%[yp])                 \n\t"
		"vse32.v    v10, 0(t1)                     \n\t"
		"ld         t1,  88(%[yp])                 \n\t"
		"vse32.v    v11, 0(t1)                     \n\t"
		"ld         t1,  96(%[yp])                 \n\t"
		"vse32.v    v12, 0(t1)                     \n\t"
		"ld         t1, 104(%[yp])                 \n\t"
		"vse32.v    v13, 0(t1)                     \n\t"
		"ld         t1, 112(%[yp])                 \n\t"
		"vse32.v    v14, 0(t1)                     \n\t"
		"ld         t1, 120(%[yp])                 \n\t"
		"vse32.v    v15, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa0] "+r"(pa0), [pa1] "+r"(pa1), [bc] "+r"(bcnt)
		: [yp] "r"(y16), [chi] "r"(c_hi), [nv] "r"(n_valid), [hm] "r"(has_min)
		: "t0", "t1", "t3", "t4", "t5",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fa0", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
}
#endif

typedef struct {
	const k3ai_q8_ime2_tile_t *tiles;
	const q8_hp_a8_blk_t      *a_hp;
	const k3ai_block_q8_k_t   *x;
	float                     *y;
	int                        batch;
	int                        out_dim;
	int                        nb;
	int                        n8;
	int                        has_min;
} q8_hp_ctx_t;

static void q8_hp_1d_worker(void *arg, int s0, int s1)
{
	const q8_hp_ctx_t *c = (const q8_hp_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
			int g = 0;
			for (; g + 1 < c->n8; g += 2) {
				const int m0 = g * 8;
				const int rem = c->batch - m0;
				float *y16[16];
				for (int r = 0; r < 16; r++)
					y16[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
				q8_repacked_m16_hp_ime2(st,
							c->a_hp + (size_t)g * (size_t)c->nb,
							c->a_hp + (size_t)(g + 1) * (size_t)c->nb,
							y16, c->nb, nv, c->has_min);
			}
			for (; g < c->n8; g++) {
				const int m0 = g * 8;
				const int rem = c->batch - m0;
				float *y8[8];
				for (int r = 0; r < 8; r++)
					y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
				q8_repacked_m8_hp_ime2(st, c->a_hp + (size_t)g * (size_t)c->nb,
						       y8, c->nb, nv, c->has_min);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < c->batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)c->nb;
		float *ym = c->y + (size_t)m * (size_t)c->out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			q8_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						 xm, ym + col0, c->nb, nv, 1);
		}
	}
}

static void q8_hp_2d_worker(void *arg, int t0, int t1)
{
	const q8_hp_ctx_t *c = (const q8_hp_ctx_t *)arg;
	const int k_subblks = c->nb * 8;
	const int ng = (c->n8 + 1) / 2;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a_hp) {
		float dummy[32] __attribute__((aligned(64)));
		for (int t = t0; t < t1; t++) {
			int s = t / ng;
			int g = (t - s * ng) * 2;
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
			const k3ai_q8_ime2_tile_t *st = c->tiles + (size_t)s * (size_t)k_subblks;
			if (g + 1 < c->n8) {
				const int m0 = g * 8;
				const int rem = c->batch - m0;
				float *y16[16];
				for (int r = 0; r < 16; r++)
					y16[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
				q8_repacked_m16_hp_ime2(st,
							c->a_hp + (size_t)g * (size_t)c->nb,
							c->a_hp + (size_t)(g + 1) * (size_t)c->nb,
							y16, c->nb, nv, c->has_min);
			} else {
				const int m0 = g * 8;
				const int rem = c->batch - m0;
				float *y8[8];
				for (int r = 0; r < 8; r++)
					y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)c->out_dim + col0) : dummy;
				q8_repacked_m8_hp_ime2(st, c->a_hp + (size_t)g * (size_t)c->nb,
						       y8, c->nb, nv, c->has_min);
			}
		}
		return;
	}
#endif
	for (int t = t0; t < t1; t++) {
		int s = t / ng;
		int g = (t - s * ng) * 2;
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= c->out_dim) ? 32 : (c->out_dim - col0);
		int m0 = g * 8;
		int m1 = (m0 + 16 <= c->batch) ? (m0 + 16) : c->batch;
		for (int m = m0; m < m1; m++)
			q8_repacked_m1_strip_ref(c->tiles + (size_t)s * (size_t)k_subblks,
						 c->x + (size_t)m * (size_t)c->nb,
						 c->y + (size_t)m * (size_t)c->out_dim + col0,
						 c->nb, nv, 1);
	}
}

void k3ai_q8_gemm_repacked_hp_ime2(const void *w_repacked,
				   const void *a_packed,
				   const k3ai_block_q8_k_t *x_q8k_rows,
				   float *y, int batch, int out_dim, int k, int has_min)
{
	if (!w_repacked || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q8_gemv_repacked_ime2(w_repacked, x_q8k_rows, y, out_dim, k, 1);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	int nb = k / K3AI_QK_K;
	int n8 = (batch + 7) / 8;
	if (a_packed && batch >= 5) {
		q8_hp_ctx_t ctx = {
			(const k3ai_q8_ime2_tile_t *)w_repacked,
			(const q8_hp_a8_blk_t *)a_packed,
			x_q8k_rows, y, batch, out_dim, nb, n8, has_min
		};
		int ng = (n8 + 1) / 2;
		if (n_strips < 8 && ng > 1)
			k3ai_parallel_for(n_strips * ng, 1, q8_hp_2d_worker, &ctx);
		else
			k3ai_parallel_for(n_strips, 1, q8_hp_1d_worker, &ctx);
		return;
	}
	k3ai_q8_gemm_repacked_ime2(w_repacked, x_q8k_rows, y, batch, out_dim, k, 1);
}

/* ==================== 9. Compact 5-bit Q5_K IME2 (5,760B = -37.5% DRAM, 100% Linear!) ==================== */

typedef struct __attribute__((aligned(64))) {
	uint8_t  sc[8][32];       /* offset    0:  256B — 6-bit unsigned scales for j=0..7 (stays in L1D across Pass 0 & 1!) */
	uint8_t  qh0[4][128];     /* offset  256:  512B — K=0..15 high bits (bit j = subblock j) */
	uint8_t  ql0[4][4][128];  /* offset  768: 2048B — K=0..15 low nibbles for g=0..3 */
	uint8_t  qh1[4][128];     /* offset 2816:  512B — K=16..31 high bits (bit j = subblock j) */
	uint8_t  ql1[4][4][128];  /* offset 3328: 2048B — K=16..31 low nibbles for g=0..3 */
	uint8_t  mn[8][32];       /* offset 5376:  256B — 6-bit unsigned mins for j=0..7 */
	uint16_t d[32];           /* offset 5632:   64B — FP16 superblock scale for 32 rows */
	uint16_t dmin[32];        /* offset 5696:   64B — FP16 superblock min scale for 32 rows */
} k3ai_q5k_sblk_t;                /* TOTAL: 5,760B = 180B/row (-37.5% vs 9,216B k3ai_q8_ime2_tile_t!) */

_Static_assert(sizeof(k3ai_q5k_sblk_t) == 5760, "k3ai_q5k_sblk_t must be 5760 bytes");

size_t k3ai_q5k_compact_repack_bytes(int m, int k)
{
	if (m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	size_t n_strips = (size_t)((m + 31) / 32);
	size_t nb = (size_t)(k / K3AI_QK_K);
	return n_strips * nb * sizeof(k3ai_q5k_sblk_t);
}

typedef struct {
	const k3ai_block_q5_k_t *src;
	k3ai_q5k_sblk_t         *dst;
	int                      m;
	int                      nb;
} q5k_compact_repack_ctx_t;

static void q5k_compact_repack_worker(void *arg, int s0, int s1)
{
	const q5k_compact_repack_ctx_t *c = (const q5k_compact_repack_ctx_t *)arg;
	const int m = c->m, nb = c->nb;

	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		k3ai_q5k_sblk_t *strip = c->dst + (size_t)s * (size_t)nb;
		for (int b = 0; b < nb; b++) {
			k3ai_q5k_sblk_t *sb = strip + b;
			if (row0 + 32 > m) {
				uint64_t *z = (uint64_t *)sb;
				for (size_t zi = 0; zi < sizeof(*sb) / 8; zi++)
					z[zi] = 0;
			}
			for (int r = 0; r < 32; r++) {
				const int row = row0 + r;
				if (row >= m)
					break;
				const k3ai_block_q5_k_t *bk = c->src + (size_t)row * (size_t)nb + b;
				const int grp = r >> 3;
				const int off = (r & 7) * 16;
				uint8_t sc[8], mn[8];
				qk_unpack_scales_mins_ime2(bk->scales, sc, mn);
				sb->d[r] = bk->d;
				sb->dmin[r] = bk->dmin;
				for (int j = 0; j < 8; j++) {
					sb->sc[j][r] = sc[j];
					sb->mn[j][r] = mn[j];
				}
				copy16_bytes(sb->qh0[grp] + off, bk->qh);
				copy16_bytes(sb->qh1[grp] + off, bk->qh + 16);
				for (int g = 0; g < 4; g++) {
					copy16_bytes(sb->ql0[g][grp] + off, bk->qs + g * 32);
					copy16_bytes(sb->ql1[g][grp] + off, bk->qs + g * 32 + 16);
				}
			}
		}
	}
}

void k3ai_q5k_compact_repack_ime2(const void *w_q5k, void *w_repacked, int m, int k)
{
	if (!w_q5k || !w_repacked || m <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n_strips = (m + 31) / 32;
	q5k_compact_repack_ctx_t ctx = {
		(const k3ai_block_q5_k_t *)w_q5k,
		(k3ai_q5k_sblk_t *)w_repacked,
		m, k / K3AI_QK_K
	};
	k3ai_parallel_for(n_strips, 1, q5k_compact_repack_worker, &ctx);
}

typedef struct __attribute__((aligned(64))) {
	float    d[8];              /* offset    0:   32B */
	int32_t  xsum[8][8];        /* offset   32:  256B = bsums[2j] + bsums[2j+1] */
	uint32_t pad[8];            /* offset  288:   32B */
	int8_t   qs0[8][8][16];     /* offset  320: 1024B — Pass 0 (K=0..15) */
	int8_t   qs1[8][8][16];     /* offset 1344: 1024B — Pass 1 (K=16..31) */
} q5k_compact_a8_blk_t;             /* TOTAL: 2,368B */

_Static_assert(sizeof(q5k_compact_a8_blk_t) == 2368, "q5k_compact_a8_blk_t must be 2368 bytes");

size_t k3ai_q5k_compact_pack_a_bytes(int batch, int k)
{
	if (batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return 0;
	return (size_t)((batch + 7) / 8) * (size_t)(k / K3AI_QK_K) * sizeof(q5k_compact_a8_blk_t);
}

typedef struct {
	const k3ai_block_q8_k_t *x;
	q5k_compact_a8_blk_t    *dst;
	int                      batch;
	int                      nb;
} q5k_compact_pack_a_ctx_t;

static void q5k_compact_pack_a_worker(void *arg, int idx0, int idx1)
{
	const q5k_compact_pack_a_ctx_t *c = (const q5k_compact_pack_a_ctx_t *)arg;
	const int batch = c->batch, nb = c->nb;
	for (int idx = idx0; idx < idx1; idx++) {
		const int g = idx / nb;
		const int b = idx - g * nb;
		const int gm = g * 8;
		const int rem = (gm + 8 <= batch) ? 8 : (batch - gm);
		q5k_compact_a8_blk_t *blk = c->dst + (size_t)g * (size_t)nb + b;

		for (int r = 0; r < 8; r++) {
			const int mr = (r < rem) ? (gm + r) : gm;
			const k3ai_block_q8_k_t *xb = c->x + (size_t)mr * (size_t)nb + b;
			blk->d[r] = xb->d;
			for (int j = 0; j < 8; j++) {
				blk->xsum[j][r] = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];
				copy16_bytes(blk->qs0[j][r], xb->qs + j * 32);
				copy16_bytes(blk->qs1[j][r], xb->qs + j * 32 + 16);
			}
		}
	}
}

void k3ai_q5k_compact_pack_a_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
				 void *a_packed, int batch, int k)
{
	if (!x_q8k_rows || !a_packed || batch <= 0 || k <= 0 || (k % K3AI_QK_K) != 0)
		return;
	int n8 = (batch + 7) / 8;
	int nb = k / K3AI_QK_K;
	q5k_compact_pack_a_ctx_t ctx = { x_q8k_rows, (q5k_compact_a8_blk_t *)a_packed, batch, nb };
	k3ai_parallel_for(n8 * nb, 1, q5k_compact_pack_a_worker, &ctx);
}

#ifdef __riscv_vector
/* 100% Linear Compact 5-bit Q5_K M=1 Decode GEMV (5,760B/sblk, exact INT32 sum_pos & sum_neg!) */
static void q5k_compact_m1_strip_ime2(const k3ai_q5k_sblk_t *strip_sblks,
				      const k3ai_block_q8_k_t *x_q8k,
				      float *y_dst, int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_sblks;
	const uint8_t *px = (const uint8_t *)x_q8k;
	int bcnt = nb;
	long m10 = 0x10;

	#define Q5K_M1_SUB(LO_OP, HI_OP, PRELOAD_NEXT) \
		"vsetvli    t0, zero, e8, m4, ta, ma       \n\t" \
		LO_OP \
		HI_OP \
		"vor.vv     v12, v12, v16                  \n\t" \
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t" \
		"vle8.v     v3,  0(t3)                     \n\t" \
		"addi       t3,  t3, 32                    \n\t" \
		"vle8.v     v24, 0(t6)                     \n\t" \
		"addi       t6,  t6, 32                    \n\t" \
		PRELOAD_NEXT \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		"vxor.vv    v16, v16, v16                  \n\t" \
		"vxor.vv    v18, v18, v18                  \n\t" \
		"vxor.vv    v20, v20, v20                  \n\t" \
		"vxor.vv    v22, v22, v22                  \n\t" \
		K3_VMADOT_I8(16, 3, 12) \
		K3_VMADOT_I8(18, 3, 13) \
		K3_VMADOT_I8(20, 3, 14) \
		K3_VMADOT_I8(22, 3, 15) \
		"vzext.vf4  v12, v24                       \n\t" \
		K3_VPACK(24, 16, 18, 2) \
		K3_VPACK(26, 20, 22, 2) \
		K3_VPACK(16, 24, 26, 3) \
		"vmacc.vv   v28, v12, v16                  \n\t"

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v2, 0                          \n\t"

		"1:                                        \n\t"
		"flw        f0, 0(%[px])                   \n\t"
		"mv         t2, %[pb]                      \n\t" /* sc[0..7] base (256B, L1D-hot) */
		"addi       %[pb], %[pb], 256              \n\t" /* qh0 (offset 256) */
		"addi       t3, %[px], 4                   \n\t" /* Pass 0: x->qs[0] */
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vmv.v.i    v28, 0                         \n\t" /* sum_pos */
		"vmv.v.i    v29, 0                         \n\t" /* sum_neg */
		"li         t5, 2                          \n\t" /* 2 passes: K=0..15 then K=16..31 */

		"2:                                        \n\t"
		"mv         t6, t2                         \n\t" /* reset sc ptr */
		"vl4r.v     v8, 0(%[pb])                   \n\t" /* qh0 or qh1 (512B) */
		"addi       %[pb], %[pb], 512              \n\t"
		"vl4r.v     v4, 0(%[pb])                   \n\t" /* ql[0] (512B) */
		"addi       %[pb], %[pb], 512              \n\t"
		"prefetch.r 512(%[pb])                     \n\t" /* ql[2] */
		"prefetch.r 640(%[pb])                     \n\t"
		"prefetch.r 768(%[pb])                     \n\t"
		"prefetch.r 896(%[pb])                     \n\t"

		/* g=0: j=0 (bit 0), j=1 (bit 1) */
		Q5K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 4 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 3 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t"
			   "prefetch.r 512(%[pb]) \n\t prefetch.r 640(%[pb]) \n\t"
			   "prefetch.r 768(%[pb]) \n\t prefetch.r 896(%[pb]) \n\t")

		/* g=1: j=2 (bit 2), j=3 (bit 3) */
		Q5K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 1 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t"
			   "prefetch.r 512(%[pb]) \n\t prefetch.r 640(%[pb]) \n\t"
			   "prefetch.r 768(%[pb]) \n\t prefetch.r 896(%[pb]) \n\t")

		/* g=2: j=4 (bit 4), j=5 (bit 5) */
		Q5K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vand.vx v16, v8, %[m10] \n\t",
			   "")
		Q5K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 1 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t"
			   "prefetch.r 512(%[pb]) \n\t prefetch.r 640(%[pb]) \n\t"
			   "prefetch.r 768(%[pb]) \n\t prefetch.r 896(%[pb]) \n\t")

		/* g=3: j=6 (bit 6), j=7 (bit 7) */
		Q5K_M1_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsrl.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M1_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 3 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")

		"addi       t3, %[px], 20                  \n\t" /* Pass 1: x->qs[16] */
		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Epilogue: %[pb] is now at mn[0] (offset 5376) */
		"addi       t4, %[px], 260                 \n\t" /* x->bsums[0] */
		"li         t5, 8                          \n\t"
		"3:                                        \n\t"
		"lh         t1, 0(t4)                      \n\t"
		"lh         t6, 2(t4)                      \n\t"
		"add        t1, t1, t6                     \n\t"
		"addi       t4, t4, 4                      \n\t"
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t"
		"vle8.v     v24, 0(%[pb])                  \n\t"
		"addi       %[pb], %[pb], 32               \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vzext.vf4  v12, v24                       \n\t"
		"vmacc.vx   v29, t1, v12                   \n\t"
		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 3b                         \n\t"

		/* %[pb] is now at sb->d[0..31] (offset 5632), followed by dmin (5696) */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t"
		"vle16.v    v1, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t" /* next superblock (5760)! */
		"vfwcvt.f.f.v v24, v0                      \n\t"
		"vfwcvt.f.f.v v25, v1                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfcvt.f.x.v  v26, v28                     \n\t"
		"vfcvt.f.x.v  v27, v29                     \n\t"
		"vfmul.vv     v26, v26, v24                \n\t"
		"vfnmsac.vv   v26, v25, v27                \n\t"
		"vfmacc.vf    v2,  f0,  v26                \n\t"

		"addi       %[px], %[px], 292              \n\t"
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"vse32.v    v2, 0(%[y])                    \n\t"
		: [pb] "+r"(pb), [px] "+r"(px), [bc] "+r"(bcnt)
		: [y] "r"(y_dst), [nv] "r"(n_valid), [m10] "r"(m10)
		: "t0", "t1", "t2", "t3", "t4", "t5", "t6", "f0", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29"
	);
	#undef Q5K_M1_SUB
}

/* Compact 5-bit Q5_K M=8 Prefill GEMM: 100% linear stream, exact INT32 sum_pos & sum_neg */
static void q5k_compact_m8_strip_ime2(const k3ai_q5k_sblk_t *strip_sblks,
				      const q5k_compact_a8_blk_t *a8,
				      float *const y8[8], int nb, int n_valid)
{
	const uint8_t *pb = (const uint8_t *)strip_sblks;
	const uint8_t *pa = (const uint8_t *)a8;
	int bcnt = nb;
	long m10 = 0x10;
	float acc[8][32] __attribute__((aligned(64)));

	#define Q5K_M8_SUB(LO_OP, HI_OP, PRELOAD_NEXT) \
		"vsetvli    t0, zero, e8, m4, ta, ma       \n\t" \
		LO_OP \
		HI_OP \
		"vor.vv     v12, v12, v16                  \n\t" \
		"vl1r.v     v3, 0(t3)                      \n\t" \
		"addi       t3, t3, 128                    \n\t" \
		PRELOAD_NEXT \
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t" \
		"vmv.v.i    v16, 0                         \n\t" \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		K3_VMADOT_I8(16, 3, 12) \
		K3_VMADOT_I8(18, 3, 13) \
		K3_VMADOT_I8(20, 3, 14) \
		K3_VMADOT_I8(22, 3, 15) \
		K3_VPACK(0,  16, 18, 2) \
		K3_VPACK(2,  20, 22, 2) \
		K3_VPACK(12, 17, 19, 2) \
		K3_VPACK(14, 21, 23, 2) \
		K3_VPACK(16, 0,  2,  3) \
		K3_VPACK(18, 1,  3,  3) \
		K3_VPACK(20, 12, 14, 3) \
		K3_VPACK(22, 13, 15, 3) \
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t" \
		"vle8.v     v0, 0(t6)                      \n\t" \
		"addi       t6, t6, 32                     \n\t" \
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t" \
		"vzext.vf4  v1, v0                         \n\t" \
		"vmacc.vv   v24, v1, v16                   \n\t" \
		"vmacc.vv   v25, v1, v17                   \n\t" \
		"vmacc.vv   v26, v1, v18                   \n\t" \
		"vmacc.vv   v27, v1, v19                   \n\t" \
		"vmacc.vv   v28, v1, v20                   \n\t" \
		"vmacc.vv   v29, v1, v21                   \n\t" \
		"vmacc.vv   v30, v1, v22                   \n\t" \
		"vmacc.vv   v31, v1, v23                   \n\t"

	__asm__ volatile(
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t"
		"vse32.v    v24, 0(%[acc])                 \n\t"

		"1:                                        \n\t"
		"mv         t2, %[pb]                      \n\t" /* sc[0..7] base */
		"addi       %[pb], %[pb], 256              \n\t" /* qh0 */
		"addi       t3, %[pa], 320                 \n\t" /* a8->qs0[0] */
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v24, 0                         \n\t" /* sum_pos[0..7] */
		"li         t5, 2                          \n\t" /* 2 passes: qs0 then qs1 */

		"2:                                        \n\t"
		"mv         t6, t2                         \n\t"
		"vl4r.v     v8, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 512              \n\t"
		"vl4r.v     v4, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 512              \n\t"

		Q5K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 4 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 3 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t")

		Q5K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsll.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsll.vi v16, v8, 1 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t")

		Q5K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vand.vx v16, v8, %[m10] \n\t",
			   "")
		Q5K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 1 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "vl4r.v v4, 0(%[pb]) \n\t addi %[pb], %[pb], 512 \n\t")

		Q5K_M8_SUB("vand.vi v12, v4, 15 \n\t",
			   "vsrl.vi v16, v8, 2 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")
		Q5K_M8_SUB("vsrl.vi v12, v4, 4 \n\t",
			   "vsrl.vi v16, v8, 3 \n\t vand.vx v16, v16, %[m10] \n\t",
			   "")

		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 2b                         \n\t"

		/* Compute sum_neg[0..7] into v16..v23 from sb->mn[0..7] and a8->xsum[0..7][0..7] */
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vmv.v.i    v16, 0                         \n\t"
		"addi       t4, %[pa], 32                  \n\t"
		"li         t5, 8                          \n\t"
		"3:                                        \n\t"
		"vsetvli    t0, zero, e8, mf4, ta, ma      \n\t"
		"vle8.v     v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 32               \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vzext.vf4  v1, v0                         \n\t"
		"lw         t1,  0(t4)                     \n\t"
		"vmacc.vx   v16, t1, v1                    \n\t"
		"lw         t1,  4(t4)                     \n\t"
		"vmacc.vx   v17, t1, v1                    \n\t"
		"lw         t1,  8(t4)                     \n\t"
		"vmacc.vx   v18, t1, v1                    \n\t"
		"lw         t1, 12(t4)                     \n\t"
		"vmacc.vx   v19, t1, v1                    \n\t"
		"lw         t1, 16(t4)                     \n\t"
		"vmacc.vx   v20, t1, v1                    \n\t"
		"lw         t1, 20(t4)                     \n\t"
		"vmacc.vx   v21, t1, v1                    \n\t"
		"lw         t1, 24(t4)                     \n\t"
		"vmacc.vx   v22, t1, v1                    \n\t"
		"lw         t1, 28(t4)                     \n\t"
		"vmacc.vx   v23, t1, v1                    \n\t"
		"addi       t4, t4, 32                     \n\t"
		"addi       t5, t5, -1                     \n\t"
		"bnez       t5, 3b                         \n\t"

		/* Epilogue: %[pb] at sb->d, then sb->dmin */
		"vsetvli    t0, zero, e16, mf2, ta, ma     \n\t"
		"vle16.v    v0, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t"
		"vle16.v    v2, 0(%[pb])                   \n\t"
		"addi       %[pb], %[pb], 64               \n\t"
		"vfwcvt.f.f.v v1, v0                       \n\t"
		"vfwcvt.f.f.v v3, v2                       \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vfcvt.f.x.v v24, v24                      \n\t"
		"vfcvt.f.x.v v16, v16                      \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmul.vv   v24, v24, v1                   \n\t"
		"vfmul.vv   v25, v25, v1                   \n\t"
		"vfmul.vv   v26, v26, v1                   \n\t"
		"vfmul.vv   v27, v27, v1                   \n\t"
		"vfmul.vv   v28, v28, v1                   \n\t"
		"vfmul.vv   v29, v29, v1                   \n\t"
		"vfmul.vv   v30, v30, v1                   \n\t"
		"vfmul.vv   v31, v31, v1                   \n\t"
		"vfnmsac.vv v24, v3, v16                   \n\t"
		"vfnmsac.vv v25, v3, v17                   \n\t"
		"vfnmsac.vv v26, v3, v18                   \n\t"
		"vfnmsac.vv v27, v3, v19                   \n\t"
		"vfnmsac.vv v28, v3, v20                   \n\t"
		"vfnmsac.vv v29, v3, v21                   \n\t"
		"vfnmsac.vv v30, v3, v22                   \n\t"
		"vfnmsac.vv v31, v3, v23                   \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v16, 0(%[acc])                 \n\t"
		"flw        f0,  0(%[pa])                  \n\t"
		"flw        f1,  4(%[pa])                  \n\t"
		"flw        f2,  8(%[pa])                  \n\t"
		"flw        f3, 12(%[pa])                  \n\t"
		"flw        f4, 16(%[pa])                  \n\t"
		"flw        f5, 20(%[pa])                  \n\t"
		"flw        f6, 24(%[pa])                  \n\t"
		"flw        f7, 28(%[pa])                  \n\t"
		"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
		"vfmacc.vf  v16, f0, v24                   \n\t"
		"vfmacc.vf  v17, f1, v25                   \n\t"
		"vfmacc.vf  v18, f2, v26                   \n\t"
		"vfmacc.vf  v19, f3, v27                   \n\t"
		"vfmacc.vf  v20, f4, v28                   \n\t"
		"vfmacc.vf  v21, f5, v29                   \n\t"
		"vfmacc.vf  v22, f6, v30                   \n\t"
		"vfmacc.vf  v23, f7, v31                   \n\t"
		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vse32.v    v16, 0(%[acc])                 \n\t"

		"mv         %[pa], t3                      \n\t" /* pa += 2368 */
		"addi       %[bc], %[bc], -1               \n\t"
		"bnez       %[bc], 1b                      \n\t"

		"vsetvli    t0, zero, e32, m8, ta, ma      \n\t"
		"vle32.v    v16, 0(%[acc])                 \n\t"
		"vsetvli    t0, %[nv], e32, m1, ta, ma     \n\t"
		"ld         t1,  0(%[yp])                  \n\t"
		"vse32.v    v16, 0(t1)                     \n\t"
		"ld         t1,  8(%[yp])                  \n\t"
		"vse32.v    v17, 0(t1)                     \n\t"
		"ld         t1, 16(%[yp])                  \n\t"
		"vse32.v    v18, 0(t1)                     \n\t"
		"ld         t1, 24(%[yp])                  \n\t"
		"vse32.v    v19, 0(t1)                     \n\t"
		"ld         t1, 32(%[yp])                  \n\t"
		"vse32.v    v20, 0(t1)                     \n\t"
		"ld         t1, 40(%[yp])                  \n\t"
		"vse32.v    v21, 0(t1)                     \n\t"
		"ld         t1, 48(%[yp])                  \n\t"
		"vse32.v    v22, 0(t1)                     \n\t"
		"ld         t1, 56(%[yp])                  \n\t"
		"vse32.v    v23, 0(t1)                     \n\t"
		: [pb] "+r"(pb), [pa] "+r"(pa), [bc] "+r"(bcnt)
		: [yp] "r"(y8), [acc] "r"(acc), [nv] "r"(n_valid), [m10] "r"(m10)
		: "t0", "t1", "t2", "t3", "t4", "t5", "t6",
		  "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "memory",
		  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
		  "v8", "v9", "v10", "v11", "v12", "v13", "v14", "v15",
		  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
		  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
	);
	#undef Q5K_M8_SUB
}
#endif /* __riscv_vector */

static void q5k_compact_m1_strip_ref(const k3ai_q5k_sblk_t *strip_sblks,
				     const k3ai_block_q8_k_t *x_q8k,
				     float *y_dst, int nb, int n_valid)
{
	float acc[32];
	for (int c = 0; c < n_valid; c++) acc[c] = 0.0f;
	for (int b = 0; b < nb; b++) {
		const k3ai_q5k_sblk_t *sb = strip_sblks + b;
		const k3ai_block_q8_k_t *xb = x_q8k + b;
		const float dx = xb->d;
		int32_t spos[32], sneg[32];
		for (int c = 0; c < n_valid; c++) { spos[c] = 0; sneg[c] = 0; }
		for (int g = 0; g < 4; g++) {
			for (int s = 0; s < 2; s++) {
				const int j = 2 * g + s;
				const int8_t *xq0 = xb->qs + j * 32;
				const int8_t *xq1 = xq0 + 16;
				const int32_t xsum = (int32_t)xb->bsums[2 * j] + (int32_t)xb->bsums[2 * j + 1];
				for (int c = 0; c < n_valid; c++) {
					const int grp = c >> 3;
					const int off = (c & 7) * 16;
					const uint8_t *pl0 = sb->ql0[g][grp] + off;
					const uint8_t *pl1 = sb->ql1[g][grp] + off;
					const uint8_t *ph0 = sb->qh0[grp] + off;
					const uint8_t *ph1 = sb->qh1[grp] + off;
					int32_t dot = 0;
					for (int l = 0; l < 16; l++) {
						uint8_t lo0 = s ? (pl0[l] >> 4) : (pl0[l] & 0x0Fu);
						uint8_t lo1 = s ? (pl1[l] >> 4) : (pl1[l] & 0x0Fu);
						uint8_t hi0 = ((ph0[l] >> j) & 1u) << 4;
						uint8_t hi1 = ((ph1[l] >> j) & 1u) << 4;
						dot += (int32_t)(lo0 | hi0) * (int32_t)xq0[l]
						     + (int32_t)(lo1 | hi1) * (int32_t)xq1[l];
					}
					spos[c] += (int32_t)sb->sc[j][c] * dot;
					sneg[c] += (int32_t)sb->mn[j][c] * xsum;
				}
			}
		}
		for (int c = 0; c < n_valid; c++) {
			acc[c] += dx * (k3ai_fp16_to_fp32(sb->d[c]) * (float)spos[c]
				      - k3ai_fp16_to_fp32(sb->dmin[c]) * (float)sneg[c]);
		}
	}
	for (int c = 0; c < n_valid; c++) y_dst[c] = acc[c];
}

typedef struct {
	const k3ai_q5k_sblk_t      *sblks;
	const q5k_compact_a8_blk_t *a8;
	const k3ai_block_q8_k_t    *x;
	float                      *y;
	int                         batch;
	int                         out_dim;
	int                         nb;
	int                         n8;
} q5k_compact_ctx_t;

static void q5k_compact_m1_worker(void *arg, int s0, int s1)
{
	const q5k_compact_ctx_t *c = (const q5k_compact_ctx_t *)arg;
#ifdef __riscv_vector
	const int use_ime2 = (k3ai_get_ime2() && __riscv_vlenb() == 128);
#endif
	for (int s = s0; s < s1; s++) {
		const int row0 = s * 32;
		const int nv = (row0 + 32 <= c->out_dim) ? 32 : (c->out_dim - row0);
		const k3ai_q5k_sblk_t *st = c->sblks + (size_t)s * (size_t)c->nb;
#ifdef __riscv_vector
		if (use_ime2)
			q5k_compact_m1_strip_ime2(st, c->x, c->y + row0, c->nb, nv);
		else
#endif
			q5k_compact_m1_strip_ref(st, c->x, c->y + row0, c->nb, nv);
	}
}

void k3ai_q5k_gemv_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k)
{
	if (!w_repacked || !x_q8k || !y || m <= 0 || k <= 0)
		return;
	int n_strips = (m + 31) / 32;
	q5k_compact_ctx_t ctx = {
		(const k3ai_q5k_sblk_t *)w_repacked, NULL, x_q8k, y, 1, m, k / K3AI_QK_K, 0
	};
	k3ai_parallel_for(n_strips, 1, q5k_compact_m1_worker, &ctx);
}

static void q5k_compact_gemm_1d_worker(void *arg, int s0, int s1)
{
	const q5k_compact_ctx_t *c = (const q5k_compact_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a8) {
		float dummy[32] __attribute__((aligned(64)));
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q5k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
			for (int g = 0; g < c->n8; g++) {
				const int m0 = g * 8;
				const int rem = batch - m0;
				float *y8[8];
				for (int r = 0; r < 8; r++)
					y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
				q5k_compact_m8_strip_ime2(st, c->a8 + (size_t)g * (size_t)nb, y8, nb, nv);
			}
		}
		return;
	}
#endif
	for (int m = 0; m < batch; m++) {
		const k3ai_block_q8_k_t *xm = c->x + (size_t)m * (size_t)nb;
		float *ym = c->y + (size_t)m * (size_t)out_dim;
		for (int s = s0; s < s1; s++) {
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q5k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
#ifdef __riscv_vector
			if (k3ai_get_ime2() && __riscv_vlenb() == 128)
				q5k_compact_m1_strip_ime2(st, xm, ym + col0, nb, nv);
			else
#endif
				q5k_compact_m1_strip_ref(st, xm, ym + col0, nb, nv);
		}
	}
}

static void q5k_compact_gemm_2d_worker(void *arg, int t0, int t1)
{
	const q5k_compact_ctx_t *c = (const q5k_compact_ctx_t *)arg;
	const int batch = c->batch, out_dim = c->out_dim, nb = c->nb;
	const int n8 = c->n8;
#ifdef __riscv_vector
	if (k3ai_get_ime2() && __riscv_vlenb() == 128 && c->a8) {
		float dummy[32] __attribute__((aligned(64)));
		for (int t = t0; t < t1; t++) {
			int s = t / n8;
			int g = t - s * n8;
			const int col0 = s * 32;
			const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
			const k3ai_q5k_sblk_t *st = c->sblks + (size_t)s * (size_t)nb;
			const int m0 = g * 8;
			const int rem = batch - m0;
			float *y8[8];
			for (int r = 0; r < 8; r++)
				y8[r] = (r < rem) ? (c->y + (size_t)(m0 + r) * (size_t)out_dim + col0) : dummy;
			q5k_compact_m8_strip_ime2(st, c->a8 + (size_t)g * (size_t)nb, y8, nb, nv);
		}
		return;
	}
#endif
	for (int t = t0; t < t1; t++) {
		int s = t / n8;
		int g = t - s * n8;
		const int col0 = s * 32;
		const int nv = (col0 + 32 <= out_dim) ? 32 : (out_dim - col0);
		int m0 = g * 8;
		int m1 = (m0 + 8 <= batch) ? (m0 + 8) : batch;
		for (int m = m0; m < m1; m++)
			q5k_compact_m1_strip_ref(c->sblks + (size_t)s * (size_t)nb,
						 c->x + (size_t)m * (size_t)nb,
						 c->y + (size_t)m * (size_t)out_dim + col0,
						 nb, nv);
	}
}

void k3ai_q5k_gemm_compact_a_ime2(const void *w_repacked,
				  const void *a_packed,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q5k_gemv_compact_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	int n_strips = (out_dim + 31) / 32;
	int nb = k / K3AI_QK_K;
	int n8 = (batch + 7) / 8;
	q5k_compact_ctx_t ctx = {
		(const k3ai_q5k_sblk_t *)w_repacked,
		(const q5k_compact_a8_blk_t *)a_packed,
		x_q8k_rows, y, batch, out_dim, nb, n8
	};
	if (a_packed && n_strips < 8 && n8 > 1)
		k3ai_parallel_for(n_strips * n8, 1, q5k_compact_gemm_2d_worker, &ctx);
	else
		k3ai_parallel_for(n_strips, 1, q5k_compact_gemm_1d_worker, &ctx);
}

void k3ai_q5k_gemm_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k)
{
	if (!w_repacked || !x_q8k_rows || !y || batch <= 0 || out_dim <= 0 || k <= 0)
		return;
	if (batch == 1) {
		k3ai_q5k_gemv_compact_ime2(w_repacked, x_q8k_rows, y, out_dim, k);
		return;
	}
	if (batch >= 2 && k3ai_get_ime2() && (k % K3AI_QK_K) == 0) {
		size_t need = k3ai_q5k_compact_pack_a_bytes(batch, k);
		if (need <= 64u * 1024u) {
			uint8_t tmp[64 * 1024] __attribute__((aligned(64)));
			k3ai_q5k_compact_pack_a_q8k(x_q8k_rows, tmp, batch, k);
			k3ai_q5k_gemm_compact_a_ime2(w_repacked, tmp, x_q8k_rows, y, batch, out_dim, k);
			return;
		}
	}
	k3ai_q5k_gemm_compact_a_ime2(w_repacked, NULL, x_q8k_rows, y, batch, out_dim, k);
}
