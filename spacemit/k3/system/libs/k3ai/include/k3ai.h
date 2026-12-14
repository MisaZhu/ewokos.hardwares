/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 (X100 RVV 1.0 / VLEN=256 / Zfh+Zvfh) AI Operator Library
 *
 * Complete <=7B LLM operator coverage (Llama-3.2, Qwen2/2.5, Qwen3, Mistral,
 * Gemma/Gemma-2, Phi-3) aligned with EwokOS KUDA and llama.cpp RISC-V/SpacemiT:
 *   1. Quantized GEMV, 3-way fused QKV, Prefill GEMM & Row Dequant
 *      (Q4_K, Q5_K, Q6_K, Q8_0, Q4_0; Q8_K & Q8_0 activation quantizers)
 *   2. Dense GEMV & GEMM (FP32, FP32+bias, FP16-weight via Zvfh)
 *   3. Normalization & Residual Fusions (RMSNorm, Add+RMSNorm [1/N rows],
 *      LayerNorm, Gemma-2 rms_add & rms_add_scale_norm)
 *   4. Vectorized Activations & Fusions (Exp, SiLU, SiLU*Mul, GELU, GELU*Mul,
 *      Soft-capping tanh)
 *   5. Softmax, Causal Prefill/Decode GQA Attention (with Soft-Cap & Sliding
 *      Window) & FP16-KV Decode Attention (Zvfh)
 *   6. Rotary Position Embedding (RoPE standard & NeoX, single & multi-row)
 *   7. Elementwise, FP32<->FP16 Cast (Zvfh) & Reductions (vec_add, vec_mul,
 *      scale, bias, argmax)
 *
 * Freestanding C99 (zero libc/libm/pthread dependency inside libk3ai.a).
 * Optional multi-core execution via caller-provided parallel-for hook.
 */

#ifndef K3AI_H
#define K3AI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GGUF / llama.cpp / EwokOS KUDA quantization block geometries */
#define K3AI_QK_K  256
#define K3AI_QK4_0 32
#define K3AI_QK8_0 32

typedef struct __attribute__((packed)) {
	uint16_t d;           /* FP16 block scale */
	uint8_t  qs[16];      /* 32 x 4-bit weights (low nibbles 0..15, high 16..31) */
} k3ai_block_q4_0_t;      /* 18 bytes */

typedef struct __attribute__((packed)) {
	uint16_t d;           /* FP16 block scale */
	uint16_t m;           /* FP16 block min */
	uint8_t  qs[16];      /* 32 x 4-bit unsigned nibbles (lo=0..15, hi=16..31) */
} k3ai_block_q4_1_t;      /* 20 bytes */

typedef struct __attribute__((packed)) {
	uint16_t d;           /* FP16 block scale */
	int8_t   qs[32];      /* 32 x int8 weights/activations */
} k3ai_block_q8_0_t;      /* 34 bytes */

typedef struct __attribute__((packed)) {
	uint16_t d;           /* FP16 super-block scale */
	uint16_t dmin;        /* FP16 super-block min */
	uint8_t  scales[12];  /* 6-bit packed scales & mins */
	uint8_t  qs[128];     /* 4-bit weights (256 / 2) */
} k3ai_block_q4_k_t;      /* 144 bytes */

typedef struct __attribute__((packed)) {
	uint16_t d;           /* FP16 super-block scale */
	uint16_t dmin;        /* FP16 super-block min */
	uint8_t  scales[12];  /* 6-bit packed scales & mins */
	uint8_t  qh[32];      /* high 1-bit per weight */
	uint8_t  qs[128];     /* low 4-bits per weight */
} k3ai_block_q5_k_t;      /* 176 bytes */

typedef struct __attribute__((packed)) {
	uint8_t  ql[128];     /* low 4-bits per weight */
	uint8_t  qh[64];      /* high 2-bits per weight */
	int8_t   scales[16];  /* signed 8-bit scales (1 per 16 weights) */
	uint16_t d;           /* FP16 super-block scale */
} k3ai_block_q6_k_t;      /* 210 bytes */

typedef struct {
	float   d;            /* FP32 scale */
	int8_t  qs[256];      /* quantized activations */
	int16_t bsums[16];    /* sum of 16-element sub-blocks */
} k3ai_block_q8_k_t;      /* 292 bytes */

/*
 * Optional parallel-for execution callback for SMP (e.g. 8x SpacemiT X100).
 * Implementations invoke fn(ctx, start, end) across disjoint chunks covering
 * [0, total) and wait for all workers to complete before returning.
 */
typedef void (*k3ai_task_fn)(void *ctx, int start, int end);
typedef void (*k3ai_parallel_for_fn)(int total, int grain,
				     k3ai_task_fn fn, void *ctx,
				     void *pool_ctx);

typedef struct {
	k3ai_parallel_for_fn parallel_for;
	void                *pool_ctx;
} k3ai_exec_t;

/* Set/get process-default executor (NULL = single-threaded). */
void k3ai_set_executor(const k3ai_exec_t *exec);
const k3ai_exec_t *k3ai_get_executor(void);

/* Enable/query SpacemiT A100 IME2 matrix extension dispatch (default: 0).
 * Only takes effect when executing on VLEN=1024 (vlenb == 128) cores. */
void k3ai_set_ime2(int enable);
int  k3ai_get_ime2(void);

/* ---- 1. Activation Quantization & Quantized GEMV / GEMM / Dequant ---- */

/* Activation quantizers (ported from llama.cpp RISC-V / SpacemiT RVV) */
void k3ai_quantize_q8k_f32(const float *x, k3ai_block_q8_k_t *out, int k);
void k3ai_quantize_q8k_batch_f32(const float *x, k3ai_block_q8_k_t *out, int batch, int k);
void k3ai_quantize_q8_0_f32(const float *x, k3ai_block_q8_0_t *out, int k);

/* Single-token Decode GEMV: y[m] = W[m, k] * x[k] */
void k3ai_q4k_gemv_f32(const void *w_q4k, const float *x, float *y, int m, int k);
void k3ai_q4k_gemv_dual_f32(const void *w0_q4k, const void *w1_q4k,
			    const float *x, float *y0, float *y1, int m, int k);
void k3ai_q4k_gemv_q8k(const void *w_q4k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k);
void k3ai_q4k_gemv3_q8k(const void *w0_q4k, int m0, float *y0,
			const void *w1_q4k, int m1, float *y1,
			const void *w2_q4k, int m2, float *y2,
			const k3ai_block_q8_k_t *x_q8k, int k);

void k3ai_q5k_gemv_f32(const void *w_q5k, const float *x, float *y, int m, int k);
void k3ai_q5k_gemv_q8k(const void *w_q5k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k);

void k3ai_q6k_gemv_f32(const void *w_q6k, const float *x, float *y, int m, int k);
void k3ai_q6k_gemv_q8k(const void *w_q6k, const k3ai_block_q8_k_t *x_q8k,
		       float *y, int m, int k);
void k3ai_q6k_gemv3_q8k(const void *w0_q6k, int m0, float *y0,
			const void *w1_q6k, int m1, float *y1,
			const void *w2_q6k, int m2, float *y2,
			const k3ai_block_q8_k_t *x_q8k, int k);

void k3ai_q8_0_gemv_q8_0(const void *w_q8_0, const k3ai_block_q8_0_t *x_q8_0,
			 float *y, int m, int k);
void k3ai_q4_0_gemv_q8_0(const void *w_q4_0, const k3ai_block_q8_0_t *x_q8_0,
			 float *y, int m, int k);

/*
 * Quantized Prefill GEMM (batch M tokens sharing each loaded weight block):
 *   Y[batch, out_dim] = X_quant[batch, k] * W_quant[out_dim, k]^T
 *   x_q8k_rows / x_q8_0_rows: batch rows of quantized activations (stride = k/QK blocks)
 */
void k3ai_q4k_gemm_q8k(const void *w_q4k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k);
void k3ai_q5k_gemm_q8k(const void *w_q5k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k);
void k3ai_q6k_gemm_q8k(const void *w_q6k, const k3ai_block_q8_k_t *x_q8k_rows,
		       float *y, int batch, int out_dim, int k);
void k3ai_q8_0_gemm_q8_0(const void *w_q8_0, const k3ai_block_q8_0_t *x_q8_0_rows,
			 float *y, int batch, int out_dim, int k);
void k3ai_q4_0_gemm_q8_0(const void *w_q4_0, const k3ai_block_q8_0_t *x_q8_0_rows,
			 float *y, int batch, int out_dim, int k);

/* Q4_K / Q4_1 IME2 offline-repacked 32x32 tile (A100 native i4 K=32 format) */
typedef struct __attribute__((aligned(64))) {
	uint16_t d[32];       /* FP16 effective scale (blk.d * sc[j]) for 32 rows */
	uint16_t m[32];       /* FP16 effective min   (blk.dmin * mn[j]) for 32 rows */
	uint8_t  qs[4][128];  /* 4 x (8 rows x 32 nibbles = 128B): lo=even k, hi=odd k */
} k3ai_q4k_ime2_tile_t;       /* 640 bytes (10 cache lines) */

/* Dedicated Q4_0 IME2 32x32 tile: no m[32] (uses integer dot - 8*xsum), 576 B (-10% DRAM BW!) */
typedef struct __attribute__((aligned(64))) {
	uint16_t d[32];       /* FP16 scale for 32 rows */
	uint8_t  qs[4][128];  /* 4 x (8 rows x 32 nibbles = 128B): lo=even k, hi=odd k */
} k3ai_q4_0_ime2_tile_t;      /* 576 bytes (9 cache lines) */

/* Repack GGUF Q4_K / Q4_0 / Q4_1 [m, k] into A100 IME2 32x32 tiles for max-BW i4 GEMV/GEMM. */
size_t k3ai_q4k_repack_ime2_bytes(int m, int k);
size_t k3ai_q4_0_repack_ime2_bytes(int m, int k);
void   k3ai_q4k_repack_ime2(const void *w_q4k, void *w_repacked, int m, int k);
void   k3ai_q4_0_repack_ime2(const void *w_q4_0, void *w_repacked, int m, int k);
void   k3ai_q4_1_repack_ime2(const void *w_q4_1, void *w_repacked, int m, int k);
void   k3ai_q4_1_gemv_f32(const void *w_q4_1, const float *x, float *y, int m, int k);

/* Repacked Q4_K/Q4_1 & Q4_0 x Q8_K Decode GEMV (M=1), Fused 3-Way GEMV (1 barrier), Prefill GEMM */
void k3ai_q4k_gemv_repacked_ime2(const void *w_repacked,
				 const k3ai_block_q8_k_t *x_q8k,
				 float *y, int m, int k);
void k3ai_q4k_gemm_repacked_ime2(const void *w_repacked,
				 const k3ai_block_q8_k_t *x_q8k_rows,
				 float *y, int batch, int out_dim, int k);
size_t k3ai_q4k_pack_a_hp_bytes(int batch, int k);
void   k3ai_q4k_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			      void *a_packed, int batch, int k);
void   k3ai_q4k_gemm_repacked_hp_ime2(const void *w_repacked,
				      const void *a_packed,
				      const k3ai_block_q8_k_t *x_q8k_rows,
				      float *y, int batch, int out_dim, int k);
void k3ai_q4k_gemv3_repacked_ime2(const void *r0, int m0, float *y0,
				  const void *r1, int m1, float *y1,
				  const void *r2, int m2, float *y2,
				  const k3ai_block_q8_k_t *x_q8k, int k);
void k3ai_q4_0_gemv_repacked_ime2(const void *w_repacked,
				  const k3ai_block_q8_k_t *x_q8k,
				  float *y, int m, int k);
void k3ai_q4_0_gemm_repacked_ime2(const void *w_repacked,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k);
size_t k3ai_q4_0_pack_a_hp_bytes(int batch, int k);
void   k3ai_q4_0_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			       void *a_packed, int batch, int k);
void   k3ai_q4_0_gemm_repacked_hp_ime2(const void *w_repacked,
				       const void *a_packed,
				       const k3ai_block_q8_k_t *x_q8k_rows,
				       float *y, int batch, int out_dim, int k);
void k3ai_q4_0_gemv3_repacked_ime2(const void *r0, int m0, float *y0,
				   const void *r1, int m1, float *y1,
				   const void *r2, int m2, float *y2,
				   const k3ai_block_q8_k_t *x_q8k, int k);

/* Unified IME2 i8 32x32 tile (A100 native vmadot i8x8->i32) for Q6_K, Q5_K, Q8_0.
 *   mode=0 (Q6_K): h0=d_lo[32], h1=d_hi[32], acc += dx*(d_lo*dot0 + d_hi*dot1)
 *   mode=1 (Q5_K/Q8_0): h0=d[32], h1=m[32] (0 for Q8_0), acc += dx*(d*(dot0+dot1) - xsum*m) */
typedef struct __attribute__((aligned(64))) {
	uint16_t h0[32];
	uint16_t h1[32];
	int8_t   qs0[4][128];
	int8_t   qs1[4][128];
} k3ai_q8_ime2_tile_t;        /* 1,152 bytes (18 cache lines) */

size_t k3ai_q8_repack_ime2_bytes(int m, int k);
size_t k3ai_q6k_compact_repack_bytes(int m, int k);
size_t k3ai_q5k_compact_repack_bytes(int m, int k);
void   k3ai_q6k_repack_ime2(const void *w_q6k, void *w_repacked, int m, int k);
void   k3ai_q6k_compact_repack_ime2(const void *w_q6k, void *w_repacked, int m, int k);
void   k3ai_q5k_repack_ime2(const void *w_q5k, void *w_repacked, int m, int k);
void   k3ai_q5k_compact_repack_ime2(const void *w_q5k, void *w_repacked, int m, int k);
void   k3ai_q8_0_repack_ime2(const void *w_q8_0, void *w_repacked, int m, int k);

void k3ai_q6k_gemv_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k);
size_t k3ai_q6k_compact_pack_a_bytes(int batch, int k);
void   k3ai_q6k_compact_pack_a_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
				   void *a_packed, int batch, int k);
void k3ai_q6k_gemm_compact_a_ime2(const void *w_repacked,
				  const void *a_packed,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k);
void k3ai_q6k_gemm_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k);
size_t k3ai_q5k_compact_pack_a_bytes(int batch, int k);
void   k3ai_q5k_compact_pack_a_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
				   void *a_packed, int batch, int k);
void k3ai_q5k_gemv_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k);
void k3ai_q5k_gemm_compact_a_ime2(const void *w_repacked,
				  const void *a_packed,
				  const k3ai_block_q8_k_t *x_q8k_rows,
				  float *y, int batch, int out_dim, int k);
void k3ai_q5k_gemm_compact_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k);
void k3ai_q8_gemv_repacked_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k,
				float *y, int m, int k, int mode);
void k3ai_q8_gemm_repacked_ime2(const void *w_repacked,
				const k3ai_block_q8_k_t *x_q8k_rows,
				float *y, int batch, int out_dim, int k, int mode);
size_t k3ai_q8_pack_a_hp_bytes(int batch, int k);
void   k3ai_q8_pack_a_hp_q8k(const k3ai_block_q8_k_t *x_q8k_rows,
			     void *a_packed, int batch, int k);
void   k3ai_q8_gemm_repacked_hp_ime2(const void *w_repacked,
				     const void *a_packed,
				     const k3ai_block_q8_k_t *x_q8k_rows,
				     float *y, int batch, int out_dim, int k, int has_min);

/* Row dequantization (embedding table lookup) */
void k3ai_q4k_dequant_row(const void *w_q4k, int row, float *y, int k);
void k3ai_q5k_dequant_row(const void *w_q5k, int row, float *y, int k);
void k3ai_q6k_dequant_row(const void *w_q6k, int row, float *y, int k);
void k3ai_q8_0_dequant_row(const void *w_q8_0, int row, float *y, int k);
void k3ai_q4_0_dequant_row(const void *w_q4_0, int row, float *y, int k);

/* ---- 2. Dense Linear & Prefill GEMM ---- */

/* y[m] = W[m, k] * x[k] (+ optional bias[m] if bias != NULL) */
void k3ai_gemv_f32(const float *w, const float *x, float *y, int m, int k);
void k3ai_gemv_f32_bias(const float *w, const float *x, const float *bias,
			float *y, int m, int k);

/* y[m] = W_f16[m, k] * x_f32[k] (+ optional bias[m]), Zvfh accelerated */
void k3ai_gemv_f16_f32(const uint16_t *w_f16, const float *x, const float *bias,
		       float *y, int m, int k);

/* C[m, n] = A[m, k] * B[k, n] (row-major; accumulate=0 overwrite, 1 add) */
void k3ai_gemm_f32(const float *a, const float *b, float *c,
		   int m, int n, int k, int accumulate);

/* C[m, n] = A_f32[m, k] * B_f16[k, n] (row-major FP16 B, hardware Zvfh) */
void k3ai_gemm_f32_f16(const float *a, const uint16_t *b_f16, float *c,
		       int m, int n, int k, int accumulate);

/* C[m, n] = A_f16[m, k] * B_f16[k, n] (FP16 x FP16 -> FP32; A100 IME2 vfwmadot) */
void k3ai_gemm_f16(const uint16_t *a_f16, const uint16_t *b_f16, float *c,
		   int m, int n, int k, int accumulate);

/* Offline-repacked B panel for peak-TFLOPS FP16 IME2 GEMM (zero B transpose overhead) */
size_t k3ai_gemm_f16_pack_b_bytes(int n, int k);
void   k3ai_gemm_f16_pack_b(const uint16_t *b_f16, uint16_t *b_packed, int n, int k);
void   k3ai_gemm_f16_packed(const uint16_t *a_f16, const uint16_t *b_packed, float *c,
			    int m, int n, int k, int accumulate);

/* Broadcast row bias: y[r, j] += bias[j] for r in [0, rows), j in [0, cols) */
void k3ai_add_bias_f32(float *y, const float *bias, int rows, int cols);

/* ---- 3. Normalization & Residual Fusions ---- */

/* y[r, i] = gamma[i] * x[r, i] / sqrt(mean(x[r]^2) + eps) */
void k3ai_rmsnorm_f32(const float *x, const float *gamma, float *y,
		      int rows, int cols, float eps);

/* s[i] = a[i] + b[i]; y[i] = gamma[i] * s[i] / sqrt(mean(s^2) + eps) */
void k3ai_add_rmsnorm_f32(const float *a, const float *b, float *s,
			  const float *gamma, float *y, int n, float eps);

/* Multi-row batch Prefill version of add_rmsnorm */
void k3ai_add_rmsnorm_rows_f32(const float *a, const float *b, float *s,
			       const float *gamma, float *y,
			       int rows, int cols, float eps);

/* Standard LayerNorm (gamma/beta optional; NULL skips affine transform) */
void k3ai_layernorm_f32(const float *x, const float *gamma, const float *beta,
			float *y, int rows, int cols, float eps);

/* Gemma-2 post-norm residual: y[r, i] = r[r, i] + gamma[i] * rmsnorm(x[r])[i] */
void k3ai_rms_add_f32(const float *x, const float *gamma, const float *res,
		      float *y, int rows, int cols, float eps);

/* Gemma-2/4 fused layer-end scale: y[r, i] = (res[r, i] + gamma[i] * rmsnorm(x[r])[i]) * scale */
void k3ai_rms_add_scale_f32(const float *x, const float *gamma,
			    const float *res, float scale,
			    float *y, int rows, int cols, float eps);

/* Gemma-2 fused layer-end scale + next-layer input norm:
 *   y[r, i]  = (res[r, i] + gamma[i] * rmsnorm(x[r])[i]) * scale
 *   y2[r, i] = g2[i] * rmsnorm(y[r])[i]
 */
void k3ai_rms_add_scale_norm_f32(const float *x, const float *gamma,
				 const float *res, float scale,
				 float *y, const float *g2, float *y2,
				 int rows, int cols, float eps);

/* ---- 4. Vectorized Activations & Fusions ---- */

void k3ai_exp_f32(const float *x, float *y, int n);
void k3ai_silu_f32(const float *x, float *y, int n);
void k3ai_silu_mul_f32(const float *g, const float *u, float *h, int n);
void k3ai_sigmoid_mul_f32(const float *x, const float *g, float *y, int n);
void k3ai_gelu_f32(const float *x, float *y, int n);
void k3ai_gelu_mul_f32(const float *g, const float *u, float *h, int n);

/* Qwen3.5 Gated DeltaNet / SSM kernels (8x A100 RVV VLEN=1024 accelerated) */
void k3ai_ssm_conv_silu_f32(const float *x, float *state, const float *w,
			    float *y, float *snap, int T, int C, int K);
void k3ai_gdn_step_f32(const float *qkv, const float *alpha, const float *beta,
		       const float *dt, const float *a, float *state,
		       float *out, float *snap,
		       int T, int Hk, int Hv, int S, float eps);

/* Gemma-2 logit soft-capping: y[i] = cap * tanh(x[i] / cap) */
void k3ai_softcap_f32(const float *x, float *y, int n, float cap);

/* ---- 5. Softmax & GQA Attention (Decode + Causal Prefill + FP16 KV) ---- */

void k3ai_softmax_f32(const float *x, float *y, int rows, int cols);

/* Single-token FP32 GQA decode attention */
void k3ai_attention_decode_gqa_f32(const float *q, const float *k, const float *v,
				   float *out, int n_heads, int n_kv_heads,
				   int head_dim, int seq_len, float scale,
				   float *scratch);

/*
 * General multi-row causal Prefill / Decode GQA attention (FP32 KV):
 *   q:   [n_rows, n_heads, head_dim]
 *   k,v: [pos0 + n_rows, n_kv_heads, head_dim]
 *   out: [n_rows, n_heads, head_dim]
 *   Row t attends to positions [start, pos0 + t + 1) where
 *   start = (window > 0 && pos0 + t + 1 > window) ? (pos0 + t + 1 - window) : 0.
 *   If softcap > 0.0f, applies Gemma-2 score = softcap * tanh(score / softcap).
 */
void k3ai_attention_gqa_rows_f32(const float *q, const float *k, const float *v,
				 float *out, int n_rows, int n_heads,
				 int n_kv_heads, int head_dim, int pos0,
				 float scale, float softcap, int window);

/*
 * Multi-row causal Prefill / Decode GQA attention on FP16 KV cache (2x less KV BW):
 *   q, out: FP32 [n_rows, n_heads, head_dim]
 *   k_f16, v_f16: FP16 [pos0 + n_rows, n_kv_heads, head_dim]
 *   Uses 8x Q-blocked IME2 vfwmadot FlashAttention-2 (prefill) and 8-core
 *   SpacemiT-style 64-pos vfwmacc + FP16-V FlashDecoding (decode), O(1) stack.
 */
void k3ai_attention_gqa_rows_f16kv(const float *q, const uint16_t *k_f16,
				   const uint16_t *v_f16, float *out,
				   int n_rows, int n_heads, int n_kv_heads,
				   int head_dim, int pos0, float scale,
				   float softcap, int window);

/*
 * Pre-pack full 64-position FP16 KV tiles [t64_start .. t64_end-1] into IME2
 * vfwmadot tile-major layout [t64][kvh][64 * head_dim] (zero per-chunk K/V
 * packing in long-context FlashAttention-2 prefill!).
 */
void k3ai_kv_pack_ime2_tiles64(const uint16_t *k_f16, const uint16_t *v_f16,
			       uint16_t *k_ime2, uint16_t *v_ime2,
			       int t64_start, int t64_end,
			       int n_kv_heads, int head_dim);

void k3ai_attention_gqa_rows_f16kv_packed(const float *q,
					  const uint16_t *k_f16,
					  const uint16_t *v_f16,
					  const uint16_t *k_ime2,
					  const uint16_t *v_ime2,
					  int packed_t64, float *out,
					  int n_rows, int n_heads,
					  int n_kv_heads, int head_dim,
					  int pos0, float scale,
					  float softcap, int window);

/*
 * Single-token FP16-KV GQA decode attention (Zvfh accelerated, 2x less KV BW):
 *   q, out: FP32 [n_heads, head_dim]
 *   k_f16, v_f16: FP16 [seq_len, n_kv_heads, head_dim]
 *   Supports optional Gemma-2 softcap (>0) and Mistral/Gemma-2 sliding window (>0).
 */
void k3ai_attention_decode_gqa_f16kv(const float *q, const uint16_t *k_f16,
				     const uint16_t *v_f16, float *out,
				     int n_heads, int n_kv_heads, int head_dim,
				     int seq_len, float scale, float softcap,
				     int window);

/* ---- 6. Rotary Position Embedding (RoPE) ---- */

void k3ai_rope_build_table(float *cos_out, float *sin_out, int head_dim,
			   int pos, float theta, const float *freq_factors);

void k3ai_rope_qk_apply_f32(float *xq, int n_q_heads, float *xk, int n_kv_heads,
			    int head_dim, const float *cos_tab,
			    const float *sin_tab, int neox);

/* Multi-token Prefill RoPE for positions [pos0, pos0 + n_rows) */
void k3ai_rope_qk_rows_f32(float *xq, int n_q_heads, float *xk, int n_kv_heads,
			   int head_dim, int n_rows, int pos0, float theta,
			   const float *freq_factors, int neox);

/* Partial NeoX RoPE on first n_rot dims of each cols-strided row (Qwen3.5) */
void k3ai_rope_neox_part_f32(float *x, int rows, int cols, int heads,
			     int pos0, float base, int n_rot);

/* ---- 7. Elementwise, FP16 Cast & Reductions ---- */

void k3ai_vec_add_f32(const float *a, const float *b, float *y, int n);
void k3ai_vec_mul_f32(const float *a, const float *b, float *y, int n);
void k3ai_scale_f32(const float *x, float scale, float *y, int n);
void k3ai_f32_to_f16(const float *x, uint16_t *y, int n);
void k3ai_f16_to_f32(const uint16_t *x, float *y, int n);
int  k3ai_argmax_f32(const float *x, int n);

#ifdef __cplusplus
}
#endif

#endif /* K3AI_H */
