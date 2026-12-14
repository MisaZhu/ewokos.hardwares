/* SPDX-License-Identifier: Apache-2.0 */
/*
 * SpacemiT K3 X100 RVV 1.0 GQA Decode Attention & RoPE Kernels
 *
 * Matches EwokOS KUDA attention_decode_gqa and rope_qk / rope_neox semantics.
 * Zero libm dependency (uses freestanding range-reduced minimax sin/cos and
 * log/exp for RoPE table construction, and RVV minimax exp for attention softmax).
 */

#include "k3ai_internal.h"
#include "k3ai_ime2.h"

/* ==================== GQA Decode Attention ==================== */

typedef struct {
	const float *q;
	const float *k;
	const float *v;
	float       *out;
	int          n_heads;
	int          n_kv_heads;
	int          head_dim;
	int          seq_len;
	float        scale;
	float       *scratch;
} attn_gqa_ctx_t;

static void attn_gqa_head_worker(void *arg, int h0, int h1)
{
	const attn_gqa_ctx_t *c = (const attn_gqa_ctx_t *)arg;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int seq_len = c->seq_len;
	const float scale = c->scale;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;

	float stack_scores[4096];

	for (int h = h0; h < h1; h++) {
		const int kvh = (h * n_kv_heads) / n_heads;
		const float *qh = c->q + (size_t)h * (size_t)head_dim;
		const float *kbase = c->k + (size_t)kvh * (size_t)head_dim;
		const float *vbase = c->v + (size_t)kvh * (size_t)head_dim;
		float *outh = c->out + (size_t)h * (size_t)head_dim;

		float *scores = c->scratch
			? (c->scratch + (size_t)h * (size_t)seq_len)
			: stack_scores;

		/*
		 * For seq_len > 4096 without caller scratch, fall back to
		 * online softmax (FlashDecoding style) so stack never overflows!
		 */
		if (!c->scratch && seq_len > 4096) {
			float m = -3.402823466e38f;
			float l = 0.0f;
			for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;

			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				const float *vp = vbase + (size_t)pos * kv_stride;
				float dot = 0.0f;
#ifdef __riscv_vector
				size_t vlmax = __riscv_vsetvlmax_e32m4();
				vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				int rem = head_dim;
				const float *qp = qh;
				const float *kr = kp;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					vacc = __riscv_vfmacc_vv_f32m4_tu(vacc,
						__riscv_vle32_v_f32m4(qp, vl),
						__riscv_vle32_v_f32m4(kr, vl), vl);
					qp += vl; kr += vl; rem -= (int)vl;
				}
				vfloat32m1_t vz = __riscv_vfmv_v_f_f32m1(0.0f, 1);
				dot = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(vacc, vz, vlmax)) * scale;
#else
				for (int d = 0; d < head_dim; d++) dot += qh[d] * kp[d];
				dot *= scale;
#endif
				float m_new = dot > m ? dot : m;
				float e_old, e_cur;
				float tmp_in[2] = { m - m_new, dot - m_new };
				float tmp_out[2];
				k3ai_exp_f32(tmp_in, tmp_out, 2);
				e_old = (pos == 0) ? 0.0f : tmp_out[0];
				e_cur = tmp_out[1];
				l = l * e_old + e_cur;
				m = m_new;
#ifdef __riscv_vector
				int rem2 = head_dim;
				float *op = outh;
				const float *vr = vp;
				while (rem2 > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem2);
					vfloat32m4_t vo = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(op, vl), e_old, vl);
					vo = __riscv_vfmacc_vf_f32m4(vo, e_cur, __riscv_vle32_v_f32m4(vr, vl), vl);
					__riscv_vse32_v_f32m4(op, vo, vl);
					op += vl; vr += vl; rem2 -= (int)vl;
				}
#else
				for (int d = 0; d < head_dim; d++) outh[d] = outh[d] * e_old + e_cur * vp[d];
#endif
			}
			float inv_l = 1.0f / l;
			k3ai_scale_f32(outh, inv_l, outh, head_dim);
			continue;
		}

		/*
		 * Fast 3-pass RVV path (seq_len <= 4096 or caller scratch provided):
		 *   Pass 1: Q . K[pos] vectorized across head_dim (4 positions unrolled)
		 *   Pass 2: vectorized softmax over scores[0..seq_len)
		 *   Pass 3: weighted sum over V[pos] vectorized across head_dim
		 */
		float max_s = -3.402823466e38f;

#ifdef __riscv_vector
		vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);

		/* Specialize head_dim == 64/128/256/512 for VLEN=1024 (A100) using e32m1 (vl=32)
		 * so vfredusum reduces ONLY 32 lanes (4x-8x faster than LMUL=4/8 reductions!). */
		const size_t vlenb = __riscv_vlenb();
		if (head_dim == 128 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +  0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh + 32, vl);
			vfloat32m1_t q2 = __riscv_vle32_v_f32m1(qh + 64, vl);
			vfloat32m1_t q3 = __riscv_vle32_v_f32m1(qh + 96, vl);
			int pos = 0;
			for (; pos + 1 < seq_len; pos += 2) {
				const float *kp0 = kbase + (size_t)pos * kv_stride;
				const float *kp1 = kp0 + kv_stride;
				if (pos + 4 < seq_len) {
					const float *pf = kp0 + 4 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 32);
					k3ai_prefetch_r(pf + 64); k3ai_prefetch_r(pf + 96);
				}
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp0 +  0, vl), vl);
				vfloat32m1_t a1 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp1 +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp0 + 32, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q1, __riscv_vle32_v_f32m1(kp1 + 32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp0 + 64, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q2, __riscv_vle32_v_f32m1(kp1 + 64, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q3, __riscv_vle32_v_f32m1(kp0 + 96, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q3, __riscv_vle32_v_f32m1(kp1 + 96, vl), vl);
				float s0 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				float s1 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a1, vzero, vl)) * scale;
				scores[pos] = s0; scores[pos + 1] = s1;
				if (s0 > max_s) max_s = s0;
				if (s1 > max_s) max_s = s1;
			}
			if (pos < seq_len) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp + 32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp + 64, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q3, __riscv_vle32_v_f32m1(kp + 96, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 256 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +   0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh +  32, vl);
			vfloat32m1_t q2 = __riscv_vle32_v_f32m1(qh +  64, vl);
			vfloat32m1_t q3 = __riscv_vle32_v_f32m1(qh +  96, vl);
			vfloat32m1_t q4 = __riscv_vle32_v_f32m1(qh + 128, vl);
			vfloat32m1_t q5 = __riscv_vle32_v_f32m1(qh + 160, vl);
			vfloat32m1_t q6 = __riscv_vle32_v_f32m1(qh + 192, vl);
			vfloat32m1_t q7 = __riscv_vle32_v_f32m1(qh + 224, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
				}
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +   0, vl), vl);
				vfloat32m1_t a1 = __riscv_vfmul_vv_f32m1(q1, __riscv_vle32_v_f32m1(kp +  32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp +  64, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q3, __riscv_vle32_v_f32m1(kp +  96, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q4, __riscv_vle32_v_f32m1(kp + 128, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q5, __riscv_vle32_v_f32m1(kp + 160, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q6, __riscv_vle32_v_f32m1(kp + 192, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q7, __riscv_vle32_v_f32m1(kp + 224, vl), vl);
				a0 = __riscv_vfadd_vv_f32m1(a0, a1, vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 512 && vlenb == 128) {
			const size_t vl = 64;
			vfloat32m2_t q0 = __riscv_vle32_v_f32m2(qh +   0, vl);
			vfloat32m2_t q1 = __riscv_vle32_v_f32m2(qh +  64, vl);
			vfloat32m2_t q2 = __riscv_vle32_v_f32m2(qh + 128, vl);
			vfloat32m2_t q3 = __riscv_vle32_v_f32m2(qh + 192, vl);
			vfloat32m2_t q4 = __riscv_vle32_v_f32m2(qh + 256, vl);
			vfloat32m2_t q5 = __riscv_vle32_v_f32m2(qh + 320, vl);
			vfloat32m2_t q6 = __riscv_vle32_v_f32m2(qh + 384, vl);
			vfloat32m2_t q7 = __riscv_vle32_v_f32m2(qh + 448, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 256); k3ai_prefetch_r(pf + 384);
				}
				vfloat32m2_t acc = __riscv_vfmul_vv_f32m2(q0, __riscv_vle32_v_f32m2(kp +   0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q1, __riscv_vle32_v_f32m2(kp +  64, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q2, __riscv_vle32_v_f32m2(kp + 128, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q3, __riscv_vle32_v_f32m2(kp + 192, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q4, __riscv_vle32_v_f32m2(kp + 256, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q5, __riscv_vle32_v_f32m2(kp + 320, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q6, __riscv_vle32_v_f32m2(kp + 384, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q7, __riscv_vle32_v_f32m2(kp + 448, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 64 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +  0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh + 32, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				if (pos + 3 < seq_len) {
					k3ai_prefetch_r(kp + 3 * kv_stride);
					k3ai_prefetch_r(kp + 3 * kv_stride + 32);
				}
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp + 32, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 64 && vlenb == 32) {
			const size_t vl = 32;
			vfloat32m4_t q0 = __riscv_vle32_v_f32m4(qh + 0, vl);
			vfloat32m4_t q1 = __riscv_vle32_v_f32m4(qh + 32, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len)
					k3ai_prefetch_r(kp + 2 * kv_stride);
				vfloat32m4_t acc = __riscv_vfmul_vv_f32m4(q0, __riscv_vle32_v_f32m4(kp + 0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q1, __riscv_vle32_v_f32m4(kp + 32, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 128 && __riscv_vlenb() == 32) {
			const size_t vl = 32;
			vfloat32m4_t q0 = __riscv_vle32_v_f32m4(qh + 0, vl);
			vfloat32m4_t q1 = __riscv_vle32_v_f32m4(qh + 32, vl);
			vfloat32m4_t q2 = __riscv_vle32_v_f32m4(qh + 64, vl);
			vfloat32m4_t q3 = __riscv_vle32_v_f32m4(qh + 96, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len)
					k3ai_prefetch_r(kp + 2 * kv_stride);
				vfloat32m4_t acc = __riscv_vfmul_vv_f32m4(q0, __riscv_vle32_v_f32m4(kp + 0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q1, __riscv_vle32_v_f32m4(kp + 32, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q2, __riscv_vle32_v_f32m4(kp + 64, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q3, __riscv_vle32_v_f32m4(kp + 96, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc, vzero, vl)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		} else {
			size_t vlmax = __riscv_vsetvlmax_e32m4();
			for (int pos = 0; pos < seq_len; pos++) {
				const float *kp = kbase + (size_t)pos * kv_stride;
				vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				int rem = head_dim;
				const float *qp = qh;
				const float *kr = kp;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					acc = __riscv_vfmacc_vv_f32m4_tu(acc,
						__riscv_vle32_v_f32m4(qp, vl),
						__riscv_vle32_v_f32m4(kr, vl), vl);
					qp += vl; kr += vl; rem -= (int)vl;
				}
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m4_f32m1(acc, vzero, vlmax)) * scale;
				scores[pos] = s;
				if (s > max_s) max_s = s;
			}
		}

		/* Pass 2: vectorized exp(scores - max_s) + sum */
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int rem = seq_len;
		float *sp = scores;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			vfloat32m4_t vs = __riscv_vle32_v_f32m4(sp, vl);
			vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vfsub_vf_f32m4(vs, max_s, vl), vl);
			__riscv_vse32_v_f32m4(sp, ve, vl);
			vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, ve, vl);
			sp += vl; rem -= (int)vl;
		}
		float inv_sum = 1.0f / __riscv_vfmv_f_s_f32m1_f32(
			__riscv_vfredusum_vs_f32m4_f32m1(vsum, vzero, vlmax));

		/* Pass 3: weighted V accumulation (keep output vector in registers!) */
		if (head_dim == 128 && vlenb == 128) {
			const size_t vl = 128;
			vfloat32m4_t vo = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				if (pos + 3 < seq_len) {
					const float *pf = vp + 3 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 32);
					k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 96);
				}
				vo = __riscv_vfmacc_vf_f32m4(vo, scores[pos], __riscv_vle32_v_f32m4(vp, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh, __riscv_vfmul_vf_f32m4(vo, inv_sum, vl), vl);
		} else if (head_dim == 256 && vlenb == 128) {
			const size_t vl = 256;
			vfloat32m8_t vo = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len) {
					const float *pf = vp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 192);
				}
				vo = __riscv_vfmacc_vf_f32m8(vo, scores[pos], __riscv_vle32_v_f32m8(vp, vl), vl);
			}
			__riscv_vse32_v_f32m8(outh, __riscv_vfmul_vf_f32m8(vo, inv_sum, vl), vl);
		} else if (head_dim == 512 && vlenb == 128) {
			const size_t vl = 256;
			vfloat32m8_t o0 = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			vfloat32m8_t o1 = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				if (pos + 2 < seq_len) {
					const float *pf = vp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 256);
					k3ai_prefetch_r(pf + 384);
				}
				float w = scores[pos];
				o0 = __riscv_vfmacc_vf_f32m8(o0, w, __riscv_vle32_v_f32m8(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m8(o1, w, __riscv_vle32_v_f32m8(vp + 256, vl), vl);
			}
			__riscv_vse32_v_f32m8(outh + 0, __riscv_vfmul_vf_f32m8(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m8(outh + 256, __riscv_vfmul_vf_f32m8(o1, inv_sum, vl), vl);
		} else if (head_dim == 64 && vlenb == 128) {
			const size_t vl = 64;
			vfloat32m2_t vo = __riscv_vfmv_v_f_f32m2(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				vo = __riscv_vfmacc_vf_f32m2(vo, scores[pos], __riscv_vle32_v_f32m2(vp, vl), vl);
			}
			__riscv_vse32_v_f32m2(outh, __riscv_vfmul_vf_f32m2(vo, inv_sum, vl), vl);
		} else if (head_dim == 64 && vlenb == 32) {
			const size_t vl = 32;
			vfloat32m4_t o0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				float w = scores[pos];
				o0 = __riscv_vfmacc_vf_f32m4(o0, w, __riscv_vle32_v_f32m4(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m4(o1, w, __riscv_vle32_v_f32m4(vp + 32, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh +  0, __riscv_vfmul_vf_f32m4(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 32, __riscv_vfmul_vf_f32m4(o1, inv_sum, vl), vl);
		} else if (head_dim == 128 && __riscv_vlenb() == 32) {
			const size_t vl = 32;
			vfloat32m4_t o0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o2 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o3 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int pos = 0; pos < seq_len; pos++) {
				const float *vp = vbase + (size_t)pos * kv_stride;
				float w = scores[pos];
				o0 = __riscv_vfmacc_vf_f32m4(o0, w, __riscv_vle32_v_f32m4(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m4(o1, w, __riscv_vle32_v_f32m4(vp + 32, vl), vl);
				o2 = __riscv_vfmacc_vf_f32m4(o2, w, __riscv_vle32_v_f32m4(vp + 64, vl), vl);
				o3 = __riscv_vfmacc_vf_f32m4(o3, w, __riscv_vle32_v_f32m4(vp + 96, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh +  0, __riscv_vfmul_vf_f32m4(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 32, __riscv_vfmul_vf_f32m4(o1, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 64, __riscv_vfmul_vf_f32m4(o2, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 96, __riscv_vfmul_vf_f32m4(o3, inv_sum, vl), vl);
		} else {
			for (int d = 0; d < head_dim; ) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
				vfloat32m4_t o = __riscv_vfmv_v_f_f32m4(0.0f, vl);
				for (int pos = 0; pos < seq_len; pos++) {
					const float *vp = vbase + (size_t)pos * kv_stride + d;
					o = __riscv_vfmacc_vf_f32m4(o, scores[pos], __riscv_vle32_v_f32m4(vp, vl), vl);
				}
				__riscv_vse32_v_f32m4(outh + d, __riscv_vfmul_vf_f32m4(o, inv_sum, vl), vl);
				d += (int)vl;
			}
		}
#else
		for (int pos = 0; pos < seq_len; pos++) {
			const float *kp = kbase + (size_t)pos * kv_stride;
			float s = 0.0f;
			for (int d = 0; d < head_dim; d++) s += qh[d] * kp[d];
			s *= scale;
			scores[pos] = s;
			if (s > max_s) max_s = s;
		}
		k3ai_softmax_f32(scores, scores, 1, seq_len);
		for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;
		for (int pos = 0; pos < seq_len; pos++) {
			const float *vp = vbase + (size_t)pos * kv_stride;
			float w = scores[pos];
			for (int d = 0; d < head_dim; d++) outh[d] += w * vp[d];
		}
#endif
	}
}

void k3ai_attention_decode_gqa_f32(const float *q, const float *k, const float *v,
				   float *out, int n_heads, int n_kv_heads,
				   int head_dim, int seq_len, float scale,
				   float *scratch)
{
	if (n_heads <= 0 || n_kv_heads <= 0 || head_dim <= 0 || seq_len <= 0)
		return;
	attn_gqa_ctx_t ctx = {
		q, k, v, out, n_heads, n_kv_heads, head_dim, seq_len, scale, scratch
	};
	k3ai_parallel_for(n_heads, 1, attn_gqa_head_worker, &ctx);
}

/* ==================== Causal Multi-Row Prefill/Decode GQA (Soft-Cap & Sliding Window) ==================== */

typedef struct {
	const float *q;
	const float *k;
	const float *v;
	float       *out;
	int          n_rows;
	int          n_heads;
	int          n_kv_heads;
	int          head_dim;
	int          pos0;
	float        scale;
	float        softcap;
	int          window;
} attn_gqa_rows_ctx_t;

static double k3ai_exp_f64(double x);
static inline float attn_scalar_exp_f32(float x)
{
	return (float)k3ai_exp_f64((double)x);
}

static void attn_gqa_rows_worker(void *arg, int g0, int g1)
{
	const attn_gqa_rows_ctx_t *c = (const attn_gqa_rows_ctx_t *)arg;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int window = c->window;

	float scores[4096];

	for (int g = g0; g < g1; g++) {
		const int t = g / n_heads;
		const int h = g - t * n_heads;
		const int kvh = (h * n_kv_heads) / n_heads;
		const int end_pos = c->pos0 + t + 1;
		const int start_pos = (window > 0 && end_pos > window) ? (end_pos - window) : 0;
		const int eff_len = end_pos - start_pos;

		const float *qh = c->q + (size_t)g * (size_t)head_dim;
		const float *kbase = c->k + (size_t)start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
		const float *vbase = c->v + (size_t)start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
		float *outh = c->out + (size_t)g * (size_t)head_dim;

		if (eff_len <= 0) {
			for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;
			continue;
		}
		if (eff_len > 4096) {
			/* Self-contained online-softmax tiled attention for ultra-long contexts (>4096, e.g. 10K-128K!) */
			float m_cur = -3.402823466e38f;
			float l_cur = 0.0f;
			for (int d = 0; d < head_dim; d++)
				outh[d] = 0.0f;
			for (int p0 = 0; p0 < eff_len; p0 += 512) {
				const int cnt = (p0 + 512 <= eff_len) ? 512 : (eff_len - p0);
				float tile_max = -3.402823466e38f;
				for (int j = 0; j < cnt; j++) {
					const float *kp = kbase + (size_t)(p0 + j) * kv_stride;
					float s = 0.0f;
#ifdef __riscv_vector
					size_t vlmax = __riscv_vsetvlmax_e32m4();
					vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
					int rem = head_dim;
					const float *qp = qh, *kk = kp;
					while (rem > 0) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
						vacc = __riscv_vfmacc_vv_f32m4_tu(vacc,
							__riscv_vle32_v_f32m4(qp, vl),
							__riscv_vle32_v_f32m4(kk, vl), vl);
						qp += vl; kk += vl; rem -= (int)vl;
					}
					s = k3ai_rvv_sum_f32m4(vacc) * scale;
#else
					for (int d = 0; d < head_dim; d++) s += qh[d] * kp[d];
					s *= scale;
#endif
					if (cap > 0.0f) {
						float z = s * inv_cap;
						float e = attn_scalar_exp_f32(-2.0f * z);
						s = cap * ((1.0f - e) / (1.0f + e));
					}
					scores[j] = s;
					if (s > tile_max) tile_max = s;
				}
				float m_new = (tile_max > m_cur) ? tile_max : m_cur;
				if (m_new > m_cur && l_cur > 0.0f) {
					float alpha = attn_scalar_exp_f32(m_cur - m_new);
					l_cur *= alpha;
					for (int d = 0; d < head_dim; d++)
						outh[d] *= alpha;
				}
				m_cur = m_new;
#ifdef __riscv_vector
				size_t vlmax = __riscv_vsetvlmax_e32m4();
				vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				int rem = cnt;
				float *sp = scores;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
						__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sp, vl), m_new, vl), vl);
					__riscv_vse32_v_f32m4(sp, ve, vl);
					vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, ve, vl);
					sp += vl; rem -= (int)vl;
				}
				l_cur += k3ai_rvv_sum_f32m4(vsum);
				for (int j = 0; j < cnt; j++) {
					const float *vp = vbase + (size_t)(p0 + j) * kv_stride;
					float w = scores[j];
					int d = 0;
					while (d < head_dim) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
						vfloat32m4_t vo = __riscv_vle32_v_f32m4(outh + d, vl);
						vo = __riscv_vfmacc_vf_f32m4(vo, w, __riscv_vle32_v_f32m4(vp + d, vl), vl);
						__riscv_vse32_v_f32m4(outh + d, vo, vl);
						d += (int)vl;
					}
				}
#else
				for (int j = 0; j < cnt; j++) {
					float w = attn_scalar_exp_f32(scores[j] - m_new);
					l_cur += w;
					const float *vp = vbase + (size_t)(p0 + j) * kv_stride;
					for (int d = 0; d < head_dim; d++)
						outh[d] += w * vp[d];
				}
#endif
			}
			float inv_l = (l_cur > 0.0f) ? (1.0f / l_cur) : 0.0f;
			for (int d = 0; d < head_dim; d++)
				outh[d] *= inv_l;
			continue;
		}

		float max_s = -3.402823466e38f;
#ifdef __riscv_vector
		const size_t vlenb = __riscv_vlenb();
		vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
		if (head_dim == 128 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +  0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh + 32, vl);
			vfloat32m1_t q2 = __riscv_vle32_v_f32m1(qh + 64, vl);
			vfloat32m1_t q3 = __riscv_vle32_v_f32m1(qh + 96, vl);
			int p = 0;
			for (; p + 1 < eff_len; p += 2) {
				const float *kp0 = kbase + (size_t)p * kv_stride;
				const float *kp1 = kp0 + kv_stride;
				if (p + 4 < eff_len) {
					const float *pf = kp0 + 4 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 32);
					k3ai_prefetch_r(pf + 64); k3ai_prefetch_r(pf + 96);
				}
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp0 +  0, vl), vl);
				vfloat32m1_t a1 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp1 +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp0 + 32, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q1, __riscv_vle32_v_f32m1(kp1 + 32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp0 + 64, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q2, __riscv_vle32_v_f32m1(kp1 + 64, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q3, __riscv_vle32_v_f32m1(kp0 + 96, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q3, __riscv_vle32_v_f32m1(kp1 + 96, vl), vl);
				float s0 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				float s1 = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a1, vzero, vl)) * scale;
				scores[p] = s0; scores[p + 1] = s1;
				if (s0 > max_s) max_s = s0;
				if (s1 > max_s) max_s = s1;
			}
			if (p < eff_len) {
				const float *kp = kbase + (size_t)p * kv_stride;
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp + 32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp + 64, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q3, __riscv_vle32_v_f32m1(kp + 96, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 256 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +   0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh +  32, vl);
			vfloat32m1_t q2 = __riscv_vle32_v_f32m1(qh +  64, vl);
			vfloat32m1_t q3 = __riscv_vle32_v_f32m1(qh +  96, vl);
			vfloat32m1_t q4 = __riscv_vle32_v_f32m1(qh + 128, vl);
			vfloat32m1_t q5 = __riscv_vle32_v_f32m1(qh + 160, vl);
			vfloat32m1_t q6 = __riscv_vle32_v_f32m1(qh + 192, vl);
			vfloat32m1_t q7 = __riscv_vle32_v_f32m1(qh + 224, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
				}
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +   0, vl), vl);
				vfloat32m1_t a1 = __riscv_vfmul_vv_f32m1(q1, __riscv_vle32_v_f32m1(kp +  32, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q2, __riscv_vle32_v_f32m1(kp +  64, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q3, __riscv_vle32_v_f32m1(kp +  96, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q4, __riscv_vle32_v_f32m1(kp + 128, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q5, __riscv_vle32_v_f32m1(kp + 160, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q6, __riscv_vle32_v_f32m1(kp + 192, vl), vl);
				a1 = __riscv_vfmacc_vv_f32m1(a1, q7, __riscv_vle32_v_f32m1(kp + 224, vl), vl);
				a0 = __riscv_vfadd_vv_f32m1(a0, a1, vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 512 && vlenb == 128) {
			const size_t vl = 64;
			vfloat32m2_t q0 = __riscv_vle32_v_f32m2(qh +   0, vl);
			vfloat32m2_t q1 = __riscv_vle32_v_f32m2(qh +  64, vl);
			vfloat32m2_t q2 = __riscv_vle32_v_f32m2(qh + 128, vl);
			vfloat32m2_t q3 = __riscv_vle32_v_f32m2(qh + 192, vl);
			vfloat32m2_t q4 = __riscv_vle32_v_f32m2(qh + 256, vl);
			vfloat32m2_t q5 = __riscv_vle32_v_f32m2(qh + 320, vl);
			vfloat32m2_t q6 = __riscv_vle32_v_f32m2(qh + 384, vl);
			vfloat32m2_t q7 = __riscv_vle32_v_f32m2(qh + 448, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 256); k3ai_prefetch_r(pf + 384);
				}
				vfloat32m2_t acc = __riscv_vfmul_vv_f32m2(q0, __riscv_vle32_v_f32m2(kp +   0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q1, __riscv_vle32_v_f32m2(kp +  64, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q2, __riscv_vle32_v_f32m2(kp + 128, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q3, __riscv_vle32_v_f32m2(kp + 192, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q4, __riscv_vle32_v_f32m2(kp + 256, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q5, __riscv_vle32_v_f32m2(kp + 320, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q6, __riscv_vle32_v_f32m2(kp + 384, vl), vl);
				acc = __riscv_vfmacc_vv_f32m2(acc, q7, __riscv_vle32_v_f32m2(kp + 448, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(acc, vzero, vl)) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 64 && vlenb == 128) {
			const size_t vl = 32;
			vfloat32m1_t q0 = __riscv_vle32_v_f32m1(qh +  0, vl);
			vfloat32m1_t q1 = __riscv_vle32_v_f32m1(qh + 32, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				vfloat32m1_t a0 = __riscv_vfmul_vv_f32m1(q0, __riscv_vle32_v_f32m1(kp +  0, vl), vl);
				a0 = __riscv_vfmacc_vv_f32m1(a0, q1, __riscv_vle32_v_f32m1(kp + 32, vl), vl);
				float s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(a0, vzero, vl)) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 64 && vlenb == 32) {
			const size_t vl = 32;
			vfloat32m4_t q0 = __riscv_vle32_v_f32m4(qh + 0, vl);
			vfloat32m4_t q1 = __riscv_vle32_v_f32m4(qh + 32, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) k3ai_prefetch_r(kp + 2 * kv_stride);
				vfloat32m4_t acc = __riscv_vfmul_vv_f32m4(q0, __riscv_vle32_v_f32m4(kp + 0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q1, __riscv_vle32_v_f32m4(kp + 32, vl), vl);
				float s = k3ai_rvv_sum_f32m4(acc) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else if (head_dim == 128 && __riscv_vlenb() == 32) {
			const size_t vl = 32;
			vfloat32m4_t q0 = __riscv_vle32_v_f32m4(qh + 0, vl);
			vfloat32m4_t q1 = __riscv_vle32_v_f32m4(qh + 32, vl);
			vfloat32m4_t q2 = __riscv_vle32_v_f32m4(qh + 64, vl);
			vfloat32m4_t q3 = __riscv_vle32_v_f32m4(qh + 96, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) k3ai_prefetch_r(kp + 2 * kv_stride);
				vfloat32m4_t acc = __riscv_vfmul_vv_f32m4(q0, __riscv_vle32_v_f32m4(kp + 0, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q1, __riscv_vle32_v_f32m4(kp + 32, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q2, __riscv_vle32_v_f32m4(kp + 64, vl), vl);
				acc = __riscv_vfmacc_vv_f32m4(acc, q3, __riscv_vle32_v_f32m4(kp + 96, vl), vl);
				float s = k3ai_rvv_sum_f32m4(acc) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		} else {
			size_t vlmax = __riscv_vsetvlmax_e32m4();
			for (int p = 0; p < eff_len; p++) {
				const float *kp = kbase + (size_t)p * kv_stride;
				vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				int rem = head_dim;
				const float *qp = qh, *kr = kp;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					acc = __riscv_vfmacc_vv_f32m4_tu(acc,
						__riscv_vle32_v_f32m4(qp, vl),
						__riscv_vle32_v_f32m4(kr, vl), vl);
					qp += vl; kr += vl; rem -= (int)vl;
				}
				float s = k3ai_rvv_sum_f32m4(acc) * scale;
				scores[p] = s;
				if (s > max_s) max_s = s;
			}
		}

		/* Optional Gemma-2 soft-capping: s = cap * tanh(s / cap) */
		if (cap > 0.0f) {
			size_t vlmax = __riscv_vsetvlmax_e32m4();
			vfloat32m4_t vmax = __riscv_vfmv_v_f_f32m4(-3.402823466e38f, vlmax);
			int rem = eff_len;
			float *sp = scores;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(sp, vl), inv_cap, vl);
				vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, vl), cap, vl);
				__riscv_vse32_v_f32m4(sp, vs, vl);
				vmax = __riscv_vfmax_vv_f32m4_tu(vmax, vmax, vs, vl);
				sp += vl; rem -= (int)vl;
			}
			vfloat32m1_t vni = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);
			max_s = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredmax_vs_f32m4_f32m1(vmax, vni, vlmax));
		}

		/* Pass 2: exp(scores - max_s) + sum */
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int rem = eff_len;
		float *sp = scores;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
				__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sp, vl), max_s, vl), vl);
			__riscv_vse32_v_f32m4(sp, ve, vl);
			vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, ve, vl);
			sp += vl; rem -= (int)vl;
		}
		float inv_sum = 1.0f / k3ai_rvv_sum_f32m4(vsum);

		/* Pass 3: weighted V sum */
		if (head_dim == 128 && vlenb == 128) {
			const size_t vl = 128;
			vfloat32m4_t vo = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				if (p + 3 < eff_len) {
					const float *pf = vp + 3 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 32);
					k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 96);
				}
				vo = __riscv_vfmacc_vf_f32m4(vo, scores[p], __riscv_vle32_v_f32m4(vp, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh, __riscv_vfmul_vf_f32m4(vo, inv_sum, vl), vl);
		} else if (head_dim == 256 && vlenb == 128) {
			const size_t vl = 256;
			vfloat32m8_t vo = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) {
					const float *pf = vp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 64);
					k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 192);
				}
				vo = __riscv_vfmacc_vf_f32m8(vo, scores[p], __riscv_vle32_v_f32m8(vp, vl), vl);
			}
			__riscv_vse32_v_f32m8(outh, __riscv_vfmul_vf_f32m8(vo, inv_sum, vl), vl);
		} else if (head_dim == 512 && vlenb == 128) {
			const size_t vl = 256;
			vfloat32m8_t o0 = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			vfloat32m8_t o1 = __riscv_vfmv_v_f_f32m8(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				if (p + 2 < eff_len) {
					const float *pf = vp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 128);
					k3ai_prefetch_r(pf + 256);
					k3ai_prefetch_r(pf + 384);
				}
				float w = scores[p];
				o0 = __riscv_vfmacc_vf_f32m8(o0, w, __riscv_vle32_v_f32m8(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m8(o1, w, __riscv_vle32_v_f32m8(vp + 256, vl), vl);
			}
			__riscv_vse32_v_f32m8(outh + 0, __riscv_vfmul_vf_f32m8(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m8(outh + 256, __riscv_vfmul_vf_f32m8(o1, inv_sum, vl), vl);
		} else if (head_dim == 64 && vlenb == 128) {
			const size_t vl = 64;
			vfloat32m2_t vo = __riscv_vfmv_v_f_f32m2(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				vo = __riscv_vfmacc_vf_f32m2(vo, scores[p], __riscv_vle32_v_f32m2(vp, vl), vl);
			}
			__riscv_vse32_v_f32m2(outh, __riscv_vfmul_vf_f32m2(vo, inv_sum, vl), vl);
		} else if (head_dim == 64 && vlenb == 32) {
			const size_t vl = 32;
			vfloat32m4_t o0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				float w = scores[p];
				o0 = __riscv_vfmacc_vf_f32m4(o0, w, __riscv_vle32_v_f32m4(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m4(o1, w, __riscv_vle32_v_f32m4(vp + 32, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh +  0, __riscv_vfmul_vf_f32m4(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 32, __riscv_vfmul_vf_f32m4(o1, inv_sum, vl), vl);
		} else if (head_dim == 128 && __riscv_vlenb() == 32) {
			const size_t vl = 32;
			vfloat32m4_t o0 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o1 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o2 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			vfloat32m4_t o3 = __riscv_vfmv_v_f_f32m4(0.0f, vl);
			for (int p = 0; p < eff_len; p++) {
				const float *vp = vbase + (size_t)p * kv_stride;
				float w = scores[p];
				o0 = __riscv_vfmacc_vf_f32m4(o0, w, __riscv_vle32_v_f32m4(vp + 0, vl), vl);
				o1 = __riscv_vfmacc_vf_f32m4(o1, w, __riscv_vle32_v_f32m4(vp + 32, vl), vl);
				o2 = __riscv_vfmacc_vf_f32m4(o2, w, __riscv_vle32_v_f32m4(vp + 64, vl), vl);
				o3 = __riscv_vfmacc_vf_f32m4(o3, w, __riscv_vle32_v_f32m4(vp + 96, vl), vl);
			}
			__riscv_vse32_v_f32m4(outh +  0, __riscv_vfmul_vf_f32m4(o0, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 32, __riscv_vfmul_vf_f32m4(o1, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 64, __riscv_vfmul_vf_f32m4(o2, inv_sum, vl), vl);
			__riscv_vse32_v_f32m4(outh + 96, __riscv_vfmul_vf_f32m4(o3, inv_sum, vl), vl);
		} else {
			for (int d = 0; d < head_dim; ) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
				vfloat32m4_t o = __riscv_vfmv_v_f_f32m4(0.0f, vl);
				for (int p = 0; p < eff_len; p++) {
					const float *vp = vbase + (size_t)p * kv_stride + d;
					o = __riscv_vfmacc_vf_f32m4(o, scores[p], __riscv_vle32_v_f32m4(vp, vl), vl);
				}
				__riscv_vse32_v_f32m4(outh + d, __riscv_vfmul_vf_f32m4(o, inv_sum, vl), vl);
				d += (int)vl;
			}
		}
#else
		for (int p = 0; p < eff_len; p++) {
			const float *kp = kbase + (size_t)p * kv_stride;
			float s = 0.0f;
			for (int d = 0; d < head_dim; d++) s += qh[d] * kp[d];
			scores[p] = s * scale;
		}
		if (cap > 0.0f) k3ai_softcap_f32(scores, scores, eff_len, cap);
		k3ai_softmax_f32(scores, scores, 1, eff_len);
		for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;
		for (int p = 0; p < eff_len; p++) {
			const float *vp = vbase + (size_t)p * kv_stride;
			float w = scores[p];
			for (int d = 0; d < head_dim; d++) outh[d] += w * vp[d];
		}
#endif
	}
}

#ifdef __riscv_vector
/* GQA 2:1 shared-KV decode worker (e.g. Qwen3-0.6B: 16 Q / 8 KV, hd=128):
 * Each core owns 1 KV head and processes BOTH Q heads with:
 *   - Pass 1: 2-pos unrolled e32m4 (512B single load!) + parallel e32m1 fold (4x overlapped reductions, ZERO vsse32!)
 *   - Pass 2: vectorized e32m4 softmax
 *   - Pass 3: 2-pos unrolled e32m4 V load shared across both Q heads (ZERO prefetch thrashing!) */
static void attn_gqa2_hd128_worker(void *arg, int kv0, int kv1)
{
	const attn_gqa_rows_ctx_t *c = (const attn_gqa_rows_ctx_t *)arg;
	const int n_kv_heads = c->n_kv_heads;
	const size_t kv_stride = (size_t)n_kv_heads * 128u;
	const float scale = c->scale;
	const int end_pos = c->pos0 + 1;
	const int start_pos = (c->window > 0 && end_pos > c->window) ? (end_pos - c->window) : 0;
	const int eff_len = end_pos - start_pos;
	if (__riscv_vlenb() != 128) {
		attn_gqa_rows_worker(arg, kv0 * 2, kv1 * 2);
		return;
	}

	float sc0[4096] __attribute__((aligned(64)));
	float sc1[4096] __attribute__((aligned(64)));

	for (int kvh = kv0; kvh < kv1; kvh++) {
		const int h0 = kvh * 2;
		const float *qA = c->q + (size_t)h0 * 128u;
		const float *qB = qA + 128u;
		const float *kbase = c->k + (size_t)start_pos * kv_stride + (size_t)kvh * 128u;
		const float *vbase = c->v + (size_t)start_pos * kv_stride + (size_t)kvh * 128u;
		float *oA = c->out + (size_t)h0 * 128u;
		float *oB = oA + 128u;

		/* Pass 1: inline RVV e32m4 (1 load = 512B K[p]) + 2-pos unrolled 4x parallel e32m1 fold! */
		float max0 = -3.402823466e38f, max1 = -3.402823466e38f;
		const float *kp = kbase;
		float *sp0 = sc0, *sp1 = sc1;
		int pairs = eff_len >> 1;
		size_t kv_stride_b = kv_stride * sizeof(float);
		if (pairs > 0) {
			__asm__ volatile(
				"vsetvli    t0, zero, e32, m4, ta, ma      \n\t"
				"vle32.v    v0, 0(%[qa])                   \n\t"
				"vle32.v    v4, 0(%[qb])                   \n\t"
				"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
				"vmv.v.i    v15, 0                         \n\t" /* v15[0] = 0.0f for vfredusum */

				"1:                                        \n\t"
				"add        t1, %[kp], %[ks]               \n\t"
				"vsetvli    t0, zero, e32, m4, ta, ma      \n\t"
				"vle32.v    v8,  0(%[kp])                  \n\t" /* K[p] */
				"add        %[kp], t1, %[ks]               \n\t"
				"vle32.v    v16, 0(t1)                     \n\t" /* K[p+1] */

				/* 4 x 128-wide products in 4 instructions (v12..v14 unused by m4) -> use v20,v24,v28 + v8! */
				"vfmul.vv   v20, v0, v8                    \n\t" /* qA * K[p]   */
				"vfmul.vv   v24, v4, v8                    \n\t" /* qB * K[p]   */
				"vfmul.vv   v28, v0, v16                   \n\t" /* qA * K[p+1] */
				"vfmul.vv   v8,  v4, v16                   \n\t" /* qB * K[p+1] */

				/* Parallel 128->32 fold across all 4 dots in e32m1 (12 single-cycle ops) */
				"vsetvli    t0, zero, e32, m1, ta, ma      \n\t"
				"vfadd.vv   v20, v20, v21                  \n\t"
				"vfadd.vv   v22, v22, v23                  \n\t"
				"vfadd.vv   v24, v24, v25                  \n\t"
				"vfadd.vv   v26, v26, v27                  \n\t"
				"vfadd.vv   v28, v28, v29                  \n\t"
				"vfadd.vv   v30, v30, v31                  \n\t"
				"vfadd.vv   v8,  v8,  v9                   \n\t"
				"vfadd.vv   v10, v10, v11                  \n\t"

				"vfadd.vv   v20, v20, v22                  \n\t"
				"vfadd.vv   v24, v24, v26                  \n\t"
				"vfadd.vv   v28, v28, v30                  \n\t"
				"vfadd.vv   v8,  v8,  v10                  \n\t"

				/* Issue all 4 independent 32-lane reductions BEFORE any vfmv.f.s! */
				"vfredusum.vs v21, v20, v15                \n\t"
				"vfredusum.vs v25, v24, v15                \n\t"
				"vfredusum.vs v29, v28, v15                \n\t"
				"vfredusum.vs v9,  v8,  v15                \n\t"

				"vfmv.f.s   f0, v21                        \n\t"
				"vfmv.f.s   f1, v25                        \n\t"
				"vfmv.f.s   f2, v29                        \n\t"
				"vfmv.f.s   f3, v9                         \n\t"
				"fmul.s     f0, f0, %[sc]                  \n\t"
				"fmul.s     f1, f1, %[sc]                  \n\t"
				"fmul.s     f2, f2, %[sc]                  \n\t"
				"fmul.s     f3, f3, %[sc]                  \n\t"
				"fsw        f0, 0(%[s0])                   \n\t"
				"fsw        f2, 4(%[s0])                   \n\t"
				"fsw        f1, 0(%[s1])                   \n\t"
				"fsw        f3, 4(%[s1])                   \n\t"
				"fmax.s     %[m0], %[m0], f0               \n\t"
				"fmax.s     %[m1], %[m1], f1               \n\t"
				"fmax.s     %[m0], %[m0], f2               \n\t"
				"fmax.s     %[m1], %[m1], f3               \n\t"
				"addi       %[s0], %[s0], 8                \n\t"
				"addi       %[s1], %[s1], 8                \n\t"
				"addi       %[cnt], %[cnt], -1             \n\t"
				"bnez       %[cnt], 1b                     \n\t"
				: [kp] "+r"(kp), [s0] "+r"(sp0), [s1] "+r"(sp1),
				  [cnt] "+r"(pairs), [m0] "+f"(max0), [m1] "+f"(max1)
				: [qa] "r"(qA), [qb] "r"(qB), [ks] "r"(kv_stride_b), [sc] "f"(scale)
				: "t0", "t1", "f0", "f1", "f2", "f3", "memory",
				  "v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7",
				  "v8", "v9", "v10", "v11", "v15",
				  "v16", "v17", "v18", "v19", "v20", "v21", "v22", "v23",
				  "v24", "v25", "v26", "v27", "v28", "v29", "v30", "v31"
			);
		}
		if (eff_len & 1) {
			const size_t vl4 = 128;
			vfloat32m4_t kv = __riscv_vle32_v_f32m4(kp, vl4);
			float s0 = k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(__riscv_vle32_v_f32m4(qA, vl4), kv, vl4)) * scale;
			float s1 = k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(__riscv_vle32_v_f32m4(qB, vl4), kv, vl4)) * scale;
			*sp0 = s0; *sp1 = s1;
			if (s0 > max0) max0 = s0;
			if (s1 > max1) max1 = s1;
		}

		/* Pass 2: vectorized softmax for both heads */
		size_t vlmax = __riscv_vsetvlmax_e32m4();
		vfloat32m4_t vs0 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		vfloat32m4_t vs1 = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
		int rem = eff_len;
		float *p0p = sc0, *p1p = sc1;
		while (rem > 0) {
			size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
			vfloat32m4_t e0 = k3ai_rvv_exp_f32m4(__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(p0p, vl), max0, vl), vl);
			vfloat32m4_t e1 = k3ai_rvv_exp_f32m4(__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(p1p, vl), max1, vl), vl);
			__riscv_vse32_v_f32m4(p0p, e0, vl);
			__riscv_vse32_v_f32m4(p1p, e1, vl);
			vs0 = __riscv_vfadd_vv_f32m4_tu(vs0, vs0, e0, vl);
			vs1 = __riscv_vfadd_vv_f32m4_tu(vs1, vs1, e1, vl);
			p0p += vl; p1p += vl; rem -= (int)vl;
		}
		float inv0 = 1.0f / k3ai_rvv_sum_f32m4(vs0);
		float inv1 = 1.0f / k3ai_rvv_sum_f32m4(vs1);

		/* Pass 3: load V[p] ONCE in e32m4 (128 floats = 512B), update BOTH oA and oB! */
		const size_t vl4 = 128;
		vfloat32m4_t vo0 = __riscv_vfmv_v_f_f32m4(0.0f, vl4);
		vfloat32m4_t vo1 = __riscv_vfmv_v_f_f32m4(0.0f, vl4);
		int p = 0;
		for (; p + 1 < eff_len; p += 2) {
			const float *vp0 = vbase + (size_t)p * kv_stride;
			const float *vp1 = vp0 + kv_stride;
			vfloat32m4_t vv0 = __riscv_vle32_v_f32m4(vp0, vl4);
			vfloat32m4_t vv1 = __riscv_vle32_v_f32m4(vp1, vl4);
			vo0 = __riscv_vfmacc_vf_f32m4(vo0, sc0[p],     vv0, vl4);
			vo1 = __riscv_vfmacc_vf_f32m4(vo1, sc1[p],     vv0, vl4);
			vo0 = __riscv_vfmacc_vf_f32m4(vo0, sc0[p + 1], vv1, vl4);
			vo1 = __riscv_vfmacc_vf_f32m4(vo1, sc1[p + 1], vv1, vl4);
		}
		if (p < eff_len) {
			vfloat32m4_t vv = __riscv_vle32_v_f32m4(vbase + (size_t)p * kv_stride, vl4);
			vo0 = __riscv_vfmacc_vf_f32m4(vo0, sc0[p], vv, vl4);
			vo1 = __riscv_vfmacc_vf_f32m4(vo1, sc1[p], vv, vl4);
		}
		__riscv_vse32_v_f32m4(oA, __riscv_vfmul_vf_f32m4(vo0, inv0, vl4), vl4);
		__riscv_vse32_v_f32m4(oB, __riscv_vfmul_vf_f32m4(vo1, inv1, vl4), vl4);
	}
}
/* FlashAttention-style 4-Row x 32-K Tiled RVV VLEN=1024 Causal Prefill GQA:
 *  - Zero vfredusum in Q*K (4 Q rows x 32 K positions computed via e32m1 vfmacc.vf)
 *  - K tile transposed ONCE into L1D kt[head_dim][32] and reused across all GQA heads sharing kvh
 *  - Online softmax per 32-K tile (tiny 32 KB stack, arbitrary context length, softcap + window)
 *  - V[p] loaded ONCE and accumulated across 4 query rows simultaneously (4x less V bandwidth)
 *  - Folded qb mapping (0, N-1, 1, N-2, ...) balances causal triangle across all 8 A100 cores! */
static void attn_gqa_prefill_tiled_worker(void *arg, int t0_idx, int t1_idx)
{
	const attn_gqa_rows_ctx_t *c = (const attn_gqa_rows_ctx_t *)arg;
	const int n_rows = c->n_rows;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int gqa = n_heads / n_kv_heads;
	const int n_qblocks = (n_rows + 3) / 4;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int window = c->window;

	if (__riscv_vlenb() != 128) {
		for (int tid = t0_idx; tid < t1_idx; tid++) {
			int kvh = tid / n_qblocks;
			int qb_raw = tid - kvh * n_qblocks;
			int qb = (qb_raw & 1) ? (n_qblocks - 1 - (qb_raw >> 1)) : (qb_raw >> 1);
			int r0 = qb * 4;
			int nt = (r0 + 4 <= n_rows) ? 4 : (n_rows - r0);
			for (int r = 0; r < nt; r++) {
				int g_base = (r0 + r) * n_heads + kvh * gqa;
				attn_gqa_rows_worker(arg, g_base, g_base + gqa);
			}
		}
		return;
	}

	float kt[256][32] __attribute__((aligned(64)));
	float sc[4][32] __attribute__((aligned(64)));
	/* Per-GQA-head online softmax state for up to 8 GQA heads x 4 query rows */
	float o_buf[8][4][256] __attribute__((aligned(64)));
	float m_st[8][4], l_st[8][4];
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t vneginf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);

	for (int tid = t0_idx; tid < t1_idx; tid++) {
		const int kvh = tid / n_qblocks;
		const int qb_raw = tid - kvh * n_qblocks;
		const int qb = (qb_raw & 1) ? (n_qblocks - 1 - (qb_raw >> 1)) : (qb_raw >> 1);
		const int r0 = qb * 4;
		const int nt = (r0 + 4 <= n_rows) ? 4 : (n_rows - r0);
		const int end_max = c->pos0 + r0 + nt;
		const int start_min = (window > 0 && c->pos0 + r0 + 1 > window)
			? (c->pos0 + r0 + 1 - window) : 0;

		int start_r[4], end_r[4];
		for (int r = 0; r < 4; r++) {
			int er = (r < nt) ? (c->pos0 + r0 + r + 1) : 0;
			end_r[r] = er;
			start_r[r] = (window > 0 && er > window) ? (er - window) : 0;
		}

		for (int gh = 0; gh < gqa; gh++) {
			for (int r = 0; r < nt; r++) {
				m_st[gh][r] = -3.402823466e38f;
				l_st[gh][r] = 0.0f;
				for (int d = 0; d < head_dim; d += 32)
					__riscv_vse32_v_f32m1(o_buf[gh][r] + d,
							      __riscv_vfmv_v_f_f32m1(0.0f, 32), 32);
			}
		}

		const float *kbase = c->k + (size_t)kvh * (size_t)head_dim;
		const float *vbase = c->v + (size_t)kvh * (size_t)head_dim;

		for (int p0 = start_min; p0 < end_max; p0 += 32) {
			const int kp_cnt = (p0 + 32 <= end_max) ? 32 : (end_max - p0);
			const size_t vl_k = (size_t)kp_cnt;

			/* Transpose K[p0..p0+kp_cnt-1, 0..head_dim-1] -> kt[d][tk] ONCE for all gqa heads */
			for (int tk = 0; tk < kp_cnt; tk++) {
				const float *kp = kbase + (size_t)(p0 + tk) * kv_stride;
				if (tk + 2 < kp_cnt) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 64);
				}
				for (int d = 0; d < head_dim; d += 32) {
					vfloat32m1_t kv = __riscv_vle32_v_f32m1(kp + d, 32);
					__riscv_vsse32_v_f32m1(&kt[d][tk], 32 * sizeof(float), kv, 32);
				}
			}

			for (int gh = 0; gh < gqa; gh++) {
				const int h = kvh * gqa + gh;
				const float *q0 = c->q + (size_t)((r0 + 0) * n_heads + h) * (size_t)head_dim;
				const float *q1 = (nt > 1) ? (c->q + (size_t)((r0 + 1) * n_heads + h) * (size_t)head_dim) : q0;
				const float *q2 = (nt > 2) ? (c->q + (size_t)((r0 + 2) * n_heads + h) * (size_t)head_dim) : q0;
				const float *q3 = (nt > 3) ? (c->q + (size_t)((r0 + 3) * n_heads + h) * (size_t)head_dim) : q0;

				/* 4 Q rows x kp_cnt K positions with ZERO vfredusum! */
				vfloat32m1_t s0 = __riscv_vfmv_v_f_f32m1(0.0f, vl_k);
				vfloat32m1_t s1 = __riscv_vfmv_v_f_f32m1(0.0f, vl_k);
				vfloat32m1_t s2 = __riscv_vfmv_v_f_f32m1(0.0f, vl_k);
				vfloat32m1_t s3 = __riscv_vfmv_v_f_f32m1(0.0f, vl_k);
				for (int d = 0; d < head_dim; d++) {
					vfloat32m1_t kv = __riscv_vle32_v_f32m1(kt[d], vl_k);
					s0 = __riscv_vfmacc_vf_f32m1(s0, q0[d], kv, vl_k);
					s1 = __riscv_vfmacc_vf_f32m1(s1, q1[d], kv, vl_k);
					s2 = __riscv_vfmacc_vf_f32m1(s2, q2[d], kv, vl_k);
					s3 = __riscv_vfmacc_vf_f32m1(s3, q3[d], kv, vl_k);
				}
				__riscv_vse32_v_f32m1(sc[0], __riscv_vfmul_vf_f32m1(s0, scale, vl_k), vl_k);
				__riscv_vse32_v_f32m1(sc[1], __riscv_vfmul_vf_f32m1(s1, scale, vl_k), vl_k);
				__riscv_vse32_v_f32m1(sc[2], __riscv_vfmul_vf_f32m1(s2, scale, vl_k), vl_k);
				__riscv_vse32_v_f32m1(sc[3], __riscv_vfmul_vf_f32m1(s3, scale, vl_k), vl_k);

				/* Optional softcap across valid scores */
				if (cap > 0.0f) {
					for (int r = 0; r < nt; r++) {
						vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(
							__riscv_vle32_v_f32m4(sc[r], vl_k), inv_cap, vl_k);
						vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, vl_k), cap, vl_k);
						__riscv_vse32_v_f32m4(sc[r], vs, vl_k);
					}
				}

				/* Online softmax update for each of the nt rows */
				int any_valid = 0;
				for (int r = 0; r < 4; r++) {
					if (r >= nt || p0 >= end_r[r] || p0 + kp_cnt <= start_r[r]) {
						for (int tk = 0; tk < kp_cnt; tk++) sc[r][tk] = 0.0f;
						continue;
					}
					any_valid = 1;
					const int lo = (start_r[r] > p0) ? (start_r[r] - p0) : 0;
					const int hi = (end_r[r] < p0 + kp_cnt) ? (end_r[r] - p0) : kp_cnt;
					for (int tk = 0; tk < lo; tk++) sc[r][tk] = -3.402823466e38f;
					for (int tk = hi; tk < kp_cnt; tk++) sc[r][tk] = -3.402823466e38f;

					vfloat32m1_t vrow = __riscv_vle32_v_f32m1(sc[r], vl_k);
					float tile_max = __riscv_vfmv_f_s_f32m1_f32(
						__riscv_vfredmax_vs_f32m1_f32m1(vrow, vneginf, vl_k));
					float m_old = m_st[gh][r];
					float m_new = (tile_max > m_old) ? tile_max : m_old;
					if (m_new > m_old && l_st[gh][r] > 0.0f) {
						float alpha = __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vlmul_trunc_v_f32m4_f32m1(
								k3ai_rvv_exp_f32m4(__riscv_vfmv_v_f_f32m4(m_old - m_new, 1), 1)));
						l_st[gh][r] *= alpha;
						for (int d = 0; d < head_dim; d += 32) {
							vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_buf[gh][r] + d, 32);
							__riscv_vse32_v_f32m1(o_buf[gh][r] + d, __riscv_vfmul_vf_f32m1(ov, alpha, 32), 32);
						}
					}
					m_st[gh][r] = m_new;
					vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
						__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sc[r], vl_k), m_new, vl_k), vl_k);
					__riscv_vse32_v_f32m4(sc[r], ve, vl_k);
					for (int tk = 0; tk < lo; tk++) sc[r][tk] = 0.0f;
					for (int tk = hi; tk < kp_cnt; tk++) sc[r][tk] = 0.0f;
					vfloat32m1_t vw = __riscv_vle32_v_f32m1(sc[r], vl_k);
					l_st[gh][r] += __riscv_vfmv_f_s_f32m1_f32(
						__riscv_vfredusum_vs_f32m1_f32m1(vw, vzero, vl_k));
				}

				if (!any_valid)
					continue;

				/* Shared-V 4-row accumulation: load V[p0+tk] ONCE for all 4 query rows! */
				if (head_dim == 128) {
					vfloat32m4_t o0 = __riscv_vle32_v_f32m4(o_buf[gh][0], 128);
					vfloat32m4_t o1 = __riscv_vle32_v_f32m4(o_buf[gh][1], 128);
					vfloat32m4_t o2 = __riscv_vle32_v_f32m4(o_buf[gh][2], 128);
					vfloat32m4_t o3 = __riscv_vle32_v_f32m4(o_buf[gh][3], 128);
					for (int tk = 0; tk < kp_cnt; tk++) {
						const float *vp = vbase + (size_t)(p0 + tk) * kv_stride;
						if (tk + 2 < kp_cnt) {
							const float *pf = vp + 2 * kv_stride;
							k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
						}
						vfloat32m4_t vv = __riscv_vle32_v_f32m4(vp, 128);
						o0 = __riscv_vfmacc_vf_f32m4(o0, sc[0][tk], vv, 128);
						o1 = __riscv_vfmacc_vf_f32m4(o1, sc[1][tk], vv, 128);
						o2 = __riscv_vfmacc_vf_f32m4(o2, sc[2][tk], vv, 128);
						o3 = __riscv_vfmacc_vf_f32m4(o3, sc[3][tk], vv, 128);
					}
					__riscv_vse32_v_f32m4(o_buf[gh][0], o0, 128);
					__riscv_vse32_v_f32m4(o_buf[gh][1], o1, 128);
					__riscv_vse32_v_f32m4(o_buf[gh][2], o2, 128);
					__riscv_vse32_v_f32m4(o_buf[gh][3], o3, 128);
				} else if (head_dim == 64) {
					vfloat32m2_t o0 = __riscv_vle32_v_f32m2(o_buf[gh][0], 64);
					vfloat32m2_t o1 = __riscv_vle32_v_f32m2(o_buf[gh][1], 64);
					vfloat32m2_t o2 = __riscv_vle32_v_f32m2(o_buf[gh][2], 64);
					vfloat32m2_t o3 = __riscv_vle32_v_f32m2(o_buf[gh][3], 64);
					for (int tk = 0; tk < kp_cnt; tk++) {
						const float *vp = vbase + (size_t)(p0 + tk) * kv_stride;
						vfloat32m2_t vv = __riscv_vle32_v_f32m2(vp, 64);
						o0 = __riscv_vfmacc_vf_f32m2(o0, sc[0][tk], vv, 64);
						o1 = __riscv_vfmacc_vf_f32m2(o1, sc[1][tk], vv, 64);
						o2 = __riscv_vfmacc_vf_f32m2(o2, sc[2][tk], vv, 64);
						o3 = __riscv_vfmacc_vf_f32m2(o3, sc[3][tk], vv, 64);
					}
					__riscv_vse32_v_f32m2(o_buf[gh][0], o0, 64);
					__riscv_vse32_v_f32m2(o_buf[gh][1], o1, 64);
					__riscv_vse32_v_f32m2(o_buf[gh][2], o2, 64);
					__riscv_vse32_v_f32m2(o_buf[gh][3], o3, 64);
				} else {
					/* head_dim == 256: two 128-float halves in e32m4 */
					for (int half = 0; half < 256; half += 128) {
						vfloat32m4_t o0 = __riscv_vle32_v_f32m4(o_buf[gh][0] + half, 128);
						vfloat32m4_t o1 = __riscv_vle32_v_f32m4(o_buf[gh][1] + half, 128);
						vfloat32m4_t o2 = __riscv_vle32_v_f32m4(o_buf[gh][2] + half, 128);
						vfloat32m4_t o3 = __riscv_vle32_v_f32m4(o_buf[gh][3] + half, 128);
						for (int tk = 0; tk < kp_cnt; tk++) {
							const float *vp = vbase + (size_t)(p0 + tk) * kv_stride + half;
							vfloat32m4_t vv = __riscv_vle32_v_f32m4(vp, 128);
							o0 = __riscv_vfmacc_vf_f32m4(o0, sc[0][tk], vv, 128);
							o1 = __riscv_vfmacc_vf_f32m4(o1, sc[1][tk], vv, 128);
							o2 = __riscv_vfmacc_vf_f32m4(o2, sc[2][tk], vv, 128);
							o3 = __riscv_vfmacc_vf_f32m4(o3, sc[3][tk], vv, 128);
						}
						__riscv_vse32_v_f32m4(o_buf[gh][0] + half, o0, 128);
						__riscv_vse32_v_f32m4(o_buf[gh][1] + half, o1, 128);
						__riscv_vse32_v_f32m4(o_buf[gh][2] + half, o2, 128);
						__riscv_vse32_v_f32m4(o_buf[gh][3] + half, o3, 128);
					}
				}
			}
		}

		/* Final normalize and store out[r0+r, h, 0..head_dim-1] */
		for (int gh = 0; gh < gqa; gh++) {
			const int h = kvh * gqa + gh;
			for (int r = 0; r < nt; r++) {
				float inv = (l_st[gh][r] > 0.0f) ? (1.0f / l_st[gh][r]) : 0.0f;
				float *outh = c->out + (size_t)((r0 + r) * n_heads + h) * (size_t)head_dim;
				for (int d = 0; d < head_dim; d += 32) {
					vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_buf[gh][r] + d, 32);
					__riscv_vse32_v_f32m1(outh + d, __riscv_vfmul_vf_f32m1(ov, inv, 32), 32);
				}
			}
		}
	}
}

/* ==================== IME2 vfwmadot 16x32 FlashAttention Prefill (O(1) Stack, Unlimited 10K-100K+ Ctx) ==================== */
#if defined(__riscv_zvfh)
static inline void fa_pack_f32_to_f16_scaled(uint16_t *dst, const float *src, int n, float scale)
{
	_Float16 *d = (_Float16 *)dst;
	int rem = n;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
		vfloat32m4_t v = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(src, vl), scale, vl);
		__riscv_vse16_v_f16m2(d, __riscv_vfncvt_f_f_w_f16m2(v, vl), vl);
		src += vl; d += vl; rem -= (int)vl;
	}
}

static inline void fa_pack_f32_to_f16(uint16_t *dst, const float *src, int n)
{
	_Float16 *d = (_Float16 *)dst;
	int rem = n;
	while (rem > 0) {
		size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
		vfloat32m4_t v = __riscv_vle32_v_f32m4(src, vl);
		__riscv_vse16_v_f16m2(d, __riscv_vfncvt_f_f_w_f16m2(v, vl), vl);
		src += vl; d += vl; rem -= (int)vl;
	}
}

static inline void fa_copy16b(void *dst, const void *src)
{
	uint64_t *d = (uint64_t *)dst;
	const uint64_t *s = (const uint64_t *)src;
	d[0] = s[0];
	d[1] = s[1];
}

static inline int fa_ime2_choose_grp(int n_rows, int n_kv_heads, int rpb, int pos0)
{
	int n_qblocks = (n_rows + rpb - 1) / rpb;
	int grp = 8;
	while (grp > 1 && n_kv_heads * ((n_qblocks + grp - 1) / grp) < 8)
		grp >>= 1;
	if (pos0 < 128 && grp > 4 && n_kv_heads * ((n_qblocks + 3) / 4) >= 16)
		grp = 4; /* better causal triangle load balance on chunk 0 */
	return grp;
}

/*
 * A100 IME2 vfwmadot 16x32 FlashAttention-2 Prefill (up to 8x Q-block KV reuse):
 *   - Groups up to 8 x 16 = 128 Q vectors sharing the SAME kvh per K/V tile load!
 *   - Cuts K/V DRAM reads, FP32->FP16 conversion, and V transpose by 8x on 10K-100K+ ctx!
 *   - Accumulates O directly in c->out (zero o_buf stack, fixed ~111 KB O(1) stack).
 *   - S = Q_f16[16, D] * K_f16[32, D]^T & O += P_f16[16, 32] * V_f16[32, D] via vfwmadot.
 */
static void attn_gqa_prefill_ime2_worker(void *arg, int t0_idx, int t1_idx)
{
	const attn_gqa_rows_ctx_t *c = (const attn_gqa_rows_ctx_t *)arg;
	const int n_rows = c->n_rows;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int gqa = n_heads / n_kv_heads;
	const int rpb = 16 / gqa;
	const int n_qblocks = (n_rows + rpb - 1) / rpb;
	const int grp = fa_ime2_choose_grp(n_rows, n_kv_heads, rpb, c->pos0);
	const int n_groups = (n_qblocks + grp - 1) / grp;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int window = c->window;
	const int d_kt = head_dim / 8;

	if (__riscv_vlenb() != 128) {
		for (int tid = t0_idx; tid < t1_idx; tid++) {
			int kvh = tid / n_groups;
			int gb_raw = tid - kvh * n_groups;
			int gb = (gb_raw & 1) ? (n_groups - 1 - (gb_raw >> 1)) : (gb_raw >> 1);
			int qb0 = gb * grp;
			int nb_cur = (qb0 + grp <= n_qblocks) ? grp : (n_qblocks - qb0);
			for (int b = 0; b < nb_cur; b++) {
				int r0 = (qb0 + b) * rpb;
				int nt = (r0 + rpb <= n_rows) ? rpb : (n_rows - r0);
				for (int r = 0; r < nt; r++) {
					int g_base = (r0 + r) * n_heads + kvh * gqa;
					attn_gqa_rows_worker(arg, g_base, g_base + gqa);
				}
			}
		}
		return;
	}

	uint16_t a_q[8][32 * 128] __attribute__((aligned(64))); /* 64 KB: 8 Q-blocks */
	uint16_t a_p[8][4 * 128]  __attribute__((aligned(64))); /*  8 KB */
	uint16_t b_k[32 * 256]    __attribute__((aligned(64))); /* 16 KB: shared K tile */
	uint16_t v_f16[32][256]   __attribute__((aligned(64))); /* 16 KB: shared V tile */
	uint16_t b_v[4 * 256]     __attribute__((aligned(64))); /*  2 KB: shared V pack */
	float    sc_tiles[8 * 64] __attribute__((aligned(64))); /*  2 KB */
	float    sc_row[16][32]   __attribute__((aligned(64))); /*  2 KB */
	uint16_t tmp_q[256]       __attribute__((aligned(64)));
	uint16_t tmp_k[256]       __attribute__((aligned(64)));

	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t vneginf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);
	vfloat32m1_t vzero32 = __riscv_vfmv_v_f_f32m1(0.0f, 32);

	for (int tid = t0_idx; tid < t1_idx; tid++) {
		const int kvh = tid / n_groups;
		const int gb_raw = tid - kvh * n_groups;
		const int gb = (gb_raw & 1) ? (n_groups - 1 - (gb_raw >> 1)) : (gb_raw >> 1);
		const int qb0 = gb * grp;
		const int nb_cur = (qb0 + grp <= n_qblocks) ? grp : (n_qblocks - qb0);
		if (nb_cur <= 0) continue;

		int nq_b[8], b_start_min[8], b_end_max[8];
		int start_q[8][16], end_q[8][16];
		float m_st[8][16], l_st[8][16];
		float *out_ptr[8][16];

		for (int b = 0; b < nb_cur; b++) {
			const int r0 = (qb0 + b) * rpb;
			const int nt = (r0 + rpb <= n_rows) ? rpb : (n_rows - r0);
			const int nq = nt * gqa;
			nq_b[b] = nq;
			b_end_max[b] = c->pos0 + r0 + nt;
			b_start_min[b] = (window > 0 && c->pos0 + r0 + 1 > window)
				? (c->pos0 + r0 + 1 - window) : 0;

			for (int q = 0; q < 16; q++) {
				m_st[b][q] = -3.402823466e38f;
				l_st[b][q] = 0.0f;
				if (q < nq) {
					int r = q / gqa;
					int er = c->pos0 + r0 + r + 1;
					end_q[b][q] = er;
					start_q[b][q] = (window > 0 && er > window) ? (er - window) : 0;
					const int h = kvh * gqa + (q - r * gqa);
					const size_t row_off = (size_t)((r0 + r) * n_heads + h) * (size_t)head_dim;
					const float *qp = c->q + row_off;
					float *op = c->out + row_off;
					out_ptr[b][q] = op;
					fa_pack_f32_to_f16_scaled(tmp_q, qp, head_dim, scale);
					for (int kt = 0; kt < d_kt; kt++)
						fa_copy16b(a_q[b] + (size_t)kt * 128u + (size_t)q * 8u, tmp_q + kt * 8);
					for (int d = 0; d < head_dim; d += 32)
						__riscv_vse32_v_f32m1(op + d, vzero32, 32);
				} else {
					end_q[b][q] = 0;
					start_q[b][q] = 0;
					out_ptr[b][q] = NULL;
					for (int kt = 0; kt < d_kt; kt++) {
						uint64_t *z = (uint64_t *)(a_q[b] + (size_t)kt * 128u + (size_t)q * 8u);
						z[0] = 0; z[1] = 0;
					}
				}
			}
		}

		const int grp_start_min = b_start_min[0];
		const int grp_end_max = b_end_max[nb_cur - 1];
		const float *kbase = c->k + (size_t)kvh * (size_t)head_dim;
		const float *vbase = c->v + (size_t)kvh * (size_t)head_dim;

		for (int p0 = grp_start_min; p0 < grp_end_max; p0 += 32) {
			const int kp_cnt = (p0 + 32 <= grp_end_max) ? 32 : (grp_end_max - p0);

			/* Pack K[p0..p0+kp_cnt-1] ONCE for all nb_cur Q-blocks (up to 128 Q vectors!) */
			for (int tk = 0; tk < kp_cnt; tk++) {
				const float *kp = kbase + (size_t)(p0 + tk) * kv_stride;
				if (tk + 2 < kp_cnt) {
					const float *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 64);
					if (head_dim >= 256) {
						k3ai_prefetch_r(pf + 128);
						k3ai_prefetch_r(pf + 192);
					}
				}
				fa_pack_f32_to_f16(tmp_k, kp, head_dim);
				for (int kt = 0; kt < d_kt; kt++)
					fa_copy16b(b_k + (size_t)kt * 256u + (size_t)tk * 8u, tmp_k + kt * 8);
			}
			for (int tk = kp_cnt; tk < 32; tk++) {
				for (int kt = 0; kt < d_kt; kt++) {
					uint64_t *z = (uint64_t *)(b_k + (size_t)kt * 256u + (size_t)tk * 8u);
					z[0] = 0; z[1] = 0;
				}
			}

			int any_valid = 0;
			uint8_t sub_valid[8];
			for (int b = 0; b < nb_cur; b++) {
				if (p0 >= b_end_max[b] || p0 + kp_cnt <= b_start_min[b]) {
					sub_valid[b] = 0;
					continue;
				}
				/* S = Q_f16[16, D] * K_f16[32, D]^T via IME2 vfwmadot */
				k3ai_ime2_f16_16x32_vfwmadot(a_q[b], b_k, sc_tiles, d_kt);

				int b_any = 0;
				const int nq = nq_b[b];
				for (int q = 0; q < 16; q++) {
					if (q >= nq || p0 >= end_q[b][q] || p0 + kp_cnt <= start_q[b][q]) {
						for (int kt = 0; kt < 4; kt++) {
							uint64_t *z = (uint64_t *)(a_p[b] + (size_t)kt * 128u + (size_t)q * 8u);
							z[0] = 0; z[1] = 0;
						}
						continue;
					}
					b_any = 1;
					const int mr = q >> 3, r = q & 7;
					for (int sub = 0; sub < 4; sub++) {
						const float *src = sc_tiles + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
						__riscv_vse32_v_f32m1(sc_row[q] + sub * 8, __riscv_vle32_v_f32m1(src, 8), 8);
					}
					if (cap > 0.0f) {
						vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(
							__riscv_vle32_v_f32m4(sc_row[q], (size_t)kp_cnt), inv_cap, (size_t)kp_cnt);
						vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, (size_t)kp_cnt), cap, (size_t)kp_cnt);
						__riscv_vse32_v_f32m4(sc_row[q], vs, (size_t)kp_cnt);
					}
					const int lo = (start_q[b][q] > p0) ? (start_q[b][q] - p0) : 0;
					const int hi = (end_q[b][q] < p0 + kp_cnt) ? (end_q[b][q] - p0) : kp_cnt;
					for (int tk = 0; tk < lo; tk++) sc_row[q][tk] = -3.402823466e38f;
					for (int tk = hi; tk < 32; tk++) sc_row[q][tk] = -3.402823466e38f;

					vfloat32m1_t vrow = __riscv_vle32_v_f32m1(sc_row[q], (size_t)kp_cnt);
					float tile_max = __riscv_vfmv_f_s_f32m1_f32(
						__riscv_vfredmax_vs_f32m1_f32m1(vrow, vneginf, (size_t)kp_cnt));
					float m_old = m_st[b][q];
					float m_new = (tile_max > m_old) ? tile_max : m_old;
					if (m_new > m_old && l_st[b][q] > 0.0f) {
						float alpha = __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vlmul_trunc_v_f32m4_f32m1(
								k3ai_rvv_exp_f32m4(__riscv_vfmv_v_f_f32m4(m_old - m_new, 1), 1)));
						l_st[b][q] *= alpha;
						float *op = out_ptr[b][q];
						for (int d = 0; d < head_dim; d += 32) {
							vfloat32m1_t ov = __riscv_vle32_v_f32m1(op + d, 32);
							__riscv_vse32_v_f32m1(op + d, __riscv_vfmul_vf_f32m1(ov, alpha, 32), 32);
						}
					}
					m_st[b][q] = m_new;
					vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
						__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sc_row[q], (size_t)kp_cnt), m_new, (size_t)kp_cnt),
						(size_t)kp_cnt);
					__riscv_vse32_v_f32m4(sc_row[q], ve, (size_t)kp_cnt);
					for (int tk = 0; tk < lo; tk++) sc_row[q][tk] = 0.0f;
					for (int tk = hi; tk < 32; tk++) sc_row[q][tk] = 0.0f;
					vfloat32m1_t vw = __riscv_vle32_v_f32m1(sc_row[q], 32);
					l_st[b][q] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(vw, vzero, 32));

					vfloat16mf2_t vp16 = __riscv_vfncvt_f_f_w_f16mf2(vw, 32);
					__riscv_vse16_v_f16mf2((_Float16 *)tmp_k, vp16, 32);
					for (int kt = 0; kt < 4; kt++)
						fa_copy16b(a_p[b] + (size_t)kt * 128u + (size_t)q * 8u, tmp_k + kt * 8);
				}
				sub_valid[b] = (uint8_t)b_any;
				any_valid |= b_any;
			}

			if (!any_valid)
				continue;

			/* Convert V[p0..p0+kp_cnt-1] FP32 -> FP16 ONCE for all nb_cur Q-blocks! */
			for (int tk = 0; tk < kp_cnt; tk++) {
				const float *vp = vbase + (size_t)(p0 + tk) * kv_stride;
				if (tk + 2 < kp_cnt) {
					const float *pf = vp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					k3ai_prefetch_r(pf + 64);
					if (head_dim >= 256) {
						k3ai_prefetch_r(pf + 128);
						k3ai_prefetch_r(pf + 192);
					}
				}
				fa_pack_f32_to_f16(v_f16[tk], vp, head_dim);
			}
			for (int tk = kp_cnt; tk < 32; tk++) {
				for (int d = 0; d < head_dim; d += 32)
					__riscv_vse16_v_u16mf2(v_f16[tk] + d, __riscv_vmv_v_x_u16mf2(0, 32), 32);
			}

			/* Transpose V block ONCE per d0, reuse across all nb_cur Q-blocks via vfwmadot! */
			for (int d0 = 0; d0 < head_dim; d0 += 32) {
				for (int kt = 0; kt < 4; kt++) {
					uint16_t *bdst = b_v + (size_t)kt * 256u;
					for (int j = 0; j < 8; j++) {
						vuint16mf2_t vv = __riscv_vle16_v_u16mf2(v_f16[kt * 8 + j] + d0, 32);
						__riscv_vsse16_v_u16mf2(bdst + j, 8 * sizeof(uint16_t), vv, 32);
					}
				}
				for (int b = 0; b < nb_cur; b++) {
					if (!sub_valid[b])
						continue;
					k3ai_ime2_f16_16x32_vfwmadot(a_p[b], b_v, sc_tiles, 4);
					const int nq = nq_b[b];
					for (int q = 0; q < nq; q++) {
						const int mr = q >> 3, r = q & 7;
						float *odst = out_ptr[b][q] + d0;
						for (int sub = 0; sub < 4; sub++) {
							const float *src = sc_tiles + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
							float *dp = odst + sub * 8;
							vfloat32m1_t vo = __riscv_vle32_v_f32m1(dp, 8);
							vfloat32m1_t vs = __riscv_vle32_v_f32m1(src, 8);
							__riscv_vse32_v_f32m1(dp, __riscv_vfadd_vv_f32m1(vo, vs, 8), 8);
						}
					}
				}
			}
		}

		/* Final normalize in-place in c->out */
		for (int b = 0; b < nb_cur; b++) {
			const int nq = nq_b[b];
			for (int q = 0; q < nq; q++) {
				float inv = (l_st[b][q] > 0.0f) ? (1.0f / l_st[b][q]) : 0.0f;
				float *outh = out_ptr[b][q];
				for (int d = 0; d < head_dim; d += 32) {
					vfloat32m1_t ov = __riscv_vle32_v_f32m1(outh + d, 32);
					__riscv_vse32_v_f32m1(outh + d, __riscv_vfmul_vf_f32m1(ov, inv, 32), 32);
				}
			}
		}
	}
}
#endif /* __riscv_zvfh */

/* ==================== 8-Core GQA FlashDecoding (O(1) Stack, Unlimited 10K-100K+ Ctx) ==================== */
typedef struct {
	const float *q;
	const float *k;
	const float *v;
	int          n_heads;
	int          n_kv_heads;
	int          head_dim;
	int          start_pos;
	int          eff_len;
	int          n_splits;
	float        scale;
	float        softcap;
	float       *o_part; /* [n_heads * n_splits * head_dim] */
	float       *m_part; /* [n_heads * n_splits] */
	float       *l_part; /* [n_heads * n_splits] */
} flash_decode_ctx_t;

static void attn_gqa_flash_decode_worker(void *arg, int t0, int t1)
{
	const flash_decode_ctx_t *c = (const flash_decode_ctx_t *)arg;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int gqa = n_heads / n_kv_heads;
	const int n_splits = c->n_splits;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int vlenb = (int)__riscv_vlenb();

	float q_loc[8][256] __attribute__((aligned(64)));
	float o_loc[8][256] __attribute__((aligned(64)));
	float sc[8][32]     __attribute__((aligned(64)));
	float m_loc[8], l_loc[8];
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t vneginf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);

	for (int tid = t0; tid < t1; tid++) {
		const int kvh = tid / n_splits;
		const int sp  = tid - kvh * n_splits;
		const int p_begin = (c->eff_len * sp) / n_splits;
		const int p_end   = (c->eff_len * (sp + 1)) / n_splits;

		for (int gh = 0; gh < gqa; gh++) {
			const int h = kvh * gqa + gh;
			const float *qh = c->q + (size_t)h * (size_t)head_dim;
			for (int d = 0; d < head_dim; d++) {
				q_loc[gh][d] = qh[d] * scale;
				o_loc[gh][d] = 0.0f;
			}
			m_loc[gh] = -3.402823466e38f;
			l_loc[gh] = 0.0f;
		}

		const float *kbase = c->k + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
		const float *vbase = c->v + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;

		for (int p0 = p_begin; p0 < p_end; p0 += 32) {
			const int cnt = (p0 + 32 <= p_end) ? 32 : (p_end - p0);

			/* Pass 1: load each K[p] ONCE and dot against ALL gqa heads! */
			if (head_dim == 256 && gqa == 4 && vlenb == 128) {
				const size_t vl = 64; /* e32m2 = 64 floats */
				for (int j = 0; j < cnt; j++) {
					const float *kp = kbase + (size_t)(p0 + j) * kv_stride;
					if (j + 2 < cnt) {
						const float *pf = kp + 2 * kv_stride;
						k3ai_prefetch_r(pf +   0); k3ai_prefetch_r(pf +  64);
						k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
					}
					vfloat32m2_t k0 = __riscv_vle32_v_f32m2(kp +   0, vl);
					vfloat32m2_t k1 = __riscv_vle32_v_f32m2(kp +  64, vl);
					vfloat32m2_t k2 = __riscv_vle32_v_f32m2(kp + 128, vl);
					vfloat32m2_t k3 = __riscv_vle32_v_f32m2(kp + 192, vl);
					vfloat32m2_t a0 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
						__riscv_vfmacc_vv_f32m2(__riscv_vfmul_vv_f32m2(k0, __riscv_vle32_v_f32m2(q_loc[0] +   0, vl), vl),
							k1, __riscv_vle32_v_f32m2(q_loc[0] +  64, vl), vl),
						k2, __riscv_vle32_v_f32m2(q_loc[0] + 128, vl), vl),
						k3, __riscv_vle32_v_f32m2(q_loc[0] + 192, vl), vl);
					vfloat32m2_t a1 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
						__riscv_vfmacc_vv_f32m2(__riscv_vfmul_vv_f32m2(k0, __riscv_vle32_v_f32m2(q_loc[1] +   0, vl), vl),
							k1, __riscv_vle32_v_f32m2(q_loc[1] +  64, vl), vl),
						k2, __riscv_vle32_v_f32m2(q_loc[1] + 128, vl), vl),
						k3, __riscv_vle32_v_f32m2(q_loc[1] + 192, vl), vl);
					vfloat32m2_t a2 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
						__riscv_vfmacc_vv_f32m2(__riscv_vfmul_vv_f32m2(k0, __riscv_vle32_v_f32m2(q_loc[2] +   0, vl), vl),
							k1, __riscv_vle32_v_f32m2(q_loc[2] +  64, vl), vl),
						k2, __riscv_vle32_v_f32m2(q_loc[2] + 128, vl), vl),
						k3, __riscv_vle32_v_f32m2(q_loc[2] + 192, vl), vl);
					vfloat32m2_t a3 = __riscv_vfmacc_vv_f32m2(__riscv_vfmacc_vv_f32m2(
						__riscv_vfmacc_vv_f32m2(__riscv_vfmul_vv_f32m2(k0, __riscv_vle32_v_f32m2(q_loc[3] +   0, vl), vl),
							k1, __riscv_vle32_v_f32m2(q_loc[3] +  64, vl), vl),
						k2, __riscv_vle32_v_f32m2(q_loc[3] + 128, vl), vl),
						k3, __riscv_vle32_v_f32m2(q_loc[3] + 192, vl), vl);
					vfloat32m1_t r0 = __riscv_vfredusum_vs_f32m2_f32m1(a0, vzero, vl);
					vfloat32m1_t r1 = __riscv_vfredusum_vs_f32m2_f32m1(a1, vzero, vl);
					vfloat32m1_t r2 = __riscv_vfredusum_vs_f32m2_f32m1(a2, vzero, vl);
					vfloat32m1_t r3 = __riscv_vfredusum_vs_f32m2_f32m1(a3, vzero, vl);
					sc[0][j] = __riscv_vfmv_f_s_f32m1_f32(r0);
					sc[1][j] = __riscv_vfmv_f_s_f32m1_f32(r1);
					sc[2][j] = __riscv_vfmv_f_s_f32m1_f32(r2);
					sc[3][j] = __riscv_vfmv_f_s_f32m1_f32(r3);
				}
			} else if (head_dim == 128 && gqa == 2 && vlenb == 128) {
				const size_t vl = 128;
				vfloat32m4_t q0 = __riscv_vle32_v_f32m4(q_loc[0], vl);
				vfloat32m4_t q1 = __riscv_vle32_v_f32m4(q_loc[1], vl);
				for (int j = 0; j < cnt; j++) {
					const float *kp = kbase + (size_t)(p0 + j) * kv_stride;
					if (j + 2 < cnt) {
						k3ai_prefetch_r(kp + 2 * kv_stride);
						k3ai_prefetch_r(kp + 2 * kv_stride + 64);
					}
					vfloat32m4_t kv = __riscv_vle32_v_f32m4(kp, vl);
					sc[0][j] = k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(q0, kv, vl));
					sc[1][j] = k3ai_rvv_sum_f32m4(__riscv_vfmul_vv_f32m4(q1, kv, vl));
				}
			} else {
				size_t vlmax = __riscv_vsetvlmax_e32m4();
				for (int j = 0; j < cnt; j++) {
					const float *kp = kbase + (size_t)(p0 + j) * kv_stride;
					for (int gh = 0; gh < gqa; gh++) {
						vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
						int rem = head_dim;
						const float *qp = q_loc[gh], *kk = kp;
						while (rem > 0) {
							size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
							acc = __riscv_vfmacc_vv_f32m4_tu(acc,
								__riscv_vle32_v_f32m4(qp, vl),
								__riscv_vle32_v_f32m4(kk, vl), vl);
							qp += vl; kk += vl; rem -= (int)vl;
						}
						sc[gh][j] = k3ai_rvv_sum_f32m4(acc);
					}
				}
			}

			/* Pass 2: vectorized online softmax for all gqa heads */
			const size_t vl_c = (size_t)cnt;
			for (int gh = 0; gh < gqa; gh++) {
				if (cap > 0.0f) {
					vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(sc[gh], vl_c), inv_cap, vl_c);
					vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, vl_c), cap, vl_c);
					__riscv_vse32_v_f32m4(sc[gh], vs, vl_c);
				}
				vfloat32m4_t vrow = __riscv_vle32_v_f32m4(sc[gh], vl_c);
				float tile_max = __riscv_vfmv_f_s_f32m1_f32(
					__riscv_vfredmax_vs_f32m4_f32m1(vrow, vneginf, vl_c));
				float m_old = m_loc[gh];
				float m_new = (tile_max > m_old) ? tile_max : m_old;
				if (m_new > m_old && l_loc[gh] > 0.0f) {
					float alpha = attn_scalar_exp_f32(m_old - m_new);
					l_loc[gh] *= alpha;
					int d = 0;
					while (d < head_dim) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
						vfloat32m4_t ov = __riscv_vle32_v_f32m4(o_loc[gh] + d, vl);
						__riscv_vse32_v_f32m4(o_loc[gh] + d, __riscv_vfmul_vf_f32m4(ov, alpha, vl), vl);
						d += (int)vl;
					}
				}
				m_loc[gh] = m_new;
				vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vfsub_vf_f32m4(vrow, m_new, vl_c), vl_c);
				__riscv_vse32_v_f32m4(sc[gh], ve, vl_c);
				l_loc[gh] += __riscv_vfmv_f_s_f32m1_f32(
					__riscv_vfredusum_vs_f32m4_f32m1(ve, vzero, vl_c));
			}

			/* Pass 3: load each V[p] ONCE and update ALL gqa heads in registers! */
			if (head_dim == 256 && gqa == 4 && vlenb == 128) {
				const size_t vl = 128;
				for (int half = 0; half < 256; half += 128) {
					vfloat32m4_t o0 = __riscv_vle32_v_f32m4(o_loc[0] + half, vl);
					vfloat32m4_t o1 = __riscv_vle32_v_f32m4(o_loc[1] + half, vl);
					vfloat32m4_t o2 = __riscv_vle32_v_f32m4(o_loc[2] + half, vl);
					vfloat32m4_t o3 = __riscv_vle32_v_f32m4(o_loc[3] + half, vl);
					for (int j = 0; j < cnt; j++) {
						const float *vp = vbase + (size_t)(p0 + j) * kv_stride + half;
						if (half == 0 && j + 2 < cnt) {
							const float *pf = vp + 2 * kv_stride;
							k3ai_prefetch_r(pf +   0); k3ai_prefetch_r(pf +  64);
							k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
						}
						vfloat32m4_t vv = __riscv_vle32_v_f32m4(vp, vl);
						o0 = __riscv_vfmacc_vf_f32m4(o0, sc[0][j], vv, vl);
						o1 = __riscv_vfmacc_vf_f32m4(o1, sc[1][j], vv, vl);
						o2 = __riscv_vfmacc_vf_f32m4(o2, sc[2][j], vv, vl);
						o3 = __riscv_vfmacc_vf_f32m4(o3, sc[3][j], vv, vl);
					}
					__riscv_vse32_v_f32m4(o_loc[0] + half, o0, vl);
					__riscv_vse32_v_f32m4(o_loc[1] + half, o1, vl);
					__riscv_vse32_v_f32m4(o_loc[2] + half, o2, vl);
					__riscv_vse32_v_f32m4(o_loc[3] + half, o3, vl);
				}
			} else if (head_dim == 128 && gqa == 2 && vlenb == 128) {
				const size_t vl = 128;
				vfloat32m4_t o0 = __riscv_vle32_v_f32m4(o_loc[0], vl);
				vfloat32m4_t o1 = __riscv_vle32_v_f32m4(o_loc[1], vl);
				for (int j = 0; j < cnt; j++) {
					const float *vp = vbase + (size_t)(p0 + j) * kv_stride;
					if (j + 2 < cnt) {
						k3ai_prefetch_r(vp + 2 * kv_stride);
						k3ai_prefetch_r(vp + 2 * kv_stride + 64);
					}
					vfloat32m4_t vv = __riscv_vle32_v_f32m4(vp, vl);
					o0 = __riscv_vfmacc_vf_f32m4(o0, sc[0][j], vv, vl);
					o1 = __riscv_vfmacc_vf_f32m4(o1, sc[1][j], vv, vl);
				}
				__riscv_vse32_v_f32m4(o_loc[0], o0, vl);
				__riscv_vse32_v_f32m4(o_loc[1], o1, vl);
			} else {
				for (int j = 0; j < cnt; j++) {
					const float *vp = vbase + (size_t)(p0 + j) * kv_stride;
					int d = 0;
					while (d < head_dim) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
						vfloat32m4_t vv = __riscv_vle32_v_f32m4(vp + d, vl);
						for (int gh = 0; gh < gqa; gh++) {
							vfloat32m4_t vo = __riscv_vle32_v_f32m4(o_loc[gh] + d, vl);
							__riscv_vse32_v_f32m4(o_loc[gh] + d,
									      __riscv_vfmacc_vf_f32m4(vo, sc[gh][j], vv, vl), vl);
						}
						d += (int)vl;
					}
				}
			}
		}

		for (int gh = 0; gh < gqa; gh++) {
			const int h = kvh * gqa + gh;
			const int slot = h * n_splits + sp;
			c->m_part[slot] = m_loc[gh];
			c->l_part[slot] = l_loc[gh];
			float *odst = c->o_part + (size_t)slot * (size_t)head_dim;
			for (int d = 0; d < head_dim; d++)
				odst[d] = o_loc[gh][d];
		}
	}
}
#endif

void k3ai_attention_gqa_rows_f32(const float *q, const float *k, const float *v,
				 float *out, int n_rows, int n_heads,
				 int n_kv_heads, int head_dim, int pos0,
				 float scale, float softcap, int window)
{
	if (n_rows <= 0 || n_heads <= 0 || n_kv_heads <= 0 || head_dim <= 0)
		return;
	attn_gqa_rows_ctx_t ctx = {
		q, k, v, out, n_rows, n_heads, n_kv_heads, head_dim,
		pos0, scale, softcap, window
	};
#ifdef __riscv_vector
	if (n_rows == 1 && head_dim == 128 && n_heads == n_kv_heads * 2 &&
	    n_kv_heads >= 8 && softcap <= 0.0f && pos0 + 1 <= 4096) {
		k3ai_parallel_for(n_kv_heads, 1, attn_gqa2_hd128_worker, &ctx);
		return;
	}
	if (n_rows == 1 && (head_dim == 64 || head_dim == 128 || head_dim == 256) &&
	    (n_heads % n_kv_heads) == 0 && n_kv_heads <= 8 && n_heads <= 16 &&
	    (n_heads / n_kv_heads) <= 8) {
		int seq_len = pos0 + 1;
		int start_pos = (window > 0 && seq_len > window) ? (seq_len - window) : 0;
		int eff_len = seq_len - start_pos;
		if (eff_len > 256 && (n_kv_heads < 8 || eff_len > 4096)) {
			int n_splits = 8 / n_kv_heads;
			if (n_splits < 1) n_splits = 1;
			while (n_splits > 1 && (eff_len / n_splits < 64 || n_heads * n_splits > 64))
				n_splits--;
			static float o_part[64 * 256] __attribute__((aligned(64)));
			float m_part[64], l_part[64];
			flash_decode_ctx_t fctx = {
				q, k, v, n_heads, n_kv_heads, head_dim,
				start_pos, eff_len, n_splits, scale, softcap,
				o_part, m_part, l_part
			};
			k3ai_parallel_for(n_kv_heads * n_splits, 1, attn_gqa_flash_decode_worker, &fctx);
			for (int h = 0; h < n_heads; h++) {
				float m_max = -3.402823466e38f;
				for (int sp = 0; sp < n_splits; sp++) {
					float ms = m_part[h * n_splits + sp];
					if (ms > m_max) m_max = ms;
				}
				float *outh = out + (size_t)h * (size_t)head_dim;
				for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;
				float l_tot = 0.0f;
				for (int sp = 0; sp < n_splits; sp++) {
					int slot = h * n_splits + sp;
					float ls = l_part[slot];
					if (ls <= 0.0f) continue;
					float w = attn_scalar_exp_f32(m_part[slot] - m_max);
					l_tot += ls * w;
					const float *op = o_part + (size_t)slot * (size_t)head_dim;
					for (int d = 0; d < head_dim; d++)
						outh[d] += w * op[d];
				}
				float inv = (l_tot > 0.0f) ? (1.0f / l_tot) : 0.0f;
				for (int d = 0; d < head_dim; d++) outh[d] *= inv;
			}
			return;
		}
	}
	if (n_rows >= 4 && (head_dim == 64 || head_dim == 128 || head_dim == 256) &&
	    (n_heads % n_kv_heads) == 0 && (n_heads / n_kv_heads) <= 8) {
#if defined(__riscv_zvfh)
		int gqa = n_heads / n_kv_heads;
		if (n_rows >= 16 && k3ai_get_ime2() && (16 % gqa) == 0) {
			int rpb = 16 / gqa;
			int n_qblocks = (n_rows + rpb - 1) / rpb;
			int grp = fa_ime2_choose_grp(n_rows, n_kv_heads, rpb, pos0);
			int n_groups = (n_qblocks + grp - 1) / grp;
			k3ai_parallel_for(n_kv_heads * n_groups, 1, attn_gqa_prefill_ime2_worker, &ctx);
			return;
		}
#endif
		int n_qblocks = (n_rows + 3) / 4;
		k3ai_parallel_for(n_kv_heads * n_qblocks, 1, attn_gqa_prefill_tiled_worker, &ctx);
		return;
	}
#endif
	k3ai_parallel_for(n_rows * n_heads, 1, attn_gqa_rows_worker, &ctx);
}

/* ==================== Multi-Row Prefill & FlashDecoding on FP16 KV Cache (2x Less BW, Unlimited Ctx) ==================== */

typedef struct {
	const float    *q;
	const uint16_t *k_f16;
	const uint16_t *v_f16;
	const uint16_t *k_ime2;
	const uint16_t *v_ime2;
	int             packed_t64;
	float          *out;
	int             n_rows;
	int             n_heads;
	int             n_kv_heads;
	int             head_dim;
	int             pos0;
	float           scale;
	float           softcap;
	int             window;
} attn_f16kv_rows_ctx_t;

static void attn_f16kv_rows_fallback_worker(void *arg, int g0, int g1)
{
	const attn_f16kv_rows_ctx_t *c = (const attn_f16kv_rows_ctx_t *)arg;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int window = c->window;
	float scores[512];

	for (int g = g0; g < g1; g++) {
		const int row = g / n_heads;
		const int h = g - row * n_heads;
		const int kvh = (h * n_kv_heads) / n_heads;
		const int end_pos = c->pos0 + row + 1;
		const int start_pos = (window > 0 && end_pos > window) ? (end_pos - window) : 0;
		const int eff_len = end_pos - start_pos;
		const float *qh = c->q + (size_t)g * (size_t)head_dim;
		const uint16_t *kbase = c->k_f16 + (size_t)start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
		const uint16_t *vbase = c->v_f16 + (size_t)start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
		float *outh = c->out + (size_t)g * (size_t)head_dim;

		float m_cur = -3.402823466e38f;
		float l_cur = 0.0f;
		for (int d = 0; d < head_dim; d++) outh[d] = 0.0f;

		for (int p0 = 0; p0 < eff_len; p0 += 512) {
			const int cnt = (p0 + 512 <= eff_len) ? 512 : (eff_len - p0);
			float tile_max = -3.402823466e38f;
			for (int j = 0; j < cnt; j++) {
				const uint16_t *kp = kbase + (size_t)(p0 + j) * kv_stride;
				float s = 0.0f;
#if defined(__riscv_vector) && defined(__riscv_zvfh)
				size_t vlmax = __riscv_vsetvlmax_e32m4();
				vfloat32m4_t vacc = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
				int rem = head_dim;
				const float *qp = qh;
				const _Float16 *kk = (const _Float16 *)kp;
				while (rem > 0) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
					vfloat32m4_t kv = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(kk, vl), vl);
					vacc = __riscv_vfmacc_vv_f32m4_tu(vacc, __riscv_vle32_v_f32m4(qp, vl), kv, vl);
					qp += vl; kk += vl; rem -= (int)vl;
				}
				s = k3ai_rvv_sum_f32m4(vacc) * scale;
#else
				for (int d = 0; d < head_dim; d++) s += qh[d] * k3ai_fp16_to_fp32(kp[d]);
				s *= scale;
#endif
				if (cap > 0.0f) {
					float z = s * inv_cap;
					float e = attn_scalar_exp_f32(-2.0f * z);
					s = cap * ((1.0f - e) / (1.0f + e));
				}
				scores[j] = s;
				if (s > tile_max) tile_max = s;
			}
			float m_new = (tile_max > m_cur) ? tile_max : m_cur;
			if (m_new > m_cur && l_cur > 0.0f) {
				float alpha = attn_scalar_exp_f32(m_cur - m_new);
				l_cur *= alpha;
				for (int d = 0; d < head_dim; d++) outh[d] *= alpha;
			}
			m_cur = m_new;
#if defined(__riscv_vector) && defined(__riscv_zvfh)
			size_t vlmax = __riscv_vsetvlmax_e32m4();
			vfloat32m4_t vsum = __riscv_vfmv_v_f_f32m4(0.0f, vlmax);
			int rem = cnt;
			float *sp = scores;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
					__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sp, vl), m_new, vl), vl);
				__riscv_vse32_v_f32m4(sp, ve, vl);
				vsum = __riscv_vfadd_vv_f32m4_tu(vsum, vsum, ve, vl);
				sp += vl; rem -= (int)vl;
			}
			l_cur += k3ai_rvv_sum_f32m4(vsum);
			for (int j = 0; j < cnt; j++) {
				const _Float16 *vp = (const _Float16 *)(vbase + (size_t)(p0 + j) * kv_stride);
				float w = scores[j];
				int d = 0;
				while (d < head_dim) {
					size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
					vfloat32m4_t vo = __riscv_vle32_v_f32m4(outh + d, vl);
					vfloat32m4_t vv = __riscv_vfwcvt_f_f_v_f32m4(__riscv_vle16_v_f16m2(vp + d, vl), vl);
					__riscv_vse32_v_f32m4(outh + d, __riscv_vfmacc_vf_f32m4(vo, w, vv, vl), vl);
					d += (int)vl;
				}
			}
#else
			for (int j = 0; j < cnt; j++) {
				float w = attn_scalar_exp_f32(scores[j] - m_new);
				l_cur += w;
				const uint16_t *vp = vbase + (size_t)(p0 + j) * kv_stride;
				for (int d = 0; d < head_dim; d++) outh[d] += w * k3ai_fp16_to_fp32(vp[d]);
			}
#endif
		}
		float inv_l = (l_cur > 0.0f) ? (1.0f / l_cur) : 0.0f;
		for (int d = 0; d < head_dim; d++) outh[d] *= inv_l;
	}
}

typedef struct {
	const uint16_t *k_f16;
	const uint16_t *v_f16;
	uint16_t       *k_ime2;
	uint16_t       *v_ime2;
	int             t64_start;
	int             n_kv_heads;
	int             head_dim;
} kv_pack_ime2_ctx_t;

static void kv_pack_ime2_tiles64_worker(void *arg, int idx0, int idx1)
{
	const kv_pack_ime2_ctx_t *c = (const kv_pack_ime2_ctx_t *)arg;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const int d_kt = head_dim / 8;
	const int n_d32 = head_dim / 32;
	const size_t tile_elems = (size_t)64 * (size_t)head_dim;

	for (int idx = idx0; idx < idx1; idx++) {
		const int dt = idx / n_kv_heads;
		const int kvh = idx - dt * n_kv_heads;
		const int t64 = c->t64_start + dt;
		const int p0 = t64 * 64;
		const uint16_t *kbase = c->k_f16 + (size_t)p0 * kv_stride + (size_t)kvh * (size_t)head_dim;
		const uint16_t *vbase = c->v_f16 + (size_t)p0 * kv_stride + (size_t)kvh * (size_t)head_dim;
		const size_t t_off = ((size_t)t64 * (size_t)n_kv_heads + (size_t)kvh) * tile_elems;
		uint16_t *kdst_all = c->k_ime2 + t_off;
		uint16_t *vdst_all = c->v_ime2 + t_off;

		/* Pack K into two consecutive 32-pos IME2 b_k sub-tiles */
		for (int half = 0; half < 2; half++) {
			uint16_t *kdst = kdst_all + (size_t)half * (size_t)(32 * head_dim);
			for (int tk = 0; tk < 32; tk++) {
				const uint16_t *kp = kbase + (size_t)(half * 32 + tk) * kv_stride;
				for (int kt = 0; kt < d_kt; kt++) {
					const uint64_t *s64 = (const uint64_t *)(kp + kt * 8);
					uint64_t *d64 = (uint64_t *)(kdst + (size_t)kt * 256u + (size_t)tk * 8u);
					d64[0] = s64[0];
					d64[1] = s64[1];
				}
			}
		}

		/* Pack V into n_d32 contiguous kt_cnt=8 (2048-half) IME2 b_v tiles */
		for (int di = 0; di < n_d32; di++) {
			const int d0 = di * 32;
			uint16_t *vdi = vdst_all + (size_t)di * 2048u;
			for (int kt = 0; kt < 8; kt++) {
				uint16_t *bdst = vdi + (size_t)kt * 256u;
				for (int j = 0; j < 8; j++) {
					const uint16_t *vp = vbase + (size_t)(kt * 8 + j) * kv_stride + d0;
					for (int sub = 0; sub < 4; sub++) {
						uint16_t *tile = bdst + (size_t)sub * 64u;
						const uint16_t *s = vp + sub * 8;
						tile[0 * 8 + j] = s[0]; tile[1 * 8 + j] = s[1];
						tile[2 * 8 + j] = s[2]; tile[3 * 8 + j] = s[3];
						tile[4 * 8 + j] = s[4]; tile[5 * 8 + j] = s[5];
						tile[6 * 8 + j] = s[6]; tile[7 * 8 + j] = s[7];
					}
				}
			}
		}
	}
}

void k3ai_kv_pack_ime2_tiles64(const uint16_t *k_f16, const uint16_t *v_f16,
			       uint16_t *k_ime2, uint16_t *v_ime2,
			       int t64_start, int t64_end,
			       int n_kv_heads, int head_dim)
{
	if (!k_f16 || !v_f16 || !k_ime2 || !v_ime2)
		return;
	if (t64_end <= t64_start || n_kv_heads <= 0)
		return;
	if (!(head_dim == 64 || head_dim == 128 || head_dim == 256))
		return;
	int n_tiles = t64_end - t64_start;
	kv_pack_ime2_ctx_t ctx = { k_f16, v_f16, k_ime2, v_ime2, t64_start, n_kv_heads, head_dim };
	k3ai_parallel_for(n_tiles * n_kv_heads, 1, kv_pack_ime2_tiles64_worker, &ctx);
}

#if defined(__riscv_vector) && defined(__riscv_zvfh)
typedef struct {
	uint16_t a_q[8][32 * 128]; /*  64 KB: up to 8 Q-blocks (128 Q vectors!) */
	uint16_t a_p[8][8 * 128];  /*  16 KB: K_TILE=64 P-tiles for 8 Q-blocks */
	float    o_tiles[8][8][512]; /* 128 KB: contiguous IME2 FP32 accumulators */
	uint16_t b_k[32 * 256];    /*  16 KB: fallback K pack (tail < 64) */
	uint16_t b_v[4 * 256];     /*   2 KB: fallback V pack (tail < 64) */
	float    sc_tiles[2][8 * 64]; /* 4 KB: two 16x32 QK score tiles */
	float    sc_row[16][64];   /*   4 KB: 16 rows x 64 K-pos scores */
	uint16_t tmp_q[256];
	uint16_t tmp_p[128];
} fa_ime2_ws_t;

static fa_ime2_ws_t g_fa_ime2_ws[8] __attribute__((aligned(64)));
static int g_fa_ime2_ws_busy[8];

static inline int fa_ime2_claim_ws(void)
{
	for (;;) {
		for (int i = 0; i < 8; i++) {
			if (!__atomic_exchange_n(&g_fa_ime2_ws_busy[i], 1, __ATOMIC_ACQUIRE))
				return i;
		}
		__asm__ volatile("" ::: "memory");
	}
}

static inline void fa_ime2_release_ws(int slot)
{
	__atomic_store_n(&g_fa_ime2_ws_busy[slot], 0, __ATOMIC_RELEASE);
}

static inline int fa_ime2_choose_grp_f16(int n_rows, int n_kv_heads, int rpb,
					 int pos0, int has_packed)
{
	int n_qblocks = (n_rows + rpb - 1) / rpb;
	int grp = (has_packed && pos0 >= 128) ? 8 : 4;
	while (grp > 1 && n_kv_heads * ((n_qblocks + grp - 1) / grp) < 8)
		grp >>= 1;
	return grp;
}

/*
 * A100 IME2 vfwmadot 16x32 FlashAttention-2 Prefill DIRECTLY on FP16 KV Cache:
 *   - Pre-packed 64-pos IME2 KV tiles (ZERO per-chunk K/V packing at long ctx!)
 *   - Up to 8x Q-block reuse (128 Q vectors share 1 K/V tile load -> 16x less DRAM!)
 *   - K_TILE=64 (kt_cnt=8 PV -> 2x fewer o_tiles load/stores & softmax rescalings!)
 *   - Direct in-tile FP32 accumulation via k3ai_ime2_f16_16x32_vfwmadot_acc
 *   - Batched e32m4 exp(vl=128) + vfncvt(128) on unmasked tiles
 *   - Static BSS per-core workspace -> O(1) ~4 KB stack for unlimited context!
 */
static void attn_gqa_prefill_ime2_f16kv_worker(void *arg, int t0_idx, int t1_idx)
{
	const attn_f16kv_rows_ctx_t *c = (const attn_f16kv_rows_ctx_t *)arg;
	const int n_rows = c->n_rows;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int gqa = n_heads / n_kv_heads;
	const int rpb = 16 / gqa;
	const int n_qblocks = (n_rows + rpb - 1) / rpb;
	const int has_packed = (c->k_ime2 != NULL && c->v_ime2 != NULL && c->packed_t64 > 0);
	const int grp = fa_ime2_choose_grp_f16(n_rows, n_kv_heads, rpb, c->pos0, has_packed);
	const int n_groups = (n_qblocks + grp - 1) / grp;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const size_t tile64_elems = (size_t)64 * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;
	const int window = c->window;
	const int d_kt = head_dim / 8;
	const int n_d32 = head_dim / 32;

	if (__riscv_vlenb() != 128) {
		for (int tid = t0_idx; tid < t1_idx; tid++) {
			int kvh = tid / n_groups;
			int gb_raw = tid - kvh * n_groups;
			int gb = (gb_raw & 1) ? (n_groups - 1 - (gb_raw >> 1)) : (gb_raw >> 1);
			int qb0 = gb * grp;
			int nb_cur = (qb0 + grp <= n_qblocks) ? grp : (n_qblocks - qb0);
			for (int b = 0; b < nb_cur; b++) {
				int r0 = (qb0 + b) * rpb;
				int nt = (r0 + rpb <= n_rows) ? rpb : (n_rows - r0);
				for (int r = 0; r < nt; r++) {
					int g_base = (r0 + r) * n_heads + kvh * gqa;
					attn_f16kv_rows_fallback_worker(arg, g_base, g_base + gqa);
				}
			}
		}
		return;
	}

	const int ws_slot = fa_ime2_claim_ws();
	fa_ime2_ws_t *ws = &g_fa_ime2_ws[ws_slot];

	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t vneginf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);

	for (int tid = t0_idx; tid < t1_idx; tid++) {
		const int kvh = tid / n_groups;
		const int gb_raw = tid - kvh * n_groups;
		const int gb = (gb_raw & 1) ? (n_groups - 1 - (gb_raw >> 1)) : (gb_raw >> 1);
		const int qb0 = gb * grp;
		const int nb_cur = (qb0 + grp <= n_qblocks) ? grp : (n_qblocks - qb0);
		if (nb_cur <= 0) continue;

		int nq_b[8], b_start_min[8], b_end_max[8];
		int start_q[8][16], end_q[8][16];
		float m_st[8][16], l_st[8][16];
		float *out_ptr[8][16];
		int o_init[8];

		for (int b = 0; b < nb_cur; b++) {
			const int r0 = (qb0 + b) * rpb;
			const int nt = (r0 + rpb <= n_rows) ? rpb : (n_rows - r0);
			const int nq = nt * gqa;
			nq_b[b] = nq;
			o_init[b] = 0;
			b_end_max[b] = c->pos0 + r0 + nt;
			b_start_min[b] = (window > 0 && c->pos0 + r0 + 1 > window)
				? (c->pos0 + r0 + 1 - window) : 0;

			for (int q = 0; q < 16; q++) {
				m_st[b][q] = -3.402823466e38f;
				l_st[b][q] = 0.0f;
				if (q < nq) {
					int r = q / gqa;
					int er = c->pos0 + r0 + r + 1;
					end_q[b][q] = er;
					start_q[b][q] = (window > 0 && er > window) ? (er - window) : 0;
					const int h = kvh * gqa + (q - r * gqa);
					const size_t row_off = (size_t)((r0 + r) * n_heads + h) * (size_t)head_dim;
					const float *qp = c->q + row_off;
					out_ptr[b][q] = c->out + row_off;
					fa_pack_f32_to_f16_scaled(ws->tmp_q, qp, head_dim, scale);
					for (int kt = 0; kt < d_kt; kt++)
						fa_copy16b(ws->a_q[b] + (size_t)kt * 128u + (size_t)q * 8u, ws->tmp_q + kt * 8);
				} else {
					end_q[b][q] = 0;
					start_q[b][q] = 0;
					out_ptr[b][q] = NULL;
					for (int kt = 0; kt < d_kt; kt++) {
						uint64_t *z = (uint64_t *)(ws->a_q[b] + (size_t)kt * 128u + (size_t)q * 8u);
						z[0] = 0; z[1] = 0;
					}
				}
			}
		}

		const int grp_start_min = b_start_min[0];
		const int grp_end_max = b_end_max[nb_cur - 1];
		const uint16_t *kbase = c->k_f16 + (size_t)kvh * (size_t)head_dim;
		const uint16_t *vbase = c->v_f16 + (size_t)kvh * (size_t)head_dim;

		for (int p0 = grp_start_min; p0 < grp_end_max; ) {
			const int t64 = p0 >> 6;
			const int fast_64 = (has_packed && ((p0 & 63) == 0) &&
					     t64 < c->packed_t64 && (p0 + 64 <= grp_end_max));

			if (fast_64) {
				const size_t t_off = ((size_t)t64 * (size_t)n_kv_heads + (size_t)kvh) * tile64_elems;
				const uint16_t *kp0 = c->k_ime2 + t_off;
				const uint16_t *kp1 = kp0 + (size_t)(32 * head_dim);
				const uint16_t *vp0 = c->v_ime2 + t_off;

				int any_valid = 0;
				uint8_t sub_valid[8];
				for (int b = 0; b < nb_cur; b++) {
					if (p0 >= b_end_max[b] || p0 + 64 <= b_start_min[b]) {
						sub_valid[b] = 0;
						continue;
					}
					k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_q[b], kp0, ws->sc_tiles[0], d_kt, 0);
					k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_q[b], kp1, ws->sc_tiles[1], d_kt, 0);

					const int nq = nq_b[b];
					const int b_full = (nq == 16 && cap <= 0.0f &&
							    p0 >= start_q[b][15] && p0 + 64 <= end_q[b][0]);
					if (b_full) {
						for (int q = 0; q < 16; q++) {
							const int mr = q >> 3, r = q & 7;
							for (int sub = 0; sub < 4; sub++) {
								const float *s0 = ws->sc_tiles[0] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
								const float *s1 = ws->sc_tiles[1] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
								__riscv_vse32_v_f32m1(ws->sc_row[q] + sub * 8,      __riscv_vle32_v_f32m1(s0, 8), 8);
								__riscv_vse32_v_f32m1(ws->sc_row[q] + 32 + sub * 8, __riscv_vle32_v_f32m1(s1, 8), 8);
							}
						}
						for (int q0 = 0; q0 < 16; q0 += 2) {
							for (int dq = 0; dq < 2; dq++) {
								int q = q0 + dq;
								vfloat32m2_t vrow = __riscv_vle32_v_f32m2(ws->sc_row[q], 64);
								float tile_max = __riscv_vfmv_f_s_f32m1_f32(
									__riscv_vfredmax_vs_f32m2_f32m1(vrow, vneginf, 64));
								float m_old = m_st[b][q];
								float m_new = (tile_max > m_old) ? tile_max : m_old;
								if (m_new > m_old && l_st[b][q] > 0.0f) {
									float alpha = attn_scalar_exp_f32(m_old - m_new);
									l_st[b][q] *= alpha;
									const int mr = q >> 3, r = q & 7;
									for (int di = 0; di < n_d32; di++) {
										float *base = ws->o_tiles[b][di] + (size_t)(mr * 4) * 64u + (size_t)r * 8u;
										for (int sub = 0; sub < 4; sub++) {
											float *dp = base + (size_t)sub * 64u;
											__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
										}
									}
								}
								m_st[b][q] = m_new;
								__riscv_vse32_v_f32m2(ws->sc_row[q], __riscv_vfsub_vf_f32m2(vrow, m_new, 64), 64);
							}
							vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vle32_v_f32m4(ws->sc_row[q0], 128), 128);
							l_st[b][q0 + 0] += __riscv_vfmv_f_s_f32m1_f32(
								__riscv_vfredusum_vs_f32m2_f32m1(__riscv_vget_v_f32m4_f32m2(ve, 0), vzero, 64));
							l_st[b][q0 + 1] += __riscv_vfmv_f_s_f32m1_f32(
								__riscv_vfredusum_vs_f32m2_f32m1(__riscv_vget_v_f32m4_f32m2(ve, 1), vzero, 64));
							__riscv_vse16_v_f16m2((_Float16 *)ws->tmp_p, __riscv_vfncvt_f_f_w_f16m2(ve, 128), 128);
							for (int dq = 0; dq < 2; dq++) {
								int q = q0 + dq;
								const uint16_t *sp = ws->tmp_p + dq * 64;
								for (int kt = 0; kt < 8; kt++)
									fa_copy16b(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u, sp + kt * 8);
							}
						}
						sub_valid[b] = 1;
						any_valid = 1;
						continue;
					}

					int b_any = 0;
					for (int q = 0; q < 16; q++) {
						if (q >= nq || p0 >= end_q[b][q] || p0 + 64 <= start_q[b][q]) {
							for (int kt = 0; kt < 8; kt++) {
								uint64_t *z = (uint64_t *)(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u);
								z[0] = 0; z[1] = 0;
							}
							continue;
						}
						b_any = 1;
						const int mr = q >> 3, r = q & 7;
						for (int sub = 0; sub < 4; sub++) {
							const float *s0 = ws->sc_tiles[0] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
							const float *s1 = ws->sc_tiles[1] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
							__riscv_vse32_v_f32m1(ws->sc_row[q] + sub * 8,      __riscv_vle32_v_f32m1(s0, 8), 8);
							__riscv_vse32_v_f32m1(ws->sc_row[q] + 32 + sub * 8, __riscv_vle32_v_f32m1(s1, 8), 8);
						}
						if (cap > 0.0f) {
							vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(
								__riscv_vle32_v_f32m4(ws->sc_row[q], 64), inv_cap, 64);
							vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, 64), cap, 64);
							__riscv_vse32_v_f32m4(ws->sc_row[q], vs, 64);
						}
						const int lo = (start_q[b][q] > p0) ? (start_q[b][q] - p0) : 0;
						const int hi = (end_q[b][q] < p0 + 64) ? (end_q[b][q] - p0) : 64;
						for (int tk = 0; tk < lo; tk++) ws->sc_row[q][tk] = -3.402823466e38f;
						for (int tk = hi; tk < 64; tk++) ws->sc_row[q][tk] = -3.402823466e38f;

						vfloat32m2_t vrow = __riscv_vle32_v_f32m2(ws->sc_row[q], 64);
						float tile_max = __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vfredmax_vs_f32m2_f32m1(vrow, vneginf, 64));
						float m_old = m_st[b][q];
						float m_new = (tile_max > m_old) ? tile_max : m_old;
						if (m_new > m_old && l_st[b][q] > 0.0f) {
							float alpha = attn_scalar_exp_f32(m_old - m_new);
							l_st[b][q] *= alpha;
							for (int di = 0; di < n_d32; di++) {
								float *base = ws->o_tiles[b][di] + (size_t)(mr * 4) * 64u + (size_t)r * 8u;
								for (int sub = 0; sub < 4; sub++) {
									float *dp = base + (size_t)sub * 64u;
									__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
								}
							}
						}
						m_st[b][q] = m_new;
						vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
							__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(ws->sc_row[q], 64), m_new, 64), 64);
						__riscv_vse32_v_f32m4(ws->sc_row[q], ve, 64);
						for (int tk = 0; tk < lo; tk++) ws->sc_row[q][tk] = 0.0f;
						for (int tk = hi; tk < 64; tk++) ws->sc_row[q][tk] = 0.0f;
						vfloat32m2_t vw = __riscv_vle32_v_f32m2(ws->sc_row[q], 64);
						l_st[b][q] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(vw, vzero, 64));

						__riscv_vse16_v_f16m1((_Float16 *)ws->tmp_p, __riscv_vfncvt_f_f_w_f16m1(vw, 64), 64);
						for (int kt = 0; kt < 8; kt++)
							fa_copy16b(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u, ws->tmp_p + kt * 8);
					}
					sub_valid[b] = (uint8_t)b_any;
					any_valid |= b_any;
				}

				if (any_valid) {
					for (int di = 0; di < n_d32; di++) {
						const uint16_t *vdi = vp0 + (size_t)di * 2048u;
						for (int b = 0; b < nb_cur; b++) {
							if (!sub_valid[b])
								continue;
							k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_p[b], vdi, ws->o_tiles[b][di], 8, o_init[b]);
						}
					}
					for (int b = 0; b < nb_cur; b++)
						if (sub_valid[b]) o_init[b] = 1;
				}
				p0 += 64;
				continue;
			}

			/* Fallback 32-pos on-the-fly path (tail < 64 or aligning to 64-pos boundary) */
			int step = 32;
			if (has_packed && (p0 & 63) != 0) {
				int to_align = 64 - (p0 & 63);
				if (to_align < step) step = to_align;
			}
			const int kp_cnt = (p0 + step <= grp_end_max) ? step : (grp_end_max - p0);

			for (int tk = 0; tk < kp_cnt; tk++) {
				const uint16_t *kp = kbase + (size_t)(p0 + tk) * kv_stride;
				if (tk + 2 < kp_cnt) {
					const uint16_t *pf = kp + 2 * kv_stride;
					k3ai_prefetch_r(pf + 0);
					if (head_dim >= 128) k3ai_prefetch_r(pf + 64);
					if (head_dim >= 256) {
						k3ai_prefetch_r(pf + 128);
						k3ai_prefetch_r(pf + 192);
					}
				}
				for (int kt = 0; kt < d_kt; kt++)
					fa_copy16b(ws->b_k + (size_t)kt * 256u + (size_t)tk * 8u, kp + kt * 8);
			}
			for (int tk = kp_cnt; tk < 32; tk++) {
				for (int kt = 0; kt < d_kt; kt++) {
					uint64_t *z = (uint64_t *)(ws->b_k + (size_t)kt * 256u + (size_t)tk * 8u);
					z[0] = 0; z[1] = 0;
				}
			}

			int any_valid = 0;
			uint8_t sub_valid[8];
			for (int b = 0; b < nb_cur; b++) {
				if (p0 >= b_end_max[b] || p0 + kp_cnt <= b_start_min[b]) {
					sub_valid[b] = 0;
					continue;
				}
				k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_q[b], ws->b_k, ws->sc_tiles[0], d_kt, 0);

				const int nq = nq_b[b];
				const int b_full = (kp_cnt == 32 && nq == 16 && cap <= 0.0f &&
						    p0 >= start_q[b][15] && p0 + 32 <= end_q[b][0]);
				if (b_full) {
					for (int q = 0; q < 16; q++) {
						const int mr = q >> 3, r = q & 7;
						for (int sub = 0; sub < 4; sub++) {
							const float *src = ws->sc_tiles[0] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
							__riscv_vse32_v_f32m1(ws->sc_row[q] + sub * 8, __riscv_vle32_v_f32m1(src, 8), 8);
						}
					}
					for (int q0 = 0; q0 < 16; q0 += 4) {
						float tmp32[4][32] __attribute__((aligned(64)));
						for (int dq = 0; dq < 4; dq++) {
							int q = q0 + dq;
							vfloat32m1_t vrow = __riscv_vle32_v_f32m1(ws->sc_row[q], 32);
							float tile_max = __riscv_vfmv_f_s_f32m1_f32(
								__riscv_vfredmax_vs_f32m1_f32m1(vrow, vneginf, 32));
							float m_old = m_st[b][q];
							float m_new = (tile_max > m_old) ? tile_max : m_old;
							if (m_new > m_old && l_st[b][q] > 0.0f) {
								float alpha = attn_scalar_exp_f32(m_old - m_new);
								l_st[b][q] *= alpha;
								const int mr = q >> 3, r = q & 7;
								for (int di = 0; di < n_d32; di++) {
									float *base = ws->o_tiles[b][di] + (size_t)(mr * 4) * 64u + (size_t)r * 8u;
									for (int sub = 0; sub < 4; sub++) {
										float *dp = base + (size_t)sub * 64u;
										__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
									}
								}
							}
							m_st[b][q] = m_new;
							__riscv_vse32_v_f32m1(tmp32[dq], __riscv_vfsub_vf_f32m1(vrow, m_new, 32), 32);
						}
						vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vle32_v_f32m4(tmp32[0], 128), 128);
						l_st[b][q0 + 0] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(__riscv_vget_v_f32m4_f32m1(ve, 0), vzero, 32));
						l_st[b][q0 + 1] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(__riscv_vget_v_f32m4_f32m1(ve, 1), vzero, 32));
						l_st[b][q0 + 2] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(__riscv_vget_v_f32m4_f32m1(ve, 2), vzero, 32));
						l_st[b][q0 + 3] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(__riscv_vget_v_f32m4_f32m1(ve, 3), vzero, 32));
						__riscv_vse16_v_f16m2((_Float16 *)ws->tmp_p, __riscv_vfncvt_f_f_w_f16m2(ve, 128), 128);
						for (int dq = 0; dq < 4; dq++) {
							int q = q0 + dq;
							const uint16_t *sp = ws->tmp_p + dq * 32;
							for (int kt = 0; kt < 4; kt++)
								fa_copy16b(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u, sp + kt * 8);
						}
					}
					sub_valid[b] = 1;
					any_valid = 1;
					continue;
				}

				int b_any = 0;
				for (int q = 0; q < 16; q++) {
					if (q >= nq || p0 >= end_q[b][q] || p0 + kp_cnt <= start_q[b][q]) {
						for (int kt = 0; kt < 4; kt++) {
							uint64_t *z = (uint64_t *)(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u);
							z[0] = 0; z[1] = 0;
						}
						continue;
					}
					b_any = 1;
					const int mr = q >> 3, r = q & 7;
					for (int sub = 0; sub < 4; sub++) {
						const float *src = ws->sc_tiles[0] + (size_t)(mr * 4 + sub) * 64u + (size_t)r * 8u;
						__riscv_vse32_v_f32m1(ws->sc_row[q] + sub * 8, __riscv_vle32_v_f32m1(src, 8), 8);
					}
					if (cap > 0.0f) {
						vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(
							__riscv_vle32_v_f32m4(ws->sc_row[q], (size_t)kp_cnt), inv_cap, (size_t)kp_cnt);
						vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, (size_t)kp_cnt), cap, (size_t)kp_cnt);
						__riscv_vse32_v_f32m4(ws->sc_row[q], vs, (size_t)kp_cnt);
					}
					const int lo = (start_q[b][q] > p0) ? (start_q[b][q] - p0) : 0;
					const int hi = (end_q[b][q] < p0 + kp_cnt) ? (end_q[b][q] - p0) : kp_cnt;
					for (int tk = 0; tk < lo; tk++) ws->sc_row[q][tk] = -3.402823466e38f;
					for (int tk = hi; tk < 32; tk++) ws->sc_row[q][tk] = -3.402823466e38f;

					vfloat32m1_t vrow = __riscv_vle32_v_f32m1(ws->sc_row[q], (size_t)kp_cnt);
					float tile_max = __riscv_vfmv_f_s_f32m1_f32(
						__riscv_vfredmax_vs_f32m1_f32m1(vrow, vneginf, (size_t)kp_cnt));
					float m_old = m_st[b][q];
					float m_new = (tile_max > m_old) ? tile_max : m_old;
					if (m_new > m_old && l_st[b][q] > 0.0f) {
						float alpha = attn_scalar_exp_f32(m_old - m_new);
						l_st[b][q] *= alpha;
						for (int di = 0; di < n_d32; di++) {
							float *base = ws->o_tiles[b][di] + (size_t)(mr * 4) * 64u + (size_t)r * 8u;
							for (int sub = 0; sub < 4; sub++) {
								float *dp = base + (size_t)sub * 64u;
								__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
							}
						}
					}
					m_st[b][q] = m_new;
					vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
						__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(ws->sc_row[q], (size_t)kp_cnt), m_new, (size_t)kp_cnt),
						(size_t)kp_cnt);
					__riscv_vse32_v_f32m4(ws->sc_row[q], ve, (size_t)kp_cnt);
					for (int tk = 0; tk < lo; tk++) ws->sc_row[q][tk] = 0.0f;
					for (int tk = hi; tk < 32; tk++) ws->sc_row[q][tk] = 0.0f;
					vfloat32m1_t vw = __riscv_vle32_v_f32m1(ws->sc_row[q], 32);
					l_st[b][q] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(vw, vzero, 32));

					vfloat16mf2_t vp16 = __riscv_vfncvt_f_f_w_f16mf2(vw, 32);
					__riscv_vse16_v_f16mf2((_Float16 *)ws->tmp_p, vp16, 32);
					for (int kt = 0; kt < 4; kt++)
						fa_copy16b(ws->a_p[b] + (size_t)kt * 128u + (size_t)q * 8u, ws->tmp_p + kt * 8);
				}
				sub_valid[b] = (uint8_t)b_any;
				any_valid |= b_any;
			}

			if (any_valid) {
				for (int di = 0; di < n_d32; di++) {
					const int d0 = di * 32;
					for (int kt = 0; kt < 4; kt++) {
						uint16_t *bdst = ws->b_v + (size_t)kt * 256u;
						for (int j = 0; j < 8; j++) {
							int tk = kt * 8 + j;
							if (tk < kp_cnt) {
								const uint16_t *vp = vbase + (size_t)(p0 + tk) * kv_stride + d0;
								if (di == 0 && tk + 2 < kp_cnt) {
									const uint16_t *pf = vp + 2 * kv_stride;
									k3ai_prefetch_r(pf + 0);
									if (head_dim >= 128) k3ai_prefetch_r(pf + 64);
									if (head_dim >= 256) {
										k3ai_prefetch_r(pf + 128);
										k3ai_prefetch_r(pf + 192);
									}
								}
								for (int sub = 0; sub < 4; sub++) {
									uint16_t *tile = bdst + (size_t)sub * 64u;
									const uint16_t *s = vp + sub * 8;
									tile[0 * 8 + j] = s[0]; tile[1 * 8 + j] = s[1];
									tile[2 * 8 + j] = s[2]; tile[3 * 8 + j] = s[3];
									tile[4 * 8 + j] = s[4]; tile[5 * 8 + j] = s[5];
									tile[6 * 8 + j] = s[6]; tile[7 * 8 + j] = s[7];
								}
							} else {
								for (int sub = 0; sub < 4; sub++) {
									uint16_t *tile = bdst + (size_t)sub * 64u;
									tile[0 * 8 + j] = 0; tile[1 * 8 + j] = 0;
									tile[2 * 8 + j] = 0; tile[3 * 8 + j] = 0;
									tile[4 * 8 + j] = 0; tile[5 * 8 + j] = 0;
									tile[6 * 8 + j] = 0; tile[7 * 8 + j] = 0;
								}
							}
						}
					}
					for (int b = 0; b < nb_cur; b++) {
						if (!sub_valid[b])
							continue;
						k3ai_ime2_f16_16x32_vfwmadot_acc(ws->a_p[b], ws->b_v, ws->o_tiles[b][di], 4, o_init[b]);
					}
				}
				for (int b = 0; b < nb_cur; b++)
					if (sub_valid[b]) o_init[b] = 1;
			}
			p0 += kp_cnt;
		}

		/* Final normalize and unpack o_tiles -> c->out ONCE! */
		for (int b = 0; b < nb_cur; b++) {
			const int nq = nq_b[b];
			for (int q = 0; q < nq; q++) {
				float *outh = out_ptr[b][q];
				if (!o_init[b] || l_st[b][q] <= 0.0f) {
					for (int d = 0; d < head_dim; d += 32)
						__riscv_vse32_v_f32m1(outh + d, __riscv_vfmv_v_f_f32m1(0.0f, 32), 32);
					continue;
				}
				float inv = 1.0f / l_st[b][q];
				const int mr = q >> 3, r = q & 7;
				for (int di = 0; di < n_d32; di++) {
					const float *base = ws->o_tiles[b][di] + (size_t)(mr * 4) * 64u + (size_t)r * 8u;
					float *odst = outh + di * 32;
					for (int sub = 0; sub < 4; sub++) {
						vfloat32m1_t ov = __riscv_vle32_v_f32m1(base + (size_t)sub * 64u, 8);
						__riscv_vse32_v_f32m1(odst + sub * 8, __riscv_vfmul_vf_f32m1(ov, inv, 8), 8);
					}
				}
			}
		}
	}
	fa_ime2_release_ws(ws_slot);
}

/*
 * 8-Core SpacemiT-Style FP16-KV FlashDecoding (VLEN=1024 + Zvfh, O(1) Stack, Unlimited Ctx):
 *   - Based on spacemit/llama.cpp forward_flash_attn_ext_f16_one_chunk_inner_vlen1024_vf16_mrow<4/2>
 *     combined with 8-core K-split FlashDecoding (n_kv_heads * n_splits <= 8)!
 *   - 64-pos tiles: 1 single vle16 loads entire K row (D=64/128/256), scatter to kt[D][64],
 *     then vfwmacc.vf (e16m1 -> e32m2) computes 64 scores x gqa heads with ZERO vfredusum!
 *   - PV accumulates each 64-pos tile in native FP16 (f16m4/f16m2/f16m1 vfmacc.vf) then
 *     widen-adds into FP32 o_loc[gh] once per 64-pos tile (full FP16 speed + zero 100K overflow!).
 */
typedef struct {
	const float    *q;
	const uint16_t *k_f16;
	const uint16_t *v_f16;
	const uint16_t *k_ime2;
	const uint16_t *v_ime2;
	int             packed_t64;
	float          *out;
	int             n_heads;
	int             n_kv_heads;
	int             head_dim;
	int             start_pos;
	int             eff_len;
	int             n_splits;
	float           scale;
	float           softcap;
	float          *o_part; /* [n_heads * n_splits * head_dim] when n_splits > 1 */
	float          *m_part;
	float          *l_part;
} flash_decode_f16kv_ctx_t;

static void attn_gqa_flash_decode_f16kv_worker(void *arg, int t0, int t1)
{
	const flash_decode_f16kv_ctx_t *c = (const flash_decode_f16kv_ctx_t *)arg;
	const int n_heads = c->n_heads;
	const int n_kv_heads = c->n_kv_heads;
	const int head_dim = c->head_dim;
	const int gqa = n_heads / n_kv_heads;
	const int n_splits = c->n_splits;
	const size_t kv_stride = (size_t)n_kv_heads * (size_t)head_dim;
	const float scale = c->scale;
	const float cap = c->softcap;
	const float inv_cap = (cap > 0.0f) ? (1.0f / cap) : 0.0f;

	if (__riscv_vlenb() != 128) {
		/* Non-VLEN=1024 fallback (X100): simple per-split online softmax */
		float sc_s[64];
		float o_s[8][256];
		float m_s[8], l_s[8];
		for (int tid = t0; tid < t1; tid++) {
			const int kvh = tid / n_splits;
			const int sp  = tid - kvh * n_splits;
			const int p_begin = (c->eff_len * sp) / n_splits;
			const int p_end   = (c->eff_len * (sp + 1)) / n_splits;
			const uint16_t *kbase = c->k_f16 + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
			const uint16_t *vbase = c->v_f16 + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim;
			for (int gh = 0; gh < gqa; gh++) {
				m_s[gh] = -3.402823466e38f; l_s[gh] = 0.0f;
				for (int d = 0; d < head_dim; d++) o_s[gh][d] = 0.0f;
			}
			for (int p0 = p_begin; p0 < p_end; p0 += 64) {
				const int cnt = (p0 + 64 <= p_end) ? 64 : (p_end - p0);
				for (int gh = 0; gh < gqa; gh++) {
					const float *qh = c->q + (size_t)(kvh * gqa + gh) * (size_t)head_dim;
					float tmax = -3.402823466e38f;
					for (int j = 0; j < cnt; j++) {
						const uint16_t *kp = kbase + (size_t)(p0 + j) * kv_stride;
						float s = 0.0f;
						for (int d = 0; d < head_dim; d++) s += qh[d] * k3ai_fp16_to_fp32(kp[d]);
						s *= scale;
						if (cap > 0.0f) {
							float z = s * inv_cap, e = attn_scalar_exp_f32(-2.0f * z);
							s = cap * ((1.0f - e) / (1.0f + e));
						}
						sc_s[j] = s;
						if (s > tmax) tmax = s;
					}
					float mnew = (tmax > m_s[gh]) ? tmax : m_s[gh];
					if (mnew > m_s[gh] && l_s[gh] > 0.0f) {
						float a = attn_scalar_exp_f32(m_s[gh] - mnew);
						l_s[gh] *= a;
						for (int d = 0; d < head_dim; d++) o_s[gh][d] *= a;
					}
					m_s[gh] = mnew;
					for (int j = 0; j < cnt; j++) {
						float w = attn_scalar_exp_f32(sc_s[j] - mnew);
						l_s[gh] += w;
						const uint16_t *vp = vbase + (size_t)(p0 + j) * kv_stride;
						for (int d = 0; d < head_dim; d++) o_s[gh][d] += w * k3ai_fp16_to_fp32(vp[d]);
					}
				}
			}
			for (int gh = 0; gh < gqa; gh++) {
				int h = kvh * gqa + gh;
				if (n_splits == 1) {
					float inv = (l_s[gh] > 0.0f) ? (1.0f / l_s[gh]) : 0.0f;
					float *od = c->out + (size_t)h * (size_t)head_dim;
					for (int d = 0; d < head_dim; d++) od[d] = o_s[gh][d] * inv;
				} else {
					int slot = h * n_splits + sp;
					c->m_part[slot] = m_s[gh];
					c->l_part[slot] = l_s[gh];
					float *od = c->o_part + (size_t)slot * (size_t)head_dim;
					for (int d = 0; d < head_dim; d++) od[d] = o_s[gh][d];
				}
			}
		}
		return;
	}

	_Float16 q16[8][256] __attribute__((aligned(64))); /*  4 KB */
	float    o_loc[8][256] __attribute__((aligned(64))); /* 8 KB */
	float    sc[8][64]   __attribute__((aligned(64))); /*  2 KB */
	uint16_t a_q8[32 * 64] __attribute__((aligned(64))); /* 4 KB: 8x8 packed Q for IME2 decode */
	uint16_t a_p8[8 * 64]  __attribute__((aligned(64))); /* 1 KB: 8x8 packed P for IME2 decode */
	float    o_t8[8][256]  __attribute__((aligned(64))); /* 8 KB: 4x(8x8) FP32 IME2 accumulators */
	float    sc_t8[2][256] __attribute__((aligned(64))); /* 2 KB: two 8x32 QK score tiles */
	uint16_t tmp_p8[128]   __attribute__((aligned(64)));
	float    m_loc[8], l_loc[8];
	vfloat32m1_t vzero = __riscv_vfmv_v_f_f32m1(0.0f, 1);
	vfloat32m1_t vneginf = __riscv_vfmv_v_f_f32m1(-3.402823466e38f, 1);
	const int d_kt = head_dim / 8;
	const int n_d32 = head_dim / 32;
	const size_t tile64_elems = (size_t)64 * (size_t)head_dim;
	const int has_packed = (c->k_ime2 != NULL && c->v_ime2 != NULL && c->packed_t64 > 0 &&
				k3ai_get_ime2());

	for (int tid = t0; tid < t1; tid++) {
		const int kvh = tid / n_splits;
		const int sp  = tid - kvh * n_splits;
		int p_begin, p_end;
		if (has_packed && c->start_pos == 0 && n_splits > 1) {
			p_begin = (sp == 0) ? 0 : (((c->eff_len * sp) / n_splits) & ~63);
			p_end   = (sp + 1 == n_splits) ? c->eff_len : (((c->eff_len * (sp + 1)) / n_splits) & ~63);
		} else {
			p_begin = (c->eff_len * sp) / n_splits;
			p_end   = (c->eff_len * (sp + 1)) / n_splits;
		}
		int o_t8_init = 0;
		int o_loc_used = 0;

		for (int gh = 0; gh < gqa; gh++) {
			const int h = kvh * gqa + gh;
			const float *qh = c->q + (size_t)h * (size_t)head_dim;
			fa_pack_f32_to_f16_scaled((uint16_t *)q16[gh], qh, head_dim, scale);
			for (int d = 0; d < head_dim; d += 32)
				__riscv_vse32_v_f32m1(o_loc[gh] + d, __riscv_vfmv_v_f_f32m1(0.0f, 32), 32);
			m_loc[gh] = -3.402823466e38f;
			l_loc[gh] = 0.0f;
			if (has_packed) {
				const uint16_t *qs = (const uint16_t *)q16[gh];
				for (int kt = 0; kt < d_kt; kt++)
					fa_copy16b(a_q8 + (size_t)kt * 64u + (size_t)gh * 8u, qs + kt * 8);
			}
		}
		if (has_packed) {
			for (int gh = gqa; gh < 8; gh++) {
				for (int kt = 0; kt < d_kt; kt++) {
					uint64_t *z = (uint64_t *)(a_q8 + (size_t)kt * 64u + (size_t)gh * 8u);
					z[0] = 0; z[1] = 0;
				}
			}
		}

		const _Float16 *kbase = (const _Float16 *)(c->k_f16 + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim);
		const _Float16 *vbase = (const _Float16 *)(c->v_f16 + (size_t)c->start_pos * kv_stride + (size_t)kvh * (size_t)head_dim);

		for (int p0 = p_begin; p0 < p_end; ) {
			const int abs_p0 = c->start_pos + p0;
			const int fast_64 = (has_packed && ((abs_p0 & 63) == 0) &&
					     (abs_p0 >> 6) < c->packed_t64 && (p0 + 64 <= p_end));

			if (fast_64) {
				/* Ultra-fast contiguous 64-pos IME2 8x32 FlashDecode (ZERO vfredusum, ZERO kv_stride!) */
				const int t64 = abs_p0 >> 6;
				const size_t t_off = ((size_t)t64 * (size_t)n_kv_heads + (size_t)kvh) * tile64_elems;
				const uint16_t *kp0 = c->k_ime2 + t_off;
				const uint16_t *kp1 = kp0 + (size_t)(32 * head_dim);
				const uint16_t *vp0 = c->v_ime2 + t_off;

				k3ai_ime2_f16_8x32_vfwmadot_acc(a_q8, kp0, sc_t8[0], d_kt, 0);
				k3ai_ime2_f16_8x32_vfwmadot_acc(a_q8, kp1, sc_t8[1], d_kt, 0);

				for (int gh = 0; gh < gqa; gh++) {
					for (int sub = 0; sub < 4; sub++) {
						const float *s0 = sc_t8[0] + (size_t)sub * 64u + (size_t)gh * 8u;
						const float *s1 = sc_t8[1] + (size_t)sub * 64u + (size_t)gh * 8u;
						__riscv_vse32_v_f32m1(sc[gh] + sub * 8,      __riscv_vle32_v_f32m1(s0, 8), 8);
						__riscv_vse32_v_f32m1(sc[gh] + 32 + sub * 8, __riscv_vle32_v_f32m1(s1, 8), 8);
					}
					if (cap > 0.0f) {
						vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(sc[gh], 64), inv_cap, 64);
						vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, 64), cap, 64);
						__riscv_vse32_v_f32m4(sc[gh], vs, 64);
					}
				}

				if ((gqa & 1) == 0) {
					for (int gh0 = 0; gh0 < gqa; gh0 += 2) {
						for (int dg = 0; dg < 2; dg++) {
							int gh = gh0 + dg;
							vfloat32m2_t vrow = __riscv_vle32_v_f32m2(sc[gh], 64);
							float tile_max = __riscv_vfmv_f_s_f32m1_f32(
								__riscv_vfredmax_vs_f32m2_f32m1(vrow, vneginf, 64));
							float m_old = m_loc[gh];
							float m_new = (tile_max > m_old) ? tile_max : m_old;
							if (m_new > m_old && l_loc[gh] > 0.0f) {
								float alpha = attn_scalar_exp_f32(m_old - m_new);
								l_loc[gh] *= alpha;
								if (o_t8_init) {
									for (int di = 0; di < n_d32; di++) {
										float *base = o_t8[di] + (size_t)gh * 8u;
										for (int sub = 0; sub < 4; sub++) {
											float *dp = base + (size_t)sub * 64u;
											__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
										}
									}
								}
								if (o_loc_used) {
									for (int d = 0; d < head_dim; d += 32) {
										vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_loc[gh] + d, 32);
										__riscv_vse32_v_f32m1(o_loc[gh] + d, __riscv_vfmul_vf_f32m1(ov, alpha, 32), 32);
									}
								}
							}
							m_loc[gh] = m_new;
							__riscv_vse32_v_f32m2(sc[gh], __riscv_vfsub_vf_f32m2(vrow, m_new, 64), 64);
						}
						vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vle32_v_f32m4(sc[gh0], 128), 128);
						l_loc[gh0 + 0] += __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vfredusum_vs_f32m2_f32m1(__riscv_vget_v_f32m4_f32m2(ve, 0), vzero, 64));
						l_loc[gh0 + 1] += __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vfredusum_vs_f32m2_f32m1(__riscv_vget_v_f32m4_f32m2(ve, 1), vzero, 64));
						__riscv_vse16_v_f16m2((_Float16 *)tmp_p8, __riscv_vfncvt_f_f_w_f16m2(ve, 128), 128);
						for (int dg = 0; dg < 2; dg++) {
							int gh = gh0 + dg;
							const uint16_t *sp_p = tmp_p8 + dg * 64;
							for (int kt = 0; kt < 8; kt++)
								fa_copy16b(a_p8 + (size_t)kt * 64u + (size_t)gh * 8u, sp_p + kt * 8);
						}
					}
				} else {
					for (int gh = 0; gh < gqa; gh++) {
						vfloat32m2_t vrow = __riscv_vle32_v_f32m2(sc[gh], 64);
						float tile_max = __riscv_vfmv_f_s_f32m1_f32(
							__riscv_vfredmax_vs_f32m2_f32m1(vrow, vneginf, 64));
						float m_old = m_loc[gh];
						float m_new = (tile_max > m_old) ? tile_max : m_old;
						if (m_new > m_old && l_loc[gh] > 0.0f) {
							float alpha = attn_scalar_exp_f32(m_old - m_new);
							l_loc[gh] *= alpha;
							if (o_t8_init) {
								for (int di = 0; di < n_d32; di++) {
									float *base = o_t8[di] + (size_t)gh * 8u;
									for (int sub = 0; sub < 4; sub++) {
										float *dp = base + (size_t)sub * 64u;
										__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
									}
								}
							}
							if (o_loc_used) {
								for (int d = 0; d < head_dim; d += 32) {
									vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_loc[gh] + d, 32);
									__riscv_vse32_v_f32m1(o_loc[gh] + d, __riscv_vfmul_vf_f32m1(ov, alpha, 32), 32);
								}
							}
						}
						m_loc[gh] = m_new;
						vfloat32m4_t ve = k3ai_rvv_exp_f32m4(
							__riscv_vfsub_vf_f32m4(__riscv_vle32_v_f32m4(sc[gh], 64), m_new, 64), 64);
						vfloat32m2_t vw = __riscv_vget_v_f32m4_f32m2(ve, 0);
						l_loc[gh] += __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m2_f32m1(vw, vzero, 64));
						__riscv_vse16_v_f16m1((_Float16 *)tmp_p8, __riscv_vfncvt_f_f_w_f16m1(vw, 64), 64);
						for (int kt = 0; kt < 8; kt++)
							fa_copy16b(a_p8 + (size_t)kt * 64u + (size_t)gh * 8u, tmp_p8 + kt * 8);
					}
				}
				for (int gh = gqa; gh < 8; gh++) {
					for (int kt = 0; kt < 8; kt++) {
						uint64_t *z = (uint64_t *)(a_p8 + (size_t)kt * 64u + (size_t)gh * 8u);
						z[0] = 0; z[1] = 0;
					}
				}

				for (int di = 0; di < n_d32; di++)
					k3ai_ime2_f16_8x32_vfwmadot_acc(a_p8, vp0 + (size_t)di * 2048u, o_t8[di], 8, o_t8_init);
				o_t8_init = 1;
				p0 += 64;
				continue;
			}

			int step = 64;
			if (has_packed && (abs_p0 & 63) != 0) {
				int to_align = 64 - (abs_p0 & 63);
				if (to_align < step) step = to_align;
			}
			const int cnt = (p0 + step <= p_end) ? step : (p_end - p0);
			const size_t vl_k = (size_t)cnt;

			/* Pass 1: 100% UNIT-STRIDE FP16 K streaming (ZERO vsse16!) shared across all gqa heads! */
			if (head_dim == 256 && gqa == 4) {
				vfloat16m4_t q0 = __riscv_vle16_v_f16m4(q16[0], 256);
				vfloat16m4_t q1 = __riscv_vle16_v_f16m4(q16[1], 256);
				vfloat16m4_t q2 = __riscv_vle16_v_f16m4(q16[2], 256);
				vfloat16m4_t q3 = __riscv_vle16_v_f16m4(q16[3], 256);
				for (int j = 0; j < cnt; j++) {
					const _Float16 *kp = kbase + (size_t)(p0 + j) * kv_stride;
					if (j + 4 < cnt) {
						const _Float16 *pf = kp + 4 * kv_stride;
						k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
						k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
					}
					vfloat16m4_t vk = __riscv_vle16_v_f16m4(kp, 256);
					vfloat16m4_t p0v = __riscv_vfmul_vv_f16m4(q0, vk, 256);
					vfloat16m4_t p1v = __riscv_vfmul_vv_f16m4(q1, vk, 256);
					vfloat16m4_t p2v = __riscv_vfmul_vv_f16m4(q2, vk, 256);
					vfloat16m4_t p3v = __riscv_vfmul_vv_f16m4(q3, vk, 256);
					vfloat16m2_t h0 = __riscv_vfadd_vv_f16m2(__riscv_vget_v_f16m4_f16m2(p0v, 0), __riscv_vget_v_f16m4_f16m2(p0v, 1), 128);
					vfloat16m2_t h1 = __riscv_vfadd_vv_f16m2(__riscv_vget_v_f16m4_f16m2(p1v, 0), __riscv_vget_v_f16m4_f16m2(p1v, 1), 128);
					vfloat16m2_t h2 = __riscv_vfadd_vv_f16m2(__riscv_vget_v_f16m4_f16m2(p2v, 0), __riscv_vget_v_f16m4_f16m2(p2v, 1), 128);
					vfloat16m2_t h3 = __riscv_vfadd_vv_f16m2(__riscv_vget_v_f16m4_f16m2(p3v, 0), __riscv_vget_v_f16m4_f16m2(p3v, 1), 128);
					vfloat16m1_t f0 = __riscv_vfadd_vv_f16m1(__riscv_vget_v_f16m2_f16m1(h0, 0), __riscv_vget_v_f16m2_f16m1(h0, 1), 64);
					vfloat16m1_t f1 = __riscv_vfadd_vv_f16m1(__riscv_vget_v_f16m2_f16m1(h1, 0), __riscv_vget_v_f16m2_f16m1(h1, 1), 64);
					vfloat16m1_t f2 = __riscv_vfadd_vv_f16m1(__riscv_vget_v_f16m2_f16m1(h2, 0), __riscv_vget_v_f16m2_f16m1(h2, 1), 64);
					vfloat16m1_t f3 = __riscv_vfadd_vv_f16m1(__riscv_vget_v_f16m2_f16m1(h3, 0), __riscv_vget_v_f16m2_f16m1(h3, 1), 64);
					vfloat32m1_t w0 = __riscv_vfwadd_vv_f32m1(__riscv_vlmul_trunc_v_f16m1_f16mf2(f0), __riscv_vlmul_trunc_v_f16m1_f16mf2(__riscv_vslidedown_vx_f16m1(f0, 32, 64)), 32);
					vfloat32m1_t w1 = __riscv_vfwadd_vv_f32m1(__riscv_vlmul_trunc_v_f16m1_f16mf2(f1), __riscv_vlmul_trunc_v_f16m1_f16mf2(__riscv_vslidedown_vx_f16m1(f1, 32, 64)), 32);
					vfloat32m1_t w2 = __riscv_vfwadd_vv_f32m1(__riscv_vlmul_trunc_v_f16m1_f16mf2(f2), __riscv_vlmul_trunc_v_f16m1_f16mf2(__riscv_vslidedown_vx_f16m1(f2, 32, 64)), 32);
					vfloat32m1_t w3 = __riscv_vfwadd_vv_f32m1(__riscv_vlmul_trunc_v_f16m1_f16mf2(f3), __riscv_vlmul_trunc_v_f16m1_f16mf2(__riscv_vslidedown_vx_f16m1(f3, 32, 64)), 32);
					vfloat32m1_t r0 = __riscv_vfredusum_vs_f32m1_f32m1(w0, vzero, 32);
					vfloat32m1_t r1 = __riscv_vfredusum_vs_f32m1_f32m1(w1, vzero, 32);
					vfloat32m1_t r2 = __riscv_vfredusum_vs_f32m1_f32m1(w2, vzero, 32);
					vfloat32m1_t r3 = __riscv_vfredusum_vs_f32m1_f32m1(w3, vzero, 32);
					sc[0][j] = __riscv_vfmv_f_s_f32m1_f32(r0);
					sc[1][j] = __riscv_vfmv_f_s_f32m1_f32(r1);
					sc[2][j] = __riscv_vfmv_f_s_f32m1_f32(r2);
					sc[3][j] = __riscv_vfmv_f_s_f32m1_f32(r3);
				}
			} else if (head_dim == 128 && gqa == 2) {
				vfloat16m2_t q0 = __riscv_vle16_v_f16m2(q16[0], 128);
				vfloat16m2_t q1 = __riscv_vle16_v_f16m2(q16[1], 128);
				int j = 0;
				for (; j + 1 < cnt; j += 2) {
					const _Float16 *kp0 = kbase + (size_t)(p0 + j) * kv_stride;
					const _Float16 *kp1 = kp0 + kv_stride;
					if (j + 4 < cnt) {
						const _Float16 *pf = kp0 + 4 * kv_stride;
						k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
					}
					vfloat16m2_t k0 = __riscv_vle16_v_f16m2(kp0, 128);
					vfloat16m2_t k1 = __riscv_vle16_v_f16m2(kp1, 128);
					vfloat32m4_t a0 = __riscv_vfwmul_vv_f32m4(q0, k0, 128);
					vfloat32m4_t a1 = __riscv_vfwmul_vv_f32m4(q1, k0, 128);
					vfloat32m4_t a2 = __riscv_vfwmul_vv_f32m4(q0, k1, 128);
					vfloat32m4_t a3 = __riscv_vfwmul_vv_f32m4(q1, k1, 128);
					vfloat32m1_t f0 = __riscv_vfadd_vv_f32m1(
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a0, 0), __riscv_vget_v_f32m4_f32m1(a0, 1), 32),
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a0, 2), __riscv_vget_v_f32m4_f32m1(a0, 3), 32), 32);
					vfloat32m1_t f1 = __riscv_vfadd_vv_f32m1(
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a1, 0), __riscv_vget_v_f32m4_f32m1(a1, 1), 32),
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a1, 2), __riscv_vget_v_f32m4_f32m1(a1, 3), 32), 32);
					vfloat32m1_t f2 = __riscv_vfadd_vv_f32m1(
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a2, 0), __riscv_vget_v_f32m4_f32m1(a2, 1), 32),
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a2, 2), __riscv_vget_v_f32m4_f32m1(a2, 3), 32), 32);
					vfloat32m1_t f3 = __riscv_vfadd_vv_f32m1(
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a3, 0), __riscv_vget_v_f32m4_f32m1(a3, 1), 32),
						__riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m4_f32m1(a3, 2), __riscv_vget_v_f32m4_f32m1(a3, 3), 32), 32);
					vfloat32m1_t r0 = __riscv_vfredusum_vs_f32m1_f32m1(f0, vzero, 32);
					vfloat32m1_t r1 = __riscv_vfredusum_vs_f32m1_f32m1(f1, vzero, 32);
					vfloat32m1_t r2 = __riscv_vfredusum_vs_f32m1_f32m1(f2, vzero, 32);
					vfloat32m1_t r3 = __riscv_vfredusum_vs_f32m1_f32m1(f3, vzero, 32);
					sc[0][j]     = __riscv_vfmv_f_s_f32m1_f32(r0);
					sc[1][j]     = __riscv_vfmv_f_s_f32m1_f32(r1);
					sc[0][j + 1] = __riscv_vfmv_f_s_f32m1_f32(r2);
					sc[1][j + 1] = __riscv_vfmv_f_s_f32m1_f32(r3);
				}
				if (j < cnt) {
					vfloat16m2_t kv = __riscv_vle16_v_f16m2(kbase + (size_t)(p0 + j) * kv_stride, 128);
					sc[0][j] = k3ai_rvv_sum_f32m4(__riscv_vfwmul_vv_f32m4(q0, kv, 128));
					sc[1][j] = k3ai_rvv_sum_f32m4(__riscv_vfwmul_vv_f32m4(q1, kv, 128));
				}
			} else if (head_dim == 64) {
				for (int j = 0; j < cnt; j++) {
					vfloat16m1_t kv = __riscv_vle16_v_f16m1(kbase + (size_t)(p0 + j) * kv_stride, 64);
					for (int gh = 0; gh < gqa; gh++) {
						vfloat32m2_t a = __riscv_vfwmul_vv_f32m2(__riscv_vle16_v_f16m1(q16[gh], 64), kv, 64);
						vfloat32m1_t f = __riscv_vfadd_vv_f32m1(__riscv_vget_v_f32m2_f32m1(a, 0), __riscv_vget_v_f32m2_f32m1(a, 1), 32);
						sc[gh][j] = __riscv_vfmv_f_s_f32m1_f32(__riscv_vfredusum_vs_f32m1_f32m1(f, vzero, 32));
					}
				}
			} else {
				for (int j = 0; j < cnt; j++) {
					const _Float16 *kp = kbase + (size_t)(p0 + j) * kv_stride;
					for (int gh = 0; gh < gqa; gh++) {
						vfloat32m4_t acc = __riscv_vfmv_v_f_f32m4(0.0f, 128);
						for (int d = 0; d < head_dim; d += 128)
							acc = __riscv_vfwmacc_vv_f32m4(acc, __riscv_vle16_v_f16m2(q16[gh] + d, 128),
										       __riscv_vle16_v_f16m2(kp + d, 128), 128);
						sc[gh][j] = k3ai_rvv_sum_f32m4(acc);
					}
				}
			}

			/* Pass 2: Vectorized online softmax for all gqa heads (vl_k <= 64 fits in e32m4!) */
			for (int gh = 0; gh < gqa; gh++) {
				if (cap > 0.0f) {
					vfloat32m4_t vs = __riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(sc[gh], vl_k), inv_cap, vl_k);
					vs = __riscv_vfmul_vf_f32m4(k3ai_rvv_tanh_f32m4(vs, vl_k), cap, vl_k);
					__riscv_vse32_v_f32m4(sc[gh], vs, vl_k);
				}
				vfloat32m4_t vrow = __riscv_vle32_v_f32m4(sc[gh], vl_k);
				float tile_max = __riscv_vfmv_f_s_f32m1_f32(
					__riscv_vfredmax_vs_f32m4_f32m1(vrow, vneginf, vl_k));
				float m_old = m_loc[gh];
				float m_new = (tile_max > m_old) ? tile_max : m_old;
				if (m_new > m_old && l_loc[gh] > 0.0f) {
					float alpha = attn_scalar_exp_f32(m_old - m_new);
					l_loc[gh] *= alpha;
					if (o_t8_init) {
						for (int di = 0; di < n_d32; di++) {
							float *base = o_t8[di] + (size_t)gh * 8u;
							for (int sub = 0; sub < 4; sub++) {
								float *dp = base + (size_t)sub * 64u;
								__riscv_vse32_v_f32m1(dp, __riscv_vfmul_vf_f32m1(__riscv_vle32_v_f32m1(dp, 8), alpha, 8), 8);
							}
						}
					}
					for (int d = 0; d < head_dim; d += 32) {
						vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_loc[gh] + d, 32);
						__riscv_vse32_v_f32m1(o_loc[gh] + d, __riscv_vfmul_vf_f32m1(ov, alpha, 32), 32);
					}
				}
				m_loc[gh] = m_new;
				vfloat32m4_t ve = k3ai_rvv_exp_f32m4(__riscv_vfsub_vf_f32m4(vrow, m_new, vl_k), vl_k);
				__riscv_vse32_v_f32m4(sc[gh], ve, vl_k);
				l_loc[gh] += __riscv_vfmv_f_s_f32m1_f32(
					__riscv_vfredusum_vs_f32m4_f32m1(ve, vzero, vl_k));
			}

			/* Pass 3: Native FP16 PV accumulate per 64-pos tile, widen-add to FP32 o_loc once/tile! */
			if (head_dim == 256 && gqa == 4) {
				vfloat16m4_t t0 = __riscv_vfmv_v_f_f16m4(0.0f, 256);
				vfloat16m4_t t1 = __riscv_vfmv_v_f_f16m4(0.0f, 256);
				vfloat16m4_t t2 = __riscv_vfmv_v_f_f16m4(0.0f, 256);
				vfloat16m4_t t3 = __riscv_vfmv_v_f_f16m4(0.0f, 256);
				for (int j = 0; j < cnt; j++) {
					const _Float16 *vp = vbase + (size_t)(p0 + j) * kv_stride;
					if (j + 3 < cnt) {
						const _Float16 *pf = vp + 3 * kv_stride;
						k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
						k3ai_prefetch_r(pf + 128); k3ai_prefetch_r(pf + 192);
					}
					vfloat16m4_t vv = __riscv_vle16_v_f16m4(vp, 256);
					t0 = __riscv_vfmacc_vf_f16m4(t0, (_Float16)sc[0][j], vv, 256);
					t1 = __riscv_vfmacc_vf_f16m4(t1, (_Float16)sc[1][j], vv, 256);
					t2 = __riscv_vfmacc_vf_f16m4(t2, (_Float16)sc[2][j], vv, 256);
					t3 = __riscv_vfmacc_vf_f16m4(t3, (_Float16)sc[3][j], vv, 256);
				}
#define WADD_F16M4(GH, TV) do { \
					vfloat16m2_t _lo = __riscv_vget_v_f16m4_f16m2((TV), 0); \
					vfloat16m2_t _hi = __riscv_vget_v_f16m4_f16m2((TV), 1); \
					__riscv_vse32_v_f32m4(o_loc[(GH)] +   0, \
						__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[(GH)] +   0, 128), _lo, 128), 128); \
					__riscv_vse32_v_f32m4(o_loc[(GH)] + 128, \
						__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[(GH)] + 128, 128), _hi, 128), 128); \
				} while (0)
				WADD_F16M4(0, t0); WADD_F16M4(1, t1);
				WADD_F16M4(2, t2); WADD_F16M4(3, t3);
#undef WADD_F16M4
			} else if (head_dim == 128 && gqa == 2) {
				vfloat16m2_t t0 = __riscv_vfmv_v_f_f16m2(0.0f, 128);
				vfloat16m2_t t1 = __riscv_vfmv_v_f_f16m2(0.0f, 128);
				for (int j = 0; j < cnt; j++) {
					const _Float16 *vp = vbase + (size_t)(p0 + j) * kv_stride;
					if (j + 3 < cnt) {
						const _Float16 *pf = vp + 3 * kv_stride;
						k3ai_prefetch_r(pf + 0); k3ai_prefetch_r(pf + 64);
					}
					vfloat16m2_t vv = __riscv_vle16_v_f16m2(vp, 128);
					t0 = __riscv_vfmacc_vf_f16m2(t0, (_Float16)sc[0][j], vv, 128);
					t1 = __riscv_vfmacc_vf_f16m2(t1, (_Float16)sc[1][j], vv, 128);
				}
				__riscv_vse32_v_f32m4(o_loc[0],
					__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[0], 128), t0, 128), 128);
				__riscv_vse32_v_f32m4(o_loc[1],
					__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[1], 128), t1, 128), 128);
			} else if (head_dim == 128) {
				for (int gh = 0; gh < gqa; gh++) {
					vfloat16m2_t t = __riscv_vfmv_v_f_f16m2(0.0f, 128);
					for (int j = 0; j < cnt; j++) {
						const _Float16 *vp = vbase + (size_t)(p0 + j) * kv_stride;
						t = __riscv_vfmacc_vf_f16m2(t, (_Float16)sc[gh][j], __riscv_vle16_v_f16m2(vp, 128), 128);
					}
					__riscv_vse32_v_f32m4(o_loc[gh],
						__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[gh], 128), t, 128), 128);
				}
			} else if (head_dim == 64) {
				for (int gh = 0; gh < gqa; gh++) {
					vfloat16m1_t t = __riscv_vfmv_v_f_f16m1(0.0f, 64);
					for (int j = 0; j < cnt; j++) {
						const _Float16 *vp = vbase + (size_t)(p0 + j) * kv_stride;
						t = __riscv_vfmacc_vf_f16m1(t, (_Float16)sc[gh][j], __riscv_vle16_v_f16m1(vp, 64), 64);
					}
					__riscv_vse32_v_f32m2(o_loc[gh],
						__riscv_vfwadd_wv_f32m2(__riscv_vle32_v_f32m2(o_loc[gh], 64), t, 64), 64);
				}
			} else { /* head_dim == 256, generic gqa */
				for (int gh = 0; gh < gqa; gh++) {
					vfloat16m4_t t = __riscv_vfmv_v_f_f16m4(0.0f, 256);
					for (int j = 0; j < cnt; j++) {
						const _Float16 *vp = vbase + (size_t)(p0 + j) * kv_stride;
						t = __riscv_vfmacc_vf_f16m4(t, (_Float16)sc[gh][j], __riscv_vle16_v_f16m4(vp, 256), 256);
					}
					vfloat16m2_t lo = __riscv_vget_v_f16m4_f16m2(t, 0);
					vfloat16m2_t hi = __riscv_vget_v_f16m4_f16m2(t, 1);
					__riscv_vse32_v_f32m4(o_loc[gh] +   0,
						__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[gh] +   0, 128), lo, 128), 128);
					__riscv_vse32_v_f32m4(o_loc[gh] + 128,
						__riscv_vfwadd_wv_f32m4(__riscv_vle32_v_f32m4(o_loc[gh] + 128, 128), hi, 128), 128);
				}
			}
			o_loc_used = 1;
			p0 += cnt;
		}

		/* Merge IME2 o_t8 accumulators into o_loc ONCE */
		if (o_t8_init) {
			for (int gh = 0; gh < gqa; gh++) {
				for (int di = 0; di < n_d32; di++) {
					const float *base = o_t8[di] + (size_t)gh * 8u;
					float *od = o_loc[gh] + di * 32;
					for (int sub = 0; sub < 4; sub++) {
						vfloat32m1_t ov = __riscv_vle32_v_f32m1(base + (size_t)sub * 64u, 8);
						if (o_loc_used)
							ov = __riscv_vfadd_vv_f32m1(ov, __riscv_vle32_v_f32m1(od + sub * 8, 8), 8);
						__riscv_vse32_v_f32m1(od + sub * 8, ov, 8);
					}
				}
			}
		}

		for (int gh = 0; gh < gqa; gh++) {
			const int h = kvh * gqa + gh;
			if (n_splits == 1) {
				float inv = (l_loc[gh] > 0.0f) ? (1.0f / l_loc[gh]) : 0.0f;
				float *outh = c->out + (size_t)h * (size_t)head_dim;
				for (int d = 0; d < head_dim; d += 32) {
					vfloat32m1_t ov = __riscv_vle32_v_f32m1(o_loc[gh] + d, 32);
					__riscv_vse32_v_f32m1(outh + d, __riscv_vfmul_vf_f32m1(ov, inv, 32), 32);
				}
			} else {
				const int slot = h * n_splits + sp;
				c->m_part[slot] = m_loc[gh];
				c->l_part[slot] = l_loc[gh];
				float *odst = c->o_part + (size_t)slot * (size_t)head_dim;
				for (int d = 0; d < head_dim; d += 32)
					__riscv_vse32_v_f32m1(odst + d, __riscv_vle32_v_f32m1(o_loc[gh] + d, 32), 32);
			}
		}
	}
}
#endif /* __riscv_vector && __riscv_zvfh */

void k3ai_attention_gqa_rows_f16kv_packed(const float *q,
					  const uint16_t *k_f16,
					  const uint16_t *v_f16,
					  const uint16_t *k_ime2,
					  const uint16_t *v_ime2,
					  int packed_t64, float *out,
					  int n_rows, int n_heads,
					  int n_kv_heads, int head_dim,
					  int pos0, float scale,
					  float softcap, int window)
{
	if (n_rows <= 0 || n_heads <= 0 || n_kv_heads <= 0 || head_dim <= 0)
		return;
	attn_f16kv_rows_ctx_t ctx = {
		q, k_f16, v_f16, k_ime2, v_ime2, packed_t64, out,
		n_rows, n_heads, n_kv_heads, head_dim, pos0, scale, softcap, window
	};
#if defined(__riscv_vector) && defined(__riscv_zvfh)
	if (n_rows == 1 && (head_dim == 64 || head_dim == 128 || head_dim == 256) &&
	    (n_heads % n_kv_heads) == 0 && (n_heads / n_kv_heads) <= 8 && n_heads <= 32) {
		int seq_len = pos0 + 1;
		int start_pos = (window > 0 && seq_len > window) ? (seq_len - window) : 0;
		int eff_len = seq_len - start_pos;
		if (eff_len > 0) {
			int n_splits = (n_kv_heads < 8) ? (8 / n_kv_heads) : 1;
			while (n_splits > 1 && (eff_len / n_splits < 64 || n_heads * n_splits > 64))
				n_splits--;
			static float o_part[64 * 256] __attribute__((aligned(64)));
			float m_part[64], l_part[64];
			flash_decode_f16kv_ctx_t fctx = {
				q, k_f16, v_f16, k_ime2, v_ime2, packed_t64, out,
				n_heads, n_kv_heads, head_dim,
				start_pos, eff_len, n_splits, scale, softcap,
				o_part, m_part, l_part
			};
			k3ai_parallel_for(n_kv_heads * n_splits, 1, attn_gqa_flash_decode_f16kv_worker, &fctx);
			if (n_splits > 1) {
				for (int h = 0; h < n_heads; h++) {
					float m_max = -3.402823466e38f;
					for (int sp = 0; sp < n_splits; sp++) {
						float ms = m_part[h * n_splits + sp];
						if (ms > m_max) m_max = ms;
					}
					float *outh = out + (size_t)h * (size_t)head_dim;
					for (int d = 0; d < head_dim; ) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
						__riscv_vse32_v_f32m4(outh + d, __riscv_vfmv_v_f_f32m4(0.0f, vl), vl);
						d += (int)vl;
					}
					float l_tot = 0.0f;
					for (int sp = 0; sp < n_splits; sp++) {
						int slot = h * n_splits + sp;
						float ls = l_part[slot];
						if (ls <= 0.0f) continue;
						float w = attn_scalar_exp_f32(m_part[slot] - m_max);
						l_tot += ls * w;
						const float *op = o_part + (size_t)slot * (size_t)head_dim;
						for (int d = 0; d < head_dim; ) {
							size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
							__riscv_vse32_v_f32m4(outh + d,
								__riscv_vfmacc_vf_f32m4(__riscv_vle32_v_f32m4(outh + d, vl), w,
											__riscv_vle32_v_f32m4(op + d, vl), vl), vl);
							d += (int)vl;
						}
					}
					float inv = (l_tot > 0.0f) ? (1.0f / l_tot) : 0.0f;
					for (int d = 0; d < head_dim; ) {
						size_t vl = __riscv_vsetvl_e32m4((size_t)(head_dim - d));
						__riscv_vse32_v_f32m4(outh + d,
							__riscv_vfmul_vf_f32m4(__riscv_vle32_v_f32m4(outh + d, vl), inv, vl), vl);
						d += (int)vl;
					}
				}
			}
			return;
		}
	}
	if (n_rows >= 4 && (head_dim == 64 || head_dim == 128 || head_dim == 256) &&
	    (n_heads % n_kv_heads) == 0 && (n_heads / n_kv_heads) <= 8) {
		int gqa = n_heads / n_kv_heads;
		if (k3ai_get_ime2() && (16 % gqa) == 0) {
			int rpb = 16 / gqa;
			int n_qblocks = (n_rows + rpb - 1) / rpb;
			int has_packed = (k_ime2 != NULL && v_ime2 != NULL && packed_t64 > 0);
			int grp = fa_ime2_choose_grp_f16(n_rows, n_kv_heads, rpb, pos0, has_packed);
			int n_groups = (n_qblocks + grp - 1) / grp;
			k3ai_parallel_for(n_kv_heads * n_groups, 1, attn_gqa_prefill_ime2_f16kv_worker, &ctx);
			return;
		}
	}
#endif
	k3ai_parallel_for(n_rows * n_heads, 1, attn_f16kv_rows_fallback_worker, &ctx);
}

void k3ai_attention_gqa_rows_f16kv(const float *q, const uint16_t *k_f16,
				   const uint16_t *v_f16, float *out,
				   int n_rows, int n_heads, int n_kv_heads,
				   int head_dim, int pos0, float scale,
				   float softcap, int window)
{
	k3ai_attention_gqa_rows_f16kv_packed(q, k_f16, v_f16, NULL, NULL, 0,
					     out, n_rows, n_heads, n_kv_heads,
					     head_dim, pos0, scale, softcap,
					     window);
}

void k3ai_attention_decode_gqa_f16kv(const float *q, const uint16_t *k_f16,
				     const uint16_t *v_f16, float *out,
				     int n_heads, int n_kv_heads, int head_dim,
				     int seq_len, float scale, float softcap,
				     int window)
{
	if (n_heads <= 0 || n_kv_heads <= 0 || head_dim <= 0 || seq_len <= 0)
		return;
	k3ai_attention_gqa_rows_f16kv(q, k_f16, v_f16, out, 1, n_heads,
				      n_kv_heads, head_dim, seq_len - 1,
				      scale, softcap, window);
}

/* ==================== Rotary Position Embedding (RoPE) ==================== */

/* Freestanding FP64 log / exp / sincos for exact RoPE table construction */
static double k3ai_ln_f64(double x)
{
	/* Range reduce x = m * 2^e with m in [sqrt(0.5), sqrt(2)] */
	union { double d; uint64_t u; } cvt;
	cvt.d = x;
	int e = (int)((cvt.u >> 52) & 0x7ffu) - 1023;
	cvt.u = (cvt.u & 0x000fffffffffffffull) | (1023ull << 52);
	double m = cvt.d;
	if (m > 1.4142135623730950488) {
		m *= 0.5;
		e++;
	}
	/* atanh series: ln(m) = 2 * (y + y^3/3 + y^5/5 + ...), y = (m-1)/(m+1) */
	double y = (m - 1.0) / (m + 1.0);
	double y2 = y * y;
	double term = y;
	double sum = y;
	for (int k = 3; k <= 19; k += 2) {
		term *= y2;
		sum += term / (double)k;
	}
	return 2.0 * sum + (double)e * 0.69314718055994530942;
}

static double k3ai_exp_f64(double x)
{
	const double inv_ln2 = 1.44269504088896340736;
	const double ln2_hi  = 0.69314718036912381649;
	const double ln2_lo  = 1.90821492927058770002e-10;
	int n = (int)(x * inv_ln2 + (x >= 0.0 ? 0.5 : -0.5));
	double r = (x - (double)n * ln2_hi) - (double)n * ln2_lo;
	/* Degree-11 Taylor polynomial on [-ln2/2, ln2/2] -> < 1e-15 error */
	double p = 1.0;
	double t = 1.0;
	for (int k = 1; k <= 12; k++) {
		t *= r / (double)k;
		p += t;
	}
	union { double d; uint64_t u; } scale;
	int exp_bits = n + 1023;
	if (exp_bits <= 0) return 0.0;
	if (exp_bits >= 2047) return 1e308;
	scale.u = (uint64_t)exp_bits << 52;
	return p * scale.d;
}

static void k3ai_sincos_f64(double ang, float *sout, float *cout)
{
	const double two_over_pi = 0.63661977236758134308;
	const double half_pi_hi  = 1.57079632673412561417;
	const double half_pi_lo  = 6.07710050650619224932e-11;

	double kd = ang * two_over_pi;
	int64_t q = (int64_t)(kd + (kd >= 0.0 ? 0.5 : -0.5));
	double r = (ang - (double)q * half_pi_hi) - (double)q * half_pi_lo;
	double r2 = r * r;

	/* sin(r) and cos(r) on [-pi/4, pi/4] -> < 1e-14 error */
	double sr = r * (1.0 + r2 * (-1.0/6.0 + r2 * (1.0/120.0 + r2 * (-1.0/5040.0 + r2 * (1.0/362880.0 - r2/39916800.0)))));
	double cr = 1.0 + r2 * (-0.5 + r2 * (1.0/24.0 + r2 * (-1.0/720.0 + r2 * (1.0/40320.0 - r2/3628800.0))));

	switch ((int)(q & 3)) {
	case 0: *sout = (float)sr;  *cout = (float)cr;  break;
	case 1: *sout = (float)cr;  *cout = (float)(-sr); break;
	case 2: *sout = (float)(-sr); *cout = (float)(-cr); break;
	default: *sout = (float)(-cr); *cout = (float)sr; break;
	}
}

void k3ai_rope_build_table(float *cos_out, float *sin_out, int head_dim,
			   int pos, float theta, const float *freq_factors)
{
	const int half = head_dim / 2;
	const double ln_theta = k3ai_ln_f64((double)theta);
	const double inv_dim = -2.0 / (double)head_dim;

	for (int j = 0; j < half; j++) {
		double freq = k3ai_exp_f64(ln_theta * ((double)j * inv_dim));
		if (freq_factors)
			freq /= (double)freq_factors[j];
		k3ai_sincos_f64((double)pos * freq, &sin_out[j], &cos_out[j]);
	}
}

static void rope_apply_heads(float *x, int n_heads, int head_dim,
			     const float *cos_tab, const float *sin_tab, int neox)
{
	const int half = head_dim / 2;

	for (int h = 0; h < n_heads; h++) {
		float *xh = x + (size_t)h * (size_t)head_dim;
#ifdef __riscv_vector
		if (neox) {
			/* Split-half layout: (xh[j], xh[j + half]) */
			int rem = half;
			float *p0 = xh;
			float *p1 = xh + half;
			const float *cp = cos_tab;
			const float *sp = sin_tab;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t v0 = __riscv_vle32_v_f32m4(p0, vl);
				vfloat32m4_t v1 = __riscv_vle32_v_f32m4(p1, vl);
				vfloat32m4_t vc = __riscv_vle32_v_f32m4(cp, vl);
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sp, vl);
				vfloat32m4_t o0 = __riscv_vfnmsac_vv_f32m4(__riscv_vfmul_vv_f32m4(v0, vc, vl), v1, vs, vl);
				vfloat32m4_t o1 = __riscv_vfmacc_vv_f32m4(__riscv_vfmul_vv_f32m4(v0, vs, vl), v1, vc, vl);
				__riscv_vse32_v_f32m4(p0, o0, vl);
				__riscv_vse32_v_f32m4(p1, o1, vl);
				p0 += vl; p1 += vl; cp += vl; sp += vl; rem -= (int)vl;
			}
		} else {
			/* Interleaved layout: (xh[2j], xh[2j+1]) via vlseg2e32 / vsseg2e32 */
			int rem = half;
			float *p = xh;
			const float *cp = cos_tab;
			const float *sp = sin_tab;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m2((size_t)rem);
				vfloat32m2x2_t pair = __riscv_vlseg2e32_v_f32m2x2(p, vl);
				vfloat32m2_t v0 = __riscv_vget_v_f32m2x2_f32m2(pair, 0);
				vfloat32m2_t v1 = __riscv_vget_v_f32m2x2_f32m2(pair, 1);
				vfloat32m2_t vc = __riscv_vle32_v_f32m2(cp, vl);
				vfloat32m2_t vs = __riscv_vle32_v_f32m2(sp, vl);
				vfloat32m2_t o0 = __riscv_vfnmsac_vv_f32m2(__riscv_vfmul_vv_f32m2(v0, vc, vl), v1, vs, vl);
				vfloat32m2_t o1 = __riscv_vfmacc_vv_f32m2(__riscv_vfmul_vv_f32m2(v0, vs, vl), v1, vc, vl);
				vfloat32m2x2_t outp = __riscv_vcreate_v_f32m2x2(o0, o1);
				__riscv_vsseg2e32_v_f32m2x2(p, outp, vl);
				p += 2 * vl; cp += vl; sp += vl; rem -= (int)vl;
			}
		}
#else
		for (int j = 0; j < half; j++) {
			int i0 = neox ? j : 2 * j;
			int i1 = neox ? (j + half) : (2 * j + 1);
			float x0 = xh[i0], x1 = xh[i1];
			float c = cos_tab[j], s = sin_tab[j];
			xh[i0] = x0 * c - x1 * s;
			xh[i1] = x0 * s + x1 * c;
		}
#endif
	}
}

void k3ai_rope_qk_apply_f32(float *xq, int n_q_heads, float *xk, int n_kv_heads,
			    int head_dim, const float *cos_tab,
			    const float *sin_tab, int neox)
{
	if (xq && n_q_heads > 0)
		rope_apply_heads(xq, n_q_heads, head_dim, cos_tab, sin_tab, neox);
	if (xk && n_kv_heads > 0)
		rope_apply_heads(xk, n_kv_heads, head_dim, cos_tab, sin_tab, neox);
}

typedef struct {
	float       *xq;
	int          n_q_heads;
	float       *xk;
	int          n_kv_heads;
	int          head_dim;
	int          pos0;
	float        theta;
	const float *freq_factors;
	int          neox;
} rope_rows_ctx_t;

/* 1-entry RoPE table cache for M=1 decode (avoids 27/28 redundant FP64 exp+sincos per token!) */
static struct {
	int          valid;
	int          head_dim;
	int          pos;
	float        theta;
	const float *freq_factors;
	float        cos_tab[256];
	float        sin_tab[256];
} g_rope_cache;

static void rope_rows_worker(void *arg, int t0, int t1)
{
	const rope_rows_ctx_t *c = (const rope_rows_ctx_t *)arg;
	float cos_tab[256], sin_tab[256];
	if (c->head_dim > 512)
		return;
	const size_t q_stride = (size_t)c->n_q_heads * (size_t)c->head_dim;
	const size_t k_stride = (size_t)c->n_kv_heads * (size_t)c->head_dim;

	if (t0 == 0 && t1 == 1) {
		const float *ct, *st;
		if (g_rope_cache.valid &&
		    g_rope_cache.head_dim == c->head_dim &&
		    g_rope_cache.pos == c->pos0 &&
		    g_rope_cache.theta == c->theta &&
		    g_rope_cache.freq_factors == c->freq_factors) {
			ct = g_rope_cache.cos_tab;
			st = g_rope_cache.sin_tab;
		} else {
			k3ai_rope_build_table(g_rope_cache.cos_tab, g_rope_cache.sin_tab,
					      c->head_dim, c->pos0, c->theta, c->freq_factors);
			g_rope_cache.head_dim = c->head_dim;
			g_rope_cache.pos = c->pos0;
			g_rope_cache.theta = c->theta;
			g_rope_cache.freq_factors = c->freq_factors;
			g_rope_cache.valid = 1;
			ct = g_rope_cache.cos_tab;
			st = g_rope_cache.sin_tab;
		}
		if (c->xq && c->n_q_heads > 0)
			rope_apply_heads(c->xq, c->n_q_heads, c->head_dim, ct, st, c->neox);
		if (c->xk && c->n_kv_heads > 0)
			rope_apply_heads(c->xk, c->n_kv_heads, c->head_dim, ct, st, c->neox);
		return;
	}

	for (int t = t0; t < t1; t++) {
		k3ai_rope_build_table(cos_tab, sin_tab, c->head_dim,
				      c->pos0 + t, c->theta, c->freq_factors);
		if (c->xq && c->n_q_heads > 0)
			rope_apply_heads(c->xq + (size_t)t * q_stride, c->n_q_heads,
					 c->head_dim, cos_tab, sin_tab, c->neox);
		if (c->xk && c->n_kv_heads > 0)
			rope_apply_heads(c->xk + (size_t)t * k_stride, c->n_kv_heads,
					 c->head_dim, cos_tab, sin_tab, c->neox);
	}
}

void k3ai_rope_qk_rows_f32(float *xq, int n_q_heads, float *xk, int n_kv_heads,
			   int head_dim, int n_rows, int pos0, float theta,
			   const float *freq_factors, int neox)
{
	if (n_rows <= 0 || head_dim <= 0)
		return;
	rope_rows_ctx_t ctx = {
		xq, n_q_heads, xk, n_kv_heads, head_dim, pos0, theta, freq_factors, neox
	};
	k3ai_parallel_for(n_rows, 1, rope_rows_worker, &ctx);
}

typedef struct {
	float *x;
	int    cols;
	int    heads;
	int    pos0;
	float  base;
	int    n_rot;
} rope_part_ctx_t;

static void rope_part_worker(void *arg, int t0, int t1)
{
	const rope_part_ctx_t *c = (const rope_part_ctx_t *)arg;
	float cos_tab[256], sin_tab[256];
	const int half = c->n_rot / 2;
	if (c->n_rot <= 0 || c->n_rot > 512)
		return;

	for (int t = t0; t < t1; t++) {
		const float *ct = cos_tab, *st = sin_tab;
		if (t0 == 0 && t1 == 1) {
			if (g_rope_cache.valid &&
			    g_rope_cache.head_dim == c->n_rot &&
			    g_rope_cache.pos == c->pos0 &&
			    g_rope_cache.theta == c->base &&
			    g_rope_cache.freq_factors == NULL) {
				ct = g_rope_cache.cos_tab;
				st = g_rope_cache.sin_tab;
			} else {
				k3ai_rope_build_table(g_rope_cache.cos_tab, g_rope_cache.sin_tab,
						      c->n_rot, c->pos0, c->base, NULL);
				g_rope_cache.head_dim = c->n_rot;
				g_rope_cache.pos = c->pos0;
				g_rope_cache.theta = c->base;
				g_rope_cache.freq_factors = NULL;
				g_rope_cache.valid = 1;
				ct = g_rope_cache.cos_tab;
				st = g_rope_cache.sin_tab;
			}
		} else {
			k3ai_rope_build_table(cos_tab, sin_tab, c->n_rot,
					      c->pos0 + t, c->base, NULL);
		}
		for (int h = 0; h < c->heads; h++) {
			float *xh = c->x + (size_t)(t * c->heads + h) * (size_t)c->cols;
#ifdef __riscv_vector
			int rem = half;
			float *p0 = xh, *p1 = xh + half;
			const float *cp = ct, *sp = st;
			while (rem > 0) {
				size_t vl = __riscv_vsetvl_e32m4((size_t)rem);
				vfloat32m4_t v0 = __riscv_vle32_v_f32m4(p0, vl);
				vfloat32m4_t v1 = __riscv_vle32_v_f32m4(p1, vl);
				vfloat32m4_t vc = __riscv_vle32_v_f32m4(cp, vl);
				vfloat32m4_t vs = __riscv_vle32_v_f32m4(sp, vl);
				vfloat32m4_t o0 = __riscv_vfnmsac_vv_f32m4(__riscv_vfmul_vv_f32m4(v0, vc, vl), v1, vs, vl);
				vfloat32m4_t o1 = __riscv_vfmacc_vv_f32m4(__riscv_vfmul_vv_f32m4(v0, vs, vl), v1, vc, vl);
				__riscv_vse32_v_f32m4(p0, o0, vl);
				__riscv_vse32_v_f32m4(p1, o1, vl);
				p0 += vl; p1 += vl; cp += vl; sp += vl; rem -= (int)vl;
			}
#else
			for (int j = 0; j < half; j++) {
				float x0 = xh[j], x1 = xh[j + half];
				xh[j] = x0 * ct[j] - x1 * st[j];
				xh[j + half] = x0 * st[j] + x1 * ct[j];
			}
#endif
		}
	}
}

void k3ai_rope_neox_part_f32(float *x, int rows, int cols, int heads,
			     int pos0, float base, int n_rot)
{
	if (!x || rows <= 0 || cols <= 0 || heads <= 0 || (rows % heads) != 0)
		return;
	int n_tok = rows / heads;
	rope_part_ctx_t ctx = { x, cols, heads, pos0, base, n_rot };
	k3ai_parallel_for(n_tok, 1, rope_part_worker, &ctx);
}
