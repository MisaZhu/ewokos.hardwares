#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

__global__ void __launch_bounds__(128) kllm_q4k_s4(
    const uint8_t *w, const float *x, float *y, int rows, int cols)
{
    uint32_t lane = threadIdx.x & 31u;
    uint32_t gwarp = (blockIdx.x * 128u + threadIdx.x) >> 5;
    uint32_t row0 = gwarp * 4u;
    if (row0 >= (uint32_t)rows) return;
    uint32_t nb = (uint32_t)cols >> 8;
    uint32_t ng = (uint32_t)rows >> 2;
    uint32_t p = lane >> 3;
    uint32_t off = (lane & 7u) << 2;
    uint32_t s4 = gwarp * 32u;
    uint32_t bstride4 = ng * 32u;
    uint32_t h4 = (uint32_t)rows * nb * 8u + gwarp * 5u;
    uint32_t bstrideh = ng * 5u;
    uint32_t xb4 = (64u * p + off) >> 2;
    float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
    const uint4 *wq4 = (const uint4 *)w;
    const uint4 *wh4 = (const uint4 *)w;
    const float4 *x4 = (const float4 *)x;
    for (uint32_t b = 0; b < nb; ++b) {
        float4 xa = x4[xb4];
        float4 xc = x4[xb4 + 8u];
        uint4 qv = wq4[s4 + lane];
        uint4 hs = wh4[h4];
        uint4 hl = wh4[h4 + 1u + p];
        float sxa = xa.x + xa.y + xa.z + xa.w;
        float sxc = xc.x + xc.y + xc.z + xc.w;
#define Q4C2(ACC, QV, HR, SR) do { \
            float2 dm = __unpack_half2(SR); \
            uint32_t hb = (HR); \
            float ds0 = dm.x * (float)(hb & 255u); \
            float ds1 = dm.x * (float)((hb >> 16u) & 255u); \
            float mm0 = dm.y * (float)((hb >> 8u) & 255u); \
            float mm1 = dm.y * (float)((hb >> 24u) & 255u); \
            float4 qlo = __unpack_unorm4x8((QV) & 0x0f0f0f0fu); \
            float4 qhi = __unpack_unorm4x8(((QV) >> 4u) & 0x0f0f0f0fu); \
            ACC = fmaf(ds0 * 255.0f, dot(qlo, xa), ACC); \
            ACC = fmaf(-mm0, sxa, ACC); \
            ACC = fmaf(ds1 * 255.0f, dot(qhi, xc), ACC); \
            ACC = fmaf(-mm1, sxc, ACC); \
        } while (0)
        Q4C2(a0, qv.x, hl.x, hs.x);
        Q4C2(a1, qv.y, hl.y, hs.y);
        Q4C2(a2, qv.z, hl.z, hs.z);
        Q4C2(a3, qv.w, hl.w, hs.w);
#undef Q4C2
        s4 += bstride4;
        h4 += bstrideh;
        xb4 += 64u;
    }
    for (int o = 16; o; o >>= 1) {
        a0 += __shfl_down_sync(0xffffffffu, a0, o);
        a1 += __shfl_down_sync(0xffffffffu, a1, o);
        a2 += __shfl_down_sync(0xffffffffu, a2, o);
        a3 += __shfl_down_sync(0xffffffffu, a3, o);
    }
    if (lane == 0u) {
        y[row0] = a0; y[row0 + 1u] = a1;
        y[row0 + 2u] = a2; y[row0 + 3u] = a3;
    }
}

__global__ void __launch_bounds__(128) kllm_q6k_t4a(
    const uint8_t *w, const float *x, float *y, int rows, int cols)
{
    uint32_t lane = threadIdx.x & 31u;
    uint32_t gwarp = (blockIdx.x * 128u + threadIdx.x) >> 5;
    uint32_t row0 = gwarp * 4u;
    if (row0 >= (uint32_t)rows) return;
    uint32_t rowid = lane & 3u;
    uint32_t sub = lane >> 2u;
    uint32_t row = row0 + rowid;
    uint32_t nb = (uint32_t)cols >> 8;
    uint32_t ng = (uint32_t)rows >> 2;
    uint32_t is = sub >> 2u;
    uint32_t sb2 = gwarp * 106u;
    uint32_t sbw = gwarp * 212u;
    uint32_t bstride2 = ng * 106u;
    uint32_t bstridew = ng * 212u;
    const uint2 *wq2 = (const uint2 *)w;
    const uint32_t *wd = (const uint32_t *)w;
    const float4 *x4 = (const float4 *)x;
    float acc = 0.0f;
    for (uint32_t b = 0; b < nb; ++b) {
        uint2 w0 = wq2[sb2 + lane];
        uint2 w1 = wq2[sb2 + 32u + lane];
        uint2 w2 = wq2[sb2 + 64u + lane];
        uint2 sc = wq2[sb2 + 96u + rowid * 2u + is];
        uint32_t dw = wd[sbw + 208u + rowid];
        uint32_t ql0 = w0.x, ql1 = w0.y, ql2 = w1.x, ql3 = w1.y;
        uint32_t qh0 = w2.x, qh1 = w2.y;
        float4 sA = __unpack_snorm4x8(sc.x);
        float4 sB = __unpack_snorm4x8(sc.y);
        float d = __half2float(dw);
        uint32_t xb = b * 64u + sub;
        float raw_acc = 0.0f;
#define Q6DOT4(RAW, XIDX, SC) do { \
            float4 xv = x4[XIDX]; \
            float4 qv = __unpack_unorm4x8(RAW); \
            float qd = dot(qv, xv) * 255.0f - 32.0f * (xv.x + xv.y + xv.z + xv.w); \
            raw_acc = fmaf(qd, SC, raw_acc); \
        } while (0)
        Q6DOT4((ql0 & 0x0f0f0f0fu) | ((qh0 & 0x03030303u) << 4u), xb, sA.x);
        Q6DOT4((ql1 & 0x0f0f0f0fu) | ((qh0 & 0x0c0c0c0cu) << 2u), xb + 8u, sA.y);
        Q6DOT4(((ql0 >> 4u) & 0x0f0f0f0fu) | (qh0 & 0x30303030u), xb + 16u, sA.z);
        Q6DOT4(((ql1 >> 4u) & 0x0f0f0f0fu) | ((qh0 & 0xc0c0c0c0u) >> 2u), xb + 24u, sA.w);
        Q6DOT4((ql2 & 0x0f0f0f0fu) | ((qh1 & 0x03030303u) << 4u), xb + 32u, sB.x);
        Q6DOT4((ql3 & 0x0f0f0f0fu) | ((qh1 & 0x0c0c0c0cu) << 2u), xb + 40u, sB.y);
        Q6DOT4(((ql2 >> 4u) & 0x0f0f0f0fu) | (qh1 & 0x30303030u), xb + 48u, sB.z);
        Q6DOT4(((ql3 >> 4u) & 0x0f0f0f0fu) | ((qh1 & 0xc0c0c0c0u) >> 2u), xb + 56u, sB.w);
#undef Q6DOT4
        acc = fmaf(raw_acc, d * 127.0f, acc);
        sb2 += bstride2; sbw += bstridew;
    }
    acc += __shfl_xor_sync(0xffffffffu, acc, 16u);
    acc += __shfl_xor_sync(0xffffffffu, acc, 8u);
    acc += __shfl_xor_sync(0xffffffffu, acc, 4u);
    if (sub == 0u) y[row] = acc;
}

__global__ void __launch_bounds__(256) kllm_rmsnorm_add8(
    float *mem, int n, float eps, int add_en,
    int off_x, int off_a, int off_g, int off_o, int scratch)
{
    int tid = (int)threadIdx.x;
    float s = 0.0f;
    for (int i = tid; i < 2048; i += 256) {
        float x = mem[off_x + i];
        if (add_en != 0) {
            x += mem[off_a + i];
            mem[off_x + i] = x;
        }
        s += x * x;
    }
    for (int o = 16; o; o >>= 1)
        s += __shfl_down_sync(0xffffffffu, s, o);
    if ((tid & 31) == 0)
        mem[scratch + (tid >> 5)] = s;
    __threadfence();
    __syncthreads();
    float total = 0.0f;
    for (int k = 0; k < 8; ++k)
        total += mem[scratch + k];
    float inv = 1.0f / sqrtf(total / 2048.0f + eps);
    for (int i = tid; i < 2048; i += 256)
        mem[off_o + i] = mem[off_x + i] * inv * mem[off_g + i];
}

__global__ void __launch_bounds__(128) kllm_rope64(
    float *mem, int pos, int nq, int nk, int off_q, int off_k, int off_f)
{
    uint32_t gid = blockIdx.x * 128u + threadIdx.x;
    uint32_t total = (uint32_t)(nq + nk) * 32u;
    if (gid >= total) return;
    uint32_t row = gid >> 5u;
    uint32_t pair = gid & 31u;
    float c = mem[off_f + pos * 64 + (int)pair];
    float s = mem[off_f + pos * 64 + 32 + (int)pair];
    int i;
    if ((int)row < nq)
        i = off_q + (int)row * 64 + (int)pair * 2;
    else
        i = off_k + ((int)row - nq) * 64 + (int)pair * 2;
    float x0 = mem[i];
    float x1 = mem[i + 1];
    mem[i] = x0 * c - x1 * s;
    mem[i + 1] = x0 * s + x1 * c;
}

__global__ void __launch_bounds__(128) kllm_attn_gqa64(
    float *mem, int pos, int n_head, int n_kv, int kv_dim,
    int off_q, int off_k, int off_v, int off_o,
    float scale, int pad0, int pad1, int pad2)
{
    uint32_t lane = threadIdx.x & 31u;
    uint32_t gwarp = (blockIdx.x * 128u + threadIdx.x) >> 5;
    if ((int)gwarp >= n_head) return;
    int h = (int)gwarp;
    int kvh = h / (n_head / n_kv);
    float q0 = mem[off_q + h * 64 + (int)lane];
    float q1 = mem[off_q + h * 64 + (int)lane + 32];
    float m = -1.0e30f, l = 0.0f, o0 = 0.0f, o1 = 0.0f;
    int npos = pos + 1;
    for (int j = 0; j < npos; ++j) {
        int kb = off_k + j * kv_dim + kvh * 64;
        int vb = off_v + j * kv_dim + kvh * 64;
        float d = q0 * mem[kb + (int)lane] + q1 * mem[kb + (int)lane + 32];
        for (int o = 16; o; o >>= 1)
            d += __shfl_down_sync(0xffffffffu, d, o);
        float score = d * scale;
        float nm = fmaxf(m, score);
        float alpha = __expf(m - nm);
        float beta = __expf(score - nm);
        l = l * alpha + beta;
        o0 = o0 * alpha + beta * mem[vb + (int)lane];
        o1 = o1 * alpha + beta * mem[vb + (int)lane + 32];
        m = nm;
    }
    float inv = 1.0f / l;
    mem[off_o + h * 64 + (int)lane] = o0 * inv;
    mem[off_o + h * 64 + (int)lane + 32] = o1 * inv;
}

__global__ void __launch_bounds__(128) kllm_silu_mul(
    float *mem, int n, int off_g, int off_u, int off_o)
{
    int i = (int)(blockIdx.x * 128u + threadIdx.x);
    if (i >= n) return;
    float x = mem[off_g + i];
    float y = x / (1.0f + __expf(-x));
    mem[off_o + i] = y * mem[off_u + i];
}

__global__ void __launch_bounds__(128) kllm_argmax(
    const float *logits, float *vals, uint32_t *idx, int n, int pad0, int pad1, int pad2)
{
    uint32_t gid = blockIdx.x * 128u + threadIdx.x;
    float bv = -1.0e30f;
    uint32_t bi = 0;
    for (uint32_t i = gid; i < (uint32_t)n; i += 1024u) {
        float val = logits[i];
        if (val > bv) { bv = val; bi = i; }
    }
    vals[gid] = bv;
    idx[gid] = bi;
}

__global__ void __launch_bounds__(128) kllm_q4k_gu_s(
    const uint8_t *mem, const float *x, float *y, int rows, int cols,
    int pad_gdimx, int pad0, int off_g, int off_u, int off_o, int pad1)
{
    uint32_t lane = threadIdx.x & 31u;
    uint32_t gwarp = (blockIdx.x * 128u + threadIdx.x) >> 5;
    uint32_t row0 = gwarp * 4u;
    if (row0 >= (uint32_t)rows) return;
    uint32_t nb = (uint32_t)cols >> 8;
    uint32_t ng = (uint32_t)rows >> 2;
    uint32_t p = lane >> 3u;
    uint32_t off = (lane & 7u) << 2u;
    uint32_t qwords = (uint32_t)rows * nb * 32u;
    uint32_t gq4 = ((uint32_t)off_g >> 2u) + gwarp * 32u;
    uint32_t uq4 = ((uint32_t)off_u >> 2u) + gwarp * 32u;
    uint32_t gh4 = (((uint32_t)off_g + qwords) >> 2u) + gwarp * 5u;
    uint32_t uh4 = (((uint32_t)off_u + qwords) >> 2u) + gwarp * 5u;
    uint32_t bstride4 = ng * 32u;
    uint32_t bstrideh = ng * 5u;
    uint32_t xb4 = (64u * p + off) >> 2u;
    float ag0 = 0.0f, ag1 = 0.0f, ag2 = 0.0f, ag3 = 0.0f;
    float au0 = 0.0f, au1 = 0.0f, au2 = 0.0f, au3 = 0.0f;
    const uint4 *m4 = (const uint4 *)mem;
    const float4 *x4 = (const float4 *)x;
    (void)off_o;
    for (uint32_t b = 0; b < nb; ++b) {
        float4 xa = x4[xb4];
        float4 xc = x4[xb4 + 8u];
        uint4 qg = m4[gq4 + lane];
        uint4 qu = m4[uq4 + lane];
        uint4 ghs = m4[gh4];
        uint4 ghl = m4[gh4 + 1u + p];
        uint4 uhs = m4[uh4];
        uint4 uhl = m4[uh4 + 1u + p];
        float sxa = xa.x + xa.y + xa.z + xa.w;
        float sxc = xc.x + xc.y + xc.z + xc.w;
#define Q4C2(ACC, QV, HR, SR) do { \
            float2 dm = __unpack_half2(SR); \
            uint32_t hb = (HR); \
            float ds0 = dm.x * (float)(hb & 255u); \
            float ds1 = dm.x * (float)((hb >> 16u) & 255u); \
            float mm0 = dm.y * (float)((hb >> 8u) & 255u); \
            float mm1 = dm.y * (float)((hb >> 24u) & 255u); \
            float4 qlo = __unpack_unorm4x8((QV) & 0x0f0f0f0fu); \
            float4 qhi = __unpack_unorm4x8(((QV) >> 4u) & 0x0f0f0f0fu); \
            ACC = fmaf(ds0 * 255.0f, dot(qlo, xa), ACC); \
            ACC = fmaf(-mm0, sxa, ACC); \
            ACC = fmaf(ds1 * 255.0f, dot(qhi, xc), ACC); \
            ACC = fmaf(-mm1, sxc, ACC); \
        } while (0)
        Q4C2(ag0, qg.x, ghl.x, ghs.x);
        Q4C2(ag1, qg.y, ghl.y, ghs.y);
        Q4C2(ag2, qg.z, ghl.z, ghs.z);
        Q4C2(ag3, qg.w, ghl.w, ghs.w);
        Q4C2(au0, qu.x, uhl.x, uhs.x);
        Q4C2(au1, qu.y, uhl.y, uhs.y);
        Q4C2(au2, qu.z, uhl.z, uhs.z);
        Q4C2(au3, qu.w, uhl.w, uhs.w);
#undef Q4C2
        gq4 += bstride4; uq4 += bstride4;
        gh4 += bstrideh; uh4 += bstrideh;
        xb4 += 64u;
    }
    ag0 += __shfl_down_sync(0xffffffffu, ag0, 16u);
    ag0 += __shfl_down_sync(0xffffffffu, ag0, 8u);
    ag0 += __shfl_down_sync(0xffffffffu, ag0, 4u);
    ag0 += __shfl_down_sync(0xffffffffu, ag0, 2u);
    ag0 += __shfl_down_sync(0xffffffffu, ag0, 1u);
    ag1 += __shfl_down_sync(0xffffffffu, ag1, 16u);
    ag1 += __shfl_down_sync(0xffffffffu, ag1, 8u);
    ag1 += __shfl_down_sync(0xffffffffu, ag1, 4u);
    ag1 += __shfl_down_sync(0xffffffffu, ag1, 2u);
    ag1 += __shfl_down_sync(0xffffffffu, ag1, 1u);
    ag2 += __shfl_down_sync(0xffffffffu, ag2, 16u);
    ag2 += __shfl_down_sync(0xffffffffu, ag2, 8u);
    ag2 += __shfl_down_sync(0xffffffffu, ag2, 4u);
    ag2 += __shfl_down_sync(0xffffffffu, ag2, 2u);
    ag2 += __shfl_down_sync(0xffffffffu, ag2, 1u);
    ag3 += __shfl_down_sync(0xffffffffu, ag3, 16u);
    ag3 += __shfl_down_sync(0xffffffffu, ag3, 8u);
    ag3 += __shfl_down_sync(0xffffffffu, ag3, 4u);
    ag3 += __shfl_down_sync(0xffffffffu, ag3, 2u);
    ag3 += __shfl_down_sync(0xffffffffu, ag3, 1u);
    au0 += __shfl_down_sync(0xffffffffu, au0, 16u);
    au0 += __shfl_down_sync(0xffffffffu, au0, 8u);
    au0 += __shfl_down_sync(0xffffffffu, au0, 4u);
    au0 += __shfl_down_sync(0xffffffffu, au0, 2u);
    au0 += __shfl_down_sync(0xffffffffu, au0, 1u);
    au1 += __shfl_down_sync(0xffffffffu, au1, 16u);
    au1 += __shfl_down_sync(0xffffffffu, au1, 8u);
    au1 += __shfl_down_sync(0xffffffffu, au1, 4u);
    au1 += __shfl_down_sync(0xffffffffu, au1, 2u);
    au1 += __shfl_down_sync(0xffffffffu, au1, 1u);
    au2 += __shfl_down_sync(0xffffffffu, au2, 16u);
    au2 += __shfl_down_sync(0xffffffffu, au2, 8u);
    au2 += __shfl_down_sync(0xffffffffu, au2, 4u);
    au2 += __shfl_down_sync(0xffffffffu, au2, 2u);
    au2 += __shfl_down_sync(0xffffffffu, au2, 1u);
    au3 += __shfl_down_sync(0xffffffffu, au3, 16u);
    au3 += __shfl_down_sync(0xffffffffu, au3, 8u);
    au3 += __shfl_down_sync(0xffffffffu, au3, 4u);
    au3 += __shfl_down_sync(0xffffffffu, au3, 2u);
    au3 += __shfl_down_sync(0xffffffffu, au3, 1u);
    if (lane == 0u) {
        float gx = ag0, ux = au0;
        y[row0] = (gx / (1.0f + __expf(-gx))) * ux;
        gx = ag1; ux = au1;
        y[row0 + 1u] = (gx / (1.0f + __expf(-gx))) * ux;
        gx = ag2; ux = au2;
        y[row0 + 2u] = (gx / (1.0f + __expf(-gx))) * ux;
        gx = ag3; ux = au3;
        y[row0 + 3u] = (gx / (1.0f + __expf(-gx))) * ux;
    }
}

#ifdef __cplusplus
}
#endif
