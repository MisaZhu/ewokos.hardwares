#include <musa_runtime.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

#define ST_MODE          0
#define ST_WIDTH         1
#define ST_HEIGHT        2
#define ST_STRIDE        3
#define ST_CLEAR_COLOR   4
#define ST_CLEAR_DEPTH   5
#define ST_USE_DEPTH     6

#define U_VP_W          16
#define U_VP_H          17
#define U_FB_STRIDE     18
#define U_TRI_FIRST     19
#define U_TRI_COUNT     20
#define U_BLEND         21
#define U_DEPTH_WRITE   22
#define U_CULL          23
#define U_TEX_W         24
#define U_TEX_H         25
#define U_SCISSOR       28
#define U_VERT_COUNT    32
#define U_COL_ALPHA     33

#define U_MVP           36
#define U_MODELVIEW     52
#define U_NORMALMAT     68
#define U_MATERIAL      84
#define U_LIGHT_EYE     88
#define U_SHADE         92

#define MODE_COLOR      0u
#define MODE_LIT        1u
#define MODE_TEX        2u
#define MODE_TEXCOL     3u
#define MODE_CLEAR      4u

static __device__ float clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}
static __device__ float fmax2(float a, float b) { return a > b ? a : b; }
static __device__ float fmin2(float a, float b) { return a < b ? a : b; }
static __device__ int clampi(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}
static __device__ void normalize3(float* v) {
    float inv = 1.0f / sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    v[0] *= inv; v[1] *= inv; v[2] *= inv;
}
static __device__ void xnormal(const float* m, const float* n, float* o) {
    float x = m[0] * n[0] + m[4] * n[1] + m[8]  * n[2];
    float y = m[1] * n[0] + m[5] * n[1] + m[9]  * n[2];
    float z = m[2] * n[0] + m[6] * n[1] + m[10] * n[2];
    float inv = 1.0f / sqrtf(x * x + y * y + z * z);
    o[0] = x * inv; o[1] = y * inv; o[2] = z * inv;
}
static __device__ float project(const float* m, float px, float py, float pz,
                                float wx, float wy, float* out) {
    float cx = m[0] * px + m[4] * py + m[8]  * pz + m[12];
    float cy = m[1] * px + m[5] * py + m[9]  * pz + m[13];
    float cz = m[2] * px + m[6] * py + m[10] * pz + m[14];
    float cw = m[3] * px + m[7] * py + m[11] * pz + m[15];
    float iw = (cw > 0.0f) ? (1.0f / cw) : 0.0f;
    out[0] = (cx * iw * 0.5f + 0.5f) * wx;
    out[1] = (0.5f - cy * iw * 0.5f) * wy;
    out[2] = cz * iw * 0.5f + 0.5f;
    out[3] = iw;
    return cw;
}
static __device__ void light_vertex(const float* sf, const float* p,
                                    const float* n, float* rgb) {
    const float* mv = sf + U_MODELVIEW;
    const float* nm = sf + U_NORMALMAT;
    const float* mat = sf + U_MATERIAL;
    const float* le = sf + U_LIGHT_EYE;
    const float* sh = sf + U_SHADE;
    float ne[3];
    xnormal(nm, n, ne);
    float L[3], spec = 0.0f;
    if (le[3] > 0.0f) {
        float pe[3], V[3], H[3];
        pe[0] = mv[0] * p[0] + mv[4] * p[1] + mv[8]  * p[2] + mv[12];
        pe[1] = mv[1] * p[0] + mv[5] * p[1] + mv[9]  * p[2] + mv[13];
        pe[2] = mv[2] * p[0] + mv[6] * p[1] + mv[10] * p[2] + mv[14];
        V[0] = -pe[0]; V[1] = -pe[1]; V[2] = -pe[2];
        normalize3(V);
        if (ne[0] * V[0] + ne[1] * V[1] + ne[2] * V[2] < 0.0f) {
            ne[0] = -ne[0]; ne[1] = -ne[1]; ne[2] = -ne[2];
        }
        L[0] = le[0] - pe[0]; L[1] = le[1] - pe[1]; L[2] = le[2] - pe[2];
        normalize3(L);
        H[0] = L[0] + V[0]; H[1] = L[1] + V[1]; H[2] = L[2] + V[2];
        normalize3(H);
        float s1 = fmax2(ne[0] * H[0] + ne[1] * H[1] + ne[2] * H[2], 0.0f);
        float s2 = s1 * s1, s4 = s2 * s2, s8 = s4 * s4, s16 = s8 * s8;
        float s32 = s16 * s16;
        spec = s16 * s32;
    } else {
        L[0] = le[0]; L[1] = le[1]; L[2] = le[2];
        normalize3(L);
    }
    float diff = fmax2(ne[0] * L[0] + ne[1] * L[1] + ne[2] * L[2], 0.0f);
    float k = sh[0] + sh[1] * diff;
    float sp = sh[2] * spec;
    rgb[0] = clamp01(mat[0] * k + sp);
    rgb[1] = clamp01(mat[1] * k + sp);
    rgb[2] = clamp01(mat[2] * k + sp);
}
static __device__ uint32_t pack_rgb(float r, float g, float b) {
    uint32_t ur = (uint32_t)(clamp01(r) * 255.0f + 0.5f);
    uint32_t ug = (uint32_t)(clamp01(g) * 255.0f + 0.5f);
    uint32_t ub = (uint32_t)(clamp01(b) * 255.0f + 0.5f);
    return (255u << 24) | (ur << 16) | (ug << 8) | ub;
}

/* per vertex shared record: [sx,sy,z,iw,a0,a1,a2,a3,a4,a5] */
#define VSZ 10


/* Warp-per-triangle portablegl raster kernel: each 32-lane warp transforms
 * one triangle (lanes 0..2) through a per-warp shared slot, then rasterises
 * the triangle bbox with a 4x8 lane tile.  Vertical band splitting lets the
 * driver spread a few large triangles across many warps; scissored texcol
 * overlays take a block-tiled path with adaptive band splitting instead. */
__global__ void pgl_m1_kernel(uint32_t* fb, uint32_t* depth,
                                const float* pos, const float* attr1,
                                const uint32_t* tex, const uint32_t* state) {
    uint32_t gtid = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t total = gridDim.x * blockDim.x;
    uint32_t ltid = threadIdx.x;
    const uint32_t* su = state;
    const float* sf = (const float*)state;
    uint32_t mode = su[ST_MODE];
    int width = (int)su[ST_WIDTH];
    int height = (int)su[ST_HEIGHT];
    int stride = (int)su[ST_STRIDE];

    if (mode == MODE_CLEAR) {
        uint32_t col = su[ST_CLEAR_COLOR];
        uint32_t dep = su[ST_CLEAR_DEPTH];
        if (stride == width && (width & 3) == 0) {
            uint32_t n4 = ((uint32_t)width * (uint32_t)height) >> 2;
            uint32_t i = blockIdx.x * blockDim.x + threadIdx.x;
            if (i >= n4)
                return;
            uint4 c4; c4.x = col; c4.y = col; c4.z = col; c4.w = col;
            ((uint4*)fb)[i] = c4;
            if (su[ST_USE_DEPTH]) {
                uint4 d4; d4.x = dep; d4.y = dep; d4.z = dep; d4.w = dep;
                ((uint4*)depth)[i] = d4;
            }
            return;
        }
        int y = (int)blockIdx.x;
        if (y >= height)
            return;
        int base = y * stride;
        if ((width & 3) == 0 && (stride & 3) == 0) {
            int n4 = width >> 2;
            uint4 c4; c4.x = col; c4.y = col; c4.z = col; c4.w = col;
            uint4* r4 = (uint4*)(fb + base);
            if (su[ST_USE_DEPTH]) {
                uint4 d4; d4.x = dep; d4.y = dep; d4.z = dep; d4.w = dep;
                uint4* dr4 = (uint4*)(depth + base);
                for (int x = (int)threadIdx.x; x < n4; x += (int)blockDim.x) {
                    r4[x] = c4; dr4[x] = d4;
                }
            } else {
                for (int x = (int)threadIdx.x; x < n4; x += (int)blockDim.x)
                    r4[x] = c4;
            }
        } else if (su[ST_USE_DEPTH]) {
            for (int x = (int)threadIdx.x; x < width; x += (int)blockDim.x) {
                fb[base + x] = col;
                depth[base + x] = dep;
            }
        } else {
            for (int x = (int)threadIdx.x; x < width; x += (int)blockDim.x)
                fb[base + x] = col;
        }
        return;
    }

    int tri_first = (int)su[U_TRI_FIRST];
    int tri_count = (int)su[U_TRI_COUNT];
    int col_alpha = (int)su[U_COL_ALPHA];
    float wx = sf[U_VP_W], wy = sf[U_VP_H];
    int fstride = (int)su[U_FB_STRIDE];
    uint32_t blend = su[U_BLEND];
    uint32_t depth_write = su[U_DEPTH_WRITE];
    uint32_t cull = su[U_CULL];
    int tw = (int)su[U_TEX_W], th = (int)su[U_TEX_H];
    int scx = (int)su[U_SCISSOR], scy = (int)su[U_SCISSOR + 1];
    int scw = (int)su[U_SCISSOR + 2], sch = (int)su[U_SCISSOR + 3];
    int use_depth = (int)su[ST_USE_DEPTH];
    int split = (int)su[8];
    if (split <= 0) split = 1;
    int early_depth = (int)su[9];

    __shared__ float sv[8 * 3 * VSZ];
    if (mode == MODE_TEXCOL && su[7] == 0u) {
        int tsplit = split > 0 ? split : 1;
        int tjob = (int)blockIdx.x;
        int ti = tjob / tsplit;
        int tsub = tjob - ti * tsplit;
        if (ti >= tri_count)
            return;
        int tri = ti + tri_first;
        if (ltid < 3u) {
            int k = (int)ltid;
            int v = tri * 3 + k;
            const float* a = pos + v * 10;
            float out[4];
            project(sf + U_MVP, a[0], a[1], a[2], wx, wy, out);
            float* d = sv + k * VSZ;
            d[0]=out[0]; d[1]=out[1]; d[2]=out[2]; d[3]=out[3];
            d[4]=a[3]; d[5]=a[4]; d[6]=a[5]; d[7]=a[6]; d[8]=a[7]; d[9]=a[8];
        }
        __syncthreads();
        float s0x=sv[0], s0y=sv[1], s0z=sv[2], iw0=sv[3];
        float s1x=sv[VSZ], s1y=sv[VSZ+1], s1z=sv[VSZ+2], iw1=sv[VSZ+3];
        float s2x=sv[2*VSZ], s2y=sv[2*VSZ+1], s2z=sv[2*VSZ+2], iw2=sv[2*VSZ+3];
        float a0_4=sv[4], a0_5=sv[5], a0_6=sv[6], a0_7=sv[7], a0_8=sv[8], a0_9=sv[9];
        float a1_4=sv[VSZ+4], a1_5=sv[VSZ+5], a1_6=sv[VSZ+6], a1_7=sv[VSZ+7], a1_8=sv[VSZ+8], a1_9=sv[VSZ+9];
        float a2_4=sv[2*VSZ+4], a2_5=sv[2*VSZ+5], a2_6=sv[2*VSZ+6], a2_7=sv[2*VSZ+7], a2_8=sv[2*VSZ+8], a2_9=sv[2*VSZ+9];
        int ok = (iw0 > 0.0f && iw1 > 0.0f && iw2 > 0.0f);
        float A0=0,A1=0,A2=0,B0=0,B1=0,B2=0,C0=0,C1=0,C2=0;
        float sgn=1.0f;
        int minx=1,miny=1,maxx=0,maxy=0;
        if (ok) {
            float area = (s0x - s1x) * (s2y - s1y) - (s0y - s1y) * (s2x - s1x);
            if (area == 0.0f) ok = 0;
            if (ok) {
                minx = (int)floorf(fmin2(s0x, fmin2(s1x, s2x)));
                maxx = (int)ceilf(fmax2(s0x, fmax2(s1x, s2x)));
                miny = (int)floorf(fmin2(s0y, fmin2(s1y, s2y)));
                maxy = (int)ceilf(fmax2(s0y, fmax2(s1y, s2y)));
                if (minx < 0) minx = 0;
                if (miny < 0) miny = 0;
                if (maxx > width - 1) maxx = width - 1;
                if (maxy > height - 1) maxy = height - 1;
                if (scw > 0 && sch > 0) {
                    if (minx < scx) minx = scx;
                    if (miny < scy) miny = scy;
                    if (maxx > scx + scw - 1) maxx = scx + scw - 1;
                    if (maxy > scy + sch - 1) maxy = scy + sch - 1;
                }
                if (minx > maxx || miny > maxy) ok = 0;
                if (ok && tsplit > 1) {
                    int rows = maxy - miny + 1;
                    int nsub = (rows + 31) / 32;
                    if (nsub < 1) nsub = 1;
                    if (nsub > tsplit) nsub = tsplit;
                    if (tsub >= nsub) ok = 0;
                    else {
                        int bh = (rows + nsub - 1) / nsub;
                        int y0 = miny + tsub * bh;
                        int y1 = y0 + bh - 1;
                        if (y0 > maxy) ok = 0;
                        else { if (y1 > maxy) y1 = maxy; miny = y0; maxy = y1; }
                    }
                }
            }
            if (ok) {
                A0 = s2y - s1y; B0 = s2x - s1x; C0 = B0 * s1y - A0 * s1x;
                A1 = s0y - s2y; B1 = s0x - s2x; C1 = B1 * s2y - A1 * s2x;
                A2 = s1y - s0y; B2 = s1x - s0x; C2 = B2 * s0y - A2 * s0x;
                sgn = (area < 0.0f) ? -1.0f : 1.0f;
            }
        }
        if (!ok)
            return;
        int lx = (int)(ltid & 15u), ly = (int)(ltid >> 4);
        for (int py = miny + ly; py <= maxy; py += 16) {
            float fy = (float)py + 0.5f;
            int px0 = minx + lx;
            float fx0 = (float)px0 + 0.5f;
            float e0 = A0 * fx0 - B0 * fy + C0;
            float e1 = A1 * fx0 - B1 * fy + C1;
            float e2 = A2 * fx0 - B2 * fy + C2;
            for (int px = px0; px <= maxx; px += 16) {
                if (!(e0 * sgn < 0.0f || e1 * sgn < 0.0f || e2 * sgn < 0.0f)) {
                    float w0 = e0 * iw0, w1 = e1 * iw1, w2 = e2 * iw2;
                    float den = w0 + w1 + w2;
                    if (den * sgn > 0.0f) {
                        float rw = 1.0f / den;
                        float k0 = w0 * rw, k1 = w1 * rw, k2 = w2 * rw;
                        float u = k0 * a0_4 + k1 * a1_4 + k2 * a2_4;
                        float v = k0 * a0_5 + k1 * a1_5 + k2 * a2_5;
                        float gx = u * (float)tw - 0.5f;
                        float gy = v * (float)th - 0.5f;
                        int ix0 = (int)floorf(gx), iy0 = (int)floorf(gy);
                        float ax = gx - (float)ix0, ay = gy - (float)iy0;
                        int xa = clampi(ix0, 0, tw - 1), xb = clampi(ix0 + 1, 0, tw - 1);
                        int ya = clampi(iy0, 0, th - 1), yb = clampi(iy0 + 1, 0, th - 1);
                        uint32_t q00 = tex[ya * tw + xa], q10 = tex[ya * tw + xb];
                        uint32_t q01 = tex[yb * tw + xa], q11 = tex[yb * tw + xb];
                        const float if255 = 1.0f / 255.0f;
                        float va0=k0*a0_6+k1*a1_6+k2*a2_6;
                        float va1=k0*a0_7+k1*a1_7+k2*a2_7;
                        float va2=k0*a0_8+k1*a1_8+k2*a2_8;
                        float va3=k0*a0_9+k1*a1_9+k2*a2_9;
#define BIL(sh) do { \
                        float t0 = (float)((q00 >> (sh)) & 255u) * if255; \
                        float t1 = (float)((q10 >> (sh)) & 255u) * if255; \
                        float t2 = (float)((q01 >> (sh)) & 255u) * if255; \
                        float t3 = (float)((q11 >> (sh)) & 255u) * if255; \
                        float top = t0 + (t1 - t0) * ax; \
                        float bot = t2 + (t3 - t2) * ax; \
                        sr = (top + (bot - top) * ay); \
                        } while(0)
                        float sr, sg, sb, sa_tex;
                        BIL(16); float srcr = sr * va0;
                        BIL(8);  float srcg = sr * va1;
                        BIL(0);  float srcb = sr * va2;
                        BIL(24); sa_tex = sr; float srca = sa_tex * va3;
#undef BIL
                        float src0=srcr, src1=srcg, src2=srcb;
                        float sa = clamp01(srca);
                        int idx = py * fstride + px;
                        uint32_t dw = fb[idx];
                        for (;;) {
                            float dr = (float)((dw >> 16) & 255u) / 255.0f;
                            float dg = (float)((dw >> 8) & 255u) / 255.0f;
                            float db = (float)(dw & 255u) / 255.0f;
                            float da = (float)((dw >> 24) & 255u) / 255.0f;
                            float orr = src0 * sa + dr * (1.0f - sa);
                            float og = src1 * sa + dg * (1.0f - sa);
                            float ob = src2 * sa + db * (1.0f - sa);
                            uint32_t a8 = (uint32_t)(clamp01(sa + da * (1.0f - sa)) * 255.0f + 0.5f);
                            uint32_t nw = (pack_rgb(orr, og, ob) & 0x00ffffffu) | (a8 << 24);
                            uint32_t old = atomicCAS(&fb[idx], dw, nw);
                            if (old == dw) break;
                            dw = old;
                        }
                    }
                }
                e0 += A0 * 16.0f; e1 += A1 * 16.0f; e2 += A2 * 16.0f;
            }
        }
        return;
    }

    uint32_t lane = ltid & 31u;
    uint32_t warp = ltid >> 5;
    uint32_t wpb = blockDim.x >> 5;
    int jobs = tri_count * split;
    int job = (int)(blockIdx.x * wpb + warp);
    int ti = (job < jobs) ? (job / split) : 0;
    int sub = (job < jobs) ? (job - ti * split) : 0;
    int tri = ti + tri_first;

    if (job < jobs && lane < 3u) {
        int k = (int)lane;
        int v = tri * 3 + k;
        float out[4];
        float rgb[3];
        float* d = sv + (warp * 3 + (uint32_t)k) * VSZ;
        if (mode == MODE_COLOR) {
            const float* p = pos + v * 3;
            project(sf + U_MVP, p[0], p[1], p[2], wx, wy, out);
            const float* c = attr1 + v * (col_alpha ? 4 : 3);
            rgb[0]=c[0]; rgb[1]=c[1]; rgb[2]=c[2];
            d[7] = col_alpha ? c[3] : 1.0f; d[8]=0.0f; d[9]=0.0f;
        } else if (mode == MODE_LIT) {
            const float* p = pos + v * 3;
            const float* n = attr1 + v * 3;
            project(sf + U_MVP, p[0], p[1], p[2], wx, wy, out);
            light_vertex(sf, p, n, rgb);
            d[7] = sf[U_MATERIAL + 3]; d[8]=0.0f; d[9]=0.0f;
        } else if (mode == MODE_TEX) {
            const float* a = pos + v * 6;
            project(sf + U_MVP, a[0], a[1], a[2], wx, wy, out);
            d[4]=a[3]; d[5]=a[4]; d[6]=0.0f; d[7]=0.0f; d[8]=0.0f; d[9]=0.0f;
        } else {
            const float* a = pos + v * 10;
            project(sf + U_MVP, a[0], a[1], a[2], wx, wy, out);
            d[4]=a[3]; d[5]=a[4]; d[6]=a[5]; d[7]=a[6]; d[8]=a[7]; d[9]=a[8];
        }
        d[0]=out[0]; d[1]=out[1]; d[2]=out[2]; d[3]=out[3];
        if (mode == MODE_COLOR || mode == MODE_LIT) { d[4]=rgb[0]; d[5]=rgb[1]; d[6]=rgb[2]; }
    }
    __syncthreads();
    if (job >= jobs)
        return;
    const float* vv = sv + warp * (3 * VSZ);
    float s0x=vv[0], s0y=vv[1], s0z=vv[2], iw0=vv[3];
    float s1x=vv[VSZ], s1y=vv[VSZ+1], s1z=vv[VSZ+2], iw1=vv[VSZ+3];
    float s2x=vv[2*VSZ], s2y=vv[2*VSZ+1], s2z=vv[2*VSZ+2], iw2=vv[2*VSZ+3];
    float a0_4=vv[4], a0_5=vv[5], a0_6=vv[6], a0_7=vv[7], a0_8=vv[8], a0_9=vv[9];
    float a1_4=vv[VSZ+4], a1_5=vv[VSZ+5], a1_6=vv[VSZ+6], a1_7=vv[VSZ+7], a1_8=vv[VSZ+8], a1_9=vv[VSZ+9];
    float a2_4=vv[2*VSZ+4], a2_5=vv[2*VSZ+5], a2_6=vv[2*VSZ+6], a2_7=vv[2*VSZ+7], a2_8=vv[2*VSZ+8], a2_9=vv[2*VSZ+9];

    int ok = (iw0 > 0.0f && iw1 > 0.0f && iw2 > 0.0f);
    float A0=0,A1=0,A2=0,B0=0,B1=0,B2=0,C0=0,C1=0,C2=0;
    float sgn=1.0f;
    int minx=1,miny=1,maxx=0,maxy=0;
    if (ok) {
        float area = (s0x - s1x) * (s2y - s1y) - (s0y - s1y) * (s2x - s1x);
        if (area == 0.0f) ok = 0;
        if (ok && (mode == MODE_COLOR || mode == MODE_LIT)) {
            if (cull == 3u) ok = 0;
            else if (cull == 1u && area >= 0.0f) ok = 0;
            else if (cull == 2u && area <= 0.0f) ok = 0;
        }
        if (ok) {
            minx = (int)floorf(fmin2(s0x, fmin2(s1x, s2x)));
            maxx = (int)ceilf(fmax2(s0x, fmax2(s1x, s2x)));
            miny = (int)floorf(fmin2(s0y, fmin2(s1y, s2y)));
            maxy = (int)ceilf(fmax2(s0y, fmax2(s1y, s2y)));
            if (minx < 0) minx = 0;
            if (miny < 0) miny = 0;
            if (maxx > width - 1) maxx = width - 1;
            if (maxy > height - 1) maxy = height - 1;
            if (mode == MODE_TEXCOL && scw > 0 && sch > 0) {
                if (minx < scx) minx = scx;
                if (miny < scy) miny = scy;
                if (maxx > scx + scw - 1) maxx = scx + scw - 1;
                if (maxy > scy + sch - 1) maxy = scy + sch - 1;
            }
            if (minx > maxx || miny > maxy) ok = 0;
            if (ok && split > 1) {
                int rows = maxy - miny + 1;
                int bh = (rows + split - 1) / split;
                int y0 = miny + sub * bh;
                int y1 = y0 + bh - 1;
                if (y0 > maxy) ok = 0;
                else { if (y1 > maxy) y1 = maxy; miny = y0; maxy = y1; }
            }
            if (ok) {
                A0 = s2y - s1y; B0 = s2x - s1x; C0 = B0 * s1y - A0 * s1x;
                A1 = s0y - s2y; B1 = s0x - s2x; C1 = B1 * s2y - A1 * s2x;
                A2 = s1y - s0y; B2 = s1x - s0x; C2 = B2 * s0y - A2 * s0x;
                sgn = (area < 0.0f) ? -1.0f : 1.0f;
            }
        }
    }
    if (!ok)
        return;
    int lx = (int)(lane & 3u);
    int ly = (int)(lane >> 2);
    for (int py = miny + ly; py <= maxy; py += 8) {
        float fy = (float)py + 0.5f;
        int px0 = minx + lx;
        float e0 = A0 * ((float)px0 + 0.5f) - B0 * fy + C0;
        float e1 = A1 * ((float)px0 + 0.5f) - B1 * fy + C1;
        float e2 = A2 * ((float)px0 + 0.5f) - B2 * fy + C2;
        for (int px = px0; px <= maxx; px += 4) {
            if (!(e0 * sgn < 0.0f || e1 * sgn < 0.0f || e2 * sgn < 0.0f)) {
                float w0 = e0 * iw0, w1 = e1 * iw1, w2 = e2 * iw2;
                float den = w0 + w1 + w2;
                if (den * sgn > 0.0f) {
                    int idx = py * fstride + px;
                    if (mode == MODE_COLOR || mode == MODE_LIT) {
                        float rw = 1.0f / den;
                        float z = (w0 * s0z + w1 * s1z + w2 * s2z) * rw;
                        uint32_t d = (uint32_t)(clamp01(z) * 16777215.0f);
                        int pass = 1;
                        if (use_depth) {
                            if (depth_write != 0u) {
                                if (early_depth && d >= depth[idx]) pass = 0;
                                else {
                                    uint32_t old = atomicMin(&depth[idx], d);
                                    if (d >= old) pass = 0;
                                }
                            } else if (d >= depth[idx]) pass = 0;
                        }
                        if (pass) {
                            float k0 = w0 * rw, k1 = w1 * rw, k2 = w2 * rw;
                            float r = k0 * a0_4 + k1 * a1_4 + k2 * a2_4;
                            float g = k0 * a0_5 + k1 * a1_5 + k2 * a2_5;
                            float b = k0 * a0_6 + k1 * a1_6 + k2 * a2_6;
                            if (blend == 0u) {
                                fb[idx] = pack_rgb(r, g, b);
                            } else {
                                float sa = clamp01(k0 * a0_7 + k1 * a1_7 + k2 * a2_7);
                                float sr = clamp01(r), sg = clamp01(g), sb = clamp01(b);
                                uint32_t dw = fb[idx];
                                for (;;) {
                                    float dr = (float)((dw >> 16) & 255u) / 255.0f;
                                    float dg = (float)((dw >> 8) & 255u) / 255.0f;
                                    float db = (float)(dw & 255u) / 255.0f;
                                    float orr, og, ob;
                                    if (blend == 2u) { orr = dr + sr * sa; og = dg + sg * sa; ob = db + sb * sa; }
                                    else { orr = sr * sa + dr * (1.0f - sa); og = sg * sa + dg * (1.0f - sa); ob = sb * sa + db * (1.0f - sa); }
                                    uint32_t nw = pack_rgb(orr, og, ob);
                                    uint32_t old = atomicCAS(&fb[idx], dw, nw);
                                    if (old == dw) break;
                                    dw = old;
                                }
                            }
                        }
                    } else if (mode == MODE_TEX) {
                        float rw = 1.0f / den;
                        float z = (w0 * s0z + w1 * s1z + w2 * s2z) * rw;
                        uint32_t d = (uint32_t)(clamp01(z) * 16777215.0f);
                        uint32_t old = atomicMin(&depth[idx], d);
                        if (d < old) {
                            float k0 = w0 * rw, k1 = w1 * rw, k2 = w2 * rw;
                            float tu = k0 * a0_4 + k1 * a1_4 + k2 * a2_4;
                            float tv = k0 * a0_5 + k1 * a1_5 + k2 * a2_5;
                            int tx = clampi((int)(tu * (float)tw), 0, tw - 1);
                            int ty = clampi((int)((1.0f - tv) * (float)th), 0, th - 1);
                            fb[idx] = tex[ty * tw + tx];
                        }
                    } else {
                        float rw = 1.0f / den;
                        float k0 = w0 * rw, k1 = w1 * rw, k2 = w2 * rw;
                        float u = k0 * a0_4 + k1 * a1_4 + k2 * a2_4;
                        float v = k0 * a0_5 + k1 * a1_5 + k2 * a2_5;
                        float gx = u * (float)tw - 0.5f;
                        float gy = v * (float)th - 0.5f;
                        int ix0 = (int)floorf(gx), iy0 = (int)floorf(gy);
                        float ax = gx - (float)ix0, ay = gy - (float)iy0;
                        int xa = clampi(ix0, 0, tw - 1), xb = clampi(ix0 + 1, 0, tw - 1);
                        int ya = clampi(iy0, 0, th - 1), yb = clampi(iy0 + 1, 0, th - 1);
                        uint32_t q00 = tex[ya * tw + xa], q10 = tex[ya * tw + xb];
                        uint32_t q01 = tex[yb * tw + xa], q11 = tex[yb * tw + xb];
                        const float if255 = 1.0f / 255.0f;
                        float va0=k0*a0_6+k1*a1_6+k2*a2_6;
                        float va1=k0*a0_7+k1*a1_7+k2*a2_7;
                        float va2=k0*a0_8+k1*a1_8+k2*a2_8;
                        float va3=k0*a0_9+k1*a1_9+k2*a2_9;
#define BILW(sh) do { \
                        float t0 = (float)((q00 >> (sh)) & 255u) * if255; \
                        float t1 = (float)((q10 >> (sh)) & 255u) * if255; \
                        float t2 = (float)((q01 >> (sh)) & 255u) * if255; \
                        float t3 = (float)((q11 >> (sh)) & 255u) * if255; \
                        float top = t0 + (t1 - t0) * ax; \
                        float bot = t2 + (t3 - t2) * ax; \
                        sr = (top + (bot - top) * ay); \
                        } while(0)
                        float sr;
                        BILW(16); float src0 = sr * va0;
                        BILW(8);  float src1 = sr * va1;
                        BILW(0);  float src2 = sr * va2;
                        BILW(24); float srca = sr * va3;
#undef BILW
                        float sa = clamp01(srca);
                        uint32_t dw = fb[idx];
                        for (;;) {
                            float dr = (float)((dw >> 16) & 255u) / 255.0f;
                            float dg = (float)((dw >> 8) & 255u) / 255.0f;
                            float db = (float)(dw & 255u) / 255.0f;
                            float da = (float)((dw >> 24) & 255u) / 255.0f;
                            float orr = src0 * sa + dr * (1.0f - sa);
                            float og = src1 * sa + dg * (1.0f - sa);
                            float ob = src2 * sa + db * (1.0f - sa);
                            uint32_t a8 = (uint32_t)(clamp01(sa + da * (1.0f - sa)) * 255.0f + 0.5f);
                            uint32_t nw = (pack_rgb(orr, og, ob) & 0x00ffffffu) | (a8 << 24);
                            uint32_t old = atomicCAS(&fb[idx], dw, nw);
                            if (old == dw) break;
                            dw = old;
                        }
                    }
                }
            }
            e0 += A0 * 4.0f; e1 += A1 * 4.0f; e2 += A2 * 4.0f;
        }
    }
}
int main(int argc, char** argv) {
    (void)argc; (void)argv;
    const size_t FB_BYTES = 1920u * 1080u * 4u;
    const size_t POS_BYTES = 131072u * 10u * 4u;
    const size_t ATTR_BYTES = 131072u * 4u * 4u;
    const size_t TEX_BYTES = 2048u * 2048u * 4u;
    const size_t STATE_BYTES = 4096u;
    uint32_t* fb = NULL; uint32_t* depth = NULL;
    float* pos = NULL; float* attr1 = NULL;
    uint32_t* tex = NULL; uint32_t* state = NULL;
    musaError_t e;
    e = musaMalloc((void**)&fb, FB_BYTES);
    if (e != 0) return 1;
    e = musaMalloc((void**)&depth, FB_BYTES);
    if (e != 0) return 1;
    e = musaMalloc((void**)&pos, POS_BYTES);
    if (e != 0) return 1;
    e = musaMalloc((void**)&attr1, ATTR_BYTES);
    if (e != 0) return 1;
    e = musaMalloc((void**)&tex, TEX_BYTES);
    if (e != 0) return 1;
    e = musaMalloc((void**)&state, STATE_BYTES);
    if (e != 0) return 1;
    printf("ptrs fb=%p depth=%p pos=%p attr1=%p tex=%p state=%p\n",
           (void*)fb, (void*)depth, (void*)pos, (void*)attr1,
           (void*)tex, (void*)state);
    uint32_t hs[STATE_BYTES / 4u];
    memset(hs, 0, sizeof(hs));
    hs[ST_MODE] = MODE_CLEAR;
    hs[ST_WIDTH] = 640;
    hs[ST_HEIGHT] = 480;
    hs[ST_STRIDE] = 640;
    hs[ST_CLEAR_COLOR] = 0xff112233u;
    hs[ST_CLEAR_DEPTH] = 0xffffffffu;
    hs[ST_USE_DEPTH] = 1;
    musaMemcpy(state, hs, STATE_BYTES, musaMemcpyHostToDevice);
    dim3 grid(480, 1, 1);
    dim3 block(256, 1, 1);
    pgl_m1_kernel<<<grid, block>>>(fb, depth, pos, attr1, tex, state);
    e = musaDeviceSynchronize();
    uint32_t fb0 = 0, depth0 = 0;
    if (e == 0) {
        musaMemcpy(&fb0, fb, sizeof(fb0), musaMemcpyDeviceToHost);
        musaMemcpy(&depth0, depth, sizeof(depth0), musaMemcpyDeviceToHost);
    }
    printf("sync err=%d fb0=%08x depth0=%08x\n", (int)e, fb0, depth0);
    return 0;
}
