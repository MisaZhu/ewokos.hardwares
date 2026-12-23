#include <musa_runtime.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>

static __device__ float clampf(float v, float a, float b) {
    return v < a ? a : (v > b ? b : v);
}

static __device__ void rot_y(float* x, float* y, float* z, float c, float s) {
    float nx = c * (*x) + s * (*z);
    float nz = -s * (*x) + c * (*z);
    *x = nx; *z = nz;
}

static __device__ void rot_x(float* x, float* y, float* z, float c, float s) {
    float ny = c * (*y) - s * (*z);
    float nz = s * (*y) + c * (*z);
    *y = ny; *z = nz;
}

__global__ void cube_render(uint32_t* out, int w, int h, float ang) {
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= w || y >= h) return;
    const float half = 0.75f;
    const float ax = ang * 0.7f;
    const float ay = ang;
    float sx, cx, sy, cy;
    __sincosf(ax, &sx, &cx);
    __sincosf(ay, &sy, &cy);
    const float invh = __frcp_rn((float)h);
    const float u = (2.0f * ((float)x + 0.5f) - (float)w) * invh;
    const float v = ((float)h - 2.0f * ((float)y + 0.5f)) * invh;
    const float tanh_ = 0.41421356f;
    float dx = u * tanh_, dy = v * tanh_, dz = -1.0f;
    /* Ray direction scaling does not change the entry point. */
    float lox = 0.0f, loy = 0.0f, loz = 3.2f;
    float ldx = dx, ldy = dy, ldz = dz;
    rot_y(&lox, &loy, &loz, cy, -sy);
    rot_x(&lox, &loy, &loz, cx, -sx);
    rot_y(&ldx, &ldy, &ldz, cy, -sy);
    rot_x(&ldx, &ldy, &ldz, cx, -sx);

    float tmin = -1e30f, tmax = 1e30f;
    int hit_axis = -1;
    float hit_sign = 0.0f;
    int miss = 0;
    /* x */
    if (fabsf(ldx) < 1e-8f) {
        if (lox < -half || lox > half) miss = 1;
    } else {
        float inv = __frcp_rn(ldx);
        float t1 = (-half - lox) * inv;
        float t2 = ( half - lox) * inv;
        float sgn = -1.0f;
        if (t1 > t2) { float tt = t1; t1 = t2; t2 = tt; sgn = 1.0f; }
        if (t1 > tmin) { tmin = t1; hit_axis = 0; hit_sign = sgn; }
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) miss = 1;
    }
    /* y */
    if (!miss) {
        if (fabsf(ldy) < 1e-8f) {
            if (loy < -half || loy > half) miss = 1;
        } else {
            float inv = __frcp_rn(ldy);
            float t1 = (-half - loy) * inv;
            float t2 = ( half - loy) * inv;
            float sgn = -1.0f;
            if (t1 > t2) { float tt = t1; t1 = t2; t2 = tt; sgn = 1.0f; }
            if (t1 > tmin) { tmin = t1; hit_axis = 1; hit_sign = sgn; }
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) miss = 1;
        }
    }
    /* z */
    if (!miss) {
        if (fabsf(ldz) < 1e-8f) {
            if (loz < -half || loz > half) miss = 1;
        } else {
            float inv = __frcp_rn(ldz);
            float t1 = (-half - loz) * inv;
            float t2 = ( half - loz) * inv;
            float sgn = -1.0f;
            if (t1 > t2) { float tt = t1; t1 = t2; t2 = tt; sgn = 1.0f; }
            if (t1 > tmin) { tmin = t1; hit_axis = 2; hit_sign = sgn; }
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) miss = 1;
        }
    }
    if (tmin < 0.0f) miss = 1;

    uint32_t pixel;
    if (!miss && hit_axis >= 0) {
        float br, bg, bb, nx, ny, nz, e;
        if (hit_axis == 0) {
            float hy = loy + ldy * tmin;
            float hz = loz + ldz * tmin;
            e = fmaxf(fabsf(hy), fabsf(hz));
            if (hit_sign > 0) { br = 0.90f; bg = 0.10f; bb = 0.10f; }
            else { br = 0.95f; bg = 0.50f; bb = 0.10f; }
            nx = cy * hit_sign; ny = 0.0f; nz = -sy * hit_sign;
        } else if (hit_axis == 1) {
            float hx = lox + ldx * tmin;
            float hz = loz + ldz * tmin;
            e = fmaxf(fabsf(hx), fabsf(hz));
            if (hit_sign > 0) { br = 0.15f; bg = 0.85f; bb = 0.20f; }
            else { br = 0.95f; bg = 0.90f; bb = 0.15f; }
            nx = sy * sx * hit_sign; ny = cx * hit_sign; nz = cy * sx * hit_sign;
        } else {
            float hx = lox + ldx * tmin;
            float hy = loy + ldy * tmin;
            e = fmaxf(fabsf(hx), fabsf(hy));
            if (hit_sign > 0) { br = 0.15f; bg = 0.40f; bb = 0.95f; }
            else { br = 0.60f; bg = 0.20f; bb = 0.90f; }
            nx = sy * cx * hit_sign; ny = -sx * hit_sign; nz = cy * cx * hit_sign;
        }
        const float lx = 0.2506273f, ly = 0.3508782f, lz = 0.9022589f;
        float diff = nx*lx + ny*ly + nz*lz;
        if (diff < 0.0f) diff = 0.0f;
        float shade = 0.40f + 0.60f * diff;
        if (e > half * 0.94f) shade *= 0.85f;
        float r = clampf(br * shade, 0.0f, 1.0f);
        float g = clampf(bg * shade, 0.0f, 1.0f);
        float b = clampf(bb * shade, 0.0f, 1.0f);
        pixel = 0xff000000u | ((uint32_t)(r * 255.0f) << 16) |
                ((uint32_t)(g * 255.0f) << 8) | (uint32_t)(b * 255.0f);
    } else {
        const float t = (float)y * invh;
        const float r = 0.04f + 0.05f * t;
        const float g = 0.06f + 0.07f * t;
        const float b = 0.12f + 0.12f * t;
        pixel = 0xff000000u | ((uint32_t)(r * 255.0f) << 16) |
                ((uint32_t)(g * 255.0f) << 8) | (uint32_t)(b * 255.0f);
    }
    out[y * w + x] = pixel;
}

int main(void) {
    const int W = 640, H = 480;
    uint32_t* d_out = NULL;
    musaError_t e = musaMalloc((void**)&d_out, (size_t)W * H * 4);
    printf("malloc err=%d d_out=%p\n", (int)e, (void*)d_out);
    if (e != 0) return 1;
    float ang = 0.7f;
    dim3 block(16, 16, 1);
    dim3 grid((W + 15) / 16, (H + 15) / 16, 1);
    cube_render<<<grid, block>>>(d_out, W, H, ang);
    e = musaDeviceSynchronize();
    printf("sync err=%d\n", (int)e);
    uint32_t* h_out = (uint32_t*)malloc((size_t)W * H * 4);
    e = musaMemcpy(h_out, d_out, (size_t)W * H * 4, musaMemcpyDeviceToHost);
    printf("copy err=%d\n", (int)e);
    uint64_t sum = 0;
    int nonbg = 0;
    for (int i = 0; i < W * H; i++) {
        uint32_t p = h_out[i];
        sum += p;
        uint32_t r = (p >> 16) & 255, g = (p >> 8) & 255, b = p & 255;
        if (r + g + b > 160) nonbg++;
    }
    printf("sum=%llx nonbg=%d c0=%08x c1=%08x\n",
           (unsigned long long)sum, nonbg, h_out[0], h_out[W * H / 2 + W / 2]);
    FILE* f = fopen("/tmp/cube_out.ppm", "wb");
    if (f) {
        fprintf(f, "P6\n%d %d\n255\n", W, H);
        for (int i = 0; i < W * H; i++) {
            uint32_t p = h_out[i];
            unsigned char rgb[3] = { (unsigned char)((p >> 16) & 255), (unsigned char)((p >> 8) & 255), (unsigned char)(p & 255) };
            fwrite(rgb, 1, 3, f);
        }
        fclose(f);
    }
    free(h_out);
    return 0;
}
