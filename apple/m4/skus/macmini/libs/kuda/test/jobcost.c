/*
 * jobcost.c - apple/m4: marginal per-job dispatch cost inside a batched Work.
 * The llm decode path is launch-overhead dominated (88+ jobs/token); this
 * probe times N back-to-back trivial vec_add launches followed by ONE sync,
 * so the slope of wall time vs N is the per-job chain cost the firmware
 * pays, separated from the single-submit round trip (intercept) and from
 * real compute (large-n sweep).  N crossing M4_KLLM_BATCH_MAX (195) also
 * exposes the per-Work submit cost.
 *
 * Build: make -C hardwares/apple/m4/system/libs/kuda ARCH=aarch64 HW=m4 jobcost
 * Run on board: /bin/kuda_jobcost [image]
 */
#include <kuda.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CHECK(call) do { \
        CUresult rc_ = (call); \
        if (rc_ != KUDA_SUCCESS) { \
                const char *s_ = NULL; \
                kuGetErrorString(rc_, &s_); \
                printf("%s:%d: %s (%d)\n", __FILE__, __LINE__, \
                       s_ ? s_ : "KUDA error", rc_); \
                return 1; \
        } \
} while (0)

static double now_ms(void)
{
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec * 1e-6;
}

/* batched marginal cost of a REAL kernel at decode shape: N back-to-back
   launches inside one Work + one sync; slope ~ GPU time + chain cost */
static int ksweep(const char *name, CUfunction fn, int grid, int block,
                  void **args, int N)
{
        for (int i = 0; i < 4; i++)
                CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1,
                                     0, NULL, args, NULL));
        CHECK(kuCtxSynchronize());
        double best = 1e30;
        for (int rep = 0; rep < 3; rep++) {
                double t0 = now_ms();
                for (int i = 0; i < N; i++)
                        CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1,
                                             0, NULL, args, NULL));
                CHECK(kuCtxSynchronize());
                double dt = now_ms() - t0;
                if (dt < best)
                        best = dt;
        }
        printf("kcost %-22s N=%d: %.3f ms, %.1f us/launch\n",
               name, N, best, best * 1e3 / N);
        return 0;
}

/* ksweep twin that also reports weight GB/s: bytes is the per-launch
   weight traffic, so the batched slope converts directly to bandwidth */
static int ksweep_bw(const char *name, CUfunction fn, int grid, int block,
                     void **args, int N, double bytes)
{
        for (int i = 0; i < 4; i++)
                CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1,
                                     0, NULL, args, NULL));
        CHECK(kuCtxSynchronize());
        double best = 1e30;
        for (int rep = 0; rep < 3; rep++) {
                double t0 = now_ms();
                for (int i = 0; i < N; i++)
                        CHECK(kuLaunchKernel(fn, grid, 1, 1, block, 1, 1,
                                             0, NULL, args, NULL));
                CHECK(kuCtxSynchronize());
                double dt = now_ms() - t0;
                if (dt < best)
                        best = dt;
        }
        printf("kcost %-22s N=%d: %.3f ms, %.1f us/launch, %.1f GB/s weights\n",
               name, N, best, best * 1e3 / N,
               bytes * N / (best * 1e-3) / 1e9);
        return 0;
}

static CUfunction getf(CUmodule mod, const char *name)
{
        CUfunction f = NULL;
        if (kuModuleGetFunction(&f, mod, name) != KUDA_SUCCESS) {
                printf("kcost %-22s: absent in image, skipped\n", name);
                return NULL;
        }
        return f;
}

/* mixed-shader stream: cycle K different kernels back-to-back in one Work.
   Identical-launch ksweep may hide per-shader switch cost that the real
   decode stream (12+ distinct shaders per token) pays on every job. */
typedef struct {
        CUfunction fn;
        int grid, block;
        void **args;
} kjob;

static int ksweep_rot(const char *name, const kjob *jobs, int K, int N)
{
        for (int i = 0; i < 4; i++)
                CHECK(kuLaunchKernel(jobs[i % K].fn, jobs[i % K].grid, 1, 1,
                                     jobs[i % K].block, 1, 1, 0, NULL,
                                     jobs[i % K].args, NULL));
        CHECK(kuCtxSynchronize());
        double best = 1e30;
        for (int rep = 0; rep < 3; rep++) {
                double t0 = now_ms();
                for (int i = 0; i < N; i++) {
                        const kjob *j = &jobs[i % K];
                        CHECK(kuLaunchKernel(j->fn, j->grid, 1, 1,
                                             j->block, 1, 1, 0, NULL,
                                             j->args, NULL));
                }
                CHECK(kuCtxSynchronize());
                double dt = now_ms() - t0;
                if (dt < best)
                        best = dt;
        }
        printf("kcost %-22s N=%d K=%d: %.3f ms, %.1f us/launch\n",
               name, N, K, best, best * 1e3 / N);
        return 0;
}

/* run a subset of the replay job list (keep[j] != 0) for 16 tokens, one
   sync per batch; reports us/token so category cost can be bisected */
static int ksweep_subset(const char *name, const kjob *jobs, const int *keep,
                         int nj)
{
        int nkeep = 0;
        for (int j = 0; j < nj; j++)
                if (keep[j])
                        nkeep++;
        for (int i = 0; i < 4; i++)
                for (int j = 0; j < nj; j++)
                        if (keep[j])
                                CHECK(kuLaunchKernel(jobs[j].fn,
                                        jobs[j].grid, 1, 1, jobs[j].block,
                                        1, 1, 0, NULL, jobs[j].args, NULL));
        CHECK(kuCtxSynchronize());
        double best = 1e30;
        for (int rep = 0; rep < 3; rep++) {
                double t0 = now_ms();
                for (int t = 0; t < 16; t++)
                        for (int j = 0; j < nj; j++)
                                if (keep[j])
                                        CHECK(kuLaunchKernel(jobs[j].fn,
                                                jobs[j].grid, 1, 1,
                                                jobs[j].block, 1, 1, 0, NULL,
                                                jobs[j].args, NULL));
                CHECK(kuCtxSynchronize());
                double dt = now_ms() - t0;
                if (dt < best)
                        best = dt;
        }
        printf("kcost %-22s %2d jobs: %.3f ms, %.1f us/token\n",
               name, nkeep, best, best * 1e3 / 16);
        return 0;
}

/* alloc + upload a device buffer; as_float fills clean small floats,
   otherwise a fixed byte pattern (finite fp16 fields in quant blocks) */
static CUdeviceptr dbuf(size_t bytes, int as_float)
{
        CUdeviceptr d = 0;
        if (kuMemAlloc(&d, bytes) != KUDA_SUCCESS)
                return 0;
        uint8_t *h = malloc(bytes);
        if (!h)
                return 0;
        if (as_float) {
                float *f = (float *)h;
                for (size_t i = 0; i < bytes / 4; i++)
                        f[i] = 0.01f * (float)((i % 97) + 1);
        } else {
                memset(h, 0x11, bytes);
        }
        if (kuMemcpyHtoD(d, h, bytes) != KUDA_SUCCESS)
                d = 0;
        free(h);
        return d;
}

static int sweep(CUfunction fn, CUdeviceptr da, CUdeviceptr db,
                 CUdeviceptr dc, int n, const int *counts, int nc, int sync_each)
{
        void *args[] = { &da, &db, &dc, &n };
        int grid = (n + 255) / 256;
        /* warmup: registration + first-dispatch caches */
        for (int i = 0; i < 4; i++)
                CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1,
                                     0, NULL, args, NULL));
        CHECK(kuCtxSynchronize());
        for (int c = 0; c < nc; c++) {
                int N = counts[c];
                double best = 1e30;
                for (int rep = 0; rep < 3; rep++) {
                        double t0 = now_ms();
                        for (int i = 0; i < N; i++) {
                                CHECK(kuLaunchKernel(fn, grid, 1, 1, 256, 1, 1,
                                                     0, NULL, args, NULL));
                                if (sync_each)
                                        CHECK(kuCtxSynchronize());
                        }
                        if (!sync_each)
                                CHECK(kuCtxSynchronize());
                        double dt = now_ms() - t0;
                        if (dt < best)
                                best = dt;
                }
                printf("jobcost n=%d N=%d%s: %.3f ms total, %.1f us/job\n",
                       n, N, sync_each ? " sync-each" : "", best,
                       best * 1e3 / N);
        }
        return 0;
}

int main(int argc, char **argv)
{
        const char *image = argc > 1 ? argv[1] : "/lib/kuda/ops.m4";
        setvbuf(stdout, NULL, _IONBF, 0);
        CHECK(kuInit(0));
        int count = 0;
        CHECK(kuDeviceGetCount(&count));
        if (count != 1) {
                printf("kuda: device count %d != 1\n", count);
                return 1;
        }
        CUdevice dev;
        CUcontext ctx;
        char name[128];
        CHECK(kuDeviceGet(&dev, 0));
        CHECK(kuDeviceGetName(name, sizeof(name), dev));
        CHECK(kuCtxCreate(&ctx, 0, dev));
        printf("device: %s\n", name);
        /* wake-latency probe: agx_dispatch_kllm's retire-wait polls with
           usleep(1); if the kernel wakes sleepers at timer-tick granularity
           every sync pays a full tick.  Measure usleep(1)'s real cost. */
        {
                double t0 = now_ms();
                for (int i = 0; i < 64; i++)
                        usleep(1);
                double dt = now_ms() - t0;
                printf("jobcost usleep(1) x64: %.3f ms total, %.1f us/call\n",
                       dt, dt * 1e3 / 64);
        }
        CUmodule mod;
        CHECK(kuModuleLoad(&mod, image));
        CUfunction fn;
        CHECK(kuModuleGetFunction(&fn, mod, "vec_add"));
        static const int counts[] = { 1, 8, 32, 64, 128, 195, 390, 780 };
        int nc = (int)(sizeof(counts) / sizeof(counts[0]));
        /* trivial job: 256 elements, one workgroup -- pure dispatch cost */
        int n = 256;
        size_t bytes = (size_t)n * sizeof(float);
        CUdeviceptr da, db, dc;
        CHECK(kuMemAlloc(&da, bytes));
        CHECK(kuMemAlloc(&db, bytes));
        CHECK(kuMemAlloc(&dc, bytes));
        float *h = malloc(bytes);
        if (!h)
                return 1;
        for (int i = 0; i < n; i++)
                h[i] = (float)i;
        CHECK(kuMemcpyHtoD(da, h, bytes));
        CHECK(kuMemcpyHtoD(db, h, bytes));
        if (sweep(fn, da, db, dc, n, counts, nc, 0))
                return 1;
        if (sweep(fn, da, db, dc, n, counts, nc, 1))
                return 1;
        kuMemFree(da); kuMemFree(db); kuMemFree(dc);
        /* compute-heavy job: 1M elements -- slope now carries streaming time,
           intercept stays the submit round trip */
        n = 1048576;
        bytes = (size_t)n * sizeof(float);
        CHECK(kuMemAlloc(&da, bytes));
        CHECK(kuMemAlloc(&db, bytes));
        CHECK(kuMemAlloc(&dc, bytes));
        free(h);
        h = malloc(bytes);
        if (!h)
                return 1;
        for (int i = 0; i < n; i++)
                h[i] = (float)i * 0.25f;
        CHECK(kuMemcpyHtoD(da, h, bytes));
        CHECK(kuMemcpyHtoD(db, h, bytes));
        static const int big_counts[] = { 1, 8, 32, 64 };
        if (sweep(fn, da, db, dc, n, big_counts, 4, 0))
                return 1;
        free(h);
        kuMemFree(da); kuMemFree(db); kuMemFree(dc);
        /* real decode-shape kernels (toy: E=1024, heads 16/4 hd 64,
           plen 128, vocab 4096, split S=8): batched marginal cost */
        {
                int nr = 1024, kk = 1024, ss = 4;
                int ng = 4096, sg = 4; /* gate/up/head: nr=FF=vocab=4096 */
                int kd = 2816, sd = 8; /* down-proj shape: nb=11, S=8 */
                int kd2 = 4096, sd2 = 8, sd264 = 16; /* small.gguf FF=4096 */
                int heads = 16, kvh = 4, hd = 64, plen = 128;
                int rows = 1, C = 32, nv = 4096, n1 = 1024;
                float eps = 1e-5f, scale = 0.125f;
                CUdeviceptr W4 = dbuf((size_t)nr * (kk / 256) * 144, 0);
                CUdeviceptr W4d = dbuf((size_t)nr * (kd / 256) * 144, 0);
                CUdeviceptr W4d2 = dbuf((size_t)nr * (kd2 / 256) * 144, 0);
                CUdeviceptr W4g = dbuf((size_t)ng * (kk / 256) * 144, 0);
                CUdeviceptr W4g2 = dbuf((size_t)ng * (kk / 256) * 144, 0);
                CUdeviceptr W4g3 = dbuf((size_t)ng * (kk / 256) * 144, 0);
                CUdeviceptr W4g4 = dbuf((size_t)ng * (kk / 256) * 144, 0);
                CUdeviceptr W6g = dbuf((size_t)ng * (kk / 256) * 212, 0);
                CUdeviceptr partg = dbuf((size_t)ng * sg * 4, 1);
                CUdeviceptr xd2 = dbuf((size_t)kd2 * 4, 1);
                CUdeviceptr partd2 = dbuf((size_t)nr * sd2 * 4, 1);
                CUdeviceptr xd = dbuf((size_t)kd * 4, 1);
                CUdeviceptr W6 = dbuf((size_t)nr * (kk / 256) * 212, 0);
                CUdeviceptr x = dbuf((size_t)kk * 4, 1);
                CUdeviceptr part = dbuf((size_t)nr * ss * 4, 1);
                CUdeviceptr partd = dbuf((size_t)nr * sd * 4, 1);
                CUdeviceptr part64 = dbuf((size_t)nr * 16 * 4, 1);
                CUdeviceptr partd64 = dbuf((size_t)nr * 11 * 4, 1);
                CUdeviceptr y = dbuf((size_t)nr * 4, 1);
                CUdeviceptr gam = dbuf((size_t)kk * 4, 1);
                CUdeviceptr inv = dbuf(4, 1);
                CUdeviceptr q = dbuf((size_t)heads * hd * 4, 1);
                CUdeviceptr Kc = dbuf((size_t)plen * kvh * hd * 4, 1);
                CUdeviceptr Vc = dbuf((size_t)plen * kvh * hd * 4, 1);
                CUdeviceptr sc = dbuf((size_t)heads * plen * 4, 1);
                CUdeviceptr ao = dbuf((size_t)heads * hd * 4, 1);
                CUdeviceptr ax = dbuf((size_t)nv * 4, 1);
                CUdeviceptr ap = dbuf(2 * 1024 * 4, 1);
                if (!W4 || !W4d || !xd || !W6 || !x || !part || !partd ||
                    !W4d2 || !xd2 || !partd2 || !W4g || !W6g || !partg ||
                    !W4g2 || !W4g3 || !W4g4 ||
                    !part64 || !partd64 ||
                    !y || !gam || !inv ||
                    !q || !Kc || !Vc || !sc || !ao || !ax || !ap) {
                        printf("jobcost: decode-shape alloc failed\n");
                        return 1;
                }
                CUfunction f;
                f = getf(mod, "q4k_gemv_sk");
                if (f) {
                        void *p[6] = { &W4, &x, &part, &nr, &kk, &ss };
                        if (ksweep("q4k_gemv_sk", f,
                                   (nr * ss + 255) / 256, 256, p, 128))
                                return 1;
                        void *pd[6] = { &W4d, &xd, &partd, &nr, &kd, &sd };
                        if (ksweep("q4k_gemv_sk down", f,
                                   (nr * sd + 255) / 256, 256, pd, 128))
                                return 1;
                        void *pd2[6] = { &W4d2, &xd2, &partd2, &nr, &kd2, &sd2 };
                        if (ksweep("q4k_gemv_sk down4096", f,
                                   (nr * sd2 + 255) / 256, 256, pd2, 128))
                                return 1;
                        void *pg[6] = { &W4g, &x, &partg, &ng, &kk, &sg };
                        if (ksweep("q4k_gemv_sk gate4096", f,
                                   (ng * sg + 255) / 256, 256, pg, 128))
                                return 1;
                }
                f = getf(mod, "q6k_gemv_sk");
                if (f) {
                        void *p[6] = { &W6, &x, &part, &nr, &kk, &ss };
                        if (ksweep("q6k_gemv_sk", f,
                                   (nr * ss + 255) / 256, 256, p, 128))
                                return 1;
                        void *pg[6] = { &W6g, &x, &partg, &ng, &kk, &sg };
                        if (ksweep("q6k_gemv_sk up4096", f,
                                   (ng * sg + 255) / 256, 256, pg, 128))
                                return 1;
                }
                f = getf(mod, "q4k_gemv_sk64");
                if (f) {
                        int s64 = 16, sd64 = 11;
                        void *p[6] = { &W4, &x, &part64, &nr, &kk, &s64 };
                        if (ksweep("q4k_gemv_sk64", f,
                                   (nr * s64 + 255) / 256, 256, p, 128))
                                return 1;
                        void *pd[6] = { &W4d, &xd, &partd64, &nr, &kd, &sd64 };
                        if (ksweep("q4k_gemv_sk64 down", f,
                                   (nr * sd64 + 255) / 256, 256, pd, 128))
                                return 1;
                        void *pd2[6] = { &W4d2, &xd2, &part64, &nr, &kd2, &sd264 };
                        if (ksweep("q4k_gemv_sk64 down4096", f,
                                   (nr * sd264 + 255) / 256, 256, pd2, 128))
                                return 1;
                }
                f = getf(mod, "q6k_gemv_sk64");
                if (f) {
                        int s64 = 16;
                        void *p[6] = { &W6, &x, &part64, &nr, &kk, &s64 };
                        if (ksweep("q6k_gemv_sk64", f,
                                   (nr * s64 + 255) / 256, 256, p, 128))
                                return 1;
                }
                f = getf(mod, "gemv_sk_red");
                if (f) {
                        void *p[4] = { &part, &y, &nr, &ss };
                        if (ksweep("gemv_sk_red", f,
                                   (nr + 255) / 256, 256, p, 128))
                                return 1;
                }
                f = getf(mod, "rmsnorm_ss");
                if (f) {
                        void *p[5] = { &x, &part, &rows, &kk, &C };
                        if (ksweep("rmsnorm_ss", f, 1, 128, p, 128))
                                return 1;
                }
                f = getf(mod, "rmsnorm_inv");
                if (f) {
                        void *p[6] = { &part, &inv, &rows, &kk, &C, &eps };
                        if (ksweep("rmsnorm_inv", f, 1, 64, p, 128))
                                return 1;
                }
                f = getf(mod, "rmsnorm_apply");
                if (f) {
                        void *p[6] = { &x, &gam, &inv, &y, &rows, &kk };
                        if (ksweep("rmsnorm_apply", f,
                                   (rows * kk + 255) / 256, 256, p, 128))
                                return 1;
                }
                f = getf(mod, "attention_gqa_scores");
                if (f) {
                        void *p[8] = { &q, &Kc, &sc, &heads, &kvh,
                                       &hd, &plen, &scale };
                        if (ksweep("attention_gqa_scores", f,
                                   (heads * plen + 255) / 256, 256, p, 128))
                                return 1;
                }
                f = getf(mod, "attention_gqa_softmax");
                if (f) {
                        void *p[3] = { &sc, &heads, &plen };
                        if (ksweep("attention_gqa_softmax", f, 1, 64, p, 128))
                                return 1;
                }
                f = getf(mod, "attention_gqa_out");
                if (f) {
                        void *p[7] = { &sc, &Vc, &ao, &heads, &kvh,
                                       &hd, &plen };
                        if (ksweep("attention_gqa_out", f,
                                   (heads * hd + 255) / 256, 256, p, 128))
                                return 1;
                }
                f = getf(mod, "argmax_f32_parts");
                if (f) {
                        void *p[3] = { &ax, &nv, &ap };
                        if (ksweep("argmax_f32_parts", f, 1, 1024, p, 128))
                                return 1;
                }
                {
                        void *p[4] = { &x, &y, &ao, &n1 };
                        if (ksweep("vec_add n=1024 ctl", fn, 4, 256, p, 128))
                                return 1;
                }
                /* Phase-1 wide-load gate: q4k_gemv_sk_w vs q4k_gemv_sk at the
                   EXACT Llama-3.2-1B Q4_K_M decode shapes (E=2048 FF=8192 kv
                   rows=512; nb=8/32 so llm.c's S rule gives S=8 for every
                   shape, n=nr*S).  ABBA order per shape so drift cannot fake
                   a winner.  Runs before the big-buffer wall block so the
                   gate numbers survive even if that block wedges. */
                {
                        CUfunction fw = getf(mod, "q4k_gemv_sk_w");
                        CUfunction fb = getf(mod, "q4k_gemv_sk");
                        if (fw && fb) {
                                const struct { const char *nm; int nr, kk; } shp[] = {
                                        { "q/o 2048x2048", 2048, 2048 },
                                        { "k/v 512x2048", 512, 2048 },
                                        { "gate/up 8192x2048", 8192, 2048 },
                                        { "down 2048x8192", 2048, 8192 },
                                };
                                int S = 8;
                                for (int s = 0; s < 4; s++) {
                                        int nr = shp[s].nr, kk = shp[s].kk;
                                        double wb = (double)nr * (kk / 256) * 144;
                                        CUdeviceptr W = dbuf((size_t)wb, 0);
                                        CUdeviceptr x = dbuf((size_t)kk * 4, 1);
                                        CUdeviceptr part = dbuf((size_t)nr * S * 4, 1);
                                        if (!W || !x || !part) {
                                                printf("jobcost: llama-shape alloc failed\n");
                                                return 1;
                                        }
                                        void *p[6] = { &W, &x, &part, &nr, &kk, &S };
                                        int grid = (nr * S + 255) / 256;
                                        char nm[64];
                                        snprintf(nm, sizeof(nm), "sk   %s", shp[s].nm);
                                        if (ksweep_bw(nm, fb, grid, 256, p, 128, wb))
                                                return 1;
                                        snprintf(nm, sizeof(nm), "sk_w %s", shp[s].nm);
                                        if (ksweep_bw(nm, fw, grid, 256, p, 128, wb))
                                                return 1;
                                        if (ksweep_bw(nm, fw, grid, 256, p, 128, wb))
                                                return 1;
                                        snprintf(nm, sizeof(nm), "sk   %s", shp[s].nm);
                                        if (ksweep_bw(nm, fb, grid, 256, p, 128, wb))
                                                return 1;
                                        kuMemFree(W); kuMemFree(x); kuMemFree(part);
                                }
                        }
                }
                /* Phase-2 SIMD-reduce gate: q4k_gemv_sk_ws (one 32-lane group
                   per row, S=32, shuffle-xor tree, lane-0 store; no part
                   buffer / reduce launch) vs sk_w at the same exact decode
                   shapes, ABBA.  Weight traffic identical; the lever is the
                   removed part round-trip + reduce launch. */
                {
                        CUfunction fs = getf(mod, "q4k_gemv_sk_ws");
                        CUfunction fw = getf(mod, "q4k_gemv_sk_w");
                        if (fs && fw) {
                                const struct { const char *nm; int nr, kk; } shp[] = {
                                        { "q/o 2048x2048", 2048, 2048 },
                                        { "k/v 512x2048", 512, 2048 },
                                        { "gate/up 8192x2048", 8192, 2048 },
                                        { "down 2048x8192", 2048, 8192 },
                                };
                                int S = 8;
                                for (int s = 0; s < 4; s++) {
                                        int nr = shp[s].nr, kk = shp[s].kk;
                                        double wb = (double)nr * (kk / 256) * 144;
                                        CUdeviceptr W = dbuf((size_t)wb, 0);
                                        CUdeviceptr x = dbuf((size_t)kk * 4, 1);
                                        CUdeviceptr part = dbuf((size_t)nr * S * 4, 1);
                                        CUdeviceptr y = dbuf((size_t)nr * 4, 1);
                                        if (!W || !x || !part || !y) {
                                                printf("jobcost: llama-shape alloc failed\n");
                                                return 1;
                                        }
                                        void *pw[6] = { &W, &x, &part, &nr, &kk, &S };
                                        void *ps[5] = { &W, &x, &y, &nr, &kk };
                                        int gw = (nr * S + 255) / 256;
                                        int gs = (nr * 32 + 255) / 256;
                                        char nm[64];
                                        snprintf(nm, sizeof(nm), "sk_w  %s", shp[s].nm);
                                        if (ksweep_bw(nm, fw, gw, 256, pw, 128, wb))
                                                return 1;
                                        snprintf(nm, sizeof(nm), "sk_ws %s", shp[s].nm);
                                        if (ksweep_bw(nm, fs, gs, 256, ps, 128, wb))
                                                return 1;
                                        if (ksweep_bw(nm, fs, gs, 256, ps, 128, wb))
                                                return 1;
                                        snprintf(nm, sizeof(nm), "sk_w  %s", shp[s].nm);
                                        if (ksweep_bw(nm, fw, gw, 256, pw, 128, wb))
                                                return 1;
                                        kuMemFree(W); kuMemFree(x);
                                        kuMemFree(part); kuMemFree(y);
                                }
                        }
                }
                /* safe-size streaming wall: 1M floats/buffer (4MBx3), the
                   suite-proven grid; valid now_ms timing unlike the suite's
                   quantized perf timer.  Same-run reference for the gate. */
                {
                        int bn = 1024 * 1024;
                        CUdeviceptr ba = dbuf((size_t)bn * 4, 1);
                        CUdeviceptr bb = dbuf((size_t)bn * 4, 1);
                        CUdeviceptr bc = dbuf((size_t)bn * 4, 1);
                        if (ba && bb && bc && fn) {
                                void *p[4] = { &ba, &bb, &bc, &bn };
                                int grid = (bn + 255) / 256;
                                if (ksweep_bw("wall vec_add 4MBx3", fn, grid,
                                              256, p, 32, 3.0 * bn * 4))
                                        return 1;
                        }
                        if (ba) kuMemFree(ba);
                        if (bb) kuMemFree(bb);
                        if (bc) kuMemFree(bc);
                }
                /* streaming bandwidth wall: a large vec_add (read a,b write c)
                   gives the achievable DRAM rate to compare against the ~16
                   GB/s the split-K GEMV reaches on its weight traffic.
                   Opt-in (argv[2]="bw"): the 8MBx3 / 8192-wg launch is the
                   suspect in a mid-run board wedge; keep it out of the
                   default gate run. */
                if (argc > 2 && strcmp(argv[2], "bw") == 0) {
                        int bn = 2 * 1024 * 1024; /* 2M floats = 8 MB/buffer */
                        CUdeviceptr ba = dbuf((size_t)bn * 4, 1);
                        CUdeviceptr bb = dbuf((size_t)bn * 4, 1);
                        CUdeviceptr bc = dbuf((size_t)bn * 4, 1);
                        if (ba && bb && bc && fn) {
                                void *p[4] = { &ba, &bb, &bc, &bn };
                                int grid = (bn + 255) / 256;
                                for (int i = 0; i < 2; i++)
                                        CHECK(kuLaunchKernel(fn, grid, 1, 1,
                                                256, 1, 1, 0, NULL, p, NULL));
                                CHECK(kuCtxSynchronize());
                                double best = 1e30;
                                for (int rep = 0; rep < 3; rep++) {
                                        double t0 = now_ms();
                                        for (int i = 0; i < 8; i++)
                                                CHECK(kuLaunchKernel(fn, grid,
                                                        1, 1, 256, 1, 1, 0,
                                                        NULL, p, NULL));
                                        CHECK(kuCtxSynchronize());
                                        double dt = now_ms() - t0;
                                        if (dt < best) best = dt;
                                }
                                double bytes = 3.0 * bn * 4 * 8;
                                printf("bw vec_add 8MBx3 x8: %.3f ms, %.1f GB/s\n",
                                       best, bytes / (best * 1e-3) / 1e9);
                        }
                }
                /* mixed-shader rotations: does alternating distinct shaders
                   inside one Work cost more than identical back-to-back? */
                {
                        CUfunction f4 = getf(mod, "q4k_gemv_sk");
                        CUfunction f6 = getf(mod, "q6k_gemv_sk");
                        CUfunction fr = getf(mod, "gemv_sk_red");
                        CUfunction fa = getf(mod, "rmsnorm_apply");
                        CUfunction fsm = getf(mod, "attention_gqa_softmax");
                        if (f4 && f6) {
                                void *a4[6] = { &W4, &x, &part, &nr, &kk, &ss };
                                void *a6[6] = { &W6, &x, &part64, &nr, &kk, &ss };
                                kjob pair[2] = {
                                        { f4, (nr * ss + 255) / 256, 256, a4 },
                                        { f6, (nr * ss + 255) / 256, 256, a6 }
                                };
                                if (ksweep_rot("rot q4k+q6k", pair, 2, 128))
                                        return 1;
                                kjob same[2] = { pair[0], pair[0] };
                                if (ksweep_rot("rot q4k+q4k ctl", same, 2, 128))
                                        return 1;
                                if (fr && fa && fsm) {
                                        void *ar[4] = { &part, &y, &nr, &ss };
                                        void *aa[6] = { &x, &gam, &inv, &y,
                                                        &rows, &kk };
                                        void *as[3] = { &sc, &heads, &plen };
                                        void *av[4] = { &x, &y, &ao, &n1 };
                                        kjob mix[6] = {
                                                { f4, (nr*ss+255)/256, 256, a4 },
                                                { f6, (nr*ss+255)/256, 256, a6 },
                                                { fr, (nr+255)/256, 256, ar },
                                                { fa, (rows*kk+255)/256, 256, aa },
                                                { fsm, 1, 64, as },
                                                { fn, 4, 256, av }
                                        };
                                        if (ksweep_rot("rot decode6", mix, 6, 128))
                                                return 1;
                                }
                        }
                        /* cold-weight rotation: same kernel, 4 distinct 2.4MB
                           weight buffers (9.4MB total > L2) -- the real token
                           stream reads ~40MB of distinct weights, ksweep's
                           identical launches may sit L2-hot */
                        if (f4 && W4g2 && W4g3 && W4g4) {
                                void *c1[6] = { &W4g, &x, &partg, &ng, &kk, &sg };
                                void *c2[6] = { &W4g2, &x, &partg, &ng, &kk, &sg };
                                void *c3[6] = { &W4g3, &x, &partg, &ng, &kk, &sg };
                                void *c4[6] = { &W4g4, &x, &partg, &ng, &kk, &sg };
                                kjob cold[4] = {
                                        { f4, (ng * sg + 255) / 256, 256, c1 },
                                        { f4, (ng * sg + 255) / 256, 256, c2 },
                                        { f4, (ng * sg + 255) / 256, 256, c3 },
                                        { f4, (ng * sg + 255) / 256, 256, c4 }
                                };
                                if (ksweep_rot("rot gate4096 cold4", cold, 4, 128))
                                        return 1;
                        }
                        /* dependency chains: ksweep's identical launches are
                           independent -- consecutive kernels may overlap
                           tail/head on the GPU.  Real decode is a strict
                           serial chain; if dependent launches cost more, the
                           kernel-sum underestimate is serialization latency
                           and fusion (fewer kernels) is the attack. */
                        {
                                void *v1[4] = { &x, &y, &ao, &n1 };
                                void *v2[4] = { &ao, &y, &x, &n1 };
                                kjob pp[2] = {
                                        { fn, 4, 256, v1 },
                                        { fn, 4, 256, v2 }
                                };
                                if (ksweep_rot("dep vec_add pingpong", pp, 2, 128))
                                        return 1;
                        }
                        if (f4 && fr) {
                                /* sk reads x, writes part; red reduces part
                                   back into x: true read-after-write chain */
                                void *g1[6] = { &W4, &x, &part, &nr, &kk, &ss };
                                void *r1[4] = { &part, &x, &nr, &ss };
                                kjob chain[2] = {
                                        { f4, (nr * ss + 255) / 256, 256, g1 },
                                        { fr, (nr + 255) / 256, 256, r1 }
                                };
                                if (ksweep_rot("dep gemv sk+red", chain, 2, 128))
                                        return 1;
                        }
                        if (f4 && fr) {
                                /* heavy dependent chain: gate4096 sk writes
                                   partg, red reduces into partg[0..nr), next
                                   sk reads it as x.  If batched identical
                                   launches overlap tail/head, this serial
                                   chain exposes the true per-kernel latency */
                                void *g2[6] = { &W4g, &partg, &part64, &ng, &kk, &sg };
                                void *r2[4] = { &part64, &partg, &ng, &sg };
                                kjob chain[2] = {
                                        { f4, (ng * sg + 255) / 256, 256, g2 },
                                        { fr, (ng + 255) / 256, 256, r2 }
                                };
                                if (ksweep_rot("dep gate4096 chain", chain, 2, 128))
                                        return 1;
                        }
                        /* tiny-kernel dependent chains: the category bisect
                           showed norm/elt jobs cost ~169us each in-sequence
                           vs 5-26us pipelined.  Test grid=1 norms directly. */
                        {
                                CUfunction fra = getf(mod, "rms_add");
                                CUfunction fss = getf(mod, "rmsnorm_ss");
                                CUfunction fiv = getf(mod, "rmsnorm_inv");
                                CUfunction fap = getf(mod, "rmsnorm_apply");
                                CUfunction fsi = getf(mod, "silu_mul");
                                int rows = 1, C = 32;
                                float eps = 1e-5f;
                                if (fra) {
                                        void *r1[7] = { &x, &gam, &y, &y,
                                                        &rows, &kk, &eps };
                                        void *r2[7] = { &y, &gam, &x, &x,
                                                        &rows, &kk, &eps };
                                        kjob pp[2] = {
                                                { fra, 1, 256, r1 },
                                                { fra, 1, 256, r2 }
                                        };
                                        if (ksweep_rot("dep rms_add pingpong",
                                                       pp, 2, 128))
                                                return 1;
                                }
                                if (fss && fiv && fap) {
                                        void *s1[5] = { &x, &part, &rows,
                                                        &kk, &C };
                                        void *i1[6] = { &part, &inv, &rows,
                                                        &kk, &C, &eps };
                                        void *p1[6] = { &x, &gam, &inv, &y,
                                                        &rows, &kk };
                                        void *s2[5] = { &y, &part, &rows,
                                                        &kk, &C };
                                        void *p2[6] = { &y, &gam, &inv, &x,
                                                        &rows, &kk };
                                        kjob trio[6] = {
                                                { fss, 1, 128, s1 },
                                                { fiv, 1, 64, i1 },
                                                { fap, 4, 256, p1 },
                                                { fss, 1, 128, s2 },
                                                { fiv, 1, 64, i1 },
                                                { fap, 4, 256, p2 }
                                        };
                                        if (ksweep_rot("dep rmsnorm trio",
                                                       trio, 6, 128))
                                                return 1;
                                }
                                if (fsi) {
                                        void *m1[4] = { &x, &y, &ao, &n1 };
                                        void *m2[4] = { &ao, &y, &x, &n1 };
                                        kjob pp[2] = {
                                                { fsi, (n1+127)/128, 128, m1 },
                                                { fsi, (n1+127)/128, 128, m2 }
                                        };
                                        if (ksweep_rot("dep silu pingpong",
                                                       pp, 2, 128))
                                                return 1;
                                }
                        }
                }
                kuMemFree(W4); kuMemFree(W4d); kuMemFree(xd);
                kuMemFree(W4d2); kuMemFree(xd2); kuMemFree(partd2);
                kuMemFree(W4g); kuMemFree(W6g); kuMemFree(partg);
                kuMemFree(W4g2); kuMemFree(W4g3); kuMemFree(W4g4);
                kuMemFree(W6); kuMemFree(x); kuMemFree(part);
                kuMemFree(partd); kuMemFree(part64); kuMemFree(partd64);
                kuMemFree(y); kuMemFree(gam); kuMemFree(inv); kuMemFree(q);
                kuMemFree(Kc); kuMemFree(Vc); kuMemFree(sc); kuMemFree(ao);
                kuMemFree(ax); kuMemFree(ap);
        }
        /* full-token replay: the exact decode launch sequence (trace #2050+)
           with distinct per-layer weight buffers (~30MB, L2-cold like the
           real stream).  If this reproduces the kernel-sum (~3ms/token) the
           llm gap is environmental; if it reproduces ~8ms the sequence
           itself carries the cost and ksweep's per-kernel numbers lie. */
        {
                enum { L = 4, E = 1024, FF = 4096, HD = 64, HQ = 16, HK = 4,
                       PLEN = 128, NV = 4096, CTX = 256 };
                int kk = E, ss = 4, sg = 4, sd = 8;
                int rows = 1, C = 32, n1 = E;
                float eps = 1e-5f, scale = 0.125f, rbase = 10000.0f;
                int pos0 = 64, row0 = 0;
                CUdeviceptr wq[L], wk[L], wv[L], wo[L], wg[L], wu[L], wd[L];
                CUdeviceptr emb = dbuf((size_t)NV * (E / 256) * 212, 0);
                CUdeviceptr wh = dbuf((size_t)NV * (E / 256) * 144, 0);
                CUdeviceptr esrc = dbuf((size_t)(E / 256) * 212, 1);
                CUdeviceptr dx = dbuf(E * 4, 1), dxn = dbuf(E * 4, 1);
                CUdeviceptr dq = dbuf((HQ + HK) * HD * 4, 1);
                CUdeviceptr dk = dbuf(HK * HD * 4, 1);
                CUdeviceptr dv = dbuf(HK * HD * 4, 1);
                CUdeviceptr dK = dbuf((size_t)CTX * HK * HD * 4, 1);
                CUdeviceptr dV = dbuf((size_t)CTX * HK * HD * 4, 1);
                CUdeviceptr dsc = dbuf(HQ * PLEN * 4, 1);
                CUdeviceptr dao = dbuf(HQ * HD * 4, 1);
                CUdeviceptr dff = dbuf(FF * 4, 1);
                CUdeviceptr dgate = dbuf(FF * 4, 1);
                CUdeviceptr dh = dbuf(FF * 4, 1);
                CUdeviceptr dlog = dbuf(NV * 4, 1);
                CUdeviceptr dgam = dbuf(E * 4, 1);
                CUdeviceptr dinv = dbuf(4, 1);
                CUdeviceptr dpart = dbuf((size_t)FF * 8 * 4, 1);
                CUdeviceptr drms = dbuf((size_t)C * 4, 1);
                CUdeviceptr darg = dbuf(2 * 1024 * 4, 1);
                int ok = emb && wh && esrc && dx && dxn && dq && dk && dv &&
                         dK && dV && dsc && dao && dff && dgate && dh &&
                         dlog && dgam && dinv && dpart && drms && darg;
                for (int l = 0; l < L && ok; l++) {
                        wq[l] = dbuf((size_t)E * (E / 256) * 144, 0);
                        wk[l] = dbuf((size_t)(HK * HD) * (E / 256) * 144, 0);
                        wv[l] = dbuf((size_t)(HK * HD) * (E / 256) * 212, 0);
                        wo[l] = dbuf((size_t)E * (E / 256) * 144, 0);
                        wg[l] = dbuf((size_t)FF * (E / 256) * 144, 0);
                        wu[l] = dbuf((size_t)FF * (E / 256) * 212, 0);
                        wd[l] = dbuf((size_t)E * (FF / 256) * 144, 0);
                        ok = wq[l] && wk[l] && wv[l] && wo[l] && wg[l] &&
                             wu[l] && wd[l];
                }
                if (!ok) {
                        printf("jobcost: replay alloc failed\n");
                        return 1;
                }
                CUfunction f4 = getf(mod, "q4k_gemv_sk");
                CUfunction f6 = getf(mod, "q6k_gemv_sk");
                CUfunction fr = getf(mod, "gemv_sk_red");
                CUfunction fss = getf(mod, "rmsnorm_ss");
                CUfunction finv = getf(mod, "rmsnorm_inv");
                CUfunction fapp = getf(mod, "rmsnorm_apply");
                CUfunction fadd = getf(mod, "rms_add");
                CUfunction fsp = getf(mod, "attention_gqa_scores");
                CUfunction fsm = getf(mod, "attention_gqa_softmax");
                CUfunction fov = getf(mod, "attention_gqa_out");
                CUfunction fro = getf(mod, "rope");
                CUfunction fsi = getf(mod, "silu_mul");
                CUfunction fam = getf(mod, "argmax_f32_parts");
                CUfunction frow = getf(mod, "q6k_roww");
                if (!f4 || !f6 || !fr || !fss || !finv || !fapp || !fadd ||
                    !fsp || !fsm || !fov || !fro || !fsi || !fam || !frow) {
                        printf("jobcost: replay kernels absent\n");
                        return 1;
                }
                /* argument blocks: stable storage, one per launch site */
                void *a_emb[4] = { &esrc, &dx, &row0, &kk };
                void *a_ss[5] = { &dx, &drms, &rows, &kk, &C };
                void *a_inv[6] = { &drms, &dinv, &rows, &kk, &C, &eps };
                void *a_app[6] = { &dx, &dgam, &dinv, &dxn, &rows, &kk };
                void *a_q[6] = { &wq[0], &dxn, &dpart, &n1, &kk, &ss };
                void *a_qr[4] = { &dpart, &dq, &n1, &ss };
                int nkv = HK * HD;
                void *a_k[6] = { &wk[0], &dxn, &dpart, &nkv, &kk, &ss };
                void *a_kr[4] = { &dpart, &dk, &nkv, &ss };
                void *a_v[6] = { &wv[0], &dxn, &dpart, &nkv, &kk, &ss };
                void *a_vr[4] = { &dpart, &dv, &nkv, &ss };
                int rrows = HQ + HK, rcols = HD;
                int heads = HQ, kvh = HK, hd = HD, plen = PLEN;
                void *a_rope[6] = { &dq, &rrows, &rcols, &heads, &pos0,
                                    &rbase };
                void *a_sp[8] = { &dq, &dK, &dsc, &rows, &rows, &rcols,
                                  &rows, &scale };
                void *a_sp2[8] = { &dq, &dK, &dsc, &heads, &kvh, &hd,
                                   &plen, &scale };
                void *a_sm[3] = { &dsc, &heads, &plen };
                void *a_ov[7] = { &dsc, &dV, &dao, &heads, &kvh, &hd, &plen };
                void *a_o[6] = { &wo[0], &dao, &dpart, &n1, &kk, &ss };
                void *a_or[4] = { &dpart, &dx, &n1, &ss };
                void *a_radd[7] = { &dx, &dgam, &dxn, &dxn, &rows, &kk, &eps };
                void *a_g[6] = { &wg[0], &dxn, &dpart, &rows, &kk, &sg };
                int ng = FF;
                void *a_g2[6] = { &wg[0], &dxn, &dpart, &ng, &kk, &sg };
                void *a_gr[4] = { &dpart, &dgate, &ng, &sg };
                void *a_u[6] = { &wu[0], &dxn, &dpart, &ng, &kk, &sg };
                void *a_ur[4] = { &dpart, &dff, &ng, &sg };
                void *a_silu[4] = { &dgate, &dff, &dh, &ng };
                void *a_d[6] = { &wd[0], &dh, &dpart, &n1, &rows, &sd };
                int kd = FF;
                void *a_d2[6] = { &wd[0], &dh, &dpart, &n1, &kd, &sd };
                void *a_dr[4] = { &dpart, &dx, &n1, &sd };
                void *a_h[6] = { &wh, &dxn, &dpart, &ng, &kk, &sg };
                void *a_hr[4] = { &dpart, &dlog, &ng, &sg };
                void *a_am[3] = { &dlog, &rows, &darg };
                int nv = NV;
                void *a_am2[3] = { &dlog, &nv, &darg };
                (void)a_q; (void)a_k; (void)a_v; (void)a_o; (void)a_g;
                (void)a_d; (void)a_sp; (void)a_am;
                kjob tok_jobs[128];
                int nj = 0;
                #define RJ(f_, g_, b_, a_) do { \
                        tok_jobs[nj].fn = (f_); \
                        tok_jobs[nj].grid = (g_); \
                        tok_jobs[nj].block = (b_); \
                        tok_jobs[nj].args = (a_); \
                        nj++; \
                } while (0)
                RJ(frow, 1, 64, a_emb);
                RJ(fss, 1, 128, a_ss);
                RJ(finv, 1, 64, a_inv);
                RJ(fapp, 4, 256, a_app);
                for (int l = 0; l < L; l++) {
                        a_q[0] = &wq[l]; a_k[0] = &wk[l]; a_v[0] = &wv[l];
                        a_o[0] = &wo[l]; a_g2[0] = &wg[l]; a_u[0] = &wu[l];
                        a_d2[0] = &wd[l];
                        RJ(f4, (n1 * ss + 255) / 256, 256, a_q);
                        RJ(fr, (n1 + 255) / 256, 256, a_qr);
                        RJ(f4, (nkv * ss + 255) / 256, 256, a_k);
                        RJ(fr, (nkv + 255) / 256, 256, a_kr);
                        RJ(f6, (nkv * ss + 255) / 256, 256, a_v);
                        RJ(fr, (nkv + 255) / 256, 256, a_vr);
                        RJ(fro, (rrows * (rcols / 2) + 63) / 64, 64, a_rope);
                        RJ(fsp, (heads * plen + 255) / 256, 256, a_sp2);
                        RJ(fsm, 1, 64, a_sm);
                        RJ(fov, (heads * hd + 255) / 256, 256, a_ov);
                        RJ(f4, (n1 * ss + 255) / 256, 256, a_o);
                        RJ(fr, (n1 + 255) / 256, 256, a_or);
                        RJ(fadd, 1, 256, a_radd);
                        RJ(f4, (ng * sg + 255) / 256, 256, a_g2);
                        RJ(fr, (ng + 255) / 256, 256, a_gr);
                        RJ(f6, (ng * sg + 255) / 256, 256, a_u);
                        RJ(fr, (ng + 255) / 256, 256, a_ur);
                        RJ(fsi, (ng + 127) / 128, 128, a_silu);
                        RJ(f4, (n1 * sd + 255) / 256, 256, a_d2);
                        RJ(fr, (n1 + 255) / 256, 256, a_dr);
                        RJ(fadd, 1, 256, a_radd);
                }
                RJ(fss, 1, 128, a_ss);
                RJ(finv, 1, 64, a_inv);
                RJ(fapp, 4, 256, a_app);
                RJ(f4, (ng * sg + 255) / 256, 256, a_h);
                RJ(fr, (ng + 255) / 256, 256, a_hr);
                RJ(fam, 1, 1024, a_am2);
                #undef RJ
                printf("jobcost: replay %d jobs/token\n", nj);
                /* per-layer weight pointers must stay distinct: the loop
                   above rewrites shared arg blocks, so snapshot each job's
                   weight pointer into its own storage */
                static CUdeviceptr wsnap[128];
                static void *asnap[128][8];
                for (int j = 0; j < nj; j++) {
                        for (int a = 0; a < 8; a++)
                                asnap[j][a] = tok_jobs[j].args[a];
                        tok_jobs[j].args = asnap[j];
                }
                for (int l = 0; l < L; l++) {
                        /* jobs 4+l*21 .. : q,k,v,o,gate,up,down weight slots */
                        int base = 4 + l * 21;
                        int widx[7] = { 0, 2, 4, 10, 13, 15, 18 };
                        CUdeviceptr wp[7] = { wq[l], wk[l], wv[l], wo[l],
                                              wg[l], wu[l], wd[l] };
                        for (int t = 0; t < 7; t++) {
                                wsnap[base + widx[t]] = wp[t];
                                asnap[base + widx[t]][0] =
                                        &wsnap[base + widx[t]];
                        }
                }
                for (int i = 0; i < 4; i++)
                        for (int j = 0; j < nj; j++)
                                CHECK(kuLaunchKernel(tok_jobs[j].fn,
                                        tok_jobs[j].grid, 1, 1,
                                        tok_jobs[j].block, 1, 1, 0, NULL,
                                        tok_jobs[j].args, NULL));
                CHECK(kuCtxSynchronize());
                double best = 1e30;
                for (int rep = 0; rep < 3; rep++) {
                        double t0 = now_ms();
                        for (int t = 0; t < 16; t++)
                                for (int j = 0; j < nj; j++)
                                        CHECK(kuLaunchKernel(tok_jobs[j].fn,
                                                tok_jobs[j].grid, 1, 1,
                                                tok_jobs[j].block, 1, 1,
                                                0, NULL, tok_jobs[j].args,
                                                NULL));
                        CHECK(kuCtxSynchronize());
                        double dt = now_ms() - t0;
                        if (dt < best)
                                best = dt;
                }
                printf("kcost %-22s 16 tokens: %.3f ms, %.1f us/token\n",
                       "replay decode token", best, best * 1e3 / 16);
                /* bisect: point every weight slot at one shared buffer
                   (L2-hot).  wg[0] is FF*(E/256)*144 = 2.36MB, large enough
                   for every weight shape in the replay (down reads
                   E*(FF/256)*144 = same byte count).  If the cost collapses,
                   distinct-weight traffic (TLB / DRAM locality) is the
                   hidden cost. */
                for (int j = 0; j < nj; j++)
                        if (asnap[j][0] == &wsnap[j])
                                asnap[j][0] = &wg[0];
                for (int i = 0; i < 4; i++)
                        for (int j = 0; j < nj; j++)
                                CHECK(kuLaunchKernel(tok_jobs[j].fn,
                                        tok_jobs[j].grid, 1, 1,
                                        tok_jobs[j].block, 1, 1, 0, NULL,
                                        tok_jobs[j].args, NULL));
                CHECK(kuCtxSynchronize());
                best = 1e30;
                for (int rep = 0; rep < 3; rep++) {
                        double t0 = now_ms();
                        for (int t = 0; t < 16; t++)
                                for (int j = 0; j < nj; j++)
                                        CHECK(kuLaunchKernel(tok_jobs[j].fn,
                                                tok_jobs[j].grid, 1, 1,
                                                tok_jobs[j].block, 1, 1,
                                                0, NULL, tok_jobs[j].args,
                                                NULL));
                        CHECK(kuCtxSynchronize());
                        double dt = now_ms() - t0;
                        if (dt < best)
                                best = dt;
                }
                printf("kcost %-22s 16 tokens: %.3f ms, %.1f us/token\n",
                       "replay shared weight", best, best * 1e3 / 16);
                /* restore distinct weights, then bisect by category */
                for (int l = 0; l < L; l++) {
                        int base = 4 + l * 21;
                        int widx[7] = { 0, 2, 4, 10, 13, 15, 18 };
                        for (int t = 0; t < 7; t++)
                                asnap[base + widx[t]][0] =
                                        &wsnap[base + widx[t]];
                }
                {
                        /* cat: 0=norm/elt, 1=gemv(sk+red), 2=attention */
                        int cat[128];
                        for (int j = 0; j < nj; j++)
                                cat[j] = 0;
                        cat[0] = 0;                 /* emb */
                        for (int l = 0; l < L; l++) {
                                int b = 4 + l * 21;
                                int gemv[] = { 0,1,2,3,4,5,10,11,13,14,
                                               15,16,18,19 };
                                int attn[] = { 6,7,8,9 };
                                for (int t = 0; t < 14; t++)
                                        cat[b + gemv[t]] = 1;
                                for (int t = 0; t < 4; t++)
                                        cat[b + attn[t]] = 2;
                        }
                        cat[91] = 1; cat[92] = 1;   /* head gemv */
                        int keep[128];
                        for (int c = 0; c < 3; c++) {
                                for (int j = 0; j < nj; j++)
                                        keep[j] = cat[j] == c;
                                const char *nm = c == 0 ? "subset norm/elt" :
                                                 c == 1 ? "subset gemv" :
                                                          "subset attention";
                                if (ksweep_subset(nm, tok_jobs, keep, nj))
                                        return 1;
                        }
                        /* gemv+attention together (no norm/elt) */
                        for (int j = 0; j < nj; j++)
                                keep[j] = cat[j] >= 1;
                        if (ksweep_subset("subset gemv+attn", tok_jobs,
                                          keep, nj))
                                return 1;
                }
                kuMemFree(emb); kuMemFree(wh); kuMemFree(esrc);
                kuMemFree(dx); kuMemFree(dxn); kuMemFree(dq); kuMemFree(dk);
                kuMemFree(dv); kuMemFree(dK); kuMemFree(dV); kuMemFree(dsc);
                kuMemFree(dao); kuMemFree(dff); kuMemFree(dgate);
                kuMemFree(dh); kuMemFree(dlog); kuMemFree(dgam);
                kuMemFree(dinv); kuMemFree(dpart); kuMemFree(drms);
                kuMemFree(darg);
                for (int l = 0; l < L; l++) {
                        kuMemFree(wq[l]); kuMemFree(wk[l]); kuMemFree(wv[l]);
                        kuMemFree(wo[l]); kuMemFree(wg[l]); kuMemFree(wu[l]);
                        kuMemFree(wd[l]);
                }
        }
        /* llm-context variant: map ~42 MB of weights-like buffers (never
           touched by the kernels) and re-run the trivial sweeps.  If the
           per-Work round trip grows with total mapped bytes, the llm
           prof-mode 3+ ms/call is mapping overhead, not kernel compute. */
        enum { NBLK = 42 };
        CUdeviceptr blk[NBLK];
        for (int i = 0; i < NBLK; i++)
                CHECK(kuMemAlloc(&blk[i], 1024 * 1024));
        n = 256;
        bytes = (size_t)n * sizeof(float);
        CHECK(kuMemAlloc(&da, bytes));
        CHECK(kuMemAlloc(&db, bytes));
        CHECK(kuMemAlloc(&dc, bytes));
        printf("jobcost: mapped %d MiB extra\n", NBLK);
        if (sweep(fn, da, db, dc, n, counts, nc, 0))
                return 1;
        if (sweep(fn, da, db, dc, n, counts, nc, 1))
                return 1;
        kuMemFree(da); kuMemFree(db); kuMemFree(dc);
        for (int i = 0; i < NBLK; i++)
                kuMemFree(blk[i]);
        CHECK(kuModuleUnload(mod));
        CHECK(kuCtxDestroy(ctx));
        printf("jobcost DONE\n");
        return 0;
}