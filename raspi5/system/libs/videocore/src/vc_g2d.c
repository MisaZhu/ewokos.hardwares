/*
 * vc_g2d.c - VideoCore (V3D 7.1) back end of the raspi5 (Raspberry Pi 5 /
 * BCM2712) g2d layer: accelerated offline ARGB8888 drawing, ported from
 * the bare-metal g2d library (proven on real Pi 5 hardware).
 *
 * Extracted from bsp_g2d.c, which keeps only the public bsp_g2d API, the
 * argument validation and the scalar CPU paths.  This file owns everything
 * that talks to the GPU: the affine map construction shared with the
 * kernels, the eligibility gate on caller-supplied physical addresses, the
 * large-surface batching policy and every QPU dispatch.  v3d_g2d.c holds
 * the hardware bring-up, cache and submission mechanics;
 * g2d_qpu_kernels.h holds the generated instruction streams.
 *
 * The V3D CSD kernels (see v3d_g2d.c) scan the destination in 16-pixel
 * groups; the kernels carry the destination rectangle in uniforms and
 * gate their TMU writes with a per-lane in-rect test.  A final partial
 * 16-pixel group is safe because lanes beyond the surface width are
 * redirected to the TMU scratch block:
 *
 *   gpu_fill_surface     any clipped rect        -> argb_fill kernel
 *   gpu_blit_op          any clipped dst rect    -> argb_blit kernel
 *   gpu_scale_op         whole dst               -> power-of-two scale kernel
 *                                                  for aligned exact 2^n sizes,
 *                                                  otherwise argb_blit
 *   gpu_rotate_op        right-angle content box -> argb_blit; otherwise
 *                        any angle/size         -> argb_rotate kernel
 *                       (dst < box: clipped to dst top-left; destinations
 *                      past G2D_BIG_SURFACE go out in 2D tiles - see
 *                      LARGE-SURFACE BATCHING)
 *
 * gpu_alpha_op uses a dedicated source-over kernel.  Its two-read
 * pipeline rect-gates BOTH streams: the destination read of an
 * out-of-rect lane (tail lane of an unaligned row, lane past the rect
 * edge) is rerouted to the lane-private scratch word, so any destination
 * width is supported on the GPU.  gpu_fill_alpha_op (translucent colour
 * fill) is the same kernel sampling a constant-colour block through a
 * zero map - see its comment.
 *
 * The rotate kernel runs the same affine engine as blit for every angle
 * (the canonical centres-based map degenerates exactly to the right-angle
 * coefficient sets) and writes every destination pixel: rotated content,
 * or transparent 0 for pixels whose pre-clamp source coordinate is out of
 * range (a five-instruction flag chain, then `mov ifna <data>, 0` right
 * after the LDTMU).  The clamp is kept so out-of-range TMU reads stay in
 * the source buffer.
 *
 * GPU eligibility (on top of the width/size checks):
 *   - the *_phy field carries a valid physical base (the caller resolves
 *     it: shm / sys_dma memory); the physical address must fit the
 *     kernels' 32-bit TMU addresses.
 *
 * LARGE-SURFACE BATCHING (gpu_copy_op / gpu_blit_op / gpu_alpha_op /
 * gpu_scale_op): a forward-walk dispatch stalls ~3-4x once its read+write
 * working set outgrows the V3D L2 (measured on the Pi 5: blit_opaque@1280x960
 * exec 11.9 ms vs rotate_180's 3.6 ms for the same byte count; the cliff
 * starts near 4 MB surfaces).  Rects on destinations past
 * G2D_BIG_SURFACE are split into horizontal bands of at most
 * G2D_BAND_BYTES of pixel data, so one dispatch's footprint stays
 * cache-sized and the band's dst writes drain at the band-end flush
 * instead of interleaving with the src reads on DRAM.  The maps are
 * row independent, so a band only ever reads/writes its own rows.
 * Back-to-back bands share one cache-maintenance bracket: the pre-job
 * invalidation runs on the first band only, the post-job flush on the
 * last only (see g2d_band_maint).
 * Banding smaller surfaces would only buy extra dispatch overhead
 * (~80 us per launch), hence the 4 MB threshold.
 *
 * gpu_rotate_op TILES instead of banding past the cliff: a rotated
 * walk crosses the source diagonally, so only a 2D destination tile
 * keeps both the read swath and the tile's writes cache-sized
 * (rotate_45_bbox@1920x1080 measured 58.5 ms whole-surface).  The maps
 * are evaluated at absolute destination pixels and both affine kernels
 * gate writes per lane on the rect, so a tile decomposition is exact
 * for any angle (argb_rotate's rect mode also fills out-of-content
 * samples with transparent 0).  180 degrees is exempt: its backward
 * walk already streams at DRAM bandwidth past the cliff (measured).
 *
 * ZERO COPY: the GPU operates directly on the caller's buffers through
 * the caller-supplied physical bases; the kernels are preloaded once at
 * init and a dispatch only refreshes the small uniform block (see
 * v3d_g2d.c).
 *
 * NO CPU FALLBACK: an operation that cannot run on the GPU (not
 * eligible, or the dispatch failed) returns 0.  A failed dispatch is
 * never replayed on the CPU: a timed-out dispatch may still own or
 * have partially written the destination.
 */

#include <videocore/vc_g2d.h>

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <pthread.h>
#include <ewoksys/klog.h>
#include <ewoksys/dma.h>

#include "v3d_g2d.h"

int vc_g2d_init(void)
{
    return v3d_g2d_init();
}

/* V3D clock rate in Hz confirmed at init; 0 when unknown/unsupported */
uint32_t vc_g2d_clock_hz(void)
{
    return v3d_g2d_clock_hz();
}

/* raspi5 is BCM2712 / VideoCore VII, so the V3D architecture version x10 is the
   constant 71 (V3D 7.1).  Unlike raspix there is no single-binary-across-chips
   concern here, but the value is reported so the shared g2dd GET_VERSION path
   and the opengl client's version query behave identically on every board. */
uint32_t vc_g2d_version(void)
{
    return 71u;
}

/* `stat` reports the dispatch phase counters, `stat reset` reports and
 * zeroes them.  Averages are per dispatch (not per request: a banded
 * or tiled op is several dispatches); spans are the average bytes of
 * the ranged L2T walks. */
/* Large-surface banding knobs (see LARGE-SURFACE BATCHING below), runtime
 * tunable via `devcmd /dev/g2d big <KB>` / `band <KB>`.  Sweep history
 * on the Pi 5 (g2dtest PERF, us/frame): whole-surface and 2 MB bands
 * sat on the walk-order cliff (blit_opaque@1280x960 ~11.9 ms); 512 KB
 * bands brought it to 2835 us but every banded forward op still ran at
 * ~1.7x the us/MiB of its unbanded size, which fitted a ~110-130 us
 * fixed cost per band at both 1280x960 and 1080p; 1 MB bands halved
 * the band count and removed that residue - blit_opaque@1920x1080
 * 5050 -> 2715 us, blit_alpha 10428 -> 5766, fill_alpha 7539 -> 4823,
 * scale_1to1 5064 -> 2690, 1280x960 the same ~-42%, now at or below
 * the per-MiB cost of the unbanded 800x600 group.  Read once per op; a
 * knob write landing mid-op only changes the next op's banding. */
static uint32_t _g2d_big_surface = 4u * 1024u * 1024u;
static uint32_t _g2d_band_bytes = 1024u * 1024u;

/* CSD_DONE interrupt wait threshold, `devcmd /dev/g2d irqus <us>`: a
 * dispatch predicted to run longer than this parks on the irq (when
 * v3d_g2d_irq_enabled()) instead of spinning on INT_STS; 0 disables
 * the irq wait entirely (every dispatch back to spin / paced poll).
 * History: with _v3d_run_lock still a TTAS spinlock, irqus 1000 vs 0
 * measured on a Pi 5 under a live xwm made every 1280x960/1920x1080
 * band op 1.5-1.9x slower (blit_opaque@1080p 2674 -> 5184 us/frame,
 * fill_alpha 4788 -> 7833), irqus 3000 was still 1.1-1.8x, with 37
 * handler misses out of 26684 waits and displayd's blit_phy at 24 ms
 * avg vs 1.7 ms - while the holder slept on the irq every other worker
 * spun on the lock and starved the main context that runs the handler.
 * The parked dispatch itself only cost ~200 us of wake latency.  The
 * run lock and _fill_alpha_lock are pthread mutexes now (waiters park),
 * which removes that mechanism; 1 ms is the default again pending the
 * same g2dtest A/B (irqus 0 vs 1000: PERF us/frame, stat exec, miss). */
static uint32_t _g2d_irq_budget_us = 50u;

/* `big <KB>` / `band <KB>`: set (or with no value, show) the banding
 * threshold and the per-band budget in KiB; 0 KB threshold bands every
 * surface, so even the BREAKEVEN squares exercise the band loop.
 * `irqus <us>` uses the same shape with unit scale 1. */
static int g2d_cmd_knob(int argc, char **argv, char *buf, size_t len,
                        uint32_t *knob, const char *name,
                        uint32_t scale, const char *unit)
{
    if (argc > 1 && argv[1] != NULL) {
        char *end = NULL;
        unsigned long v = strtoul(argv[1], &end, 10);

        if (end == argv[1] || *end != '\0' || v > (1ul << 20))
            return -1;
        *knob = (uint32_t)v * scale;
    }
    snprintf(buf, len, "%s %u%s", name, *knob / scale, unit);
    return 0;
}

int vc_g2d_cmd(int argc, char **argv, char *buf, size_t len)
{
    v3d_g2d_stats_t s;
    uint64_t n, ranged_pre, ranged_post;

    if (argc <= 0 || argv == NULL || argv[0] == NULL || buf == NULL || len == 0)
        return -1;
    if (strcmp(argv[0], "big") == 0)
        return g2d_cmd_knob(argc, argv, buf, len, &_g2d_big_surface, "big",
                            1024u, "KB");
    if (strcmp(argv[0], "band") == 0)
        return g2d_cmd_knob(argc, argv, buf, len, &_g2d_band_bytes, "band",
                            1024u, "KB");
    if (strcmp(argv[0], "irqus") == 0)
        return g2d_cmd_knob(argc, argv, buf, len, &_g2d_irq_budget_us, "irqus",
                            1u, "us");
    /* `csdsg <N>`: workgroups per supergroup for 16-aligned compute
     * workgroups (see v3d_g2d_set_csd_wgs_per_sg) */
    if (strcmp(argv[0], "csdsg") == 0) {
        uint32_t n = v3d_g2d_csd_wgs_per_sg();

        if (g2d_cmd_knob(argc, argv, buf, len, &n, "csdsg", 1u, "") != 0)
            return -1;
        v3d_g2d_set_csd_wgs_per_sg(n);
        snprintf(buf, len, "csdsg %u", v3d_g2d_csd_wgs_per_sg());
        return 0;
    }
    /* `csdsgid <0|1>`: CL compute supergroup issuance window
     * (see v3d_g2d_set_csd_max_sg_id) */
    if (strcmp(argv[0], "csdsgid") == 0) {
        uint32_t on = v3d_g2d_csd_max_sg_id();

        if (g2d_cmd_knob(argc, argv, buf, len, &on, "csdsgid", 1u, "") != 0)
            return -1;
        v3d_g2d_set_csd_max_sg_id(on);
        snprintf(buf, len, "csdsgid %u", v3d_g2d_csd_max_sg_id());
        return 0;
    }
    if (strcmp(argv[0], "stat") != 0)
        return -1;

    v3d_g2d_stats_read(&s, argc > 1 && argv[1] != NULL &&
                           strcmp(argv[1], "reset") == 0);
    n = s.runs ? s.runs : 1;
    ranged_pre = s.runs - s.pre_full - s.pre_skip;
    ranged_post = s.runs - s.post_full - s.post_skip;
    if (ranged_pre == 0) ranged_pre = 1;
    if (ranged_post == 0) ranged_post = 1;
    snprintf(buf, len,
             "v3d dispatch %llu timeout %llu | avg us pre %llu exec %llu post %llu"
             " | pre span %lluKB full %llu skip %llu | post span %lluKB full %llu skip %llu"
             " | irq %s wait %llu miss %llu | big %uKB band %uKB",
             (unsigned long long)s.runs,
             (unsigned long long)s.timeouts,
             (unsigned long long)(s.pre_ns / n / 1000u),
             (unsigned long long)(s.exec_ns / n / 1000u),
             (unsigned long long)(s.post_ns / n / 1000u),
             (unsigned long long)(s.pre_span / ranged_pre / 1024u),
             (unsigned long long)s.pre_full,
             (unsigned long long)s.pre_skip,
             (unsigned long long)(s.post_span / ranged_post / 1024u),
             (unsigned long long)s.post_full,
             (unsigned long long)s.post_skip,
             v3d_g2d_irq_enabled() ? "on" : "off",
             (unsigned long long)s.irq_waits,
             (unsigned long long)s.irq_miss,
             _g2d_big_surface / 1024u, _g2d_band_bytes / 1024u);
    /* Tagged lanes (v3d_g2d_csd_job_t::tag): per-pass avg us, compact so the
     * whole line still fits the devcmd buffer: " gx n946 p12 e345 o67". */
    {
        static const char *const tnames[V3D_G2D_TAG_N] = { "--", "gx", "gr", "cs" };
        size_t off = strlen(buf);
        int i;

        for (i = 1; i < (int)V3D_G2D_TAG_N; i++) {
            uint64_t tr = s.tag_runs[i];
            int n;

            if (tr == 0)
                continue;
            n = snprintf(buf + off, off < len ? len - off : 0,
                         " %s n%llu p%llu e%llu o%llu",
                         tnames[i],
                         (unsigned long long)tr,
                         (unsigned long long)(s.tag_pre_ns[i] / tr / 1000u),
                         (unsigned long long)(s.tag_exec_ns[i] / tr / 1000u),
                         (unsigned long long)(s.tag_post_ns[i] / tr / 1000u));
            if (n <= 0 || (size_t)n >= (off < len ? len - off : 0))
                break;
            off += (size_t)n;
        }
    }
    return 0;
}

#define G2D_MAX_COEF (1 << 23)  /* |map coefficient| must fit smul24 */

/* Large-surface batching for bsp_g2d_blt / bsp_g2d_blt_alpha /
 * bsp_g2d_blt_phy / bsp_g2d_scale_to: a destination whose image memory
 * exceeds G2D_BIG_SURFACE is processed in horizontal bands whose pixel
 * data is at most G2D_BAND_BYTES each (see the header note for the
 * measured walk-order cliff this works around).  G2D_BAND_BYTES is the
 * hardware-tune knob: 1 MB measured fastest on the Pi 5 (512 KB paid a
 * per-band fixed cost, 2 MB bands did NOT cure the cliff - see the knob
 * comment above for the numbers). */
#define G2D_BIG_SURFACE _g2d_big_surface   /* cliff onset (bytes) */
#define G2D_BAND_BYTES  _g2d_band_bytes    /* per-band pixel budget */

/* Approximate pixels completed per millisecond at the measured Pi 5
 * operating point (V3D 1.15 GHz, 12 QPUs).  These conservative cutoffs
 * only choose the CSD polling policy: predicted-long dispatches yield a
 * scheduler frame between polls, while short dispatches keep the low-latency
 * spin path.  Prediction is per dispatch, not per whole banded operation. */
#define G2D_1MS_FILL4_PIXELS  900000u
#define G2D_1MS_FILL_PIXELS   450000u
#define G2D_1MS_COPY_PIXELS   450000u
#define G2D_1MS_BLIT_PIXELS   450000u
#define G2D_1MS_ALPHA_PIXELS  280000u
#define G2D_1MS_ROT90_PIXELS  220000u
#define G2D_1MS_ROTATE_PIXELS  50000u
#define G2D_PREDICT_REF_HZ 1150000000u
#define G2D_PREDICT_REF_QPUS 12u

/* Spin budget (ms) for the CSD-done poll: a dispatch predicted to finish
 * within this many milliseconds keeps the low-latency spin path, a longer
 * one yields a scheduler frame (~1 ms) between polls.  Sized so the
 * common full-screen work stays spinning (a 1080p alpha blend predicts
 * ~7.4 ms, a full-screen blit ~4.6 ms) instead of parking in ~1 ms poll
 * granularity; only larger surfaces and arbitrary-angle rotations yield.
 * The spin loop's 2 M MMIO-poll bound comfortably covers this budget,
 * and the 256-frame yield timeout (~256 ms) still bounds longer jobs.
 *
 * With the CSD_DONE irq armed the granularity argument disappears (the
 * wake is interrupt latency, not a tick), so the much lower
 * _g2d_irq_budget_us decides spin vs park instead; the ms budget then
 * only matters as the fallback pacing when the irq is off or retired. */
#define G2D_SPIN_BUDGET_MS 8u

static unsigned g2d_poll_flags(unsigned flags, uint64_t pixels,
                               uint32_t pixels_per_ms, int num_qpus)
{
    uint64_t capacity = pixels_per_ms;
    uint32_t hz = v3d_g2d_clock_hz();

    /* Only scale the measured capacity downward.  Memory-bound kernels do
     * not necessarily improve linearly above the reference operating point. */
    if (hz != 0 && hz < G2D_PREDICT_REF_HZ)
        capacity = capacity * hz / G2D_PREDICT_REF_HZ;
    if (num_qpus > 0 && num_qpus < (int)G2D_PREDICT_REF_QPUS)
        capacity = capacity * (uint32_t)num_qpus / G2D_PREDICT_REF_QPUS;
    if (capacity == 0 || pixels > capacity * G2D_SPIN_BUDGET_MS)
        flags |= V3D_G2D_POLL_YIELD;
    if (_g2d_irq_budget_us != 0 && v3d_g2d_irq_enabled() &&
        (capacity == 0 || pixels * 1000u > capacity * _g2d_irq_budget_us))
        flags |= V3D_G2D_POLL_IRQ;
    return flags;
}

/* Rows per QPU for the nq-way row split of a band_h-row dispatch.  The
 * kernels run nq streams rows*stride bytes apart (QPU q starts at row
 * q*rows) and clip or skip the tail band, so any rows with nq*rows >=
 * band_h is legal.  Plain ceil() puts those streams on a large
 * power-of-two distance whenever rows*stride is: the g2dtest BREAKEVEN
 * table measured blit_alpha 384x384 (12 x 48 KiB apart) and 768x768
 * (12 x 192 KiB apart) at ~5x the us/MiB of 512x512, with 192x192
 * (12 KiB apart) and 256x256 unaffected - the read streams of every QPU
 * fall into the same L2T sets.  One extra row breaks the alignment
 * (rows*stride 8 KiB-aligned with stride not 4 KiB-aligned means rows is
 * even, so rows+1 leaves stride's own factor of two only).  A stride
 * that is itself 4 KiB-aligned (1024-wide) aliases row to row anyway
 * and is left alone.  Write-only fills showed no such dip. */
static int32_t g2d_qpu_rows(int32_t band_h, int nq, int32_t stride)
{
    int32_t rows = (band_h + nq - 1) / nq;

    if (nq > 1 && ((uint32_t)stride & 4095u) != 0 &&
        (((uint32_t)rows * (uint32_t)stride) & 8191u) == 0)
        rows++;
    return rows;
}

/* Band height (rows) whose ARGB8888 pixel data stays within
 * G2D_BAND_BYTES; at least one row so pathological widths terminate. */
static int32_t g2d_band_rows(int32_t w)
{
    int32_t rows = (int32_t)(G2D_BAND_BYTES / ((uint32_t)w * 4u));

    return rows < 1 ? 1 : rows;
}

/* Cache-maintenance flags for one band of a banded op: the first band
 * takes the pre-job invalidation (freshness vs CPU writes; its ranged
 * hull spans the WHOLE src/dst canvases - see v3d_g2d_maint_t - so it
 * also drops every pre-op line the later bands could read), the last
 * band takes the post-job flush (DRAM visibility for the whole op:
 * its ranged clean likewise spans the whole dst canvas).  Bands in
 * between touch row-disjoint ranges of the same op with no CPU access
 * in between, so both L2 walks are redundant there. */
static unsigned g2d_band_maint(int32_t y, int32_t next, int32_t first_y,
                               int32_t yend)
{
    unsigned m = 0;

    if (y == first_y)
        m |= V3D_G2D_MAINT_PRE;
    if (next >= yend)
        m |= V3D_G2D_MAINT_POST;
    return m;
}

/* ------------------------------------------------------------------ */
/* affine map coefficients (shared with the GPU kernels)               */
/* ------------------------------------------------------------------ */

/* g2d_map_t (the Q15 coefficient set identical to the kernels' uniform
 * layout) and the rotation codes are declared in <videocore/vc_g2d.h>. */

/* Build the map that samples src crop (sx,sy,sw,sh) into dst rect
 * (dx,dy,dw,dh), optionally rotated clockwise.  dx/dy only select the
 * rect; the map is origin-independent. */
void g2d_map_params(int32_t sx, int32_t sy, int32_t sw, int32_t sh,
                    int32_t dx, int32_t dy, int32_t dw, int32_t dh,
                    int rotate, g2d_map_t *m)
{
    int32_t ku, kv;
    int32_t kudx, kvdy;

    (void)dx;
    (void)dy;
    if (dw <= 0)
        dw = 1;
    if (dh <= 0)
        dh = 1;
    if (sw <= 0)
        sw = 1;
    if (sh <= 0)
        sh = 1;
    /* Q15 scale factors: source pixel per destination pixel.  Computed in
     * 64 bits so wide crops cannot overflow the coefficient. */
    ku = (int32_t)(((int64_t)sw << 15) / dw);
    kv = (int32_t)(((int64_t)sh << 15) / dh);
    /* The map is evaluated at absolute destination pixels (X, Y), so the
     * constants carry the -(dx,dy) offset, shifted by 15 like the
     * multiply: at (X,Y)=(dx,dy) the sample is exactly (sx,sy). */
    kudx = (int32_t)(((int64_t)ku * dx) >> 15);
    kvdy = (int32_t)(((int64_t)kv * dy) >> 15);
    switch (rotate) {
    case G2D_MAP_ROT_90:                       /* clockwise */
        /* dst(x,y) = src(sy + sh-1 - (x-dx)*sh/dw,  sx + (y-dy)*sw/dh):
         * the dst Y axis maps to the src X axis (scale sw/dh) and the dst
         * X axis maps to the src Y axis reversed (scale sh/dw).  (The old
         * code swapped the scales - ku for the v-axis and kv for the
         * u-axis - which only worked for square sources.) */
        m->pu = 0;   m->qu = (int32_t)(((int64_t)sw << 15) / dh);
        m->cu = sx - (int32_t)(((int64_t)m->qu * dy) >> 15);
        m->pv = -(int32_t)(((int64_t)sh << 15) / dw);
        m->qv = 0;   m->cv = sy + sh - 1 +
                     (int32_t)(((int64_t)m->pv * dx) >> 15);
        break;
    case G2D_MAP_ROT_180:
        m->pu = -ku; m->qu = 0;   m->cu = sx + sw - 1 + kudx;
        m->pv = 0;   m->qv = -kv; m->cv = sy + sh - 1 + kvdy;
        break;
    case G2D_MAP_ROT_270:                      /* counter-clockwise */
        /* dst(x,y) = src(sy + (x-dx)*sh/dw,  sx + sw-1 - (y-dy)*sw/dh):
         * the dst X axis maps to the src Y axis (scale sh/dw) and the dst
         * Y axis maps to the src X axis reversed (scale sw/dh). */
        m->pu = 0;   m->qu = -(int32_t)(((int64_t)sw << 15) / dh);
        m->cu = sx + sw - 1 +
                (int32_t)(((int64_t)m->qu * dy) >> 15);
        m->pv = (int32_t)(((int64_t)sh << 15) / dw);
        m->qv = 0;   m->cv = sy - (int32_t)(((int64_t)m->pv * dx) >> 15);
        break;
    default:                                   /* G2D_MAP_ROT_0 */
        m->pu = ku;  m->qu = 0;   m->cu = sx - kudx;
        m->pv = 0;   m->qv = kv;  m->cv = sy - kvdy;
        break;
    }
}

/* 14-bit fixed point trig (table[i] = round(sin(i deg) * 16384)),
 * identical to the EwokOS arch_g2d table. */
#define G2D_FP_BITS 14
#define G2D_FP_ONE  (1 << G2D_FP_BITS)

static const int16_t g2d_sin_table[91] = {
    0, 286, 572, 857, 1143, 1428, 1713, 1997,
    2280, 2563, 2845, 3126, 3406, 3686, 3964, 4240,
    4516, 4790, 5063, 5334, 5604, 5872, 6138, 6402,
    6664, 6924, 7182, 7438, 7692, 7943, 8192, 8438,
    8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311,
    10531, 10749, 10963, 11174, 11381, 11585, 11786, 11982,
    12176, 12365, 12551, 12733, 12911, 13085, 13255, 13421,
    13583, 13741, 13894, 14044, 14189, 14330, 14466, 14598,
    14726, 14849, 14968, 15082, 15191, 15296, 15396, 15491,
    15582, 15668, 15749, 15826, 15897, 15964, 16026, 16083,
    16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362,
    16374, 16382, 16384
};

int32_t g2d_norm_degree(int32_t degree)
{
    return ((degree % 360) + 360) % 360;
}

static int32_t g2d_sin_fp(int32_t degree)
{
    degree = g2d_norm_degree(degree);
    if (degree <= 90)
        return g2d_sin_table[degree];
    if (degree <= 180)
        return g2d_sin_table[180 - degree];
    if (degree <= 270)
        return -g2d_sin_table[degree - 180];
    return -g2d_sin_table[360 - degree];
}

static int32_t g2d_cos_fp(int32_t degree)
{
    return g2d_sin_fp(degree + 90);
}

/* Smallest size able to hold src_w x src_h rotated clockwise by degree
 * (any angle): exact swap/keep for multiples of 90, rotated bounding box
 * otherwise (ceiling-rounded, 14-bit fixed-point trig). */
void g2d_rotated_size(int32_t src_w, int32_t src_h, int32_t degree,
                      int32_t *dst_w, int32_t *dst_h)
{
    int32_t c, s, w, h;

    if (dst_w == NULL || dst_h == NULL)
        return;
    *dst_w = 0;
    *dst_h = 0;
    if (src_w <= 0 || src_h <= 0)
        return;

    degree = g2d_norm_degree(degree);
    if (degree % 90 == 0) {
        if (degree == 90 || degree == 270) {
            *dst_w = src_h;
            *dst_h = src_w;
        } else {
            *dst_w = src_w;
            *dst_h = src_h;
        }
        return;
    }

    c = g2d_cos_fp(degree);
    s = g2d_sin_fp(degree);
    if (c < 0)
        c = -c;
    if (s < 0)
        s = -s;
    /* round up so the rotated corners always fit */
    w = (int32_t)(((int64_t)src_w * c + (int64_t)src_h * s + G2D_FP_ONE - 1)
                  >> G2D_FP_BITS);
    h = (int32_t)(((int64_t)src_w * s + (int64_t)src_h * c + G2D_FP_ONE - 1)
                  >> G2D_FP_BITS);
    *dst_w = (w < 1) ? 1 : w;
    *dst_h = (h < 1) ? 1 : h;
}

/* Whole-surface clockwise rotation map (canonical rotate semantics shared
 * with the argb_rotate GPU kernel).  Rotation around the surface centres,
 * written into the top-left bw x bh box of the destination:
 *
 *   u = floor((x*c14 + y*s14)/2^14) + cu,   c14/s14 = 14-bit cos/sin
 *   v = floor((-x*s14 + y*c14)/2^14) + cv
 *
 * where cu/cv place the rotated src centre on the content-box centre:
 *
 *   cu = round((sw-1)/2 - (dcx*c14 + dcy*s14)/2^28)
 *   cv = round((sh-1)/2 - (dcy*c14 - dcx*s14)/2^28)
 *
 * with dcx/dcy the 14-bit half-pixel centres of the content box.  Q15
 * coefficients: pu = 2*c14 etc., so the kernel's (pu*x + qu*y)>>15
 * reproduces the fixed-point formula exactly (arithmetic shift, no
 * truncation drift), and for 0/90/180/270 the map degenerates exactly to
 * the swap/keep right-angle coefficient sets. */
void g2d_map_rotate(int32_t src_w, int32_t src_h, int32_t degree,
                    int32_t bw, int32_t bh, g2d_map_t *m)
{
    int32_t c = g2d_cos_fp(degree);
    int32_t s = g2d_sin_fp(degree);
    int64_t dcx = ((int64_t)bw - 1) << (G2D_FP_BITS - 1);
    int64_t dcy = ((int64_t)bh - 1) << (G2D_FP_BITS - 1);

    m->pu = c << 1;
    m->qu = s << 1;
    m->pv = -(s << 1);
    m->qv = c << 1;
    /* (sw-1)/2 in 2^28 units is (sw-1) << 27 */
    m->cu = (int32_t)((((int64_t)(src_w - 1) << 27) - (dcx * c + dcy * s)
                       + (1 << 27)) >> 28);
    m->cv = (int32_t)((((int64_t)(src_h - 1) << 27) - (dcy * c - dcx * s)
                       + (1 << 27)) >> 28);
}

/* ------------------------------------------------------------------ */
/* GPU eligibility helpers                                             */
/* ------------------------------------------------------------------ */

/* The kernels' slice guard only tests the band START (H1 - qid*rows < 0
 * -> skip); a band that starts inside the surface but extends past H1
 * (removed: the kernels now clip the tail band and join the barrier, so
 * any nq works; the driver uses ceil(band_h/nq) with an in-kernel guard.)
 * Largest divisor of H that is <= nq, yields rows = H/nq >= 4 and
 * rows % 4 == 0, or 0 when no such divisor exists.  The rot90 kernel's
 * T-counter wraps every rows/4 passes (4 rows per pass), so a strip
 * (rows rows) must be an exact multiple of 4 rows for the wrap to land
 * on strip boundaries; trying smaller nq keeps e.g. 1080p (rows = 108
 * at nq = 10) on the fast path. */
static int g2d_fit_nq_rot90(int nq, int32_t H)
{
    if (nq > H)
        nq = H;
    while (nq >= 4) {
        if (H % nq == 0) {
            int32_t rows = H / nq;
            if (rows >= 4 && rows % 4 == 0)
                return nq;
        }
        nq--;
    }
    return 0;
}

int gpu_ok(int32_t w, int32_t h)
{
    /* a wedged V3D (timed-out 3D job, no reset path) declines every op at
     * the eligibility gate so the callers take their CPU path at once */
    return v3d_g2d_ready() && !v3d_g2d_wedged() && w > 0 && h > 0;
}

/* Return a strict integer power-of-two scale factor, or zero when the
 * source/destination pair is not an exact 2^n resize (n >= 1). */
static uint32_t gpu_pow2_scale_factor(int32_t src, int32_t dst)
{
    uint32_t ratio;

    if (src <= 0 || dst <= 0)
        return 0;
    if (src > dst) {
        if (src % dst != 0)
            return 0;
        ratio = (uint32_t)(src / dst);
    } else {
        if (dst % src != 0)
            return 0;
        ratio = (uint32_t)(dst / src);
    }
    if (ratio < 2u || (ratio & (ratio - 1u)) != 0)
        return 0;
    return ratio;
}

/* Validate a caller-provided physical base for the QPU's 32-bit TMU
 * addresses.  Returns the physical address usable by the kernels, or 0
 * when the canvas cannot run on the GPU (no phy supplied, or the address
 * fails the RAM-range validation gate).
 * The V3D page table uses the physical address's low 32 bits as its IOVA,
 * allowing the high DMA carve-outs on 8GB boards as long as the buffer
 * does not cross an IOVA wrap. */
uint32_t gpu_phys(ewokos_addr_t phys, size_t bytes)
{
    uint64_t iova;

    if (phys == 0)
        return 0;
    iova = (uint32_t)phys;
    if (iova == 0 || iova + bytes > (1ull << 32))
        return 0;                       /* IOVA wrap */
    if (!v3d_g2d_phy_valid(phys, bytes))
        return 0;
    return (uint32_t)phys;
}

int gpu_clip_rect(int32_t *x, int32_t *y, int32_t *w, int32_t *h,
                  int32_t surf_w, int32_t surf_h)
{
    int64_t x0 = *x < 0 ? 0 : *x;
    int64_t y0 = *y < 0 ? 0 : *y;
    int64_t x1 = (int64_t)*x + *w;          /* 64-bit: rect sums may overflow */
    int64_t y1 = (int64_t)*y + *h;

    if (x1 > surf_w)
        x1 = surf_w;
    if (y1 > surf_h)
        y1 = surf_h;
    if (x1 <= x0 || y1 <= y0)
        return 0;
    *x = (int32_t)x0;
    *y = (int32_t)y0;
    *w = (int32_t)(x1 - x0);
    *h = (int32_t)(y1 - y0);
    return 1;
}

/* The kernel evaluates the map with two signed 24x24 multiplies added
 * into a 32-bit register: the coefficients must fit 24 bits and the
 * largest |pu|*X + |qu|*Y product must not wrap 32 bits. */
int gpu_map_fits(const g2d_map_t *m, int64_t w, int64_t h)
{
    int64_t pu = m->pu, qu = m->qu, pv = m->pv, qv = m->qv;
    int64_t a, b, c, d;

    if (pu >= G2D_MAX_COEF || pu <= -G2D_MAX_COEF ||
        qu >= G2D_MAX_COEF || qu <= -G2D_MAX_COEF ||
        pv >= G2D_MAX_COEF || pv <= -G2D_MAX_COEF ||
        qv >= G2D_MAX_COEF || qv <= -G2D_MAX_COEF)
        return 0;
    a = pu < 0 ? -pu : pu;
    b = qu < 0 ? -qu : qu;
    c = pv < 0 ? -pv : pv;
    d = qv < 0 ? -qv : qv;
    if (a * w + b * h >= ((int64_t)1 << 30))
        return 0;
    if (c * w + d * h >= ((int64_t)1 << 30))
        return 0;
    return 1;
}

/* ------------------------------------------------------------------ */
/* GPU dispatch helpers                                                */
/* ------------------------------------------------------------------ */

/* vec4 fill of a clipped dst rect (argb_fill4 kernel): each lane stores
 * 16 bytes per TMU request - 4x the bytes of argb_fill's request-rate
 * bound loop.  Caller guarantees the 16-byte contract (see the gate in
 * gpu_fill_surface). */
static int gpu_fill4_surface(uint32_t phys, uint32_t *argb,
                             int32_t w, int32_t h,
                             int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                             uint32_t color, unsigned maint)
{
    uint32_t u[9];
    int32_t W4 = (x1 - x0) / 4;
    int32_t C = W4 / 16;
    int32_t V = W4 % 16;
    int32_t H = y1 - y0;
    int nq = v3d_g2d_num_qpus();
    int32_t rpq;
    unsigned flags;
    v3d_g2d_maint_t mr;

    if (V == 0) {       /* the tail chunk is the last full chunk */
        C--;
        V = 16;
    }
    if (nq > H)
        nq = H;
    rpq = (H + nq - 1) / nq;
    u[0] = color;
    u[1] = phys + (uint32_t)((int64_t)y0 * w + x0) * 4u;
    u[2] = (uint32_t)w * 4u;
    u[3] = (uint32_t)C;
    u[4] = (uint32_t)(V * 16);
    u[5] = (uint32_t)H;
    u[6] = (uint32_t)rpq;
    u[7] = (uint32_t)(rpq * w * 4);
    /* u8 = scratch: v3d_g2d_run appends the scratch physical base */
    flags = g2d_poll_flags(maint,
                           (uint64_t)(x1 - x0) * (uint32_t)H,
                           G2D_1MS_FILL4_PIXELS, nq);
    mr.src_phy = 0;     mr.src_span = 0;    /* fill: no source */
    mr.dst_phy = phys;  mr.dst_span = (size_t)w * (size_t)h * 4u;
    return v3d_g2d_run(g2d_qpu_argb_fill4, g2d_qpu_argb_fill4_n, u, 8,
                       nq, NULL, 0,
                       argb + (size_t)y0 * w,
                       (size_t)H * (size_t)w * 4u,
                       &mr, flags) == 0;
}

/* identity 1:1 copy of a clipped dst rect (argb_copy kernel): each lane
 * moves 16 bytes per vec4 TMU request.  (sx0, sy0) is the SOURCE pixel
 * the dst rect origin (x0, y0) maps to.  Caller guarantees the contract
 * checked by gpu_copy_eligible(). */
static int gpu_copy_surface(uint32_t src_phys, uint32_t *argb_src,
                            int32_t src_w, int32_t src_h,
                            uint32_t dst_phys, uint32_t *argb_dst,
                            int32_t dst_w, size_t dst_span,
                            int32_t sx0, int32_t sy0,
                            int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                            unsigned maint)
{
    uint32_t u[10];
    int32_t W4 = (x1 - x0) / 4;
    int32_t C = W4 / 16;
    int32_t V = W4 % 16;
    int32_t H = y1 - y0;
    int nq = v3d_g2d_num_qpus();
    int32_t rpq;
    v3d_g2d_maint_t mr;

    if (V == 0) {       /* the tail chunk is the last full chunk */
        C--;
        V = 16;
    }
    if (nq > H)
        nq = H;
    rpq = (H + nq - 1) / nq;
    u[0] = dst_phys + (uint32_t)((int64_t)y0 * dst_w + x0) * 4u;
    u[1] = src_phys + (uint32_t)((int64_t)sy0 * src_w + sx0) * 4u;
    u[2] = (uint32_t)dst_w * 4u;
    u[3] = (uint32_t)src_w * 4u;
    u[4] = (uint32_t)C;
    u[5] = (uint32_t)(V * 16);
    u[6] = (uint32_t)H;
    u[7] = (uint32_t)rpq;
    u[8] = (uint32_t)(rpq * dst_w * 4);
    u[9] = (uint32_t)(rpq * src_w * 4);
    /* u10 = scratch: v3d_g2d_run appends the scratch physical base */
    maint = g2d_poll_flags(maint,
                           (uint64_t)(x1 - x0) * (uint32_t)H,
                           G2D_1MS_COPY_PIXELS, nq);
    mr.src_phy = src_phys;
    mr.src_span = (size_t)src_w * (size_t)src_h * 4u;
    mr.dst_phy = dst_phys;      /* valid even when argb_dst is NULL (phy path) */
    mr.dst_span = dst_span;
    return v3d_g2d_run(g2d_qpu_argb_copy, g2d_qpu_argb_copy_n, u, 10,
                       nq, argb_src, (size_t)src_w * src_h * 4,
                       argb_dst ? argb_dst + (size_t)y0 * dst_w : NULL,
                       (size_t)H * (size_t)dst_w * 4,
                       &mr, maint) == 0;
}

/* argb_copy eligibility: unit 1:1 map with the source rect fully inside
 * the source (the copy kernel has no edge clamp), every walk 16-byte
 * aligned (vec4 accesses WRAP at 16-byte boundaries), the tail chunk's
 * <= 240-byte over-read still inside RAM, and a probed vec4-capable TMU.
 * The first decision is logged: a rejected gate looks identical to an
 * accepted one in the benchmark output otherwise. */
int gpu_copy_eligible(uint32_t src_phys, int32_t src_w, int32_t src_h,
                      int32_t sx0, int32_t sy0,
                      uint32_t dst_phys, int32_t dst_w,
                      int32_t x0, int32_t w, int32_t h)
{
    static int logged = 0;
    const char *why = NULL;
    int ok;

    if ((w & 3) || (x0 & 3) || (sx0 & 3))
        why = "rect not 4px aligned";
    else if ((src_w & 3) || (dst_w & 3))
        why = "row stride not 16B aligned";
    else if ((src_phys & 15u) || (dst_phys & 15u))
        why = "surface base not 16B aligned";
    else if (sx0 < 0 || sy0 < 0 || sx0 + w > src_w || sy0 + h > src_h)
        why = "src rect out of bounds";
    else if (!v3d_g2d_phy_valid((ewokos_addr_t)src_phys,
                                (size_t)src_w * src_h * 4u + 256u))
        why = "src over-read not RAM";
    ok = (why == NULL) && v3d_g2d_vec4_ok();
    if (!logged) {
        logged = 1;
        slog("g2d copy gate: %s (src=%08x dst=%08x sw=%d dw=%d x0=%d w=%d)\n",
             ok ? "ok" : (why ? why : "vec4 unsupported"),
             src_phys, dst_phys, (int)src_w, (int)dst_w, (int)x0, (int)w);
    }
    return ok;
}

/* constant-color fill of a clipped dst rect (argb_fill kernel);
 * phys = physical base of the surface, argb = its virtual address.
 * `maint` carries the caller's V3D_G2D_MAINT_* bits: a write-only fill
 * inside a larger GPU op bracket (the geom frame clear) passes 0 - the
 * fill never reads, and the op's later dispatches own the writeback. */
int gpu_fill_surface_m(uint32_t phys, uint32_t *argb,
                       int32_t w, int32_t h,
                       int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                       uint32_t color, unsigned maint)
{
    uint32_t u[16];
    int32_t g0 = x0 >> 4;
    int32_t g1 = (int32_t)(((uint32_t)x1 + 15u) >> 4);
    int32_t L = g1 - g0;
    int32_t band_h = y1 - y0;
    int full = ((w & 15) == 0 &&
                x0 == 0 && y0 == 0 && x1 == w && y1 == h);
    int nq, rows;
    unsigned flags;
    v3d_g2d_maint_t mr;

    if (w <= 0 || h <= 0 || x0 < 0 || y0 < 0 ||
        x1 <= x0 || y1 <= y0 || x1 > w || y1 > h)
        return 0;
    /* vec4 fast path: 16-byte-aligned walks only (surface stride, rect
     * origin and width in whole 4-pixel units) and a probed TMU.  The
     * first decision is logged - see gpu_copy_eligible. */
    {
        static int logged = 0;
        int align = ((w & 3) == 0 && (x0 & 3) == 0 &&
                     ((x1 - x0) & 3) == 0 && (phys & 15u) == 0);
        int vec4 = align ? v3d_g2d_vec4_ok() : 0;
        if (!logged) {
            logged = 1;
            slog("g2d fill4 gate: %s (w=%d x0=%d rw=%d phys=%08x)\n",
                 vec4 ? "ok" : (align ? "vec4 unsupported" : "not aligned"),
                 (int)w, (int)x0, (int)(x1 - x0), phys);
        }
        if (vec4)
            return gpu_fill4_surface(phys, argb, w, h, x0, y0, x1, y1,
                                     color, maint);
    }
    /* One dispatch covers the whole surface.  The legal V3D thread-end
     * sequence retires every QPU cleanly, so no 16 KiB batching or dummy
     * TMU transaction is needed. */
    nq = v3d_g2d_num_qpus();
    if (nq > band_h)
        nq = band_h;
    rows = (band_h + nq - 1) / nq;
    u[0] = color;
    u[1] = (uint32_t)(L - 1);      /* groups in the clipped rect row */
    u[2] = (uint32_t)(w * 4u);
    u[3] = (uint32_t)(y1 - 1);     /* final traversed row */
    u[4] = (uint32_t)(L * 64u - (uint32_t)w * 4u);  /* jump: L*64 - stride */
    u[5] = (uint32_t)(L * rows);   /* nominal iterations; kernel clips tail band */
    u[6] = phys + (uint32_t)((int64_t)y0 * w + g0 * 16) * 4u; /* band base */
    u[7] = (uint32_t)x0;
    u[8] = (uint32_t)x1;
    u[9] = (uint32_t)y0;
    u[10] = (uint32_t)y1;
    u[11] = (uint32_t)full;
    u[12] = (uint32_t)rows;
    u[13] = (uint32_t)(rows * (int32_t)w * 4);
    u[14] = v3d_g2d_scratch_phys();
    u[15] = 0u;
    flags = g2d_poll_flags(maint,
                           (uint64_t)L * 16u * (uint32_t)band_h,
                           G2D_1MS_FILL_PIXELS, nq);
    mr.src_phy = 0;     mr.src_span = 0;    /* fill: no source */
    mr.dst_phy = phys;  mr.dst_span = (size_t)w * (size_t)h * 4u;
    return v3d_g2d_run(g2d_qpu_argb_fill, g2d_qpu_argb_fill_n, u, 16,
                       nq, NULL, 0, argb,
                       (size_t)w * (size_t)h * 4u,
                       &mr, flags) == 0;
}

/* Standalone fill: full pre/post maintenance (the default contract). */
int gpu_fill_surface(uint32_t phys, uint32_t *argb,
                     int32_t w, int32_t h,
                     int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                     uint32_t color)
{
    return gpu_fill_surface_m(phys, argb, w, h, x0, y0, x1, y1, color,
                              V3D_G2D_MAINT_ALL);
}

/* affine blit of a clipped dst rect (argb_blit / argb_rotate kernel) */
static int gpu_affine_surface(const uint64_t *kcode, int knwords,
                              const g2d_map_t *m,
                              uint32_t src_phys, uint32_t *argb_src,
                              int32_t src_w, int32_t src_h,
                              uint32_t dst_phys, uint32_t *argb_dst,
                              int32_t dst_w, int32_t dst_h,
                              int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                              int no_clamp, unsigned maint)
{
    uint32_t u[25];
    int32_t g0 = x0 >> 4;
    int32_t g1 = (int32_t)(((uint32_t)x1 + 15u) >> 4);
    int32_t L = g1 - g0;
    int32_t band_h = y1 - y0;
    int nq = v3d_g2d_num_qpus();
    int32_t rows;
    v3d_g2d_maint_t mr;
    int full = ((dst_w & 15) == 0 &&
                x0 == 0 && y0 == 0 && x1 == dst_w && y1 == dst_h);

    if (dst_w <= 0 || dst_h <= 0 || x0 < 0 || y0 < 0 ||
        x1 <= x0 || y1 <= y0 || x1 > dst_w || y1 > dst_h)
        return 0;
    if (!gpu_map_fits(m, x1, y1))
        return 0;
    if (nq > band_h)
        nq = band_h;
    rows = g2d_qpu_rows(band_h, nq, dst_w * 4);
    u[0] = (uint32_t)m->pu;
    u[1] = (uint32_t)m->qu;
    u[2] = (uint32_t)m->pv;
    u[3] = (uint32_t)m->qv;
    u[4] = (uint32_t)m->cu;
    u[5] = (uint32_t)m->cv;
    u[6] = (uint32_t)(src_w - 1);
    u[7] = (uint32_t)(src_h - 1);
    u[8] = (uint32_t)src_w;
    u[9] = dst_phys + (uint32_t)((int64_t)y0 * dst_w + g0 * 16) * 4u;
    u[10] = src_phys;
    u[11] = (uint32_t)(L - 1);
    u[12] = (uint32_t)dst_w * 4u;
    u[13] = (uint32_t)(y1 - 1);
    u[14] = (uint32_t)(L * 64 - (uint32_t)dst_w * 4u);
    u[15] = (uint32_t)(L * rows);
    if (full) {
        /* whole-surface fast path: u16..u19 carry the incremental-map
         * constants (see the kernel header) */
        if (kcode == g2d_qpu_argb_scale_pow2) {
            uint32_t factor = gpu_pow2_scale_factor(src_w, dst_w);
            uint32_t down = (src_w > dst_w);
            u[16] = down ? (factor - 1u) * (uint32_t)src_w * 4u :
                          (uint32_t)dst_w;            /* row extra / x wrap */
            u[17] = down ? factor : 0u;       /* y step; zero selects up */
            u[18] = down ? 64u * factor : 16u;
            u[19] = __builtin_ctz(factor);    /* shift amount */
        } else {
            u[16] = (uint32_t)((int64_t)m->pu * dst_w - m->qu);  /* uxwrap */
            u[17] = (uint32_t)((int64_t)m->pv * dst_w - m->qv);  /* vxwrap */
            u[18] = (uint32_t)(m->pu << 4);                      /* pu16 */
            u[19] = (uint32_t)(m->pv << 4);                      /* pv16 */
        }
    } else {
        u[16] = (uint32_t)x0;
        u[17] = (uint32_t)x1;
        u[18] = (uint32_t)y0;
        u[19] = (uint32_t)y1;
    }
    u[20] = (uint32_t)full;
    u[21] = (uint32_t)rows;
    u[22] = (uint32_t)(rows * (int32_t)dst_w * 4);  /* rows_stride */
    u[23] = v3d_g2d_scratch_phys();                 /* out-of-rect write target */
    u[24] = (uint32_t)no_clamp;                     /* blit full-loop clamp skip */
    /* The kernel only writes the rect's rows [y0, y1): hand v3d_g2d_run
     * exactly that window so the per-dispatch footprint is just the
     * band (see the header LARGE-SURFACE BATCHING note). */
    if (kcode == g2d_qpu_argb_rotate)
        maint = g2d_poll_flags(maint,
                               (uint64_t)L * 16u * (uint32_t)band_h,
                               G2D_1MS_ROTATE_PIXELS, nq);
    else if (m->pu == 0 && m->qv == 0)
        maint = g2d_poll_flags(maint,
                               (uint64_t)L * 16u * (uint32_t)band_h,
                               G2D_1MS_ROT90_PIXELS, nq);
    else
        maint = g2d_poll_flags(maint,
                               (uint64_t)L * 16u * (uint32_t)band_h,
                               G2D_1MS_BLIT_PIXELS, nq);
    mr.src_phy = src_phys;
    mr.src_span = (size_t)src_w * (size_t)src_h * 4u;
    mr.dst_phy = dst_phys;      /* valid even when argb_dst is NULL (phy path) */
    mr.dst_span = (size_t)dst_w * (size_t)dst_h * 4u;
    return v3d_g2d_run(kcode, knwords, u, 25,
                       nq, argb_src, (size_t)src_w * src_h * 4,
                       argb_dst ? argb_dst + (size_t)y0 * dst_w : NULL,
                       (size_t)(y1 - y0) * (size_t)dst_w * 4,
                       &mr, maint) == 0;
}

/* clamped-edge blit (argb_blit kernel); no_clamp selects the clamp-free
 * full loop for whole-surface maps whose samples provably stay inside the
 * source (scale_to, right-angle rotate) */
static int gpu_blit_surface(const g2d_map_t *m,
                            uint32_t src_phys, uint32_t *argb_src,
                            int32_t src_w, int32_t src_h,
                            uint32_t dst_phys, uint32_t *argb_dst,
                            int32_t dst_w, int32_t dst_h,
                            int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                            int no_clamp, unsigned maint)
{
    return gpu_affine_surface(g2d_qpu_argb_blit, g2d_qpu_argb_blit_n, m,
                              src_phys, argb_src, src_w, src_h,
                              dst_phys, argb_dst, dst_w, dst_h,
                              x0, y0, x1, y1, no_clamp, maint);
}

/* whole-surface rotation (argb_rotate kernel): every destination pixel is
 * written - rotated content or transparent 0 - so dst may be any size
 * holding the rotated content box */
static int gpu_rotate_surface(const g2d_map_t *m,
                              uint32_t src_phys, uint32_t *argb_src,
                              int32_t src_w, int32_t src_h,
                              uint32_t dst_phys, uint32_t *argb_dst,
                              int32_t dst_w, int32_t dst_h)
{
    return gpu_affine_surface(g2d_qpu_argb_rotate, g2d_qpu_argb_rotate_n, m,
                              src_phys, argb_src, src_w, src_h,
                              dst_phys, argb_dst, dst_w, dst_h,
                              0, 0, dst_w, dst_h, 0, V3D_G2D_MAINT_ALL);
}

/* Destination tile side for large-surface rotation: a 256x256 tile's
 * source swath is at most ~(256*sqrt(2))^2 pixels (~0.5 MB at 45
 * degrees, the worst angle), so the tile's reads and writes both stay
 * cache-sized.  Multiple of 16 so only the last tile column/row is
 * ragged (the kernels' per-lane rect gate covers those). */
#define G2D_ROT_TILE 256

/* Rotate in 2D destination tiles (see the header LARGE-SURFACE BATCHING
 * note).  The map is evaluated at absolute destination pixels and the
 * rect path of both affine kernels is exact per tile, so tiling needs
 * no kernel support.  Back-to-back tiles share one cache-maintenance
 * bracket like the band loops (first tile PRE, last tile POST) and one
 * dispatch-lock bracket (no foreign op between tiles). */
static int gpu_rotate_tiled(const uint64_t *kcode, int knwords,
                            const g2d_map_t *m,
                            uint32_t src_phys, uint32_t *argb_src,
                            int32_t src_w, int32_t src_h,
                            uint32_t dst_phys, uint32_t *argb_dst,
                            int32_t dst_w, int32_t dst_h, int no_clamp)
{
    int32_t x0, y0, x1, y1;
    int ok = 1;

    v3d_g2d_op_begin();
    for (y0 = 0; y0 < dst_h && ok; y0 = y1) {
        y1 = (dst_h - y0 < G2D_ROT_TILE) ? dst_h : y0 + G2D_ROT_TILE;
        for (x0 = 0; x0 < dst_w; x0 = x1) {
            unsigned maint = 0;

            x1 = (dst_w - x0 < G2D_ROT_TILE) ? dst_w : x0 + G2D_ROT_TILE;
            if (x0 == 0 && y0 == 0)
                maint |= V3D_G2D_MAINT_PRE;
            if (x1 >= dst_w && y1 >= dst_h)
                maint |= V3D_G2D_MAINT_POST;
            if (!gpu_affine_surface(kcode, knwords, m,
                                    src_phys, argb_src, src_w, src_h,
                                    dst_phys, argb_dst, dst_w, dst_h,
                                    x0, y0, x1, y1, no_clamp, maint)) {
                ok = 0;
                break;
            }
        }
    }
    v3d_g2d_op_end();
    return ok;
}

/* dedicated 90/270 rotation (argb_rot90 kernel): the traversal reads the
 * source CONTIGUOUSLY (one 64 B line per group, streamed down column
 * strips) and strides only the WRITES (fire-and-forget through the
 * combiner), with every lane's write address strictly ascending - the
 * affine path instead reads 16 stride-apart lines per group (measured
 * ~7.7x slower on the Pi 5 at 720p).  One kernel serves both directions
 * via signed uniform deltas:
 *   90 CW : outer column groups ascend, inner rows DESCEND
 *   270 CW: outer column groups descend, inner rows ASCEND
 * Eligibility: exact-size destination and band rows >= 4 (single wrap
 * per 4-group block) with rows % 4 == 0 (the kernel unrolls 4 rows per
 * pass, so the T-counter wrap only lands on strip boundaries when the
 * strip height is a multiple of 4).  A partial final source-column group
 * is masked through scratch for 90 CW; 270 CW retains the aligned-width
 * requirement because it traverses column groups in reverse order. */
int gpu_rot90_rect(uint32_t src_phys, uint32_t *argb_src,
                   int32_t src_w, int32_t src_h, int32_t src_stride,
                   uint32_t dst_phys, uint32_t *argb_dst,
                   int32_t dst_w, int32_t dst_h, int32_t dst_stride, int rot)
{
    uint32_t u[18];
    int32_t L = (src_w + 15) >> 4;
    int32_t rows, ss, ds;
    int nq;
    int r90 = (rot == 90);
    unsigned flags;
    v3d_g2d_maint_t mr;

    if (src_w < 16 || src_h < 4 || (!r90 && (src_w & 15) != 0))
        return 0;
    if (dst_w != src_h || dst_h != src_w)
        return 0;                      /* exact rotated size only */
    if (src_stride < src_w * 4 || dst_stride < dst_w * 4 ||
        (src_stride & 3) != 0 || (dst_stride & 3) != 0)
        return 0;
    nq = g2d_fit_nq_rot90(v3d_g2d_num_qpus(), src_h);
    if (nq == 0)
        return 0;
    rows = src_h / nq;
    /* the kernel addresses per lane (32-bit TMU reads/writes), so the
     * row strides are free: a sub-rect of a wider source (base already
     * offset to the rect's top-left) and a pitched destination (the
     * scan-out) walk exactly like a packed surface */
    ss = src_stride;
    ds = dst_stride;
    u[0] = src_phys;                                  /* PHYSICAL address */
    u[1] = dst_phys;                                  /* PHYSICAL address */
    u[2] = (uint32_t)((int64_t)rows * ss);            /* read band pitch */
    u[3] = r90 ? (uint32_t)(((int64_t)rows - 1) * ss) /* read phase */
               : (uint32_t)((int64_t)(L - 1) * 64);
    u[4] = r90 ? (uint32_t)(-(int64_t)ss) : (uint32_t)ss;   /* rd_inner */
    u[5] = (uint32_t)(r90 ? ((int64_t)rows * ss + 64)      /* rd_wrap */
                          : -((int64_t)rows * ss + 64));
    u[6] = (uint32_t)(r90 ? -((int64_t)rows * 4)           /* write pitch */
                          : (int64_t)rows * 4);
    u[7] = r90 ? (uint32_t)(((int64_t)src_h - rows) * 4)   /* write phase */
               : (uint32_t)(((int64_t)src_w - 1 -
                             (int64_t)(L - 1) * 16) * ds); /* y' = W-1-c, c starts at (L-1)*16 */
    u[8] = (uint32_t)((int64_t)16 * ds - ((int64_t)rows - 1) * 4 - 4);
    u[9] = (uint32_t)(rows - 1);
    u[10] = (uint32_t)((int64_t)rows * L / 4);         /* blocks per QPU */
    u[11] = v3d_g2d_scratch_phys();                    /* final-block reads */
    u[12] = (uint32_t)nq;
    u[13] = (uint32_t)rows;
    u[14] = 16u;                                       /* block write delta */
    u[15] = (uint32_t)(r90 ? (int64_t)ds : -(int64_t)ds);   /* eidx coeff */
    u[16] = (uint32_t)(src_w - (L - 1) * 16);          /* last-group lanes */
    u[17] = (uint32_t)(L - 1);                         /* last group index */
    flags = g2d_poll_flags(V3D_G2D_MAINT_ALL,
                           (uint64_t)L * 16u * (uint32_t)src_h,
                           G2D_1MS_ROT90_PIXELS, nq);
    mr.src_phy = src_phys;
    mr.src_span = (size_t)(src_h - 1) * (size_t)ss + (size_t)src_w * 4u;
    mr.dst_phy = dst_phys;
    mr.dst_span = (size_t)(dst_h - 1) * (size_t)ds + (size_t)dst_w * 4u;
    return v3d_g2d_run(g2d_qpu_argb_rot90, g2d_qpu_argb_rot90_n, u, 18,
                       nq, argb_src, mr.src_span,
                       argb_dst, mr.dst_span,
                       &mr, flags) == 0;
}

int gpu_rot90_surface(uint32_t src_phys, uint32_t *argb_src,
                      int32_t src_w, int32_t src_h,
                      uint32_t dst_phys, uint32_t *argb_dst,
                      int32_t dst_w, int32_t dst_h, int rot)
{
    return gpu_rot90_rect(src_phys, argb_src, src_w, src_h, src_w * 4,
                          dst_phys, argb_dst, dst_w, dst_h, dst_w * 4, rot);
}

/* alpha blend of a clipped dst rect (argb_alpha kernel): the blend is
 * done entirely on the GPU - two TMU read streams (mapped src sample and
 * the real dst pixel), per-channel (s*sa + d*(255-sa)) >> 8 with the
 * over-alpha, written back through the TMU.  The ROT_0 map has qu = pv =
 * 0, so the kernel only loads (pu,cu,qv,cv). */
static int gpu_alpha_surface(const g2d_map_t *m, uint8_t alpha,
                             uint32_t src_phys, uint32_t *argb_src,
                             int32_t src_w, int32_t src_h,
                             uint32_t dst_phys, uint32_t *argb_dst,
                             int32_t dst_w, int32_t dst_h,
                             int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                             unsigned maint)
{
    uint32_t u[24];
    int32_t g0 = x0 >> 4;
    int32_t g1 = (int32_t)(((uint32_t)x1 + 15u) >> 4);
    int32_t L = g1 - g0;
    int32_t band_h = y1 - y0;
    int nq = v3d_g2d_num_qpus();
    int32_t rows;
    v3d_g2d_maint_t mr;
    /* full: dst rect covers the whole surface AND dst_w % 16 == 0.  The
     * kernel then branches to loop_full, which drops the write gate, the
     * dst-read gate and the per-pixel map (incremental ux/vy walk with
     * u13/u14 repurposed as (pu*16, pu*16*L)).  For a whole-dst ROT_0 map
     * the samples never leave [0,sw1]x[0,sh1], so the clamps are skipped
     * too - see argb_alpha.qpu. */
    int full = ((dst_w & 15) == 0 &&
                x0 == 0 && y0 == 0 && x1 == dst_w && y1 == dst_h);

    /* The kernel's dst-read stream is rect-gated (out-of-rect lanes read
     * their lane-private scratch word), so any dst width works - no
     * 16-pixel alignment requirement. */
    if (dst_w <= 0 || dst_h <= 0 || x0 < 0 || y0 < 0 ||
        x1 <= x0 || y1 <= y0 || x1 > dst_w || y1 > dst_h || alpha == 0)
        return 0;
    if (!gpu_map_fits(m, x1, y1))
        return 0;
    if (nq > band_h)
        nq = band_h;
    rows = g2d_qpu_rows(band_h, nq, dst_w * 4);
    u[0] = (uint32_t)m->pu;
    u[1] = (uint32_t)m->cu;
    u[2] = (uint32_t)m->qv;
    u[3] = (uint32_t)m->cv;
    u[4] = (uint32_t)(src_w - 1);
    u[5] = (uint32_t)(src_h - 1);
    u[6] = (uint32_t)src_w;
    u[7] = dst_phys + (uint32_t)((int64_t)y0 * dst_w + g0 * 16) * 4u;
    u[8] = src_phys;
    u[9] = (uint32_t)(L - 1);
    u[10] = (uint32_t)(y1 - 1);
    u[11] = alpha;
    u[12] = (uint32_t)(L * rows);   /* nominal n; kernel clips tail band */
    u[13] = full ? (uint32_t)((int64_t)m->pu * 16)
                 : (uint32_t)x0;             /* full: pu16 */
    u[14] = full ? (uint32_t)((int64_t)m->pu * 16 * L)
                 : (uint32_t)x1;             /* full: pu*16*L (pu*W) */
    u[15] = (uint32_t)y0;
    u[16] = (uint32_t)y1;
    u[17] = 16u;
    u[18] = (uint32_t)(L * 64 - dst_w * 4);   /* jump: L*64 - dst stride */
    u[19] = 255u;
    u[20] = (uint32_t)rows;
    u[21] = (uint32_t)(rows * (int32_t)dst_w * 4); /* rows * stride (bytes) */
    u[22] = v3d_g2d_scratch_phys();                 /* out-of-rect write target */
    u[23] = (uint32_t)full;
    /* dst window = the rect's rows only (see the affine helper):
     * banded big-surface blends dispatch one band at a time. */
    maint = g2d_poll_flags(maint,
                           (uint64_t)L * 16u * (uint32_t)band_h,
                           G2D_1MS_ALPHA_PIXELS, nq);
    mr.src_phy = src_phys;
    mr.src_span = (size_t)src_w * (size_t)src_h * 4u;
    mr.dst_phy = dst_phys;
    mr.dst_span = (size_t)dst_w * (size_t)dst_h * 4u;
    return v3d_g2d_run(g2d_qpu_argb_alpha, g2d_qpu_argb_alpha_n, u, 24,
                       nq, argb_src, (size_t)src_w * src_h * 4,
                       argb_dst + (size_t)y0 * dst_w,
                       (size_t)(y1 - y0) * (size_t)dst_w * 4,
                       &mr, maint) == 0;
}

/* ------------------------------------------------------------------ */
/* whole-operation dispatch: batching policy and kernel choice          */
/* ------------------------------------------------------------------ */

/* Identity 1:1 rect copy (argb_copy kernel) over the whole rect
 * [rx,rx1) x [ry,ry1), banded past the large-surface cliff. */
int gpu_copy_op(uint32_t src_phys, uint32_t *argb_src,
                int32_t src_w, int32_t src_h,
                uint32_t dst_phys, uint32_t *argb_dst, int32_t surf_w,
                int32_t csx, int32_t csy,
                int32_t rx, int32_t ry, int32_t rx1, int32_t ry1,
                size_t dst_bytes)
{
    int32_t band, y, next;

    if (dst_bytes <= G2D_BIG_SURFACE)
        return gpu_copy_surface(src_phys, argb_src, src_w, src_h,
                                dst_phys, argb_dst, surf_w, dst_bytes,
                                csx, csy, rx, ry, rx1, ry1,
                                V3D_G2D_MAINT_ALL);
    /* past the cliff: same banding as the blit path (rows are
     * independent, bands never touch each other); one lock bracket so
     * no foreign op lands between the bands */
    band = g2d_band_rows(surf_w);
    v3d_g2d_op_begin();
    for (y = ry; y < ry1; y = next) {
        next = (ry1 - y < band) ? ry1 : y + band;
        if (!gpu_copy_surface(src_phys, argb_src, src_w, src_h,
                              dst_phys, argb_dst, surf_w, dst_bytes,
                              csx, csy + (y - ry), rx, y, rx1, next,
                              g2d_band_maint(y, next, ry, ry1))) {
            v3d_g2d_op_end();
            return 0;
        }
    }
    v3d_g2d_op_end();
    return 1;
}

/* Copy of the source through m into the clipped dst rect [rx,rx1) x
 * [ry,ry1) (argb_blit kernel), banded past the large-surface cliff: the
 * ROT_0 map is row independent, so bands never touch each other's rows. */
int gpu_blit_op(const g2d_map_t *m,
                uint32_t src_phys, uint32_t *argb_src,
                int32_t src_w, int32_t src_h,
                uint32_t dst_phys, uint32_t *argb_dst,
                int32_t surf_w, int32_t surf_h,
                int32_t rx, int32_t ry, int32_t rx1, int32_t ry1,
                size_t dst_bytes)
{
    int32_t band, y, next;

    if (dst_bytes <= G2D_BIG_SURFACE)
        return gpu_blit_surface(m, src_phys, argb_src, src_w, src_h,
                                dst_phys, argb_dst, surf_w, surf_h,
                                rx, ry, rx1, ry1, 0, V3D_G2D_MAINT_ALL);
    band = g2d_band_rows(surf_w);
    v3d_g2d_op_begin();
    for (y = ry; y < ry1; y = next) {
        next = (ry1 - y < band) ? ry1 : y + band;
        if (!gpu_blit_surface(m, src_phys, argb_src, src_w, src_h,
                              dst_phys, argb_dst, surf_w, surf_h,
                              rx, y, rx1, next, 0,
                              g2d_band_maint(y, next, ry, ry1))) {
            v3d_g2d_op_end();
            return 0;
        }
    }
    v3d_g2d_op_end();
    return 1;
}

/* Source-over blend of the source through m into the clipped dst rect
 * [rx,rx1) x [ry,ry1) (argb_alpha kernel), banded past the large-surface
 * cliff: the blend only reads/writes the band's own dst rows, so
 * sequential bands compose correctly. */
int gpu_alpha_op(const g2d_map_t *m, uint8_t alpha,
                 uint32_t src_phys, uint32_t *argb_src,
                 int32_t src_w, int32_t src_h,
                 uint32_t dst_phys, uint32_t *argb_dst,
                 int32_t dst_w, int32_t dst_h,
                 int32_t rx, int32_t ry, int32_t rx1, int32_t ry1,
                 size_t dst_bytes)
{
    int32_t band, y, next;

    if (dst_bytes <= G2D_BIG_SURFACE)
        return gpu_alpha_surface(m, alpha, src_phys, argb_src, src_w, src_h,
                                 dst_phys, argb_dst, dst_w, dst_h,
                                 rx, ry, rx1, ry1, V3D_G2D_MAINT_ALL);
    band = g2d_band_rows(dst_w);
    v3d_g2d_op_begin();
    for (y = ry; y < ry1; y = next) {
        next = (ry1 - y < band) ? ry1 : y + band;
        if (!gpu_alpha_surface(m, alpha, src_phys, argb_src, src_w, src_h,
                               dst_phys, argb_dst, dst_w, dst_h,
                               rx, y, rx1, next,
                               g2d_band_maint(y, next, ry, ry1))) {
            v3d_g2d_op_end();
            return 0;
        }
    }
    v3d_g2d_op_end();
    return 1;
}

/* Constant-colour source-over fill (argb_alpha kernel through a zero map).
 *
 * The alpha kernel is a blend of a mapped SOURCE SAMPLE over dst; there is
 * no fill-flavoured variant, so the constant colour is served from a
 * GPU-visible 16x16 block in sys_dma memory filled with the colour (opaque
 * alpha byte) and the map is all zeros: u = v = 0 for every destination
 * pixel, so every lane samples pixel (0,0) of the block and the kernel's
 * global alpha uniform carries the fill's alpha.  Whether the kernel
 * folds the source alpha in (sa' = (S.a*alpha)>>8, as the V3D 4.2
 * generator does) or uses the uniform alone, an opaque source byte makes
 * the effective alpha the fill's alpha.
 * The block is NOCACHE on the ARM side (dma window, no dcache work) but
 * the V3D L2T may still hold its lines from the previous fill colour, so
 * it is reported as the dispatch's source extent: the PRE walk's hull then
 * covers it (the POST walk already spans the sys_dma TMU scratch, so the
 * span is no wider than today's).
 *
 * The block is single-instance: the colour write and the dispatch(es) of
 * one fill run under _fill_alpha_lock, so two workers' fills cannot
 * interleave a recolour between a banded fill's bands.  v3d_g2d_run takes
 * its own lock inside - fill lock -> run lock only, never the reverse.
 * A pthread_mutex for the same reason as _v3d_run_lock: it is held
 * across the dispatch, which may park on the CSD_DONE irq. */
#define G2D_FILL_SRC_W 16
#define G2D_FILL_SRC_H 16

static pthread_mutex_t _fill_alpha_lock = PTHREAD_MUTEX_INITIALIZER;
static uint32_t *_fill_src;          /* dma window vaddr, 16x16 ARGB */
static uint32_t _fill_src_phys;      /* its V3D IOVA, 0 until allocated */

static int gpu_fill_src_ready(void)
{
    ewokos_addr_t v, p;
    size_t bytes = (size_t)G2D_FILL_SRC_W * G2D_FILL_SRC_H * 4u;

    if (_fill_src_phys != 0)
        return 1;
    v = dma_alloc((uint32_t)bytes);
    if (v == 0)
        return 0;
    p = dma_phy_addr(v);
    if (gpu_phys(p, bytes) == 0) {
        slog("g2d fill_alpha: source block not GPU-visible (phy=%llx)\n",
             (unsigned long long)p);
        return 0;
    }
    _fill_src = (uint32_t *)(uintptr_t)v;
    _fill_src_phys = (uint32_t)p;
    return 1;
}

int gpu_fill_alpha_op(uint32_t dst_phys, uint32_t *argb_dst,
                      int32_t dst_w, int32_t dst_h,
                      int32_t rx, int32_t ry, int32_t rx1, int32_t ry1,
                      uint32_t color)
{
    g2d_map_t m;
    uint8_t alpha = (uint8_t)(color >> 24);
    uint32_t src = 0xff000000u | (color & 0x00ffffffu);
    int ok, i;

    if (alpha == 0)
        return 1;                        /* nothing to blend */
    memset(&m, 0, sizeof(m));            /* every lane samples (0,0) */

    pthread_mutex_lock(&_fill_alpha_lock);
    ok = gpu_fill_src_ready();
    if (ok) {
        for (i = 0; i < G2D_FILL_SRC_W * G2D_FILL_SRC_H; i++)
            _fill_src[i] = src;
        __asm__ __volatile__("dsb sy");  /* block -> DRAM before dispatch */
        ok = gpu_alpha_op(&m, alpha, _fill_src_phys, _fill_src,
                          G2D_FILL_SRC_W, G2D_FILL_SRC_H,
                          dst_phys, argb_dst, dst_w, dst_h,
                          rx, ry, rx1, ry1,
                          (size_t)dst_w * (size_t)dst_h * 4u);
    }
    pthread_mutex_unlock(&_fill_alpha_lock);
    return ok;
}

/* Filled triangle (argb_triangle kernel).
 *
 * The three edge half-planes e_i = A_i*y + B_i*x + C_i (inside = all
 * e_i >= 0) are built here with the doubled + asymmetric half-pixel bias
 * that reproduces the CPU scanline's iround(xl)..iround(xr) span exactly
 * (k+0.5 ties round half up): A and B are doubled so the 0.5px outward
 * shift becomes an integer folded into C - (B>0 left edge) 2C+B-1 strict,
 * (B<0 right edge) 2C-B inclusive, (B==0 horizontal) 2C.  The kernel
 * walks these incrementally and clamps every write to px < dst_w, so a
 * triangle pixel is bit-identical to the same colour laid down by
 * gpu_fill_alpha_op and the covered set matches arch_g2d_fill_triangle. */
static void tri_edges(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                      int32_t x2, int32_t y2, int32_t out[9])
{
    int32_t xs[3], ys[3], cx, cy, cp;
    int i, bad = 0;

    xs[0] = x0; ys[0] = y0;
    xs[1] = x1; ys[1] = y1;
    xs[2] = x2; ys[2] = y2;
    cx = (x0 + x1 + x2) / 3;
    cy = (y0 + y1 + y2) / 3;
    for (i = 0; i < 3; i++) {
        int32_t xi = xs[i], yi = ys[i];
        int32_t xn = xs[(i + 1) % 3], yn = ys[(i + 1) % 3];
        out[i * 3 + 0] = xn - xi;                         /* A = dx */
        out[i * 3 + 1] = -(yn - yi);                      /* B = -dy */
        out[i * 3 + 2] = (yn - yi) * xi - (xn - xi) * yi; /* C */
        if (out[i * 3 + 0] * cy + out[i * 3 + 1] * cx +
            out[i * 3 + 2] < 0)
            bad = 1;
    }
    if (bad)
        for (i = 0; i < 9; i++)
            out[i] = -out[i];
    for (i = 0; i < 3; i++) {
        int32_t A = out[i * 3 + 0], B = out[i * 3 + 1], C = out[i * 3 + 2];
        if (B > 0)      cp = 2 * C + B - 1;
        else if (B < 0) cp = 2 * C - B;
        else            cp = 2 * C;
        out[i * 3 + 0] = 2 * A;
        out[i * 3 + 1] = 2 * B;
        out[i * 3 + 2] = cp;
    }
}

/* One dispatch of the triangle kernel over the row band [y0,y1): nq QPUs
 * banded by qid, each walking `rows` rows from y0+qid*rows (the tail band
 * is clipped to y1-1 inside the kernel).  The edge constants Ea/Eb/Ec are
 * re-evaluated at this band's y0 so the incremental walk starts exact.
 * There is no source stream - the colour is a uniform - so the maint hull
 * covers the dst canvas only. */
static int gpu_fill_triangle_surface(const int32_t e[9], uint32_t color,
                                     uint32_t dst_phys, uint32_t *argb_dst,
                                     int32_t dst_w, int32_t dst_h,
                                     int32_t X0, int32_t L,
                                     int32_t y0, int32_t y1,
                                     unsigned maint)
{
    uint32_t u[21];
    int32_t stride = dst_w * 4;
    int32_t band_h = y1 - y0;
    int nq = v3d_g2d_num_qpus();
    int32_t rows;
    uint8_t a = (uint8_t)(color >> 24);
    v3d_g2d_maint_t mr;

    if (nq > band_h)
        nq = band_h;
    rows = g2d_qpu_rows(band_h, nq, stride);
    u[0] = (uint32_t)e[0];
    u[1] = (uint32_t)e[3];
    u[2] = (uint32_t)e[6];
    u[3] = (uint32_t)e[1];
    u[4] = (uint32_t)e[4];
    u[5] = (uint32_t)e[7];
    /* Ea_i = A_i*y0 + B_i*X0 + C_i at this band's top-left group origin */
    u[6] = (uint32_t)((int64_t)e[0] * y0 + (int64_t)e[1] * X0 + e[2]);
    u[7] = (uint32_t)((int64_t)e[3] * y0 + (int64_t)e[4] * X0 + e[5]);
    u[8] = (uint32_t)((int64_t)e[6] * y0 + (int64_t)e[7] * X0 + e[8]);
    u[9] = 0xff000000u | (color & 0x00ffffffu);
    u[10] = (a == 0xff) ? 256u : (uint32_t)a;
    u[11] = dst_phys + (uint32_t)((int64_t)y0 * dst_w + X0) * 4u;
    u[12] = (uint32_t)(L - 1);
    u[13] = (uint32_t)(y1 - 1);                  /* H1: band's last row */
    u[14] = (uint32_t)(L * 64 - stride);         /* jump: L*64 - stride */
    u[15] = (uint32_t)y0;
    u[16] = (uint32_t)rows;
    u[17] = (uint32_t)(rows * stride);           /* rows * stride (bytes) */
    u[18] = v3d_g2d_scratch_phys();              /* out-of-shape lane sink */
    u[19] = 255u;
    u[20] = (uint32_t)(dst_w - 1 - X0);          /* Wlim1: px < dst_w clamp */
    maint = g2d_poll_flags(maint,
                           (uint64_t)L * 16u * (uint32_t)band_h,
                           G2D_1MS_ALPHA_PIXELS, nq);
    mr.src_phy = 0;
    mr.src_span = 0;
    mr.dst_phy = dst_phys;
    mr.dst_span = (size_t)dst_w * (size_t)dst_h * 4u;
    return v3d_g2d_run(g2d_qpu_argb_triangle, g2d_qpu_argb_triangle_n,
                       u, 21, nq, NULL, 0,
                       argb_dst + (size_t)y0 * dst_w,
                       (size_t)band_h * (size_t)dst_w * 4,
                       &mr, maint) == 0;
}

int gpu_fill_triangle_op(uint32_t dst_phys, uint32_t *argb_dst,
                         int32_t dst_w, int32_t dst_h,
                         int32_t x1, int32_t y1, int32_t x2, int32_t y2,
                         int32_t x3, int32_t y3, uint32_t color)
{
    int32_t e[9];
    int32_t xmin, xmax, ymin, ymax, X0, L, yend;
    int32_t band, y, next;
    size_t dst_bytes;
    uint8_t a = (uint8_t)(color >> 24);

    if (a == 0)
        return 1;                        /* nothing to blend */
    if (dst_w <= 0 || dst_h <= 0)
        return 0;
    /* clip the vertex bbox to the surface; the kernel's right-edge clamp
     * keeps the 16-pixel-group traversal inside a non-aligned width. */
    xmin = x1 < x2 ? (x1 < x3 ? x1 : x3) : (x2 < x3 ? x2 : x3);
    xmax = x1 > x2 ? (x1 > x3 ? x1 : x3) : (x2 > x3 ? x2 : x3);
    ymin = y1 < y2 ? (y1 < y3 ? y1 : y3) : (y2 < y3 ? y2 : y3);
    ymax = y1 > y2 ? (y1 > y3 ? y1 : y3) : (y2 > y3 ? y2 : y3);
    if (xmin < 0) xmin = 0;
    if (ymin < 0) ymin = 0;
    if (xmax > dst_w - 1) xmax = dst_w - 1;
    if (ymax > dst_h - 1) ymax = dst_h - 1;
    if (xmin > xmax || ymin > ymax)
        return 1;                        /* fully off-surface: no-op */

    tri_edges(x1, y1, x2, y2, x3, y3, e);
    X0 = xmin & ~15;                     /* align_down(xmin,16) */
    L = ((xmax + 16) >> 4) - (X0 >> 4);  /* ceil((xmax+1)/16) - X0/16 */
    yend = ymax + 1;
    dst_bytes = (size_t)dst_w * (size_t)dst_h * 4u;

    if (dst_bytes <= G2D_BIG_SURFACE)
        return gpu_fill_triangle_surface(e, color, dst_phys, argb_dst,
                                         dst_w, dst_h, X0, L,
                                         ymin, yend, V3D_G2D_MAINT_ALL);
    /* past the cliff: the rows are independent (each band re-seeds its
     * edges at its own y0), so band like the alpha blend; one lock
     * bracket so no foreign op lands between the bands. */
    band = g2d_band_rows(dst_w);
    v3d_g2d_op_begin();
    for (y = ymin; y < yend; y = next) {
        next = (yend - y < band) ? yend : y + band;
        if (!gpu_fill_triangle_surface(e, color, dst_phys, argb_dst,
                                       dst_w, dst_h, X0, L,
                                       y, next,
                                       g2d_band_maint(y, next, ymin, yend))) {
            v3d_g2d_op_end();
            return 0;
        }
    }
    v3d_g2d_op_end();
    return 1;
}

/* Whole-destination scale through the caller's corner-preserving map. */
int gpu_scale_op(const g2d_map_t *m,
                 uint32_t src_phys, uint32_t *argb_src,
                 int32_t src_w, int32_t src_h,
                 uint32_t dst_phys, uint32_t *argb_dst,
                 int32_t dst_w, int32_t dst_h)
{
    const uint64_t *kcode = g2d_qpu_argb_blit;
    int knwords = g2d_qpu_argb_blit_n;
    uint32_t ratio_x = gpu_pow2_scale_factor(src_w, dst_w);
    uint32_t ratio_y = gpu_pow2_scale_factor(src_h, dst_h);
    int32_t band, y, next;

    if ((dst_w & 15) == 0 && ratio_x != 0 && ratio_x == ratio_y &&
        src_w > dst_w) {
        /* downscale only: the scale_pow2 walk (group step + row extra)
         * beats the general blit loop on the Pi 5 (~800 vs ~940
         * cyc/group).  The up walk is NOT used: at 2x up its 16 lanes read
         * only 8 distinct source words (two lanes per address, plus the
         * rewind), and that duplicate-address pattern measures ~3.6x
         * slower than the blit loop on real V3D.  Upscales keep the blit
         * kernel (Q15 map, clamp-free loop - the pow2 up map stays
         * in-bounds), the same path the fractional upscale benches hit. */
        kcode = g2d_qpu_argb_scale_pow2;
        knwords = g2d_qpu_argb_scale_pow2_n;
    } else if ((dst_w & 15) == 0 && m->qu == 0 && m->pv == 0 &&
               dst_w >= src_w && dst_h >= src_h &&
               (dst_w > src_w || dst_h > src_h) &&
               (size_t)dst_w * dst_h * 4 <= G2D_BIG_SURFACE) {
        /* Non-downscaling ROT_0 whole-surface scale: run the shared
         * single-pass 4-tap bilinear kernel so the g2dd scale op and the
         * render-scale upscale apply ONE identical smooth filter (the same
         * Q15 map the nearest blit uses, just interpolated between the grid
         * points instead of snapping to them).  Nearest leaves blocky
         * staircase edges on upscale; the old nearest+gaussian softener cost
         * extra dispatches and over-blurred.  Bilinear is one dispatch and
         * needs no scratch drain.  Gated to the full-surface path because the
         * kernel consumes the u16..u19 incremental-map constants. */
        kcode = g2d_qpu_argb_scale_bilinear;
        knwords = g2d_qpu_argb_scale_bilinear_n;
    }
    if ((size_t)dst_w * dst_h * 4 <= G2D_BIG_SURFACE)
        return gpu_affine_surface(kcode, knwords, m,
                                  src_phys, argb_src, src_w, src_h,
                                  dst_phys, argb_dst, dst_w, dst_h,
                                  0, 0, dst_w, dst_h, 1,
                                  V3D_G2D_MAINT_ALL);
    /* destination image memory past the cliff: scale in horizontal bands.
     * The scale_pow2 walk is only proven for whole-surface dispatches
     * (u16..u19 incremental constants), so the banded path falls back to
     * the rect-safe argb_blit kernel. */
    kcode = g2d_qpu_argb_blit;
    knwords = g2d_qpu_argb_blit_n;
    band = g2d_band_rows(dst_w);
    v3d_g2d_op_begin();
    for (y = 0; y < dst_h; y = next) {
        next = (dst_h - y < band) ? dst_h : y + band;
        if (!gpu_affine_surface(kcode, knwords, m,
                                src_phys, argb_src, src_w, src_h,
                                dst_phys, argb_dst, dst_w, dst_h,
                                0, y, dst_w, next, 0,
                                g2d_band_maint(y, next, 0, dst_h))) {
            v3d_g2d_op_end();
            return 0;
        }
    }
    v3d_g2d_op_end();
    return 1;
}

/* Whole-surface rotation through m into the bw x bh content box of the
 * dst_w x dst_h destination, tiled past the large-surface cliff. */
int gpu_rotate_op(const g2d_map_t *m, int32_t rot, int32_t bw, int32_t bh,
                  uint32_t src_phys, uint32_t *argb_src,
                  int32_t src_w, int32_t src_h,
                  uint32_t dst_phys, uint32_t *argb_dst,
                  int32_t dst_w, int32_t dst_h)
{
    size_t dst_bytes = (size_t)dst_w * (size_t)dst_h * 4u;

    /* Exact right-angle maps stay inside the rotated content box, so the
     * transparent-outside test in argb_rotate is unnecessary.  Dispatch the
     * shorter argb_blit kernel; padded destinations still use rotate
     * because blit clamps out-of-range samples instead of writing
     * transparent 0. */
    if ((rot % 90) == 0 && dst_w <= bw && dst_h <= bh) {
        /* 180's backward walk streams at DRAM bandwidth even past the
         * cliff (measured), so only the forward and gather walks are
         * tiled. */
        if (rot != 180 && dst_bytes > G2D_BIG_SURFACE)
            return gpu_rotate_tiled(g2d_qpu_argb_blit, g2d_qpu_argb_blit_n,
                                    m, src_phys, argb_src, src_w, src_h,
                                    dst_phys, argb_dst, dst_w, dst_h, 1);
        return gpu_blit_surface(m, src_phys, argb_src, src_w, src_h,
                                dst_phys, argb_dst, dst_w, dst_h,
                                0, 0, dst_w, dst_h, 1, V3D_G2D_MAINT_ALL);
    }
    if (dst_bytes > G2D_BIG_SURFACE)
        return gpu_rotate_tiled(g2d_qpu_argb_rotate, g2d_qpu_argb_rotate_n,
                                m, src_phys, argb_src, src_w, src_h,
                                dst_phys, argb_dst, dst_w, dst_h, 0);
    return gpu_rotate_surface(m, src_phys, argb_src, src_w, src_h,
                              dst_phys, argb_dst, dst_w, dst_h);
}

/* ------------------------------------------------------------------ */
/* Gaussian blur: the two-pass separable pair (the default blur
 * algorithm).  The kernels band the surface internally via
 * qid = (tidx>>2)&0xF rows slicing, so one dispatch per pass covers the
 * whole surface; the caller's scratch carries the H pass between them.
 * Fixed per-radius Q16 weights (host-verified to match the EwokOS
 * gaussian_blur_neon weight derivation bit-for-bit). */

#define G2D_1MS_GAUSS_PIXELS 130000u   /* measured two-pass pair, Pi 5 */

/* Decompose radius N > 4 into r1..r4 stages (N^2 = sum ri^2, greedy
 * {16,9,4,1}; a square mod 16 is 0/1/4/9 so at most one small stage
 * remains after the r4s).  Returns the stage count. */
static int gpu_gauss_decompose(int radius, int *stages)
{
    static const struct {
        int sq;
        int r;
    } cand[4] = { { 16, 4 }, { 9, 3 }, { 4, 2 }, { 1, 1 } };
    int rem = radius * radius;
    int n = 0, i;

    for (i = 0; i < 4; i++)
        while (rem >= cand[i].sq) {
            stages[n++] = cand[i].r;
            rem -= cand[i].sq;
        }
    return n;
}

int gpu_gaussian_blur_op(uint32_t phys, uint32_t *argb,
                         uint32_t tmp_phys, uint32_t *tmp,
                         int32_t w, int32_t h,
                         int32_t rx, int32_t ry,
                         int32_t rw, int32_t rh, int32_t radius)
{
    static const uint16_t wk1[3] = { 6980, 51576, 6980 };
    static const uint16_t wk2[5] = { 3571, 16004, 26386, 16004, 3571 };
    static const uint16_t wk3[7] = { 2401, 7293, 14205, 17738, 14205,
                                     7293, 2401 };
    static const uint16_t wk4[9] = { 1811, 4344, 8115, 11808, 13380,
                                     11808, 8115, 4344, 1811 };
    static const struct {
        const uint16_t *wk;
        const uint64_t *hcode;
        const unsigned *hn;   /* extern _n values are not initializer
                               * constants - store the addresses */
        const uint64_t *vcode;
        const unsigned *vn;
    } set[5] = {
        [1] = { wk1, g2d_qpu_gauss_h3, &g2d_qpu_gauss_h3_n,
                g2d_qpu_gauss_v3, &g2d_qpu_gauss_v3_n },
        [2] = { wk2, g2d_qpu_gauss_h5, &g2d_qpu_gauss_h5_n,
                g2d_qpu_gauss_v5, &g2d_qpu_gauss_v5_n },
        [3] = { wk3, g2d_qpu_gauss_h7, &g2d_qpu_gauss_h7_n,
                g2d_qpu_gauss_v7, &g2d_qpu_gauss_v7_n },
        [4] = { wk4, g2d_qpu_gauss_h9, &g2d_qpu_gauss_h9_n,
                g2d_qpu_gauss_v9, &g2d_qpu_gauss_v9_n },
    };
    uint32_t u[18];
    const uint16_t *wk;
    const uint64_t *hcode, *vcode;
    unsigned hn, vn;
    int nq, rows, i, k, rc;
    unsigned flags;
    uint64_t pixels;
    uint32_t pitch4, tmp_pitch, groups;
    size_t tmp_need, src_off;
    v3d_g2d_maint_t mr;

    static const struct {
        const uint16_t *wk;
        const uint64_t *hcode;
        const unsigned *hn;
        const uint64_t *vcode;
        const unsigned *vn;
    } *setp;
    int stages[80];
    int ns, si;

    if (argb == NULL || tmp == NULL || w <= 0 || h <= 0 ||
        rx < 0 || ry < 0 || rw <= 0 || rh <= 0 ||
        rx > w - rw || ry > h - rh ||
        radius < 1 || radius > 64)
        return -1;

    ns = (radius <= 4) ? 1 : gpu_gauss_decompose(radius, stages);
    if (radius <= 4) {
        stages[0] = radius;
    }

    nq = v3d_g2d_num_qpus();
    if (nq > h)
        nq = h;
    rows = g2d_qpu_rows(h, nq, w * 4);

    /* Scratch (tmp) row pitch, padded to break L2T set aliasing.  The V
     * pass gathers (2r+1) tmp rows at once; when the canvas pitch is
     * 4 KiB-aligned those rows are 4 KiB apart and collapse onto the same
     * L2T sets (measured 1024^2 r4 = 29.6 ms vs NEON 16.2 ms).  One extra
     * 64 B cache line makes the per-row set-index shift odd, so the
     * gathered rows land in distinct sets; non-aligned pitches are left
     * byte-identical.  A 4 KiB-aligned pitch means w is a multiple of 1024
     * (hence of 16), so the padded path never has a partial tail group.
     * MUST match the tmp sizing in bsp_g2d.c and graph_g2d.c. */
    pitch4 = (uint32_t)w * 4u;
    tmp_pitch = ((pitch4 & 4095u) == 0u) ? (pitch4 + 64u) : pitch4;
    groups = (uint32_t)((rw + 15) / 16);
    tmp_need = (size_t)(rh - 1) * tmp_pitch + (size_t)rw * 4u;
    src_off = (size_t)ry * pitch4 + (size_t)rx * 4u;

    /* the kernels build the per-QPU band offset with smul24; the widest
     * band stride is the padded tmp (H-pass dst / V-pass src) */
    if ((uint32_t)(nq - 1) * (uint32_t)rows * tmp_pitch >= (1u << 24))
        return -1;

    pixels = (uint64_t)w * (uint64_t)h;
    flags = g2d_poll_flags(V3D_G2D_MAINT_ALL, pixels,
                           G2D_1MS_GAUSS_PIXELS, nq);

    /* every pass is a full-maintenance dispatch, so interleaving would be
     * cache-safe; the bracket keeps the whole blur one op for the same
     * starvation reason as the band loops */
    v3d_g2d_op_begin();
    for (si = 0; si < ns; si++) {
        setp = &set[stages[si]];
        wk = setp->wk;
        k = 2 * stages[si] + 1;
        hcode = setp->hcode;
        hn = *setp->hn;
        vcode = setp->vcode;
        vn = *setp->vn;

        /* The canvas is read/written at pitch4 on both passes, but the
         * scratch is laid out at the padded tmp_pitch: H reads the canvas
         * rect at pitch4 (src u2) and writes the tmp at tmp_pitch (dst row
         * wrap u6 / band stride u8); V reads the tmp at tmp_pitch (src u2)
         * and writes the canvas at pitch4 (dst u6 / u8).  u0/u1 are the
         * RECT origins; maintenance covers the whole canvas on the canvas
         * side and the padded tmp extent on the scratch side.  The
         * geometry (pitch4/tmp_pitch/groups/tmp_need/src_off) is hoisted
         * above the loop; only the weights and the per-pass pitches vary. */
        u[3] = (uint32_t)rw - 1u;
        u[4] = (uint32_t)rh - 1u;
        u[5] = groups - 1u;                  /* L1: groups/row (ceil) - 1 */
        u[7] = (uint32_t)rows;
        for (i = 0; i < k; i++)
            u[9 + i] = wk[i];

        u[0] = phys + (uint32_t)src_off;   /* H pass: canvas rect -> tmp */
        u[1] = tmp_phys;
        u[2] = pitch4;                     /* src row pitch   = canvas */
        u[6] = groups * 64u - tmp_pitch;   /* dst row wrap    = tmp */
        u[8] = (uint32_t)rows * tmp_pitch; /* dst band stride = tmp */

        mr.src_phy = phys;                      /* H pass: canvas -> tmp */
        mr.src_span = (size_t)h * pitch4;
        mr.dst_phy = tmp_phys;
        mr.dst_span = tmp_need;
        rc = v3d_g2d_run(hcode, (int)hn, u, 9 + k, nq,
                         (uint8_t *)argb + src_off, (size_t)h * pitch4,
                         tmp, tmp_need, &mr, flags);
        if (rc != 0) {
            slog("g2d blur: H dispatch rc=%d (w=%d h=%d rect %d,%d %dx%d "
                 "r=%d nq=%d)\n", rc, w, h, rx, ry, rw, rh, radius, nq);
            v3d_g2d_op_end();
            return -1;
        }

        u[0] = tmp_phys;               /* V pass: tmp -> canvas rect */
        u[1] = phys + (uint32_t)src_off;
        u[2] = tmp_pitch;              /* src row pitch   = tmp */
        u[6] = groups * 64u - pitch4;  /* dst row wrap    = canvas */
        u[8] = (uint32_t)rows * pitch4;/* dst band stride = canvas */
        mr.src_phy = tmp_phys;         /* V pass: tmp -> canvas */
        mr.src_span = tmp_need;
        mr.dst_phy = phys;
        mr.dst_span = (size_t)h * pitch4;
        rc = v3d_g2d_run(vcode, (int)vn, u, 9 + k, nq,
                         tmp, tmp_need,
                         (uint8_t *)argb + src_off, (size_t)h * pitch4,
                         &mr, flags);
        if (rc != 0) {
            slog("g2d blur: V dispatch rc=%d (w=%d h=%d rect %d,%d %dx%d "
                 "r=%d nq=%d)\n", rc, w, h, rx, ry, rw, rh, radius, nq);
            v3d_g2d_op_end();
            return -1;
        }
    }
    v3d_g2d_op_end();
    return 0;
}
