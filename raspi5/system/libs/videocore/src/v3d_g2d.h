/*
 * v3d_g2d.h - VideoCore VII (V3D) hardware back end for the EwokOS
 * raspberry-pi5 bsp_g2d layer.
 *
 * Bring-up maps the V3D register block (0x1002000000, outside the main
 * MMIO window) and the PM power domain into the caller's address space
 * through SYS_MEM_MAP_NOCACHE, then power-cycles the GRAFX_V3D domain and enables the
 * L2 cache.  CSD code/uniform staging lives in physically-contiguous
 * sys_dma buffers (dma_alloc).  A V3D-local page table limits QPU access
 * to the DMA window and allocable RAM (where shm runs live), including
 * their >4GB locations.
 *
 * Canvases arrive as virtual addresses (shmat() / dma window addresses)
 * with their resolved physical base supplied by the caller (the bsp_g2d
 * *_phy parameters); v3d_g2d_run() maintains the ARM/V3D caches around
 * the dispatch and the kernels use page-table-mapped V3D IOVAs.
 *
 * ZERO COPY: the GPU never copies canvas pixels.  The kernels write and
 * read the caller's buffers in place through their V3D IOVAs;
 * the only memory the driver touches is the (small) uniform block, which
 * is refreshed per call.  The CSD kernels are preloaded once at init, so
 * a dispatch copies nothing but the uniforms.
 */

#ifndef V3D_G2D_H
#define V3D_G2D_H

#include <stdint.h>
#include <stddef.h>
#include <ewoksys/ewokdef.h>

/* Map registers + allocate dma staging; idempotent.  Returns 0 when the
 * GPU is usable and a real failure otherwise.  Operations outside the
 * documented GPU capability set may still use the CPU compatibility path. */
int v3d_g2d_init(void);

/* Non-zero once the GPU is usable. */
int v3d_g2d_ready(void);

/* V3D clock rate in Hz as confirmed at init (0 when unknown/unsupported,
 * e.g. the property mailbox was unavailable). */
uint32_t v3d_g2d_clock_hz(void);

/* Number of logical CSD batches used by the kernels, derived from the
 * hardware's slice and QPU counts. */
int v3d_g2d_num_qpus(void);

/* Number of QPU slices (cores). TIDX packs the core in bits 6+, so each
 * slice reserves a 64-wide TIDX block; use this (not num_qpus) to size
 * per-thread scratch such as the QPU register-spill buffer. */
int v3d_g2d_num_slices(void);

/* V3D IOVA of the TMU write-scratch surface the kernels use for out-of-rect
 * writes and the flush epilogue (feed it to uniforms). */
uint32_t v3d_g2d_scratch_phys(void);

/* Address validation gate: returns non-zero when [phy, phy+bytes) lies
 * inside a region installed in the V3D-local page table (the sys_dma
 * window or shm slab).  Every
 * caller-supplied *_phy must pass this check before dispatch. */
int v3d_g2d_phy_valid(ewokos_addr_t phy, size_t bytes);

/* One-shot hardware probe of the vec4 (TMUC general-access) TMU path
 * used by the argb_copy/argb_fill4 kernels: runs a small GPU copy into
 * scratch and verifies it on the CPU.  Non-zero when the fast vec4
 * kernels are usable; callers must fall back to the single-word kernels
 * otherwise.  The result is cached after the first call. */
int v3d_g2d_vec4_ok(void);

/* Cache-maintenance descriptor for one dispatch: the physical extents
 * (V3D IOVA base + byte span) of the WHOLE source and destination
 * canvases the job touches - not just this dispatch's rect or band.
 * phy 0 marks a segment as unknown/absent (a fill has no source; a
 * caller without a resolved physical base leaves the segment 0).  The
 * ranges bound the L2T maintenance walks: the pre-job clean+invalidate
 * covers the hull of both segments (every address this job reads or
 * writes) and the post-job clean covers the destination segment plus
 * the 16 KiB TMU scratch.  A dispatch whose ranges are unknown falls
 * back to the full-L2 walks. */
typedef struct {
    uint32_t src_phy;    /* source canvas IOVA base (0 = none/unknown) */
    size_t src_span;     /* source canvas bytes */
    uint32_t dst_phy;    /* destination canvas IOVA base (0 = unknown) */
    size_t dst_span;     /* destination canvas bytes */
} v3d_g2d_maint_t;

/* Run flags for v3d_g2d_run.  PRE: pre-job invalidation
 * (clean+invalidate the stale V3D L2T/slice lines over the maint hull
 * so the QPU sees fresh DRAM data) plus the ARM-side clean of the
 * sources.  POST: post-job flush (drain the TMU write combiner and
 * clean the L2T over the destination range plus the TMU scratch so
 * the job's writes reach DRAM) plus the ARM-side invalidate of the
 * destination.  A standalone dispatch needs both; back-to-back bands
 * of one large-surface op skip PRE on all but the first band and POST
 * on all but the last - the maps are row independent and no CPU access
 * happens between bands, so the intermediate L2 walks are redundant (a
 * failed band still leaves any dirty lines to the next dispatch's PRE,
 * whose mode-0 clean+invalidate writes them back first, and the final
 * band's POST cleans the WHOLE destination canvas, so every band's
 * writes are covered - the maint ranges must stay whole-canvas for
 * exactly this reason).
 * PRE-elided dispatches are NOT free of ordering work: v3d_g2d_run
 * still runs a uniform-visibility barrier (g2d_uniform_fresh: dsb plus
 * a ranged clean+invalidate of just the 256-byte uniform block and a
 * slice invalidate), because the QPU uniform fetch is served through
 * the L2T/slice caches and would otherwise re-read the previous
 * dispatch's stale uniform block - eliding it made every middle band
 * re-render band 0 (measured on silicon).  POLL_YIELD tells the CSD-done
 * loop that the caller predicts a dispatch longer than its spin budget
 * (see G2D_SPIN_BUDGET_MS in vc_g2d.c), so it parks one
 * scheduler frame with usleep(200) between register polls.  It must be
 * a real timed park, not sched_yield(): a bare yield re-runs the daemon
 * in microseconds when it is the only ready process, collapsing the
 * 256-frame timeout below a long job's runtime and abandoning a
 * still-live dispatch (torn scanout).  The value is kept under one tick
 * (~976us) so it wakes on the first decrement rather than rounding up
 * to two frames.  POLL_IRQ asks for the CSD_DONE interrupt wait instead:
 * the worker parks on a kernel block and the daemon's irq handler wakes
 * it, so the core is free for the dispatch's whole duration and the
 * wake comes within interrupt latency rather than at the next tick.
 * It is layered on the spin/yield choice: when the irq is not armed
 * (v3d_g2d_irq_enabled() == 0) the dispatch waits exactly as it would
 * with POLL_IRQ absent. */
#define V3D_G2D_MAINT_PRE  (1u << 0)
#define V3D_G2D_MAINT_POST (1u << 1)
#define V3D_G2D_MAINT_ALL  (V3D_G2D_MAINT_PRE | V3D_G2D_MAINT_POST)
#define V3D_G2D_POLL_YIELD (1u << 2)
#define V3D_G2D_POLL_IRQ   (1u << 3)
/* OpenCL dispatches return a terminal error to their own API without latching
 * the shared G2D/GLES engine off.  This never clears an existing wedge and
 * does not replay or reset a submitted job. */
#define V3D_G2D_FAILURE_LOCAL (1u << 4)
/* OpenCL's dst hull covers every SSBO, not only written outputs.  PRE must
 * invalidate it as well as the small scalar staging range because host writes
 * through NOCACHE mappings do not remove stale V3D L2T/slice copies. */
#define V3D_G2D_MAINT_ARGS  (1u << 5)

/* 1 while the CSD_DONE interrupt is registered and delivering; 0 when
 * the kernel refused the irq at init or the driver retired it after
 * CSD_IRQ_MISS_MAX silent completions. */
int v3d_g2d_irq_enabled(void);

/*
 * Run one CSD dispatch of `code` with `unifs` against the surfaces
 * `src`/`dst` (either may be NULL/0).  src/dst are VIRTUAL addresses;
 * the caller has already substituted V3D IOVAs into the uniform fields
 * that describe them.  This wrapper keeps the ARM/V3D caches
 * coherent around the dispatch (dc civac/ivac for cacheable canvases,
 * nothing for NOCACHE dma canvases), bounded by the run flags.
 * `maint` supplies the whole-canvas physical ranges that bound the
 * ranged L2T walks; NULL (or a segment with phy 0) selects the
 * full-range fallback walk for that side.
 * Returns 0 on success.
 */
int v3d_g2d_run(const uint64_t *code, int nwords,
                const uint32_t *unifs, int nunifs,
                int num_qpus,
                const void *src, size_t src_len,
                void *dst, size_t dst_len,
                const v3d_g2d_maint_t *maint, unsigned flags);

/*
 * Generic CSD dispatch of a mesa-compiled COMPUTE shader (the shadertoy
 * "compute route": the fragment program is compiled as a compute kernel that
 * writes its colour straight into the frame buffer through the TMU, so the
 * V3D 7.1 binner is bypassed entirely).  Unlike v3d_g2d_run the code and the
 * expanded uniform stream are NOT staged here: both already live in dma
 * (v3d_3d.c's alloc_stage) and are referenced by IOVA.  The CFG words follow
 * mesa's v3dv/v3dx launch_grid encoding for V3D 7.1 (supergroup packing per
 * v3d_g2d_set_csd_wgs_per_sg below; cfg[4] is the batch count,
 * not count-1, on IP rev >= 6).  dst_phy/dst_span bound the POST L2 writeback
 * (0 = whole-L2 walk).  Same return contract as v3d_g2d_run: 0 done, 1
 * timeout, -1 fault / bad arguments.
 */
typedef struct {
    uint32_t code_iova;     /* compiled compute QPU code (dma IOVA)        */
    uint32_t unif_iova;     /* expanded uniform stream (dma IOVA)          */
    uint32_t wg_count[3];   /* dispatch grid in workgroups                 */
    uint32_t wg_size;       /* local_size product, 1..256                  */
    uint8_t  threads;       /* prog_data threads: 1, 2 or 4                */
    uint8_t  single_seg;    /* prog_data single_seg                        */
    uint32_t dst_phy;       /* destination surface base (for POST), or 0   */
    uint32_t dst_span;      /* destination surface bytes, or 0             */
    /* Second GPU-written surface that ALSO needs a POST L2 writeback (the geom
     * rasterizer's atomicMin depth canvas).  The POST writeback is range-scoped
     * to dst only; without aux the depth dirty lines linger in L2T until the
     * NEXT dispatch's PRE writes them back after the CPU re-cleared the depth,
     * tearing the frame at 64-byte granularity.  0 = no aux range. */
    uint32_t aux_phy;       /* aux written surface base (for POST), or 0   */
    uint32_t aux_span;      /* aux written surface bytes, or 0             */
    /* Ranged PRE extent: the ARM-written source surfaces this job READS
     * (the geom pass-1 vertex streams, the geom-tex texture).  When set, a
     * MAINT_PRE dispatch clean+invalidates exactly [src_phy, +src_span)
     * instead of walking the whole 4 GB IOVA range, so the walk cost scales
     * with the source span; when 0 the dispatch falls back to the full
     * walk.  GPU-owned surfaces (vout, fb, depth) need no PRE at all: their
     * lines are only ever dirtied by GPU writes and every writer's POST
     * cleans them, and they are deliberately absent here. */
    uint32_t src_phy;       /* PRE source extent base, or 0 (full walk)    */
    uint32_t src_span;      /* PRE source extent bytes, or 0               */
    /* Job-scoped uniform extent: the caller's expanded uniform stream is
     * [unif_iova, +unif_span).  The pre-dispatch visibility barrier
     * invalidates exactly this span - the 2D-kernel block v3d_g2d_run's
     * g2d_uniform_fresh() covers is a DIFFERENT buffer, and a PRE-elided
     * (or ranged-PRE) compute dispatch would otherwise re-read the previous
     * job's stale uniform lines.  0 = fall back to the 2D-block barrier. */
    uint32_t unif_span;     /* expanded uniform stream bytes, or 0         */
    uint32_t budget_ms;     /* completion wait budget; 0 = driver default  */
    /* Tagged stat lane (V3D_G2D_TAG_*): steers the per-tag phase
     * accumulators in v3d_g2d_stats_t only, never the dispatch itself. */
    uint8_t  tag;           /* stat lane, 0 = untagged                     */
} v3d_g2d_csd_job_t;

/* Stat lanes for csd_job_t::tag: GEOM_XFORM / GEOM_RASTER are the two passes
 * of the two-pass geometry rasterizer (v3d_3d.c draw_compute_geom), COMPUTE
 * is the single-pass shadertoy compute draw. */
enum {
    V3D_G2D_TAG_NONE = 0,
    V3D_G2D_TAG_GEOM_XFORM,
    V3D_G2D_TAG_GEOM_RASTER,
    V3D_G2D_TAG_COMPUTE,
    V3D_G2D_TAG_N
};

int v3d_g2d_run_csd(const v3d_g2d_csd_job_t *job, unsigned flags);

/* Supergroup packing for workgroups whose size is a multiple of 16
 * (`devcmd /dev/g2d csdsg <N>`): N workgroups per supergroup, 1..16,
 * clamped so the supergroup stays <= 4096 invocations.  Mesa stops at 1
 * because the lanes are already full and a supergroup is also the TSY
 * barrier domain, but no kernel this engine dispatches uses shared memory
 * or barriers (v3d_3d.c declines cs_shared_size != 0), and on the Pi 5 the
 * CSD front end feeds the QPUs per supergroup: the SAME grass 400x300
 * frame (32x8 workgroups, 2 threads) runs 108 ms at 1 wg/sg, 86 at 2, 70
 * at 4, 68 at 8 and 64 ms at 16.  Default 16; the knob stays for A/B. */
void v3d_g2d_set_csd_wgs_per_sg(uint32_t n);
uint32_t v3d_g2d_csd_wgs_per_sg(void);

/* CL compute supergroup issuance window (`devcmd /dev/g2d csdsgid <0|1>`):
 * 1 (default) programs CFG3 MAX_SG_ID = num_supergroups-1 for CL jobs whose
 * supergroup count fits the 6-bit field (<= 64), letting the CSD front end
 * issue all of a dispatch's supergroups concurrently across cores instead of
 * one at a time (the shipped MAX_SG_ID=0).  Measured on Pi 5: q4k_gemv ~1.46x
 * (1.02 -> 1.48 GB/s), vec_add reaches the ~11.5 GB/s bus ceiling (was 9.4);
 * correctness unchanged (kuda_vec_add all PASS, llm selftest 504/0, timeout
 * 0).  0 restores the serialized issuance for A/B / field fallback.  Larger
 * dispatches (> 64 supergroups) keep MAX_SG_ID=0 regardless.  The 3D/GLES
 * compute routes are unaffected. */
void v3d_g2d_set_csd_max_sg_id(uint32_t on);
uint32_t v3d_g2d_csd_max_sg_id(void);

/* Op bracket for banded / tiled operations: holds the dispatch lock
 * across every v3d_g2d_run of one op so another worker's op cannot
 * interleave between its bands (the lock is owner-recursive; the runs
 * inside nest).  Must be paired on every return path; a single-dispatch
 * op needs no bracket. */
void v3d_g2d_op_begin(void);
void v3d_g2d_op_end(void);

/* Per-dispatch phase accounting, always on (four fine-clock reads per
 * dispatch, no syscall).  pre = ARM dcache maintenance + uniform barrier
 * + L2T invalidate up to the CFG0 write; exec = CFG0 write to CSD_DONE
 * (a timeout counts its full poll budget); post = TMU drain + L2T clean
 * + ARM dcache invalidate.  *_span sums the bytes of the RANGED walks
 * so span/run against ns/run tells whether the walk cost scales with
 * the address span; *_full counts dispatches that fell back to the
 * whole-IOVA walk and *_skip the PRE/POST-elided middle bands/tiles.
 * irq_waits counts dispatches that parked on the CSD_DONE interrupt,
 * irq_miss those of them that completed by the status latch without a
 * delivered interrupt (CSD_IRQ_MISS_MAX in a row retires the irq).
 * tag_* are the same pre/exec/post accumulators broken out per job tag
 * (lane 0 collects every untagged dispatch) so a multi-pass op can
 * attribute its phases per pass. */
typedef struct {
    uint64_t runs;
    uint64_t timeouts;
    uint64_t pre_ns, exec_ns, post_ns;
    uint64_t pre_span, post_span;
    uint64_t pre_full, post_full;
    uint64_t pre_skip, post_skip;
    uint64_t irq_waits, irq_miss;
    uint64_t tag_runs[V3D_G2D_TAG_N];
    uint64_t tag_pre_ns[V3D_G2D_TAG_N];
    uint64_t tag_exec_ns[V3D_G2D_TAG_N];
    uint64_t tag_post_ns[V3D_G2D_TAG_N];
} v3d_g2d_stats_t;

/* Snapshot the counters (consistent: taken under the dispatch lock) and
 * optionally zero them. */
void v3d_g2d_stats_read(v3d_g2d_stats_t *out, int reset);

/* The ARGB8888 CSD kernels (assembled from the .qpu sources). */
extern const uint64_t g2d_qpu_argb_fill[];
extern const unsigned g2d_qpu_argb_fill_n;
extern const uint64_t g2d_qpu_argb_blit[];
extern const unsigned g2d_qpu_argb_blit_n;
extern const uint64_t g2d_qpu_argb_rotate[];
extern const unsigned g2d_qpu_argb_rotate_n;
extern const uint64_t g2d_qpu_argb_rot90[];
extern const unsigned g2d_qpu_argb_rot90_n;
extern const uint64_t g2d_qpu_argb_alpha[];
extern const unsigned g2d_qpu_argb_alpha_n;
extern const uint64_t g2d_qpu_argb_scale_pow2[];
extern const unsigned g2d_qpu_argb_scale_pow2_n;
extern const uint64_t g2d_qpu_argb_copy[];
extern const unsigned g2d_qpu_argb_copy_n;
extern const uint64_t g2d_qpu_argb_fill4[];
extern const unsigned g2d_qpu_argb_fill4_n;
extern const uint64_t g2d_qpu_argb_triangle[];
extern const unsigned g2d_qpu_argb_triangle_n;
extern const uint64_t g2d_qpu_argb_scale_bilinear[];
extern const unsigned g2d_qpu_argb_scale_bilinear_n;

/* Separable Gaussian blur passes, radius 2 (h5+v5) and radius 4 (h9+v9):
 * hardware-verified encodings, see g2d_qpu_kernels.h. */
extern const uint64_t g2d_qpu_gauss_h5[];
extern const unsigned g2d_qpu_gauss_h5_n;
extern const uint64_t g2d_qpu_gauss_v5[];
extern const unsigned g2d_qpu_gauss_v5_n;
extern const uint64_t g2d_qpu_gauss_h9[];
extern const unsigned g2d_qpu_gauss_h9_n;
extern const uint64_t g2d_qpu_gauss_v9[];
extern const unsigned g2d_qpu_gauss_v9_n;
extern const uint64_t g2d_qpu_gauss_h3[];
extern const unsigned g2d_qpu_gauss_h3_n;
extern const uint64_t g2d_qpu_gauss_v3[];
extern const unsigned g2d_qpu_gauss_v3_n;
extern const uint64_t g2d_qpu_gauss_h7[];
extern const unsigned g2d_qpu_gauss_h7_n;
extern const uint64_t g2d_qpu_gauss_v7[];
extern const unsigned g2d_qpu_gauss_v7_n;

/* ---- internal 3D-mode support (v3d_3d.c) ---------------------------------
 * The CLE/PTB 3D pipeline reuses the CSD path's mapped register window, the
 * V3D MMU (identity over sys_dma + shm), the SMS power-up and the
 * clock, instead of remapping or re-powering the block.  A runtime
 * power-domain write (PM GRAFX_V3D / SMS) wedges g2dd, so v3d_3d.c must never
 * touch those - only the accessors below, and only after v3d_g2d_init()
 * reports ready.  All 3D buffers must live in dma_alloc / shm memory so
 * they are already inside the V3D page table (IOVA = low 32 bits of phys). */
volatile uint32_t *v3d_g2d_hub_regs(void);   /* hub window (MMU/INT at +0) */
volatile uint32_t *v3d_g2d_core_regs(void);  /* core0 window (CLE/PTB/CSD) */
void v3d_g2d_l2_flush_all(void);             /* post-render writeback to DRAM */
void v3d_g2d_l2_invalidate_all(void);        /* pre-submit stale-line drop */

/* Ranged stale-line drop for one freshly ARM-written dma block (a program
 * upload's QPU / descriptor copy).  The CSD dispatch's PRE walk is scoped to
 * the job's uniform/source/destination hulls and never covers the code range,
 * so a recycled IOVA would otherwise be served the previous owner's lines from
 * the L2T.  Takes the dispatch lock; a no-op before init or on an empty span. */
void v3d_g2d_invalidate_span(uint32_t iova, uint32_t bytes);

/* Drain the device before a GPU-visible run goes back to the CPU page
 * allocator (dma_free / shm release).  The V3D page table keeps a valid
 * WRITABLE PTE for every page of the sys_dma and allocable-RAM windows - it
 * is built once in g2d_mmu_enable() and never revoked on dma_free or
 * page_move - and the L2T can still hold dirty lines for a run whose pages
 * are about to be reused, so a device store that lands after the release
 * corrupts whatever owns the page now.  A store through a VALID PTE raises
 * no MMU fault, so nothing is logged and the damage only surfaces later as a
 * fault on the new owner's data.  Returns 0 when no dispatch is in flight,
 * every cached line has been written back and dropped, and any trailing
 * request that already landed has been consumed; -1 when the block did not
 * go quiet inside the wait budget (the caller must NOT release the run
 * then).  Takes the dispatch lock; a no-op failure before init. */
int v3d_g2d_quiesce(void);

/* Read-only V3D MMU fault probe for 3D bin/render timeout diagnostics.
 * Returns 1 when a fault bit is latched and fills the outputs with the MMU
 * control word, the violating IOVA, the faulting client id (CLE/PTB = the
 * binner) and the hub interrupt status.  Does NOT clear the sticky bits (the
 * CSD path's g2d_mmu_check_fault owns clear/redirect); it only peeks so a 3D
 * timeout can tell an unmapped-buffer fault from a coord/VS/FS shader stall. */
int v3d_g2d_mmu_fault_peek(uint32_t *ctl, uint32_t *vio_addr,
                           uint32_t *vio_id, uint32_t *hub_int);

/* Wedge latch: a timed-out 3D bin/render job leaves the shared V3D block
 * dead (no register-level reset in this port).  v3d_3d marks it; every
 * dispatch entry point (v3d_g2d_run / run_csd / 3D draw+clear) then fails
 * immediately instead of burning its full timeout budget per call, so the
 * g2d callers drop to their CPU paths and g2dd stays idle.  Cleared only by
 * power cycle. */
void v3d_g2d_mark_wedged(const char *why);
int  v3d_g2d_wedged(void);
/* Reset the block after a stalled 3D job (Linux v3d_reset equivalent) and
 * clear the wedge; caller holds the run lock.  0 = GPU usable again, -1 = left
 * wedged (reset failed or the per-boot reset cap was hit). */
int  v3d_g2d_recover(const char *why);

#endif /* V3D_G2D_H */
