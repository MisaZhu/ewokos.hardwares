#ifndef BSP_BSP_G3D_H
#define BSP_BSP_G3D_H

#include <stdint.h>
#include <ewoksys/ewokdef.h>

/* portablegl 3D hardware offload for QCOM8GEN3 (Adreno 690).
 *
 * Present state: decline-only stub.  Every op returns the sticky
 * G2D_ERR_NOT_SUPPORTED (-2) so a portablegl client latches the 3D
 * path off and keeps its own built-in CPU/NEON rasterizer.  Nothing is
 * submitted; bsp_g3d_init() is a benign no-op.
 *
 * The Adreno 690 3D pipeline (GMU + CP ring + SMMU + a6xx shader path,
 * modelled on Linux drivers/gpu/msm/adreno/a6xx_*.c and Mesa
 * src/freedreno/ir3) is not yet wired up on this machine.  When it
 * lands, this file's contract stays identical — only the implementations
 * in ../src/bsp_g3d.c change from -2 stubs to Adreno dispatch.
 *
 * Signature and semantic contract mirrored verbatim from raspi5's
 * bsp_g3d.h; the shared g2dd transport (system/gui/drivers/g2dd) links
 * against the exact same prototypes on every machine.
 *
 * fmt/mode/fs_id/depth_func use the G2D_PGL_* values (see g2dclient.h);
 * *_phy are resolved physical bases the GPU works on directly.
 * ext/tex are opaque pointers to the caller's g2d_pgl_ext_t /
 * g2d_pgl_tex_t (NULL leaves the matching state at its memset default).
 * Both ops return the g2d result codes: G2D_OK (0), G2D_ERR_FAILED (-1,
 * transient) or G2D_ERR_NOT_SUPPORTED (-2, sticky). */

/* bring up the 3D pipeline before first use (idempotent).  returns 0 when
   the 3D path is usable, non-zero when it is not.  the raspi5 back end
   also re-checks this lazily inside bsp_g3d_clear/bsp_g3d_draw, so an
   unsupported platform simply declines every op. */
int32_t bsp_g3d_init(void);

/* full-frame clear of the w x h render target backed by fb_phy. */
int32_t bsp_g3d_clear(uint32_t* fb, ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride, uint32_t fmt,
			uint32_t color, int32_t rb_swap);

/* draw nverts post-vertex-shader primitives into the render target.
   prog_handle >= 0 selects an on-device-compiled program (uploaded via
   bsp_g3d_program); `unif` then points to num_uniforms u32 per-draw GL
   uniform values the back end's QUNIFORM interpreter reads (NULL when
   num_uniforms == 0), and `ctex` points to a g2d_pgl_ctex_t describing up
   to G2D_PGL_MAX_TEX_UNITS sampler-unit texture bindings the compiled FS
   may sample from (NULL when the program references no texture unit).
   prog_handle < 0 keeps the fixed-function fs_id path and ctex is ignored.
   Only the raspi5 back end honours the compiled path; the stub machines
   ignore all four new arguments and decline with -2. */
int32_t bsp_g3d_draw(ewokos_addr_t fb_phy, int32_t w, int32_t h, uint32_t stride, uint32_t fmt,
			uint32_t mode, uint32_t nverts,
		ewokos_addr_t pos_phy, ewokos_addr_t col_phy, uint32_t fs_id, uint32_t color, int32_t rb_swap,
			uint32_t depth_func, int32_t depth_mask,
			int32_t blend_en, int32_t cull_en,
		ewokos_addr_t z_phy, uint32_t z_stride, uint8_t first_frame,
			uint32_t clear_rgba, float clear_z, const void* ext, const void* tex,
			int32_t prog_handle, const void* unif, uint32_t num_uniforms,
			const void* ctex);

/* Upload a compiled shader program: `blob` points to a serialized
   g2d_pgl_program_blob_t header immediately followed by its QPU/uniform
   payload, `size` bytes total (a CPU-side buffer - no GPU visibility needed).
   The 3D back end copies the QPU into GPU memory and caches the program.
   Returns a non-negative program handle (referenced by a later draw) or a
   negative g2d result code: G2D_ERR_FAILED (-1, transient) or
   G2D_ERR_NOT_SUPPORTED (-2, sticky - no 3D path, or the program is out of
   range so the client keeps it on the CPU).  Only the raspi5 back end
   implements this; every other machine declines with -2. */
int32_t bsp_g3d_program(const void* blob, uint32_t size);

/* Release a program handle returned by bsp_g3d_program: its cache slot and
   GPU memory go back for reuse.  g2dd calls this for every program whose
   owning client has exited (the back end caches only a handful of programs,
   so without it a relaunched app soon finds the cache full and falls back to
   the CPU).  Returns 0, or -2 for an unknown / already-free handle and on
   every machine without a 3D back end. */
int32_t bsp_g3d_program_free(int32_t handle);

/* Sleep/wake power hint (QCOM8GEN3 only): sleep=1 enables GMU inter-frame power
   collapse, sleep=0 restores the ACTIVE config.  Returns G2D_OK, or -2 when
   the Adreno datapath is not up.  g2dd calls this through a weak symbol, so
   the other machines' bsp_g3d need not provide it. */
int32_t bsp_g3d_sleep(int32_t sleep);

/* M4 deferred-dispatch fence: v2 draws queue into one kllm Work per frame;
   flush lands every pending draw (GPU completion included) before any
   CPU/2D/legacy access to the render targets.  Returns G2D_OK when the
   queue is empty or drained.  bsp_g3d_flush takes the GPU lock itself;
   bsp_g3d_flush_locked is for callers already holding it. */
int32_t bsp_g3d_flush(void);
int32_t bsp_g3d_flush_locked(void);
/* Target-aware fence for 2D entries: land the pending draws ONLY when the
   2D op's src/dst physical base is a surface the queued draws touch (fb,
   depth or a bound texture).  Unrelated 2D work (desktop compositing, HUD
   canvases) must not break the frame's single-Work aggregation.  A zero
   pair means "no target info" and flushes conservatively. */
int32_t bsp_g3d_flush_target(ewokos_addr_t a, ewokos_addr_t b);

#endif
