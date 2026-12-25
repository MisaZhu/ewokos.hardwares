/*
 * bsp_g2d.c - miyoo (SigmaStar SSD202D) g2d back end: GE-accelerated
 * offline ARGB8888 drawing, following the raspi5 dispatch-layer design
 * (bsp_g2d.c policy + a hardware back end file, ge_g2d.c).
 *
 * Operation routing:
 *
 *   bsp_g2d_fill        any clipped rect, opaque color -> GE rectfill
 *   bsp_g2d_blt         1:1 copy (sw==dw, sh==dh)      -> GE bitblt
 *   bsp_g2d_blt_alpha   1:1 copy, global const alpha   -> GE bitblt + DFB
 *   bsp_g2d_fill_alpha  any                            -> arch engine
 *   bsp_g2d_scale_to    any                            -> arch engine
 *   bsp_g2d_rotate      any                            -> arch engine
 *
 * Everything the recovered GE register interface can do runs on the
 * hardware.  bsp_g2d_fill_alpha stays on the cpu: the GE has no
 * constant-colour blend (it is the translucent-color fill the g2dd
 * routes away from the opaque bsp_g2d_fill), so it takes the arch
 * engine's NEON fill.
 *
 * Scale and rotate are NOT implementable on the GE: the vendor library
 * exposes neither on this chip (MI_GFX_Rotate_e knows only ROTATE_0,
 * no StretchBlit ioctl was recovered).  They are delegated to the
 * platform arch_g2d_* back end (the ARMv7 NEON engine, compiled into
 * libbsp as a board-local g2d_arch.o so the references resolve inside
 * the archive), the same policy machine.virt uses for every operation.
 *
 * GE eligibility (on top of the size checks):
 *   - the matching *_phy carries a valid physical base inside the
 *     DRAM window (the caller resolves it: shm / sys_dma memory, both
 *     physically contiguous).  Such canvases are mapped
 *     NOCACHE in every process, so the engine's accesses need no ARM
 *     cache maintenance.
 *
 * ZERO COPY: the GE operates directly on the caller's buffers through
 * the caller-supplied physical bases, translated to MIU bus addresses.
 *
 * NO CPU REPLAY: an operation that was submitted to the GE and failed
 * (wait-idle timeout) returns -1 and is never replayed here - a wedged
 * engine may still own or have partially written the destination.
 */

#include <bsp/bsp_g2d.h>
#include <g2d_arch.h>

#include "ge_g2d.h"

/* ------------------------------------------------------------------ */
/* GE eligibility helpers                                              */
/* ------------------------------------------------------------------ */

static int ge_ok(int32_t w, int32_t h) {
	return ge_g2d_ready() && w > 0 && h > 0;
}

/* Validate a caller-provided physical base and return the GE-visible
 * MIU bus address, or 0 when the canvas cannot run on the GE (no phy
 * supplied, or the address fails the RAM-range validation gate). */
static uint32_t ge_phys(ewokos_addr_t phys, size_t bytes) {
	if (phys == 0)
		return 0;
	if (!ge_g2d_phy_valid(phys, bytes))
		return 0;
	return ge_g2d_miu(phys);
}

/* clip a rect to a w x h surface; returns 0 when nothing is left */
static int ge_clip_rect(int32_t *x, int32_t *y, int32_t *w, int32_t *h,
                        int32_t surf_w, int32_t surf_h) {
	int64_t x0 = *x < 0 ? 0 : *x;
	int64_t y0 = *y < 0 ? 0 : *y;
	int64_t x1 = (int64_t)*x + *w;      /* 64-bit: rect sums may overflow */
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

/* ------------------------------------------------------------------ */
/* bsp_g2d API                                                         */
/* ------------------------------------------------------------------ */

int32_t bsp_g2d_init(void) {
	/* GE-only back end: without the engine there is no g2d service
	 * at all and clients render on the cpu from the start */
	return ge_g2d_init();
}

/* the GE register interface recovered for this chip does not expose an
 * engine clock, so report no clock (0); callers treat 0 as "cannot
 * report" and skip the frequency line */
uint32_t bsp_g2d_clock_hz(void) {
	return 0;
}

/* the GE 2D engine is not a V3D core, so there is no V3D architecture
 * version to report; callers treat 0 as "no V3D engine" */
uint32_t bsp_g2d_version(void) {
	return 0;
}

int32_t bsp_g2d_cmd(int argc, char** argv, char* buf, uint32_t len) {
	(void)argc; (void)argv; (void)buf; (void)len;
	return -1;
}

int32_t bsp_g2d_fill(uint32_t *argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
                   int32_t x, int32_t y, int32_t w, int32_t h,
                   uint32_t color) {
	int32_t rx = x, ry = y, rw = w, rh = h;

	if (argb != NULL && ge_ok(argb_w, argb_h) &&
	    ge_clip_rect(&rx, &ry, &rw, &rh, argb_w, argb_h)) {
		uint32_t miu = ge_phys(argb_phy, (size_t)argb_w * argb_h * 4);
		if (miu != 0)
			return ge_g2d_fill(miu, argb_w, argb_h, rx, ry,
			                   rx + rw, ry + rh, color);
	}
	return -1;
}

/* 1:1 dst clip shared by the blit entry points: cutting the left/top
 * edge shifts the src origin by the same delta, cutting right/bottom
 * just shrinks the size.  returns 0 when nothing is left. */
static int ge_clip_blit(int32_t *csx, int32_t *csy,
                        int32_t *cdx, int32_t *cdy,
                        int32_t *cw, int32_t *ch,
                        int32_t src_w, int32_t src_h,
                        int32_t dst_w, int32_t dst_h) {
	if (*cdx < 0) { *csx -= *cdx; *cw += *cdx; *cdx = 0; }
	if (*cdy < 0) { *csy -= *cdy; *ch += *cdy; *cdy = 0; }
	if (*cdx + *cw > dst_w) *cw = dst_w - *cdx;
	if (*cdy + *ch > dst_h) *ch = dst_h - *cdy;

	return *cw > 0 && *ch > 0 &&
	       *csx >= 0 && *csy >= 0 &&
	       *csx + *cw <= src_w && *csy + *ch <= src_h;
}

int32_t bsp_g2d_blt(uint32_t *argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
                  int32_t sx, int32_t sy, int32_t sw, int32_t sh,
                  uint32_t *argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h,
                  int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
	/* GE does 1:1 copies only: the vendor library exposes no stretch
	 * on this chip, so scaled blits fail */
	if (argb_src != NULL && argb_dst != NULL && argb_src != argb_dst &&
	    sw > 0 && sh > 0 && dw > 0 && dh > 0 &&
	    sw == dw && sh == dh &&
	    ge_ok(dst_w, dst_h)) {
		int32_t csx = sx, csy = sy, cw = dw, ch = dh;
		int32_t cdx = dx, cdy = dy;

		if (ge_clip_blit(&csx, &csy, &cdx, &cdy, &cw, &ch,
		                 src_w, src_h, dst_w, dst_h)) {
			uint32_t src_miu = ge_phys(src_phy, (size_t)src_w * src_h * 4);
			uint32_t dst_miu = ge_phys(dst_phy, (size_t)dst_w * dst_h * 4);
			if (src_miu != 0 && dst_miu != 0)
				return ge_g2d_blit(src_miu, src_w, src_h, csx, csy,
				                   dst_miu, dst_w, dst_h, cdx, cdy,
				                   cw, ch);
		}
	}
	return -1;
}

/* GE constant-alpha BitBlt through the DFB blend stage
 * (CTRL ABL|DFB, ABL_COEF = 1, ABL_CONST = alpha): same 1:1-only
 * constraint as bsp_g2d_blt.  alpha == 0xff degrades to the plain
 * copy path, alpha == 0 is a no-op. */
int32_t bsp_g2d_blt_alpha(uint32_t *argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
                        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
                        uint32_t *argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h,
                        int32_t dx, int32_t dy, int32_t dw, int32_t dh,
                        uint8_t alpha) {
	if (alpha == 0)
		return 0;

	if (argb_src != NULL && argb_dst != NULL && argb_src != argb_dst &&
	    sw > 0 && sh > 0 && dw > 0 && dh > 0 &&
	    sw == dw && sh == dh &&
	    ge_ok(dst_w, dst_h)) {
		int32_t csx = sx, csy = sy, cw = dw, ch = dh;
		int32_t cdx = dx, cdy = dy;

		if (ge_clip_blit(&csx, &csy, &cdx, &cdy, &cw, &ch,
		                 src_w, src_h, dst_w, dst_h)) {
			uint32_t src_miu = ge_phys(src_phy, (size_t)src_w * src_h * 4);
			uint32_t dst_miu = ge_phys(dst_phy, (size_t)dst_w * dst_h * 4);
			if (src_miu != 0 && dst_miu != 0) {
				if (alpha == 0xff)
					return ge_g2d_blit(src_miu, src_w, src_h, csx, csy,
					                   dst_miu, dst_w, dst_h, cdx, cdy,
					                   cw, ch);
				return ge_g2d_blit_alpha(src_miu, src_w, src_h, csx, csy,
				                         dst_miu, dst_w, dst_h, cdx, cdy,
				                         cw, ch, alpha);
			}
		}
	}
	return -1;
}

/* 1:1 blit of a clipped rect into a RAW PHYSICAL destination (scan-out
 * buffer): no dst virtual address exists in this process, the GE writes
 * the physical range directly through its MIU bus address.  The surface
 * is modelled pitch/4 pixels wide so each row strides by dst_pitch, and
 * the clip keeps every write inside the visible dst_w x dst_h window. */
int32_t bsp_g2d_blt_phy(uint32_t *argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
                      int32_t sx, int32_t sy, int32_t sw, int32_t sh,
                      ewokos_addr_t dst_phy, uint32_t dst_size,
                      int32_t dst_w, int32_t dst_h, uint32_t dst_pitch,
                      int32_t dx, int32_t dy, int32_t dw, int32_t dh) {
	int32_t surf_w;
	size_t dst_bytes;

	if (dst_pitch < (uint32_t)dst_w * 4u || (dst_pitch & 3u) != 0 ||
	    dst_size == 0)
		return -1;
	/* stride-unaware geometry would let the engine run past the rows:
	 * the last touched byte is the dst surface's bottom row end */
	if ((uint64_t)(dst_h - 1) * dst_pitch +
	    (uint64_t)dst_w * 4u > dst_size)
		return -1;
	surf_w = (int32_t)(dst_pitch / 4u);
	dst_bytes = (size_t)(dst_h - 1) * dst_pitch + (size_t)dst_w * 4u;

	/* GE does 1:1 copies only (same constraint as bsp_g2d_blt) */
	if (argb_src != NULL &&
	    sw > 0 && sh > 0 && dw > 0 && dh > 0 &&
	    sw == dw && sh == dh &&
	    ge_ok(dst_w, dst_h)) {
		int32_t csx = sx, csy = sy, cw = dw, ch = dh;
		int32_t cdx = dx, cdy = dy;

		if (ge_clip_blit(&csx, &csy, &cdx, &cdy, &cw, &ch,
		                 src_w, src_h, dst_w, dst_h)) {
			uint32_t src_miu = ge_phys(src_phy, (size_t)src_w * src_h * 4);
			uint32_t dst_miu = ge_phys(dst_phy, dst_bytes);
			if (src_miu != 0 && dst_miu != 0)
				return ge_g2d_blit(src_miu, src_w, src_h, csx, csy,
				                   dst_miu, surf_w, dst_h, cdx, cdy,
				                   cw, ch);
		}
	}
	return -1;
}

/* rotate straight into a raw physical destination: no engine path on
   this platform, decline as a missing capability (sticky) so displayd
   stops asking and keeps its own rotate + flush path */
int32_t bsp_g2d_rotate_phy(uint32_t* argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
        int32_t sx, int32_t sy, int32_t sw, int32_t sh,
        ewokos_addr_t dst_phy, uint32_t dst_size, int32_t dst_w, int32_t dst_h,
        uint32_t dst_pitch,
        int32_t dx, int32_t dy, int32_t degree) {
    (void)argb_src; (void)src_phy;(void)src_w; (void)src_h;
    (void)sx; (void)sy; (void)sw; (void)sh;
    (void)dst_phy; (void)dst_size; (void)dst_w; (void)dst_h;
    (void)dst_pitch;
    (void)dx; (void)dy; (void)degree;
    return -2 /* G2D_ERR_NOT_SUPPORTED */;
}

/* Alpha fill: the GE has no constant-colour blend, so this goes to the
 * platform arch_g2d_* NEON engine like scale/rotate/blur (it works on the
 * virtual pointer, clips internally and ignores the physical base).
 * alpha == 0 is a no-op. */
int32_t bsp_g2d_fill_alpha(uint32_t *argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
                         int32_t x, int32_t y, int32_t w, int32_t h,
                         uint32_t color) {
        (void)argb_phy;
        return arch_g2d_fill_alpha(argb, argb_w, argb_h, x, y, w, h, color);
}

/* Triangle fill: the GE has no triangle primitive (like fill_alpha, scale
 * and rotate), so this delegates to the platform arch_g2d_* NEON engine's
 * software scanline rasterizer, which works on the virtual pointer, clips
 * each span to the whole canvas internally and ignores the physical base.
 * alpha == 0 is a no-op. */
int32_t bsp_g2d_fill_triangle(uint32_t *argb, ewokos_addr_t argb_phy, int32_t argb_w, int32_t argb_h,
                         int32_t x1, int32_t y1, int32_t x2, int32_t y2,
                         int32_t x3, int32_t y3, uint32_t color) {
        return arch_g2d_fill_triangle(argb, argb_phy, argb_w, argb_h, x1, y1, x2, y2, x3, y3, 0, 0, 0, 0, color);
}

/* GE stretch is not implementable: the vendor library exposes no
 * StretchBlit on this chip and the recovered register set programs a
 * single block size for both surfaces - delegate to the arch engine */
int32_t bsp_g2d_scale_to(uint32_t *argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
                       uint32_t *argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h) {
	return arch_g2d_scale_to(argb_src, src_phy, src_w, src_h, argb_dst, dst_phy, dst_w, dst_h);
}

/* GE rotation is not implementable: the vendor MI_GFX_Rotate_e knows
 * only ROTATE_0 on this chip - delegate to the arch engine */
int32_t bsp_g2d_rotated_size(int32_t src_w, int32_t src_h, int32_t degree,
                           int32_t *dst_w, int32_t *dst_h) {
	return arch_g2d_rotated_size(src_w, src_h, degree, dst_w, dst_h);
}

int32_t bsp_g2d_rotate(uint32_t *argb_src, ewokos_addr_t src_phy, int32_t src_w, int32_t src_h,
                     uint32_t *argb_dst, ewokos_addr_t dst_phy, int32_t dst_w, int32_t dst_h, int32_t degree) {
	return arch_g2d_rotate(argb_src, src_phy, src_w, src_h, argb_dst, dst_phy, dst_w, dst_h, degree);
}
/* whole-surface separable gaussian blur: delegated to the platform's
   arch_g2d_* back end (the NEON software engine), which blurs in place
   and allocates its own scratch, so tmp/tmp_phy are unused.
   g2dd pre-validates radius (2/4) and width (%16) before dispatch; the
   back end accepts any radius and clips the rect to the buffer bounds. */
int32_t bsp_g2d_gaussian_blur(uint32_t* argb, ewokos_addr_t argb_phy, uint32_t* tmp, ewokos_addr_t tmp_phy, int32_t argb_w, int32_t argb_h,
			int32_t rect_x, int32_t rect_y,
			int32_t rect_w, int32_t rect_h,
			int32_t radius) {
	(void)tmp; (void)tmp_phy;	return arch_g2d_gaussian(argb, argb_phy, argb_w, argb_h, rect_x, rect_y, rect_w, rect_h, radius);
}

/* portablegl 3D offload moved to bsp_g3d.c (<bsp/bsp_g3d.h>): this
   platform has no V3D 3D-pipeline back end, so bsp_g3d declines with the
   sticky G2D_ERR_NOT_SUPPORTED and portablegl keeps its own CPU/NEON
   rasterizer. */
