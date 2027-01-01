#ifndef BSP_BSP_AMDGPU_GPU_H
#define BSP_BSP_AMDGPU_GPU_H

#include <stdint.h>

/* Bring up the Strix Halo gfx1151 compute path for the resident g2dd process:
 * MMHUB/GART, PSP firmware (cold boot), SMU wake, GFXHUB, MES/KIQ and a
 * compute HQD.  Idempotent; returns 0 when usable, negative on failure. */
int32_t bsp_amdgpu_gpu_init(void);

/* VCN4 unified-ring bring-up and ring self-test. */
int32_t bsp_amdgpu_vcn_init(uint32_t inst);
int32_t bsp_amdgpu_vcn_ring_test(uint32_t inst);
int32_t bsp_amdgpu_vcn_ib_test(uint32_t inst);
int32_t bsp_amdgpu_vcn_decode_test(uint32_t inst);
int32_t bsp_amdgpu_vcn_decode_stream_test(uint32_t inst, const char *path);

/* Hardware H.264 decode. Packet = one Annex-B access unit (SPS/PPS optional
 * after the first); output = packed NV12 visible frame (Y then interleaved UV). */
int32_t bsp_amdgpu_vcn_h264_dec_open(uint32_t inst);
int32_t bsp_amdgpu_vcn_h264_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_h264_dec_close(uint32_t inst);

/* Zero-copy H.264 decode: returns pointers into the cached decode surface
 * (Y stride + UV stride in bytes); valid until the next decode call/close. */
int32_t bsp_amdgpu_vcn_h264_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);

/* Hardware H.265/HEVC Main profile decode (Annex-B access unit -> packed NV12). */
int32_t bsp_amdgpu_vcn_h265_dec_open(uint32_t inst);
#define BSP_VCN_H265_DEC_FLAG_P010 1u
int32_t bsp_amdgpu_vcn_h265_dec_open_ex(uint32_t inst, uint32_t flags);
int32_t bsp_amdgpu_vcn_h265_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_h265_dec_close(uint32_t inst);

/* Zero-copy H.265 decode; same surface lifetime rules as H.264 direct API. */
int32_t bsp_amdgpu_vcn_h265_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_h265_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_h265_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);

/* Hardware VP9 decode: 8-bit packets use NV12; profile 2 packets use P010. */
int32_t bsp_amdgpu_vcn_vp9_dec_open(uint32_t inst);
int32_t bsp_amdgpu_vcn_vp9_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_vp9_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_vp9_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_vp9_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_vp9_dec_close(uint32_t inst);

/* Hardware AV1 decode: one IVF frame payload per packet; 8-bit NV12, 10-bit P010. */
int32_t bsp_amdgpu_vcn_av1_dec_open(uint32_t inst);
int32_t bsp_amdgpu_vcn_av1_dec_packet(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *nv12, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_av1_dec_packet_direct(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_av1_dec_packet_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t *p010, uint32_t cap, uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_av1_dec_packet_direct_p010(uint32_t inst, const uint8_t *data, uint32_t size,
        uint8_t **y, uint32_t *y_stride, uint8_t **uv, uint32_t *uv_stride,
        uint32_t *out_w, uint32_t *out_h);
int32_t bsp_amdgpu_vcn_av1_dec_close(uint32_t inst);
int32_t bsp_amdgpu_vcn_encode_test(uint32_t inst);

/* Hardware H.264 baseline encode (IDR/P, fixed QP). Input = packed NV12
 * visible frame; output = Annex-B slice, with SPS/PPS prepended on IDR. */
int32_t bsp_amdgpu_vcn_h264_enc_open(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp);
#define BSP_VCN_H264_ENC_FLAG_CABAC 1u
int32_t bsp_amdgpu_vcn_h264_enc_open_ex(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp, uint32_t flags);
int32_t bsp_amdgpu_vcn_h264_enc_frame(uint32_t inst, const uint8_t *nv12, uint32_t in_cap,
        uint8_t *out, uint32_t out_cap, uint32_t *out_size, int force_idr);
int32_t bsp_amdgpu_vcn_h264_enc_close(uint32_t inst);

/* Hardware H.265/HEVC Main profile encode (IDR/P, fixed QP, packed NV12/P010 input). */
int32_t bsp_amdgpu_vcn_h265_enc_open(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp);
#define BSP_VCN_H265_ENC_FLAG_10BIT 1u
int32_t bsp_amdgpu_vcn_h265_enc_open_ex(uint32_t inst, uint32_t width, uint32_t height, uint32_t qp, uint32_t flags);
int32_t bsp_amdgpu_vcn_h265_enc_frame(uint32_t inst, const uint8_t *nv12, uint32_t in_cap,
        uint8_t *out, uint32_t out_cap, uint32_t *out_size, int force_idr);
int32_t bsp_amdgpu_vcn_h265_enc_close(uint32_t inst);

/* Hardware AV1 Main encode (key/P, packed NV12/P010 input).
 * bit_depth is 8 (NV12) or 10 (P010). Output is raw AV1 OBU data;
 * temporal delimiter/sequence are emitted automatically per packet. */
int32_t bsp_amdgpu_vcn_av1_enc_open(uint32_t inst, uint32_t width, uint32_t height, uint32_t qindex);
int32_t bsp_amdgpu_vcn_av1_enc_open_ex(uint32_t inst, uint32_t width, uint32_t height,
        uint32_t qindex, uint32_t bit_depth);
int32_t bsp_amdgpu_vcn_av1_enc_frame(uint32_t inst, const uint8_t *src, uint32_t in_cap,
        uint8_t *out, uint32_t out_cap, uint32_t *out_size, int force_key);
int32_t bsp_amdgpu_vcn_av1_enc_close(uint32_t inst);

/* Fill `bytes` at physical address `phys` with `value` (32-bit words) through
 * the GPU GART window.  Returns 0 on fence completion, negative on error. */
int32_t bsp_amdgpu_gpu_fill_phys(uint64_t phys, uint32_t bytes,
        uint32_t value);
/* c[i] = a[i] + b[i] over three physical buffers via GPU GART zero copy. */
int32_t bsp_amdgpu_gpu_add3_phys(uint64_t a_phys, uint64_t b_phys,
        uint64_t c_phys, uint32_t bytes);

/* Copy a w x h 32-bit pixel rectangle between physical buffers through the
 * GPU compute engine. Pitches are in bytes; the destination may be the GPU
 * framebuffer aperture. Returns 0 after the GPU fence completes. */
int32_t bsp_amdgpu_gpu_copy_rect_phys(uint64_t src_phys, uint32_t src_pitch,
        uint64_t dst_phys, uint32_t dst_pitch,
        uint32_t sx, uint32_t sy, uint32_t dx, uint32_t dy,
        uint32_t w, uint32_t h);

/* Map a physical buffer into the GPU GART window and return its GPU VA.
 * Requires bsp_amdgpu_gpu_init(); returns 0 on failure. */
uint64_t bsp_amdgpu_gpu_map_phys(uint64_t phys, uint32_t bytes);

/* Release a mapping pinned by bsp_amdgpu_gpu_map_phys() after the GPU work
 * that references its GPU VA has completed. */
void bsp_amdgpu_gpu_unmap_phys(uint64_t gva);

/* Launch an arbitrary gfx1151 compute kernel.  The code is copied into the
 * runtime's dynamic shader resident window and cached by pointer; karg is the
 * raw kernarg payload placed at the user-SGPR karg region.  Returns 0 after the
 * GPU fence completes, -3 on fence timeout, negative on bad arguments. */
int32_t bsp_amdgpu_gpu_launch(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes);

/* Same as bsp_amdgpu_gpu_launch with explicit workgroup local dimensions
 * (local_x*local_y*local_z <= 1024). */
int32_t bsp_amdgpu_gpu_launch_lsize(const uint32_t* code, uint32_t code_words,
        uint32_t rsrc1, uint32_t rsrc2, uint32_t rsrc3,
        uint32_t local_x, uint32_t local_y, uint32_t local_z,
        uint32_t groups_x, uint32_t groups_y, uint32_t groups_z,
        const void* karg, uint32_t karg_bytes);

/* One kernel dispatch for the staged submission calls below. */
typedef struct {
    const uint32_t* code;
    uint32_t code_words;
    uint32_t rsrc1, rsrc2, rsrc3;
    uint32_t local_x, local_y, local_z;
    uint32_t groups_x, groups_y, groups_z;
    const void* karg;
    uint32_t karg_bytes;
} bsp_amdgpu_gpu_launch_t;

/* Flags for bsp_amdgpu_gpu_launch_staged(). */
#define BSP_LAUNCH_INVALIDATE 1u  /* invalidate the GPU caches before the
                                   * dispatch; without it the CP can fetch a
                                   * stale kernarg and never retire */
#define BSP_LAUNCH_WRITEBACK  2u  /* write the caches back after it; only
                                   * needed before the CPU reads memory */
#define BSP_LAUNCH_WAIT_PREV  4u  /* emit a CP WAIT_REG_MEM on the previous
                                   * release fence before this dispatch;
                                   * strict ordering for dependent waves */

/* Stage one dispatch: packets and a release fence are written into the ring
 * but the CP write pointer stays put, so the kernel does not start yet.
 * bsp_amdgpu_gpu_submit_staged() waits for the previously submitted dispatch
 * to retire and then rings the doorbell for everything staged, which keeps
 * kernels strictly serialized while the CPU prepares the next one.
 * bsp_amdgpu_gpu_wait_staged() waits for the last submitted dispatch. */
int32_t bsp_amdgpu_gpu_launch_staged(const bsp_amdgpu_gpu_launch_t* d,
        uint32_t flags);
int32_t bsp_amdgpu_gpu_fence_staged(void);
int32_t bsp_amdgpu_gpu_submit_staged(void);
int32_t bsp_amdgpu_gpu_wait_staged(void);

#endif
