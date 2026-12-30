/*
 * Apple AVD (T8132 / M4) H.264 decoder bring-up.
 *
 * The instruction builder follows the Linux apple-avd legacy open-firmware
 * path (GPL-2.0), with a small standalone H.264 parser and DPB tracker.
 */
#include "avd_h264.h"
#include "hevc/h265.h"

#include <bsp/bsp_dart.h>
#include <ewoksys/dma.h>
#include <ewoksys/syscall.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* ------------------------------------------------------------------ */
/* Minimal V4L2 stateless H.264 structures (from linux/v4l2-controls.h) */
/* ------------------------------------------------------------------ */

#define V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE            0x01
#define V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS  0x02
#define V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO      0x04
#define V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED  0x08
#define V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY                   0x10
#define V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD          0x20
#define V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE             0x40

struct v4l2_ctrl_h264_sps {
    uint8_t profile_idc;
    uint8_t constraint_set_flags;
    uint8_t level_idc;
    uint8_t seq_parameter_set_id;
    uint8_t chroma_format_idc;
    uint8_t bit_depth_luma_minus8;
    uint8_t bit_depth_chroma_minus8;
    uint8_t log2_max_frame_num_minus4;
    uint8_t pic_order_cnt_type;
    uint8_t log2_max_pic_order_cnt_lsb_minus4;
    uint8_t max_num_ref_frames;
    uint8_t num_ref_frames_in_pic_order_cnt_cycle;
    int32_t offset_for_ref_frame[255];
    int32_t offset_for_non_ref_pic;
    int32_t offset_for_top_to_bottom_field;
    uint16_t pic_width_in_mbs_minus1;
    uint16_t pic_height_in_map_units_minus1;
    uint32_t flags;
};

#define V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE                           0x0001
#define V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT        0x0002
#define V4L2_H264_PPS_FLAG_WEIGHTED_PRED                                 0x0004
#define V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT              0x0008
#define V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED                        0x0010
#define V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT                     0x0020
#define V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE                            0x0040
#define V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT                        0x0080

struct v4l2_ctrl_h264_pps {
    uint8_t pic_parameter_set_id;
    uint8_t seq_parameter_set_id;
    uint8_t num_slice_groups_minus1;
    uint8_t num_ref_idx_l0_default_active_minus1;
    uint8_t num_ref_idx_l1_default_active_minus1;
    uint8_t weighted_bipred_idc;
    int8_t pic_init_qp_minus26;
    int8_t pic_init_qs_minus26;
    int8_t chroma_qp_index_offset;
    int8_t second_chroma_qp_index_offset;
    uint16_t flags;
};

struct v4l2_ctrl_h264_scaling_matrix {
    uint8_t scaling_list_4x4[6][16];
    uint8_t scaling_list_8x8[6][64];
};

struct v4l2_h264_weight_factors {
    int16_t luma_weight[32];
    int16_t luma_offset[32];
    int16_t chroma_weight[32][2];
    int16_t chroma_offset[32][2];
};

#define V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, slice) \
    ((((pps)->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) && \
      ((slice)->slice_type == V4L2_H264_SLICE_TYPE_P || \
       (slice)->slice_type == V4L2_H264_SLICE_TYPE_SP)) || \
     (((pps)->weighted_bipred_idc == 1) && \
      (slice)->slice_type == V4L2_H264_SLICE_TYPE_B))

struct v4l2_ctrl_h264_pred_weights {
    uint16_t luma_log2_weight_denom;
    uint16_t chroma_log2_weight_denom;
    struct v4l2_h264_weight_factors weight_factors[2];
};

#define V4L2_H264_TOP_FIELD_REF     0x1
#define V4L2_H264_BOTTOM_FIELD_REF  0x2
#define V4L2_H264_FRAME_REF         0x3

struct v4l2_h264_reference {
    uint8_t fields;
    uint8_t index;
};

#define V4L2_H264_NUM_DPB_ENTRIES 16
#define V4L2_H264_REF_LIST_LEN    32

#define V4L2_H264_SLICE_TYPE_P  0
#define V4L2_H264_SLICE_TYPE_B  1
#define V4L2_H264_SLICE_TYPE_I  2
#define V4L2_H264_SLICE_TYPE_SP 3
#define V4L2_H264_SLICE_TYPE_SI 4

#define V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED 0x01
#define V4L2_H264_SLICE_FLAG_SP_FOR_SWITCH          0x02

struct v4l2_ctrl_h264_slice_params {
    uint32_t header_bit_size;
    uint32_t first_mb_in_slice;
    uint8_t slice_type;
    uint8_t colour_plane_id;
    uint8_t redundant_pic_cnt;
    uint8_t cabac_init_idc;
    int8_t slice_qp_delta;
    int8_t slice_qs_delta;
    uint8_t disable_deblocking_filter_idc;
    int8_t slice_alpha_c0_offset_div2;
    int8_t slice_beta_offset_div2;
    uint8_t num_ref_idx_l0_active_minus1;
    uint8_t num_ref_idx_l1_active_minus1;
    uint8_t reserved;
    struct v4l2_h264_reference ref_pic_list0[V4L2_H264_REF_LIST_LEN];
    struct v4l2_h264_reference ref_pic_list1[V4L2_H264_REF_LIST_LEN];
    uint32_t flags;
};

#define V4L2_H264_DPB_ENTRY_FLAG_VALID     0x01
#define V4L2_H264_DPB_ENTRY_FLAG_ACTIVE    0x02
#define V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM 0x04
#define V4L2_H264_DPB_ENTRY_FLAG_FIELD     0x08

struct v4l2_h264_dpb_entry {
    uint64_t reference_ts;
    uint32_t pic_num;
    uint16_t frame_num;
    uint8_t fields;
    uint8_t reserved[5];
    int32_t top_field_order_cnt;
    int32_t bottom_field_order_cnt;
    uint32_t flags;
};

#define V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC     0x01
#define V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC   0x02
#define V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD 0x04
#define V4L2_H264_DECODE_PARAM_FLAG_PFRAME      0x08
#define V4L2_H264_DECODE_PARAM_FLAG_BFRAME      0x10

struct v4l2_ctrl_h264_decode_params {
    struct v4l2_h264_dpb_entry dpb[V4L2_H264_NUM_DPB_ENTRIES];
    uint16_t nal_ref_idc;
    uint16_t frame_num;
    int32_t top_field_order_cnt;
    int32_t bottom_field_order_cnt;
    uint16_t idr_pic_id;
    uint16_t pic_order_cnt_lsb;
    int32_t delta_pic_order_cnt_bottom;
    int32_t delta_pic_order_cnt0;
    int32_t delta_pic_order_cnt1;
    uint32_t dec_ref_pic_marking_bit_size;
    uint32_t pic_order_cnt_bit_size;
    uint32_t slice_group_change_cycle;
    uint32_t reserved;
    uint32_t flags;
};

/* ------------------------------------------------------------------ */
/* AVD instruction definitions (avd-inst.h)                           */
/* ------------------------------------------------------------------ */

#define BIT(n) (1U << (n))
#define GENMASK(h, l) (((0xffffffffU) >> (31 - (h))) & ((0xffffffffU) << (l)))
#define FIELD_PREP(mask, val) (((uint32_t)(val) << __builtin_ctz(mask)) & (mask))

#define AVD_OP_EXEC                 FIELD_PREP(GENMASK(31, 24), 0x2b)
#define AVD_OP_EXEC_FIFO_MASK(v)    FIELD_PREP(GENMASK(3, 0), v)
#define AVD_OP_EXEC_FIFO_IDX(v)     FIELD_PREP(GENMASK(7, 4), v)
#define AVD_OP_EXEC_FLAG_START_REV3(v) FIELD_PREP(BIT(8), !!(v))
#define AVD_OP_EXEC_FLAG_START_REV4(v) FIELD_PREP(BIT(9), !!(v))
#define AVD_OP_EXEC_FLAG_END(v)     FIELD_PREP(BIT(10), !!(v))

#define AVD_OP_HDR                  FIELD_PREP(GENMASK(31, 20), 0x2db)
#define AVD_OP_HDR_CONST            FIELD_PREP(GENMASK(10, 0), 0x2e0)
#define AVD_OP_HDR_FLAG_PACKED(v)   FIELD_PREP(BIT(10), !!(v))
#define AVD_OP_HDR_FLAG_DECOMP(v)   FIELD_PREP(BIT(12), !!(v))
#define AVD_OP_HDR_FLAG_INTRA(v)    FIELD_PREP(BIT(13), !!(v))
#define AVD_OP_HDR_FLAG_PIPE_STATE(v) FIELD_PREP(BIT(19), !!(v))

#define AVD_OP_WEIGHTS_HDR          FIELD_PREP(GENMASK(31, 20), 0x2dd)
#define AVD_OP_WEIGHTS_HDR_CHROMA(v) FIELD_PREP(GENMASK(2, 0), v)
#define AVD_OP_WEIGHTS_HDR_LUMA(v)  FIELD_PREP(GENMASK(5, 3), v)
#define AVD_OP_WEIGHTS_HDR_FLAG0(v) FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_WEIGHTS_HDR_FLAG1(v) FIELD_PREP(BIT(7), !!(v))

#define AVD_OP_WEIGHTS              FIELD_PREP(GENMASK(31, 20), 0x2de)
#define AVD_OP_WEIGHTS_WEIGHT(v)    FIELD_PREP(GENMASK(8, 0), v)
#define AVD_OP_WEIGHTS_INDEX(v)     FIELD_PREP(GENMASK(12, 9), v)
#define AVD_OP_WEIGHTS_LIST_IDX(v)  FIELD_PREP(BIT(13), v)
#define AVD_OP_WEIGHTS_IDENT(v)     FIELD_PREP(GENMASK(16, 14), v)

#define AVD_OP_OFFSETS              FIELD_PREP(GENMASK(31, 20), 0x2df)
#define AVD_OP_OFFSETS_OFFSET(v)    FIELD_PREP(GENMASK(15, 0), v)

#define AVD_OP_CODED_DATA           FIELD_PREP(GENMASK(31, 20), 0x2d8)
#define AVD_OP_CODED_DATA_ADDR_BITS 13
#define AVD_OP_CODED_DATA_ADDR(v)   FIELD_PREP(GENMASK(AVD_OP_CODED_DATA_ADDR_BITS - 1, 0), v)
#define AVD_CODED_DATA_ADDR_BITS    (32 + AVD_OP_CODED_DATA_ADDR_BITS)
#define AVD_OP_CODED_DATA_FLAG0(v)  FIELD_PREP(BIT(13), !!(v))
#define AVD_OP_CODED_DATA_FLAG1(v)  FIELD_PREP(BIT(14), !!(v))
#define AVD_OP_CODED_DATA_BIT_OFF(v) FIELD_PREP(GENMASK(18, 15), v)

#define AVD_OP_SL_LOC               FIELD_PREP(GENMASK(31, 24), 0x2c)
#define AVD_OP_SL_LOC_X(v)          FIELD_PREP(GENMASK(11, 0), v)
#define AVD_OP_SL_LOC_Y(v)          FIELD_PREP(GENMASK(23, 12), v)

#define AVD_OP_SL_DIM_START         FIELD_PREP(GENMASK(31, 24), 0x2a)
#define AVD_OP_SL_DIM_START_X(v)    FIELD_PREP(GENMASK(11, 0), v)
#define AVD_OP_SL_DIM_START_Y(v)    FIELD_PREP(GENMASK(23, 12), v)

#define AVD_SL_DIM_END_X(v)         FIELD_PREP(GENMASK(11, 0), v)
#define AVD_SL_DIM_END_Y(v)         FIELD_PREP(GENMASK(23, 12), v)
#define AVD_SL_DIM_END_ROW(v)       FIELD_PREP(GENMASK(31, 28), v)
#define AVD_SL_DIM_END_COL(v)       FIELD_PREP(GENMASK(27, 24), v)

#define AVD_OP_SL_REF               FIELD_PREP(GENMASK(31, 24), 0x2d)
#define AVD_OP_SL_REF_MAX_MERGE(v)  FIELD_PREP(GENMASK(3, 1), v)
#define AVD_OP_SL_REF_FLAG0(v)      FIELD_PREP(BIT(4), !!(v))
#define AVD_OP_SL_REF_FLAG_CABAC(v) FIELD_PREP(BIT(5), !!(v))
#define AVD_OP_SL_REF_FLAG1(v)      FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_SL_REF_NUM_L0(v)     FIELD_PREP(GENMASK(15, 11), v)
#define AVD_OP_SL_REF_NUM_L1(v)     FIELD_PREP(GENMASK(10, 7), v)
#define AVD_OP_SL_REF_FLAG2(v)      FIELD_PREP(BIT(15), !!(v))
#define AVD_OP_SL_REF_SLICE_P(v)    FIELD_PREP(BIT(16), !!(v))
#define AVD_OP_SL_REF_SLICE_I(v)    FIELD_PREP(BIT(17), !!(v))
#define AVD_OP_SL_REF_SLICE_B(v)    FIELD_PREP(BIT(18), !!(v))

#define AVD_OP_QP                   FIELD_PREP(GENMASK(31, 20), 0x2d9)
#define AVD_OP_QP_CR_OFF(v)         FIELD_PREP(GENMASK(4, 0), v)
#define AVD_OP_QP_CB_OFF(v)         FIELD_PREP(GENMASK(9, 5), v)
#define AVD_OP_QP_VAL(v)            FIELD_PREP(GENMASK(17, 10), v)

#define AVD_OP_DBLK                 FIELD_PREP(GENMASK(31, 20), 0x2da)
#define AVD_OP_DBLK_FLAG_SAO_CHROMA(v) FIELD_PREP(BIT(6), !!(v))
#define AVD_OP_DBLK_FLAG_SAO_LUMA(v) FIELD_PREP(BIT(7), !!(v))
#define AVD_OP_DBLK_OFF0(v)         FIELD_PREP(GENMASK(11, 8), v)
#define AVD_OP_DBLK_OFF1(v)         FIELD_PREP(GENMASK(16, 12), v)
#define AVD_OP_DBLK_FLAG_EN(v)      FIELD_PREP(BIT(16), !!(v))
#define AVD_OP_DBLK_FLAG_FULL_EN(v) FIELD_PREP(BIT(17), !!(v))
#define AVD_OP_DBLK_FLAG_TILES_EN(v) FIELD_PREP(BIT(18), !!(v))
#define AVD_OP_DBLK_FLAG_PCM_EN(v) FIELD_PREP(BIT(19), !!(v))

#define AVD_OP_REF                  FIELD_PREP(GENMASK(31, 20), 0x2dc)
#define AVD_OP_REF_DBP_IDX(v)       FIELD_PREP(GENMASK(3, 0), v)
#define AVD_OP_REF_LOOP_IDX(v)      FIELD_PREP(GENMASK(7, 4), v)
#define AVD_OP_REF_LIST_IDX(v)      FIELD_PREP(GENMASK(11, 8), v)

#define AVD_HDR_CODEC_MODE(v)       FIELD_PREP(GENMASK(28, 24), v)
#define AVD_HDR_WIDTH(v)            FIELD_PREP(GENMASK(15, 0), v)
#define AVD_HDR_HEIGHT(v)           FIELD_PREP(GENMASK(31, 16), v)

#define AVD_HDR_FEAT_H264           FIELD_PREP(GENMASK(3, 0), 10)
#define AVD_HDR_FEAT_PIPE_STATE_EN(v) FIELD_PREP(GENMASK(7, 4), (v) ? 3 : 0)
#define AVD_HDR_FEAT_H26X           FIELD_PREP(BIT(20), 1)
#define AVD_HDR_FEAT_COMMON         FIELD_PREP(BIT(21), 1)

#define AVD_HDR_COMMON_FLAG0(v)     FIELD_PREP(BIT(0), !!(v))
#define AVD_HDR_COMMON_TR_INTRA(v) FIELD_PREP(GENMASK(4, 1), v)
#define AVD_HDR_COMMON_TR_INTER(v) FIELD_PREP(GENMASK(7, 4), v)
#define AVD_HDR_COMMON_LUMA_TBS(v) FIELD_PREP(GENMASK(8, 7), v)
#define AVD_HDR_COMMON_MIN_LUMA_TBS(v) FIELD_PREP(GENMASK(10, 9), v)
#define AVD_HDR_COMMON_CHROMA_FORMAT(v) FIELD_PREP(GENMASK(26, 24), v)
#define AVD_HDR_COMMON_BIT_DEPTH_L(v) FIELD_PREP(GENMASK(18, 15), v)
#define AVD_HDR_COMMON_BIT_DEPTH_C(v) FIELD_PREP(GENMASK(23, 19), v)
#define AVD_HDR_COMMON_LUMA_CBS(v)  FIELD_PREP(GENMASK(12, 11), v)
#define AVD_HDR_COMMON_MIN_LUMA_CBS(v) FIELD_PREP(GENMASK(10, 9), v)

#define AVD_HDR_H26X_QP_OFFSET_CR(v) FIELD_PREP(GENMASK(4, 0), v)
#define AVD_HDR_H26X_QP_OFFSET_CB(v) FIELD_PREP(GENMASK(9, 5), v)

#define AVD_SCALING_I0(v)           FIELD_PREP(GENMASK(7, 0), v)
#define AVD_SCALING_I1(v)           FIELD_PREP(GENMASK(15, 8), v)
#define AVD_SCALING_I2(v)           FIELD_PREP(GENMASK(23, 16), v)
#define AVD_SCALING_I3(v)           FIELD_PREP(GENMASK(31, 24), v)

#define AVD_REF_NUM(v)              FIELD_PREP(GENMASK(31, 28), v)
#define AVD_REF_FLAG_CONST          FIELD_PREP(BIT(24), 1)
#define AVD_REF_FLAG_LONG(v)        FIELD_PREP(BIT(17), !!(v))
#define AVD_REF_DELTA_POC(v)        FIELD_PREP(GENMASK(16, 0), v)

#define H264_SCL_DIMS (0x1000000U | ((64 / 4) << 5) | (((16 / 4) << 5) - 1))
#define h264_FLAG_CI_PRED(v)            FIELD_PREP(BIT(19), !!(v))
#define H264_FLAG_ENTROPY_CODING_MODE(v) FIELD_PREP(BIT(20), !!(v))
#define H264_FLAG_NOT_IDR(v)            FIELD_PREP(BIT(21), !!(v))
#define H264_TRANSFORM_8X8_MODE(v)      FIELD_PREP(BIT(7), !!(v))

/* ------------------------------------------------------------------ */
/* Hardware / DMA context                                              */
/* ------------------------------------------------------------------ */

#define AVD_CTRL_PHYS   0x3a1100000ULL
#define AVD_CTRL_SIZE   0x10000u
#define AVD_CODE_PHYS   0x3a1080000ULL
#define AVD_CODE_SIZE   0x14000u
#define AVD_SRAM_PHYS   0x3a1094000ULL
#define AVD_SRAM_SIZE   0x14000u
#define AVD_PIODMA_PHYS 0x3a1070000ULL
#define AVD_PIODMA_SIZE 0x4000u
#define AVD_MBOX_PHYS   0x3a10a8000ULL
#define AVD_MBOX_SIZE   0x4000u
#define AVD_DART_PHYS   0x3a1020000ULL
#define PMGR_PHYS       0x380700000ULL
#define PMGR_SIZE       0x14000u

#define AVD_ALIGN 256u
#define AVD_MAX_INST 512
#define AVD_CODEC_H264 1

struct avd_buf {
    uint8_t* cpu;
    uint64_t iova;
    uint64_t pa;
    uint32_t size;
    uint32_t map_size;
};

struct avd_comp {
    uint32_t size;
    uint32_t start_offset;
    uint32_t offsets[4];
};

struct avd_segment {
    uint32_t num;
    uint32_t inst[AVD_MAX_INST];
};

struct avd_job {
    uint32_t codec;
    uint32_t num;
    uint32_t max;
    uint32_t cap;
    bool overflow;
    struct avd_segment* segments;
};

struct avd_bank {
    bool pending_intra;
    bool intra_header;
    bool monochrome;
    struct avd_buf pipe_state;
    struct avd_buf above_info;
    struct avd_buf lf_above_info;
    struct avd_buf lf_above;
    struct avd_buf ip_above;
    struct avd_buf mv_above_info;
    struct avd_buf az_above;
    struct avd_buf lf_left;
    struct avd_buf lf_left_info;
    struct avd_buf sw_left;
};

struct avd_frame_slot {
    struct avd_buf buf;
    uint32_t serial;
    bool in_dpb;
    bool h264_intra;
    bool in_use;
    uint32_t vp9_width;
    uint32_t vp9_height;
};

struct sw_dpb_entry {
    bool used;
    bool long_term;
    uint32_t frame_num;
    int32_t top_poc;
    int32_t bottom_poc;
    uint32_t fields;
    uint64_t ts;
    int slot;
};

struct h264_mmco_op {
    uint32_t op;
    uint32_t arg1;
    uint32_t arg2;
};

struct h264_slice_info {
    uint32_t nal_ref_idc;
    uint32_t nal_unit_type;
    bool idr;
    uint32_t idr_pic_id;
    uint32_t slice_type;
    uint32_t first_mb_in_slice;
    uint32_t pps_id;
    uint32_t frame_num;
    uint32_t pic_order_cnt_lsb;
    int32_t delta_pic_order_cnt_bottom;
    int32_t delta_pic_order_cnt0;
    int32_t delta_pic_order_cnt1;
    uint32_t pic_order_cnt_bit_size;
    uint32_t dec_ref_pic_marking_bit_size;
    uint32_t header_bit_size;
    bool no_output_of_prior_pics;
    bool long_term_reference;
    bool adaptive_marking;
    uint32_t mmco_count;
    struct h264_mmco_op mmco[64];
};

struct avd_ctx {
    volatile uint32_t* ctrl;
    volatile uint32_t* mbox;
    volatile uint32_t* piodma;
    volatile uint32_t* code;
    volatile uint32_t* pmgr;
    bsp_dart_hw_t dart;
    uint64_t next_iova;

    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t image_fmt;
    bool decomp;
    struct avd_comp comp;
    uint32_t linear_size;
    uint32_t frame_size;
    uint32_t fifo_size;
    uint32_t pp_kicks;
    bool is_hevc;
    void* hevc_state;
    void* vp9_state;
    struct avd_buf fifo_inst;
    struct avd_buf input;

    struct avd_bank bank;
    struct avd_job job;

    int nslots;
    struct avd_frame_slot slots[16];
    uint32_t next_serial;

    struct sw_dpb_entry dpb[V4L2_H264_NUM_DPB_ENTRIES];
    int prev_poc_msb;
    int prev_poc_lsb;
    bool prev_poc_valid;
    int max_long_term_frame_idx;

    struct v4l2_ctrl_h264_sps sps_tbl[32];
    bool sps_valid[32];
    struct v4l2_ctrl_h264_pps pps_tbl[256];
    bool pps_valid[256];
    struct v4l2_ctrl_h264_scaling_matrix scaling;
};

static bool g_avd_stream_mode = false;

struct avd_h264_run {
    const struct v4l2_ctrl_h264_sps* sps;
    const struct v4l2_ctrl_h264_pps* pps;
    const struct v4l2_ctrl_h264_decode_params* decode_params;
    const struct v4l2_ctrl_h264_slice_params* slice_params;
    const struct v4l2_ctrl_h264_scaling_matrix* scaling_matrix;
    const struct v4l2_ctrl_h264_pred_weights* pred_weights;
    uint32_t num_valid;
    int32_t cur_poc;
    struct {
        uint64_t mv_color;
    } addresses;
    uint64_t coded_in;
    uint64_t y_out;
    uint64_t uv_out;
    uint64_t comp_out;
    struct avd_frame_slot* dst;
};

/* ------------------------------------------------------------------ */
/* Small utilities                                                     */
/* ------------------------------------------------------------------ */

static inline uint32_t div_round_up(uint32_t n, uint32_t d)
{
    return (n + d - 1) / d;
}

static inline uint32_t align_up(uint32_t x, uint32_t a)
{
    return (x + a - 1) & ~(a - 1);
}

static inline uint32_t rd32(volatile uint32_t* base, uint32_t off)
{
    return base[off >> 2];
}

static inline void wr32(volatile uint32_t* base, uint32_t off, uint32_t val)
{
    base[off >> 2] = val;
}

static inline void dsb(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

static int read_file_all(const char* path, uint8_t** out, uint32_t* out_len)
{
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return -1;
    uint32_t cap = 1 << 20;
    uint32_t len = 0;
    uint8_t* buf = (uint8_t*)malloc(cap);
    if (!buf) {
        close(fd);
        return -1;
    }
    for (;;) {
        if (len + 65536 > cap) {
            uint32_t ncap = cap * 2;
            uint8_t* nb = (uint8_t*)realloc(buf, ncap);
            if (!nb) {
                free(buf);
                close(fd);
                return -1;
            }
            buf = nb;
            cap = ncap;
        }
        int n = (int)read(fd, buf + len, cap - len);
        if (n < 0) {
            free(buf);
            close(fd);
            return -1;
        }
        if (n == 0)
            break;
        len += (uint32_t)n;
    }
    close(fd);
    *out = buf;
    *out_len = len;
    return 0;
}

static int write_file_all(const char* path, const uint8_t* buf, uint32_t len)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0)
        return -1;
    uint32_t off = 0;
    while (off < len) {
        int n = (int)write(fd, buf + off, len - off);
        if (n <= 0) {
            close(fd);
            return -1;
        }
        off += (uint32_t)n;
    }
    close(fd);
    return 0;
}

/* ------------------------------------------------------------------ */
/* Bitstream helpers                                                   */
/* ------------------------------------------------------------------ */

struct br {
    const uint8_t* buf;
    uint32_t len;
    uint32_t bitpos;
    bool err;
};

static int br_bit(struct br* b)
{
    if (b->bitpos >= b->len * 8) {
        b->err = true;
        return 0;
    }
    uint8_t v = b->buf[b->bitpos >> 3];
    int bit = (v >> (7 - (b->bitpos & 7))) & 1;
    b->bitpos++;
    return bit;
}

static uint32_t br_bits(struct br* b, int n)
{
    uint32_t v = 0;
    if (n < 0 || n > 32) {
        b->err = true;
        return 0;
    }
    for (int i = 0; i < n; i++)
        v = (v << 1) | (uint32_t)br_bit(b);
    return v;
}

static uint32_t br_ue(struct br* b)
{
    int zeros = 0;
    while (!br_bit(b)) {
        if (b->err)
            return 0;
        zeros++;
        if (zeros >= 32) {
            b->err = true;
            return 0;
        }
    }
    if (b->err || zeros == 0)
        return 0;
    uint32_t suffix = br_bits(b, zeros);
    return ((1u << zeros) - 1u) + suffix;
}

static int32_t br_se(struct br* b)
{
    uint32_t u = br_ue(b);
    if (b->err)
        return 0;
    if (u & 1)
        return (int32_t)((u >> 1) + 1);
    return -(int32_t)(u >> 1);
}

static int bit_at(const uint8_t* buf, uint32_t bitpos)
{
    return (buf[bitpos >> 3] >> (7 - (bitpos & 7))) & 1;
}

static bool br_more_rbsp(const struct br* b)
{
    int64_t total = (int64_t)b->len * 8;
    int64_t stop = total - 1;
    while (stop >= 0 && !bit_at(b->buf, (uint32_t)stop))
        stop--;
    return stop >= 0 && (int64_t)b->bitpos < stop;
}

static void skip_scaling_list(struct br* b, int size)
{
    int last_scale = 8;
    int next_scale = 8;
    for (int j = 0; j < size && !b->err; j++) {
        if (next_scale != 0) {
            int delta = br_se(b);
            next_scale = (last_scale + delta + 256) % 256;
        }
        int val = (next_scale == 0) ? last_scale : next_scale;
        last_scale = val;
    }
}

static int nal_to_rbsp(const uint8_t* ebsp, uint32_t len,
        uint8_t* rbsp, uint32_t* rbsp_len, uint32_t* eb_map)
{
    uint32_t o = 0;
    uint32_t zeros = 0;
    uint32_t i = 0;
    while (i < len) {
        uint8_t b = ebsp[i];
        if (zeros >= 2 && b == 0x03) {
            i++;
            zeros = 0;
            continue;
        }
        if (o >= len)
            return -1;
        rbsp[o] = b;
        if (eb_map)
            eb_map[o] = i;
        o++;
        if (b == 0)
            zeros++;
        else
            zeros = 0;
        i++;
    }
    *rbsp_len = o;
    return 0;
}

struct nal_unit {
    uint32_t off;
    uint32_t len;
    uint8_t type;
    uint8_t ref_idc;
};

static int next_nal(const uint8_t* buf, uint32_t size, uint32_t* cursor,
        struct nal_unit* out)
{
    uint32_t pos = *cursor;
    while (pos + 3 <= size) {
        if (buf[pos] == 0 && buf[pos + 1] == 0 &&
                (buf[pos + 2] == 1 || (buf[pos + 2] == 0 &&
                        pos + 4 <= size && buf[pos + 3] == 1))) {
            break;
        }
        pos++;
    }
    if (pos + 3 > size) {
        *cursor = size;
        return 0;
    }
    uint32_t start = pos + ((buf[pos + 2] == 1) ? 3 : 4);
    if (start >= size) {
        *cursor = size;
        return 0;
    }
    uint32_t i = start;
    while (i + 3 <= size) {
        if (buf[i] == 0 && buf[i + 1] == 0 &&
                (buf[i + 2] == 1 ||
                 (buf[i + 2] == 0 && i + 4 <= size && buf[i + 3] == 1)))
            break;
        i++;
    }
    uint32_t end = (i + 3 <= size) ? i : size;
    *cursor = end;
    while (end > start && buf[end - 1] == 0)
        end--;
    if (end <= start)
        return next_nal(buf, size, cursor, out);
    uint8_t hdr = buf[start];
    if (hdr & 0x80)
        return next_nal(buf, size, cursor, out);
    out->off = start;
    out->len = end - start;
    out->type = hdr & 0x1f;
    out->ref_idc = (hdr >> 5) & 3;
    return 1;
}

/* ------------------------------------------------------------------ */
/* SPS / PPS parsing                                                   */
/* ------------------------------------------------------------------ */

static bool high_profile(int profile_idc)
{
    switch (profile_idc) {
    case 100: case 110: case 122: case 244: case 44: case 83:
    case 86: case 118: case 128: case 138: case 139: case 134: case 135:
        return true;
    default:
        return false;
    }
}

static int h264_parse_sps(const uint8_t* nal, uint32_t len,
        struct v4l2_ctrl_h264_sps* sps, bool* has_scaling)
{
    uint8_t* rbsp = (uint8_t*)malloc(len);
    if (!rbsp)
        return -1;
    uint32_t rlen = 0;
    if (nal_to_rbsp(nal, len, rbsp, &rlen, NULL) != 0) {
        free(rbsp);
        return -1;
    }
    memset(sps, 0, sizeof(*sps));
    struct br b = { rbsp, rlen, 8, false };
    sps->profile_idc = (uint8_t)br_bits(&b, 8);
    sps->constraint_set_flags = (uint8_t)br_bits(&b, 8);
    sps->level_idc = (uint8_t)br_bits(&b, 8);
    sps->seq_parameter_set_id = (uint8_t)br_ue(&b);
    if (b.err || sps->seq_parameter_set_id >= 32)
        goto err;
    sps->chroma_format_idc = 1;
    sps->flags = 0;
    if (high_profile(sps->profile_idc)) {
        sps->chroma_format_idc = (uint8_t)br_ue(&b);
        if (sps->chroma_format_idc > 3)
            goto err;
        if (sps->chroma_format_idc == 3) {
            if (br_bit(&b))
                sps->flags |= V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE;
        }
        sps->bit_depth_luma_minus8 = (uint8_t)br_ue(&b);
        sps->bit_depth_chroma_minus8 = (uint8_t)br_ue(&b);
        if (sps->bit_depth_luma_minus8 > 6 || sps->bit_depth_chroma_minus8 > 6)
            goto err;
        if (br_bit(&b))
            sps->flags |= V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS;
        if (br_bit(&b)) {
            *has_scaling = true;
            int lists = (sps->chroma_format_idc != 3) ? 8 : 12;
            for (int i = 0; i < lists && !b.err; i++) {
                if (br_bit(&b))
                    skip_scaling_list(&b, i < 6 ? 16 : 64);
            }
        }
    }
    sps->log2_max_frame_num_minus4 = (uint8_t)br_ue(&b);
    if (sps->log2_max_frame_num_minus4 > 12)
        goto err;
    sps->pic_order_cnt_type = (uint8_t)br_ue(&b);
    if (sps->pic_order_cnt_type > 2)
        goto err;
    if (sps->pic_order_cnt_type == 0) {
        sps->log2_max_pic_order_cnt_lsb_minus4 = (uint8_t)br_ue(&b);
        if (sps->log2_max_pic_order_cnt_lsb_minus4 > 12)
            goto err;
    } else if (sps->pic_order_cnt_type == 1) {
        if (br_bit(&b))
            sps->flags |= V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO;
        sps->offset_for_non_ref_pic = br_se(&b);
        sps->offset_for_top_to_bottom_field = br_se(&b);
        sps->num_ref_frames_in_pic_order_cnt_cycle = (uint8_t)br_ue(&b);
        if (sps->num_ref_frames_in_pic_order_cnt_cycle > 255)
            goto err;
        for (int i = 0; i < sps->num_ref_frames_in_pic_order_cnt_cycle; i++)
            sps->offset_for_ref_frame[i] = br_se(&b);
    }
    sps->max_num_ref_frames = (uint8_t)br_ue(&b);
    if (sps->max_num_ref_frames > 16)
        goto err;
    if (br_bit(&b))
        sps->flags |= V4L2_H264_SPS_FLAG_GAPS_IN_FRAME_NUM_VALUE_ALLOWED;
    sps->pic_width_in_mbs_minus1 = (uint16_t)br_ue(&b);
    sps->pic_height_in_map_units_minus1 = (uint16_t)br_ue(&b);
    if (br_bit(&b))
        sps->flags |= V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY;
    else {
        if (br_bit(&b))
            sps->flags |= V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD;
    }
    if (br_bit(&b))
        sps->flags |= V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;
    if (br_bit(&b)) {
        for (int i = 0; i < 4; i++)
            (void)br_ue(&b);
    }
    if (b.err)
        goto err;
    free(rbsp);
    return 0;
err:
    free(rbsp);
    return -1;
}

static int h264_parse_pps(const uint8_t* nal, uint32_t len,
        struct v4l2_ctrl_h264_pps* pps,
        const struct v4l2_ctrl_h264_sps* sps, bool* has_scaling)
{
    uint8_t* rbsp = (uint8_t*)malloc(len);
    if (!rbsp)
        return -1;
    uint32_t rlen = 0;
    if (nal_to_rbsp(nal, len, rbsp, &rlen, NULL) != 0) {
        free(rbsp);
        return -1;
    }
    memset(pps, 0, sizeof(*pps));
    struct br b = { rbsp, rlen, 8, false };
    pps->pic_parameter_set_id = (uint8_t)br_ue(&b);
    pps->seq_parameter_set_id = (uint8_t)br_ue(&b);
    if (pps->pic_parameter_set_id > 255 || pps->seq_parameter_set_id >= 32)
        goto err;
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE;
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT;
    pps->num_slice_groups_minus1 = (uint8_t)br_ue(&b);
    pps->num_ref_idx_l0_default_active_minus1 = (uint8_t)br_ue(&b);
    pps->num_ref_idx_l1_default_active_minus1 = (uint8_t)br_ue(&b);
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_WEIGHTED_PRED;
    pps->weighted_bipred_idc = (uint8_t)br_bits(&b, 2);
    pps->pic_init_qp_minus26 = (int8_t)br_se(&b);
    pps->pic_init_qs_minus26 = (int8_t)br_se(&b);
    pps->chroma_qp_index_offset = (int8_t)br_se(&b);
    pps->second_chroma_qp_index_offset = pps->chroma_qp_index_offset;
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT;
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED;
    if (br_bit(&b))
        pps->flags |= V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT;
    if (b.err)
        goto err;
    if (br_more_rbsp(&b)) {
        if (br_bit(&b))
            pps->flags |= V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;
        if (br_bit(&b)) {
            *has_scaling = true;
            int count = 6;
            if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
                count += (sps && sps->chroma_format_idc == 3) ? 6 : 2;
            for (int i = 0; i < count && !b.err; i++) {
                if (br_bit(&b))
                    skip_scaling_list(&b, i < 6 ? 16 : 64);
            }
        }
        pps->second_chroma_qp_index_offset = (int8_t)br_se(&b);
    }
    if (b.err)
        goto err;
    free(rbsp);
    return 0;
err:
    free(rbsp);
    return -1;
}

/* ------------------------------------------------------------------ */
/* H.264 reference list / slice header parser                          */
/* ------------------------------------------------------------------ */

static int find_short_term_dpb(const struct v4l2_h264_dpb_entry* dpb,
        uint32_t cur_frame_num, uint32_t max_pic_num, int32_t target_pic_num)
{
    for (unsigned int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        int32_t dpb_pic_num;
        if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
            continue;
        if (dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
            continue;
        if (dpb[i].frame_num >= max_pic_num)
            continue;
        dpb_pic_num = dpb[i].frame_num;
        if (dpb[i].frame_num > cur_frame_num)
            dpb_pic_num -= (int32_t)max_pic_num;
        if (dpb_pic_num == target_pic_num)
            return (int)i;
    }
    return -1;
}

static int find_long_term_dpb(const struct v4l2_h264_dpb_entry* dpb,
        uint32_t lt_pic_num)
{
    for (unsigned int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
            continue;
        if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM))
            continue;
        if (dpb[i].frame_num == lt_pic_num)
            return (int)i;
    }
    return -1;
}

static int parse_ref_list_mod(struct br* b,
        const struct v4l2_ctrl_h264_sps* sps,
        const struct v4l2_ctrl_h264_decode_params* decode,
        uint32_t frame_num, struct v4l2_h264_reference* list,
        uint8_t num_active_minus1)
{
    uint32_t max_pic_num = 1u << (sps->log2_max_frame_num_minus4 + 4);
    uint32_t num_active = (uint32_t)num_active_minus1 + 1;
    int32_t pic_num_pred = (int32_t)frame_num;
    uint32_t ref_idx = 0;

    if (!br_bit(b))
        return b->err ? -1 : 0;

    for (unsigned int ops = 0; ops < V4L2_H264_REF_LIST_LEN + 1; ops++) {
        uint32_t idc = br_ue(b);
        int target;
        if (b->err)
            return -1;
        if (idc == 3)
            return 0;
        if (idc > 3 || ref_idx >= num_active)
            return -1;
        if (idc == 0 || idc == 1) {
            uint32_t diff_minus1 = br_ue(b);
            int32_t diff, pic_num_no_wrap, pic_num;
            if (b->err || diff_minus1 >= max_pic_num)
                return -1;
            diff = (int32_t)diff_minus1 + 1;
            if (idc == 0) {
                pic_num_no_wrap = pic_num_pred - diff;
                if (pic_num_no_wrap < 0)
                    pic_num_no_wrap += (int32_t)max_pic_num;
            } else {
                pic_num_no_wrap = pic_num_pred + diff;
                if (pic_num_no_wrap >= (int32_t)max_pic_num)
                    pic_num_no_wrap -= (int32_t)max_pic_num;
            }
            pic_num_pred = pic_num_no_wrap;
            if (pic_num_no_wrap > (int32_t)frame_num)
                pic_num = pic_num_no_wrap - (int32_t)max_pic_num;
            else
                pic_num = pic_num_no_wrap;
            target = find_short_term_dpb(decode->dpb, frame_num, max_pic_num,
                    pic_num);
        } else {
            uint32_t lt_pic_num = br_ue(b);
            if (b->err)
                return -1;
            target = find_long_term_dpb(decode->dpb, lt_pic_num);
        }
        if (target < 0)
            return -1;
        for (uint32_t c = num_active; c > ref_idx; c--)
            list[c] = list[c - 1];
        list[ref_idx].fields = V4L2_H264_FRAME_REF;
        list[ref_idx].index = (uint8_t)target;
        ref_idx++;
        uint32_t n = ref_idx;
        for (uint32_t c = ref_idx; c <= num_active; c++) {
            if (list[c].index != target)
                list[n++] = list[c];
        }
        for (uint32_t c = n; c <= num_active; c++) {
            list[c].fields = 0;
            list[c].index = 0xff;
        }
    }
    return -1;
}

static int parse_weight_entry(struct br* b, struct v4l2_h264_weight_factors* wf,
        uint32_t i, uint32_t luma_denom, uint32_t chroma_denom, bool chroma)
{
    if (br_bit(b)) {
        int32_t w = br_se(b);
        int32_t o = br_se(b);
        if (b->err || w < -128 || w > 127 || o < -128 || o > 127)
            return -1;
        wf->luma_weight[i] = (int16_t)w;
        wf->luma_offset[i] = (int16_t)o;
    } else {
        wf->luma_weight[i] = (int16_t)(1 << luma_denom);
        wf->luma_offset[i] = 0;
    }
    if (!chroma) {
        wf->chroma_weight[i][0] = 1;
        wf->chroma_weight[i][1] = 1;
        wf->chroma_offset[i][0] = 0;
        wf->chroma_offset[i][1] = 0;
        return b->err ? -1 : 0;
    }
    if (!br_bit(b)) {
        wf->chroma_weight[i][0] = (int16_t)(1 << chroma_denom);
        wf->chroma_weight[i][1] = (int16_t)(1 << chroma_denom);
        wf->chroma_offset[i][0] = 0;
        wf->chroma_offset[i][1] = 0;
        return b->err ? -1 : 0;
    }
    for (int j = 0; j < 2; j++) {
        int32_t w = br_se(b);
        int32_t o = br_se(b);
        if (b->err || w < -128 || w > 127 || o < -128 || o > 127)
            return -1;
        wf->chroma_weight[i][j] = (int16_t)w;
        wf->chroma_offset[i][j] = (int16_t)o;
    }
    return b->err ? -1 : 0;
}

static int parse_pred_weight_table(struct br* b,
        const struct v4l2_ctrl_h264_sps* sps,
        const struct v4l2_ctrl_h264_slice_params* sl,
        struct v4l2_ctrl_h264_pred_weights* weights)
{
    bool chroma = sps->chroma_format_idc != 0 &&
        !(sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE);
    int nlists = sl->slice_type == V4L2_H264_SLICE_TYPE_B ? 2 : 1;
    uint32_t luma_denom = br_ue(b);
    uint32_t chroma_denom = 0;
    if (b->err || luma_denom > 7)
        return -1;
    weights->luma_log2_weight_denom = (uint16_t)luma_denom;
    if (chroma) {
        chroma_denom = br_ue(b);
        if (b->err || chroma_denom > 7)
            return -1;
        weights->chroma_log2_weight_denom = (uint16_t)chroma_denom;
    }
    for (int l = 0; l < nlists; l++) {
        struct v4l2_h264_weight_factors* wf = &weights->weight_factors[l];
        uint32_t count = (uint32_t)(l == 0 ?
                sl->num_ref_idx_l0_active_minus1 :
                sl->num_ref_idx_l1_active_minus1) + 1;
        for (uint32_t i = 0; i < count; i++) {
            if (parse_weight_entry(b, wf, i, luma_denom, chroma_denom, chroma) != 0)
                return -1;
        }
    }
    return b->err ? -1 : 0;
}

static void parse_dec_ref_pic_marking(struct br* b, struct h264_slice_info* info)
{
    if (info->nal_ref_idc == 0)
        return;
    if (info->idr) {
        info->no_output_of_prior_pics = br_bit(b) != 0;
        info->long_term_reference = br_bit(b) != 0;
        return;
    }
    info->adaptive_marking = br_bit(b) != 0;
    if (!info->adaptive_marking)
        return;
    for (uint32_t n = 0; n < 64 && !b->err; n++) {
        uint32_t op = br_ue(b);
        if (b->err)
            return;
        if (op == 0)
            return;
        if (info->mmco_count >= 64)
            return;
        struct h264_mmco_op* m = &info->mmco[info->mmco_count++];
        m->op = op;
        m->arg1 = 0;
        m->arg2 = 0;
        if (op == 1 || op == 3)
            m->arg1 = br_ue(b);
        if (op == 2)
            m->arg1 = br_ue(b);
        if (op == 3 || op == 6)
            m->arg2 = br_ue(b);
        if (op == 4)
            m->arg1 = br_ue(b);
        if (op > 6)
            return;
    }
}

struct slice_prefix {
    uint32_t nal_ref_idc;
    uint32_t first_mb;
    uint32_t slice_type;
    uint32_t pps_id;
    uint32_t frame_num;
    uint32_t idr_pic_id;
    uint32_t pic_order_cnt_lsb;
    int32_t delta_pic_order_cnt_bottom;
    int32_t delta_pic_order_cnt0;
    int32_t delta_pic_order_cnt1;
    uint32_t pic_order_cnt_bit_size;
    bool idr;
};

static int parse_slice_prefix(const uint8_t* rbsp, uint32_t rlen,
        const struct v4l2_ctrl_h264_sps* sps,
        const struct v4l2_ctrl_h264_pps* pps,
        uint8_t nal_unit_type, struct slice_prefix* pre)
{
    struct br b = { rbsp, rlen, 8, false };
    memset(pre, 0, sizeof(*pre));
    pre->idr = nal_unit_type == 5;
    pre->first_mb = br_ue(&b);
    uint32_t st = br_ue(&b);
    if (b.err || st > 9)
        return -1;
    pre->slice_type = st % 5;
    pre->pps_id = br_ue(&b);
    if (b.err || pre->pps_id > 255)
        return -1;
    pre->frame_num = br_bits(&b, sps->log2_max_frame_num_minus4 + 4);
    if (pre->idr) {
        pre->idr_pic_id = br_ue(&b);
        if (b.err || pre->idr_pic_id > 65535)
            return -1;
    }
    uint32_t mark = b.bitpos;
    if (sps->pic_order_cnt_type == 0) {
        pre->pic_order_cnt_lsb = br_bits(&b,
                sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
        if (pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT)
            pre->delta_pic_order_cnt_bottom = br_se(&b);
    } else if (sps->pic_order_cnt_type == 1 &&
            !(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO)) {
        pre->delta_pic_order_cnt0 = br_se(&b);
        if (pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT)
            pre->delta_pic_order_cnt1 = br_se(&b);
    }
    pre->pic_order_cnt_bit_size = b.bitpos - mark;
    return b.err ? -1 : 0;
}

static int parse_slice_header(const uint8_t* rbsp, uint32_t rlen,
        const uint32_t* eb_map, uint32_t ebsp_len,
        uint8_t nal_ref_idc, uint8_t nal_unit_type,
        const struct v4l2_ctrl_h264_sps* sps,
        const struct v4l2_ctrl_h264_pps* pps,
        const struct v4l2_ctrl_h264_decode_params* decode,
        uint8_t num_init_refs,
        const struct v4l2_h264_reference* init_p,
        const struct v4l2_h264_reference* init_b0,
        const struct v4l2_h264_reference* init_b1,
        struct v4l2_ctrl_h264_slice_params* sl,
        struct v4l2_ctrl_h264_pred_weights* weights,
        uint32_t* slice_data_off, uint8_t* slice_bit_off,
        struct h264_slice_info* info)
{
    memset(sl, 0, sizeof(*sl));
    memset(weights, 0, sizeof(*weights));
    memset(info, 0, sizeof(*info));
    for (unsigned int i = 0; i < V4L2_H264_REF_LIST_LEN; i++) {
        sl->ref_pic_list0[i].index = 0xff;
        sl->ref_pic_list1[i].index = 0xff;
    }
    if (nal_unit_type != 1 && nal_unit_type != 5)
        return -1;
    if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
        return -1;
    if (sps->log2_max_frame_num_minus4 > 12 || sps->pic_order_cnt_type > 2)
        return -1;
    if (sps->pic_order_cnt_type == 0 &&
            sps->log2_max_pic_order_cnt_lsb_minus4 > 12)
        return -1;
    if (pps->num_slice_groups_minus1 != 0)
        return -1;

    struct br b = { rbsp, rlen, 8, false };
    uint32_t slice_type_raw;
    uint32_t total_mbs = (uint32_t)(sps->pic_width_in_mbs_minus1 + 1) *
        (uint32_t)(sps->pic_height_in_map_units_minus1 + 1);
    uint32_t first_mb = br_ue(&b);
    if (b.err || first_mb >= total_mbs)
        return -1;
    sl->first_mb_in_slice = first_mb;
    info->first_mb_in_slice = first_mb;
    slice_type_raw = br_ue(&b);
    if (b.err || slice_type_raw > 9)
        return -1;
    uint32_t slice_type = slice_type_raw % 5;
    if (slice_type != V4L2_H264_SLICE_TYPE_P &&
            slice_type != V4L2_H264_SLICE_TYPE_B &&
            slice_type != V4L2_H264_SLICE_TYPE_I)
        return -1;
    if (nal_unit_type == 5 && slice_type != V4L2_H264_SLICE_TYPE_I)
        return -1;
    sl->slice_type = (uint8_t)slice_type;
    info->slice_type = slice_type;
    uint32_t pps_id = br_ue(&b);
    if (b.err || pps_id > 255)
        return -1;
    info->pps_id = pps_id;
    if (sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)
        sl->colour_plane_id = (uint8_t)br_bits(&b, 2);
    uint32_t frame_num = br_bits(&b, sps->log2_max_frame_num_minus4 + 4);
    info->frame_num = frame_num;
    if (nal_unit_type == 5) {
        uint32_t idr_pic_id = br_ue(&b);
        if (b.err || idr_pic_id > 65535)
            return -1;
        info->idr_pic_id = idr_pic_id;
    }
    info->idr = nal_unit_type == 5;
    info->nal_unit_type = nal_unit_type;
    info->nal_ref_idc = nal_ref_idc;
    uint32_t mark = b.bitpos;
    if (sps->pic_order_cnt_type == 0) {
        info->pic_order_cnt_lsb = br_bits(&b,
                sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
        if (pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT)
            info->delta_pic_order_cnt_bottom = br_se(&b);
    } else if (sps->pic_order_cnt_type == 1 &&
            !(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO)) {
        info->delta_pic_order_cnt0 = br_se(&b);
        if (pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT)
            info->delta_pic_order_cnt1 = br_se(&b);
    }
    info->pic_order_cnt_bit_size = b.bitpos - mark;
    if (pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT) {
        uint32_t rpc = br_ue(&b);
        if (b.err || rpc > 0)
            return -1;
        sl->redundant_pic_cnt = (uint8_t)rpc;
    }
    if (slice_type == V4L2_H264_SLICE_TYPE_B) {
        if (br_bit(&b))
            sl->flags |= V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED;
    }
    if (slice_type == V4L2_H264_SLICE_TYPE_P ||
            slice_type == V4L2_H264_SLICE_TYPE_B) {
        uint32_t num_l0 = pps->num_ref_idx_l0_default_active_minus1;
        uint32_t num_l1 = pps->num_ref_idx_l1_default_active_minus1;
        if (br_bit(&b)) {
            num_l0 = br_ue(&b);
            if (slice_type == V4L2_H264_SLICE_TYPE_B)
                num_l1 = br_ue(&b);
        }
        if (b.err || num_l0 > 15)
            return -1;
        sl->num_ref_idx_l0_active_minus1 = (uint8_t)num_l0;
        if (slice_type == V4L2_H264_SLICE_TYPE_B) {
            if (num_l1 > 15)
                return -1;
            sl->num_ref_idx_l1_active_minus1 = (uint8_t)num_l1;
        }
    }
    if (b.err)
        return -1;

    uint8_t n_init = (num_init_refs > V4L2_H264_REF_LIST_LEN) ?
        V4L2_H264_REF_LIST_LEN : num_init_refs;
    if (slice_type == V4L2_H264_SLICE_TYPE_P) {
        if (init_p && n_init)
            memcpy(sl->ref_pic_list0, init_p,
                    n_init * sizeof(sl->ref_pic_list0[0]));
        if (parse_ref_list_mod(&b, sps, decode, frame_num,
                    sl->ref_pic_list0, sl->num_ref_idx_l0_active_minus1) != 0)
            return -1;
    } else if (slice_type == V4L2_H264_SLICE_TYPE_B) {
        if (init_b0 && n_init)
            memcpy(sl->ref_pic_list0, init_b0,
                    n_init * sizeof(sl->ref_pic_list0[0]));
        if (init_b1 && n_init)
            memcpy(sl->ref_pic_list1, init_b1,
                    n_init * sizeof(sl->ref_pic_list1[0]));
        if (parse_ref_list_mod(&b, sps, decode, frame_num,
                    sl->ref_pic_list0, sl->num_ref_idx_l0_active_minus1) != 0)
            return -1;
        if (parse_ref_list_mod(&b, sps, decode, frame_num,
                    sl->ref_pic_list1, sl->num_ref_idx_l1_active_minus1) != 0)
            return -1;
    }
    if (V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, sl)) {
        if (parse_pred_weight_table(&b, sps, sl, weights) != 0)
            return -1;
    }
    mark = b.bitpos;
    parse_dec_ref_pic_marking(&b, info);
    if (b.err)
        return -1;
    info->dec_ref_pic_marking_bit_size = b.bitpos - mark;
    if ((pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) &&
            slice_type != V4L2_H264_SLICE_TYPE_I) {
        uint32_t cabac_init_idc = br_ue(&b);
        if (b.err || cabac_init_idc > 2)
            return -1;
        sl->cabac_init_idc = (uint8_t)cabac_init_idc;
    }
    int32_t qp_delta = br_se(&b);
    if (b.err || qp_delta < -128 || qp_delta > 127)
        return -1;
    sl->slice_qp_delta = (int8_t)qp_delta;
    if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) {
        uint32_t idc = br_ue(&b);
        if (b.err || idc > 2)
            return -1;
        sl->disable_deblocking_filter_idc = (uint8_t)idc;
        if (idc != 1) {
            int32_t alpha = br_se(&b);
            int32_t beta = br_se(&b);
            if (b.err || alpha < -6 || alpha > 6 || beta < -6 || beta > 6)
                return -1;
            sl->slice_alpha_c0_offset_div2 = (int8_t)alpha;
            sl->slice_beta_offset_div2 = (int8_t)beta;
        }
    }
    if (b.err)
        return -1;
    sl->header_bit_size = b.bitpos;
    info->header_bit_size = b.bitpos;

    uint32_t rbsp_byte;
    if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) {
        rbsp_byte = (b.bitpos + 7) / 8;
        *slice_bit_off = 0;
    } else {
        rbsp_byte = b.bitpos / 8;
        *slice_bit_off = (uint8_t)(b.bitpos % 8);
    }
    if (rbsp_byte >= rlen)
        return -1;
    uint32_t eb_off = eb_map ? eb_map[rbsp_byte] : rbsp_byte;
    if (eb_off >= ebsp_len)
        return -1;
    *slice_data_off = eb_off;
    return 0;
}

/* ------------------------------------------------------------------ */
/* V4L2 H.264 reference list builder (frame pictures only)             */
/* ------------------------------------------------------------------ */

struct reflist_builder {
    int32_t cur_poc;
    int32_t cur_frame_num;
    uint32_t num_valid;
    struct v4l2_h264_reference unordered[V4L2_H264_REF_LIST_LEN];
    struct {
        bool longterm;
        int32_t frame_num;
        int32_t top_poc;
        int32_t bottom_poc;
    } refs[V4L2_H264_NUM_DPB_ENTRIES];
};

static void reflist_init(struct reflist_builder* b,
        const struct v4l2_ctrl_h264_decode_params* dec,
        const struct v4l2_ctrl_h264_sps* sps)
{
    int max_frame_num = 1 << (sps->log2_max_frame_num_minus4 + 4);
    int cur_frame_num = dec->frame_num;
    memset(b, 0, sizeof(*b));
    b->cur_poc = (dec->bottom_field_order_cnt < dec->top_field_order_cnt) ?
        dec->bottom_field_order_cnt : dec->top_field_order_cnt;
    b->cur_frame_num = cur_frame_num;
    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (!(dec->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
            continue;
        if (dec->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
            b->refs[i].longterm = true;
        if (!b->refs[i].longterm && dec->dpb[i].frame_num > cur_frame_num)
            b->refs[i].frame_num = (int32_t)dec->dpb[i].frame_num - max_frame_num;
        else
            b->refs[i].frame_num = dec->dpb[i].frame_num;
        b->refs[i].top_poc = dec->dpb[i].top_field_order_cnt;
        b->refs[i].bottom_poc = dec->dpb[i].bottom_field_order_cnt;
        b->unordered[b->num_valid].fields = V4L2_H264_FRAME_REF;
        b->unordered[b->num_valid].index = (uint8_t)i;
        b->num_valid++;
    }
    for (uint32_t i = b->num_valid; i < V4L2_H264_REF_LIST_LEN; i++)
        b->unordered[i].index = (uint8_t)i;
}

static int p_cmp(const struct reflist_builder* b, uint8_t ia, uint8_t ib)
{
    if (b->refs[ia].longterm != b->refs[ib].longterm)
        return b->refs[ia].longterm ? 1 : -1;
    if (!b->refs[ia].longterm)
        return b->refs[ib].frame_num < b->refs[ia].frame_num ? -1 : 1;
    return b->refs[ia].frame_num < b->refs[ib].frame_num ? -1 : 1;
}

static int b0_cmp(const struct reflist_builder* b, uint8_t ia, uint8_t ib)
{
    if (b->refs[ia].longterm != b->refs[ib].longterm)
        return b->refs[ia].longterm ? 1 : -1;
    if (b->refs[ia].longterm)
        return b->refs[ia].frame_num < b->refs[ib].frame_num ? -1 : 1;
    int32_t pa = b->refs[ia].top_poc < b->refs[ia].bottom_poc ?
        b->refs[ia].top_poc : b->refs[ia].bottom_poc;
    int32_t pb = b->refs[ib].top_poc < b->refs[ib].bottom_poc ?
        b->refs[ib].top_poc : b->refs[ib].bottom_poc;
    if ((pa < b->cur_poc) != (pb < b->cur_poc))
        return pa < pb ? -1 : 1;
    if (pa < b->cur_poc)
        return pb < pa ? -1 : 1;
    return pa < pb ? -1 : 1;
}

static int b1_cmp(const struct reflist_builder* b, uint8_t ia, uint8_t ib)
{
    if (b->refs[ia].longterm != b->refs[ib].longterm)
        return b->refs[ia].longterm ? 1 : -1;
    if (b->refs[ia].longterm)
        return b->refs[ia].frame_num < b->refs[ib].frame_num ? -1 : 1;
    int32_t pa = b->refs[ia].top_poc < b->refs[ia].bottom_poc ?
        b->refs[ia].top_poc : b->refs[ia].bottom_poc;
    int32_t pb = b->refs[ib].top_poc < b->refs[ib].bottom_poc ?
        b->refs[ib].top_poc : b->refs[ib].bottom_poc;
    if ((pa < b->cur_poc) != (pb < b->cur_poc))
        return pb < pa ? -1 : 1;
    if (pa < b->cur_poc)
        return pb < pa ? -1 : 1;
    return pa < pb ? -1 : 1;
}

typedef int (*ref_cmp_fn)(const struct reflist_builder*, uint8_t, uint8_t);

static void sort_reflist(const struct reflist_builder* b,
        struct v4l2_h264_reference* list, ref_cmp_fn cmp)
{
    for (uint32_t i = 1; i < b->num_valid; i++) {
        struct v4l2_h264_reference key = list[i];
        uint32_t j = i;
        while (j > 0 && cmp(b, list[j - 1].index, key.index) > 0) {
            list[j] = list[j - 1];
            j--;
        }
        list[j] = key;
    }
}

static void build_p_reflist(const struct reflist_builder* b,
        struct v4l2_h264_reference* out)
{
    memcpy(out, b->unordered, (size_t)b->num_valid * sizeof(out[0]));
    sort_reflist(b, out, p_cmp);
}

static void build_b_reflists(const struct reflist_builder* b,
        struct v4l2_h264_reference* b0, struct v4l2_h264_reference* b1)
{
    memcpy(b0, b->unordered, (size_t)b->num_valid * sizeof(b0[0]));
    sort_reflist(b, b0, b0_cmp);
    memcpy(b1, b->unordered, (size_t)b->num_valid * sizeof(b1[0]));
    sort_reflist(b, b1, b1_cmp);
    if (b->num_valid > 1 &&
            memcmp(b1, b0, (size_t)b->num_valid * sizeof(b1[0])) == 0) {
        struct v4l2_h264_reference tmp = b1[0];
        b1[0] = b1[1];
        b1[1] = tmp;
    }
}

/* ------------------------------------------------------------------ */
/* AVD hardware helpers                                                */
/* ------------------------------------------------------------------ */

static int dart_flush_sid(struct avd_ctx* ctx, uint32_t sid)
{
    uint32_t cmd = (1u << 8) | (sid & 0xffu);
    wr32(ctx->dart.regs, 0x80, cmd);
    dsb();
    for (uint32_t i = 0; i < 100000; i++) {
        if ((rd32(ctx->dart.regs, 0x80) & (1u << 31)) == 0)
            return 0;
    }
    return -1;
}

static int avd_dma_alloc(struct avd_ctx* ctx, struct avd_buf* b, uint32_t size,
        const char* name)
{
    memset(b, 0, sizeof(*b));
    if (size == 0)
        return -1;
    uint32_t alloc_size = align_up(size, 0x4000);
    ewokos_addr_t va = dma_alloc(alloc_size);
    if (!va) {
        printf("avd: dma_alloc %s size=0x%x failed\n", name, alloc_size);
        return -1;
    }
    ewokos_addr_t pa = dma_phy_addr(va);
    if (!pa || (pa & 0x3fff) || (va & 0x3fff)) {
        printf("avd: dma_alloc %s unaligned va=0x%lx pa=0x%lx\n",
                name, (unsigned long)va, (unsigned long)pa);
        dma_free(va);
        return -1;
    }
    uint64_t iova = (ctx->next_iova + 0x3fff) & ~0x3fffULL;
    ctx->next_iova = iova + alloc_size;
    int r = bsp_dart_pt_map_flags(&ctx->dart.pt, iova, pa, alloc_size,
            BSP_DART_PTE_NO_CACHE);
    if (r != 0) {
        printf("avd: dart map %s iova=0x%llx pa=0x%llx size=0x%x rc=%d\n",
                name, (unsigned long long)iova, (unsigned long long)pa,
                alloc_size, r);
        dma_free(va);
        return -1;
    }
    b->cpu = (uint8_t*)(uintptr_t)va;
    b->iova = iova;
    b->pa = pa;
    b->size = size;
    b->map_size = alloc_size;
    return 0;
}

static void avd_dma_free(struct avd_ctx* ctx, struct avd_buf* b)
{
    (void)ctx;
    if (b->cpu)
        dma_free((ewokos_addr_t)(uintptr_t)b->cpu);
    memset(b, 0, sizeof(*b));
}

static int avd_mbox_pop(struct avd_ctx* ctx, uint32_t* msg)
{
    wr32(ctx->mbox, 0x4c, 1u << 3);
    uint32_t st = rd32(ctx->mbox, 0x5c);
    for (int i = 0; i < 2000 && (st & (1u << 17)); i++) {
        usleep(1);
        st = rd32(ctx->mbox, 0x5c);
    }
    if (st & (1u << 17))
        return 0;
    *msg = rd32(ctx->mbox, 0x64);
    wr32(ctx->mbox, 0x4c, 1u << 3);
    return 1;
}

static void avd_configure_stream(struct avd_ctx* ctx, uint64_t addr,
        uint8_t fifo_idx, uint32_t vp)
{
    wr32(ctx->ctrl, 0x20c + fifo_idx * 4, (uint32_t)(addr >> 32));
    wr32(ctx->ctrl, 0x1d0 + fifo_idx * 4, (uint32_t)addr);
    wr32(ctx->ctrl, 0x248 + fifo_idx * 4, 0);
    wr32(ctx->ctrl, 0x284 + fifo_idx * 4, 0);
    wr32(ctx->ctrl, 0x2c0 + fifo_idx * 4, 0);
    uint32_t v = rd32(ctx->ctrl, 0x15c + vp * 4);
    wr32(ctx->ctrl, 0x15c + vp * 4, v | 0x7u);
    v = rd32(ctx->ctrl, 0x190);
    wr32(ctx->ctrl, 0x190, v | 0x5u);
    dsb();
}

static int avd_emit_word(struct avd_ctx* ctx, uint32_t vp, uint32_t word)
{
    uint32_t max = rd32(ctx->ctrl, 0x44 + vp * 4);
    if (max) {
        for (int i = 0; i < 2000; i++) {
            uint32_t cur = rd32(ctx->ctrl, 0x7c + vp * 4);
            if (cur < max)
                break;
            if (i == 1999) {
                printf("avd: VP%u queue full cur=%u max=%u\n", vp, cur, max);
                return -1;
            }
            usleep(10);
        }
    }
    wr32(ctx->ctrl, 0x0c + vp * 4, word);
    return 0;
}

static void avd_dump_regs(struct avd_ctx* ctx, uint32_t vp)
{
    uint32_t start = 0x1000 | (vp << 8);
    printf("avd: VP%u status:", vp);
    for (int i = 0; i < 8; i++)
        printf(" %08x", rd32(ctx->ctrl, start + i * 4));
    printf("\n");
    printf("avd: dart err=%08x mask=%08x mbox_status=%08x flag0=%08x\n",
            rd32(ctx->dart.regs, 0x100), rd32(ctx->dart.regs, 0x104),
            rd32(ctx->mbox, 0x5c), rd32(ctx->mbox, 0x90));
}

#ifdef AVD_HOST_TEST
static int avd_hw_init(struct avd_ctx* ctx)
{
    ctx->ctrl = (volatile uint32_t*)calloc(1, 0x10000);
    ctx->mbox = (volatile uint32_t*)calloc(1, 0x1000);
    ctx->dart.regs = (volatile uint32_t*)calloc(1, 0x1000);
    ctx->dart.pt.top_phys = 0x10000000;
    ctx->next_iova = 0x20000000ULL;
    return ctx->ctrl ? 0 : -1;
}
#else
static int avd_hw_init(struct avd_ctx* ctx)
{
    uint64_t PMGR_VA = 0x5e500000ULL, PIODMA_VA = 0x5e540000ULL,
             CODE_VA = 0x5e580000ULL, SRAM_VA = 0x5e5c0000ULL,
             MBOX_VA = 0x5e600000ULL, CTRL_VA = 0x5e640000ULL,
             DART_VA = 0x5e680000ULL;
    if (syscall3(SYS_MEM_MAP, PMGR_VA, PMGR_PHYS, PMGR_SIZE) != PMGR_VA ||
        syscall3(SYS_MEM_MAP, PIODMA_VA, AVD_PIODMA_PHYS, AVD_PIODMA_SIZE) != PIODMA_VA ||
        syscall3(SYS_MEM_MAP, CODE_VA, AVD_CODE_PHYS, AVD_CODE_SIZE) != CODE_VA ||
        syscall3(SYS_MEM_MAP, SRAM_VA, AVD_SRAM_PHYS, AVD_SRAM_SIZE) != SRAM_VA ||
        syscall3(SYS_MEM_MAP, MBOX_VA, AVD_MBOX_PHYS, AVD_MBOX_SIZE) != MBOX_VA ||
        syscall3(SYS_MEM_MAP, CTRL_VA, AVD_CTRL_PHYS, AVD_CTRL_SIZE) != CTRL_VA) {
        printf("avd: mmio map failed\n");
        return -1;
    }
    ctx->pmgr = (volatile uint32_t*)(uintptr_t)PMGR_VA;
    ctx->piodma = (volatile uint32_t*)(uintptr_t)PIODMA_VA;
    ctx->code = (volatile uint32_t*)(uintptr_t)CODE_VA;
    ctx->mbox = (volatile uint32_t*)(uintptr_t)MBOX_VA;
    ctx->ctrl = (volatile uint32_t*)(uintptr_t)CTRL_VA;

    uint32_t before = rd32(ctx->pmgr, 0x580);
    uint32_t v = before;
    v &= ~(0xfu | (0xfu << 4) | (1u << 9) | (1u << 8) | (1u << 28));
    v |= 0xfu;
    wr32(ctx->pmgr, 0x580, v);
    for (int i = 0; i < 2000; i++) {
        if (((rd32(ctx->pmgr, 0x580) >> 4) & 0xf) == 0xf)
            break;
        usleep(10);
    }
    printf("avd: pmgr avd_sys 0x%08x -> 0x%08x ctrl=%08x\n",
            before, rd32(ctx->pmgr, 0x580), rd32(ctx->ctrl, 0));

    if (bsp_dart_hw_init(&ctx->dart, DART_VA, AVD_DART_PHYS, 0) != 0) {
        printf("avd: dart init failed\n");
        return -1;
    }
    if (bsp_dart_hw_activate(&ctx->dart) != 0) {
        printf("avd: dart activate failed protect=%08x\n",
                rd32(ctx->dart.regs, 0x200));
        return -1;
    }
    uint32_t ttbr = 1u | (uint32_t)((ctx->dart.pt.top_phys >> 14) << 2);
    wr32(ctx->dart.regs, 0x1400 + 4, ttbr);
    wr32(ctx->dart.regs, 0x1000 + 4, 1u | (1u << 3));
    dart_flush_sid(ctx, 1);
    printf("avd: dart ias=%u oas=%u streams=%u top=0x%llx\n",
            ctx->dart.ias, ctx->dart.oas, ctx->dart.num_streams,
            (unsigned long long)ctx->dart.pt.top_phys);
    ctx->next_iova = 0x20000000ULL;

    /* Boot the CM3 firmware. */
    int fd = open("/usr/lib/firmware/apple/avd-fw-v5-t1.bin", O_RDONLY);
    if (fd < 0) {
        printf("avd: firmware open failed\n");
        return -1;
    }
    static uint32_t fwbuf[AVD_CODE_SIZE / 4];
    int n = (int)read(fd, fwbuf, sizeof(fwbuf));
    close(fd);
    if (n <= 0) {
        printf("avd: firmware read failed\n");
        return -1;
    }
    for (int i = 0; i < n / 4; i++)
        ctx->code[i] = fwbuf[i];
    dsb();
    wr32(ctx->piodma, 0x24, (uint32_t)(AVD_SRAM_PHYS >> 4));
    wr32(ctx->mbox, 0x5c, 1u);
    wr32(ctx->mbox, 0x48, 1u << 3);
    wr32(ctx->mbox, 0x08, 1u);
    dsb();
    uint32_t flag = 0;
    for (int i = 0; i < 1000; i++) {
        flag = rd32(ctx->mbox, 0x90);
        if (flag == 1u)
            break;
        usleep(10);
    }
    printf("avd: fw %d bytes flag0=%08x mbox_status=%08x\n",
            n, flag, rd32(ctx->mbox, 0x5c));
    return flag == 1u ? 0 : -1;
}
#endif

/* ------------------------------------------------------------------ */
/* AVD format / buffer sizing                                          */
/* ------------------------------------------------------------------ */

static void calc_tile_meta(uint32_t w, uint32_t h, uint32_t bpb,
        uint32_t tile_dim, uint32_t meta_hdr_bytes,
        uint32_t* tile, uint32_t* meta)
{
    uint32_t tiles_w = div_round_up(w, tile_dim);
    uint32_t tiles_h = div_round_up(h, tile_dim);
    uint32_t tile_bytes = tile_dim * tile_dim * div_round_up(bpb, 8);
    *tile = align_up(tiles_w * tiles_h * tile_bytes, 16);
    uint32_t mw = 1, mh = 1;
    while (mw < tiles_w) mw <<= 1;
    while (mh < tiles_h) mh <<= 1;
    *meta = align_up(mw * mh * meta_hdr_bytes, 16);
}

static void fill_comp(struct avd_comp* comp, uint32_t width, uint32_t height)
{
    uint32_t y, y_meta, uv, uv_meta;
    calc_tile_meta(width, height, 8, 32, 32, &y, &y_meta);
    calc_tile_meta(width / 2, height / 2, 16, 16, 8, &uv, &uv_meta);
    comp->offsets[0] = y;
    comp->offsets[1] = 0;
    comp->offsets[2] = y + y_meta + uv;
    comp->offsets[3] = y + y_meta;
    comp->size = y_meta + y + uv_meta + uv;
}

static uint32_t h264_mv_color_size(uint32_t w, uint32_t h)
{
    return (div_round_up(w, 16) + 1) * (div_round_up(h, 16) + 1) * 64;
}

static uint32_t avd_fifo_size(uint32_t width, uint32_t height)
{
    uint64_t size = (uint64_t)width * height * 3;
    size = (size + (1u << 20) - 1) & ~((uint64_t)(1u << 20) - 1);
    if (size < (12u << 20))
        size = 12u << 20;
    return (uint32_t)size;
}

/* ------------------------------------------------------------------ */
/* Instruction builder (legacy open-firmware AVD)                      */
/* ------------------------------------------------------------------ */

static void push_inst(struct avd_ctx* ctx, uint32_t inst)
{
    struct avd_job* job = &ctx->job;
    if (job->num >= job->max || !job->segments) {
        job->overflow = true;
        return;
    }
    struct avd_segment* seg = &job->segments[job->num];
    if (seg->num >= AVD_MAX_INST) {
        job->overflow = true;
        return;
    }
    seg->inst[seg->num++] = inst;
}

static bool addr_fits(uint64_t addr, unsigned int bits)
{
    if (!bits || bits > 64)
        return false;
    return bits == 64 || (addr >> bits) == 0;
}

static void push_address(struct avd_ctx* ctx, uint64_t addr)
{
    push_inst(ctx, (uint32_t)(addr & 0xffffffffu));
    push_inst(ctx, (uint32_t)(addr >> 32));
}

static void push_comp(struct avd_ctx* ctx, uint64_t addr, const uint32_t offsets[4])
{
    for (int i = 0; i < 4; i++) {
        uint64_t plane = addr + offsets[i];
        if (plane < addr) {
            ctx->job.overflow = true;
            return;
        }
        push_address(ctx, plane);
    }
}

static void push_coded_data(struct avd_ctx* ctx, uint64_t addr, uint32_t flags)
{
    if (!addr_fits(addr, AVD_CODED_DATA_ADDR_BITS)) {
        ctx->job.overflow = true;
        return;
    }
    push_inst(ctx, AVD_OP_CODED_DATA | flags |
            AVD_OP_CODED_DATA_ADDR((uint32_t)(addr >> 32)));
    push_inst(ctx, (uint32_t)addr);
}

static struct avd_frame_slot* find_slot_serial(struct avd_ctx* ctx, uint64_t ts)
{
    for (int i = 0; i < ctx->nslots; i++) {
        struct avd_frame_slot* s = &ctx->slots[i];
        if ((s->in_use || s->in_dpb) && s->serial == ts)
            return s;
    }
    return NULL;
}

static uint32_t h264_ref_slot(const struct v4l2_ctrl_h264_decode_params* decode,
        uint32_t index)
{
    uint32_t slot = 0;
    for (uint32_t i = 0; i < index && i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (decode->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID)
            slot++;
    }
    return slot;
}

static uint32_t h264_num_refs(const struct v4l2_ctrl_h264_decode_params* decode)
{
    return h264_ref_slot(decode, V4L2_H264_NUM_DPB_ENTRIES);
}

static bool h264_intra_header(const struct avd_h264_run* run)
{
    return (run->decode_params->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC) ||
        (!run->num_valid && run->slice_params->slice_type == V4L2_H264_SLICE_TYPE_I);
}

static void stream_refs(struct avd_ctx* ctx, struct avd_h264_run* run)
{
    const struct v4l2_ctrl_h264_decode_params* decode = run->decode_params;
    const struct v4l2_h264_dpb_entry* dpb = decode->dpb;

    push_inst(ctx, 0);
    push_address(ctx, ctx->bank.mv_above_info.iova);
    push_address(ctx, run->addresses.mv_color);
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_inst(ctx, 0);

    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
            continue;
        struct avd_frame_slot* ref = find_slot_serial(ctx, dpb[i].reference_ts);
        if (!ref) {
            printf("avd: ref ts %llu not found\n",
                    (unsigned long long)dpb[i].reference_ts);
            ctx->job.overflow = true;
            return;
        }
        uint64_t addr = ref->buf.iova + ctx->comp.start_offset;
        push_inst(ctx, AVD_REF_NUM(run->num_valid - 1) | AVD_REF_FLAG_CONST |
                AVD_REF_FLAG_LONG(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM) |
                AVD_REF_DELTA_POC(run->cur_poc - dpb[i].top_field_order_cnt));
        push_comp(ctx, addr, ctx->comp.offsets);
    }
}

static bool scaling_is_flat(const struct v4l2_ctrl_h264_pps* pps,
        const struct v4l2_ctrl_h264_scaling_matrix* scaling)
{
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 16; j++)
            if (scaling->scaling_list_4x4[i][j] != 16)
                return false;
    if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 64; j++)
                if (scaling->scaling_list_8x8[i][j] != 16)
                    return false;
    return true;
}

static const uint32_t default_8x8_intra[] = {
    0x060a0d10, 0x0a0b1012, 0x0d101217, 0x10121719, 0x1217191b, 0x17191b1d,
    0x191b1d1f, 0x1b1d1f21, 0x1217191b, 0x17191b1d, 0x191b1d1f, 0x1b1d1f21,
    0x1d1f2124, 0x1f212426, 0x21242628, 0x2426282a,
};
static const uint32_t default_8x8_inter[] = {
    0x090d0f11, 0x0d0d1113, 0x0f111315, 0x11131516, 0x13151618, 0x15161819,
    0x1618191b, 0x18191b1c, 0x13151618, 0x15161819, 0x1618191b, 0x18191b1c,
    0x191b1c1e, 0x1b1c1e20, 0x1c1e2021, 0x1e202123,
};

static void stream_scaling(struct avd_ctx* ctx, struct avd_h264_run* run)
{
    const struct v4l2_ctrl_h264_pps* pps = run->pps;
    const struct v4l2_ctrl_h264_scaling_matrix* scaling = run->scaling_matrix;

    push_inst(ctx, H264_SCL_DIMS);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 16; j += 4)
            push_inst(ctx,
                    AVD_SCALING_I3(scaling->scaling_list_4x4[i][j + 0]) |
                    AVD_SCALING_I2(scaling->scaling_list_4x4[i][j + 1]) |
                    AVD_SCALING_I1(scaling->scaling_list_4x4[i][j + 2]) |
                    AVD_SCALING_I0(scaling->scaling_list_4x4[i][j + 3]));
    static const uint8_t map[16] = {
        0, 8, 16, 24, 4, 12, 20, 28, 32, 40, 48, 56, 36, 44, 52, 60,
    };
    if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) {
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 16; j++)
                push_inst(ctx,
                        AVD_SCALING_I3(scaling->scaling_list_8x8[i][map[j] + 0]) |
                        AVD_SCALING_I2(scaling->scaling_list_8x8[i][map[j] + 1]) |
                        AVD_SCALING_I1(scaling->scaling_list_8x8[i][map[j] + 2]) |
                        AVD_SCALING_I0(scaling->scaling_list_8x8[i][map[j] + 3]));
    } else {
        for (unsigned int i = 0; i < sizeof(default_8x8_intra) / 4; i++)
            push_inst(ctx, default_8x8_intra[i]);
        for (unsigned int i = 0; i < sizeof(default_8x8_inter) / 4; i++)
            push_inst(ctx, default_8x8_inter[i]);
    }
}

static void stream_hdr(struct avd_ctx* ctx, struct avd_h264_run* run)
{
    const struct v4l2_ctrl_h264_sps* sps = run->sps;
    const struct v4l2_ctrl_h264_pps* pps = run->pps;
    uint32_t width = (uint32_t)(sps->pic_width_in_mbs_minus1 + 1) * 16;
    uint32_t height = (uint32_t)(sps->pic_height_in_map_units_minus1 + 1) * 16;
    bool intra_header = h264_intra_header(run);

    push_inst(ctx, AVD_OP_HDR | AVD_OP_HDR_FLAG_DECOMP(ctx->decomp) |
            AVD_OP_HDR_FLAG_INTRA(intra_header) | AVD_OP_HDR_CONST |
            AVD_OP_HDR_FLAG_PIPE_STATE(1));
    push_inst(ctx, AVD_HDR_CODEC_MODE(AVD_CODEC_H264));
    push_inst(ctx, AVD_HDR_HEIGHT(height - 1) | AVD_HDR_WIDTH(width - 1));
    push_inst(ctx, 0);
    push_inst(ctx, AVD_HDR_HEIGHT((height - 1) >> 3) |
            AVD_HDR_WIDTH((width - 1) >> 3));
    push_inst(ctx, AVD_HDR_COMMON_CHROMA_FORMAT(sps->chroma_format_idc) |
            AVD_HDR_COMMON_BIT_DEPTH_L(sps->bit_depth_luma_minus8) |
            AVD_HDR_COMMON_BIT_DEPTH_C(sps->bit_depth_luma_minus8) |
            AVD_HDR_COMMON_MIN_LUMA_CBS(1) | AVD_HDR_COMMON_LUMA_CBS(1) |
            H264_TRANSFORM_8X8_MODE(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) |
            AVD_HDR_COMMON_FLAG0(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE));
    push_inst(ctx, H264_FLAG_ENTROPY_CODING_MODE(pps->flags &
                V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) |
            H264_FLAG_NOT_IDR(!intra_header) |
            h264_FLAG_CI_PRED(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED));
    push_inst(ctx, AVD_HDR_H26X_QP_OFFSET_CB(pps->chroma_qp_index_offset) |
            AVD_HDR_H26X_QP_OFFSET_CR(pps->second_chroma_qp_index_offset));
    push_inst(ctx, AVD_HDR_FEAT_H26X | AVD_HDR_FEAT_COMMON | AVD_HDR_FEAT_H264 |
            AVD_HDR_FEAT_PIPE_STATE_EN(3));
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_address(ctx, ctx->bank.above_info.iova);
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_address(ctx, ctx->bank.pipe_state.iova);
    push_address(ctx, ctx->bank.ip_above.iova);
    push_address(ctx, ctx->bank.lf_above.iova);
    push_address(ctx, ctx->bank.lf_above_info.iova);
    push_inst(ctx, 0);
    push_comp(ctx, run->comp_out, ctx->comp.offsets);
    uint32_t bytesperline = ctx->stride;
    push_address(ctx, run->y_out);
    push_inst(ctx, bytesperline);
    push_address(ctx, run->uv_out);
    push_inst(ctx, bytesperline);
    push_inst(ctx, 0);
    push_inst(ctx, ((height - 1) << 16) | (width - 1));
    if (!intra_header)
        stream_refs(ctx, run);
    if ((pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) &&
            !scaling_is_flat(pps, run->scaling_matrix))
        stream_scaling(ctx, run);
    else
        push_inst(ctx, 0);
}

#define DEFAULT_WEIGHT_DENOM \
    (AVD_OP_WEIGHTS_HDR_LUMA(5) | AVD_OP_WEIGHTS_HDR_CHROMA(5))

static void stream_weights(struct avd_ctx* ctx, struct avd_h264_run* run)
{
    const struct v4l2_ctrl_h264_pred_weights* weights = run->pred_weights;
    const struct v4l2_ctrl_h264_pps* pps = run->pps;
    const struct v4l2_ctrl_h264_slice_params* sl = run->slice_params;
    bool pred_weight_req = V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, sl);
    bool default_weights = pps->weighted_bipred_idc == 2 && !pred_weight_req;

    push_inst(ctx, AVD_OP_WEIGHTS_HDR | AVD_OP_WEIGHTS_HDR_FLAG1(default_weights) |
            AVD_OP_WEIGHTS_HDR_FLAG0(pred_weight_req) |
            AVD_OP_WEIGHTS_HDR_LUMA(!default_weights ?
                weights->luma_log2_weight_denom : 0) |
            AVD_OP_WEIGHTS_HDR_CHROMA(!default_weights ?
                weights->chroma_log2_weight_denom : 0) |
            (default_weights ? DEFAULT_WEIGHT_DENOM : 0));
    if (!pred_weight_req)
        return;

    int luma_denom = 1 << weights->luma_log2_weight_denom;
    int chroma_denom = 1 << weights->chroma_log2_weight_denom;
    for (int y = 0; y < 2; y++) {
        if (y == 1 && sl->slice_type != V4L2_H264_SLICE_TYPE_B)
            break;
        const struct v4l2_h264_weight_factors* f = &weights->weight_factors[y];
        int to = y == 0 ? sl->num_ref_idx_l0_active_minus1 :
            sl->num_ref_idx_l1_active_minus1;
        for (int i = 0; i < to + 1; i++) {
            if (f->luma_weight[i] != luma_denom || f->luma_offset[i] != 0) {
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(1) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(f->luma_weight[i]));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(f->luma_offset[i]));
            }
            if (f->chroma_weight[i][0] != chroma_denom ||
                    f->chroma_offset[i][0] != 0 ||
                    f->chroma_weight[i][1] != chroma_denom ||
                    f->chroma_offset[i][1] != 0) {
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(2) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(f->chroma_weight[i][0]));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(f->chroma_offset[i][0]));
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(3) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(f->chroma_weight[i][1]));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(f->chroma_offset[i][1]));
            }
        }
    }
}

static void stream_slice_data(struct avd_ctx* ctx, struct avd_h264_run* run,
        uint64_t data_dma, uint32_t data_len, uint8_t bit_off)
{
    const struct v4l2_ctrl_h264_decode_params* decode = run->decode_params;
    const struct v4l2_ctrl_h264_pps* pps = run->pps;
    const struct v4l2_ctrl_h264_sps* sps = run->sps;
    const struct v4l2_ctrl_h264_slice_params* sl = run->slice_params;
    bool b_slice = sl->slice_type == V4L2_H264_SLICE_TYPE_B;
    bool col_intra = false;
    struct avd_frame_slot* col = NULL;

    if (b_slice) {
        uint8_t idx = sl->ref_pic_list1[0].index;
        if (idx < V4L2_H264_NUM_DPB_ENTRIES) {
            uint64_t ts = decode->dpb[idx].reference_ts;
            col = find_slot_serial(ctx, ts);
            col_intra = col && col->h264_intra;
        }
    }

    push_coded_data(ctx, data_dma, AVD_OP_CODED_DATA_BIT_OFF(bit_off));
    push_inst(ctx, data_len);
    push_inst(ctx, AVD_OP_SL_LOC |
            AVD_OP_SL_LOC_Y(sl->first_mb_in_slice /
                (sps->pic_width_in_mbs_minus1 + 1)) |
            AVD_OP_SL_LOC_X(sl->first_mb_in_slice %
                (sps->pic_width_in_mbs_minus1 + 1)));
    push_inst(ctx, AVD_OP_QP | AVD_OP_QP_VAL(26 + pps->pic_init_qp_minus26 +
                sl->slice_qp_delta));
    push_inst(ctx, AVD_OP_DBLK |
            AVD_OP_DBLK_FLAG_FULL_EN(sl->disable_deblocking_filter_idc == 0) |
            AVD_OP_DBLK_FLAG_EN(sl->disable_deblocking_filter_idc != 1) |
            AVD_OP_DBLK_OFF1(sl->slice_beta_offset_div2) |
            AVD_OP_DBLK_OFF0(sl->slice_alpha_c0_offset_div2));

    if (sl->slice_type == V4L2_H264_SLICE_TYPE_P ||
            sl->slice_type == V4L2_H264_SLICE_TYPE_B) {
        uint32_t n0 = sl->num_ref_idx_l0_active_minus1 + 1;
        for (uint32_t i = 0; i < n0; i++)
            push_inst(ctx, AVD_OP_REF | AVD_OP_REF_LIST_IDX(0) |
                    AVD_OP_REF_LOOP_IDX(i) |
                    AVD_OP_REF_DBP_IDX(h264_ref_slot(decode,
                            sl->ref_pic_list0[i].index)));
        if (b_slice) {
            uint32_t n1 = sl->num_ref_idx_l1_active_minus1 + 1;
            for (uint32_t i = 0; i < n1; i++)
                push_inst(ctx, AVD_OP_REF | AVD_OP_REF_LIST_IDX(1) |
                        AVD_OP_REF_LOOP_IDX(i) |
                        AVD_OP_REF_DBP_IDX(h264_ref_slot(decode,
                                sl->ref_pic_list1[i].index)));
        }
        stream_weights(ctx, run);
    }

    if (sl->first_mb_in_slice == 0) {
        push_inst(ctx, AVD_OP_SL_DIM_START);
        push_inst(ctx, AVD_SL_DIM_END_Y(sps->pic_height_in_map_units_minus1) |
                AVD_SL_DIM_END_X(sps->pic_width_in_mbs_minus1));
    }

    push_inst(ctx, AVD_OP_SL_REF |
            AVD_OP_SL_REF_FLAG_CABAC(sl->cabac_init_idc == 1) |
            AVD_OP_SL_REF_FLAG0(col_intra) |
            AVD_OP_SL_REF_FLAG1(sl->cabac_init_idc == 2) |
            AVD_OP_SL_REF_FLAG2(b_slice &&
                !(sl->flags & V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED)) |
            AVD_OP_SL_REF_NUM_L0(sl->num_ref_idx_l0_active_minus1) |
            AVD_OP_SL_REF_NUM_L1(sl->num_ref_idx_l1_active_minus1) |
            AVD_OP_SL_REF_SLICE_P(sl->slice_type == V4L2_H264_SLICE_TYPE_P) |
            AVD_OP_SL_REF_SLICE_I(sl->slice_type == V4L2_H264_SLICE_TYPE_I) |
            AVD_OP_SL_REF_SLICE_B(b_slice && !col_intra));

    if (b_slice && !col_intra) {
        uint64_t mv_addr = run->addresses.mv_color;
        if (col)
            mv_addr = col->buf.iova + ctx->comp.start_offset + ctx->comp.size;
        push_address(ctx, mv_addr);
    }
}

/* ------------------------------------------------------------------ */
/* Job / program submission                                            */
/* ------------------------------------------------------------------ */

static int avd_init_job(struct avd_ctx* ctx, uint32_t codec, uint32_t segments)
{
    struct avd_job* job = &ctx->job;
    if (segments == 0)
        return -1;
    struct avd_segment* buf = (struct avd_segment*)calloc(segments, sizeof(*buf));
    if (!buf)
        return -1;
    if (job->segments)
        free(job->segments);
    job->segments = buf;
    job->cap = segments;
    job->max = segments;
    job->num = 0;
    job->overflow = false;
    job->codec = codec;
    for (uint32_t i = 0; i < segments; i++)
        job->segments[i].num = 0;
    return 0;
}

static int avd_open_submit(struct avd_ctx* ctx, uint32_t vp)
{
    struct avd_job* job = &ctx->job;
    if (!ctx->fifo_inst.cpu || job->overflow || job->num >= job->max) {
        printf("avd: submit bad job overflow=%d num=%u max=%u\n",
                job->overflow, job->num, job->max);
        return -1;
    }
    avd_configure_stream(ctx, ctx->fifo_inst.iova, 0, vp);
    uint32_t start = AVD_OP_EXEC | AVD_OP_EXEC_FLAG_START_REV4(1) |
        AVD_OP_EXEC_FIFO_IDX(0);
    if (avd_emit_word(ctx, vp, start) != 0)
        return -1;
    for (uint32_t i = 0; i <= job->num; i++) {
        struct avd_segment* seg = &job->segments[i];
        for (uint32_t j = 0; j < seg->num; j++) {
            if (avd_emit_word(ctx, vp, seg->inst[j]) != 0)
                return -1;
        }
        if (i) {
            uint32_t end = AVD_OP_EXEC | AVD_OP_EXEC_FIFO_IDX(0) |
                AVD_OP_EXEC_FLAG_END(i == job->num);
            if (avd_emit_word(ctx, vp, end) != 0)
                return -1;
        }
    }
    dsb();
    return 0;
}

static int avd_wait_complete(struct avd_ctx* ctx, uint32_t vp)
{
#ifdef AVD_HOST_TEST
    (void)ctx;
    (void)vp;
    return 0;
#else
    uint32_t kicks = ctx->pp_kicks ? ctx->pp_kicks : 1;
    bool pp_kicked = false;
    for (int wait = 0; wait < 5000; wait++) {
        uint32_t status = 0;
        if (!avd_mbox_pop(ctx, &status)) {
            usleep(1000);
            continue;
        }
        printf("avd: mbox status=%08x\n", status);
        if (status & 0x1000) {
            if (!pp_kicked) {
                printf("avd: PP done before VP done\n");
                return -1;
            }
            return 0;
        } else if (status & 0x100) {
            if (pp_kicked) {
                printf("avd: duplicate VP done\n");
                continue;
            }
            for (uint32_t k = 0; k < kicks; k++) {
                uint32_t pp_word = AVD_OP_EXEC |
                    (k == 0 ? AVD_OP_EXEC_FLAG_START_REV4(1) : 0) |
                    AVD_OP_EXEC_FIFO_IDX(0) | AVD_OP_EXEC_FIFO_MASK(15);
                wr32(ctx->ctrl, 0x40, pp_word);
            }
            dsb();
            pp_kicked = true;
        } else if (status & 0x11000) {
            printf("avd: firmware error status=%08x\n", status);
            avd_dump_regs(ctx, vp);
            return -1;
        } else {
            printf("avd: unexpected status=%08x\n", status);
            avd_dump_regs(ctx, vp);
            return -1;
        }
    }
    printf("avd: wait complete timeout vp=%u\n", vp);
    avd_dump_regs(ctx, vp);
    return -1;
#endif
}

/* ------------------------------------------------------------------ */
/* DPB state and frame buffer pool                                     */
/* ------------------------------------------------------------------ */

static void dpb_clear(struct avd_ctx* ctx)
{
    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (ctx->dpb[i].used) {
            int s = ctx->dpb[i].slot;
            if (s >= 0 && s < ctx->nslots)
                ctx->slots[s].in_dpb = false;
        }
        memset(&ctx->dpb[i], 0, sizeof(ctx->dpb[i]));
    }
}

static void dpb_evict(struct avd_ctx* ctx, int idx)
{
    if (idx < 0 || idx >= V4L2_H264_NUM_DPB_ENTRIES || !ctx->dpb[idx].used)
        return;
    int s = ctx->dpb[idx].slot;
    if (s >= 0 && s < ctx->nslots)
        ctx->slots[s].in_dpb = false;
    ctx->dpb[idx].used = false;
}

static void fill_dpb_controls(struct avd_ctx* ctx,
        struct v4l2_ctrl_h264_decode_params* dp)
{
    memset(dp->dpb, 0, sizeof(dp->dpb));
    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (!ctx->dpb[i].used)
            continue;
        dp->dpb[i].reference_ts = ctx->dpb[i].ts;
        dp->dpb[i].pic_num = ctx->dpb[i].frame_num;
        dp->dpb[i].frame_num = (uint16_t)ctx->dpb[i].frame_num;
        dp->dpb[i].fields = (uint8_t)(ctx->dpb[i].fields ?
                ctx->dpb[i].fields : V4L2_H264_FRAME_REF);
        dp->dpb[i].top_field_order_cnt = ctx->dpb[i].top_poc;
        dp->dpb[i].bottom_field_order_cnt = ctx->dpb[i].bottom_poc;
        dp->dpb[i].flags = V4L2_H264_DPB_ENTRY_FLAG_VALID |
            V4L2_H264_DPB_ENTRY_FLAG_ACTIVE |
            (ctx->dpb[i].long_term ? V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM : 0);
    }
}

static int find_short_entry(struct avd_ctx* ctx, uint32_t cur_frame_num,
        uint32_t max_frame_num, uint32_t diff_minus1)
{
    int32_t target = (int32_t)cur_frame_num - (int32_t)(diff_minus1 + 1);
    if (target < 0)
        target += (int32_t)max_frame_num;
    int32_t signed_target = target;
    if (target > (int32_t)cur_frame_num)
        signed_target -= (int32_t)max_frame_num;
    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (!ctx->dpb[i].used || ctx->dpb[i].long_term)
            continue;
        int32_t pn = (int32_t)ctx->dpb[i].frame_num;
        if (pn > (int32_t)cur_frame_num)
            pn -= (int32_t)max_frame_num;
        if (pn == signed_target)
            return i;
    }
    return -1;
}

static int find_long_entry(struct avd_ctx* ctx, uint32_t lt_pic_num)
{
    for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
        if (ctx->dpb[i].used && ctx->dpb[i].long_term &&
                ctx->dpb[i].frame_num == lt_pic_num)
            return i;
    }
    return -1;
}

static void apply_mmco(struct avd_ctx* ctx, const struct h264_slice_info* info,
        uint32_t max_frame_num, bool* cur_long_term, uint32_t* cur_lt_idx)
{
    for (uint32_t n = 0; n < info->mmco_count; n++) {
        const struct h264_mmco_op* m = &info->mmco[n];
        switch (m->op) {
        case 1: {
            int idx = find_short_entry(ctx, info->frame_num, max_frame_num, m->arg1);
            if (idx >= 0) dpb_evict(ctx, idx);
            break;
        }
        case 2: {
            int idx = find_long_entry(ctx, m->arg1);
            if (idx >= 0) dpb_evict(ctx, idx);
            break;
        }
        case 3: {
            int idx = find_short_entry(ctx, info->frame_num, max_frame_num, m->arg1);
            if (idx >= 0) {
                ctx->dpb[idx].long_term = true;
                ctx->dpb[idx].frame_num = m->arg2;
            }
            break;
        }
        case 4:
            ctx->max_long_term_frame_idx = (int)m->arg1 - 1;
            break;
        case 5:
            dpb_clear(ctx);
            ctx->max_long_term_frame_idx = -1;
            break;
        case 6:
            *cur_long_term = true;
            *cur_lt_idx = m->arg2;
            break;
        default:
            break;
        }
    }
}

static void update_dpb(struct avd_ctx* ctx,
        const struct v4l2_ctrl_h264_sps* sps,
        const struct h264_slice_info* info,
        struct avd_frame_slot* slot, int32_t top_poc, int32_t bottom_poc,
        bool is_intra)
{
    uint32_t max_frame_num = 1u << (sps->log2_max_frame_num_minus4 + 4);
    bool cur_long_term = false;
    uint32_t cur_lt_idx = 0;

    slot->h264_intra = is_intra;
    if (info->idr) {
        dpb_clear(ctx);
        ctx->prev_poc_msb = 0;
        ctx->prev_poc_lsb = 0;
        ctx->prev_poc_valid = true;
        ctx->max_long_term_frame_idx = -1;
    } else if (info->nal_ref_idc != 0 && info->adaptive_marking) {
        apply_mmco(ctx, info, max_frame_num, &cur_long_term, &cur_lt_idx);
    }

    if (info->nal_ref_idc != 0 && sps->max_num_ref_frames > 0) {
        if (!info->idr && !info->adaptive_marking) {
            int short_count = 0;
            for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++)
                if (ctx->dpb[i].used && !ctx->dpb[i].long_term)
                    short_count++;
            while (short_count >= sps->max_num_ref_frames) {
                int victim = -1;
                int32_t best = 0x7fffffff;
                for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
                    if (!ctx->dpb[i].used || ctx->dpb[i].long_term)
                        continue;
                    int32_t pn = (int32_t)ctx->dpb[i].frame_num;
                    if (pn > (int32_t)info->frame_num)
                        pn -= (int32_t)max_frame_num;
                    if (victim < 0 || pn < best) {
                        victim = i;
                        best = pn;
                    }
                }
                if (victim < 0)
                    break;
                dpb_evict(ctx, victim);
                short_count--;
            }
        }
        int free_idx = -1;
        for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
            if (!ctx->dpb[i].used) {
                free_idx = i;
                break;
            }
        }
        if (free_idx < 0) {
            int victim = -1;
            int32_t best = 0x7fffffff;
            for (int i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
                if (ctx->dpb[i].long_term)
                    continue;
                int32_t pn = (int32_t)ctx->dpb[i].frame_num;
                if (pn > (int32_t)info->frame_num)
                    pn -= (int32_t)max_frame_num;
                if (victim < 0 || pn < best) {
                    victim = i;
                    best = pn;
                }
            }
            if (victim >= 0) {
                dpb_evict(ctx, victim);
                free_idx = victim;
            }
        }
        if (free_idx >= 0) {
            struct sw_dpb_entry* e = &ctx->dpb[free_idx];
            e->used = true;
            e->long_term = info->idr ? info->long_term_reference : cur_long_term;
            if (e->long_term)
                e->frame_num = info->idr ? 0 : cur_lt_idx;
            else
                e->frame_num = info->idr ? 0 : info->frame_num;
            e->top_poc = top_poc;
            e->bottom_poc = bottom_poc;
            e->fields = V4L2_H264_FRAME_REF;
            e->ts = slot->serial;
            e->slot = (int)(slot - ctx->slots);
            slot->in_dpb = true;
        }
    }

}

static int calc_poc(struct avd_ctx* ctx, const struct v4l2_ctrl_h264_sps* sps,
        const struct slice_prefix* pre, int32_t* top, int32_t* bottom)
{
    if (pre->idr) {
        *top = 0;
        *bottom = pre->delta_pic_order_cnt_bottom;
        return 0;
    }
    if (sps->pic_order_cnt_type == 0) {
        int32_t max_lsb = 1 << (sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
        int32_t msb = ctx->prev_poc_valid ? ctx->prev_poc_msb : 0;
        int32_t prev_lsb = ctx->prev_poc_valid ? ctx->prev_poc_lsb : 0;
        int32_t lsb = (int32_t)pre->pic_order_cnt_lsb;
        if (lsb < prev_lsb && (prev_lsb - lsb) >= max_lsb / 2)
            msb += max_lsb;
        else if (lsb > prev_lsb && (lsb - prev_lsb) > max_lsb / 2)
            msb -= max_lsb;
        *top = msb + lsb;
        *bottom = *top + pre->delta_pic_order_cnt_bottom;
        return 0;
    }
    if (sps->pic_order_cnt_type == 2) {
        /* No POC syntax: derive from frame_num (frame pictures only). */
        int32_t poc = pre->nal_ref_idc == 0 ? (int32_t)pre->frame_num * 2
                                            : (int32_t)pre->frame_num * 2;
        *top = poc;
        *bottom = poc;
        return 0;
    }
    /* pic_order_cnt_type 1 is not used by the normal encoders we test. */
    *top = 0;
    *bottom = 0;
    return -1;
}

static void update_prev_poc(struct avd_ctx* ctx, const struct v4l2_ctrl_h264_sps* sps,
        const struct slice_prefix* pre, int32_t top, int32_t bottom)
{
    (void)bottom;
    if (pre->nal_ref_idc == 0)
        return;
    if (pre->idr) {
        ctx->prev_poc_msb = 0;
        ctx->prev_poc_lsb = 0;
        ctx->prev_poc_valid = true;
        return;
    }
    if (sps->pic_order_cnt_type == 0) {
        int32_t max_lsb = 1 << (sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
        ctx->prev_poc_lsb = (int)pre->pic_order_cnt_lsb;
        ctx->prev_poc_msb = top - ctx->prev_poc_lsb;
        if (ctx->prev_poc_msb > max_lsb / 2)
            ctx->prev_poc_msb -= max_lsb;
        else if (ctx->prev_poc_msb < -max_lsb / 2)
            ctx->prev_poc_msb += max_lsb;
        ctx->prev_poc_valid = true;
    }
}

static struct avd_frame_slot* choose_slot(struct avd_ctx* ctx)
{
    for (int i = 0; i < ctx->nslots; i++) {
        struct avd_frame_slot* s = &ctx->slots[i];
        if (!s->in_use && !s->in_dpb) {
            s->in_use = true;
            s->serial = ++ctx->next_serial;
            s->h264_intra = false;
            return s;
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Setup and decode                                                    */
/* ------------------------------------------------------------------ */

struct vcl_nal {
    uint32_t off;
    uint32_t len;
    uint8_t type;
    uint8_t ref_idc;
};

struct frame_desc {
    uint32_t first_vcl;
    uint32_t vcl_count;
    uint32_t pps_id;
    struct v4l2_ctrl_h264_sps sps;
    struct v4l2_ctrl_h264_pps pps;
};

static int avd_buf_ensure(struct avd_ctx* ctx, struct avd_buf* buf, uint32_t size,
        const char* name);

static int avd_init_codec(struct avd_ctx* ctx, const struct v4l2_ctrl_h264_sps* sps)
{
    ctx->width = (uint32_t)(sps->pic_width_in_mbs_minus1 + 1) * 16;
    ctx->height = (uint32_t)(sps->pic_height_in_map_units_minus1 + 1) * 16;
    if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY)) {
        printf("avd: interlaced H264 unsupported\n");
        return -1;
    }
    ctx->stride = ctx->width;
    ctx->pp_kicks = 1;
    ctx->image_fmt = 1; /* 420 8-bit */
    ctx->decomp = true;
    ctx->linear_size = ctx->stride * ctx->height * 3 / 2;
    fill_comp(&ctx->comp, ctx->width, ctx->height);
    ctx->comp.start_offset = ctx->linear_size;
    uint32_t mv_len = h264_mv_color_size(ctx->width, ctx->height);
    ctx->frame_size = ctx->linear_size + ctx->comp.size + mv_len;
    ctx->fifo_size = avd_fifo_size(ctx->width, ctx->height);
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 16; j++)
            ctx->scaling.scaling_list_4x4[i][j] = 16;
        for (int j = 0; j < 64; j++)
            ctx->scaling.scaling_list_8x8[i][j] = 16;
    }
    printf("avd: h264 %ux%u stride=%u linear=%u comp=%u frame=%u fifo=%u\n",
            ctx->width, ctx->height, ctx->stride, ctx->linear_size,
            ctx->comp.size, ctx->frame_size, ctx->fifo_size);

    if (avd_buf_ensure(ctx, &ctx->fifo_inst, ctx->fifo_size, "fifo") != 0)
        return -1;

    uint32_t mb = div_round_up(ctx->width, 16);
    struct avd_bank* bank = &ctx->bank;
    if (avd_buf_ensure(ctx, &bank->pipe_state, 0x200, "pipe_state") != 0 ||
        avd_buf_ensure(ctx, &bank->above_info, mb * 20, "above_info") != 0 ||
        avd_buf_ensure(ctx, &bank->ip_above, 8 * 4 * mb, "ip_above") != 0 ||
        avd_buf_ensure(ctx, &bank->lf_above, 8 * 4 * 4 * mb, "lf_above") != 0 ||
        avd_buf_ensure(ctx, &bank->lf_above_info, 32 * mb, "lf_above_info") != 0 ||
        avd_buf_ensure(ctx, &bank->mv_above_info, 32 * mb, "mv_above_info") != 0)
        return -1;

    int nslots = (int)sps->max_num_ref_frames + 2;
    if (nslots < 2)
        nslots = 2;
    if (nslots > 12)
        nslots = 12;
    ctx->nslots = nslots;
    ctx->next_serial = 0;
    for (int i = 0; i < nslots; i++) {
        struct avd_frame_slot* s = &ctx->slots[i];
        struct avd_buf saved = s->buf;
        memset(s, 0, sizeof(*s));
        s->buf = saved;
        if (avd_buf_ensure(ctx, &s->buf, ctx->frame_size, "frame") != 0)
            return -1;
    }
    printf("avd: slots=%d frame=0x%x fifo_iova=0x%llx\n",
            nslots, ctx->frame_size, (unsigned long long)ctx->fifo_inst.iova);
    return 0;
}

static int h264_refs_valid(const struct avd_h264_run* run)
{
    const struct v4l2_ctrl_h264_slice_params* sl = run->slice_params;
    const struct v4l2_h264_dpb_entry* dpb = run->decode_params->dpb;
    if (sl->slice_type == V4L2_H264_SLICE_TYPE_I)
        return 0;
    if (h264_intra_header(run))
        return -1;
    const struct v4l2_h264_reference* lists[2] = {
        sl->ref_pic_list0, sl->ref_pic_list1
    };
    uint32_t num[2] = {
        (uint32_t)sl->num_ref_idx_l0_active_minus1 + 1,
        (uint32_t)sl->num_ref_idx_l1_active_minus1 + 1
    };
    int nlists = sl->slice_type == V4L2_H264_SLICE_TYPE_B ? 2 : 1;
    for (int l = 0; l < nlists; l++) {
        if (num[l] > V4L2_H264_NUM_DPB_ENTRIES)
            return -1;
        for (uint32_t i = 0; i < num[l]; i++) {
            uint8_t idx = lists[l][i].index;
            if (idx >= V4L2_H264_NUM_DPB_ENTRIES ||
                    !(dpb[idx].flags & V4L2_H264_DPB_ENTRY_FLAG_VALID))
                return -1;
        }
    }
    return 0;
}

static int decode_frame(struct avd_ctx* ctx, const uint8_t* src_data,
        const struct frame_desc* fd, const struct vcl_nal* vcls, int out_fd,
        int frame_no, uint8_t* rbsp, uint32_t* eb_map, uint8_t* frame_copy,
        uint32_t frame_copy_cap, uint8_t* out_buf, uint32_t out_cap)
{
    const struct v4l2_ctrl_h264_sps* sps = &fd->sps;
    const struct v4l2_ctrl_h264_pps* pps = &fd->pps;
    uint32_t n = fd->vcl_count;
    if (n == 0 || n > 4096)
        return -1;
    struct local_vcl {
        uint32_t off;
        uint32_t len;
        uint8_t type;
        uint8_t ref_idc;
    };
    struct local_vcl* lv = (struct local_vcl*)calloc(n, sizeof(*lv));
    if (!lv)
        return -1;
    uint32_t pos = 0;
    for (uint32_t i = 0; i < n; i++) {
        const struct vcl_nal* v = &vcls[fd->first_vcl + i];
        if (pos + 4 + v->len > frame_copy_cap) {
            printf("avd: frame copy overflow\n");
            free(lv);
            return -1;
        }
        frame_copy[pos + 0] = 0;
        frame_copy[pos + 1] = 0;
        frame_copy[pos + 2] = 0;
        frame_copy[pos + 3] = 1;
        memcpy(frame_copy + pos + 4, src_data + v->off, v->len);
        lv[i].off = pos + 4;
        lv[i].len = v->len;
        lv[i].type = v->type;
        lv[i].ref_idc = v->ref_idc;
        pos += 4 + v->len;
    }
    memcpy(ctx->input.cpu, frame_copy, pos);
    uint32_t rlen = 0;
    if (nal_to_rbsp(ctx->input.cpu + lv[0].off, lv[0].len, rbsp, &rlen, eb_map) != 0) {
        free(lv);
        return -1;
    }
    struct slice_prefix pre;
    if (parse_slice_prefix(rbsp, rlen, sps, pps, lv[0].type, &pre) != 0) {
        printf("avd: frame %d slice prefix parse failed\n", frame_no);
        free(lv);
        return -1;
    }
    if (pre.pps_id != pps->pic_parameter_set_id) {
        printf("avd: frame %d pps mismatch %u != %u\n",
                frame_no, pre.pps_id, pps->pic_parameter_set_id);
        free(lv);
        return -1;
    }
    pre.nal_ref_idc = lv[0].ref_idc;

    struct avd_frame_slot* slot = choose_slot(ctx);
    if (!slot) {
        printf("avd: frame %d no free frame slot (dpb=%d/%d)\n",
                frame_no, ctx->nslots, ctx->nslots);
        free(lv);
        return -1;
    }
    if (!g_avd_stream_mode)
        printf("avd: frame %d: %u slice(s) type=%u idr=%d frame_num=%u poc_lsb=%u refs=%u slot=%d serial=%u\n",
                frame_no, n, pre.slice_type, pre.idr, pre.frame_num,
                pre.pic_order_cnt_lsb, lv[0].ref_idc,
                (int)(slot - ctx->slots), slot->serial);

    struct v4l2_ctrl_h264_decode_params dp;
    memset(&dp, 0, sizeof(dp));
    dp.frame_num = (uint16_t)pre.frame_num;
    dp.nal_ref_idc = (uint16_t)pre.nal_ref_idc;
    dp.idr_pic_id = (uint16_t)pre.idr_pic_id;
    dp.pic_order_cnt_lsb = (uint16_t)pre.pic_order_cnt_lsb;
    dp.delta_pic_order_cnt_bottom = pre.delta_pic_order_cnt_bottom;
    dp.delta_pic_order_cnt0 = pre.delta_pic_order_cnt0;
    dp.delta_pic_order_cnt1 = pre.delta_pic_order_cnt1;
    dp.pic_order_cnt_bit_size = pre.pic_order_cnt_bit_size;
    if (pre.idr)
        dp.flags |= V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC;
    else if (pre.slice_type == V4L2_H264_SLICE_TYPE_B)
        dp.flags |= V4L2_H264_DECODE_PARAM_FLAG_BFRAME;
    else if (pre.slice_type == V4L2_H264_SLICE_TYPE_P)
        dp.flags |= V4L2_H264_DECODE_PARAM_FLAG_PFRAME;
    int32_t top_poc = 0, bottom_poc = 0;
    if (calc_poc(ctx, sps, &pre, &top_poc, &bottom_poc) != 0) {
        printf("avd: frame %d unsupported pic_order_cnt_type=%u\n",
                frame_no, sps->pic_order_cnt_type);
        slot->in_use = false;
        free(lv);
        return -1;
    }
    dp.top_field_order_cnt = top_poc;
    dp.bottom_field_order_cnt = bottom_poc;
    fill_dpb_controls(ctx, &dp);

    struct reflist_builder rb;
    reflist_init(&rb, &dp, sps);
    struct v4l2_h264_reference init_p[V4L2_H264_REF_LIST_LEN];
    struct v4l2_h264_reference init_b0[V4L2_H264_REF_LIST_LEN];
    struct v4l2_h264_reference init_b1[V4L2_H264_REF_LIST_LEN];
    memset(init_p, 0, sizeof(init_p));
    memset(init_b0, 0, sizeof(init_b0));
    memset(init_b1, 0, sizeof(init_b1));
    build_p_reflist(&rb, init_p);
    build_b_reflists(&rb, init_b0, init_b1);

    if (avd_init_job(ctx, AVD_CODEC_H264, n + 1) != 0) {
        slot->in_use = false;
        free(lv);
        return -1;
    }

    struct avd_h264_run run;
    memset(&run, 0, sizeof(run));
    run.sps = sps;
    run.pps = pps;
    run.decode_params = &dp;
    run.scaling_matrix = &ctx->scaling;
    run.num_valid = rb.num_valid;
    run.cur_poc = rb.cur_poc;
    run.coded_in = ctx->input.iova;
    run.y_out = slot->buf.iova;
    run.uv_out = run.y_out + ctx->stride * ctx->height;
    run.comp_out = run.y_out + ctx->comp.start_offset;
    run.addresses.mv_color = run.y_out + ctx->comp.start_offset + ctx->comp.size;
    run.dst = slot;

    struct v4l2_ctrl_h264_slice_params sl;
    struct v4l2_ctrl_h264_pred_weights weights;
    struct h264_slice_info first_info;
    memset(&first_info, 0, sizeof(first_info));
    uint32_t last_mb = 0;
    uint32_t total_bytes = pos;
    for (uint32_t i = 0; i < n; i++) {
        if (nal_to_rbsp(ctx->input.cpu + lv[i].off, lv[i].len, rbsp, &rlen, eb_map) != 0) {
            printf("avd: frame %d nal %u rbsp fail\n", frame_no, i);
            goto frame_err;
        }
        uint32_t slice_data_off = 0;
        uint8_t slice_bit_off = 0;
        struct h264_slice_info info;
        if (parse_slice_header(rbsp, rlen, eb_map, lv[i].len,
                    lv[i].ref_idc, lv[i].type, sps, pps, &dp,
                    rb.num_valid, init_p, init_b0, init_b1,
                    &sl, &weights, &slice_data_off, &slice_bit_off, &info) != 0) {
            printf("avd: frame %d slice %u header parse failed\n", frame_no, i);
            goto frame_err;
        }
        if (i == 0) {
            first_info = info;
            dp.dec_ref_pic_marking_bit_size = info.dec_ref_pic_marking_bit_size;
        } else if (info.frame_num != first_info.frame_num ||
                info.idr != first_info.idr) {
            printf("avd: frame %d mixed slice frame_num\n", frame_no);
            goto frame_err;
        }
        if (i == 0) {
            if (info.first_mb_in_slice != 0) {
                printf("avd: frame %d first slice mb %u\n",
                        frame_no, info.first_mb_in_slice);
                goto frame_err;
            }
        } else if (info.first_mb_in_slice <= last_mb) {
            printf("avd: frame %d slice order %u <= %u\n",
                    frame_no, info.first_mb_in_slice, last_mb);
            goto frame_err;
        }
        last_mb = info.first_mb_in_slice;
        run.slice_params = &sl;
        run.pred_weights = &weights;
        if (h264_refs_valid(&run) != 0) {
            printf("avd: frame %d slice %u invalid refs\n", frame_no, i);
            goto frame_err;
        }
        if (i == 0)
            stream_hdr(ctx, &run);
        ctx->job.num = i + 1;
        uint32_t data_len = lv[i].len - slice_data_off;
        stream_slice_data(ctx, &run,
                ctx->input.iova + lv[i].off + slice_data_off,
                data_len, slice_bit_off);
        if (ctx->job.overflow) {
            printf("avd: frame %d program overflow\n", frame_no);
            goto frame_err;
        }
    }
    if (ctx->job.num != n) {
        printf("avd: frame %d job segments %u != %u\n", frame_no, ctx->job.num, n);
        goto frame_err;
    }
    if (frame_no == 0 && !g_avd_stream_mode) {
        printf("avd: program words:");
        uint32_t total_words = 1;
        for (uint32_t i = 0; i <= ctx->job.num; i++) {
            total_words += ctx->job.segments[i].num;
            if (i)
                total_words++;
        }
        printf(" %u (seg0=%u seg1=%u)\n", total_words,
                ctx->job.segments[0].num,
                ctx->job.num >= 1 ? ctx->job.segments[1].num : 0);
    }
    if (avd_open_submit(ctx, 4) != 0) {
        printf("avd: frame %d submit failed\n", frame_no);
        goto frame_err;
    }
    if (avd_wait_complete(ctx, 4) != 0) {
        printf("avd: frame %d wait failed\n", frame_no);
        goto frame_err;
    }
    (void)total_bytes;

    update_prev_poc(ctx, sps, &pre, top_poc, bottom_poc);
    bool is_intra = pre.slice_type == V4L2_H264_SLICE_TYPE_I;
    update_dpb(ctx, sps, &first_info, slot, top_poc, bottom_poc, is_intra);

    uint32_t fnv = 2166136261u;
    for (uint32_t i = 0; i < ctx->linear_size; i++) {
        fnv ^= slot->buf.cpu[i];
        fnv *= 16777619u;
    }
    if (!g_avd_stream_mode)
        printf("avd: frame %d decoded fnv=%08x y0=%02x %02x %02x %02x\n",
                frame_no, fnv, slot->buf.cpu[0], slot->buf.cpu[1],
                slot->buf.cpu[2], slot->buf.cpu[3]);
    if (out_fd >= 0) {
        uint32_t off = 0;
        while (off < ctx->linear_size) {
            int w = (int)write(out_fd, slot->buf.cpu + off, ctx->linear_size - off);
            if (w <= 0)
                break;
            off += (uint32_t)w;
        }
    }
    if (out_buf) {
        if (out_cap < ctx->linear_size) {
            slot->in_use = false;
            free(lv);
            return -1;
        }
        memcpy(out_buf, slot->buf.cpu, ctx->linear_size);
    }
    slot->in_use = false;
    free(lv);
    return 0;

frame_err:
    slot->in_use = false;
    free(lv);
    return -1;
}

int avd_h264_decode_file(const char* in_path, const char* out_path, int max_frames)
{
    uint8_t* data = NULL;
    uint32_t size = 0;
    if (read_file_all(in_path, &data, &size) != 0) {
        printf("avd: read %s failed\n", in_path);
        return -1;
    }
    printf("avd: input %s %u bytes\n", in_path, size);

    struct vcl_nal* vcls = NULL;
    uint32_t vcl_count = 0, vcl_cap = 0;
    struct frame_desc* frames = NULL;
    uint32_t frame_count = 0, frame_cap = 0;
    uint32_t max_vcl_len = 0;
    bool have_cur = false;
    struct frame_desc cur;
    memset(&cur, 0, sizeof(cur));
    uint32_t cursor = 0;
    struct nal_unit nu;
    /* Re-scan with a context allocated for parameter-set tables. */
    struct avd_ctx* ctx = (struct avd_ctx*)calloc(1, sizeof(*ctx));
    if (!ctx) {
        free(data);
        return -1;
    }
    cursor = 0;
    while (next_nal(data, size, &cursor, &nu)) {
        if (nu.type == 7) {
            struct v4l2_ctrl_h264_sps sps;
            bool scaling = false;
            if (h264_parse_sps(data + nu.off, nu.len, &sps, &scaling) != 0) {
                printf("avd: bad SPS at %u len=%u\n", nu.off, nu.len);
                continue;
            }
            printf("avd: SPS id=%u profile=%u level=%u %ux%u chroma=%u bitdepth=%u poc_type=%u max_refs=%u scale=%d\n",
                    sps.seq_parameter_set_id, sps.profile_idc, sps.level_idc,
                    (sps.pic_width_in_mbs_minus1 + 1) * 16,
                    (sps.pic_height_in_map_units_minus1 + 1) * 16,
                    sps.chroma_format_idc, sps.bit_depth_luma_minus8 + 8,
                    sps.pic_order_cnt_type, sps.max_num_ref_frames, scaling);
            ctx->sps_tbl[sps.seq_parameter_set_id] = sps;
            ctx->sps_valid[sps.seq_parameter_set_id] = true;
        } else if (nu.type == 8) {
            struct v4l2_ctrl_h264_pps pps;
            bool scaling = false;
            /* Find SPS referenced by the PPS (parse PPS first without SPS for
             * scaling list count; re-parse with SPS if needed). */
            if (h264_parse_pps(data + nu.off, nu.len, &pps, NULL, &scaling) != 0) {
                printf("avd: bad PPS at %u len=%u\n", nu.off, nu.len);
                continue;
            }
            if (ctx->sps_valid[pps.seq_parameter_set_id]) {
                h264_parse_pps(data + nu.off, nu.len, &pps,
                        &ctx->sps_tbl[pps.seq_parameter_set_id], &scaling);
            }
            printf("avd: PPS id=%u sps=%u cabac=%d weighted=%u deblock=%d transform8x8=%d scale=%d\n",
                    pps.pic_parameter_set_id, pps.seq_parameter_set_id,
                    !!(pps.flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE),
                    pps.weighted_bipred_idc,
                    !!(pps.flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT),
                    !!(pps.flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE),
                    scaling);
            ctx->pps_tbl[pps.pic_parameter_set_id] = pps;
            ctx->pps_valid[pps.pic_parameter_set_id] = true;
        } else if (nu.type == 1 || nu.type == 5) {
            uint8_t* rb = (uint8_t*)malloc(nu.len);
            if (!rb)
                break;
            uint32_t rl = 0;
            if (nal_to_rbsp(data + nu.off, nu.len, rb, &rl, NULL) != 0) {
                free(rb);
                continue;
            }
            struct br pb = { rb, rl, 8, false };
            uint32_t first_mb = br_ue(&pb);
            uint32_t st = br_ue(&pb);
            uint32_t pps_id = br_ue(&pb);
            free(rb);
            if (pb.err || st > 9 || pps_id > 255)
                continue;
            if (first_mb == 0 && have_cur) {
                if (frame_count >= frame_cap) {
                    uint32_t ncap = frame_cap ? frame_cap * 2 : 32;
                    struct frame_desc* nf = (struct frame_desc*)realloc(frames,
                            ncap * sizeof(*nf));
                    if (!nf)
                        break;
                    frames = nf;
                    frame_cap = ncap;
                }
                if (ctx->pps_valid[cur.pps_id] &&
                        ctx->sps_valid[ctx->pps_tbl[cur.pps_id].seq_parameter_set_id]) {
                    cur.pps = ctx->pps_tbl[cur.pps_id];
                    cur.sps = ctx->sps_tbl[cur.pps.seq_parameter_set_id];
                    frames[frame_count++] = cur;
                } else {
                    printf("avd: frame missing pps/sps\n");
                }
                have_cur = false;
                if (max_frames > 0 && (int)frame_count >= max_frames)
                    goto scan_done;
            }
            if (!have_cur) {
                memset(&cur, 0, sizeof(cur));
                cur.first_vcl = vcl_count;
                cur.vcl_count = 0;
                cur.pps_id = pps_id;
                have_cur = true;
            }
            if (vcl_count >= vcl_cap) {
                uint32_t ncap = vcl_cap ? vcl_cap * 2 : 128;
                struct vcl_nal* nv = (struct vcl_nal*)realloc(vcls,
                        ncap * sizeof(*nv));
                if (!nv)
                    break;
                vcls = nv;
                vcl_cap = ncap;
            }
            vcls[vcl_count].off = nu.off;
            vcls[vcl_count].len = nu.len;
            vcls[vcl_count].type = nu.type;
            vcls[vcl_count].ref_idc = nu.ref_idc;
            if (nu.len > max_vcl_len)
                max_vcl_len = nu.len;
            vcl_count++;
            cur.vcl_count++;
        }
    }
scan_done:
    if (have_cur && (max_frames <= 0 || (int)frame_count < max_frames)) {
        if (frame_count >= frame_cap) {
            uint32_t ncap = frame_cap ? frame_cap * 2 : 32;
            struct frame_desc* nf = (struct frame_desc*)realloc(frames,
                    ncap * sizeof(*nf));
            if (nf) {
                frames = nf;
                frame_cap = ncap;
            }
        }
        if (frame_count < frame_cap && ctx->pps_valid[cur.pps_id] &&
                ctx->sps_valid[ctx->pps_tbl[cur.pps_id].seq_parameter_set_id]) {
            cur.pps = ctx->pps_tbl[cur.pps_id];
            cur.sps = ctx->sps_tbl[cur.pps.seq_parameter_set_id];
            frames[frame_count++] = cur;
        }
    }
    printf("avd: scanned %u frame(s), %u vcl nal(s), max_nal=%u\n",
            frame_count, vcl_count, max_vcl_len);
    if (frame_count == 0) {
        free(vcls);
        free(frames);
        free(data);
        free(ctx);
        return -1;
    }

    if (avd_hw_init(ctx) != 0) {
        printf("avd: hw init failed\n");
        free(vcls);
        free(frames);
        free(data);
        free(ctx);
        return -1;
    }
    if (avd_init_codec(ctx, &frames[0].sps) != 0) {
        printf("avd: codec init failed\n");
        free(vcls);
        free(frames);
        free(data);
        free(ctx);
        return -1;
    }
    uint32_t max_frame_copy = 0;
    for (uint32_t f = 0; f < frame_count; f++) {
        uint32_t bytes = 0;
        for (uint32_t i = 0; i < frames[f].vcl_count; i++)
            bytes += 4 + vcls[frames[f].first_vcl + i].len;
        if (bytes > max_frame_copy)
            max_frame_copy = bytes;
    }
    if (max_frame_copy < 65536)
        max_frame_copy = 65536;
    if (avd_dma_alloc(ctx, &ctx->input, max_frame_copy, "input") != 0) {
        printf("avd: input buffer alloc failed\n");
        return -1;
    }
    /* Map all buffers before any DMA is issued. */
    dart_flush_sid(ctx, 0);
    dart_flush_sid(ctx, 1);
    printf("avd: dart error after maps=%08x\n", rd32(ctx->dart.regs, 0x100));

    uint8_t* rbsp = (uint8_t*)malloc(max_vcl_len + 16);
    uint32_t* eb_map = (uint32_t*)malloc((max_vcl_len + 16) * sizeof(uint32_t));
    uint8_t* frame_copy = (uint8_t*)malloc(max_frame_copy);
    if (!rbsp || !eb_map || !frame_copy) {
        printf("avd: host buffers alloc failed\n");
        return -1;
    }
    int out_fd = -1;
    if (out_path && out_path[0])
        out_fd = open(out_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    int decoded = 0;
    for (uint32_t f = 0; f < frame_count; f++) {
        if (max_frames > 0 && (int)f >= max_frames)
            break;
        if (decode_frame(ctx, data, &frames[f], vcls, out_fd, (int)f,
                    rbsp, eb_map, frame_copy, max_frame_copy, NULL, 0) != 0) {
            printf("avd: decode frame %u failed\n", f);
            break;
        }
        decoded++;
    }
    if (out_fd >= 0)
        close(out_fd);
    printf("avd: decoded %d/%u frame(s)\n", decoded, frame_count);
    free(rbsp);
    free(eb_map);
    free(frame_copy);
    free(vcls);
    free(frames);
    free(data);
    (void)ctx;
    return (decoded > 0) ? 0 : -1;
}



/* ================================================================== */
/* HEVC (H.265) support                                                */
/* ================================================================== */

#define V4L2_HEVC_SLICE_TYPE_B 0
#define V4L2_HEVC_SLICE_TYPE_P 1
#define V4L2_HEVC_SLICE_TYPE_I 2

#define V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE       (1ULL << 0)
#define V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED        (1ULL << 1)
#define V4L2_HEVC_SPS_FLAG_AMP_ENABLED                 (1ULL << 2)
#define V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET      (1ULL << 3)
#define V4L2_HEVC_SPS_FLAG_PCM_ENABLED                 (1ULL << 4)
#define V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED    (1ULL << 5)
#define V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT  (1ULL << 6)
#define V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED    (1ULL << 7)
#define V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED (1ULL << 8)

struct v4l2_ctrl_hevc_sps {
    uint8_t video_parameter_set_id;
    uint8_t seq_parameter_set_id;
    uint16_t pic_width_in_luma_samples;
    uint16_t pic_height_in_luma_samples;
    uint8_t bit_depth_luma_minus8;
    uint8_t bit_depth_chroma_minus8;
    uint8_t log2_max_pic_order_cnt_lsb_minus4;
    uint8_t sps_max_dec_pic_buffering_minus1;
    uint8_t sps_max_num_reorder_pics;
    uint8_t sps_max_latency_increase_plus1;
    uint8_t log2_min_luma_coding_block_size_minus3;
    uint8_t log2_diff_max_min_luma_coding_block_size;
    uint8_t log2_min_luma_transform_block_size_minus2;
    uint8_t log2_diff_max_min_luma_transform_block_size;
    uint8_t max_transform_hierarchy_depth_inter;
    uint8_t max_transform_hierarchy_depth_intra;
    uint8_t pcm_sample_bit_depth_luma_minus1;
    uint8_t pcm_sample_bit_depth_chroma_minus1;
    uint8_t log2_min_pcm_luma_coding_block_size_minus3;
    uint8_t log2_diff_max_min_pcm_luma_coding_block_size;
    uint8_t num_short_term_ref_pic_sets;
    uint8_t num_long_term_ref_pics_sps;
    uint8_t chroma_format_idc;
    uint8_t sps_max_sub_layers_minus1;
    uint8_t reserved[6];
    uint64_t flags;
};

#define V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED       (1ULL << 0)
#define V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT                   (1ULL << 1)
#define V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED              (1ULL << 2)
#define V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT                    (1ULL << 3)
#define V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED                (1ULL << 4)
#define V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED                (1ULL << 5)
#define V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED                   (1ULL << 6)
#define V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT   (1ULL << 7)
#define V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED                         (1ULL << 8)
#define V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED                       (1ULL << 9)
#define V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED             (1ULL << 10)
#define V4L2_HEVC_PPS_FLAG_TILES_ENABLED                         (1ULL << 11)
#define V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED           (1ULL << 12)
#define V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED      (1ULL << 13)
#define V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED (1ULL << 14)
#define V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED    (1ULL << 15)
#define V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER         (1ULL << 16)
#define V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT            (1ULL << 17)
#define V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT (1ULL << 18)
#define V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT     (1ULL << 19)
#define V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING                       (1ULL << 20)

struct v4l2_ctrl_hevc_pps {
    uint8_t pic_parameter_set_id;
    uint8_t num_extra_slice_header_bits;
    uint8_t num_ref_idx_l0_default_active_minus1;
    uint8_t num_ref_idx_l1_default_active_minus1;
    int8_t init_qp_minus26;
    uint8_t diff_cu_qp_delta_depth;
    int8_t pps_cb_qp_offset;
    int8_t pps_cr_qp_offset;
    uint8_t num_tile_columns_minus1;
    uint8_t num_tile_rows_minus1;
    uint8_t column_width_minus1[20];
    uint8_t row_height_minus1[22];
    int8_t pps_beta_offset_div2;
    int8_t pps_tc_offset_div2;
    uint8_t log2_parallel_merge_level_minus2;
    uint8_t reserved;
    uint64_t flags;
};

#define V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE 0x01
#define V4L2_HEVC_DPB_ENTRIES_NUM_MAX 16

struct v4l2_hevc_dpb_entry {
    uint64_t timestamp;
    uint8_t flags;
    uint8_t field_pic;
    uint16_t reserved;
    int32_t pic_order_cnt_val;
};

struct v4l2_hevc_pred_weight_table {
    int8_t delta_luma_weight_l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int8_t luma_offset_l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int8_t delta_chroma_weight_l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX][2];
    int8_t chroma_offset_l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX][2];
    int8_t delta_luma_weight_l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int8_t luma_offset_l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int8_t delta_chroma_weight_l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX][2];
    int8_t chroma_offset_l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX][2];
    uint8_t luma_log2_weight_denom;
    int8_t delta_chroma_log2_weight_denom;
};

#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA (1ULL << 0)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA (1ULL << 1)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED (1ULL << 2)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO (1ULL << 3)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT (1ULL << 4)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0 (1ULL << 5)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_USE_INTEGER_MV (1ULL << 6)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED (1ULL << 7)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED (1ULL << 8)
#define V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT (1ULL << 9)

struct v4l2_ctrl_hevc_slice_params {
    uint32_t bit_size;
    uint32_t data_byte_offset;
    uint32_t num_entry_point_offsets;
    uint8_t nal_unit_type;
    uint8_t nuh_temporal_id_plus1;
    uint8_t slice_type;
    uint8_t colour_plane_id;
    int32_t slice_pic_order_cnt;
    uint8_t num_ref_idx_l0_active_minus1;
    uint8_t num_ref_idx_l1_active_minus1;
    uint8_t collocated_ref_idx;
    uint8_t five_minus_max_num_merge_cand;
    int8_t slice_qp_delta;
    int8_t slice_cb_qp_offset;
    int8_t slice_cr_qp_offset;
    int8_t slice_act_y_qp_offset;
    int8_t slice_act_cb_qp_offset;
    int8_t slice_act_cr_qp_offset;
    int8_t slice_beta_offset_div2;
    int8_t slice_tc_offset_div2;
    uint8_t pic_struct;
    uint8_t reserved0[3];
    uint32_t slice_segment_addr;
    uint8_t ref_idx_l0[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint8_t ref_idx_l1[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint16_t short_term_ref_pic_set_size;
    uint16_t long_term_ref_pic_set_size;
    struct v4l2_hevc_pred_weight_table pred_weight_table;
    uint8_t reserved1[2];
    uint64_t flags;
};

#define V4L2_HEVC_DECODE_PARAM_FLAG_IRAP_PIC 0x1
#define V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC 0x2
#define V4L2_HEVC_DECODE_PARAM_FLAG_NO_OUTPUT_OF_PRIOR 0x4

struct v4l2_ctrl_hevc_decode_params {
    int32_t pic_order_cnt_val;
    uint16_t short_term_ref_pic_set_size;
    uint16_t long_term_ref_pic_set_size;
    uint8_t num_active_dpb_entries;
    uint8_t num_poc_st_curr_before;
    uint8_t num_poc_st_curr_after;
    uint8_t num_poc_lt_curr;
    uint8_t poc_st_curr_before[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint8_t poc_st_curr_after[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint8_t poc_lt_curr[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint8_t num_delta_pocs_of_ref_rps_idx;
    uint8_t reserved[3];
    struct v4l2_hevc_dpb_entry dpb[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    uint64_t flags;
};

struct v4l2_ctrl_hevc_scaling_matrix {
    uint8_t scaling_list_4x4[6][16];
    uint8_t scaling_list_8x8[6][64];
    uint8_t scaling_list_16x16[6][64];
    uint8_t scaling_list_32x32[2][64];
    uint8_t scaling_list_dc_coef_16x16[6];
    uint8_t scaling_list_dc_coef_32x32[2];
};

#define HEVC_PCM_EN(v) FIELD_PREP(BIT(12), !!(v))
#define HEVC_PCM_BD_LUMA(v) FIELD_PREP(GENMASK(11, 8), v)
#define HEVC_PCM_BD_CHROMA(v) FIELD_PREP(GENMASK(7, 4), v)
#define HEVC_PCM_CB_MIN_LUMA(v) FIELD_PREP(GENMASK(3, 2), v)
#define HEVC_PCM_CB_LUMA(v) FIELD_PREP(GENMASK(1, 0), v)
#define HEVC_UNK_ISM_EN(v) FIELD_PREP(BIT(9), !!(v))
#define HEVC_UNK_FLAG FIELD_PREP(BIT(3), 1)
#define HEVC_CTB_SIZE(v) FIELD_PREP(GENMASK(8, 3), v)
#define HEVC_MERGE_LV(v) FIELD_PREP(GENMASK(11, 9), v)
#define HEVC_FLAG_ENTROPY_EN(v) FIELD_PREP(BIT(12), !!(v))
#define HEVC_FLAG_TILES_EN(v) FIELD_PREP(BIT(13), !!(v))
#define HEVC_FLAG_TQB_EN(v) FIELD_PREP(BIT(14), !!(v))
#define HEVC_CU_QP_DD(v) FIELD_PREP(GENMASK(16, 15), v)
#define HEVC_FLAG_CU_QP_EN(v) FIELD_PREP(BIT(17), !!(v))
#define HEVC_FLAG_TSKIP_EN(v) FIELD_PREP(BIT(18), !!(v))
#define HEVC_FLAG_CI_PRED(v) FIELD_PREP(BIT(19), !!(v))
#define HEVC_FLAG_SDH_EN(v) FIELD_PREP(BIT(20), !!(v))
#define HEVC_FLAG_TMVP_EN(v) FIELD_PREP(BIT(21), !!(v))
#define HEVC_SCL_DIMS 0x127ffffu
#define HEVC_DMA_CONFIG BIT(26)
#define NEW_TILE_ID BIT(0)
#define NEW_SLICE BIT(1)

static inline uint32_t hevc_mv_color_size(uint32_t w, uint32_t h)
{
    return div_round_up(w, 64) * div_round_up(h, 64) * 256;
}

struct avd_hevc_tile_info {
    uint16_t col_width[22];
    uint16_t row_height[22];
    uint32_t col_bd[23];
    uint32_t row_bd[23];
    uint32_t* ctb_addr_rs_to_ts;
    uint32_t* tile_ids;
};

struct avd_hevc_run {
    const struct v4l2_ctrl_hevc_slice_params* sl;
    int num_slices;
    const struct v4l2_ctrl_hevc_decode_params* decode;
    const struct v4l2_ctrl_hevc_sps* sps;
    const struct v4l2_ctrl_hevc_pps* pps;
    const struct v4l2_ctrl_hevc_scaling_matrix* scaling_matrix;
    const uint32_t* entry_point_offsets;
    int num_entry_point_offsets;
    struct { uint64_t mv_color; } addresses;
    uint64_t coded_in, y_out, uv_out, comp_out;
    struct avd_hevc_tile_info tile_info;
    struct avd_frame_slot* dst;
};

struct hevc_dpb_sw {
    bool used;
    bool long_term;
    int32_t poc;
    uint64_t ts;
    int slot;
};

struct hevc_state {
    struct v4l2_ctrl_hevc_scaling_matrix scaling;
    struct hevc_dpb_sw dpb[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int dpb_count;
    uint32_t* ctb_rs_to_ts;
    uint32_t* tile_ids;
    uint32_t tile_cap;
};

static int avd_buf_ensure(struct avd_ctx* ctx, struct avd_buf* buf, uint32_t size,
        const char* name)
{
    if (buf->cpu && buf->size >= size) {
        memset(buf->cpu, 0, size);
        return 0;
    }
    if (buf->cpu)
        avd_dma_free(ctx, buf);
    if (avd_dma_alloc(ctx, buf, size, name) != 0)
        return -1;
    memset(buf->cpu, 0, buf->size);
    return 0;
}

static void hevc_stream_refs(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_decode_params* decode = run->decode;
    const struct v4l2_ctrl_hevc_slice_params* sl = &run->sl[0];

    push_inst(ctx, HEVC_DMA_CONFIG);
    push_address(ctx, ctx->bank.mv_above_info.iova);
    push_address(ctx, run->addresses.mv_color);
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_inst(ctx, 0);
    push_inst(ctx, 0);

    for (int i = 0; i < decode->num_active_dpb_entries; i++) {
        const struct v4l2_hevc_dpb_entry* dpb = &decode->dpb[i];
        struct avd_frame_slot* ref = find_slot_serial(ctx, dpb->timestamp);
        if (!ref) {
            printf("avd: hevc ref ts %llu not found\n",
                    (unsigned long long)dpb->timestamp);
            ctx->job.overflow = true;
            return;
        }
        uint64_t comp_addr = ref->buf.iova + ctx->comp.start_offset;
        push_inst(ctx, AVD_REF_NUM(decode->num_active_dpb_entries - 1) |
                AVD_REF_FLAG_CONST |
                AVD_REF_FLAG_LONG(dpb->flags &
                    V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE) |
                AVD_REF_DELTA_POC(sl->slice_pic_order_cnt -
                    dpb->pic_order_cnt_val));
        push_comp(ctx, comp_addr, ctx->comp.offsets);
    }
}

static void hevc_set_scaling_lists(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_scaling_matrix* s = run->scaling_matrix;
    int i, j, k;
    const uint8_t (*dc16)[3] = (const uint8_t (*)[3])s->scaling_list_dc_coef_16x16;
    const uint8_t (*sc4)[4][4] = (const uint8_t (*)[4][4])s->scaling_list_4x4;
    const uint8_t (*sc8)[2][4][8] = (const uint8_t (*)[2][4][8])s->scaling_list_8x8;
    const uint8_t (*sc16)[2][4][8] = (const uint8_t (*)[2][4][8])s->scaling_list_16x16;
    const uint8_t (*sc32)[2][4][8] = (const uint8_t (*)[2][4][8])s->scaling_list_32x32;

    push_inst(ctx, HEVC_SCL_DIMS);
    for (i = 0; i < 2; i++)
        push_inst(ctx, AVD_SCALING_I2(dc16[i][0]) |
                AVD_SCALING_I1(dc16[i][1]) | AVD_SCALING_I0(dc16[i][2]));
    for (i = 0; i < 2; i++)
        push_inst(ctx, AVD_SCALING_I2(s->scaling_list_dc_coef_32x32[i]));
    for (i = 0; i < 6; i++)
        for (j = 0; j < 4; j++)
            push_inst(ctx, AVD_SCALING_I3(sc4[i][0][j]) |
                    AVD_SCALING_I2(sc4[i][1][j]) |
                    AVD_SCALING_I1(sc4[i][2][j]) |
                    AVD_SCALING_I0(sc4[i][3][j]));
    for (i = 0; i < 6; i++)
        for (j = 0; j < 2; j++)
            for (k = 0; k < 8; k++)
                push_inst(ctx, AVD_SCALING_I3(sc8[i][j][0][k]) |
                        AVD_SCALING_I2(sc8[i][j][1][k]) |
                        AVD_SCALING_I1(sc8[i][j][2][k]) |
                        AVD_SCALING_I0(sc8[i][j][3][k]));
    for (i = 0; i < 6; i++)
        for (j = 0; j < 2; j++)
            for (k = 0; k < 8; k++)
                push_inst(ctx, AVD_SCALING_I3(sc16[i][j][0][k]) |
                        AVD_SCALING_I2(sc16[i][j][1][k]) |
                        AVD_SCALING_I1(sc16[i][j][2][k]) |
                        AVD_SCALING_I0(sc16[i][j][3][k]));
    for (i = 0; i < 2; i++)
        for (j = 0; j < 2; j++)
            for (k = 0; k < 8; k++)
                push_inst(ctx, AVD_SCALING_I3(sc32[i][j][0][k]) |
                        AVD_SCALING_I2(sc32[i][j][1][k]) |
                        AVD_SCALING_I1(sc32[i][j][2][k]) |
                        AVD_SCALING_I0(sc32[i][j][3][k]));
}

static void hevc_set_flags(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_decode_params* decode = run->decode;
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    uint32_t log2_ctb_size = sps->log2_min_luma_coding_block_size_minus3 +
        sps->log2_diff_max_min_luma_coding_block_size;

    push_inst(ctx, HEVC_PCM_EN(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED) |
            HEVC_PCM_BD_LUMA(sps->pcm_sample_bit_depth_luma_minus1) |
            HEVC_PCM_BD_CHROMA(sps->pcm_sample_bit_depth_chroma_minus1) |
            HEVC_PCM_CB_MIN_LUMA(sps->log2_min_pcm_luma_coding_block_size_minus3) |
            HEVC_PCM_CB_LUMA(sps->log2_diff_max_min_pcm_luma_coding_block_size +
                sps->log2_min_pcm_luma_coding_block_size_minus3));
    push_inst(ctx, HEVC_UNK_FLAG |
            HEVC_UNK_ISM_EN(sps->flags &
                V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED));
    push_inst(ctx, HEVC_CTB_SIZE(log2_ctb_size) |
            HEVC_MERGE_LV(pps->log2_parallel_merge_level_minus2) |
            HEVC_FLAG_ENTROPY_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED) |
            HEVC_FLAG_TILES_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_TILES_ENABLED) |
            HEVC_FLAG_TQB_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED) |
            HEVC_CU_QP_DD(log2_ctb_size - pps->diff_cu_qp_delta_depth) |
            HEVC_FLAG_CU_QP_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED) |
            HEVC_FLAG_TSKIP_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED) |
            HEVC_FLAG_CI_PRED(pps->flags &
                V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED) |
            HEVC_FLAG_SDH_EN(pps->flags &
                V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED) |
            HEVC_FLAG_TMVP_EN(!(decode->flags &
                    V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC) &&
                (sps->flags & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED)));
    push_inst(ctx, AVD_HDR_H26X_QP_OFFSET_CB(pps->pps_cb_qp_offset) |
            AVD_HDR_H26X_QP_OFFSET_CR(pps->pps_cr_qp_offset));
    for (int i = 0; i < 6; i++)
        push_inst(ctx, 0);
}

static void hevc_set_header(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    uint32_t width = sps->pic_width_in_luma_samples;
    uint32_t height = sps->pic_height_in_luma_samples;
    uint32_t dma_config = HEVC_DMA_CONFIG;
    bool is_intra = run->sl[0].slice_type == V4L2_HEVC_SLICE_TYPE_I;
    bool tiles = pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED;

    push_inst(ctx, AVD_OP_HDR | AVD_OP_HDR_FLAG_DECOMP(ctx->decomp) |
            AVD_OP_HDR_FLAG_INTRA(is_intra) | AVD_OP_HDR_CONST |
            AVD_OP_HDR_FLAG_PIPE_STATE(1));
    push_inst(ctx, AVD_HDR_CODEC_MODE(0)); /* HEVC */
    push_inst(ctx, AVD_HDR_HEIGHT(height - 1) | AVD_HDR_WIDTH(width - 1));
    push_inst(ctx, 0);
    push_inst(ctx, AVD_HDR_HEIGHT((height - 1) >> 3) |
            AVD_HDR_WIDTH((width - 1) >> 3));
    push_inst(ctx, AVD_HDR_COMMON_CHROMA_FORMAT(sps->chroma_format_idc) |
            AVD_HDR_COMMON_BIT_DEPTH_C(sps->bit_depth_chroma_minus8) |
            AVD_HDR_COMMON_BIT_DEPTH_L(sps->bit_depth_luma_minus8) |
            AVD_HDR_COMMON_MIN_LUMA_CBS(
                sps->log2_min_luma_coding_block_size_minus3) |
            AVD_HDR_COMMON_LUMA_CBS(
                sps->log2_diff_max_min_luma_coding_block_size +
                sps->log2_min_luma_coding_block_size_minus3) |
            AVD_HDR_COMMON_LUMA_TBS(
                sps->log2_diff_max_min_luma_transform_block_size +
                sps->log2_min_luma_transform_block_size_minus2) |
            AVD_HDR_COMMON_MIN_LUMA_TBS(
                sps->log2_min_luma_transform_block_size_minus2) |
            AVD_HDR_COMMON_TR_INTER(sps->max_transform_hierarchy_depth_inter) |
            AVD_HDR_COMMON_TR_INTRA(sps->max_transform_hierarchy_depth_intra) |
            AVD_HDR_COMMON_FLAG0(sps->flags & V4L2_HEVC_SPS_FLAG_AMP_ENABLED));
    hevc_set_flags(ctx, run);
    push_inst(ctx, AVD_HDR_FEAT_H26X | AVD_HDR_FEAT_COMMON |
            AVD_HDR_FEAT_PIPE_STATE_EN(1));
    push_inst(ctx, dma_config);
    push_inst(ctx, 0);
    push_inst(ctx, dma_config);
    push_inst(ctx, dma_config);
    push_address(ctx, ctx->bank.pipe_state.iova);
    push_address(ctx, ctx->bank.ip_above.iova);
    push_address(ctx, ctx->bank.lf_above.iova);
    push_address(ctx, ctx->bank.lf_above_info.iova);
    if (tiles) {
        push_address(ctx, ctx->bank.lf_left.iova);
        push_address(ctx, ctx->bank.lf_left_info.iova);
        push_address(ctx, 0);
        push_address(ctx, ctx->bank.az_above.iova);
        push_address(ctx, ctx->bank.sw_left.iova);
    } else {
        push_address(ctx, 0);
        push_address(ctx, 0);
        push_address(ctx, 0);
        push_address(ctx, ctx->bank.az_above.iova);
        push_address(ctx, 0);
    }
    push_inst(ctx, 0);
    push_comp(ctx, run->comp_out, ctx->comp.offsets);
    push_address(ctx, 0);
    uint32_t bytesperline = ctx->stride;
    push_address(ctx, run->y_out);
    push_inst(ctx, bytesperline);
    push_address(ctx, run->uv_out);
    push_inst(ctx, bytesperline);
    push_inst(ctx, 0);
    push_inst(ctx, AVD_HDR_HEIGHT(height - 1) | AVD_HDR_WIDTH(width - 1));
    if (!is_intra)
        hevc_stream_refs(ctx, run);
    if (sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED)
        hevc_set_scaling_lists(ctx, run);
    else
        push_inst(ctx, 0);
}

static bool hevc_slice_weighted(const struct v4l2_ctrl_hevc_pps* pps,
        const struct v4l2_ctrl_hevc_slice_params* sl)
{
    return ((pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED) &&
            sl->slice_type == V4L2_HEVC_SLICE_TYPE_P) ||
           ((pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED) &&
            sl->slice_type == V4L2_HEVC_SLICE_TYPE_B);
}

static void hevc_stream_weights(struct avd_ctx* ctx, struct avd_hevc_run* run,
        const struct v4l2_ctrl_hevc_slice_params* sl)
{
    const struct v4l2_hevc_pred_weight_table* pred = &sl->pred_weight_table;
    bool has_weights = hevc_slice_weighted(run->pps, sl);
    if (!has_weights) {
        push_inst(ctx, AVD_OP_WEIGHTS_HDR);
        return;
    }
    uint8_t chroma_denom = (uint8_t)(pred->luma_log2_weight_denom +
            pred->delta_chroma_log2_weight_denom);
    push_inst(ctx, AVD_OP_WEIGHTS_HDR | AVD_OP_WEIGHTS_HDR_FLAG0(has_weights) |
            AVD_OP_WEIGHTS_HDR_LUMA(pred->luma_log2_weight_denom) |
            AVD_OP_WEIGHTS_HDR_CHROMA(chroma_denom));
    int luma_denom = 1 << pred->luma_log2_weight_denom;
    int chroma_denom_v = 1 << chroma_denom;
    for (int y = 0; y < 2; y++) {
        if (y == 1 && sl->slice_type != V4L2_HEVC_SLICE_TYPE_B)
            break;
        const int8_t* luma_offsets = y == 0 ? pred->luma_offset_l0 : pred->luma_offset_l1;
        const int8_t* delta_luma = y == 0 ? pred->delta_luma_weight_l0 :
            pred->delta_luma_weight_l1;
        const int8_t (*chroma_offsets)[2] = y == 0 ?
            (const int8_t (*)[2])pred->chroma_offset_l0 :
            (const int8_t (*)[2])pred->chroma_offset_l1;
        const int8_t (*delta_chroma)[2] = y == 0 ?
            (const int8_t (*)[2])pred->delta_chroma_weight_l0 :
            (const int8_t (*)[2])pred->delta_chroma_weight_l1;
        int to = y == 0 ? sl->num_ref_idx_l0_active_minus1 :
            sl->num_ref_idx_l1_active_minus1;
        for (int i = 0; i < to + 1; i++) {
            if (delta_luma[i] != 0 || luma_offsets[i] != 0) {
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(1) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(delta_luma[i] + luma_denom));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(luma_offsets[i]));
            }
            if (delta_chroma[i][0] != 0 || chroma_offsets[i][0] != 0 ||
                    delta_chroma[i][1] != 0 || chroma_offsets[i][1] != 0) {
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(2) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(delta_chroma[i][0] + chroma_denom_v));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(chroma_offsets[i][0]));
                push_inst(ctx, AVD_OP_WEIGHTS | AVD_OP_WEIGHTS_IDENT(3) |
                        AVD_OP_WEIGHTS_LIST_IDX(y) |
                        AVD_OP_WEIGHTS_INDEX(i) |
                        AVD_OP_WEIGHTS_WEIGHT(delta_chroma[i][1] + chroma_denom_v));
                push_inst(ctx, AVD_OP_OFFSETS |
                        AVD_OP_OFFSETS_OFFSET(chroma_offsets[i][1]));
            }
        }
    }
}

static void hevc_stream_slice_dqtblk(struct avd_ctx* ctx, struct avd_hevc_run* run,
        const struct v4l2_ctrl_hevc_slice_params* sl)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    push_inst(ctx, AVD_OP_QP |
            AVD_OP_QP_VAL(pps->init_qp_minus26 + 26 + sl->slice_qp_delta) |
            AVD_OP_QP_CB_OFF(pps->pps_cb_qp_offset + sl->slice_cb_qp_offset) |
            AVD_OP_QP_CR_OFF(pps->pps_cr_qp_offset + sl->slice_cr_qp_offset));
    push_inst(ctx, AVD_OP_DBLK |
            AVD_OP_DBLK_FLAG_SAO_CHROMA(sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA) |
            AVD_OP_DBLK_FLAG_SAO_LUMA(sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA) |
            AVD_OP_DBLK_OFF0(sl->slice_tc_offset_div2) |
            AVD_OP_DBLK_OFF1(sl->slice_beta_offset_div2) |
            AVD_OP_DBLK_FLAG_EN(!(sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED) &&
                ((sps->flags & V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED) ||
                 (sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA) ||
                 (pps->flags & (V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED |
                                V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)))) |
            AVD_OP_DBLK_FLAG_FULL_EN(sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED) |
            AVD_OP_DBLK_FLAG_TILES_EN(!(pps->flags &
                V4L2_HEVC_PPS_FLAG_TILES_ENABLED) ||
                (pps->flags & V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED)) |
            AVD_OP_DBLK_FLAG_PCM_EN((sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED) &&
                !(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED)));

    if (sl->slice_type == V4L2_HEVC_SLICE_TYPE_B ||
            sl->slice_type == V4L2_HEVC_SLICE_TYPE_P) {
        for (int i = 0; i < sl->num_ref_idx_l0_active_minus1 + 1; i++)
            push_inst(ctx, AVD_OP_REF | AVD_OP_REF_LIST_IDX(0) |
                    AVD_OP_REF_LOOP_IDX(i) | AVD_OP_REF_DBP_IDX(sl->ref_idx_l0[i]));
        if (sl->slice_type == V4L2_HEVC_SLICE_TYPE_B)
            for (int i = 0; i < sl->num_ref_idx_l1_active_minus1 + 1; i++)
                push_inst(ctx, AVD_OP_REF | AVD_OP_REF_LIST_IDX(1) |
                        AVD_OP_REF_LOOP_IDX(i) | AVD_OP_REF_DBP_IDX(sl->ref_idx_l1[i]));
        hevc_stream_weights(ctx, run, sl);
    }
}

static void hevc_stream_slice_mv(struct avd_ctx* ctx, struct avd_hevc_run* run,
        const struct v4l2_ctrl_hevc_slice_params* sl, bool is_first)
{
    const struct v4l2_ctrl_hevc_decode_params* decode = run->decode;
    if (sl->slice_type == V4L2_HEVC_SLICE_TYPE_I) {
        push_inst(ctx, AVD_OP_SL_REF | AVD_OP_SL_REF_SLICE_I(1));
        return;
    }
    const uint8_t* ref_list = sl->slice_type == V4L2_HEVC_SLICE_TYPE_P ? sl->ref_idx_l0 :
        ((sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0) ?
            sl->ref_idx_l0 : sl->ref_idx_l1);
    uint8_t col = ref_list[sl->collocated_ref_idx];
    bool col_in_dpb = col < decode->num_active_dpb_entries;
    struct avd_frame_slot* ref = col_in_dpb ?
        find_slot_serial(ctx, decode->dpb[col].timestamp) : NULL;
    bool ref_valid = col_in_dpb && ref &&
        !(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT) &&
        (sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED) &&
        is_first && !ref->h264_intra;
    push_inst(ctx, AVD_OP_SL_REF |
            AVD_OP_SL_REF_MAX_MERGE(5 - sl->five_minus_max_num_merge_cand) |
            AVD_OP_SL_REF_FLAG_CABAC(sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT) |
            AVD_OP_SL_REF_FLAG0((sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED) &&
                !(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0)) |
            AVD_OP_SL_REF_FLAG1(sl->slice_type == V4L2_HEVC_SLICE_TYPE_B &&
                !(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO)) |
            AVD_OP_SL_REF_FLAG2((sl->flags &
                V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED) ||
                (sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT)) |
            AVD_OP_SL_REF_NUM_L0(sl->num_ref_idx_l0_active_minus1) |
            AVD_OP_SL_REF_NUM_L1(sl->num_ref_idx_l1_active_minus1) |
            AVD_OP_SL_REF_SLICE_P(sl->slice_type == V4L2_HEVC_SLICE_TYPE_P) |
            AVD_OP_SL_REF_SLICE_B(ref_valid));
    if (ref_valid) {
        uint32_t mv_len = hevc_mv_color_size(ctx->width, ctx->height);
        uint64_t mv_off = (ctx->frame_size >= mv_len) ?
            (ctx->frame_size - mv_len) : 0;
        mv_off &= ~255ULL;
        push_address(ctx, ref->buf.iova + mv_off);
    }
}

static void hevc_set_slice(struct avd_ctx* ctx, struct avd_hevc_run* run,
        const struct v4l2_ctrl_hevc_slice_params* sl, uint32_t size,
        uint32_t offset, uint32_t flags)
{
    uint64_t slc_addr = run->coded_in + offset + sl->data_byte_offset;
    push_coded_data(ctx, slc_addr, flags);
    push_inst(ctx, size);
}

static uint32_t hevc_submit_slice_segment(struct avd_ctx* ctx,
        struct avd_hevc_run* run, const struct v4l2_ctrl_hevc_slice_params* sl,
        int row, int col, uint32_t col_bd[23], uint32_t row_bd[23],
        uint32_t pic_in_cts_width, uint32_t pic_in_cts_height, bool first_slice,
        bool hflip, bool vflip, uint32_t coded_flags, uint32_t last_tile_block)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    uint32_t tb_x = 0, tb_y = 0, tile_block = 0, tile_boundary = 0;
    if (coded_flags & NEW_SLICE) {
        tb_x = sl->slice_segment_addr % pic_in_cts_width;
        tb_y = sl->slice_segment_addr / pic_in_cts_width;
        tile_block = AVD_OP_SL_LOC_Y(tb_y) | AVD_OP_SL_LOC_X(tb_x);
        if (!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT))
            last_tile_block = tile_block;
        push_inst(ctx, AVD_OP_SL_LOC | last_tile_block);
        hevc_stream_slice_dqtblk(ctx, run, sl);
    } else {
        tile_boundary = AVD_OP_SL_LOC_Y(row_bd[row]) | AVD_OP_SL_LOC_X(col_bd[col]);
    }
    if (coded_flags & NEW_TILE_ID) {
        push_inst(ctx, AVD_OP_SL_DIM_START |
                (coded_flags & NEW_SLICE ? tile_block : tile_boundary));
        if (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED)
            push_inst(ctx, ((hflip ? 4 : 0) | (vflip ? 8 : 0)) << 28 |
                    AVD_SL_DIM_END_COL(col) |
                    AVD_SL_DIM_END_Y(row_bd[row + 1] - 1) |
                    AVD_SL_DIM_END_X(col_bd[col + 1] - 1));
        else
            push_inst(ctx, AVD_SL_DIM_END_Y(pic_in_cts_height - 1) |
                    AVD_SL_DIM_END_X(pic_in_cts_width - 1));
    }
    if (coded_flags & NEW_SLICE)
        hevc_stream_slice_mv(ctx, run, sl, first_slice);
    push_inst(ctx, AVD_SL_DIM_END_COL(1) |
            (coded_flags & NEW_SLICE ? tile_block : tile_boundary));
    return last_tile_block;
}

static void hevc_compute_tiles_uniform(struct avd_hevc_run* run,
        uint16_t pic_in_cts_width, uint16_t pic_in_cts_height,
        uint16_t* column_width, uint16_t* row_height)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    for (int i = 0; i < pps->num_tile_columns_minus1 + 1; i++)
        column_width[i] = (uint16_t)(((i + 1) * pic_in_cts_width) /
                (pps->num_tile_columns_minus1 + 1) -
                (i * pic_in_cts_width) / (pps->num_tile_columns_minus1 + 1));
    for (int i = 0; i < pps->num_tile_rows_minus1 + 1; i++)
        row_height[i] = (uint16_t)(((i + 1) * pic_in_cts_height) /
                (pps->num_tile_rows_minus1 + 1) -
                (i * pic_in_cts_height) / (pps->num_tile_rows_minus1 + 1));
}

static void hevc_compute_tiles_non_uniform(struct avd_hevc_run* run,
        uint16_t pic_in_cts_width, uint16_t pic_in_cts_height,
        uint16_t* column_width, uint16_t* row_height)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    uint32_t sum = 0;
    int i;
    for (i = 0; i < pps->num_tile_columns_minus1; i++) {
        column_width[i] = pps->column_width_minus1[i] + 1;
        sum += column_width[i];
    }
    column_width[i] = pic_in_cts_width - sum;
    sum = 0;
    for (i = 0; i < pps->num_tile_rows_minus1; i++) {
        row_height[i] = pps->row_height_minus1[i] + 1;
        sum += row_height[i];
    }
    row_height[i] = pic_in_cts_height - sum;
}

static void hevc_compute_bd(struct avd_hevc_run* run, uint32_t* col_bd,
        uint32_t* row_bd, uint16_t* column_width, uint16_t* row_height)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    int i;
    for (col_bd[0] = 0, i = 0; i <= pps->num_tile_columns_minus1; i++)
        col_bd[i + 1] = col_bd[i] + column_width[i];
    for (row_bd[0] = 0, i = 0; i <= pps->num_tile_rows_minus1; i++)
        row_bd[i + 1] = row_bd[i] + row_height[i];
}

static void hevc_compute_rs_to_ts(struct avd_hevc_run* run, uint32_t pic_in_ctbs_size,
        uint32_t pic_in_ctbs_width, uint32_t* col_bd, uint32_t* row_bd,
        uint16_t* col_width, uint16_t* row_height, uint32_t* ctb_addr_rs_to_ts)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    int i, j, tb_x, tb_y, tile_x = 0, tile_y = 0;
    for (uint32_t rs = 0; rs < pic_in_ctbs_size; rs++) {
        tb_x = rs % pic_in_ctbs_width;
        tb_y = rs / pic_in_ctbs_width;
        for (i = 0; i <= pps->num_tile_columns_minus1; i++)
            if (tb_x >= col_bd[i]) tile_x = i;
        for (j = 0; j <= pps->num_tile_rows_minus1; j++)
            if (tb_y >= row_bd[j]) tile_y = j;
        uint32_t ts = 0;
        for (i = 0; i < tile_x; i++)
            ts += row_height[tile_y] * col_width[i];
        for (j = 0; j < tile_y; j++)
            ts += pic_in_ctbs_width * row_height[j];
        ts += (tb_y - row_bd[tile_y]) * col_width[tile_x] + tb_x - col_bd[tile_x];
        ctb_addr_rs_to_ts[rs] = ts;
    }
}

static void hevc_compute_tile_ids(struct avd_hevc_run* run, uint32_t pic_in_ctbs_size,
        uint32_t pic_in_ctbs_width, uint32_t* col_bd, uint32_t* row_bd,
        uint32_t* ctb_addr_rs_to_ts, uint32_t* tile_ids)
{
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    int j, i, y, x;
    uint32_t tile_idx = 0;
    for (j = 0; j <= pps->num_tile_rows_minus1; j++)
        for (i = 0; i <= pps->num_tile_columns_minus1; i++, tile_idx++)
            for (y = row_bd[j]; y < row_bd[j + 1]; y++)
                for (x = col_bd[i]; x < col_bd[i + 1]; x++) {
                    uint32_t rs = y * pic_in_ctbs_width + x;
                    if (rs >= pic_in_ctbs_size)
                        continue;
                    uint32_t ts = ctb_addr_rs_to_ts[rs];
                    if (ts < pic_in_ctbs_size)
                        tile_ids[ts] = tile_idx;
                }
}

static int hevc_compute_tiles(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    struct avd_hevc_tile_info* ti = &run->tile_info;
    bool tiles = pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED;
    uint32_t log2_min_cb = sps->log2_min_luma_coding_block_size_minus3 + 3;
    uint32_t max_cu = 1u << (sps->log2_diff_max_min_luma_coding_block_size + log2_min_cb);
    uint32_t width = sps->pic_width_in_luma_samples;
    uint32_t height = sps->pic_height_in_luma_samples;
    uint32_t ctb_w = (width + max_cu - 1) / max_cu;
    uint32_t ctb_h = (height + max_cu - 1) / max_cu;
    uint32_t ctb_size = ctb_w * ctb_h;
    memset(ti, 0, sizeof(*ti));
    if (!tiles) {
        ti->col_width[0] = ctb_w;
        ti->row_height[0] = ctb_h;
        return 0;
    }
    struct hevc_state* hs = (struct hevc_state*)ctx->hevc_state;
    if (!hs)
        return -1;
    if (hs->tile_cap < ctb_size) {
        uint32_t* a = (uint32_t*)realloc(hs->ctb_rs_to_ts, ctb_size * sizeof(uint32_t));
        if (!a) return -1;
        hs->ctb_rs_to_ts = a;
        uint32_t* b = (uint32_t*)realloc(hs->tile_ids, ctb_size * sizeof(uint32_t));
        if (!b) return -1;
        hs->tile_ids = b;
        hs->tile_cap = ctb_size;
    }
    memset(hs->tile_ids, 0, ctb_size * sizeof(uint32_t));
    ti->ctb_addr_rs_to_ts = hs->ctb_rs_to_ts;
    ti->tile_ids = hs->tile_ids;
    if (pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING)
        hevc_compute_tiles_uniform(run, ctb_w, ctb_h, ti->col_width, ti->row_height);
    else
        hevc_compute_tiles_non_uniform(run, ctb_w, ctb_h, ti->col_width, ti->row_height);
    hevc_compute_bd(run, ti->col_bd, ti->row_bd, ti->col_width, ti->row_height);
    hevc_compute_rs_to_ts(run, ctb_size, ctb_w, ti->col_bd, ti->row_bd,
            ti->col_width, ti->row_height, ti->ctb_addr_rs_to_ts);
    hevc_compute_tile_ids(run, ctb_size, ctb_w, ti->col_bd, ti->row_bd,
            ti->ctb_addr_rs_to_ts, ti->tile_ids);
    return 0;
}

static int hevc_alloc_scratch(struct avd_ctx* ctx, struct avd_hevc_run* run)
{
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    struct avd_hevc_tile_info* ti = &run->tile_info;
    int cols = pps->num_tile_columns_minus1 + 1;
    int rows = pps->num_tile_rows_minus1 + 1;
    int bit_depth = sps->bit_depth_chroma_minus8 > sps->bit_depth_luma_minus8 ?
        sps->bit_depth_chroma_minus8 : sps->bit_depth_luma_minus8;
    bit_depth += 8;
    uint32_t w = sps->pic_width_in_luma_samples;
    int log2_min_cb = sps->log2_min_luma_coding_block_size_minus3 + 3;
    int max_cu = 1 << (sps->log2_diff_max_min_luma_coding_block_size + log2_min_cb);
    int max_col = 0, max_row = 0;
    for (int i = 0; i < cols; i++)
        if (ti->col_width[i] > max_col) max_col = ti->col_width[i];
    for (int i = 0; i < rows; i++)
        if (ti->row_height[i] > max_row) max_row = ti->row_height[i];
    struct avd_bank* b = &ctx->bank;
    if (avd_buf_ensure(ctx, &b->ip_above,
                ((uint32_t)(max_col * max_cu) / 4) * (uint32_t)bit_depth,
                "hevc_ip_above") != 0 ||
        avd_buf_ensure(ctx, &b->mv_above_info,
                ((uint32_t)(max_col * max_cu) / 16) * 20,
                "hevc_mv_above") != 0 ||
        avd_buf_ensure(ctx, &b->lf_above,
                div_round_up(w, 16) * (uint32_t)bit_depth * 16 +
                (uint32_t)(cols - 1) * 256,
                "hevc_lf_above") != 0 ||
        avd_buf_ensure(ctx, &b->lf_above_info,
                div_round_up(w + 7, 16) * 36 + (uint32_t)cols * 128,
                "hevc_lf_above_info") != 0)
        return -1;
    if (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) {
        uint32_t th = (uint32_t)max_row * (uint32_t)max_cu;
        uint32_t lf_left = (th / 16 + 1) * 18 * (uint32_t)bit_depth;
        uint32_t lf_left_info = (th / 4) * 9;
        uint32_t az_above = div_round_up(w, 64) * 18 * (uint32_t)bit_depth +
            (uint32_t)(cols - 1) * 128;
        uint32_t sw_left = (th / 4) * 27 * (uint32_t)bit_depth;
        if (avd_buf_ensure(ctx, &b->lf_left, lf_left, "hevc_lf_left") != 0 ||
            avd_buf_ensure(ctx, &b->lf_left_info, lf_left_info, "hevc_lf_left_info") != 0 ||
            avd_buf_ensure(ctx, &b->az_above, az_above, "hevc_az_above") != 0 ||
            avd_buf_ensure(ctx, &b->sw_left, sw_left, "hevc_sw_left") != 0)
            return -1;
    } else {
        if (avd_buf_ensure(ctx, &b->az_above,
                    div_round_up(w + 7, 16) * 4 * (uint32_t)bit_depth,
                    "hevc_az_above") != 0)
            return -1;
    }
    return 0;
}

static int hevc_stream_slices(struct avd_ctx* ctx, struct avd_hevc_run* run, int* submit_num)
{
    const struct v4l2_ctrl_hevc_sps* sps = run->sps;
    const struct v4l2_ctrl_hevc_pps* pps = run->pps;
    const struct v4l2_ctrl_hevc_slice_params* sl;
    struct avd_hevc_tile_info* tile_info = &run->tile_info;
    bool tiles_enabled = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
    bool first_slice, first_segment;
    bool hflip, vflip;
    int slice_segment_offset, entry_point_idx = 0, pos = 0, offset = 0;
    int row, col, i, s, to;
    int slice_flag, size, new_offset;
    int tile_id, last_tile_id;
    uint16_t log2_min_cb_size = sps->log2_min_luma_coding_block_size_minus3 + 3;
    uint32_t width = sps->pic_width_in_luma_samples;
    uint32_t height = sps->pic_height_in_luma_samples;
    int32_t max_cu_width = 1 << (sps->log2_diff_max_min_luma_coding_block_size + log2_min_cb_size);
    int pic_in_ctbs_width = (width + max_cu_width - 1) / max_cu_width;
    int pic_in_ctbs_height = (height + max_cu_width - 1) / max_cu_width;
    uint32_t num_cols = pps->num_tile_columns_minus1 + 1;
    uint32_t last_tile_block = 0;
    struct { int32_t q1_col, q1_row; uint32_t ctx_col, ctx_row; } last = { -1, -1, 0, 0 };

    for (s = 0; s < run->num_slices; s++) {
        sl = &run->sl[s];
        slice_segment_offset = 0;
        to = tiles_enabled ? (int)sl->num_entry_point_offsets + 1 : 1;
        if (tiles_enabled &&
                (int)sl->num_entry_point_offsets + entry_point_idx >
                run->num_entry_point_offsets) {
            printf("avd: hevc too few entry points\n");
            return -1;
        }
        for (i = 0; i < to; i++) {
            first_segment = i == 0;
            first_slice = s == 0;
            ctx->job.num++;
            if (tiles_enabled && to > 1) {
                if ((uint32_t)i < sl->num_entry_point_offsets) {
                    size = (int)run->entry_point_offsets[entry_point_idx++];
                    new_offset = size;
                } else {
                    size = (int)(sl->bit_size / 8 - sl->data_byte_offset -
                            (uint32_t)slice_segment_offset);
                    new_offset = size + (int)sl->data_byte_offset;
                }
            } else {
                size = (int)(sl->bit_size / 8 - sl->data_byte_offset);
                new_offset = size + (int)sl->data_byte_offset;
            }
            if (tiles_enabled) {
                tile_id = (int)tile_info->tile_ids[
                    tile_info->ctb_addr_rs_to_ts[sl->slice_segment_addr]];
                last_tile_id = first_slice ? -1 :
                    (int)tile_info->tile_ids[tile_info->ctb_addr_rs_to_ts[
                        run->sl[s - 1].slice_segment_addr]];
            } else {
                tile_id = 0;
                last_tile_id = first_slice ? -1 : 0;
            }
            slice_flag = 0;
            if (first_slice || tile_id != last_tile_id || !first_segment)
                slice_flag |= NEW_TILE_ID;
            if (first_segment)
                slice_flag |= NEW_SLICE;
            vflip = false;
            hflip = false;
            row = pos / num_cols;
            col = pos % num_cols;
            if (slice_flag & NEW_TILE_ID) {
                if ((col >= (int)last.ctx_col && row > (int)last.ctx_row) ||
                        (col <= last.q1_col && row > last.q1_row))
                    vflip = true;
                if (!(slice_flag & NEW_SLICE)) {
                    if (row && row == (int)last.ctx_row + 1) {
                        hflip = true;
                        if (!vflip) {
                            last.q1_row = row;
                            last.q1_col = col;
                        }
                    }
                } else {
                    last.ctx_row = (uint32_t)row;
                    last.ctx_col = (uint32_t)col;
                    last.q1_row = -1;
                    last.q1_col = -1;
                }
            }
            hevc_set_slice(ctx, run, sl, (uint32_t)size,
                    (uint32_t)(offset + slice_segment_offset),
                    (uint32_t)(sl->flags &
                        V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT ?
                        slice_flag & ~NEW_SLICE : slice_flag) << 13);
            last_tile_block = hevc_submit_slice_segment(ctx, run, sl, row, col,
                    tile_info->col_bd, tile_info->row_bd,
                    (uint32_t)pic_in_ctbs_width, (uint32_t)pic_in_ctbs_height,
                    first_slice, hflip, vflip, (uint32_t)slice_flag, last_tile_block);
            if (slice_flag & NEW_TILE_ID)
                pos++;
            slice_segment_offset += new_offset;
        }
        offset += (int)(sl->bit_size / 8);
    }
    *submit_num = pos;
    return 0;
}

/* ------------------------------------------------------------------ */
/* HEVC parser/mapping/decoder                                         */
/* ------------------------------------------------------------------ */

struct hevc_vcl {
    uint32_t off;
    uint32_t len;
    uint8_t nal_type;
    uint8_t tid1;
    uint32_t data_byte_offset;
    struct hevc_slice_header sh;
};

struct hevc_frame_desc {
    uint32_t first_vcl;
    uint32_t vcl_count;
    uint32_t pps_id;
    int32_t poc;
    struct hevc_sps sps;
    struct hevc_pps pps;
};

static int next_hevc_nal(const uint8_t* buf, uint32_t size, uint32_t* cursor,
        struct nal_unit* out)
{
    uint32_t pos = *cursor;
    while (pos + 3 <= size) {
        if (buf[pos] == 0 && buf[pos + 1] == 0 &&
                (buf[pos + 2] == 1 || (buf[pos + 2] == 0 &&
                        pos + 4 <= size && buf[pos + 3] == 1)))
            break;
        pos++;
    }
    if (pos + 3 > size) {
        *cursor = size;
        return 0;
    }
    uint32_t start = pos + ((buf[pos + 2] == 1) ? 3 : 4);
    if (start + 2 > size) {
        *cursor = size;
        return 0;
    }
    uint32_t i = start;
    while (i + 3 <= size) {
        if (buf[i] == 0 && buf[i + 1] == 0 &&
                (buf[i + 2] == 1 ||
                 (buf[i + 2] == 0 && i + 4 <= size && buf[i + 3] == 1)))
            break;
        i++;
    }
    uint32_t end = (i + 3 <= size) ? i : size;
    *cursor = end;
    while (end > start && buf[end - 1] == 0)
        end--;
    if (end <= start)
        return next_hevc_nal(buf, size, cursor, out);
    out->off = start;
    out->len = end - start;
    out->type = (uint8_t)((buf[start] >> 1) & 0x3f);
    out->ref_idc = (uint8_t)(buf[start + 1] & 7);
    return 1;
}

static bool hevc_is_vcl(int type)
{
    return (type >= 0 && type <= 9) || (type >= 16 && type <= 21);
}

static bool hevc_nal_is_ref(int type)
{
    if (type == 0 || type == 2 || type == 4 || type == 6 || type == 8)
        return false;
    if (type >= 16 && type <= 23)
        return true;
    if (type >= 10 && type <= 15)
        return (type & 1) != 0;
    return type >= 0 && type < 32;
}

static void map_hevc_sps(const struct hevc_sps* src, struct v4l2_ctrl_hevc_sps* dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->video_parameter_set_id = src->sps_video_parameter_set_id;
    dst->seq_parameter_set_id = src->sps_seq_parameter_set_id;
    dst->pic_width_in_luma_samples = (uint16_t)src->pic_width_in_luma_samples;
    dst->pic_height_in_luma_samples = (uint16_t)src->pic_height_in_luma_samples;
    dst->bit_depth_luma_minus8 = (uint8_t)(src->bit_depth - 8);
    dst->bit_depth_chroma_minus8 = (uint8_t)(src->bit_depth_chroma - 8);
    dst->log2_max_pic_order_cnt_lsb_minus4 = (uint8_t)(src->log2_max_poc_lsb - 4);
    uint32_t layer = src->max_sub_layers ? src->max_sub_layers - 1 : 0;
    if (layer >= HEVC_MAX_SUB_LAYERS) layer = HEVC_MAX_SUB_LAYERS - 1;
    dst->sps_max_dec_pic_buffering_minus1 = (uint8_t)(src->sps_max_dec_pic_buffering[layer] ?
        src->sps_max_dec_pic_buffering[layer] - 1 : 0);
    dst->sps_max_num_reorder_pics = (uint8_t)src->sps_max_num_reorder_pics[layer];
    dst->sps_max_latency_increase_plus1 = (uint8_t)(src->sps_max_latency_increase[layer] >= 0 ?
        src->sps_max_latency_increase[layer] + 1 : 0);
    dst->log2_min_luma_coding_block_size_minus3 = (uint8_t)(src->log2_min_cb_size - 3);
    dst->log2_diff_max_min_luma_coding_block_size = (uint8_t)src->log2_diff_max_min_coding_block_size;
    dst->log2_min_luma_transform_block_size_minus2 = (uint8_t)(src->log2_min_tb_size - 2);
    dst->log2_diff_max_min_luma_transform_block_size = (uint8_t)src->log2_diff_max_min_transform_block_size;
    dst->max_transform_hierarchy_depth_inter = (uint8_t)src->max_transform_hierarchy_depth_inter;
    dst->max_transform_hierarchy_depth_intra = (uint8_t)src->max_transform_hierarchy_depth_intra;
    dst->pcm_sample_bit_depth_luma_minus1 = src->pcm_enabled_flag ?
        (uint8_t)(src->pcm_sample_bit_depth_luma - 1) : 0;
    dst->pcm_sample_bit_depth_chroma_minus1 = src->pcm_enabled_flag ?
        (uint8_t)(src->pcm_sample_bit_depth_chroma - 1) : 0;
    dst->log2_min_pcm_luma_coding_block_size_minus3 = src->pcm_enabled_flag ?
        (uint8_t)(src->log2_min_pcm_cb_size - 3) : 0;
    dst->log2_diff_max_min_pcm_luma_coding_block_size = src->pcm_enabled_flag ?
        (uint8_t)(src->log2_max_pcm_cb_size - src->log2_min_pcm_cb_size) : 0;
    dst->num_short_term_ref_pic_sets = (uint8_t)src->num_short_term_ref_pic_sets;
    dst->num_long_term_ref_pics_sps = (uint8_t)src->num_long_term_ref_pics_sps;
    dst->chroma_format_idc = src->chroma_format_idc;
    dst->sps_max_sub_layers_minus1 = (uint8_t)(src->max_sub_layers ?
        src->max_sub_layers - 1 : 0);
    dst->flags = 0;
    if (src->separate_colour_plane_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE;
    if (src->scaling_list_enable_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED;
    if (src->amp_enabled_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_AMP_ENABLED;
    if (src->sample_adaptive_offset_enabled_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET;
    if (src->pcm_enabled_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_PCM_ENABLED;
    if (src->pcm_loop_filter_disabled_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED;
    if (src->long_term_ref_pics_present_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT;
    if (src->sps_temporal_mvp_enabled_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED;
    if (src->sps_strong_intra_smoothing_enable_flag)
        dst->flags |= V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED;
}

static void map_hevc_pps(const struct hevc_pps* src, struct v4l2_ctrl_hevc_pps* dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->pic_parameter_set_id = src->pps_pic_parameter_set_id;
    dst->num_extra_slice_header_bits = src->num_extra_slice_header_bits;
    dst->num_ref_idx_l0_default_active_minus1 = src->num_ref_idx_l0_default_active ?
        (uint8_t)(src->num_ref_idx_l0_default_active - 1) : 0;
    dst->num_ref_idx_l1_default_active_minus1 = src->num_ref_idx_l1_default_active ?
        (uint8_t)(src->num_ref_idx_l1_default_active - 1) : 0;
    dst->init_qp_minus26 = (int8_t)src->pic_init_qp_minus26;
    dst->diff_cu_qp_delta_depth = src->diff_cu_qp_delta_depth;
    dst->pps_cb_qp_offset = src->pps_cb_qp_offset;
    dst->pps_cr_qp_offset = src->pps_cr_qp_offset;
    dst->num_tile_columns_minus1 = src->num_tile_columns ? src->num_tile_columns - 1 : 0;
    dst->num_tile_rows_minus1 = src->num_tile_rows ? src->num_tile_rows - 1 : 0;
    for (int i = 0; i < src->num_tile_columns && i < 20; i++) {
        if (i < 19 && src->column_width[i])
            dst->column_width_minus1[i] = (uint8_t)(src->column_width[i] - 1);
    }
    for (int i = 0; i < src->num_tile_rows && i < 22; i++) {
        if (i < 21 && src->row_height[i])
            dst->row_height_minus1[i] = (uint8_t)(src->row_height[i] - 1);
    }
    dst->pps_beta_offset_div2 = (int8_t)(src->pps_beta_offset / 2);
    dst->pps_tc_offset_div2 = (int8_t)(src->pps_tc_offset / 2);
    dst->log2_parallel_merge_level_minus2 =
        (uint8_t)(src->log2_parallel_merge_level >= 2 ? src->log2_parallel_merge_level - 2 : 0);
    dst->flags = 0;
    if (src->dependent_slice_segments_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED;
    if (src->output_flag_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT;
    if (src->sign_data_hiding_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED;
    if (src->cabac_init_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT;
    if (src->constrained_intra_pred_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED;
    if (src->transform_skip_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED;
    if (src->cu_qp_delta_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED;
    if (src->pps_slice_chroma_qp_offsets_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT;
    if (src->weighted_pred_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED;
    if (src->weighted_bipred_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED;
    if (src->transquant_bypass_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED;
    if (src->tiles_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_TILES_ENABLED;
    if (src->entropy_coding_sync_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED;
    if (src->loop_filter_across_tiles_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED;
    if (src->pps_loop_filter_across_slices_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED;
    if (src->deblocking_filter_override_enabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED;
    if (src->pps_deblocking_filter_disabled_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER;
    if (src->lists_modification_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT;
    if (src->slice_segment_header_extension_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT;
    if (src->deblocking_filter_control_present_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT;
    if (src->tiles_enabled_flag && src->uniform_spacing_flag)
        dst->flags |= V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING;
}

static int hevc_find_dpb_poc(const struct v4l2_ctrl_hevc_decode_params* dp, int32_t poc)
{
    for (int i = 0; i < dp->num_active_dpb_entries; i++) {
        if (dp->dpb[i].pic_order_cnt_val == poc)
            return i;
    }
    return -1;
}

static uint32_t hevc_ceil_log2(uint32_t x)
{
    uint32_t r = 0;
    for (x = x ? x - 1 : 0; x; x >>= 1)
        r++;
    return r;
}

static int map_hevc_slice(const struct hevc_vcl* v,
        const struct hevc_frame_desc* fd,
        struct v4l2_ctrl_hevc_decode_params* dp,
        struct v4l2_ctrl_hevc_slice_params* out,
        uint32_t* ep, uint32_t* ep_count, uint32_t ep_cap)
{
    const struct hevc_slice_header* sh = &v->sh;
    memset(out, 0, sizeof(*out));
    out->bit_size = v->len * 8;
    out->data_byte_offset = v->data_byte_offset;
    out->num_entry_point_offsets = sh->num_entry_point_offsets;
    out->nal_unit_type = v->nal_type;
    out->nuh_temporal_id_plus1 = v->tid1;
    out->slice_type = sh->slice_type;
    out->colour_plane_id = sh->colour_plane_id;
    out->slice_pic_order_cnt = fd->poc;
    out->num_ref_idx_l0_active_minus1 = (sh->slice_type == V4L2_HEVC_SLICE_TYPE_I) ? 0 :
        (sh->num_ref_idx_l0_active ? (uint8_t)(sh->num_ref_idx_l0_active - 1) : 0);
    out->num_ref_idx_l1_active_minus1 = (sh->slice_type == V4L2_HEVC_SLICE_TYPE_I) ? 0 :
        (sh->num_ref_idx_l1_active ? (uint8_t)(sh->num_ref_idx_l1_active - 1) : 0);
    out->collocated_ref_idx = sh->collocated_ref_idx;
    out->five_minus_max_num_merge_cand = (sh->slice_type == V4L2_HEVC_SLICE_TYPE_I) ? 0 :
        (uint8_t)(sh->max_num_merge_cand >= 0 && sh->max_num_merge_cand <= 5 ?
            5 - sh->max_num_merge_cand : 0);
    out->slice_qp_delta = sh->slice_qp_delta;
    out->slice_cb_qp_offset = sh->slice_cb_qp_offset;
    out->slice_cr_qp_offset = sh->slice_cr_qp_offset;
    out->slice_act_y_qp_offset = sh->slice_act_y_qp_offset;
    out->slice_act_cb_qp_offset = sh->slice_act_cb_qp_offset;
    out->slice_act_cr_qp_offset = sh->slice_act_cr_qp_offset;
    out->slice_beta_offset_div2 = (int8_t)(sh->slice_beta_offset / 2);
    out->slice_tc_offset_div2 = (int8_t)(sh->slice_tc_offset / 2);
    out->slice_segment_addr = sh->slice_segment_address;
    out->short_term_ref_pic_set_size = (uint16_t)sh->short_term_ref_pic_set_size;
    out->long_term_ref_pic_set_size = (uint16_t)sh->long_term_ref_pic_set_size;

    if (sh->slice_sao_luma_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA;
    if (sh->slice_sao_chroma_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA;
    if (sh->slice_temporal_mvp_enabled_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED;
    if (sh->mvd_l1_zero_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO;
    if (sh->cabac_init_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT;
    if (sh->collocated_from_l0_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0;
    if (sh->use_integer_mv_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_USE_INTEGER_MV;
    if (sh->slice_deblocking_filter_disabled_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED;
    if (sh->slice_loop_filter_across_slices_enabled_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED;
    if (sh->dependent_slice_segment_flag)
        out->flags |= V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT;

    for (int i = 0; i < V4L2_HEVC_DPB_ENTRIES_NUM_MAX; i++) {
        out->pred_weight_table.delta_luma_weight_l0[i] = sh->delta_luma_weight_l0[i];
        out->pred_weight_table.luma_offset_l0[i] = (int8_t)sh->luma_offset_l0[i];
        out->pred_weight_table.delta_luma_weight_l1[i] = sh->delta_luma_weight_l1[i];
        out->pred_weight_table.luma_offset_l1[i] = (int8_t)sh->luma_offset_l1[i];
        for (int j = 0; j < 2; j++) {
            out->pred_weight_table.delta_chroma_weight_l0[i][j] = sh->delta_chroma_weight_l0[i][j];
            out->pred_weight_table.chroma_offset_l0[i][j] = (int8_t)sh->chroma_offset_l0[i][j];
            out->pred_weight_table.delta_chroma_weight_l1[i][j] = sh->delta_chroma_weight_l1[i][j];
            out->pred_weight_table.chroma_offset_l1[i][j] = (int8_t)sh->chroma_offset_l1[i][j];
        }
    }
    out->pred_weight_table.luma_log2_weight_denom = sh->luma_log2_weight_denom;
    out->pred_weight_table.delta_chroma_log2_weight_denom =
        (int8_t)sh->delta_chroma_log2_weight_denom;

    if ((uint32_t)sh->num_entry_point_offsets + *ep_count > ep_cap) {
        printf("avd: hevc entry point overflow\n");
        return -1;
    }
    for (int i = 0; i < sh->num_entry_point_offsets; i++)
        ep[(*ep_count)++] = sh->entry_point_offset[i];

    if (sh->slice_type == V4L2_HEVC_SLICE_TYPE_I)
        return 0;

    /* Build current RPS candidate lists from the parsed short-term RPS. */
    int before[16], after[16], lt[16];
    int nb = 0, na = 0, nl = 0;
    const struct hevc_short_term_rps* rps = sh->short_term_rps;
    if (rps) {
        for (int i = 0; i < rps->num_delta_pocs; i++) {
            if (!rps->used[i])
                continue;
            int32_t poc = fd->poc + rps->delta_poc[i];
            int idx = hevc_find_dpb_poc(dp, poc);
            if (idx < 0) {
                printf("avd: hevc missing short ref poc=%d (cur=%d delta=%d) dpb=%u\n",
                        poc, fd->poc, rps->delta_poc[i], dp->num_active_dpb_entries);
                return -1;
            }
            if (rps->delta_poc[i] < 0) {
                if (nb < 16) before[nb++] = idx;
            } else {
                if (na < 16) after[na++] = idx;
            }
        }
    }
    if (sh->long_term_rps.nb_refs) {
        for (int i = 0; i < sh->long_term_rps.nb_refs && i < 32; i++) {
            if (!sh->long_term_rps.used[i])
                continue;
            int idx = hevc_find_dpb_poc(dp, sh->long_term_rps.poc[i]);
            if (idx < 0) {
                printf("avd: hevc missing long ref poc=%d\n", sh->long_term_rps.poc[i]);
                return -1;
            }
            if (nl < 16) lt[nl++] = idx;
            dp->dpb[idx].flags |= V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE;
        }
    }
    dp->num_poc_st_curr_before = (uint8_t)nb;
    dp->num_poc_st_curr_after = (uint8_t)na;
    dp->num_poc_lt_curr = (uint8_t)nl;
    for (int i = 0; i < nb; i++) dp->poc_st_curr_before[i] = (uint8_t)before[i];
    for (int i = 0; i < na; i++) dp->poc_st_curr_after[i] = (uint8_t)after[i];
    for (int i = 0; i < nl; i++) dp->poc_lt_curr[i] = (uint8_t)lt[i];

    int lx_count = sh->slice_type == V4L2_HEVC_SLICE_TYPE_P ? 1 : 2;
    for (int lx = 0; lx < lx_count; lx++) {
        int* c0 = (lx == 0) ? before : after;
        int n0 = (lx == 0) ? nb : na;
        int* c1 = (lx == 0) ? after : before;
        int n1 = (lx == 0) ? na : nb;
        int* cand[3] = { c0, c1, lt };
        int cnt[3] = { n0, n1, nl };
        int active = (int)(lx == 0 ? out->num_ref_idx_l0_active_minus1 :
                out->num_ref_idx_l1_active_minus1) + 1;
        if (active > 16)
            return -1;
        int tmp[16];
        int nt = 0;
        while (nt < active) {
            bool added = false;
            for (int c = 0; c < 3 && nt < active; c++) {
                for (int j = 0; j < cnt[c] && nt < active; j++) {
                    tmp[nt++] = cand[c][j];
                    added = true;
                }
            }
            if (!added)
                return -1;
        }
        int flat[48];
        int nf = 0;
        for (int c = 0; c < 3; c++)
            for (int j = 0; j < cnt[c]; j++)
                if (nf < 48) flat[nf++] = cand[c][j];
        int mod = (lx == 0) ? sh->ref_pic_list_modification_flag_l0 :
            sh->ref_pic_list_modification_flag_l1;
        for (int i = 0; i < active; i++) {
            int val;
            if (mod) {
                uint32_t e = sh->list_entry_lx[lx][i];
                if ((int)e >= nf) {
                    printf("avd: hevc list mod idx %u >= %d\n", e, nf);
                    return -1;
                }
                val = flat[e];
            } else {
                val = tmp[i];
            }
            if (lx == 0) out->ref_idx_l0[i] = (uint8_t)val;
            else out->ref_idx_l1[i] = (uint8_t)val;
        }
    }
    return 0;
}



static void map_hevc_scaling_matrix(const ScalingList* sl,
        struct v4l2_ctrl_hevc_scaling_matrix* out)
{
    memset(out, 0, sizeof(*out));
    if (!sl)
        return;
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 16; j++)
            out->scaling_list_4x4[i][j] = sl->sl[0][i][j];
        for (int j = 0; j < 64; j++) {
            out->scaling_list_8x8[i][j] = sl->sl[1][i][j];
            out->scaling_list_16x16[i][j] = sl->sl[2][i][j];
            if (i < 2)
                out->scaling_list_32x32[i][j] = sl->sl[3][i * 3][j];
        }
        out->scaling_list_dc_coef_16x16[i] = sl->sl_dc[0][i];
        if (i < 2)
            out->scaling_list_dc_coef_32x32[i] = sl->sl_dc[1][i * 3];
    }
}

static int avd_init_hevc_codec(struct avd_ctx* ctx,
        const struct v4l2_ctrl_hevc_sps* sps,
        const struct v4l2_ctrl_hevc_pps* pps)
{
    (void)pps;
    if (ctx->hevc_state) {
        struct hevc_state* old = (struct hevc_state*)ctx->hevc_state;
        free(old->ctb_rs_to_ts);
        free(old->tile_ids);
        free(old);
        ctx->hevc_state = NULL;
    }
    struct hevc_state* hs = (struct hevc_state*)calloc(1, sizeof(*hs));
    if (!hs)
        return -1;
    ctx->hevc_state = hs;
    ctx->is_hevc = true;
    ctx->pp_kicks = 1;
    ctx->width = sps->pic_width_in_luma_samples;
    ctx->height = sps->pic_height_in_luma_samples;
    if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 != 0) {
        printf("avd: hevc unsupported chroma=%u depth=%u\n",
                sps->chroma_format_idc, sps->bit_depth_luma_minus8 + 8);
        return -1;
    }
    ctx->stride = ctx->width;
    ctx->image_fmt = 1;
    ctx->decomp = true;
    ctx->linear_size = ctx->stride * ctx->height * 3 / 2;
    fill_comp(&ctx->comp, ctx->width, ctx->height);
    ctx->comp.start_offset = ctx->linear_size;
    uint32_t mv_len = hevc_mv_color_size(ctx->width, ctx->height);
    ctx->frame_size = align_up(ctx->linear_size + ctx->comp.size, 256) + mv_len;
    ctx->fifo_size = avd_fifo_size(ctx->width, ctx->height);
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 16; j++)
            hs->scaling.scaling_list_4x4[i][j] = 16;
        for (int j = 0; j < 64; j++) {
            hs->scaling.scaling_list_8x8[i][j] = 16;
            hs->scaling.scaling_list_16x16[i][j] = 16;
        }
    }
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 64; j++)
            hs->scaling.scaling_list_32x32[i][j] = 16;
    for (int i = 0; i < 6; i++)
        hs->scaling.scaling_list_dc_coef_16x16[i] = 16;
    for (int i = 0; i < 2; i++)
        hs->scaling.scaling_list_dc_coef_32x32[i] = 16;
    printf("avd: hevc %ux%u stride=%u linear=%u comp=%u frame=%u fifo=%u mv=%u\n",
            ctx->width, ctx->height, ctx->stride, ctx->linear_size,
            ctx->comp.size, ctx->frame_size, ctx->fifo_size, mv_len);

    if (avd_buf_ensure(ctx, &ctx->fifo_inst, ctx->fifo_size, "hevc_fifo") != 0)
        return -1;
    if (avd_buf_ensure(ctx, &ctx->bank.pipe_state, 0x200, "hevc_pipe_state") != 0)
        return -1;
    int max_dpb = (int)sps->sps_max_dec_pic_buffering_minus1 + 1;
    int nslots = max_dpb + 2;
    if (nslots < 2) nslots = 2;
    if (nslots > 12) nslots = 12;
    ctx->nslots = nslots;
    ctx->next_serial = 0;
    for (int i = 0; i < nslots; i++) {
        struct avd_frame_slot* s = &ctx->slots[i];
        struct avd_buf saved = s->buf;
        memset(s, 0, sizeof(*s));
        s->buf = saved;
        if (avd_buf_ensure(ctx, &s->buf, ctx->frame_size, "hevc_frame") != 0)
            return -1;
    }
    printf("avd: hevc slots=%d max_dpb=%d\n", nslots, max_dpb);
    return 0;
}

static void hevc_update_dpb(struct avd_ctx* ctx, const struct hevc_frame_desc* fd,
        const struct hevc_vcl* vcls, struct avd_frame_slot* slot)
{
    struct hevc_state* hs = (struct hevc_state*)ctx->hevc_state;
    const struct hevc_vcl* v0 = &vcls[fd->first_vcl];
    const struct hevc_slice_header* sh = &v0->sh;
    const struct hevc_short_term_rps* rps = sh->short_term_rps;
    struct hevc_dpb_sw next[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
    int nn = 0;
    memset(next, 0, sizeof(next));

    if (rps) {
        for (int i = 0; i < rps->num_delta_pocs; i++) {
            int32_t poc = fd->poc + rps->delta_poc[i];
            struct hevc_dpb_sw* old = NULL;
            for (int j = 0; j < hs->dpb_count; j++) {
                if (hs->dpb[j].used && hs->dpb[j].poc == poc) {
                    old = &hs->dpb[j];
                    break;
                }
            }
            if (!old) {
                printf("avd: hevc update missing rps poc=%d (cur=%d)\n", poc, fd->poc);
                continue;
            }
            bool dup = false;
            for (int j = 0; j < nn; j++)
                if (next[j].ts == old->ts) dup = true;
            if (!dup && nn < V4L2_HEVC_DPB_ENTRIES_NUM_MAX) {
                next[nn] = *old;
                next[nn].long_term = false;
                nn++;
            }
        }
    }
    if (sh->long_term_rps.nb_refs) {
        for (int i = 0; i < sh->long_term_rps.nb_refs && i < 32; i++) {
            int32_t poc = sh->long_term_rps.poc[i];
            struct hevc_dpb_sw* old = NULL;
            for (int j = 0; j < hs->dpb_count; j++) {
                if (hs->dpb[j].used && hs->dpb[j].poc == poc) {
                    old = &hs->dpb[j];
                    break;
                }
            }
            if (!old)
                continue;
            bool dup = false;
            for (int j = 0; j < nn; j++)
                if (next[j].ts == old->ts) dup = true;
            if (!dup && nn < V4L2_HEVC_DPB_ENTRIES_NUM_MAX) {
                next[nn] = *old;
                next[nn].long_term = true;
                nn++;
            }
        }
    }
    if (hevc_nal_is_ref(v0->nal_type)) {
        bool dup = false;
        for (int j = 0; j < nn; j++)
            if (next[j].ts == slot->serial) dup = true;
        if (!dup && nn < V4L2_HEVC_DPB_ENTRIES_NUM_MAX) {
            next[nn].used = true;
            next[nn].long_term = false;
            next[nn].poc = fd->poc;
            next[nn].ts = slot->serial;
            next[nn].slot = (int)(slot - ctx->slots);
            nn++;
        }
    }
    for (int i = 0; i < hs->dpb_count; i++) {
        bool keep = false;
        for (int j = 0; j < nn; j++)
            if (next[j].ts == hs->dpb[i].ts) keep = true;
        if (!keep && hs->dpb[i].slot >= 0 && hs->dpb[i].slot < ctx->nslots)
            ctx->slots[hs->dpb[i].slot].in_dpb = false;
    }
    for (int i = 0; i < nn; i++) {
        if (next[i].slot >= 0 && next[i].slot < ctx->nslots)
            ctx->slots[next[i].slot].in_dpb = true;
    }
    memcpy(hs->dpb, next, sizeof(next));
    hs->dpb_count = nn;
}

static int hevc_decode_frame(struct avd_ctx* ctx, const uint8_t* data,
        const struct hevc_vcl* vcls, const struct hevc_frame_desc* fd,
        int out_fd, int frame_no, uint8_t* frame_copy, uint32_t frame_copy_cap,
        uint8_t* out_buf, uint32_t out_cap)
{
    int n = (int)fd->vcl_count;
    if (n <= 0 || n > 1024)
        return -1;
    struct hevc_state* hs = (struct hevc_state*)ctx->hevc_state;
    uint32_t total = 0;
    for (int i = 0; i < n; i++) {
        const struct hevc_vcl* v = &vcls[fd->first_vcl + i];
        if (total + v->len > frame_copy_cap || total + v->len > ctx->input.size) {
            printf("avd: hevc frame copy overflow\n");
            return -1;
        }
        memcpy(ctx->input.cpu + total, data + v->off, v->len);
        total += v->len;
    }
    struct avd_frame_slot* slot = choose_slot(ctx);
    if (!slot) {
        printf("avd: hevc frame %d no frame slot\n", frame_no);
        return -1;
    }
    const struct hevc_vcl* v0 = &vcls[fd->first_vcl];
    const struct hevc_slice_header* sh0 = &v0->sh;
    bool idr = v0->nal_type == 19 || v0->nal_type == 20;
    bool irap = v0->nal_type >= 16 && v0->nal_type <= 23;
    if (!g_avd_stream_mode)
        printf("avd: hevc frame %d: %d slice(s) type=%u idr=%d irap=%d poc=%d dpb=%d slot=%d serial=%u\n",
                frame_no, n, sh0->slice_type, idr, irap, fd->poc, hs->dpb_count,
                (int)(slot - ctx->slots), slot->serial);

    /* Fix short_term_rps pointers into the stable frame/slice copies. */
    for (int i = 0; i < n; i++) {
        struct hevc_vcl* v = (struct hevc_vcl*)&vcls[fd->first_vcl + i];
        if (v->sh.short_term_ref_pic_set_sps_flag)
            v->sh.short_term_rps = &fd->sps.st_rps[v->sh.short_term_ref_pic_set_idx];
        else
            v->sh.short_term_rps = &v->sh.slice_rps;
    }

    struct v4l2_ctrl_hevc_decode_params dp;
    memset(&dp, 0, sizeof(dp));
    dp.pic_order_cnt_val = fd->poc;
    if (!idr) {
        dp.num_active_dpb_entries = (uint8_t)hs->dpb_count;
        for (int i = 0; i < hs->dpb_count; i++) {
            dp.dpb[i].timestamp = hs->dpb[i].ts;
            dp.dpb[i].pic_order_cnt_val = hs->dpb[i].poc;
            dp.dpb[i].flags = hs->dpb[i].long_term ?
                V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE : 0;
        }
    }
    uint32_t ep_cap = 0;
    for (int i = 0; i < n; i++)
        ep_cap += vcls[fd->first_vcl + i].sh.num_entry_point_offsets;
    if (ep_cap == 0) ep_cap = 1;
    uint32_t* ep = (uint32_t*)calloc(ep_cap, sizeof(uint32_t));
    struct v4l2_ctrl_hevc_slice_params* sls =
        (struct v4l2_ctrl_hevc_slice_params*)calloc(n, sizeof(*sls));
    if (!ep || !sls) {
        free(ep); free(sls); slot->in_use = false; return -1;
    }
    uint32_t ep_count = 0;
    for (int i = 0; i < n; i++) {
        const struct hevc_vcl* v = &vcls[fd->first_vcl + i];
        if (map_hevc_slice(v, fd, &dp, &sls[i], ep, &ep_count, ep_cap) != 0) {
            printf("avd: hevc frame %d slice %d map failed\n", frame_no, i);
            goto err;
        }
        if (i == 0) {
            dp.short_term_ref_pic_set_size = (uint16_t)v->sh.short_term_ref_pic_set_size;
            dp.long_term_ref_pic_set_size = (uint16_t)v->sh.long_term_ref_pic_set_size;
            if (irap)
                dp.flags |= V4L2_HEVC_DECODE_PARAM_FLAG_IRAP_PIC;
            if (idr)
                dp.flags |= V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC;
            if (v->sh.no_output_of_prior_pics_flag)
                dp.flags |= V4L2_HEVC_DECODE_PARAM_FLAG_NO_OUTPUT_OF_PRIOR;
        }
    }
    struct v4l2_ctrl_hevc_sps vsps;
    struct v4l2_ctrl_hevc_pps vpps;
    map_hevc_sps(&fd->sps, &vsps);
    map_hevc_pps(&fd->pps, &vpps);
    const ScalingList* sl_choice = NULL;
    if (fd->pps.pps_scaling_list_data_present_flag)
        sl_choice = &fd->pps.scaling_list;
    else if (fd->sps.scaling_list_enable_flag)
        sl_choice = &fd->sps.scaling_list;
    map_hevc_scaling_matrix(sl_choice, &hs->scaling);
    struct avd_hevc_run run;
    memset(&run, 0, sizeof(run));
    run.sl = sls;
    run.num_slices = n;
    run.decode = &dp;
    run.sps = &vsps;
    run.pps = &vpps;
    run.scaling_matrix = &hs->scaling;
    run.entry_point_offsets = ep;
    run.num_entry_point_offsets = (int)ep_count;
    run.coded_in = ctx->input.iova;
    run.y_out = slot->buf.iova;
    run.uv_out = run.y_out + ctx->stride * ctx->height;
    run.comp_out = run.y_out + ctx->comp.start_offset;
    uint32_t mv_len = hevc_mv_color_size(ctx->width, ctx->height);
    uint64_t mv_off = (ctx->frame_size >= mv_len) ? ctx->frame_size - mv_len : 0;
    mv_off &= ~255ULL;
    run.addresses.mv_color = run.y_out + mv_off;
    run.dst = slot;

    if (hevc_compute_tiles(ctx, &run) != 0) {
        printf("avd: hevc frame %d tile compute failed\n", frame_no);
        goto err;
    }
    if (hevc_alloc_scratch(ctx, &run) != 0) {
        printf("avd: hevc frame %d scratch alloc failed\n", frame_no);
        goto err;
    }
    if (avd_init_job(ctx, 0, (uint32_t)n + ep_count + 1) != 0) {
        printf("avd: hevc frame %d job init failed\n", frame_no);
        goto err;
    }
    hevc_set_header(ctx, &run);
    int submit_num = 0;
    if (hevc_stream_slices(ctx, &run, &submit_num) != 0) {
        printf("avd: hevc frame %d stream slices failed\n", frame_no);
        goto err;
    }
    if (ctx->job.overflow) {
        printf("avd: hevc frame %d program overflow\n", frame_no);
        goto err;
    }
    if (frame_no == 0 && !g_avd_stream_mode) {
        uint32_t words = 1;
        for (uint32_t i = 0; i <= ctx->job.num; i++) {
            words += ctx->job.segments[i].num;
            if (i) words++;
        }
        printf("avd: hevc program words=%u segs=%u submit=%d ep=%u\n",
                words, ctx->job.num + 1, submit_num, ep_count);
    }
    ctx->pp_kicks = (uint32_t)(submit_num > 0 ? submit_num : 1);
    if (avd_open_submit(ctx, 0) != 0) {
        printf("avd: hevc frame %d submit failed\n", frame_no);
        goto err;
    }
    if (avd_wait_complete(ctx, 0) != 0) {
        printf("avd: hevc frame %d wait failed\n", frame_no);
        goto err;
    }
    slot->h264_intra = sh0->slice_type == V4L2_HEVC_SLICE_TYPE_I;
    hevc_update_dpb(ctx, fd, vcls, slot);

    uint32_t fnv = 2166136261u;
    for (uint32_t i = 0; i < ctx->linear_size; i++) {
        fnv ^= slot->buf.cpu[i];
        fnv *= 16777619u;
    }
    if (!g_avd_stream_mode)
        printf("avd: hevc frame %d decoded fnv=%08x y0=%02x %02x %02x %02x dpb_out=%d\n",
                frame_no, fnv, slot->buf.cpu[0], slot->buf.cpu[1],
                slot->buf.cpu[2], slot->buf.cpu[3], hs->dpb_count);
    if (out_fd >= 0) {
        uint32_t off = 0;
        while (off < ctx->linear_size) {
            int w = write(out_fd, slot->buf.cpu + off, ctx->linear_size - off);
            if (w <= 0) break;
            off += (uint32_t)w;
        }
    }
    if (out_buf) {
        if (out_cap < ctx->linear_size) {
            slot->in_use = false;
            free(ep); free(sls);
            return -1;
        }
        memcpy(out_buf, slot->buf.cpu, ctx->linear_size);
    }
    slot->in_use = false;
    free(ep);
    free(sls);
    return 0;
err:
    slot->in_use = false;
    free(ep);
    free(sls);
    return -1;
}

int avd_h265_decode_file(const char* in_path, const char* out_path, int max_frames)
{
    uint8_t* data = NULL;
    uint32_t size = 0;
    if (read_file_all(in_path, &data, &size) != 0) {
        printf("avd: read %s failed\n", in_path);
        return -1;
    }
    printf("avd: hevc input %s %u bytes\n", in_path, size);
    struct avd_ctx* ctx = (struct avd_ctx*)calloc(1, sizeof(*ctx));
    struct h265_context* parse = (struct h265_context*)calloc(1, sizeof(*parse));
    struct hevc_vcl* vcls = NULL;
    uint32_t vcl_count = 0, vcl_cap = 0;
    struct hevc_frame_desc* frames = NULL;
    uint32_t frame_count = 0, frame_cap = 0;
    bool sps_seen[16] = {0};
    bool pps_seen[64] = {0};
    bool have_cur = false;
    struct hevc_frame_desc cur;
    memset(&cur, 0, sizeof(cur));
    if (!ctx || !parse) {
        free(ctx); free(parse); free(data);
        return -1;
    }
    uint32_t cursor = 0;
    struct nal_unit nu;
    while (next_hevc_nal(data, size, &cursor, &nu)) {
        int type = nu.type;
        if (type == 32 || type == 33 || type == 34 || type == 39 || type == 40) {
            int rc = h265_decode_nal_unit(parse, data + nu.off, (int)nu.len);
            if (rc != 0) {
                printf("avd: hevc parameter NAL type=%d rc=%d\n", type, rc);
            } else {
                if (type == 33) {
                    uint8_t id = parse->tmp_sps.sps_seq_parameter_set_id;
                    if (id < 16) sps_seen[id] = true;
                } else if (type == 34) {
                    uint8_t id = parse->tmp_pps.pps_pic_parameter_set_id;
                    if (id < 64) pps_seen[id] = true;
                }
            }
            continue;
        }
        if (!hevc_is_vcl(type))
            continue;
        int rc = h265_decode_nal_unit(parse, data + nu.off, (int)nu.len);
        if (rc != 0) {
            printf("avd: hevc slice NAL type=%d rc=%d\n", type, rc);
            continue;
        }
        struct hevc_slice_header sh = parse->sh;
        sh.short_term_rps = NULL;
        if (sh.first_slice_segment_in_pic_flag && have_cur) {
            if (frame_count >= frame_cap) {
                uint32_t ncap = frame_cap ? frame_cap * 2 : 32;
                struct hevc_frame_desc* nf = (struct hevc_frame_desc*)realloc(frames,
                        ncap * sizeof(*nf));
                if (!nf) break;
                frames = nf; frame_cap = ncap;
            }
            if (cur.pps_id < 64 && pps_seen[cur.pps_id]) {
                cur.pps = parse->pps_list[cur.pps_id];
                uint8_t sid = cur.pps.sps_id;
                if (sid < 16 && sps_seen[sid]) {
                    cur.sps = parse->sps_list[sid];
                    frames[frame_count++] = cur;
                } else {
                    printf("avd: hevc frame missing sps %u\n", sid);
                }
            } else {
                printf("avd: hevc frame missing pps %u\n", cur.pps_id);
            }
            have_cur = false;
            if (max_frames > 0 && (int)frame_count >= max_frames)
                goto hevc_scan_done;
        }
        if (!have_cur) {
            memset(&cur, 0, sizeof(cur));
            cur.first_vcl = vcl_count;
            cur.vcl_count = 0;
            cur.pps_id = sh.pps_id;
            cur.poc = parse->poc;
            have_cur = true;
        }
        if (vcl_count >= vcl_cap) {
            uint32_t ncap = vcl_cap ? vcl_cap * 2 : 128;
            struct hevc_vcl* nv = (struct hevc_vcl*)realloc(vcls,
                    ncap * sizeof(*nv));
            if (!nv) break;
            vcls = nv; vcl_cap = ncap;
        }
        struct hevc_vcl v;
        memset(&v, 0, sizeof(v));
        v.off = nu.off;
        v.len = nu.len;
        v.nal_type = (uint8_t)type;
        v.tid1 = (uint8_t)(parse->temporal_id + 1);
        v.sh = sh;
        uint8_t* rb = (uint8_t*)malloc(nu.len ? nu.len : 1);
        uint32_t* map = (uint32_t*)malloc((nu.len ? nu.len : 1) * sizeof(uint32_t));
        if (!rb || !map) {
            free(rb); free(map); break;
        }
        uint32_t rlen = 0;
        if (nal_to_rbsp(data + nu.off, nu.len, rb, &rlen, map) == 0) {
            uint32_t rbsp_byte = (uint32_t)(sh.slice_header_size / 8 + 1);
            if (rbsp_byte < rlen)
                v.data_byte_offset = map[rbsp_byte];
            else
                printf("avd: hevc slice header %d beyond rbsp %u\n",
                        sh.slice_header_size, rlen);
        }
        free(rb); free(map);
        vcls[vcl_count++] = v;
        cur.vcl_count++;
    }
hevc_scan_done:
    if (have_cur && (max_frames <= 0 || (int)frame_count < max_frames)) {
        if (frame_count >= frame_cap) {
            uint32_t ncap = frame_cap ? frame_cap * 2 : 32;
            struct hevc_frame_desc* nf = (struct hevc_frame_desc*)realloc(frames,
                    ncap * sizeof(*nf));
            if (nf) { frames = nf; frame_cap = ncap; }
        }
        if (frame_count < frame_cap && cur.pps_id < 64 && pps_seen[cur.pps_id]) {
            cur.pps = parse->pps_list[cur.pps_id];
            uint8_t sid = cur.pps.sps_id;
            if (sid < 16 && sps_seen[sid]) {
                cur.sps = parse->sps_list[sid];
                frames[frame_count++] = cur;
            }
        }
    }
    printf("avd: hevc scanned %u frame(s), %u vcl nal(s)\n", frame_count, vcl_count);
    if (frame_count == 0) {
        free(vcls); free(frames); free(parse); free(data); free(ctx);
        return -1;
    }
    struct v4l2_ctrl_hevc_sps sps0;
    struct v4l2_ctrl_hevc_pps pps0;
    map_hevc_sps(&frames[0].sps, &sps0);
    map_hevc_pps(&frames[0].pps, &pps0);
    printf("avd: HEVC SPS %ux%u chroma=%u depth=%u dpb=%u reorder=%u poc_bits=%u ctb_min=%u ctb_diff=%u tb_min=%u tb_diff=%u tmvp=%u sao=%u wpp=%u tiles=%u scale=%u lt=%u\n",
            sps0.pic_width_in_luma_samples, sps0.pic_height_in_luma_samples,
            sps0.chroma_format_idc, sps0.bit_depth_luma_minus8 + 8,
            sps0.sps_max_dec_pic_buffering_minus1 + 1, sps0.sps_max_num_reorder_pics,
            sps0.log2_max_pic_order_cnt_lsb_minus4 + 4,
            sps0.log2_min_luma_coding_block_size_minus3,
            sps0.log2_diff_max_min_luma_coding_block_size,
            sps0.log2_min_luma_transform_block_size_minus2,
            sps0.log2_diff_max_min_luma_transform_block_size,
            !!(sps0.flags & V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED),
            !!(sps0.flags & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET),
            !!(pps0.flags & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED),
            !!(pps0.flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED),
            !!(sps0.flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED),
            !!(sps0.flags & V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT));

    if (avd_hw_init(ctx) != 0) {
        printf("avd: hevc hw init failed\n");
        return -1;
    }
    if (avd_init_hevc_codec(ctx, &sps0, &pps0) != 0) {
        printf("avd: hevc codec init failed\n");
        return -1;
    }
    uint32_t max_frame_copy = 0;
    for (uint32_t f = 0; f < frame_count; f++) {
        uint32_t bytes = 0;
        for (uint32_t i = 0; i < frames[f].vcl_count; i++)
            bytes += vcls[frames[f].first_vcl + i].len;
        if (bytes > max_frame_copy) max_frame_copy = bytes;
    }
    if (max_frame_copy < 65536) max_frame_copy = 65536;
    if (avd_dma_alloc(ctx, &ctx->input, max_frame_copy, "hevc_input") != 0) {
        printf("avd: hevc input alloc failed\n");
        return -1;
    }
    dart_flush_sid(ctx, 0);
    dart_flush_sid(ctx, 1);
    printf("avd: hevc dart error after maps=%08x\n", rd32(ctx->dart.regs, 0x100));
    uint8_t* frame_copy = (uint8_t*)malloc(max_frame_copy);
    if (!frame_copy) {
        printf("avd: hevc frame copy alloc failed\n");
        return -1;
    }
    int out_fd = -1;
    if (out_path && out_path[0])
        out_fd = open(out_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    int decoded = 0;
    for (uint32_t f = 0; f < frame_count; f++) {
        if (max_frames > 0 && (int)f >= max_frames)
            break;
        if (hevc_decode_frame(ctx, data, vcls, &frames[f], out_fd, (int)f,
                    frame_copy, max_frame_copy, NULL, 0) != 0) {
            printf("avd: hevc decode frame %u failed\n", f);
            break;
        }
        decoded++;
    }
    if (out_fd >= 0)
        close(out_fd);
    printf("avd: hevc decoded %d/%u frame(s)\n", decoded, frame_count);
    free(frame_copy);
    free(vcls);
    free(frames);
    free(parse);
    free(data);
    return decoded > 0 ? 0 : -1;
}

#include "avd_vp9.inc"

/* ================================================================== */
/* Streaming decoder API for the /dev/avd daemon                       */
/* ================================================================== */

struct avd_stream_state {
    struct avd_ctx* ctx;
    bool hw_ready;
    int codec; /* 1 = H.264, 2 = HEVC */
    bool codec_ready;
    uint32_t width, height, stride;
    struct h265_context* h265;
    bool h265_sps_seen[16];
    bool h265_pps_seen[64];
    uint8_t* frame_copy;
    uint32_t frame_copy_cap;
    uint8_t* rbsp;
    uint32_t rbsp_cap;
    uint32_t* eb_map;
    uint32_t eb_map_cap;
    int frame_no;
};

static struct avd_stream_state g_stream;

static void stream_clear_state(void)
{
    struct avd_ctx* ctx = g_stream.ctx;
    if (ctx)
        avd_vp9_clear_stream(ctx);
    if (ctx) {
        for (int i = 0; i < ctx->nslots; i++) {
            ctx->slots[i].in_dpb = false;
            ctx->slots[i].in_use = false;
        }
        if (ctx->hevc_state) {
            struct hevc_state* hs = (struct hevc_state*)ctx->hevc_state;
            free(hs->ctb_rs_to_ts);
            free(hs->tile_ids);
            free(hs);
            ctx->hevc_state = NULL;
        }
        memset(ctx->dpb, 0, sizeof(ctx->dpb));
        memset(ctx->sps_valid, 0, sizeof(ctx->sps_valid));
        memset(ctx->pps_valid, 0, sizeof(ctx->pps_valid));
        ctx->prev_poc_msb = 0;
        ctx->prev_poc_lsb = 0;
        ctx->prev_poc_valid = false;
        ctx->max_long_term_frame_idx = 0;
        ctx->is_hevc = false;
        ctx->pp_kicks = 1;
    }
    if (g_stream.h265) {
        free(g_stream.h265);
        g_stream.h265 = NULL;
    }
    memset(g_stream.h265_sps_seen, 0, sizeof(g_stream.h265_sps_seen));
    memset(g_stream.h265_pps_seen, 0, sizeof(g_stream.h265_pps_seen));
    g_stream.codec_ready = false;
    g_stream.width = g_stream.height = g_stream.stride = 0;
}

static int stream_ensure_work(uint32_t nal_len, uint32_t copy_len, uint32_t input_len)
{
    struct avd_ctx* ctx = g_stream.ctx;
    if (copy_len > g_stream.frame_copy_cap) {
        uint32_t ncap = align_up(copy_len, 65536);
        if (ncap < (1u << 20)) ncap = 1u << 20;
        uint8_t* p = (uint8_t*)realloc(g_stream.frame_copy, ncap);
        if (!p)
            return -1;
        g_stream.frame_copy = p;
        g_stream.frame_copy_cap = ncap;
    }
    if (nal_len > g_stream.rbsp_cap) {
        uint32_t ncap = align_up(nal_len, 4096);
        uint8_t* p = (uint8_t*)realloc(g_stream.rbsp, ncap);
        if (!p)
            return -1;
        g_stream.rbsp = p;
        g_stream.rbsp_cap = ncap;
    }
    if (nal_len > g_stream.eb_map_cap) {
        uint32_t ncap = align_up(nal_len, 4096);
        uint32_t* p = (uint32_t*)realloc(g_stream.eb_map, ncap * sizeof(uint32_t));
        if (!p)
            return -1;
        g_stream.eb_map = p;
        g_stream.eb_map_cap = ncap;
    }
    if (!ctx->input.cpu || ctx->input.size < input_len) {
        uint32_t alloc = align_up(input_len, 65536);
        if (alloc < (2u << 20)) alloc = 2u << 20;
        if (avd_dma_alloc(ctx, &ctx->input, alloc, "stream_input") != 0)
            return -1;
        dart_flush_sid(ctx, 0);
        dart_flush_sid(ctx, 1);
    }
    return 0;
}

static int stream_init_h264_codec(const struct v4l2_ctrl_h264_sps* sps)
{
    struct avd_ctx* ctx = g_stream.ctx;
    if (avd_init_codec(ctx, sps) != 0)
        return -1;
    memset(ctx->dpb, 0, sizeof(ctx->dpb));
    ctx->prev_poc_msb = 0;
    ctx->prev_poc_lsb = 0;
    ctx->prev_poc_valid = false;
    ctx->max_long_term_frame_idx = 0;
    g_stream.width = ctx->width;
    g_stream.height = ctx->height;
    g_stream.stride = ctx->stride;
    g_stream.codec_ready = true;
    return 0;
}

static int stream_init_hevc_codec(const struct hevc_sps* sps, const struct hevc_pps* pps)
{
    struct avd_ctx* ctx = g_stream.ctx;
    struct v4l2_ctrl_hevc_sps vsps;
    struct v4l2_ctrl_hevc_pps vpps;
    map_hevc_sps(sps, &vsps);
    map_hevc_pps(pps, &vpps);
    if (avd_init_hevc_codec(ctx, &vsps, &vpps) != 0)
        return -1;
    g_stream.width = ctx->width;
    g_stream.height = ctx->height;
    g_stream.stride = ctx->stride;
    g_stream.codec_ready = true;
    return 0;
}

int avd_stream_open(int codec, const uint8_t* extra, uint32_t extra_len)
{
    if (codec != 1 && codec != 2 && codec != 3)
        return -1;
    if (!g_stream.hw_ready) {
        struct avd_ctx* ctx = (struct avd_ctx*)calloc(1, sizeof(*ctx));
        if (!ctx)
            return -1;
        if (avd_hw_init(ctx) != 0) {
            free(ctx);
            return -1;
        }
        g_stream.ctx = ctx;
        g_stream.hw_ready = true;
    }
    g_avd_stream_mode = true;
    stream_clear_state();
    g_stream.codec = codec;
    g_stream.frame_no = 0;
    if (codec == 2) {
        g_stream.h265 = (struct h265_context*)calloc(1, sizeof(*g_stream.h265));
        if (!g_stream.h265)
            return -1;
    }
    if (extra && extra_len) {
        if (codec == 1) {
            uint32_t cursor = 0;
            struct nal_unit nu;
            while (next_nal(extra, extra_len, &cursor, &nu)) {
                bool scaling = false;
                if (nu.type == 7) {
                    struct v4l2_ctrl_h264_sps sps;
                    if (h264_parse_sps(extra + nu.off, nu.len, &sps, &scaling) == 0) {
                        g_stream.ctx->sps_tbl[sps.seq_parameter_set_id] = sps;
                        g_stream.ctx->sps_valid[sps.seq_parameter_set_id] = true;
                    }
                } else if (nu.type == 8) {
                    struct v4l2_ctrl_h264_pps pps;
                    if (h264_parse_pps(extra + nu.off, nu.len, &pps, NULL, &scaling) == 0) {
                        g_stream.ctx->pps_tbl[pps.pic_parameter_set_id] = pps;
                        g_stream.ctx->pps_valid[pps.pic_parameter_set_id] = true;
                    }
                }
            }
        } else if (codec == 2) {
            uint32_t cursor = 0;
            struct nal_unit nu;
            while (next_hevc_nal(extra, extra_len, &cursor, &nu)) {
                if (nu.type == 32 || nu.type == 33 || nu.type == 34 ||
                        nu.type == 39 || nu.type == 40) {
                    int rc = h265_decode_nal_unit(g_stream.h265,
                            (uint8_t*)(extra + nu.off), (int)nu.len);
                    if (rc == 0) {
                        if (nu.type == 33) {
                            uint8_t id = g_stream.h265->tmp_sps.sps_seq_parameter_set_id;
                            if (id < 16) g_stream.h265_sps_seen[id] = true;
                        } else if (nu.type == 34) {
                            uint8_t id = g_stream.h265->tmp_pps.pps_pic_parameter_set_id;
                            if (id < 64) g_stream.h265_pps_seen[id] = true;
                        }
                    }
                }
            }
        }
    }
    if (codec == 1) {
        for (int p = 0; p < 256; p++) {
            if (!g_stream.ctx->pps_valid[p])
                continue;
            uint8_t sid = g_stream.ctx->pps_tbl[p].seq_parameter_set_id;
            if (sid < 32 && g_stream.ctx->sps_valid[sid]) {
                if (stream_init_h264_codec(&g_stream.ctx->sps_tbl[sid]) != 0)
                    return -1;
                break;
            }
        }
    } else if (codec == 2) {
        for (int p = 0; p < 64; p++) {
            if (!g_stream.h265_pps_seen[p] || !g_stream.h265)
                continue;
            uint8_t sid = g_stream.h265->pps_list[p].sps_id;
            if (sid < 16 && g_stream.h265_sps_seen[sid]) {
                if (stream_init_hevc_codec(&g_stream.h265->sps_list[sid],
                            &g_stream.h265->pps_list[p]) != 0)
                    return -1;
                break;
            }
        }
    }
    return 0;
}

int avd_stream_get_info(int* codec, int* width, int* height, int* stride)
{
    if (!g_stream.ctx)
        return -1;
    if (codec) *codec = g_stream.codec;
    if (width) *width = (int)g_stream.width;
    if (height) *height = (int)g_stream.height;
    if (stride) *stride = (int)g_stream.stride;
    return g_stream.codec_ready ? 0 : -2;
}

static int stream_decode_h264(const uint8_t* data, uint32_t len,
        uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len,
        int* width, int* height, int* stride)
{
    struct avd_ctx* ctx = g_stream.ctx;
    struct vcl_nal* vcls = (struct vcl_nal*)calloc(1024, sizeof(*vcls));
    if (!vcls)
        return -1;
    uint32_t vc = 0;
    uint32_t cursor = 0;
    struct nal_unit nu;
    uint32_t max_nal = 0;
    uint32_t copy_len = 0;
    while (next_nal(data, len, &cursor, &nu)) {
        bool scaling = false;
        if (nu.type == 7) {
            struct v4l2_ctrl_h264_sps sps;
            if (h264_parse_sps(data + nu.off, nu.len, &sps, &scaling) == 0) {
                ctx->sps_tbl[sps.seq_parameter_set_id] = sps;
                ctx->sps_valid[sps.seq_parameter_set_id] = true;
            }
        } else if (nu.type == 8) {
            struct v4l2_ctrl_h264_pps pps;
            if (h264_parse_pps(data + nu.off, nu.len, &pps, NULL, &scaling) == 0) {
                if (pps.seq_parameter_set_id < 32 &&
                        ctx->sps_valid[pps.seq_parameter_set_id])
                    h264_parse_pps(data + nu.off, nu.len, &pps,
                            &ctx->sps_tbl[pps.seq_parameter_set_id], &scaling);
                ctx->pps_tbl[pps.pic_parameter_set_id] = pps;
                ctx->pps_valid[pps.pic_parameter_set_id] = true;
            }
        } else if (nu.type == 1 || nu.type == 5) {
            if (vc >= 1024) {
                free(vcls);
                return -1;
            }
            vcls[vc].off = nu.off;
            vcls[vc].len = nu.len;
            vcls[vc].type = nu.type;
            vcls[vc].ref_idc = nu.ref_idc;
            vc++;
            if (nu.len > max_nal) max_nal = nu.len;
            copy_len += nu.len + 4;
        }
    }
    if (vc == 0) {
        free(vcls);
        *out_len = 0;
        return 0;
    }
    if (stream_ensure_work(max_nal, copy_len, copy_len) != 0) {
        free(vcls);
        return -1;
    }
    uint32_t rlen = 0;
    if (nal_to_rbsp(data + vcls[0].off, vcls[0].len, g_stream.rbsp, &rlen, NULL) != 0) {
        free(vcls);
        return -1;
    }
    struct br pb = { g_stream.rbsp, rlen, 8, false };
    (void)br_ue(&pb);
    (void)br_ue(&pb);
    uint32_t pps_id = br_ue(&pb);
    if (pb.err || pps_id >= 256 || !ctx->pps_valid[pps_id]) {
        printf("avd: stream h264 missing pps %u\n", pps_id);
        free(vcls);
        return -1;
    }
    struct v4l2_ctrl_h264_pps pps = ctx->pps_tbl[pps_id];
    if (pps.seq_parameter_set_id >= 32 || !ctx->sps_valid[pps.seq_parameter_set_id]) {
        printf("avd: stream h264 missing sps %u\n", pps.seq_parameter_set_id);
        free(vcls);
        return -1;
    }
    struct v4l2_ctrl_h264_sps sps = ctx->sps_tbl[pps.seq_parameter_set_id];
    uint32_t sw = (uint32_t)(sps.pic_width_in_mbs_minus1 + 1) * 16;
    uint32_t sh = (uint32_t)(sps.pic_height_in_map_units_minus1 + 1) * 16;
    if (!g_stream.codec_ready || g_stream.width != sw || g_stream.height != sh) {
        if (stream_init_h264_codec(&sps) != 0) {
            free(vcls);
            return -1;
        }
        if (stream_ensure_work(max_nal, copy_len, copy_len) != 0) {
            free(vcls);
            return -1;
        }
    }
    struct frame_desc fd;
    memset(&fd, 0, sizeof(fd));
    fd.first_vcl = 0;
    fd.vcl_count = vc;
    fd.pps_id = pps_id;
    fd.sps = sps;
    fd.pps = pps;
    int r = decode_frame(ctx, data, &fd, vcls, -1, g_stream.frame_no++,
            g_stream.rbsp, g_stream.eb_map, g_stream.frame_copy,
            g_stream.frame_copy_cap, out_buf, out_cap);
    free(vcls);
    if (r != 0)
        return -1;
    *out_len = ctx->linear_size;
    if (width) *width = (int)ctx->width;
    if (height) *height = (int)ctx->height;
    if (stride) *stride = (int)ctx->stride;
    return 0;
}

static int stream_decode_hevc(const uint8_t* data, uint32_t len,
        uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len,
        int* width, int* height, int* stride)
{
    struct avd_ctx* ctx = g_stream.ctx;
    struct hevc_vcl* vcls = (struct hevc_vcl*)calloc(1024, sizeof(*vcls));
    if (!vcls)
        return -1;
    uint32_t vc = 0;
    uint32_t cursor = 0;
    struct nal_unit nu;
    uint32_t max_nal = 0;
    uint32_t copy_len = 0;
    int32_t first_poc = 0;
    bool first_poc_set = false;
    while (next_hevc_nal(data, len, &cursor, &nu)) {
        if (nu.type == 32 || nu.type == 33 || nu.type == 34 ||
                nu.type == 39 || nu.type == 40) {
            int rc = h265_decode_nal_unit(g_stream.h265,
                    (uint8_t*)(data + nu.off), (int)nu.len);
            if (rc == 0) {
                if (nu.type == 33) {
                    uint8_t id = g_stream.h265->tmp_sps.sps_seq_parameter_set_id;
                    if (id < 16) g_stream.h265_sps_seen[id] = true;
                } else if (nu.type == 34) {
                    uint8_t id = g_stream.h265->tmp_pps.pps_pic_parameter_set_id;
                    if (id < 64) g_stream.h265_pps_seen[id] = true;
                }
            }
            continue;
        }
        if (!hevc_is_vcl(nu.type))
            continue;
        int rc = h265_decode_nal_unit(g_stream.h265,
                (uint8_t*)(data + nu.off), (int)nu.len);
        if (rc != 0)
            continue;
        if (vc >= 1024) {
            free(vcls);
            return -1;
        }
        struct hevc_slice_header sh = g_stream.h265->sh;
        sh.short_term_rps = NULL;
        if (!first_poc_set) {
            first_poc = g_stream.h265->poc;
            first_poc_set = true;
        }
        if (nu.len > g_stream.rbsp_cap) {
            uint32_t ncap = align_up(nu.len, 4096);
            uint8_t* p = (uint8_t*)realloc(g_stream.rbsp, ncap);
            if (!p) { free(vcls); return -1; }
            g_stream.rbsp = p; g_stream.rbsp_cap = ncap;
        }
        if (nu.len > g_stream.eb_map_cap) {
            uint32_t ncap = align_up(nu.len, 4096);
            uint32_t* p = (uint32_t*)realloc(g_stream.eb_map, ncap * sizeof(uint32_t));
            if (!p) { free(vcls); return -1; }
            g_stream.eb_map = p; g_stream.eb_map_cap = ncap;
        }
        struct hevc_vcl* v = &vcls[vc];
        memset(v, 0, sizeof(*v));
        v->off = nu.off;
        v->len = nu.len;
        v->nal_type = (uint8_t)nu.type;
        v->tid1 = (uint8_t)(g_stream.h265->temporal_id + 1);
        v->sh = sh;
        uint32_t rlen = 0;
        if (nal_to_rbsp(data + nu.off, nu.len, g_stream.rbsp, &rlen,
                    g_stream.eb_map) == 0) {
            uint32_t rbsp_byte = (uint32_t)(sh.slice_header_size / 8 + 1);
            if (rbsp_byte < rlen)
                v->data_byte_offset = g_stream.eb_map[rbsp_byte];
        }
        vc++;
        if (nu.len > max_nal) max_nal = nu.len;
        copy_len += nu.len;
    }
    if (vc == 0) {
        free(vcls);
        *out_len = 0;
        return 0;
    }
    uint32_t pps_id = vcls[0].sh.pps_id;
    if (pps_id >= 64 || !g_stream.h265_pps_seen[pps_id]) {
        printf("avd: stream hevc missing pps %u\n", pps_id);
        free(vcls);
        return -1;
    }
    struct hevc_pps pps = g_stream.h265->pps_list[pps_id];
    uint8_t sid = pps.sps_id;
    if (sid >= 16 || !g_stream.h265_sps_seen[sid]) {
        printf("avd: stream hevc missing sps %u\n", sid);
        free(vcls);
        return -1;
    }
    struct hevc_sps sps = g_stream.h265->sps_list[sid];
    uint32_t sw = sps.pic_width_in_luma_samples;
    uint32_t sh = sps.pic_height_in_luma_samples;
    if (!g_stream.codec_ready || g_stream.width != sw || g_stream.height != sh) {
        if (stream_init_hevc_codec(&sps, &pps) != 0) {
            free(vcls);
            return -1;
        }
    }
    if (stream_ensure_work(max_nal, copy_len, copy_len) != 0) {
        free(vcls);
        return -1;
    }
    struct hevc_frame_desc fd;
    memset(&fd, 0, sizeof(fd));
    fd.first_vcl = 0;
    fd.vcl_count = vc;
    fd.pps_id = pps_id;
    fd.poc = first_poc;
    fd.sps = sps;
    fd.pps = pps;
    int r = hevc_decode_frame(ctx, data, vcls, &fd, -1, g_stream.frame_no++,
            g_stream.frame_copy, g_stream.frame_copy_cap, out_buf, out_cap);
    free(vcls);
    if (r != 0)
        return -1;
    *out_len = ctx->linear_size;
    if (width) *width = (int)ctx->width;
    if (height) *height = (int)ctx->height;
    if (stride) *stride = (int)ctx->stride;
    return 0;
}

static int stream_decode_vp9(const uint8_t* data, uint32_t len,
        uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len,
        int* width, int* height, int* stride)
{
    struct avd_ctx* ctx = g_stream.ctx;
    uint32_t ol = 0, ow = 0, oh = 0, os = 0;
    if (!ctx)
        return -1;
    if (avd_vp9_decode_packet(ctx, data, len, out_buf, out_cap, &ol,
                &ow, &oh, &os, g_stream.frame_no++, true) != 0)
        return -1;
    g_stream.codec_ready = true;
    g_stream.width = ow;
    g_stream.height = oh;
    g_stream.stride = os;
    if (out_len) *out_len = ol;
    if (width) *width = (int)ow;
    if (height) *height = (int)oh;
    if (stride) *stride = (int)os;
    return 0;
}

int avd_stream_decode(const uint8_t* data, uint32_t len,
        uint8_t* out_buf, uint32_t out_cap, uint32_t* out_len,
        int* width, int* height, int* stride)
{
    if (!g_stream.ctx || !data || len == 0)
        return -1;
    if (out_len)
        *out_len = 0;
    if (g_stream.codec == 1)
        return stream_decode_h264(data, len, out_buf, out_cap, out_len,
                width, height, stride);
    if (g_stream.codec == 2)
        return stream_decode_hevc(data, len, out_buf, out_cap, out_len,
                width, height, stride);
    if (g_stream.codec == 3)
        return stream_decode_vp9(data, len, out_buf, out_cap, out_len,
                width, height, stride);
    return -1;
}

void avd_stream_close(void)
{
    stream_clear_state();
    g_stream.codec = 0;
}
