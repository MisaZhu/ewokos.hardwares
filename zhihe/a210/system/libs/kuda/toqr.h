// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TOQR_H
#define A210_TOQR_H

#include <stddef.h>
#include <stdint.h>

#define TOQR_MODULE_IMAGE "TOQR/1\nvec_add(f32[],f32[],f32[],i32)\n"

#define TOQR_LLAMA_TILE "TOQR/1 llama-libllm-v1 backend=torq-tile-rvv\n"
#define TOQR_LLAMA_PATH "/etc/toqr/llama-torq-tile.torq"
#define TOQR_DEVICE_NAME "TORQ / TORQ-Tile RVV"

enum toqr_op {
    TOQR_ADD, TOQR_MUL, TOQR_SILU, TOQR_RMS, TOQR_FP32_GEMV,
    TOQR_Q4_GEMV, TOQR_Q6_GEMV, TOQR_Q4_ROW, TOQR_Q6_ROW,
    TOQR_ROPE, TOQR_NEOX, TOQR_NEOX_SCALE, TOQR_GQA, TORQ_PREPACK,
    TORQ_Q4_GEMM, TORQ_Q6_GEMM,
    /* Keep last so the serial control can omit this optional entry. */
    TORQ_GQA_ROWS, TOQR_OP_COUNT
};

enum { TOQR_K_BLOCK = 256, TOQR_Q4_K_BYTES = 144, TOQR_Q6_K_BYTES = 210 };

int toqr_rvv_available(void);
int torq_current_hart(unsigned long *hart);
unsigned long toqr_launches(enum toqr_op op);
void torq_gqa_enable(int enabled);

struct torq_q4_stats {
    unsigned long panels, rows;
    unsigned long wide_panels, wide_rows;
};

enum torq_q4_mode {
    TORQ_Q4_SERIAL, TORQ_Q4_FOUR, TORQ_Q4_STRIDED, TORQ_Q4_WIDE
};

struct torq_q4_corrections {
    int16_t center[8][8];
    float scaled_sum[8][8];
};

struct torq_q6_stats {
    unsigned long panels, rows, saved_passes;
};

#ifdef __cplusplus
extern "C" {
#endif
void torq_q4_enable(int mode);
int torq_q4_mode_get(void);
/* One packed 256-column block: 5..8 tokens, one output tile, sa[m],
 * sums[m][16]. With grouped scales, scale and minimum are each [8][nr]
 * instead of [nr][8]. The optional C uses the same stride as D. */
void torq_q4_prepare(struct torq_q4_corrections *fix, size_t m,
                     const float *sa, const int16_t *sums);
void torq_q4_wide(size_t m, size_t nr, const int8_t *a, const uint8_t *b,
                  const float *sa, const struct torq_q4_corrections *fix,
                  const float *scale, const float *c, float *d, size_t ld, int grouped);
void torq_q4_single(size_t nr, const int8_t *a, const uint8_t *b, float sa,
                    const int16_t *sums, const float *scale, const float *c, float *d);
void torq_q4_gemv(size_t nr, const int8_t *a, const uint8_t *b, float sa,
                  const int16_t *sums, const float *scale, const float *c, float *d, int grouped);
void torq_q6_gemv(size_t nr, const int8_t *a, const uint8_t *b, float sa,
                  const int16_t *sums, const float *scale, const float *c, float *d, int grouped);
void torq_q6_grouped_panel(size_t m, size_t nr, const int8_t *a, const uint8_t *b,
                           const float *sa, const float *scale, const float *c, float *d, size_t ld);
void torq_q4_reset(void);
struct torq_q4_stats torq_q4_stats(void);
/* 1 shares up to four rows, 0 keeps TORQ-Tile's row pairs, -1 runs one at a time. */
void torq_q6_enable(int mode);
int torq_q6_mode_get(void);
void torq_q6_reset(void);
struct torq_q6_stats torq_q6_stats(void);
#ifdef __cplusplus
}
#endif

/* An empty layout denotes ordinary GGUF bytes. */
struct torq_layout {
    size_t rows, stride, block_bytes, lanes;
    float *scales;
    int grouped, extra_cache;
};

struct torq_pack_stats {
    unsigned long matrices, prepacked_tiles, reused_tiles, online_tiles;
    unsigned long scratch_bytes, prepack_us;
    unsigned long scale_bytes, scale_hits, scale_expansions, batch_reuses;
    unsigned long streamed_tiles;
    unsigned long extra_bytes, q6_extra_bytes;
};

void torq_configure(int prepack, int cache_scales, int stream_gemv);
void torq_gemv_enable(int q4, int q6);
void torq_q4_cache_extra(int enabled);
void torq_q6_cache_extra(int enabled);
struct torq_pack_stats torq_pack_stats(void);
void torq_prepack(void *data, struct torq_layout *layout, size_t rows,
                  size_t stride, size_t block_bytes, size_t available);
void torq_drop_layout(struct torq_layout *layout);
void torq_rvv_quant_gemm(const void *weights, const float *x, float *y,
                         int tokens, int rows, int cols, size_t block_bytes,
                         const struct torq_layout *layout, size_t offset);
int torq_restore(void *data, struct torq_layout *layout);
void torq_read_gguf(const void *data, const struct torq_layout *layout,
                    size_t offset, void *out, size_t bytes);

#endif
