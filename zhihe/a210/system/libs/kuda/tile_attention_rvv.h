// SPDX-License-Identifier: Apache-2.0

#ifndef EWOK_TOQR_TILE_ATTENTION_RVV_H
#define EWOK_TOQR_TILE_ATTENTION_RVV_H

#include <stddef.h>

enum {
    TORQ_GQA_TILE = 4, TORQ_GQA_LIMIT = 2048,
    TORQ_GQA_QUERIES = 16, TORQ_GQA_BLOCK = 48, TORQ_GQA_HD = 128
};

/* K and uncached V reuse this per-module block. Persistent V data
 * belongs to the underlying device allocation, outside this scratch. */
struct torq_gqa_workspace {
    int transpose_k, pack_v, decode_v, cache_v;
    float scores[TORQ_GQA_TILE * TORQ_GQA_LIMIT];
    float extra[];
};

void torq_gqa_layout(int transpose_k, int pack_v);
void torq_gqa_decode_v(int enabled);
void torq_gqa_cache_v(int enabled);
size_t torq_gqa_cache_bytes(void);
void torq_copy_values(float *dst, const float *src, size_t rows,
                      size_t kv_heads, size_t hd, size_t capacity);

static inline int torq_gqa_can_pack(int plen, int hd)
{
    return plen >= 16 && hd <= TORQ_GQA_HD;
}

void toqr_tile_attention_gqa(const float *q, const float *k, const float *v, float *out,
                             int heads, int active_heads, int kv_heads, int hd, int plen,
                             float scale, float *scores);
void torq_tile_gqa_rows(const float *q, const float *k, const float *v, float *out,
                        int heads, int kv_heads, int hd, int plen, int rows,
                        float scale, struct torq_gqa_workspace *work, size_t v_capacity);

int toqr_tile_rope(float *x, int rows, int cols, int heads, int pos0, float base,
                   const float *freq, size_t pairs, int split_half);

#endif
