// SPDX-License-Identifier: Apache-2.0

#ifndef EWOK_TOQR_TILE_ATTENTION_RVV_H
#define EWOK_TOQR_TILE_ATTENTION_RVV_H

#include <stddef.h>

enum {
    TORQ_GQA_TILE = 4, TORQ_GQA_LIMIT = 2048,
    TORQ_GQA_QUERIES = 16, TORQ_GQA_BLOCK = 48, TORQ_GQA_HD = 128
};

/* The module owns this scratch. K and V reuse the same block, and no
 * cached content survives a launch (including graph replay). */
struct torq_gqa_workspace {
    int transpose_k, pack_v, decode_v;
    float scores[TORQ_GQA_TILE * TORQ_GQA_LIMIT];
    float extra[];
};

void torq_gqa_layout(int transpose_k, int pack_v);
void torq_gqa_decode_v(int enabled);

static inline int torq_gqa_can_pack(int plen, int hd)
{
    return plen >= 16 && hd <= TORQ_GQA_HD;
}

void toqr_tile_attention_gqa(const float *q, const float *k, const float *v, float *out,
                             int heads, int active_heads, int kv_heads, int hd, int plen,
                             float scale, float *scores);
void torq_tile_gqa_rows(const float *q, const float *k, const float *v, float *out,
                        int heads, int kv_heads, int hd, int plen, int rows,
                        float scale, struct torq_gqa_workspace *work);

int toqr_tile_rope(float *x, int rows, int cols, int heads, int pos0, float base,
                   const float *freq, size_t pairs, int split_half);

#endif
