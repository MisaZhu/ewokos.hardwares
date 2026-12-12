// SPDX-License-Identifier: Apache-2.0

#ifndef EWOK_TOQR_TILE_ATTENTION_RVV_H
#define EWOK_TOQR_TILE_ATTENTION_RVV_H

#include <stddef.h>

int toqr_tile_attention_gqa(const float *q, const float *k, const float *v, float *out,
                            int heads, int active_heads, int kv_heads, int hd, int plen, float scale);

int toqr_tile_rope(float *x, int rows, int cols, int heads, int pos0, float base,
                   const float *freq, size_t pairs, int split_half);

#endif
