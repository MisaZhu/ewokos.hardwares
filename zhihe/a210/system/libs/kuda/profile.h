// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TORQ_PROFILE_H
#define A210_TORQ_PROFILE_H

#include <stdint.h>
#include <ewoksys/fine_cnt.h>

struct torq_cost {
    uint64_t ticks, scale_ticks;
    uint64_t gemm_ticks, act_ticks;
    unsigned long gemm, gemv, scale_tiles, fast_tiles;
    unsigned long scale_hits, wide_panels, wide_rows;
};

struct torq_phase {
    struct torq_cost q4, q6;
    uint64_t attention_ticks;
    uint64_t qk_ticks, softmax_ticks, pv_ticks;
    uint64_t k_pack_ticks, v_pack_ticks;
    unsigned long k_blocks, v_blocks;
    unsigned long single_v_calls, single_v_blocks;
    unsigned long v_cache_calls, v_write_rows, v_fill_rows;
    uint64_t v_write_ticks, v_fill_ticks;
    unsigned long attention_calls, attention_rows, attention_batches;
};

/* The A210 backend runs all launches synchronously on the calling thread. */
void torq_profile_set(struct torq_phase *phases, const int *output_count);
struct torq_phase *torq_profile_current(void);

#endif
