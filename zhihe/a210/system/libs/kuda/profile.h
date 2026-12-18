// SPDX-License-Identifier: Apache-2.0
#ifndef A210_TORQ_PROFILE_H
#define A210_TORQ_PROFILE_H

#include <stdint.h>
#include <ewoksys/fine_cnt.h>

struct torq_cost {
    uint64_t ticks, scale_ticks;
    unsigned long gemm, gemv, scale_tiles;
};

struct torq_phase {
    struct torq_cost q4, q6;
    uint64_t attention_ticks;
    unsigned long attention_calls;
};

/* The A210 backend runs all launches synchronously on the calling thread. */
void torq_profile_set(struct torq_phase *phases, const int *output_count);
struct torq_phase *torq_profile_current(void);

#endif
