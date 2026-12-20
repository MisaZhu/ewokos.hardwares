#ifndef NV_HW_PROFILE_H
#define NV_HW_PROFILE_H

#include <stdint.h>

enum {
    NV_GA10B_MAX_UNROLL = 4,
    NV_GA10B_MAX_UNROLL_AGGRESSIVE = 64,
    NV_GA10B_SCHEDULE_RUN_SLOTS = 96,
    NV_GA10B_ALLOCATABLE_GPRS = 253
};

struct nv_hw_profile {
    const char *name;
    uint32_t version;
    uint32_t sm;
    struct {
        uint32_t warp_lanes;
        uint32_t static_shared_bytes; /* Compiler gate, not the whole-SM capacity. */
        uint32_t allocatable_gprs;
        uint32_t reserved_gprs;
        uint32_t declared_gpr_granule;
        uint32_t min_declared_gprs;
        uint32_t registers_per_sm;
        uint32_t registers_per_block;
        uint32_t registers_per_warp_unit;
        uint32_t sm_subpartitions;
        uint32_t max_threads_per_block;
        uint32_t max_warps_per_sm;
    } resources;
    struct {
        uint32_t alu_cycles;
        uint32_t predicate_cycles;
        uint32_t conversion_cycles;
        uint32_t wide_high_cycles;
        uint32_t imma_cycles; /* Conservative result bound, not issue throughput. */
        uint32_t issue_cycles;
        uint32_t lsu_address_slots;
        uint32_t predicate_guard_slots;
        uint32_t shuffle_issue_cycles;
        uint32_t store_issue_cycles;
        uint32_t branch_issue_cycles;
    } timing;
    struct {
        uint32_t run_slots;
        uint32_t load_shadow_slots; /* Scheduling preference, not a correctness latency. */
        uint32_t shared_load_shadow_slots;
        uint32_t dependency_penalty;
        uint32_t load_priority;
        uint32_t weight_priority;
        uint32_t address_pairs;
        uint32_t compact_address_pairs;
        uint32_t mixed_address_pairs;
        uint32_t imma_load_pairs;
        uint32_t compact_imma_load_pairs;
        uint32_t max_unroll_iterations;
        uint32_t max_unroll_iterations_aggressive;
    } policy;
};

static inline const struct nv_hw_profile *nv_hw_ga10b(void)
{
    /* Slot guards are independent of cycle delays; never substitute one for the other. */
    static const struct nv_hw_profile p = {
        "ga10b", 1, 87,
        {32, 48 * 1024, NV_GA10B_ALLOCATABLE_GPRS, 2, 8, 32,
         65536, 65536, 256, 4, 1024, 48},
        {6, 13, 17, 13, 82, 1, 8, 4, 2, 4, 5},
        {NV_GA10B_SCHEDULE_RUN_SLOTS, 64, 64, 1000, 20000, 10000,
         8, 2, 4, 8, 4, NV_GA10B_MAX_UNROLL, NV_GA10B_MAX_UNROLL_AGGRESSIVE}
    };
    return &p;
}

static inline uint32_t nv_hw_load_shadow_slots(const struct nv_hw_profile *p,
                                             int shared)
{
    return shared ? p->policy.shared_load_shadow_slots : p->policy.load_shadow_slots;
}

static inline uint32_t nv_hw_declared_gprs(const struct nv_hw_profile *p,
                                          uint32_t max_reg)
{
    uint32_t n = max_reg + p->resources.reserved_gprs;
    uint32_t unit = p->resources.declared_gpr_granule;
    n = (n + unit - 1) / unit * unit;
    return n < p->resources.min_declared_gprs ? p->resources.min_declared_gprs : n;
}

#endif
