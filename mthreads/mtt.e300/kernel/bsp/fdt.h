#ifndef MTT_E300_FDT_H
#define MTT_E300_FDT_H

#include <stddef.h>
#include <stdint.h>

#define MTT_E300_FDT_MAX_SIZE (256 * 1024)
#define MTT_E300_MAX_RESV     32

struct mtt_e300_resv_range {
    uint64_t base;
    uint64_t size;
};

struct mtt_e300_platform_info {
    uint64_t ram_base;
    uint64_t ram_size;
    uint64_t initrd_start;
    uint64_t initrd_end;
    uint64_t timebase_hz;
    uint32_t resv_count;
    struct mtt_e300_resv_range resv[MTT_E300_MAX_RESV];
    char model[64];
};

int mtt_e300_fdt_parse(const void* fdt, struct mtt_e300_platform_info* info);

#endif
