#ifndef BCM2712_PLATFORM_H
#define BCM2712_PLATFORM_H

#include <stdint.h>

/*
 * BCM2712 platform data published by the kernel through
 * sys_info_t.platform_data (same 128-byte channel as the qcom8gen3 / K3
 * boards use). It carries facts that user-space drivers cannot read
 * themselves without a kernel detour.
 */

#define BCM2712_PLATFORM_DATA_MAGIC   0x42323731U   /* "B271" */
#define BCM2712_PLATFORM_DATA_VERSION 1U

/* SoC stepping. C0/C1 share the "C" pinctrl register layout, D0 differs. */
#define BCM2712_STEP_UNKNOWN 0U
#define BCM2712_STEP_C       1U
#define BCM2712_STEP_D0      2U

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t stepping;          /* BCM2712_STEP_* */
    uint32_t reserved[29];      /* pad to PLATFORM_DATA_SIZE (128) */
} bcm2712_platform_data_t;

typedef char bcm2712_platform_data_size_check[
    (sizeof(bcm2712_platform_data_t) == 128) ? 1 : -1];

#endif
