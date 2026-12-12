/*
 * k3_model.c - SpacemiT K3 device model for the CPU sim path.
 *
 * EwokOS runs on the 8 X100 cores (2.4 GHz, 4 MB L2 per 4-core cluster);
 * memory is 2x32-bit LPDDR5-6400 (51.2 GB/s theoretical).  Sources:
 * ~/work/k3/docs/K3_architecture_paper.txt §3.1 and
 * ~/work/k3/docs/spacemit-hardware/K3_datasheet_zh.txt §2.1/§2.3.
 * The A100 RVV/IME domain is not enabled under EwokOS yet, so it is not
 * modeled here.  Thread/shared-memory limits are the sim backend's software
 * execution limits (same as the generic fallback), not hardware carveouts.
 */
#include "k3_kuda_bsp.h"

#define K3_X100_CORES   8
#define K3_L2_BYTES     (8 * 1024 * 1024)  /* 2 clusters x 4 MB */

CUresult kuda_k3_device_attr(CUdevice_attribute attrib, int *pi)
{
    switch (attrib) {
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_BLOCK:          *pi = 1024; break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_X:                *pi = 1024; break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Y:                *pi = 1024; break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCK_DIM_Z:                *pi = 64; break;
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_X:                 *pi = 0x7fffffff; break;
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Y:                 *pi = 65535; break;
    case KU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_Z:                 *pi = 65535; break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK:    *pi = 48 * 1024; break;
    case KU_DEVICE_ATTRIBUTE_TOTAL_CONSTANT_MEMORY:          *pi = 64 * 1024; break;
    case KU_DEVICE_ATTRIBUTE_WARP_SIZE:                      *pi = 32; break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_BLOCK:        *pi = 65536; break;
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:                     *pi = 2400000; break; /* kHz, X100 */
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:           *pi = K3_X100_CORES; break;
    case KU_DEVICE_ATTRIBUTE_INTEGRATED:                     *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_CAN_MAP_HOST_MEMORY:            *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_CONCURRENT_KERNELS:             *pi = 0; break; /* sim launches are synchronous */
    case KU_DEVICE_ATTRIBUTE_MEMORY_CLOCK_RATE:              *pi = 3200000; break; /* kHz, LPDDR5-6400 */
    case KU_DEVICE_ATTRIBUTE_GLOBAL_MEMORY_BUS_WIDTH:        *pi = 64; break; /* 2 x 32-bit */
    case KU_DEVICE_ATTRIBUTE_L2_CACHE_SIZE:                  *pi = K3_L2_BYTES; break;
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_MULTIPROCESSOR: *pi = 1024; break;
    case KU_DEVICE_ATTRIBUTE_ASYNC_ENGINE_COUNT:             *pi = 0; break;
    case KU_DEVICE_ATTRIBUTE_UNIFIED_ADDRESSING:             *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:       *pi = 0; break; /* CPU device */
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:       *pi = 0; break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_MULTIPROCESSOR:
        *pi = 48 * 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR: *pi = 65536; break;
    case KU_DEVICE_ATTRIBUTE_COOPERATIVE_LAUNCH:             *pi = 0; break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK_OPTIN:
        *pi = 48 * 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:  *pi = 16; break;
    case KU_DEVICE_ATTRIBUTE_RESERVED_SHARED_MEMORY_PER_BLOCK: *pi = 0; break;
    default:
        return KUDA_ERROR_INVALID_VALUE;
    }
    return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
    return kuda_k3_device_attr(attrib, pi);
}