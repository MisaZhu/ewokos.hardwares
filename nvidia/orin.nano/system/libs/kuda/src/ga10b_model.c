/*
 * ga10b_model.c - GA10B (Jetson Orin Nano, compute capability 8.7) device
 * model.  One table for both the orin backend and the CPU simulator, so
 * resource checks behave identically on either path.  Values are the sm_87
 * limits of NVIDIA's compute-capability table; the shared-memory figures
 * follow NVIDIA's occupancy calculator (kuda_occupancy.h), which gives 8.7
 * the same carveout ladder as 8.0 (up to 164KB per SM, 163KB opt-in per
 * block), not the 100KB of 8.6/8.9.  Not yet confirmed on hardware.
 */
#include "orin_kuda_bsp.h"

#define GA10B_SMS 8

const uint16_t kuda_ga10b_smem_kb[KUDA_GA10B_NSMEM] = {
    0, 8, 16, 32, 64, 100, 132, 164
};

CUresult kuda_ga10b_device_attr(CUdevice_attribute attrib, int *pi)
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
    case KU_DEVICE_ATTRIBUTE_CLOCK_RATE:                     *pi = 625000; break; /* kHz */
    case KU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT:           *pi = GA10B_SMS; break;
    case KU_DEVICE_ATTRIBUTE_INTEGRATED:                     *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_CAN_MAP_HOST_MEMORY:            *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_CONCURRENT_KERNELS:             *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_MEMORY_CLOCK_RATE:              *pi = 2133000; break; /* kHz, LPDDR5 */
    case KU_DEVICE_ATTRIBUTE_GLOBAL_MEMORY_BUS_WIDTH:        *pi = 128; break;
    case KU_DEVICE_ATTRIBUTE_L2_CACHE_SIZE:                  *pi = 512 * 1024; break;
    case KU_DEVICE_ATTRIBUTE_MAX_THREADS_PER_MULTIPROCESSOR:
        *pi = KUDA_GA10B_MAX_WARPS_PER_SM * 32;
        break;
    case KU_DEVICE_ATTRIBUTE_ASYNC_ENGINE_COUNT:             *pi = 2; break;
    case KU_DEVICE_ATTRIBUTE_UNIFIED_ADDRESSING:             *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR:       *pi = KUDA_GA10B_SM / 10; break;
    case KU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR:       *pi = KUDA_GA10B_SM % 10; break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_MULTIPROCESSOR:
        *pi = kuda_ga10b_smem_kb[KUDA_GA10B_NSMEM - 1] * 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_REGISTERS_PER_MULTIPROCESSOR: *pi = 65536; break;
    case KU_DEVICE_ATTRIBUTE_COOPERATIVE_LAUNCH:             *pi = 1; break;
    case KU_DEVICE_ATTRIBUTE_MAX_SHARED_MEMORY_PER_BLOCK_OPTIN:
        *pi = (kuda_ga10b_smem_kb[KUDA_GA10B_NSMEM - 1] - 1) * 1024;
        break;
    case KU_DEVICE_ATTRIBUTE_MAX_BLOCKS_PER_MULTIPROCESSOR:  *pi = 16; break;
    case KU_DEVICE_ATTRIBUTE_RESERVED_SHARED_MEMORY_PER_BLOCK: *pi = 1024; break;
    default:
        return KUDA_ERROR_INVALID_VALUE;
    }
    return KUDA_SUCCESS;
}

CUresult kuda_sim_device_attr(CUdevice_attribute attrib, int *pi)
{
    return kuda_ga10b_device_attr(attrib, pi);
}