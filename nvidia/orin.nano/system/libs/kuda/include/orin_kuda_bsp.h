/*
 * orin_kuda_bsp.h - GA10B (sm_87) device model and cubin image entry points
 * shared by the hardware backend, the sim hooks and the host selftest.
 */
#ifndef ORIN_KUDA_BSP_H
#define ORIN_KUDA_BSP_H

#include <kuda.h>
#include <stdint.h>
#include <stddef.h>

#define KUDA_GA10B_SM               87
#define KUDA_GA10B_MAX_WARPS_PER_SM 48
#define KUDA_GA10B_NSMEM            8

extern const uint16_t kuda_ga10b_smem_kb[KUDA_GA10B_NSMEM];
CUresult kuda_ga10b_device_attr(CUdevice_attribute attrib, int *pi);

/* Parse a cubin into the core's format-neutral kernel table.  upload != 0
 * also hands the image to libga10b (hardware path only; KUDA_SIM builds
 * compile the upload out).  The core owns mod->image_copy afterwards. */
CUresult orin_module_parse(CUmodule mod, const void *image, size_t size_hint,
                           int upload);

#endif /* ORIN_KUDA_BSP_H */