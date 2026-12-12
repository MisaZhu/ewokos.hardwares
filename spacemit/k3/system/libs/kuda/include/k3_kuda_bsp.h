/*
 * k3_kuda_bsp.h - SpacemiT K3 CPU device model and cubin image entry points.
 *
 * K3 has no programmable GPU for EwokOS (the IMG Rogue DDK/firmware are
 * closed); compute runs on the X100 cores through the core's CPU sim
 * backend.  This BSP supplies the K3 device model, sm_8x cubin parsing and
 * the riscv-compiled C twins of the nvcc operator set.
 */
#ifndef K3_KUDA_BSP_H
#define K3_KUDA_BSP_H

#include <kuda.h>

/* cubin images accepted by the CPU twin path: sm_80..sm_89 (the ops set is
 * built for sm_87; twins bind by kernel name, arch-neutral C). */
#define K3_KUDA_SM_MAJOR 8

CUresult kuda_k3_device_attr(CUdevice_attribute attrib, int *pi);

#endif /* K3_KUDA_BSP_H */