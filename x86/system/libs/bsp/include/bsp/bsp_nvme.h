#ifndef BSP_NVME_H
#define BSP_NVME_H

#include <stdint.h>

/*
 * x86 用户态 NVMe HCD — PCI 探测(class 0108) + BAR0 映射 + 轮询队列 I/O。
 * API 与 raspi5 bsp_nvme 保持一致, nvmefsd 无需修改即可复用。
 */

int bsp_nvme_init(void);

int32_t bsp_nvme_read(uint64_t start_lba, void *buf, uint32_t count);
int32_t bsp_nvme_write(uint64_t start_lba, const void *buf, uint32_t count);
uint64_t bsp_nvme_get_block_count(void);
uint32_t bsp_nvme_get_block_size(void);

/*
 * Flush the device's volatile write cache (durability barrier for
 * journaled filesystem commits).  Returns 0 on success.  A backend
 * without a flush command returns 0 (same behaviour as the libsd path
 * with no flush callback).
 */
int32_t bsp_nvme_flush(void);

/* ---- zero-copy / scattered read: uniform bsp_nvme contract ----
 * A machine whose controller cannot fill a caller DMA buffer directly
 * returns -1 here and reports no capability bits, so generic consumers
 * (sdfsd) fall back to the ordinary bsp_nvme_read() path at runtime.
 * No consumer needs machine-specific #ifdefs. */
#define BSP_NVME_CAP_PHYS 0x1u
#define BSP_NVME_CAP_SG   0x2u

/* One extent: a whole number of blocks landing in a physically contiguous,
 * page-aligned, DMA-reachable caller buffer. */
typedef struct {
	uint64_t start_lba;
	uint64_t buf_phys;
	uint64_t bytes;
} bsp_nvme_sg_t;

/* Read into a caller DMA buffer with no bounce copy.
 * Returns count, or negative on error / unsupported. */
int32_t bsp_nvme_read_phys(uint64_t start_lba, void *buf, uint64_t buf_phys,
		uint32_t count);

/* Write from a caller DMA buffer with no bounce copy.
 * Returns count, or negative on error / unsupported. */
int32_t bsp_nvme_write_phys(uint64_t start_lba, const void *buf,
		uint64_t buf_phys, uint32_t count);

/* Read several extents keeping the device pipeline full across their
 * boundaries.  Returns total bytes read, or negative on error / unsupported. */
int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t *segs, uint32_t nseg);

/* Bitwise BSP_NVME_CAP_*: which of the above this machine implements. */
uint32_t bsp_nvme_caps(void);

#endif
