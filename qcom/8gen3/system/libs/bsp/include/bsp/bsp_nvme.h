#ifndef BSP_NVME_H
#define BSP_NVME_H

#define BSP_NVME_HAS_INIT_DIAGNOSTICS 1

#include <stdint.h>

/*
 * Shared BSP NVMe block API (same contract as the raspi5/x86 headers, so
 * generic consumers like sdfsd compile unchanged against any machine).
 *
 * The QCOM8GEN3 implementation wraps the user-space NVMe driver (<bsp/nvme.h>):
 * it consumes the PCIe enumeration snapshot published by /dev/pcie0, so
 * the PCIe owner daemon must already be running when bsp_nvme_init() is
 * called.
 */

/*
 * Scan both M.2 root complexes for an NVMe controller and initialise it
 * (admin queues + identify + one I/O queue pair).
 * Returns 0 on success, negative on error.
 */
int bsp_nvme_init(void);

/* Diagnostic checkpoint retained when the target only exposes the final
 * sdfsd error line. */
int bsp_nvme_last_init_stage(void);
uint32_t bsp_nvme_last_cc(void);
uint32_t bsp_nvme_last_csts(void);

/*
 * Read blocks from NVMe storage into buf.
 *   start_lba  — logical block address (in NVMe blocks, typically 512 B)
 *   buf        — destination buffer
 *   count      — number of blocks to read
 * Returns the number of blocks read, or negative on error.
 */
int32_t bsp_nvme_read(uint64_t start_lba, void *buf, uint32_t count);

/*
 * Write blocks to NVMe storage from buf.
 *   start_lba  — logical block address
 *   buf        — source buffer
 *   count      — number of blocks to write
 * Returns the number of blocks written, or negative on error.
 */
int32_t bsp_nvme_write(uint64_t start_lba, const void *buf, uint32_t count);

/*
 * Return the total number of addressable LBA blocks.
 * Only valid after bsp_nvme_init() succeeds.
 */
uint64_t bsp_nvme_get_block_count(void);

/*
 * Return the block size in bytes (power of two, typically 512).
 * Only valid after bsp_nvme_init() succeeds.
 */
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
