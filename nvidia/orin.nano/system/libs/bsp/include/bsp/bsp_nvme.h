#ifndef BSP_NVME_H
#define BSP_NVME_H

#define BSP_NVME_HAS_INIT_DIAGNOSTICS 1

#include <stdint.h>

/*
 * Shared BSP NVMe block API (same contract as the 8gen3/raspi5/x86 headers,
 * so generic consumers like sdfsd compile unchanged against any machine).
 *
 * The Orin implementation wraps the user-space NVMe driver (<bsp/nvme.h>).
 * Unlike the 8gen3 machine there is no PCIe owner daemon here: bsp_nvme_init()
 * cold-owns PCIe controller C4 itself (BPMP power/clock/reset, P2U PHY, appl
 * + DBI config, LTSSM link training), enumerates the slot and assigns BAR0
 * before opening the controller.
 */

/*
 * Bring up PCIe C4, scan it for an NVMe controller and initialise it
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

/* Flush the device's volatile write cache.  Returns 0 on success. */
int32_t bsp_nvme_flush(void);

#endif
