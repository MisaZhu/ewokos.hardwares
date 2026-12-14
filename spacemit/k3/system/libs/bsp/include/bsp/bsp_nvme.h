#ifndef BSP_NVME_H
#define BSP_NVME_H

#include <stdint.h>

/* Shared BSP NVMe block API (same contract on every machine, so generic
 * consumers like sdfsd compile unchanged).  On K3 the real hardware path
 * goes through pcied (/dev/pcie0) + the polled NVMe driver in <bsp/nvme.h>;
 * under QEMU (no PCIe model) bsp_nvme_init() simply fails. */

int bsp_nvme_init(void);

int32_t bsp_nvme_read(uint64_t start_lba, void* buf, uint32_t count);
int32_t bsp_nvme_write(uint64_t start_lba, const void* buf, uint32_t count);

uint64_t bsp_nvme_get_block_count(void);
uint32_t bsp_nvme_get_block_size(void);
int32_t bsp_nvme_flush(void);

#define BSP_NVME_CAP_PHYS 0x1u
#define BSP_NVME_CAP_SG   0x2u

typedef struct {
	uint64_t start_lba;
	uint64_t buf_phys;
	uint64_t bytes;
} bsp_nvme_sg_t;

int32_t bsp_nvme_read_phys(uint64_t start_lba, void *buf, uint64_t buf_phys,
		uint32_t count);

int32_t bsp_nvme_write_phys(uint64_t start_lba, const void *buf,
		uint64_t buf_phys, uint32_t count);
int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t *segs, uint32_t nseg);
uint32_t bsp_nvme_caps(void);

#endif
