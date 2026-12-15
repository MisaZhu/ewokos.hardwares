#ifndef __ORIN_NVME_H
#define __ORIN_NVME_H

/*
 * User-space NVMe driver for the Jetson Orin Nano M.2 Key-M slot.
 *
 * The slot hangs off PCIe controller C4 (pcie@14160000, 4 lanes, carrier
 * J11).  Unlike the 8gen3 driver this one owns the root complex itself:
 * bsp_pcie_cold_own() powers the controller through BPMP, trains the link
 * and programs the outbound iATU, then the enumeration below assigns BAR0
 * and enables memory space + bus master before any doorbell is touched.
 *
 * DMA buffers come from the sys_dma pool, which arch_dma_range() caps
 * below 4GB, so the controller's 32-bit PRP entries address them directly
 * (same model as the Orin xHCI and ethernet drivers: no SMMU, no inbound
 * iATU).
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <ewoksys/ewokdef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NVME_MAX_XFER     (512U * 1024U)
#define NVME_IO_QSIZE     64U
#define NVME_ADMIN_QSIZE  16U

typedef struct {
	int      bus, dev, fn;
	uint16_t vid, did;
	uint32_t class_code;      /* 24-bit base<<16 | sub<<8 | prog-if */

	uint64_t bar0_bus;        /* BAR0 value as seen on the PCI bus */
	uint64_t bar0_phys;       /* translated CPU physical address */
	uint32_t bar0_size;
	bool     bar0_64bit;

	uint16_t command;         /* PCI command register */
	uint32_t link_speed;      /* negotiated PCIe speed (1..4) */
	uint32_t link_width;      /* negotiated PCIe width (1,2,4) */
} nvme_pci_dev_t;

typedef struct {
	bool     used;
	int      bus, dev, fn;
	char     model[41];
	char     serial[21];
	char     fw_rev[9];
	uint64_t nsze;            /* namespace size, logical blocks */
	uint32_t block_size;      /* bytes per logical block */
	uint32_t lba_shift;
	uint8_t  mdts;            /* max data transfer size (power of 2 pages) */
	uint32_t max_xfer;        /* bytes per command, capped by mdts/MPS */
	uint32_t dstrd;
	uint32_t io_qsize;
	uint16_t nn;              /* namespace count */
} nvme_info_t;

/* Cold-own PCIe C4 and scan it for NVMe functions (class 01h/08h/02h).
 * Returns the number found (0..max) or a negative errno. */
int orin_nvme_scan(nvme_pci_dev_t* out, int max);

/* Initialize the controller on the given device (admin queues + identify
 * + one I/O queue pair).  Returns 0 on success. */
int nvme_open(nvme_info_t* info, const nvme_pci_dev_t* dev);

/* Polled block I/O.  Blocks are logical blocks (info->block_size). */
int nvme_read(uint64_t lba, void* dst, uint32_t blocks);
int nvme_read_phys(uint64_t lba, void* dst_va, uint64_t dst_phys, uint32_t blocks);
int nvme_write(uint64_t lba, const void* src, uint32_t blocks);

/* Locate the Linux root filesystem partition in the currently opened
 * namespace.  GPT Linux filesystem/root GUIDs and MBR type 0x83 are
 * accepted; a raw ext filesystem image returns start_lba=0. */
int nvme_find_root_partition(uint64_t* start_lba, uint64_t* block_count);

/* Batched read: issue `depth` commands of `chunk` bytes starting at lba,
 * walk the whole range, optionally copying each chunk to dst.  When dst is
 * NULL the data stays in the DMA arena (raw link benchmark).  Returns the
 * number of bytes read, or a negative errno. */
int nvme_read_stream(uint64_t lba, void* dst, uint64_t bytes,
		uint32_t chunk, uint32_t depth, bool copy_out);

/* Batched write: pipeline `depth` commands of `chunk` bytes per batch from
 * a bounce arena, overlapping the memcpy of the next batch with the drive's
 * program latency.  chunk/depth are clamped to the arena, PRP pool and SQ.
 * Returns the number of bytes written, or a negative errno.
 * Completion means the drive acknowledged the writes (volatile cache);
 * call nvme_flush() for durability. */
int nvme_write_stream(uint64_t lba, const void* src, uint64_t bytes,
		uint32_t chunk, uint32_t depth);

/* Write from a caller buffer that is physically contiguous and DMA-reachable
 * (page aligned, below 4GB): the device reads it directly, no bounce copy.
 * Returns blocks written, or negative on error. */
int nvme_write_phys(uint64_t lba, const void* src_va, uint64_t src_phys,
		uint32_t blocks);

/* One physically contiguous, DMA-reachable destination range. */
typedef struct {
	uint64_t lba;
	uint64_t phys;
	uint64_t bytes;
} nvme_sg_seg_t;

/* Read several extents into one caller buffer without draining the batch
 * pipeline between them: a fragmented file read otherwise pays the pipeline
 * ramp-down once per extent.  Every segment must be page aligned, below 4GB
 * and a whole number of logical blocks.  Returns total bytes read. */
int nvme_read_stream_sg(const nvme_sg_seg_t* segs, uint32_t nseg,
		uint32_t chunk, uint32_t depth);

/* Largest per-batch depth nvme_read_stream() can honour; deeper requests
 * are silently clamped to it.  Benchmarks should print this rather than
 * the depth they asked for. */
uint32_t nvme_stream_max_depth(void);

/* Flush the controller's volatile write cache (durability barrier for
 * journaled filesystem commit paths).  Returns 0 on success. */
int nvme_flush(void);

/* Close the controller and release DMA memory. */
void nvme_close(void);

extern nvme_info_t* nvme_current(void);

/* Last initialisation checkpoint, retained for boards whose console only
 * shows the final sdfsd error line.  Values are stable until the next
 * nvme_open() attempt. */
int nvme_last_init_stage(void);
uint32_t nvme_last_cc(void);
uint32_t nvme_last_csts(void);

/* Disk power state.  The controller never changes power state on its own
 * (APST is switched off in nvme_open): nvme_sleep() moves it to the
 * deepest non-operational state inside the latency budget, nvme_wake()
 * returns it to PS0, and every I/O entry point wakes it first, so it
 * stays awake until the next nvme_sleep().  Both return 0 on success and
 * need the same serialization as the block I/O calls. */
int nvme_sleep(void);
int nvme_wake(void);

/* One-line power policy report: the boot-time APST disable outcome with
 * its Get Features readback, the commanded sleep state and whether the
 * disk is currently asleep. */
void nvme_power_report(char* buf, size_t n);

/* Machine dev.cmd hook for the shared sdfsd (weak there).  `devcmd / apst`
 * reports the power policy, which is programmed before vfsd/logd exist
 * and otherwise unobservable on boards without a kernel console;
 * `devcmd / sleep` and `devcmd / wake` drive nvme_sleep()/nvme_wake().
 * malloc'd reply, NULL for unknown commands. */
char* bsp_sdfsd_cmd(int argc, char** argv);

#ifdef __cplusplus
}
#endif

#endif
