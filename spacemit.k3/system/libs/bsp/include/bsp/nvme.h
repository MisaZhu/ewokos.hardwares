#ifndef __K3_NVME_H
#define __K3_NVME_H

/*
 * User-space NVMe driver for the SpacemiT K3 M.2 slots.
 *
 * The pcied bus owner brings up the PCIe root complexes (port0 M-key Gen3
 * x4, port3 Gen3 x1) and publishes the enumeration snapshot; this driver
 * maps BAR0 through the outbound MEM aperture and drives the controller
 * with polled admin + I/O queues.
 *
 * DMA buffers come from the uncached sys_dma pool.  The board IOMMU is
 * bypassed, so the device consumes CPU physical addresses directly; K3
 * DRAM sits above 4G and PRP entries carry full 64-bit addresses.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <ewoksys/ewokdef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NVME_SLOT_PORT0 0   /* pcie@80000000 M.2 M-key Gen3 x4 */
#define NVME_SLOT_PORT3 1   /* pcie@80c00000 Gen3 x1 */

#define NVME_MAX_XFER     (512U * 1024U)
#define NVME_IO_QSIZE     64U
#define NVME_ADMIN_QSIZE  16U

typedef struct {
	int      slot;            /* NVME_SLOT_* */
	int      bus, dev, fn;
	uint16_t vid, did;
	uint32_t class_code;      /* 24-bit base<<16 | sub<<8 | prog-if */

	uint64_t bar0_bus;        /* BAR0 value as seen on the PCI bus */
	uint64_t bar0_phys;       /* translated CPU physical address */
	uint32_t bar0_size;
	bool     bar0_64bit;

	uint16_t command;         /* PCI command register */
	uint16_t link_status;     /* PCIe link status (root port) */
} nvme_pci_dev_t;

typedef struct {
	bool     used;
	int      slot;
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

/* Scan one root complex for NVMe functions.  Returns the number found
 * (0..max) or a negative errno. */
int k3_pcie_scan(int slot, nvme_pci_dev_t* out, int max);

/* PCIe link status (negotiated speed/width) of one function. */
int k3_pcie_link(int slot, int bus, int dev, int fn,
		uint32_t* speed, uint32_t* width);

/* Initialize the controller on the given device (admin queues + identify
 * + one I/O queue pair).  Returns 0 on success. */
int nvme_open(nvme_info_t* info, const nvme_pci_dev_t* dev);

/* Polled block I/O.  Blocks are logical blocks (info->block_size). */
int nvme_read(uint64_t lba, void* dst, uint32_t blocks);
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
