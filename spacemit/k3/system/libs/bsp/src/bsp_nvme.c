/*
 * BSP NVMe glue for the SpacemiT K3 M.2 slots.
 *
 * Forwards the shared <bsp/bsp_nvme.h> block API onto the machine's
 * user-space NVMe driver (<bsp/nvme.h>).  The driver polls its queues,
 * so every call here is synchronous; transfers larger than the
 * controller's MDTS limit are chunked inside nvme_read/nvme_write.
 */
#include <bsp/bsp_nvme.h>
#include <bsp/nvme.h>
#include <ewoksys/klog.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* The underlying driver keeps ONE shared DMA arena and queue state for
 * all commands, so every entry point must serialize. */
static pthread_mutex_t _nvme_lock = PTHREAD_MUTEX_INITIALIZER;

int bsp_nvme_init(void) {
	nvme_pci_dev_t dev;
	nvme_info_t info;
	int found;

	memset(&dev, 0, sizeof(dev));
	pthread_mutex_lock(&_nvme_lock);
	found = k3_pcie_scan(NVME_SLOT_PORT0, &dev, 1);
	klog("bsp_nvme: port0 scan=%d\n", found);
	if (found <= 0) {
		found = k3_pcie_scan(NVME_SLOT_PORT3, &dev, 1);
		klog("bsp_nvme: port3 scan=%d\n", found);
	}
	if (found > 0)
		klog("bsp_nvme: selected slot=%d %02x:%02x.%x %04x:%04x "
				"bar=%llx phys=%llx cmd=%04x\n", dev.slot, dev.bus,
				dev.dev, dev.fn, dev.vid, dev.did,
				(unsigned long long)dev.bar0_bus,
				(unsigned long long)dev.bar0_phys, dev.command);
	if (found <= 0) {
		pthread_mutex_unlock(&_nvme_lock);
		return -1;
	}

	if (nvme_open(&info, &dev) != 0) {
		klog("bsp_nvme: nvme_open failed slot=%d %02x:%02x.%x\n",
				dev.slot, dev.bus, dev.dev, dev.fn);
		pthread_mutex_unlock(&_nvme_lock);
		return -1;
	}
	pthread_mutex_unlock(&_nvme_lock);
	return 0;
}

int32_t bsp_nvme_read(uint64_t start_lba, void *buf, uint32_t count) {
	int rc;

	if (buf == NULL || count == 0)
		return -1;
	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_read(start_lba, buf, count) == (int)count ?
		(int32_t)count : -1;
	pthread_mutex_unlock(&_nvme_lock);
	return rc;
}

int32_t bsp_nvme_write(uint64_t start_lba, const void *buf, uint32_t count) {
	int rc;

	if (buf == NULL || count == 0)
		return -1;
	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_write(start_lba, buf, count) == (int)count ?
		(int32_t)count : -1;
	pthread_mutex_unlock(&_nvme_lock);
	return rc;
}

uint64_t bsp_nvme_get_block_count(void) {
	nvme_info_t* info = nvme_current();
	if (info == NULL || !info->used)
		return 0;
	return info->nsze;
}

uint32_t bsp_nvme_get_block_size(void) {
	nvme_info_t* info = nvme_current();
	if (info == NULL || !info->used)
		return 0;
	return info->block_size;
}

int32_t bsp_nvme_flush(void) {
	int rc;

	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_flush() == 0 ? 0 : -1;
	pthread_mutex_unlock(&_nvme_lock);
	return rc;
}

/* sdfsd dev.cmd hook (weak extern in the shared sdfsd). */
char* bsp_sdfsd_cmd(int argc, char** argv) {
	char buf[192];
	int rc;

	if (argc <= 0 || argv == NULL || argv[0] == NULL)
		return NULL;
	if (strcmp(argv[0], "help") == 0)
		return strdup("sdfsd bsp commands: apst sleep wake\n");
	if (strcmp(argv[0], "apst") == 0) {
		pthread_mutex_lock(&_nvme_lock);
		nvme_power_report(buf, sizeof(buf));
		pthread_mutex_unlock(&_nvme_lock);
		return strdup(buf);
	}
	if (strcmp(argv[0], "sleep") == 0 || strcmp(argv[0], "wake") == 0) {
		bool sleep = argv[0][0] == 's';
		pthread_mutex_lock(&_nvme_lock);
		rc = sleep ? nvme_sleep() : nvme_wake();
		pthread_mutex_unlock(&_nvme_lock);
		snprintf(buf, sizeof(buf), "%s: %s\n", argv[0],
				rc == 0 ? "ok" : "failed");
		return strdup(buf);
	}
	return NULL;
}

/* Zero-copy / scattered read: not implemented on this machine. */
int32_t bsp_nvme_read_phys(uint64_t start_lba, void* buf, uint64_t buf_phys,
		uint32_t count) {
	(void)start_lba; (void)buf; (void)buf_phys; (void)count;
	return -1;
}

int32_t bsp_nvme_write_phys(uint64_t start_lba, const void* buf,
		uint64_t buf_phys, uint32_t count) {
	(void)start_lba; (void)buf; (void)buf_phys; (void)count;
	return -1;
}

int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t* segs, uint32_t nseg) {
	(void)segs; (void)nseg;
	return -1;
}

uint32_t bsp_nvme_caps(void) {
	return 0;
}