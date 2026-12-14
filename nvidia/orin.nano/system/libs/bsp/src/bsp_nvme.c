/*
 * BSP NVMe glue for the Jetson Orin Nano M.2 Key-M slot (PCIe C4).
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
#include <stdlib.h>
#include <string.h>
#include <sd/sd.h>

/* The underlying driver keeps ONE shared DMA arena and queue state for
 * all commands.  Callers (e.g. sdfsd's multi_task workers under the
 * shared fs lock) issue concurrent block requests, so every entry point
 * must serialize; the polled queues make the serialized throughput
 * sufficient. */
static pthread_mutex_t _nvme_lock = PTHREAD_MUTEX_INITIALIZER;

static int nvme_sd_init(void) {
	nvme_pci_dev_t dev;
	nvme_info_t info;
	int found;

	memset(&dev, 0, sizeof(dev));
	pthread_mutex_lock(&_nvme_lock);
	found = orin_nvme_scan(&dev, 1);
	klog("bsp_nvme: PCIe C4 scan=%d\n", found);
	if (found > 0)
		klog("bsp_nvme: selected %02x:%02x.%x %04x:%04x "
				"bar=%llx phys=%llx cmd=%04x link=gen%u x%u\n",
				dev.bus, dev.dev, dev.fn, dev.vid, dev.did,
				(unsigned long long)dev.bar0_bus,
				(unsigned long long)dev.bar0_phys, dev.command,
				dev.link_speed, dev.link_width);
	if (found <= 0) {
		pthread_mutex_unlock(&_nvme_lock);
		return -1;
	}

	if (nvme_open(&info, &dev) != 0) {
		klog("bsp_nvme: nvme_open failed %02x:%02x.%x stage=%d "
				"cc=0x%08x csts=0x%08x\n", dev.bus, dev.dev, dev.fn,
				nvme_last_init_stage(), nvme_last_cc(),
				nvme_last_csts());
		pthread_mutex_unlock(&_nvme_lock);
		return -1;
	}
	pthread_mutex_unlock(&_nvme_lock);
	return 0;
}

/* libsd speaks 512-byte sectors; the controller speaks its own LBA size.
 * A 512-byte namespace maps 1:1.  A larger LBA needs the covering blocks
 * bounced, and a write must not clobber the rest of a partial block. */
static int32_t nvme_sd_rw(int32_t sector, void *buf, uint32_t count, int write)
{
	uint32_t bs = bsp_nvme_get_block_size();

	if (sector < 0 || buf == NULL || count == 0 || bs == 0)
		return -1;
	if (bs == 512) {
		int32_t rc = write ?
			bsp_nvme_write((uint64_t)(uint32_t)sector, buf, count) :
			bsp_nvme_read((uint64_t)(uint32_t)sector, buf, count);
		return rc == (int32_t)count ? 0 : -1;
	}
	uint32_t per = bs / 512;
	if (per == 0 || bs % 512 != 0)
		return -1;
	uint64_t first = (uint64_t)(uint32_t)sector / per;
	uint32_t skip = (uint32_t)sector % per;
	uint32_t nblk = (skip + count + per - 1) / per;
	uint8_t *tmp = (uint8_t *)malloc((size_t)nblk * bs);
	if (tmp == NULL)
		return -1;
	if (bsp_nvme_read(first, tmp, nblk) != (int32_t)nblk) {
		free(tmp);
		return -1;
	}
	if (write) {
		memcpy(tmp + (size_t)skip * 512, buf, (size_t)count * 512);
		if (bsp_nvme_write(first, tmp, nblk) != (int32_t)nblk) {
			free(tmp);
			return -1;
		}
	} else {
		memcpy(buf, tmp + (size_t)skip * 512, (size_t)count * 512);
	}
	free(tmp);
	return 0;
}

static int32_t nvme_sd_read_sector(int32_t sector, void *buf)
{
	return nvme_sd_rw(sector, buf, 1, 0);
}

static int32_t nvme_sd_read_sectors(int32_t sector, void *buf, uint32_t count)
{
	return nvme_sd_rw(sector, buf, count, 0);
}

static int32_t nvme_sd_write_sector(int32_t sector, const void *buf)
{
	return nvme_sd_rw(sector, (void *)buf, 1, 1);
}

static int32_t nvme_sd_write_sectors(int32_t sector, const void *buf,
		uint32_t count)
{
	return nvme_sd_rw(sector, (void *)buf, count, 1);
}

int bsp_nvme_init(void) {
	int ret = sd_init_ex(nvme_sd_init, nvme_sd_read_sector,
			nvme_sd_read_sectors, nvme_sd_write_sector,
			nvme_sd_write_sectors, bsp_nvme_flush);
	if (ret == 0)
		sd_enable_sector_buffer(0);
	return ret;
}

int bsp_nvme_last_init_stage(void) {
	return nvme_last_init_stage();
}

uint32_t bsp_nvme_last_cc(void) {
	return nvme_last_cc();
}

uint32_t bsp_nvme_last_csts(void) {
	return nvme_last_csts();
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

int32_t bsp_nvme_read_phys(uint64_t start_lba, void *buf, uint64_t buf_phys,
		uint32_t count) {
	int rc;

	if (buf == NULL || count == 0)
		return -1;
	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_read_phys(start_lba, buf, buf_phys, count) == (int)count ?
		(int32_t)count : -1;
	pthread_mutex_unlock(&_nvme_lock);
	return rc;
}

int32_t bsp_nvme_write_phys(uint64_t start_lba, const void *buf,
		uint64_t buf_phys, uint32_t count) {
	int rc;

	if (buf == NULL || count == 0)
		return -1;
	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_write_phys(start_lba, buf, buf_phys, count) == (int)count ?
		(int32_t)count : -1;
	pthread_mutex_unlock(&_nvme_lock);
	return rc;
}

uint32_t bsp_nvme_caps(void) {
	return BSP_NVME_CAP_PHYS | BSP_NVME_CAP_SG;
}

int32_t bsp_nvme_read_sg(const bsp_nvme_sg_t *segs, uint32_t nseg) {
	nvme_sg_seg_t s[64];
	uint64_t total = 0;
	int rc;

	if (segs == NULL || nseg == 0 || nseg > 64)
		return -1;
	for (uint32_t i = 0; i < nseg; i++) {
		s[i].lba = segs[i].start_lba;
		s[i].phys = segs[i].buf_phys;
		s[i].bytes = segs[i].bytes;
		total += segs[i].bytes;
	}
	pthread_mutex_lock(&_nvme_lock);
	rc = nvme_read_stream_sg(s, nseg, UINT32_MAX, 16);
	pthread_mutex_unlock(&_nvme_lock);
	return rc == (int)total ? (int32_t)total : -1;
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

/* sdfsd write chunk cap: 4MB lets one ext3_write call fill the NVMe write
 * pipeline (8x512K commands, ~1.2ms at the Gen3 x4 ceiling) so file writes
 * reach the block-device rate; the fs lock stays fair to readers. */
uint32_t bsp_sdfsd_write_chunk(void) {
	return 4 * 1024 * 1024;
}

/* sdfsd dev.cmd hook (weak extern in the shared sdfsd).  `apst` reports
 * the disk power policy; `sleep` / `wake` are the only way the disk
 * changes power state (powerd sends them with the board sleep fan-out).
 * The commands share the admin queue and scratch with the block path, so
 * they take the same lock.  malloc'd reply, NULL for unknown commands -
 * the vdevice cmd contract. */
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
