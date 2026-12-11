/* K3 NVMe bring-up verification tool.
 *
 *   nvmetest                 identify + read LBA0 (hexdump)
 *   nvmetest read <lba> [n]  read n blocks (default 1) from lba
 *   nvmetest bench [MB]      raw streaming read (default 16 MB, no copy-out)
 *   nvmetest write <lba> confirm
 *                            non-destructive write test: save original,
 *                            write pattern, verify, restore, verify
 *   nvmetest import [lba]    write the boot initrd payload (a raw ext3
 *                            image staged via fastboot) to the disk at lba
 *                            (default 0), then verify head/superblock/tail
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <bsp/bsp_nvme.h>
#include <bsp/nvme.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/syscall.h>
#include <ewoksys/sys.h>
#include <k3_platform.h>

static void hexdump(const uint8_t* p, uint32_t n) {
	for (uint32_t i = 0; i < n; i += 16) {
		printf("%04x:", i);
		for (uint32_t j = 0; j < 16 && i + j < n; j++)
			printf(" %02x", p[i + j]);
		printf("\n");
	}
}

static int show_info(void) {
	nvme_info_t* info = nvme_current();
	if (!info || !info->used) {
		printf("nvmetest: no controller opened\n");
		return -1;
	}
	printf("model  : %s\n", info->model);
	printf("serial : %s\n", info->serial);
	printf("fw     : %s\n", info->fw_rev);
	printf("size   : %llu blocks x %u B (%llu MB)\n",
			(unsigned long long)info->nsze, info->block_size,
			(unsigned long long)(info->nsze * info->block_size / 1048576));
	printf("mdts=%u max_xfer=%u dstrd=%u slot=%d %02x:%02x.%u\n",
			info->mdts, info->max_xfer, info->dstrd,
			info->slot, info->bus, info->dev, info->fn);
	return 0;
}

static int do_read(uint64_t lba, uint32_t blocks) {
	uint32_t bs = bsp_nvme_get_block_size();
	uint8_t* buf = malloc((size_t)bs * blocks);
	if (!buf)
		return -1;
	uint64_t t0 = kernel_tic_ms(0);
	int32_t got = bsp_nvme_read(lba, buf, blocks);
	uint64_t dt = kernel_tic_ms(0) - t0;
	if (got != (int32_t)blocks) {
		printf("read lba=%llu blocks=%u FAILED (%d)\n",
				(unsigned long long)lba, blocks, got);
		free(buf);
		return -1;
	}
	printf("read lba=%llu blocks=%u ok, %llu ms%s\n",
			(unsigned long long)lba, blocks, (unsigned long long)dt,
			dt ? "" : " (<1ms)");
	if (dt > 0)
		printf("rate: %llu KB/s\n",
				(unsigned long long)((uint64_t)bs * blocks / dt * 1000 / 1024));
	hexdump(buf, blocks == 1 ? bs : 64);
	free(buf);
	return 0;
}

static int do_bench(uint64_t mb) {
	uint64_t bytes = mb * 1048576;
	uint64_t t0 = kernel_tic_ms(0);
	int got = nvme_read_stream(0, NULL, bytes, 256 * 1024, 4, false);
	uint64_t dt = kernel_tic_ms(0) - t0;
	if (got <= 0) {
		printf("bench FAILED (%d)\n", got);
		return -1;
	}
	printf("bench: %d MB in %llu ms = %llu MB/s\n", got / 1048576,
			(unsigned long long)dt,
			dt ? (unsigned long long)((uint64_t)got / 1048576 * 1000 / dt) : 0);
	return 0;
}

static int do_write(uint64_t lba) {
	uint32_t bs = bsp_nvme_get_block_size();
	uint8_t* orig = malloc(bs);
	uint8_t* back = malloc(bs);
	uint8_t* pattern = malloc(bs);
	int rc = -1;
	if (!orig || !back || !pattern)
		goto out;
	for (uint32_t i = 0; i < bs; i++)
		pattern[i] = (uint8_t)(i * 7 + 0xa5);

	if (bsp_nvme_read(lba, orig, 1) != 1) {
		printf("write test: save original failed\n");
		goto out;
	}
	if (bsp_nvme_write(lba, pattern, 1) != 1) {
		printf("write test: WRITE FAILED\n");
		goto out;
	}
	if (bsp_nvme_flush() != 0)
		printf("write test: flush failed (continuing)\n");
	if (bsp_nvme_read(lba, back, 1) != 1 || memcmp(back, pattern, bs)) {
		printf("write test: READBACK MISMATCH\n");
		goto out;
	}
	printf("write test: pattern verified at lba=%llu\n",
			(unsigned long long)lba);
	/* restore */
	if (bsp_nvme_write(lba, orig, 1) != 1 ||
			bsp_nvme_read(lba, back, 1) != 1 || memcmp(back, orig, bs)) {
		printf("write test: RESTORE FAILED — lba %llu holds test pattern!\n",
				(unsigned long long)lba);
		goto out;
	}
	printf("write test: original restored, PASS\n");
	rc = 0;
out:
	free(orig);
	free(back);
	free(pattern);
	return rc;
}

#define IMPORT_VA 0x60000000ULL
#define IMPORT_CHUNK 256 /* blocks = 128 KB, below the 512 KB MDTS limit */

static int do_import(uint64_t lba) {
	sys_info_t info;
	k3_platform_data_t plat;
	if (sys_get_sys_info(&info) != 0)
		return -1;
	memcpy(&plat, info.platform_data, sizeof(plat));
	if (plat.magic != K3_PLATFORM_DATA_MAGIC || plat.initrd_size < 1024) {
		printf("import: no initrd payload published by the kernel\n");
		return -1;
	}
	uint64_t size = plat.initrd_size & ~511ULL;
	uint64_t blocks = size / 512;
	if (lba + blocks > bsp_nvme_get_block_count()) {
		printf("import: payload %llu blocks exceeds disk at lba=%llu\n",
				(unsigned long long)blocks, (unsigned long long)lba);
		return -1;
	}
	uint8_t* src = (uint8_t*)(uintptr_t)IMPORT_VA;
	if (syscall3(SYS_MEM_MAP, (ewokos_addr_t)IMPORT_VA,
				(ewokos_addr_t)plat.initrd_start, (uint32_t)size) !=
			(ewokos_addr_t)IMPORT_VA) {
		printf("import: map initrd @%llx size=%llu failed\n",
				(unsigned long long)plat.initrd_start,
				(unsigned long long)size);
		return -1;
	}
	/* ext3 superblock magic at byte 1024+56 gates the whole operation */
	if (src[1080] != 0x53 || src[1081] != 0xef) {
		printf("import: payload has no ext3 superblock magic, abort\n");
		return -1;
	}
	printf("import: %llu MB (%llu blocks) -> lba=%llu\n",
			(unsigned long long)(size / 1048576),
			(unsigned long long)blocks, (unsigned long long)lba);
	uint64_t t0 = kernel_tic_ms(0);
	for (uint64_t done = 0; done < blocks; done += IMPORT_CHUNK) {
		uint32_t n = blocks - done > IMPORT_CHUNK ? IMPORT_CHUNK :
			(uint32_t)(blocks - done);
		if (bsp_nvme_write(lba + done, src + done * 512, n) != (int32_t)n) {
			printf("import: WRITE FAILED at lba=%llu\n",
					(unsigned long long)(lba + done));
			return -1;
		}
		if ((done / IMPORT_CHUNK) % 512 == 0)
			printf("import: %llu / %llu MB\n",
					(unsigned long long)(done * 512 / 1048576),
					(unsigned long long)(size / 1048576));
	}
	if (bsp_nvme_flush() != 0)
		printf("import: flush failed (continuing)\n");
	uint64_t dt = kernel_tic_ms(0) - t0;
	printf("import: wrote %llu MB in %llu ms (%llu MB/s)\n",
			(unsigned long long)(size / 1048576), (unsigned long long)dt,
			dt ? (unsigned long long)(size / 1048576 * 1000 / dt) : 0);

	/* verify head, superblock and tail against the payload */
	uint8_t* back = malloc(IMPORT_CHUNK * 512);
	if (!back)
		return -1;
	int rc = 0;
	uint64_t spots[3] = { 0, 2, blocks > IMPORT_CHUNK ? blocks - IMPORT_CHUNK : 0 };
	for (int i = 0; i < 3; i++) {
		uint64_t at = spots[i];
		uint32_t n = blocks - at > IMPORT_CHUNK ? IMPORT_CHUNK :
			(uint32_t)(blocks - at);
		if (bsp_nvme_read(lba + at, back, n) != (int32_t)n ||
				memcmp(back, src + at * 512, (size_t)n * 512)) {
			printf("import: VERIFY FAILED at lba=%llu\n",
					(unsigned long long)(lba + at));
			rc = -1;
		}
	}
	free(back);
	if (rc == 0)
		printf("import: head/superblock/tail verified, PASS\n");
	return rc;
}

int main(int argc, char** argv) {
	if (bsp_nvme_init() != 0) {
		printf("nvmetest: bsp_nvme_init failed (pcied running? SSD present?)\n");
		return 1;
	}
	show_info();

	if (argc < 2 || strcmp(argv[1], "info") == 0)
		return do_read(0, 1) == 0 ? 0 : 1;
	if (strcmp(argv[1], "read") == 0) {
		uint64_t lba = argc > 2 ? strtoull(argv[2], NULL, 0) : 0;
		uint32_t n = argc > 3 ? (uint32_t)strtoul(argv[3], NULL, 0) : 1;
		if (n == 0 || n > 256)
			n = 1;
		return do_read(lba, n) == 0 ? 0 : 1;
	}
	if (strcmp(argv[1], "bench") == 0) {
		uint64_t mb = argc > 2 ? strtoull(argv[2], NULL, 0) : 16;
		if (mb == 0 || mb > 256)
			mb = 16;
		return do_bench(mb) == 0 ? 0 : 1;
	}
	if (strcmp(argv[1], "write") == 0) {
		if (argc < 4 || strcmp(argv[3], "confirm") != 0) {
			printf("usage: nvmetest write <lba> confirm\n");
			return 1;
		}
		return do_write(strtoull(argv[2], NULL, 0)) == 0 ? 0 : 1;
	}
	if (strcmp(argv[1], "import") == 0) {
		uint64_t lba = argc > 2 ? strtoull(argv[2], NULL, 0) : 0;
		return do_import(lba) == 0 ? 0 : 1;
	}
	printf("unknown command: %s\n", argv[1]);
	return 1;
}