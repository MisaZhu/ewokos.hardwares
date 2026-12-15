/*
 * nvprobe - Orin Nano user-space NVMe bring-up and read-throughput probe.
 *
 *   nvprobe                 cold-own PCIe C4, scan the M.2 Key-M slot, open it
 *   nvprobe bench [MB]      read benchmark (default 64 MB)
 *   nvprobe verify [MB]     read twice with QD1/QD32 and compare
 *   nvprobe dma             read through both code paths and check the
 *                           result is real data, not a blocked transfer
 *   nvprobe write <MB> <start_lba> confirm
 *                           DESTRUCTIVE write benchmark with read-back
 *                           verification; refuses to run without "confirm"
 *   nvprobe wsweep <MB> <start_lba> confirm
 *                           DESTRUCTIVE pipelined-write chunk x depth matrix
 *                           with one read-back integrity check
 *
 * Reads only: the NVMe may hold a live filesystem, so this tool never
 * issues a write unless asked to (there is no write path here).
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/kernel_tic.h>
#include <bsp/nvme.h>

#define DEFAULT_BENCH_MB 64

static uint8_t* _prealloc_buf;
static uint64_t _prealloc_bytes;

static void print_pci(const nvme_pci_dev_t* d) {
	printf("  %02x:%02x.%x  %04x:%04x  class=%06x  "
			"bar0=%llx(bus)->%llx(cpu)%s  cmd=%04x\n",
			d->bus, d->dev, d->fn, d->vid, d->did, d->class_code,
			(unsigned long long)d->bar0_bus,
			(unsigned long long)d->bar0_phys,
			d->bar0_64bit ? " 64bit" : "", d->command);
	printf("    endpoint link : gen%u x%u\n", d->link_speed, d->link_width);
}

static int scan_c4(nvme_pci_dev_t* first) {
	nvme_pci_dev_t devs[8];
	int n = orin_nvme_scan(devs, 8);

	printf("M.2 Key-M slots: %d NVMe function(s)\n", n);
	for (int i = 0; i < n; i++)
		print_pci(&devs[i]);

	if (n > 0 && first->bar0_phys == 0)
		*first = devs[0];
	return n;
}

static uint64_t ns_now(void) {
	uint64_t ns = 0;
	if (kernel_tic_nsec(&ns) != 0)
		return 0;
	return ns;
}

static double mbps(uint64_t bytes, uint64_t ns) {
	if (ns == 0)
		return 0;
	return (double)bytes / ((double)ns / 1e9) / (1024.0 * 1024.0);
}

static int run_bench(uint64_t bytes, uint32_t chunk, uint32_t depth,
		bool copy_out, void* dst) {
	uint64_t t0 = ns_now();
	int r = nvme_read_stream(0, dst, bytes, chunk, depth, copy_out);
	uint64_t t1 = ns_now();

	if (r < 0) {
		printf("  chunk=%6u qd=%2u copy=%d  FAILED (%d)\n", chunk, depth,
				copy_out, r);
		return -1;
	}
	uint64_t done = (uint64_t)r;
	uint64_t ns = t1 - t0;
	printf("  chunk=%6u qd=%2u copy=%d  %6.1f MiB/s  (%llu bytes, %llu us)\n",
			chunk, depth, copy_out, mbps(done, ns),
			(unsigned long long)done, (unsigned long long)(ns / 1000));
	return 0;
}


/* Read the NVMe's GPT through the driver and print the partitions.  This
 * exercises the normal block path on real on-disk data (read-only). */
static void print_guid(const uint8_t* g) {
	printf("%08x-%04x-%04x-%02x%02x-", g[3] | (g[2] << 8) | (g[1] << 16) |
			((uint32_t)g[0] << 24),
			g[5] | (g[4] << 8), g[7] | (g[6] << 8), g[8], g[9]);
	for (int i = 10; i < 16; i++)
		printf("%02x", g[i]);
}

static void gpt_name(const uint8_t* name, char* out, int cap) {
	int n = 0;
	for (int i = 0; i + 1 < cap && i < 36; i++) {
		uint16_t c = (uint16_t)(name[i * 2] | (name[i * 2 + 1] << 8));
		if (c == 0)
			break;
		out[n++] = (c < 0x80) ? (char)c : '?';
	}
	out[n] = 0;
}

static int show_gpt(nvme_info_t* info) {
	uint8_t hdr[512];
	uint8_t* entries;
	if (nvme_read(1, hdr, 1) < 0) {
		printf("nvprobe: GPT header read failed\n");
		return -1;
	}
	uint64_t sig = 0;
	for (int i = 7; i >= 0; i--)
		sig = (sig << 8) | hdr[i];
	if (sig != 0x5452415020494645ull) {
		printf("nvprobe: no GPT signature at LBA1 (first 32 bytes):\n");
		for (int i = 0; i < 32; i++)
			printf("%02x%s", hdr[i], (i % 16 == 15) ? "\n" : " ");
		/* No GPT: parse the MBR partition table and verify that a
		 * partition boot sector can be read back through the driver. */
		uint8_t mbr[512];
		if (nvme_read(0, mbr, 1) != 1) {
			printf("nvprobe: LBA0 read failed\n");
			return -1;
		}
		printf("nvprobe: LBA0 first 16 bytes:");
		for (int i = 0; i < 16; i++)
			printf(" %02x", mbr[i]);
		printf("\n");
		printf("nvprobe: MBR signature 0x%02x%02x\n",
				mbr[511], mbr[510]);
		if (mbr[510] != 0x55 || mbr[511] != 0xaa) {
			printf("nvprobe: no MBR and no GPT (blank drive?)\n");
			return -1;
		}
		for (int i = 0; i < 4; i++) {
			const uint8_t* e = mbr + 0x1be + i * 16;
			uint8_t type = e[4];
			if (type == 0)
				continue;
			uint64_t lba = (uint32_t)e[8] | ((uint32_t)e[9] << 8) |
					((uint32_t)e[10] << 16) |
					((uint32_t)e[11] << 24);
			uint64_t cnt = (uint32_t)e[12] | ((uint32_t)e[13] << 8) |
					((uint32_t)e[14] << 16) |
					((uint32_t)e[15] << 24);
			printf("nvprobe: MBR part%d type=0x%02x lba=%llu sectors=%llu\n",
					i + 1, type, (unsigned long long)lba,
					(unsigned long long)cnt);
			/* Peek at the boot sector: NTFS/exFAT/FAT labels. */
			if (type == 0x07 || type == 0x0b || type == 0x0c ||
					type == 0x83) {
				uint8_t bs[512];
				if (nvme_read(lba, bs, 1) == 1) {
					char fs[9];
					memcpy(fs, bs + 3, 8);
					fs[8] = 0;
					printf("        fs=%.8s", fs);
					if (type == 0x07) {
						char label[12];
						memcpy(label, bs + 0x47, 11);
						label[11] = 0;
						printf(" label='%s'", label);
					}
					printf("\n");
				}
			}
		}
		return 0;
	}
	uint64_t entry_lba = 0;
	for (int i = 7; i >= 0; i--)
		entry_lba = (entry_lba << 8) | hdr[72 + i];
	uint32_t count = (uint32_t)(hdr[80] | (hdr[81] << 8) |
			(hdr[82] << 16) | (hdr[83] << 24));
	uint32_t esize = (uint32_t)(hdr[84] | (hdr[85] << 8) |
			(hdr[86] << 16) | (hdr[87] << 24));
	if (count == 0 || esize < 128 || count > 256 || entry_lba > info->nsze) {
		printf("nvprobe: unsupported GPT (count=%u esize=%u)\n", count, esize);
		return -1;
	}
	uint32_t sectors = (count * esize + 511) / 512;
	entries = (uint8_t*)malloc((size_t)sectors * 512);
	if (entries == NULL)
		return -1;
	if (nvme_read(entry_lba, entries, sectors) < 0) {
		printf("nvprobe: GPT entries read failed\n");
		free(entries);
		return -1;
	}
	printf("nvprobe: GPT entries=%u entry-size=%u\n", count, esize);
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t* e = entries + (size_t)i * esize;
		int used = 0;
		for (int j = 0; j < 16; j++)
			used |= e[j];
		if (!used)
			continue;
		uint64_t first = 0, last = 0;
		for (int j = 7; j >= 0; j--) {
			first = (first << 8) | e[32 + j];
			last = (last << 8) | e[40 + j];
		}
		char nm[40];
		gpt_name(e + 56, nm, sizeof(nm));
		printf("  part%u type=", i + 1);
		print_guid(e);
		printf(" first=%llu last=%llu '%s'\n",
				(unsigned long long)first,
				(unsigned long long)last, nm);
	}
	free(entries);
	return 0;
}

int main(int argc, char** argv) {
	nvme_pci_dev_t dev;
	nvme_info_t info;
	uint64_t bench_mb = DEFAULT_BENCH_MB;
	const char* mode = argc > 1 ? argv[1] : "scan";

	setbuf(stdout, NULL);
	memset(&dev, 0, sizeof(dev));

	/* bigpre allocates the destination before the controller is opened, so
	 * the kernel's page-zeroing storm finishes before the drive is set up. */
	if (argc > 2 && strcmp(argv[1], "bigpre") == 0) {
		uint64_t bytes = strtoull(argv[2], NULL, 0) * 1024ull * 1024ull;
		uint64_t t0 = ns_now();
		_prealloc_buf = (uint8_t*)malloc(bytes);
		_prealloc_bytes = bytes;
		printf("nvprobe: bigpre buf=%p malloc=%llu us\n", _prealloc_buf,
				(unsigned long long)((ns_now() - t0) / 1000));
	}

	printf("nvprobe: scanning both M.2 Key-M slots (C4 x4, C7 x2)\n");
	int n = scan_c4(&dev);
	if (n <= 0) {
		printf("nvprobe: no NVMe controller found\n");
		return 1;
	}
	if (argc > 2)
		bench_mb = strtoull(argv[2], NULL, 0);

	printf("\nnvprobe: opening %02x:%02x.%x\n", dev.bus, dev.dev, dev.fn);
	if (nvme_open(&info, &dev) != 0) {
		printf("nvprobe: nvme_open failed stage=%d cc=0x%08x csts=0x%08x\n",
				nvme_last_init_stage(), nvme_last_cc(),
				nvme_last_csts());
		return 1;
	}
	printf("  model   : %s\n", info.model);
	printf("  serial  : %s\n", info.serial);
	printf("  firmware: %s\n", info.fw_rev);
	printf("  nsze    : %llu blocks x %u B = %llu MiB\n",
			(unsigned long long)info.nsze, info.block_size,
			(unsigned long long)((info.nsze * info.block_size) >>
				(20)));
	printf("  mdts    : %u (max single transfer %u KiB)\n", info.mdts,
			info.max_xfer / 1024);
	{
		uint64_t root_lba = 0, root_count = 0;
		if (nvme_find_root_partition(&root_lba, &root_count) == 0)
			printf("  rootfs  : lba=%llu blocks=%llu\n",
					(unsigned long long)root_lba,
					(unsigned long long)root_count);
		else
			printf("  rootfs  : no Linux partition found\n");
	}

	if (strcmp(mode, "scan") == 0) {
		nvme_close();
		return 0;
	}

	if (strcmp(mode, "bigread") == 0) {
		/* One buffer only: the two-buffer bench cannot allocate enough to
		 * exercise a large sequential read.  argv[4] pre-touches every page
		 * before the read, which separates first-touch page faults from the
		 * read itself. */
		uint64_t bytes = (argc > 2 ? strtoull(argv[2], NULL, 0) : 64) *
				1024ull * 1024ull;
		uint64_t lba = argc > 3 ? strtoull(argv[3], NULL, 0) : 0;
		bool touch = argc > 4 && strtoull(argv[4], NULL, 0) != 0;
		/* argv[5] keeps the buffer allocated but skips the copy-out, which
		 * separates "the destination exists" from "the copy writes into it". */
		bool nocopy = argc > 5 && strtoull(argv[5], NULL, 0) != 0;
		uint64_t tm0 = ns_now();
		uint8_t* buf = (uint8_t*)malloc(bytes);
		uint64_t tm1 = ns_now();
		if (buf == NULL) {
			printf("nvprobe: out of memory for %llu MiB\n",
					(unsigned long long)(bytes >> 20));
			nvme_close();
			return 1;
		}
		if (touch) {
			for (uint64_t off = 0; off < bytes; off += 4096)
				buf[off] = 0;
		}
		uint64_t tm2 = ns_now();
		printf("nvprobe: bigread buf=%p malloc=%llu us touch=%llu us\n",
				buf, (unsigned long long)((tm1 - tm0) / 1000),
				(unsigned long long)((tm2 - tm1) / 1000));
		uint32_t delay = argc > 6 ? (uint32_t)strtoull(argv[6], NULL, 0) : 0;
		if (delay > 0) {
			printf("nvprobe: bigread sleeping %u s before the read\n",
					delay);
			sleep(delay);
		}
		uint64_t t0 = ns_now();
		int got = nocopy ?
				nvme_read_stream(lba, NULL, bytes, info.max_xfer, 4, false) :
				nvme_read(lba, buf, (uint32_t)(bytes / info.block_size));
		uint64_t t1 = ns_now();
		uint64_t done_bytes = nocopy ? bytes :
				(uint64_t)got * info.block_size;
		printf("nvprobe: bigread lba=%llu %d blocks %6.1f MiB/s (%llu us)\n",
				(unsigned long long)lba, got,
				mbps(done_bytes, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		free(buf);
		nvme_close();
		return got > 0 ? 0 : 1;
	}

	/* chunk x depth matrix without any copy-out, so the numbers are the
	 * drive and link alone.  argv[3] picks the start LBA, which separates
	 * NAND-bound regions from ones the drive answers without flash access. */
	if (strcmp(mode, "sweep") == 0) {
		uint64_t lba = argc > 3 ? strtoull(argv[3], NULL, 0) : 0;
		uint64_t bytes = bench_mb * 1024ull * 1024ull;
		uint32_t chunks[] = { 64 * 1024, 128 * 1024, 256 * 1024 };
		uint32_t depths[] = { 1, 2, 4, 8, 16, 31 };
		uint32_t dmax = nvme_stream_max_depth();

		printf("nvprobe: sweep %.0f MiB from lba=%llu (raw, no copy-out, "
				"max depth %u)\n",
				(double)bench_mb, (unsigned long long)lba, dmax);
		for (unsigned ci = 0; ci < sizeof(chunks) / sizeof(chunks[0]); ci++) {
			if (chunks[ci] > info.max_xfer)
				continue;
			for (unsigned di = 0; di < sizeof(depths) / sizeof(depths[0]);
					di++) {
				if (depths[di] > dmax)
					continue;   /* would be clamped: same row */
				uint64_t t0 = ns_now();
				int r = nvme_read_stream(lba, NULL, bytes, chunks[ci],
						depths[di], false);
				uint64_t t1 = ns_now();
				printf("  chunk=%6u qd=%2u  %s %6.1f MiB/s  (%llu us)\n",
						chunks[ci], depths[di],
						r == (int)bytes ? "ok  " : "FAIL",
						mbps((uint64_t)bytes, t1 - t0),
						(unsigned long long)((t1 - t0) / 1000));
			}
		}
		nvme_close();
		return 0;
	}

	/* Long copy-out read with a small destination: argv[3] is the piece
	 * size in MiB, argv[4] the start LBA.  Keeps the memory footprint flat
	 * so a multi-GiB range can be measured without a multi-GiB buffer. */
	if (strcmp(mode, "chunked") == 0) {
		uint64_t total = bench_mb * 1024ull * 1024ull;
		uint64_t piece = (argc > 3 ? strtoull(argv[3], NULL, 0) : 256) *
				1024ull * 1024ull;
		uint64_t lba = argc > 4 ? strtoull(argv[4], NULL, 0) : 0;
		uint8_t* buf = (uint8_t*)malloc(piece);

		if (buf == NULL) {
			printf("nvprobe: out of memory for %llu MiB\n",
					(unsigned long long)(piece >> 20));
			nvme_close();
			return 1;
		}
		uint64_t got = 0;
		uint64_t t0 = ns_now();
		while (got < total) {
			uint64_t n = total - got < piece ? total - got : piece;
			int r = nvme_read(lba + got / info.block_size, buf,
					(uint32_t)(n / info.block_size));
			if (r <= 0)
				break;
			got += (uint64_t)r * info.block_size;
		}
		uint64_t t1 = ns_now();
		printf("nvprobe: chunked %llu/%llu MiB in %llu MiB pieces from "
				"lba=%llu  %6.1f MiB/s  (%llu us)\n",
				(unsigned long long)(got >> 20),
				(unsigned long long)bench_mb,
				(unsigned long long)(piece >> 20),
				(unsigned long long)lba, mbps(got, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		free(buf);
		nvme_close();
		return got == total ? 0 : 1;
	}

	if (strcmp(mode, "bigpre") == 0) {
		uint64_t lba = argc > 3 ? strtoull(argv[3], NULL, 0) : 0;
		uint64_t t0 = ns_now();
		int got = nvme_read(lba, _prealloc_buf,
				(uint32_t)(_prealloc_bytes / info.block_size));
		uint64_t t1 = ns_now();
		printf("nvprobe: bigpre lba=%llu %d blocks %6.1f MiB/s (%llu us)\n",
				(unsigned long long)lba, got,
				mbps((uint64_t)got * info.block_size, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		free(_prealloc_buf);
		nvme_close();
		return got > 0 ? 0 : 1;
	}

	if (strcmp(mode, "write") == 0) {
		/* Destructive: overwrites the given LBA range.  Everything else in
		 * this tool is read-only, so this path refuses to run without an
		 * explicit start LBA and a literal "confirm" token. */
		if (argc < 5 || strcmp(argv[4], "confirm") != 0) {
			printf("nvprobe: write is DESTRUCTIVE and refuses to run\n");
			printf("usage: nvprobe write <MB> <start_lba> confirm\n");
			printf("  overwrites <MB> MiB starting at <start_lba>, then\n");
			printf("  reads the range back and verifies the pattern.\n");
			nvme_close();
			return 1;
		}
		uint32_t bs = info.block_size;
		uint64_t bytes = strtoull(argv[2], NULL, 0) * 1024ull * 1024ull;
		uint64_t lba = strtoull(argv[3], NULL, 0);
		uint64_t blocks = bytes / bs;
		if (blocks == 0 || lba + blocks > info.nsze) {
			printf("nvprobe: range lba=%llu blocks=%llu exceeds nsze=%llu\n",
					(unsigned long long)lba,
					(unsigned long long)blocks,
					(unsigned long long)info.nsze);
			nvme_close();
			return 1;
		}
		/* nvme_write/nvme_read take a uint32_t block count, and the
		 * driver's byte-returning entry points (nvme_read_stream returns
		 * int) top out at INT_MAX bytes.  A larger range would silently
		 * truncate and leave the reported throughput meaningless. */
		if (blocks > 0xffffffffull || bytes > 0x7fffffffull) {
			printf("nvprobe: %llu MiB (%llu blocks) exceeds the driver "
					"limit of 2 GiB per call; use a smaller <MB>\n",
					(unsigned long long)(bytes >> 20),
					(unsigned long long)blocks);
			nvme_close();
			return 1;
		}
		printf("nvprobe: ABOUT TO OVERWRITE lba=%llu..%llu (%llu MiB)\n",
				(unsigned long long)lba,
				(unsigned long long)(lba + blocks - 1),
				(unsigned long long)(bytes >> 20));

		uint8_t* buf = (uint8_t*)malloc(bytes);
		if (buf == NULL) {
			printf("nvprobe: out of memory\n");
			nvme_close();
			return 1;
		}
		for (uint64_t i = 0; i < bytes; i++)
			buf[i] = (uint8_t)((i * 31u + (i >> 12)) & 0xff);

		uint64_t t0 = ns_now();
		int w = nvme_write(lba, buf, (uint32_t)blocks);
		uint64_t t1 = ns_now();
		printf("nvprobe: write %d/%llu blocks  %6.1f MiB/s  (%llu us)\n",
				w, (unsigned long long)blocks, mbps(bytes, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		if (w != (int)blocks) {
			printf("nvprobe: write SHORT\n");
			free(buf);
			nvme_close();
			return 1;
		}
		if (nvme_flush() != 0)
			printf("nvprobe: WARNING flush failed\n");

		uint8_t* back = (uint8_t*)malloc(bytes);
		if (back != NULL) {
			uint64_t t2 = ns_now();
			int r = nvme_read(lba, back, (uint32_t)blocks);
			uint64_t t3 = ns_now();
			printf("nvprobe: read-back %d/%llu blocks  %6.1f MiB/s  "
					"(%llu us)\n", r, (unsigned long long)blocks,
					mbps(bytes, t3 - t2),
					(unsigned long long)((t3 - t2) / 1000));
			uint64_t bad = 0, first = ~0ull;
			for (uint64_t i = 0; i < bytes; i++) {
				if (back[i] != buf[i]) {
					if (bad == 0) first = i;
					bad++;
				}
			}
			printf("nvprobe: read-back %s (%llu mismatched bytes, "
					"first=%lld)\n", bad == 0 ? "MATCHES" : "DIFFERS",
					(unsigned long long)bad,
					first == ~0ull ? -1LL : (long long)first);
			free(back);
		}
		free(buf);
		nvme_close();
		return 0;
	}

	if (strcmp(mode, "wsweep") == 0) {
		/* Destructive write matrix: chunk x depth through the pipelined
		 * write path, then one read-back integrity check of the region. */
		if (argc < 5 || strcmp(argv[4], "confirm") != 0) {
			printf("usage: nvprobe wsweep <MB> <start_lba> confirm\n");
			nvme_close();
			return 1;
		}
		uint32_t bs = info.block_size;
		uint64_t bytes = strtoull(argv[2], NULL, 0) * 1024ull * 1024ull;
		uint64_t lba = strtoull(argv[3], NULL, 0);
		uint64_t blocks = bytes / bs;
		if (blocks == 0 || lba + blocks > info.nsze ||
				blocks > 0xffffffffull || bytes > 0x7fffffffull) {
			printf("nvprobe: bad range lba=%llu blocks=%llu nsze=%llu\n",
					(unsigned long long)lba, (unsigned long long)blocks,
					(unsigned long long)info.nsze);
			nvme_close();
			return 1;
		}
		uint8_t* buf = (uint8_t*)malloc(bytes);
		if (buf == NULL) {
			printf("nvprobe: out of memory\n");
			nvme_close();
			return 1;
		}
		for (uint64_t i = 0; i < bytes; i++)
			buf[i] = (uint8_t)((i * 31u + (i >> 12)) & 0xff);
		printf("nvprobe: wsweep %.0f MiB at lba=%llu (pipelined writes)\n",
				(double)(bytes >> 20), (unsigned long long)lba);
		uint32_t chunks[] = { 128 * 1024, 256 * 1024, 512 * 1024 };
		uint32_t depths[] = { 1, 2, 4, 8, 15 };
		for (unsigned ci = 0; ci < sizeof(chunks) / sizeof(chunks[0]); ci++) {
			uint32_t chunk = chunks[ci];
			if (chunk > info.max_xfer)
				continue;
			uint32_t dmax = (8u * 1024 * 1024) / (chunk * 4);
			if (dmax > 15)
				dmax = 15;   /* SQ keeps one slot free: 4*15 <= 63 */
			for (unsigned di = 0; di < sizeof(depths) / sizeof(depths[0]); di++) {
				uint32_t depth = depths[di];
				if (depth > dmax)
					continue;
				uint64_t t0 = ns_now();
				int r = nvme_write_stream(lba, buf, bytes, chunk, depth);
				uint64_t t1 = ns_now();
				printf("  chunk=%6u qd=%2u  %s %6.1f MiB/s  (%llu us)\n",
						chunk, depth, r == (int)bytes ? "ok  " : "FAIL",
						mbps(bytes, t1 - t0),
						(unsigned long long)((t1 - t0) / 1000));
			}
		}
		if (nvme_flush() != 0)
			printf("nvprobe: WARNING flush failed\n");
		uint8_t* back = (uint8_t*)malloc(bytes);
		if (back != NULL) {
			for (uint64_t off = 0; off < bytes; off += 4096)
				back[off] = 0;
			uint64_t t2 = ns_now();
			int r = nvme_read(lba, back, (uint32_t)blocks);
			uint64_t t3 = ns_now();
			uint64_t bad = 0;
			for (uint64_t i = 0; i < bytes; i++)
				if (back[i] != buf[i])
					bad++;
			printf("nvprobe: read-back %d/%llu blocks %6.1f MiB/s (%llu us) "
					"%s (%llu mismatched)\n", r, (unsigned long long)blocks,
					mbps(bytes, t3 - t2), (unsigned long long)((t3 - t2) / 1000),
					bad == 0 ? "MATCHES" : "DIFFERS", (unsigned long long)bad);
			free(back);
		}
		free(buf);
		nvme_close();
		return 0;
	}

	if (strcmp(mode, "gpt") == 0) {
		int r = show_gpt(&info);
		nvme_close();
		return r == 0 ? 0 : 1;
	}

	/* 16 MiB cached destination for copy-out / verify runs. */
	uint64_t verify_bytes = bench_mb * 1024ull * 1024ull;
	if (verify_bytes < 16ull * 1024 * 1024)
		verify_bytes = 16ull * 1024 * 1024;
	uint8_t* a = (uint8_t*)malloc(verify_bytes);
	uint8_t* b = (uint8_t*)malloc(verify_bytes);
	if (a == NULL || b == NULL) {
		printf("nvprobe: out of memory\n");
		nvme_close();
		return 1;
	}

	if (strcmp(mode, "dma") == 0) {
		/* Distinguish a broken DMA path from a drive problem.  Reads the
		 * same range through the two independent code paths and checks
		 * the result is not the all-zero / all-ones pattern a blocked or
		 * misrouted DMA transfer returns.  On this board the suspect is
		 * the SMMU: C4 carries an iommu-map onto smmu_niso0, and while
		 * C8 works with raw physical addresses it sits on a different
		 * instance.
		 *
		 * The range is kept under 1 MiB on purpose: nvme_read() hands
		 * anything larger to the pipelined path, so a bigger range would
		 * exercise the same code twice and prove nothing. */
		uint32_t bs = info.block_size;
		uint64_t blocks = (512ull * 1024) / bs;
		if (blocks > info.nsze)
			blocks = info.nsze;
		uint8_t* s = (uint8_t*)malloc(blocks * bs);
		uint8_t* p = (uint8_t*)malloc(blocks * bs);
		if (s == NULL || p == NULL) {
			printf("nvprobe: out of memory\n");
			free(s); free(p);
			nvme_close();
			return 1;
		}
		memset(s, 0xa5, blocks * bs);
		memset(p, 0x5a, blocks * bs);

		int r1 = nvme_read(0, s, (uint32_t)blocks);
		int r2 = nvme_read_stream(0, p, blocks * bs, 128 * 1024, 8, true);
		printf("nvprobe: dma single=%d (want %llu) stream=%d (want %llu)\n",
				r1, (unsigned long long)blocks, r2,
				(unsigned long long)(blocks * bs));

		uint64_t zero = 0, ones = 0, diff = 0, first_diff = ~0ull;
		for (uint64_t i = 0; i < blocks * bs; i++) {
			if (s[i] == 0x00) zero++;
			if (s[i] == 0xff) ones++;
			if (s[i] != p[i]) {
				if (diff == 0) first_diff = i;
				diff++;
			}
		}
		uint64_t total = blocks * bs;
		printf("nvprobe: dma zeros=%llu (%.1f%%) ones=%llu (%.1f%%) "
				"mismatched=%llu (%.2f%%) first_mismatch=%lld\n",
				(unsigned long long)zero, 100.0 * zero / total,
				(unsigned long long)ones, 100.0 * ones / total,
				(unsigned long long)diff, 100.0 * diff / total,
				first_diff == ~0ull ? -1LL : (long long)first_diff);

		int rc = 0;
		if (r1 != (int)blocks || r2 != (int)total) {
			printf("nvprobe: dma SHORT READ - transfer did not complete\n");
			rc = 1;
		} else if (zero == total || ones == total) {
			printf("nvprobe: dma UNIFORM DATA - the DMA path is almost "
					"certainly blocked (check the SMMU)\n");
			rc = 1;
		} else if (diff != 0) {
			printf("nvprobe: dma PATHS DISAGREE - copy-out or PRP "
					"translation is inconsistent\n");
			rc = 1;
		} else {
			printf("nvprobe: dma OK - both paths agree on real data\n");
		}
		free(s); free(p);
		nvme_close();
		return rc;
	}

	if (strcmp(mode, "verify") == 0) {
		uint32_t dmax = nvme_stream_max_depth();
		int r1 = nvme_read_stream(0, a, verify_bytes, 128 * 1024, 1, true);
		int r2 = nvme_read_stream(0, b, verify_bytes, 128 * 1024, dmax, true);
		printf("nvprobe: verify qd1=%d qd%u=%d ", r1, dmax, r2);
		if (r1 == r2 && r1 > 0 && memcmp(a, b, (size_t)r1) == 0)
			printf("IDENTICAL\n");
		else
			printf("MISMATCH\n");
		free(a);
		free(b);
		nvme_close();
		return (r1 == r2 && r1 > 0) ? 0 : 1;
	}

	if (strcmp(mode, "bench") != 0) {
		printf("usage: X\n");
		free(a);
		free(b);
		nvme_close();
		return 1;
	}

	/* Make sure the bench range fits the namespace. */
	if (bench_mb * 1024ull * 1024ull > info.nsze * info.block_size)
		bench_mb = (info.nsze * info.block_size) >> 20;
	uint64_t bench_bytes = bench_mb * 1024ull * 1024ull;
	bench_bytes &= ~((uint64_t)info.block_size - 1);
	printf("\nnvprobe: benchmark %.0f MiB from LBA 0\n", (double)bench_mb);

	printf("-- raw (destination stays in the DMA arena, no copy) --\n");
	uint32_t chunks[] = { 64 * 1024, 128 * 1024, 256 * 1024, 512 * 1024 };
	uint32_t depths[] = { 1, 4, 8, 16, 31 };
	for (unsigned ci = 0; ci < sizeof(chunks) / sizeof(chunks[0]); ci++) {
		if (chunks[ci] > info.max_xfer)
			continue;
		for (unsigned di = 0; di < sizeof(depths) / sizeof(depths[0]);
				di++) {
			run_bench(bench_bytes, chunks[ci], depths[di], false,
					NULL);
		}
	}

	printf("-- copy-out (into cached malloc buffer, practical path) --\n");
	for (unsigned di = 0; di < sizeof(depths) / sizeof(depths[0]); di++) {
		run_bench(bench_bytes, info.max_xfer, depths[di], true, a);
	}

	printf("-- nvme_read (sdfsd block path) --\n");
	{
		uint32_t blocks = (uint32_t)(bench_bytes / info.block_size);
		uint64_t t0 = ns_now();
		int got = nvme_read(0, a, blocks);
		uint64_t t1 = ns_now();
		printf("  nvme_read %d/%u blocks  %6.1f MiB/s  (%llu us)\n", got,
				blocks, mbps((uint64_t)got * info.block_size, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
	}

	/* Integrity: same range read with two queue depths must match. */
	int r1 = nvme_read_stream(0, a, verify_bytes, info.max_xfer, 1, true);
	int r2 = nvme_read_stream(0, b, verify_bytes, info.max_xfer,
			nvme_stream_max_depth(), true);
	printf("-- integrity qd1=%d qd%u=%d: %s\n", r1,
			nvme_stream_max_depth(), r2,
			(r1 == r2 && r1 > 0 && memcmp(a, b, (size_t)r1) == 0) ?
			"IDENTICAL" : "MISMATCH");

	free(a);
	free(b);
	nvme_close();
	return 0;
}
