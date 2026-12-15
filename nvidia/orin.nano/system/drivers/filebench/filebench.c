/*
 * filebench - file-level read/write throughput over the vfs/sdfsd path.
 *
 *   filebench <path> <MB> [req_kb] [w|r|wr]
 *
 * The IO buffer comes from dma_alloc_cached(), so reads of 4MB+ take the
 * libc zero-copy path (device DMAs straight into it).  Writes go through
 * the shm bounce (dev_write caps at SHM_MAX=1MB per IPC).  The file is
 * filled with a repeating chunk-local pattern; read-back verifies every
 * byte against it.  close() time (journal commit + NVMe flush) is reported
 * separately from the write rate.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/dma.h>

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

static inline uint8_t pat(uint64_t i) {
	return (uint8_t)((i * 31u + (i >> 12)) & 0xff);
}

int main(int argc, char** argv) {
	if (argc < 3) {
		printf("usage: filebench <path> <MB> [req_kb] [w|r|wr]\n");
		return 1;
	}
	const char* path = argv[1];
	uint64_t bytes = strtoull(argv[2], NULL, 0) * 1024ull * 1024ull;
	uint32_t req_kb = argc > 3 ? (uint32_t)strtoul(argv[3], NULL, 0) : 1024;
	const char* mode = argc > 4 ? argv[4] : "wr";

	/* power-of-two request so the verify mask works */
	uint32_t req = 1024;
	while (req * 2 <= req_kb * 1024 && req < 16u * 1024 * 1024)
		req *= 2;
	if (req > bytes)
		req = (uint32_t)bytes;
	uint32_t mask = req - 1;

	setbuf(stdout, NULL);
	uint8_t* buf = (uint8_t*)(uintptr_t)dma_alloc_cached(req);
	if (buf == NULL) {
		printf("filebench: dma_alloc_cached(%u) failed\n", req);
		return 1;
	}
	for (uint32_t j = 0; j < req; j++)
		buf[j] = pat(j);

	printf("filebench: %s %llu MiB req=%u KiB mode=%s%s\n", path,
			(unsigned long long)(bytes >> 20), req / 1024, mode,
			req >= 4194304 ? " (zero-copy read eligible)" : "");

	int rc = 0;
	if (mode[0] == 'w' || mode[0] == 'W' || strcmp(mode, "wr") == 0) {
		/* W: overwrite in place (no O_TRUNC, no block allocation) */
		int flags = O_CREAT | O_WRONLY;
		if (mode[0] != 'W')
			flags |= O_TRUNC;
		int fd = open(path, flags, 0644);
		if (fd < 0) {
			printf("filebench: open for write failed\n");
			return 1;
		}
		uint64_t done = 0;
		uint64_t t0 = ns_now();
		while (done < bytes) {
			uint32_t n = req;
			if (bytes - done < n)
				n = (uint32_t)(bytes - done);
			int w = write(fd, buf, n);
			if (w != (int)n) {
				printf("filebench: write short %d/%u at %llu\n",
						w, n, (unsigned long long)done);
				rc = 1;
				break;
			}
			done += (uint64_t)w;
		}
		uint64_t t1 = ns_now();
		printf("filebench: write %llu/%llu MiB  %7.1f MiB/s  (%llu us)\n",
				(unsigned long long)(done >> 20),
				(unsigned long long)(bytes >> 20), mbps(done, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		uint64_t tc0 = ns_now();
		close(fd);
		uint64_t tc1 = ns_now();
		printf("filebench: close(flush+commit) %llu us\n",
				(unsigned long long)((tc1 - tc0) / 1000));
	}

	if (mode[0] == 'r' || strcmp(mode, "wr") == 0) {
		int fd = open(path, O_RDONLY);
		if (fd < 0) {
			printf("filebench: open for read failed\n");
			return 1;
		}
		uint64_t done = 0;
		uint64_t t0 = ns_now();
		while (done < bytes) {
			uint32_t n = req;
			if (bytes - done < n)
				n = (uint32_t)(bytes - done);
			int r = read(fd, buf, n);
			if (r <= 0) {
				printf("filebench: read stopped %d at %llu\n", r,
						(unsigned long long)done);
				rc = 1;
				break;
			}
			done += (uint64_t)r;
		}
		uint64_t t1 = ns_now();
		printf("filebench: read  %llu/%llu MiB  %7.1f MiB/s  (%llu us)\n",
				(unsigned long long)(done >> 20),
				(unsigned long long)(bytes >> 20), mbps(done, t1 - t0),
				(unsigned long long)((t1 - t0) / 1000));
		/* integrity pass, untimed: re-read and verify every byte */
		uint64_t bad = 0, vdone = 0;
		lseek(fd, 0, SEEK_SET);
		while (vdone < done) {
			uint32_t n = req;
			if (done - vdone < n)
				n = (uint32_t)(done - vdone);
			int r = read(fd, buf, n);
			if (r <= 0)
				break;
			for (int j = 0; j < r; j++) {
				if (buf[j] != pat((vdone + (uint64_t)j) & mask)) {
					if (bad == 0)
						printf("filebench: first mismatch at %llu\n",
								(unsigned long long)(vdone + (uint64_t)j));
					bad++;
				}
			}
			vdone += (uint64_t)r;
		}
		printf("filebench: verify %s (%llu bad bytes)\n",
				bad == 0 ? "MATCHES" : "DIFFERS", (unsigned long long)bad);
		close(fd);
		if (bad != 0 || vdone != done)
			rc = 1;
	}
	return rc;
}