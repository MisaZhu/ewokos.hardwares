/*
 * dvfsprobe - Apple M4 (T8132) CPU cluster DVFS probe / P-state tool.
 *
 * EwokOS has no cpufreq driver, so the P-cluster sits at whatever P-state
 * the firmware left (~2.1GHz measured vs ~4GHz under macOS).  The DVFS
 * block layout follows Asahi Linux's apple-soc-cpufreq driver:
 *
 *   +0x20 CMD    (64-bit): bit31 BUSY, bit25 SET, bits[4:0] PS1
 *   +0x50 STATUS (32-bit): T8112-style cur[9:5], tgt[4:0]
 *   +0xc0 PLL_STATUS / +0xc8 PLL_FACTOR (mult[31:16] div[15:0], 12MHz base)
 *
 * M4 base cpufreq register addresses are not published in Asahi's DT yet;
 * the candidates below mirror t8122 (M4 Pro: 0x210e20000 E / 0x211e20000 P)
 * with the t8132 address prefix (0x3 instead of 0x2, same as GPU/PMGR/AIC).
 * `probe` is read-only and prints raw registers so the layout can be
 * verified before any write.  `set` refuses to touch a block whose CMD/
 * STATUS do not look like a live DVFS register set.
 *
 *   dvfsprobe probe            read-only dump of both candidate clusters
 *   dvfsprobe bench            500ms native ALU chain -> host MIPS
 *   dvfsprobe set <ps>         request P-state <ps> on the P cluster
 *   dvfsprobe set <ps> e       ... on the E cluster
 *   dvfsprobe setbench <ps>    bench, set P-cluster, bench again
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sysinfo.h>
#include <ewoksys/sys.h>
#include <ewoksys/syscall.h>
#include <ewoksys/kernel_tic.h>
#include <apple_m4_platform.h>

#define DVFS_CMD        0x20
#define DVFS_CMD_BUSY   (1ULL << 31)
#define DVFS_CMD_SET    (1ULL << 25)
#define DVFS_CMD_PS1    0x1FULL
#define DVFS_STATUS     0x50
#define DVFS_PLL_STATUS 0xc0
#define DVFS_PLL_FACTOR 0xc8

/* Verified against the board's firmware DT (cpufreq@210e20000 /
 * cpufreq@211e20000, compatible apple,t8132-cluster-cpufreq): same
 * addresses as t8122.  P-cluster has 20 OPP levels (ps19/20 turbo-mode),
 * E-cluster 8 (ps8 turbo).  Measured: boot default ps5 ~= 2.1GHz. */
#define DVFS_E_PHYS     0x210e20000ULL
#define DVFS_P_PHYS     0x211e20000ULL

/* Free offset inside the 128MB MMIO virtual slot (AIC 0..1cc000, WDT
 * 0x200000, UART 0x300000, FB 0x400000.., scratch 0x2000000). */
#define DVFS_WIN_OFF    0x03000000ULL

static volatile uint32_t* map_dvfs(uint64_t phys) {
	sys_info_t si;
	if(sys_get_sys_info(&si) != 0 || si.mmio.v_base == 0) {
		fprintf(stderr, "dvfsprobe: no sysinfo/mmio window\n");
		fflush(stderr);
		return NULL;
	}
	ewokos_addr_t va = si.mmio.v_base + DVFS_WIN_OFF;
	fprintf(stderr, "dvfsprobe: map phys=%llx va=%llx\n",
			(unsigned long long)phys, (unsigned long long)va);
	fflush(stderr);
	if(syscall3(SYS_MEM_MAP, va, (ewokos_addr_t)phys, 0x1000) != va) {
		fprintf(stderr, "dvfsprobe: SYS_MEM_MAP %llx failed\n",
				(unsigned long long)phys);
		fflush(stderr);
		return NULL;
	}
	return (volatile uint32_t*)(uintptr_t)va;
}

static uint64_t rd64(volatile uint32_t* r, uint32_t off) {
	uint64_t lo = r[off >> 2];
	uint64_t hi = r[(off >> 2) + 1];
	return lo | (hi << 32);
}

static void dump_cluster(const char* name, uint64_t phys) {
	volatile uint32_t* r = map_dvfs(phys);
	if(r == NULL)
		return;
	uint64_t cmd = rd64(r, DVFS_CMD);
	uint32_t st = r[DVFS_STATUS >> 2];
	uint32_t plls = r[DVFS_PLL_STATUS >> 2];
	uint32_t pllf = r[DVFS_PLL_FACTOR >> 2];
	uint32_t mult = (pllf >> 16) & 0xffffu;
	uint32_t div = pllf & 0xffffu;
	uint64_t hz = (div != 0) ?
		(12000000ULL * mult) / (div + 1) : 0;
	printf("%s @%llx: CMD=%016llx (ps1=%llu busy=%llu set=%llu)\n",
			name, (unsigned long long)phys,
			(unsigned long long)cmd,
			(unsigned long long)(cmd & DVFS_CMD_PS1),
			(unsigned long long)((cmd >> 31) & 1),
			(unsigned long long)((cmd >> 25) & 1));
	printf("  STATUS=%08x cur[9:5]=%u tgt[4:0]=%u cur[7:4]=%u\n",
			st, (st >> 5) & 31, st & 31, (st >> 4) & 15);
	printf("  PLL_STATUS=%08x PLL_FACTOR=%08x mult=%u div=%u ~%llu MHz\n",
			plls, pllf, mult, div, (unsigned long long)(hz / 1000000));
	fflush(stdout);
	syscall2(SYS_MEM_UNMAP, (ewokos_addr_t)(uintptr_t)r, 0x1000);
}

/* Native dependent ALU chain: ~1 insn/cycle, so MIPS ~= core MHz. */
static uint64_t bench_mips(void) {
	uint64_t t0 = 0, now = 0;
	kernel_tic_nsec(&t0);
	uint64_t batches = 0;
	uint64_t x = 1;
	do {
		for(int b = 0; b < 1000; b++) {
			register uint64_t rr __asm__("x9") = x;
			__asm__ volatile(
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				"add %0, %0, #1\n\t"
				: "+r"(rr));
			x = rr;
			batches++;
		}
		kernel_tic_nsec(&now);
	} while(now - t0 < 500000000ULL);
	uint64_t insns = batches * 1000ULL * 16ULL;
	uint64_t ms = (now - t0) / 1000000ULL + 1;
	return insns / ms / 1000ULL;
}

static int set_pstate(uint64_t phys, uint32_t ps) {
	volatile uint32_t* r = map_dvfs(phys);
	if(r == NULL)
		return 1;
	uint64_t cmd = rd64(r, DVFS_CMD);
	uint32_t st = r[DVFS_STATUS >> 2];
	uint32_t cur = (st >> 5) & 31;
	/* Sanity gate: a live DVFS block has a non-zero current P-state that
	 * matches the commanded PS1 (or is mid-transition with BUSY set).
	 * All-zero / all-ones means we are staring at the wrong address. */
	if(cur == 0 || cur > 31 || (cmd & DVFS_CMD_PS1) == 0 ||
			(cmd & DVFS_CMD_PS1) == DVFS_CMD_PS1) {
		fprintf(stderr, "dvfsprobe: %llx does not look like DVFS "
				"(CMD=%016llx STATUS=%08x), refusing write\n",
				(unsigned long long)phys,
				(unsigned long long)cmd, st);
		syscall2(SYS_MEM_UNMAP, (ewokos_addr_t)(uintptr_t)r, 0x1000);
		return 1;
	}
	if(ps == 0 || ps > 31) {
		fprintf(stderr, "dvfsprobe: pstate %u out of range 1..31\n", ps);
		syscall2(SYS_MEM_UNMAP, (ewokos_addr_t)(uintptr_t)r, 0x1000);
		return 1;
	}
	/* wait !BUSY (Asahi polls up to 400us) */
	uint64_t t0 = 0, now = 0;
	kernel_tic_nsec(&t0);
	do {
		cmd = rd64(r, DVFS_CMD);
		if(!(cmd & DVFS_CMD_BUSY))
			break;
		kernel_tic_nsec(&now);
	} while(now - t0 < 1000000ULL);
	if(cmd & DVFS_CMD_BUSY) {
		fprintf(stderr, "dvfsprobe: BUSY stuck\n");
		syscall2(SYS_MEM_UNMAP, (ewokos_addr_t)(uintptr_t)r, 0x1000);
		return 1;
	}
	uint64_t ncmd = (cmd & ~DVFS_CMD_PS1) | ps | DVFS_CMD_SET;
	printf("dvfsprobe: CMD %016llx -> %016llx (ps %u -> %u)\n",
			(unsigned long long)cmd, (unsigned long long)ncmd,
			(unsigned)(cmd & DVFS_CMD_PS1), ps);
	fflush(stdout);
	/* single 64-bit store: the block may only latch full-width writes */
	__asm__ volatile("str %1, [%0]" ::
			"r"(&r[DVFS_CMD >> 2]), "r"(ncmd) : "memory");
	__asm__ volatile("dsb sy" ::: "memory");
	/* immediate readback: did the write latch at all? */
	uint64_t rb = rd64(r, DVFS_CMD);
	printf("dvfsprobe: readback CMD=%016llx\n", (unsigned long long)rb);
	fflush(stdout);
	/* let the transition land, then report */
	usleep(2000);
	cmd = rd64(r, DVFS_CMD);
	st = r[DVFS_STATUS >> 2];
	uint32_t pllf = r[DVFS_PLL_FACTOR >> 2];
	uint32_t mult = (pllf >> 16) & 0xffffu;
	uint32_t div = pllf & 0xffffu;
	uint64_t hz = (div != 0) ? (12000000ULL * mult) / (div + 1) : 0;
	printf("dvfsprobe: after: CMD=%016llx STATUS=%08x cur=%u tgt=%u ~%llu MHz\n",
			(unsigned long long)cmd, st, (st >> 5) & 31, st & 31,
			(unsigned long long)(hz / 1000000));
	syscall2(SYS_MEM_UNMAP, (ewokos_addr_t)(uintptr_t)r, 0x1000);
	return 0;
}

int main(int argc, char** argv) {
	if(argc >= 2 && strcmp(argv[1], "dtb") == 0) {
		/* dump the firmware device tree (raw) to stdout */
		sys_info_t si;
		if(sys_get_sys_info(&si) != 0)
			return 1;
		apple_m4_platform_data_t* pd =
			(apple_m4_platform_data_t*)si.platform_data;
		if(pd->dtb_addr == 0 || pd->dtb_size == 0) {
			fprintf(stderr, "dvfsprobe: no dtb in platform_data\n");
			return 1;
		}
		uint32_t raw = pd->dtb_size;
		if(argc >= 3)
			raw += (uint32_t)strtoul(argv[2], NULL, 0);
		uint32_t sz = (raw + 0xfff) & ~0xfffU;
		ewokos_addr_t va = si.mmio.v_base + DVFS_WIN_OFF;
		if(syscall3(SYS_MEM_MAP, va, (ewokos_addr_t)pd->dtb_addr, sz) != va) {
			fprintf(stderr, "dvfsprobe: dtb map failed\n");
			return 1;
		}
		fwrite((const void*)(uintptr_t)va, 1, raw, stdout);
		fflush(stdout);
		syscall2(SYS_MEM_UNMAP, va, sz);
		return 0;
	}
	if(argc < 2 || strcmp(argv[1], "probe") == 0) {
		dump_cluster("E-cluster", DVFS_E_PHYS);
		dump_cluster("P-cluster", DVFS_P_PHYS);
		return 0;
	}
	if(strcmp(argv[1], "bench") == 0) {
		printf("dvfsprobe: bench %llu MIPS\n",
				(unsigned long long)bench_mips());
		return 0;
	}
	if(strcmp(argv[1], "set") == 0 && argc >= 3) {
		uint32_t ps = (uint32_t)strtoul(argv[2], NULL, 0);
		uint64_t phys = (argc >= 4 && argv[3][0] == 'e') ?
			DVFS_E_PHYS : DVFS_P_PHYS;
		return set_pstate(phys, ps);
	}
	if(strcmp(argv[1], "setbench") == 0 && argc >= 3) {
		uint32_t ps = (uint32_t)strtoul(argv[2], NULL, 0);
		printf("dvfsprobe: before %llu MIPS\n",
				(unsigned long long)bench_mips());
		if(set_pstate(DVFS_P_PHYS, ps) != 0)
			return 1;
		printf("dvfsprobe: after  %llu MIPS\n",
				(unsigned long long)bench_mips());
		return 0;
	}
	fprintf(stderr, "usage: dvfsprobe probe|bench|set <ps> [e]|setbench <ps>\n");
	return 1;
}