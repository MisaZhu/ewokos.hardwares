#!/usr/bin/env python3
"""Full pciinfo + shared parser host tests; no QEMU, hardware, or PCI writes."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import sys

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
CLI = BOARD / "system/drivers/pciinfo/pciinfo.c"
PARSER = BOARD / "kernel/bsp/acpi_parse.c"
ACPI = BOARD / "include/x86_acpi.h"
PLATFORM = BOARD / "include/x86_platform.h"
BSP = BOARD / "system/libs/bsp/include"
LIBC = REPO / "system/basic/libc/libewoksys/include"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"
KERNEL = REPO / "kernel/kernel/include"
ARCH = REPO / "kernel/platform/x86/arch/common/include"
SDK = REPO / "system/build_x86/strix.halo"

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sanitizer/asan_interface.h>
#include <x86_acpi.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

int pciinfo_main(int argc, char **argv);
#define TEST_VA ((uintptr_t)0x52000000u)
#define FUNCTION_SIZE 4096u
#define OUTPUT_SIZE (192u * 1024u)

static x86_pci_ecam_info_t regions;
static uint32_t page[1024];
static uint16_t wanted_segment;
static uint8_t wanted_bus, wanted_device, wanted_function;
static uint64_t wanted_physical;
static int query_failure, map_failure, unmap_failure, unexpected_va;
static int mismatch_offset;
static unsigned queries, maps, unmaps, successful_maps, cf8_reads;
static unsigned pci_writes, resets, cases;
static uintptr_t live_va;
static size_t host_page;
static char output[OUTPUT_SIZE];
static char *bdf[] = {"pciinfo", "0", "0x23", "31", "7", NULL};
static char *noargs[] = {"pciinfo", NULL};

static void release_host_page(void) {
    if (!live_va) return;
    __asan_unpoison_memory_region((void *)live_va, host_page);
    assert(munmap((void *)live_va, host_page) == 0);
    live_va = 0;
}

static void fixture(void) {
    assert(!live_va);
    memset(&regions, 0, sizeof(regions));
    memset(page, 0, sizeof(page));
    regions.count = 1;
    regions.regions[0].base = UINT64_C(0x89d0000000);
    regions.regions[0].segment = 0;
    regions.regions[0].start_bus = 0x20;
    regions.regions[0].end_bus = 0x2f;
    wanted_segment = 0;
    wanted_bus = 0x23;
    wanted_device = 31;
    wanted_function = 7;
    /* Independent fixture: bus=0x23, not bus-start_bus=3. */
    wanted_physical = UINT64_C(0x89d23ff000);
    page[0] = 0x17f01022u;
    page[2] = 0x03000001u;
    page[3] = 0;
    page[4] = 0xdef00004u; /* 64-bit BAR: compare both DWORDs, never map it. */
    page[5] = 0x89u;
    page[0x100 / 4] = 0x00010001u;
    query_failure = map_failure = unmap_failure = unexpected_va = 0;
    mismatch_offset = -1;
    queries = maps = unmaps = successful_maps = cf8_reads = 0;
    pci_writes = resets = 0;
    output[0] = 0;
}

ewokos_addr_t syscall3_raw(int code, ewokos_addr_t a,
        ewokos_addr_t b, ewokos_addr_t c) {
    if (code == SYS_PLATFORM_CTL && a == X86_PLATFORM_ECAM_INFO) {
        assert(++queries == 1 && !maps && !live_va);
        assert(b != 0 && c == sizeof(regions));
        if (query_failure) return (ewokos_addr_t)-1;
        memcpy((void *)(uintptr_t)b, &regions, sizeof(regions));
        return 0;
    }
    if (code == SYS_MEM_MAP_NOCACHE) {
        assert(queries == 1 && ++maps == 1 && !live_va);
        assert(a == TEST_VA && b == wanted_physical && c == FUNCTION_SIZE);
        assert(a < UINT64_C(0x8000000000) && (b & 4095u) == 0);
        if (map_failure) return 0;
        uintptr_t va = TEST_VA + (unexpected_va ? host_page : 0);
        /* No MAP_FIXED: never overwrite another host mapping to fake success. */
        void *p = mmap((void *)va, host_page, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        assert(p != MAP_FAILED && (uintptr_t)p == va);
        memcpy(p, page, sizeof(page));
        assert(mprotect(p, host_page, PROT_READ) == 0); /* Any ECAM write faults. */
        if (host_page > FUNCTION_SIZE)
            __asan_poison_memory_region((char *)p + FUNCTION_SIZE,
                    host_page - FUNCTION_SIZE);
        live_va = va;
        ++successful_maps;
        return va;
    }
    if (code == SYS_MEM_UNMAP) {
        assert(++unmaps == 1 && successful_maps == 1 && live_va);
        assert(a == live_va && b == FUNCTION_SIZE && c == 0);
        assert(memcmp((void *)live_va, page, sizeof(page)) == 0);
        if (unmap_failure) return (ewokos_addr_t)-1;
        release_host_page();
        return 0;
    }
    if (code == SYS_PLATFORM_CTL && a == X86_PLATFORM_PCI_READ32) {
        static const uint8_t offsets[] = {0, 8, 0x0c, 0x10, 0x14};
        assert(!wanted_segment && successful_maps == 1 && live_va && !unmaps);
        assert(cf8_reads < sizeof(offsets));
        uint8_t off = offsets[cf8_reads++];
        uint32_t selector = ((uint32_t)wanted_bus << 16) |
                ((uint32_t)wanted_device << 11) |
                ((uint32_t)wanted_function << 8) | off;
        assert(b == selector && c == 0); /* No command/status DWORD reads. */
        return page[off / 4] ^ (off == mismatch_offset ? 1u : 0u);
    }
    if (code == SYS_PLATFORM_CTL && (a == X86_PLATFORM_PCI_WRITE8 ||
            a == X86_PLATFORM_PCI_WRITE16 || a == X86_PLATFORM_PCI_WRITE32)) {
        ++pci_writes;
        assert(!"PCI configuration write attempted");
    }
    ++resets;
    assert(!"unexpected syscall / controller operation");
    return (ewokos_addr_t)-1;
}

static void run_cli(int argc, char **argv, int expected_result,
        unsigned expected_queries, unsigned expected_maps,
        unsigned expected_unmaps, unsigned expected_cf8) {
    assert(fflush(NULL) == 0);
    FILE *capture = tmpfile();
    assert(capture);
    int out_fd = dup(STDOUT_FILENO), err_fd = dup(STDERR_FILENO);
    assert(out_fd >= 0 && err_fd >= 0);
    assert(dup2(fileno(capture), STDOUT_FILENO) >= 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);
    int result = pciinfo_main(argc, argv);
    assert(fflush(NULL) == 0);
    assert(dup2(out_fd, STDOUT_FILENO) >= 0 && dup2(err_fd, STDERR_FILENO) >= 0);
    assert(close(out_fd) == 0 && close(err_fd) == 0);
    assert(fseek(capture, 0, SEEK_SET) == 0);
    size_t n = fread(output, 1, sizeof(output) - 1, capture);
    assert(!ferror(capture) && feof(capture));
    output[n] = 0;
    assert(fclose(capture) == 0);
    if (result != expected_result)
        fprintf(stderr, "unexpected result %d expected %d:\n%s", result, expected_result, output);
    assert(result == expected_result);
    assert(queries == expected_queries && maps == expected_maps);
    assert(unmaps == expected_unmaps && cf8_reads == expected_cf8);
    assert(maps <= 1 && unmaps == successful_maps);
    assert(!pci_writes && !resets);
    if (unmap_failure && successful_maps) {
        assert(result != 0 && live_va && strstr(output, "pciinfo: unmap failed"));
        /* Host-only fixture cleanup after CLI exit; never a simulated retry. */
        release_host_page();
    } else {
        assert(!live_va);
    }
    ++cases;
}

static void contains(const char *s) { assert(strstr(output, s)); }
static void absent(const char *s) { assert(!strstr(output, s)); }
static uint32_t header(unsigned id, unsigned version, unsigned next) {
    assert(id <= 0xffff && version <= 15 && next <= 0xfff);
    return id | (version << 16) | (next << 20);
}
static unsigned cap_lines(void) {
    const char *p = output;
    unsigned count = 0;
    while ((p = strstr(p, "pciinfo: ecap off=")) != NULL) { ++count; ++p; }
    return count;
}

static void query_and_args(void) {
    fixture();
    regions.count = 2;
    regions.regions[1].base = UINT64_C(0xa000000000);
    regions.regions[1].segment = 7;
    regions.regions[1].start_bus = 0x40;
    regions.regions[1].end_bus = 0x40;
    run_cli(1, noargs, 0, 1, 0, 0, 0);
    contains("pciinfo: ecam regions=2");
    contains("base=0x00000089d0000000 segment=0x0000 buses=0x20-0x2f");
    contains("base=0x000000a000000000 segment=0x0007 buses=0x40-0x40");
    absent("pciinfo: vendor="); absent("pciinfo: ecap off=");
    fixture(); regions.count = X86_PCI_ECAM_MAX_REGIONS;
    for (unsigned i = 1; i < regions.count; ++i) regions.regions[i] = regions.regions[0];
    run_cli(1, noargs, 0, 1, 0, 0, 0); contains("region=31 ");
    for (int explicit_bdf = 0; explicit_bdf <= 1; ++explicit_bdf) {
        fixture(); query_failure = 1; /* Permission denial and absent platform API. */
        run_cli(explicit_bdf ? 5 : 1, explicit_bdf ? bdf : noargs, 1, 1, 0, 0, 0);
        contains("ECAM query unavailable (root required)");
        fixture(); regions.count = 0;
        run_cli(explicit_bdf ? 5 : 1, explicit_bdf ? bdf : noargs, 1, 1, 0, 0, 0);
        contains("pciinfo: ecam regions=0");
        fixture(); regions.count = X86_PCI_ECAM_MAX_REGIONS + 1;
        run_cli(explicit_bdf ? 5 : 1, explicit_bdf ? bdf : noargs, 1, 1, 0, 0, 0);
        contains("invalid ECAM region count"); absent("region=0 ");
    }
    char *wrong_count[] = {"pciinfo", "0", "0", "0", "0", "scan", NULL};
    for (int argc = 0; argc <= 6; ++argc) {
        if (argc == 1 || argc == 5) continue;
        fixture(); run_cli(argc, wrong_count, 1, 0, 0, 0, 0); contains("usage:");
    }
    static const char *bad[] = {
        "", "-0", "-1", "-18446744073709551616", "+1", " 1", "\t-1",
        "1 ", "1\n", "1z", "0x", "0X", "0x1z", "0b10", "1.0",
        "18446744073709551615", "18446744073709551616",
        "0xffffffffffffffff", "0x10000000000000000"
    };
    for (unsigned field = 1; field <= 4; ++field) {
        for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
            char *args[] = {"pciinfo", "0", "0x23", "31", "7", NULL};
            args[field] = (char *)bad[i];
            fixture(); run_cli(5, args, 1, 0, 0, 0, 0); contains("invalid BDF");
        }
    }
    char *bounds[] = {"65536", "256", "32", "8"};
    char *hex_bounds[] = {"0x10000", "0x100", "0x20", "0x8"};
    for (unsigned i = 0; i < 4; ++i) {
        char *args[] = {"pciinfo", "0", "0x23", "31", "7", NULL};
        args[i + 1] = bounds[i]; fixture(); run_cli(5, args, 1, 0, 0, 0, 0);
        args[i + 1] = hex_bounds[i]; fixture(); run_cli(5, args, 1, 0, 0, 0, 0);
    }
    char *decimal[] = {"pciinfo", "0000", "035", "0031", "0007", NULL};
    fixture(); run_cli(5, decimal, 0, 1, 1, 1, 5);
    contains("page=0x00000089d23ff000 va=0x52000000");
    char *hex[] = {"pciinfo", "0X0", "0X23", "0X1F", "0X7", NULL};
    fixture(); run_cli(5, hex, 0, 1, 1, 1, 5);
    char *maximum[] = {"pciinfo", "65535", "255", "31", "7", NULL};
    fixture(); wanted_segment = 0xffff; wanted_bus = 0xff;
    regions.regions[0].segment = 0xffff;
    regions.regions[0].start_bus = regions.regions[0].end_bus = 0xff;
    wanted_physical = UINT64_C(0x89dffff000);
    run_cli(5, maximum, 0, 1, 1, 1, 0); contains("legacy comparison unavailable");
}

static void selection_and_mapping(void) {
    fixture(); regions.count = 3;
    regions.regions[1] = regions.regions[0]; regions.regions[1].segment = 1;
    regions.regions[2] = regions.regions[0]; regions.regions[2].start_bus = 0x30;
    regions.regions[2].end_bus = 0x40;
    run_cli(5, bdf, 0, 1, 1, 1, 5);
    fixture(); regions.count = 2; regions.regions[1] = regions.regions[0];
    run_cli(5, bdf, 1, 1, 0, 0, 0); contains("ambiguous ECAM region");
    fixture(); regions.regions[0].segment = 1;
    run_cli(5, bdf, 1, 1, 0, 0, 0); contains("no ECAM region covers BDF");
    fixture(); regions.regions[0].start_bus = 0x24;
    run_cli(5, bdf, 1, 1, 0, 0, 0);
    fixture(); regions.regions[0].end_bus = 0x22;
    run_cli(5, bdf, 1, 1, 0, 0, 0);
    fixture(); regions.regions[0].start_bus = 0x2f; regions.regions[0].end_bus = 0x20;
    run_cli(5, bdf, 1, 1, 0, 0, 0);
    fixture(); regions.regions[0].base = UINT64_C(0xfffffffffff00000);
    run_cli(5, bdf, 1, 1, 0, 0, 0); contains("invalid ECAM function address");
    fixture(); regions.regions[0].base |= 1;
    run_cli(5, bdf, 1, 1, 0, 0, 0); contains("invalid ECAM function address");
    fixture(); map_failure = 1;
    run_cli(5, bdf, 1, 1, 1, 0, 0); contains("map failed"); absent("vendor=");
    fixture(); unexpected_va = 1;
    run_cli(5, bdf, 1, 1, 1, 1, 0); contains("unexpected VA"); absent("vendor=");
    fixture(); unmap_failure = 1;
    run_cli(5, bdf, 1, 1, 1, 1, 5);
    fixture(); unmap_failure = 1; page[0] = 0;
    run_cli(5, bdf, 1, 1, 1, 1, 0); contains("absent/invalid function");
    fixture(); unmap_failure = unexpected_va = 1;
    run_cli(5, bdf, 1, 1, 1, 1, 0);
    /* Lowest BDF and low physical ECAM are also valid. */
    char *zero[] = {"pciinfo", "0", "0", "0", "0", NULL};
    fixture(); wanted_bus = wanted_device = wanted_function = 0;
    regions.regions[0].base = wanted_physical = UINT64_C(0xe0000000);
    regions.regions[0].start_bus = regions.regions[0].end_bus = 0;
    run_cli(5, zero, 0, 1, 1, 1, 5);
}

static void identity_and_legacy(void) {
    static const uint32_t invalid[] = {
        0, UINT32_MAX, 0x00001022u, 0xffff1022u, 0x17f00000u, 0x17f0ffffu
    };
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        fixture(); page[0] = invalid[i];
        run_cli(5, bdf, 1, 1, 1, 1, 0); contains("absent/invalid function");
    }
    fixture(); run_cli(5, bdf, 0, 1, 1, 1, 5);
    contains("pciinfo: legacy agreement=5"); contains("vendor=0x1022 device=0x17f0");
    static const uint8_t offsets[] = {0, 8, 0x0c, 0x10, 0x14};
    for (unsigned i = 0; i < sizeof(offsets); ++i) {
        fixture(); mismatch_offset = offsets[i];
        run_cli(5, bdf, 1, 1, 1, 1, i + 1);
        contains("legacy mismatch"); absent("legacy agreement=5"); absent("ecap off=");
    }
    char *other_segment[] = {"pciinfo", "7", "0x23", "31", "7", NULL};
    fixture(); wanted_segment = regions.regions[0].segment = 7; mismatch_offset = 0;
    run_cli(5, other_segment, 0, 1, 1, 1, 0);
    contains("legacy comparison unavailable for segment=0x0007"); absent("legacy agreement=");
}

static void capabilities(void) {
    fixture(); page[0x100 / 4] = 0;
    run_cli(5, bdf, 0, 1, 1, 1, 5);
    contains("pciinfo: ecap none (no extended-capability evidence)");
    absent("ecap off="); absent("success"); /* Absence is not ECAP hardware acceptance. */
    fixture(); page[0x100 / 4] = header(1, 1, 0x180);
    page[0x180 / 4] = header(0x10, 2, 0xffc);
    page[0xffc / 4] = header(0x23, 1, 0);
    run_cli(5, bdf, 0, 1, 1, 1, 5); assert(cap_lines() == 3);
    contains("pciinfo: ecap off=0x100 id=0x0001 version=1 next=0x180");
    contains("pciinfo: ecap off=0x180 id=0x0010 version=2 next=0xffc");
    contains("pciinfo: ecap off=0xffc id=0x0023 version=1 next=0x000");
    fixture(); page[0x100 / 4] = header(1, 1, 0x180); /* Zero later header ends normally. */
    run_cli(5, bdf, 0, 1, 1, 1, 5); assert(cap_lines() == 1); absent("ecap none");
    fixture(); page[0x100 / 4] = UINT32_MAX;
    run_cli(5, bdf, 1, 1, 1, 1, 5); contains("ecap all-ones");
    fixture(); page[0x100 / 4] = header(1, 1, 0x180); page[0x180 / 4] = UINT32_MAX;
    run_cli(5, bdf, 1, 1, 1, 1, 5); contains("ecap all-ones off=0x180");
    fixture(); page[0x100 / 4] = header(1, 1, 0x100);
    run_cli(5, bdf, 1, 1, 1, 1, 5); contains("ecap cycle"); assert(cap_lines() == 1);
    fixture(); page[0x100 / 4] = header(1, 1, 0x180); page[0x180 / 4] = header(2, 1, 0x100);
    run_cli(5, bdf, 1, 1, 1, 1, 5); contains("ecap cycle"); assert(cap_lines() == 2);
    static const unsigned bad_next[] = {4, 0x80, 0xfc, 0x101, 0x102, 0x103, 0xffd, 0xffe, 0xfff};
    for (unsigned i = 0; i < sizeof(bad_next) / sizeof(bad_next[0]); ++i) {
        fixture(); page[0x100 / 4] = header(1, 1, bad_next[i]);
        run_cli(5, bdf, 1, 1, 1, 1, 5); contains("invalid ecap next");
        assert(cap_lines() == 1);
    }
    static const uint32_t invalid_header[] = {0x00010000, 0x0001ffff, 0x00000001, 0x18000000};
    for (unsigned i = 0; i < sizeof(invalid_header) / sizeof(invalid_header[0]); ++i) {
        fixture(); page[0x100 / 4] = invalid_header[i];
        run_cli(5, bdf, 1, 1, 1, 1, 5); contains("invalid ecap id/version");
    }
    /* Every possible aligned ECAP DWORD, including the last bitmap bit. */
    fixture();
    for (unsigned off = 0x100; off <= 0xffc; off += 4)
        page[off / 4] = header(1, 1, off == 0xffc ? 0 : off + 4);
    run_cli(5, bdf, 0, 1, 1, 1, 5); assert(cap_lines() == 960);
    fixture();
    for (unsigned off = 0x100; off <= 0xffc; off += 4)
        page[off / 4] = header(1, 1, off == 0xffc ? 0x100 : off + 4);
    run_cli(5, bdf, 1, 1, 1, 1, 5); assert(cap_lines() == 960); contains("ecap cycle");
}

int main(void) {
    _Static_assert(sizeof(x86_pci_ecam_region_t) == 16, "real ECAM region ABI");
    _Static_assert(sizeof(x86_pci_ecam_info_t) == 520, "real ECAM info ABI");
    _Static_assert(X86_PCI_ECAM_MAX_REGIONS == 32, "real region limit");
    _Static_assert(X86_PLATFORM_ECAM_INFO == 0x105u, "real query opcode");
    long size = sysconf(_SC_PAGESIZE);
    assert(size >= FUNCTION_SIZE);
    host_page = (size_t)size;
    query_and_args();
    selection_and_mapping();
    identity_and_legacy();
    capabilities();
    assert(!live_va && !pci_writes && !resets);
    printf("PASS: %u full CLI/shared-parser cases; one read-only ECAM page; no PCI writes/reset\n", cases);
    return 0;
}
'''


def checked(command, **kwargs):
    subprocess.run(command, check=True, timeout=90, **kwargs)


def real_link(root):
    """Use actual EwokOS archives only; never substitute native libc or aliases."""
    cc = shlex.split(os.environ.get("CROSS_CC", "x86_64-elf-gcc"))
    ld = shlex.split(os.environ.get("CROSS_LD", "x86_64-elf-ld"))
    missing = [tool[0] for tool in (cc, ld) if not shutil.which(tool[0])]
    archives = [SDK / "lib" / name for name in
                ("libewoksys.a", "libc.a", "libgloss.a", "libopenlibm.a")]
    missing += [str(path) for path in archives if not path.is_file()]
    if missing:
        print("BLOCKED: real EWOK_LIBC link dependencies: " + ", ".join(missing), flush=True)
        return False
    libgcc = subprocess.check_output(cc + ["-print-libgcc-file-name"], text=True).strip()
    if not Path(libgcc).is_file():
        print("BLOCKED: real libgcc archive: " + libgcc, flush=True)
        return False
    flags = ["-std=c99", "-m64", "-O2", "-ffreestanding", "-fPIC", "-mno-red-zone",
             "-D__ewokos__=1", "-Wall", "-Wextra", "-Werror"]
    for include in (BOARD / "include", BSP, SDK / "include"):
        flags += ["-I", str(include)]
    objects = []
    for source in (CLI, PARSER):
        obj = root / (source.stem + "-ewok.o")
        checked(cc + flags + ["-c", str(source), "-o", str(obj)])
        objects.append(str(obj))
    checked(ld + ["-Ttext=100"] + objects + ["-o", str(root / "pciinfo.elf"),
            "-L", str(SDK / "lib"), "--start-group", "-lewoksys", "-lc", "-lgloss",
            "-lopenlibm", "--end-group", libgcc])
    print("PASS: real EWOK_LIBC static link (ELF not executed)", flush=True)
    return True


def run():
    missing = [str(path) for path in (CLI, PARSER, ACPI, PLATFORM) if not path.is_file()]
    if PLATFORM.is_file() and "X86_PLATFORM_ECAM_INFO" not in PLATFORM.read_text():
        missing.append(str(PLATFORM) + ": X86_PLATFORM_ECAM_INFO")
    if missing:
        print("BLOCKED: shared production dependencies not yet available: " + ", ".join(missing))
        print("No replacement parser/ABI mocks, QEMU, or hardware tests were used.")
        return 1
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    warnings = ["-Wall", "-Wextra", "-Werror"]
    env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
               UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
    native_compiler = clang
    runner = []
    temporary_parent = None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            raise SystemExit("Linux is required for the native low-address mapping fixtures")
        native_compiler = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        temporary_parent = str(REPO)
    with tempfile.TemporaryDirectory(prefix=".tmp-pciinfo-host-", dir=temporary_parent) as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        # Native ARM hosts cannot parse unused x86 port-assembly constraints.
        # Keep the exact real PCI syscall wrappers, removing only the unused
        # direct port-I/O section. The separate x86 build uses the entire header.
        pio = (BSP / "bsp/x86_pio.h").read_text()
        marker = "static inline void io_wait(void)"
        assert marker in pio
        shim = root / "native-include/bsp/x86_pio.h"
        shim.parent.mkdir(parents=True)
        shim.write_text(pio.split(marker, 1)[0] + "\n#endif\n")
        for opt in ("-O0", "-O2"):
            common = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                              "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                              "-nostdinc", "-mno-red-zone"] + warnings
            common += ["-isystem", str(resource / "include")]
            user = common.copy()
            for include in (BOARD / "include", BSP, LIBC, EWOKSYS, KERNEL, ARCH):
                user += ["-I", str(include)]
            checked(user + ["-c", str(CLI), "-o", str(root / ("cli-x86" + opt + ".o"))])
            pure = common.copy()
            for include in (BOARD / "include", LIBC):
                pure += ["-I", str(include)]
            checked(pure + ["-c", str(PARSER), "-o", str(root / ("parser-x86" + opt + ".o"))])
            print("PASS: full CLI/parser x86_64 freestanding, real headers " + opt, flush=True)
            native = native_compiler + ["-std=c99", opt, "-g", "-fno-builtin", "-D_DEFAULT_SOURCE",
                              "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                              "-fno-sanitize-recover=all"] + warnings
            for include in (BOARD / "include", root / "native-include", BSP, EWOKSYS, KERNEL, ARCH):
                native += ["-I", str(include)]
            cli_obj = root / ("cli-native" + opt + ".o")
            parser_obj = root / ("parser-native" + opt + ".o")
            # Only main is renamed to call the complete CLI from the harness;
            # printf/strtoul/errno/etc remain real native libc, never ABI aliases.
            checked(native + ["-Dmain=pciinfo_main", "-c", str(CLI), "-o", str(cli_obj)])
            checked(native + ["-c", str(PARSER), "-o", str(parser_obj)])
            binary = root / ("test" + opt)
            checked(native + [str(harness), str(cli_obj), str(parser_obj), "-o", str(binary)])
            print("Run full CLI/parser native ASan/UBSan " + opt, flush=True)
            checked(runner + [str(binary)], env=env)
        linked = real_link(root)
    print("Host checks passed; " + ("real link passed" if linked else "real link NOT verified") +
          "; kernel integration, QEMU, and hardware acceptance NOT performed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
