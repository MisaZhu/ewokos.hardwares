#!/usr/bin/env python3
"""Full iommuinfo + real shared sources; mock only syscalls/maps, never hardware."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
CLI = BOARD / "system/drivers/iommuinfo/iommuinfo.c"
SOURCES = [CLI] + [BOARD / "kernel/bsp" / name for name in
                   ("acpi_parse.c", "acpi_tables.c", "iommu_probe.c")]
HEADERS = [BOARD / "include" / name for name in
           ("x86_iommu.h", "x86_acpi.h", "x86_acpi_tables.h", "x86_platform.h")]
LIBC = REPO / "system/basic/libc/libewoksys/include"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"
KERNEL = REPO / "kernel/kernel/include"
ARCH = REPO / "kernel/platform/x86/arch/common/include"
SDK = REPO / "system/build_x86/strix.halo"

HARNESS = r'''
#include <assert.h>
#include <stddef.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>
#include <sanitizer/asan_interface.h>
#include <x86_iommu.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

int iommuinfo_main(int argc, char **argv);
#define PAGE 4096u
#define APERTURE 16384u
#define OUTPUT_SIZE (128u * 1024u)
static const uintptr_t vas[3] = {0x52000000u, 0x52200000u, 0x52400000u};
static const size_t lengths[3] = {PAGE, APERTURE, PAGE};
static x86_iommu_snapshot_t snapshot, original;
static x86_pci_ecam_info_t ecam;
static uint32_t pci[PAGE / 4];
static uint64_t mmio[APERTURE / 8];
static uint8_t dte[PAGE];
static uint64_t pci_page, qualified_page;
static uint32_t dte_offset;
static uintptr_t mapped[3];
static size_t host_page, host_lengths[3];
static unsigned queries, ecam_queries, qualifications, maps[3], successes[3], unmaps[3];
static unsigned forbidden, cases;
static int query_fail, ecam_fail, qualification_fail, map_fail, unexpected_va, unmap_fail;
static int change_after_copy;
static volatile sig_atomic_t fault_change, fault_count;
static int last_unmapped;
static char output[OUTPUT_SIZE];
static char *noargs[] = {"iommuinfo", NULL};
static char *unit[] = {"iommuinfo", "0", "0x23ff", NULL};
static char *request[] = {"iommuinfo", "0", "0x23ff", "0x81", NULL};

static void put64(uint8_t *p, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(value >> (i * 8));
}
static void table_words(uint64_t host, uint64_t domain, uint64_t irq, uint64_t fourth) {
    memset(dte, 0xa5, sizeof(dte));
    put64(dte + dte_offset, host);
    put64(dte + dte_offset + 8, domain);
    put64(dte + dte_offset + 16, irq);
    put64(dte + dte_offset + 24, fourth);
}
static void release(unsigned i) {
    assert(mapped[i]);
    __asan_unpoison_memory_region((void *)mapped[i], host_lengths[i]);
    assert(munmap((void *)mapped[i], host_lengths[i]) == 0);
    mapped[i] = 0;
}
static void poison_mapping(unsigned i) {
    uint8_t *p = (void *)mapped[i];
    __asan_poison_memory_region(p, host_lengths[i]);
    if (i == 0) {
        uint32_t cap = snapshot.units[0].capability_offset;
        /* ASan granularity is eight bytes; all other bytes remain forbidden. */
        __asan_unpoison_memory_region(p, 4);
        __asan_unpoison_memory_region(p + 8, 4);
        __asan_unpoison_memory_region(p + cap, 12);
    } else if (i == 1) {
        static const uint32_t offsets[] = {0, 8, 0x10, 0x18, 0x30, 0x1a0, 0x2020};
        for (unsigned j = 0; j < sizeof(offsets) / sizeof(offsets[0]); ++j)
            __asan_unpoison_memory_region(p + offsets[j], 8);
    } else {
        __asan_unpoison_memory_region(p + dte_offset, 32);
    }
}
static void mutate_mmio(unsigned kind) {
    assert(mapped[1]);
    __asan_unpoison_memory_region((void *)mapped[1], host_lengths[1]);
    assert(mprotect((void *)mapped[1], host_lengths[1], PROT_READ | PROT_WRITE) == 0);
    uint64_t *p = (void *)mapped[1];
    if (kind == 1) mmio[0x18 / 8] ^= UINT64_C(1);
    if (kind == 2) mmio[0] ^= UINT64_C(0x1000);
    if (kind == 3) mmio[0x30 / 8] = UINT64_MAX;
    memcpy(p, mmio, sizeof(mmio));
    assert(mprotect(p, host_lengths[1], PROT_READ) == 0);
    poison_mapping(1);
}
/* The mock MMIO mapping's status page is a deterministic read gate: control/table
 * have already been read when status faults. Simulate a firmware change there,
 * without wrapping/replacing any production sampler or volatile read callback. */
static void status_gate(int signal_number, siginfo_t *info, void *unused) {
    (void)unused;
    assert(signal_number == SIGSEGV && fault_change && !fault_count && mapped[1]);
    uintptr_t address = (uintptr_t)info->si_addr;
    assert(address >= mapped[1] + 0x2000 && address < mapped[1] + 0x3000);
    assert(mprotect((void *)mapped[1], host_lengths[1], PROT_READ | PROT_WRITE) == 0);
    unsigned offset = fault_change == 2 || fault_change == 4 ? 0 : 0x18;
    uint64_t value = fault_change >= 3 ? UINT64_MAX :
        mmio[offset / 8] ^ (offset ? UINT64_C(1) : UINT64_C(0x1000));
    mmio[offset / 8] = value;
    *(volatile uint64_t *)(mapped[1] + offset) = value; /* Fixture firmware only. */
    assert(mprotect((void *)mapped[1], host_lengths[1], PROT_READ) == 0);
    ++fault_count;
}
static void mutate_pci_after_copy(void) {
    assert(mapped[0] && mapped[1]);
    __asan_unpoison_memory_region((void *)mapped[0], host_lengths[0]);
    assert(mprotect((void *)mapped[0], host_lengths[0], PROT_READ | PROT_WRITE) == 0);
    if (change_after_copy == 4) pci[0] = 0;
    else pci[snapshot.units[0].capability_offset / 4 + 1] ^= 0x4000;
    memcpy((void *)mapped[0], pci, sizeof(pci));
    assert(mprotect((void *)mapped[0], host_lengths[0], PROT_READ) == 0);
    poison_mapping(0);
    /* A failed fresh PCI verification MUST NOT read already-mapped MMIO. */
    __asan_poison_memory_region((void *)mapped[1], host_lengths[1]);
}
static void fixture(void) {
    assert(!mapped[0] && !mapped[1] && !mapped[2]);
    memset(&snapshot, 0, sizeof(snapshot));
    memset(&ecam, 0, sizeof(ecam));
    memset(pci, 0, sizeof(pci));
    memset(mmio, 0, sizeof(mmio));
    snapshot.version = X86_IOMMU_SNAPSHOT_VERSION;
    snapshot.count = 1;
    x86_iommu_state_t *s = &snapshot.units[0];
    s->segment = 0; s->devid = 0x23ff; s->ivhd_type = 0x10;
    s->capability_offset = 0x40;
    s->flags = X86_IOMMU_PCI_VERIFIED | X86_IOMMU_MMIO_SAMPLED;
    s->base = UINT64_C(0xfed80000);
    s->pci_identity = pci[0] = 0x17f01022u;
    s->pci_class = pci[2] = 0x08060001u;
    s->pci_cap = pci[0x40 / 4] = 0x0fu;
    /* Bit0 CLEAR is a legitimate readable PCI base, not decode disabled. */
    s->pci_base_low = pci[0x44 / 4] = (uint32_t)s->base;
    s->control = mmio[0x18 / 8] = UINT64_C(1) | (UINT64_C(1) << 2) |
        (UINT64_C(1) << 12) | (UINT64_C(1) << 16) | (UINT64_C(1) << 17) |
        (UINT64_C(1) << 50);
    s->device_table = mmio[0] = UINT64_C(0x123400001);
    s->command_buffer = mmio[8 / 8] = UINT64_C(0x11111001);
    s->event_buffer = mmio[0x10 / 8] = UINT64_C(0x22222001);
    s->status = mmio[0x2020 / 8] = 0x10;
    s->efr = mmio[0x30 / 8] = UINT64_C(1) << 6;
    s->efr2 = mmio[0x1a0 / 8] = 0x1234;
    s->table_efr = s->efr;
    s->table_efr2 = s->efr2;
    ecam.count = 1;
    ecam.regions[0].base = UINT64_C(0x89d0000000);
    ecam.regions[0].segment = 0;
    ecam.regions[0].start_bus = 0x20; ecam.regions[0].end_bus = 0x2f;
    /* Independent expected address: MCFG base addresses bus ZERO, not start_bus. */
    pci_page = UINT64_C(0x89d23ff000);
    qualified_page = UINT64_C(0x123401000); dte_offset = 0x20;
    table_words(UINT64_C(0xdeadb000) | (UINT64_C(3) << 9) | 3u |
            (UINT64_C(1) << 61) | (UINT64_C(1) << 62),
            UINT64_C(0xfeed00001234), UINT64_C(0xabcde000) | 1u | (UINT64_C(2) << 60),
            UINT64_C(0x8765432101234567));
    query_fail = ecam_fail = qualification_fail = change_after_copy = 0;
    fault_change = fault_count = 0;
    map_fail = unexpected_va = unmap_fail = -1;
    queries = ecam_queries = qualifications = forbidden = 0;
    memset(maps, 0, sizeof(maps)); memset(successes, 0, sizeof(successes));
    memset(unmaps, 0, sizeof(unmaps));
    last_unmapped = 3; output[0] = 0;
}

ewokos_addr_t syscall3_raw(int code, ewokos_addr_t a, ewokos_addr_t b, ewokos_addr_t c) {
    if (code == SYS_PLATFORM_CTL && a == X86_PLATFORM_IOMMU_SNAPSHOT) {
        assert(++queries == 1 && !ecam_queries && !maps[0] && !maps[1] && !maps[2]);
        assert(b && c == sizeof(snapshot));
        if (query_fail) return (ewokos_addr_t)-1;
        memcpy((void *)(uintptr_t)b, &snapshot, sizeof(snapshot));
        return 0;
    }
    if (code == SYS_PLATFORM_CTL && a == X86_PLATFORM_ECAM_INFO) {
        assert(queries == 1 && ++ecam_queries == 1 && !maps[0] && !maps[1] && !maps[2]);
        assert(b && c == sizeof(ecam));
        if (ecam_fail) return (ewokos_addr_t)-1;
        memcpy((void *)(uintptr_t)b, &ecam, sizeof(ecam));
        return 0;
    }
    if (code == SYS_PLATFORM_CTL && a == X86_PLATFORM_PHYS_RAM_CHECK) {
        assert(queries == 1 && ecam_queries == 1 && mapped[0] && mapped[1]);
        assert(++qualifications == 1 && !maps[2] && b == qualified_page && c == PAGE);
        return qualification_fail ? (ewokos_addr_t)-1 : 0;
    }
    if (code == SYS_MEM_MAP_NOCACHE) {
        unsigned i;
        for (i = 0; i < 3; ++i) if (a == vas[i]) break;
        assert(i < 3 && ++maps[i] == 1 && !mapped[i]);
        assert(queries == 1 && ecam_queries == 1 && c == lengths[i]);
        assert(a < UINT64_C(0x8000000000) && !(b & (PAGE - 1u)));
        if (i == 0) assert(b == pci_page && !maps[1] && !maps[2]);
        if (i == 1) assert(b == snapshot.units[0].base && mapped[0] && !maps[2]);
        if (i == 2) assert(b == qualified_page && mapped[0] && mapped[1] && qualifications == 1);
        if (map_fail == (int)i) return 0;
        uintptr_t va = vas[i] + (unexpected_va == (int)i ? host_page : 0);
        size_t length = (lengths[i] + host_page - 1u) / host_page * host_page;
        /* Hints only; never MAP_FIXED over unrelated host memory or change PAGEZERO. */
        void *p = mmap((void *)va, length, PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        assert(p != MAP_FAILED && (uintptr_t)p == va);
        const void *bytes = i == 0 ? (const void *)pci : i == 1 ? (const void *)mmio : (const void *)dte;
        memcpy(p, bytes, lengths[i]);
        assert(mprotect(p, length, PROT_READ) == 0); /* Any PCI/MMIO/DTE write faults. */
        mapped[i] = va; host_lengths[i] = length; ++successes[i];
        poison_mapping(i);
        if (i == 1 && fault_change) {
            assert(host_page == PAGE && va == vas[i]);
            assert(mprotect((void *)(mapped[1] + 0x2000), PAGE, PROT_NONE) == 0);
        }
        if (i == 2 && change_after_copy) {
            if (change_after_copy <= 3) mutate_mmio((unsigned)change_after_copy);
            else mutate_pci_after_copy();
        }
        return va;
    }
    if (code == SYS_MEM_UNMAP) {
        unsigned i;
        for (i = 0; i < 3; ++i) if (mapped[i] && a == mapped[i]) break;
        assert(i < 3 && ++unmaps[i] == 1 && successes[i] == 1);
        assert((int)i < last_unmapped); last_unmapped = (int)i;
        assert(b == lengths[i] && c == 0);
        __asan_unpoison_memory_region((void *)mapped[i], host_lengths[i]);
        const void *bytes = i == 0 ? (const void *)pci : i == 1 ? (const void *)mmio : (const void *)dte;
        assert(memcmp((void *)mapped[i], bytes, lengths[i]) == 0);
        if (unmap_fail == (int)i) return (ewokos_addr_t)-1;
        release(i);
        return 0;
    }
    ++forbidden;
    assert(!"unexpected syscall: CF8, PCI/MMIO write, DMA allocation, control/reset, etc.");
    return (ewokos_addr_t)-1;
}

static void contains(const char *s) {
    if (!strstr(output, s)) fprintf(stderr, "missing '%s':\n%s", s, output);
    assert(strstr(output, s));
}
static void absent(const char *s) { assert(!strstr(output, s)); }
static void run_cli(int argc, char **argv, int expected, unsigned q, unsigned e,
        unsigned p, unsigned m, unsigned d, unsigned ram) {
    original = snapshot;
    assert(fflush(NULL) == 0);
    FILE *capture = tmpfile(); assert(capture);
    int out = dup(STDOUT_FILENO), err = dup(STDERR_FILENO);
    assert(out >= 0 && err >= 0);
    assert(dup2(fileno(capture), STDOUT_FILENO) >= 0 && dup2(fileno(capture), STDERR_FILENO) >= 0);
    int result = iommuinfo_main(argc, argv);
    assert(fflush(NULL) == 0);
    assert(dup2(out, STDOUT_FILENO) >= 0 && dup2(err, STDERR_FILENO) >= 0);
    assert(close(out) == 0 && close(err) == 0);
    assert(fseek(capture, 0, SEEK_SET) == 0);
    size_t n = fread(output, 1, sizeof(output) - 1, capture);
    assert(!ferror(capture) && feof(capture)); output[n] = 0;
    assert(fclose(capture) == 0);
    if (result != expected) fprintf(stderr, "result=%d expected=%d\n%s", result, expected, output);
    assert(result == expected);
    if (queries != q || ecam_queries != e || qualifications != ram ||
            maps[0] != p || maps[1] != m || maps[2] != d)
        fprintf(stderr, "case=%u query/ecam/ram=%u/%u/%u expected=%u/%u/%u maps=%u/%u/%u expected=%u/%u/%u\n%s",
                cases, queries, ecam_queries, qualifications, q, e, ram,
                maps[0], maps[1], maps[2], p, m, d, output);
    assert(queries == q && ecam_queries == e && qualifications == ram);
    assert(maps[0] == p && maps[1] == m && maps[2] == d);
    assert(!forbidden && memcmp(&snapshot, &original, sizeof(snapshot)) == 0);
    assert(fault_count == (fault_change ? 1 : 0));
    for (unsigned i = 0; i < 3; ++i) {
        assert(unmaps[i] == successes[i]);
        if (unmap_fail == (int)i && successes[i]) {
            assert(result != 0 && mapped[i]); contains("unmap failed");
            release(i); /* Host cleanup only AFTER CLI exit; no simulated retry. */
        } else assert(!mapped[i]);
    }
    absent("DMA ready"); absent("IRQ ready"); absent("isolation working");
    absent("IR enabled"); absent("decode disabled"); absent("effective IRQ enabled");
    if (q && !query_fail && !strstr(output, "invalid snapshot metadata")) {
        contains("configured only; actual DMA/IRQ not verified");
        contains("sampling time only, not future firmware/SMM changes");
    }
    ++cases;
}
static void live_ok(int with_requester) {
    run_cli(with_requester ? 4 : 3, with_requester ? request : unit, 0, 1, 1, 1, 1,
            with_requester ? 1 : 0, with_requester ? 1 : 0);
}

static void arguments_and_snapshot(void) {
    char *extra[] = {"iommuinfo", "0", "0", "0", "extra", NULL};
    for (int argc = 0; argc <= 5; ++argc) {
        if (argc == 1 || argc == 3 || argc == 4) continue;
        fixture(); run_cli(argc, extra, 1, 0, 0, 0, 0, 0, 0); contains("usage:");
    }
    static const char *bad[] = {"", "-0", "-1", "+1", " 1", "\t1", "1 ", "1\n",
        "1x", "0x", "0X", "0x1g", "0b1", "1.0", "65536", "0x10000",
        "18446744073709551615", "18446744073709551616", "0xffffffffffffffff",
        "0x10000000000000000", "99999999999999999999999999999999999999999999999"};
    for (unsigned field = 1; field <= 3; ++field) {
        for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
            char *args[] = {"iommuinfo", "0", "0x23ff", "0x81", NULL};
            args[field] = (char *)bad[i];
            fixture(); run_cli(4, args, 1, 0, 0, 0, 0, 0, 0); contains("invalid argument");
        }
    }
    for (int argc = 1; argc <= 4; ++argc) {
        if (argc == 2) continue;
        fixture(); query_fail = 1;
        run_cli(argc, argc == 1 ? noargs : request, 1, 1, 0, 0, 0, 0, 0);
        contains("early snapshot unavailable (root required)");
    }
    fixture(); snapshot.count = 0;
    run_cli(1, noargs, 0, 1, 0, 0, 0, 0, 0); contains("count=0");
    fixture(); snapshot.count = X86_IOMMU_MAX_UNITS;
    for (unsigned i = 1; i < snapshot.count; ++i) {
        snapshot.units[i] = snapshot.units[0]; snapshot.units[i].devid = (uint16_t)i;
    }
    run_cli(1, noargs, 0, 1, 0, 0, 0, 0, 0); contains("count=32");
    fixture(); snapshot.flags = X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS;
    run_cli(1, noargs, 0, 1, 0, 0, 0, 0, 0); contains("flags=0x00000001");
    for (unsigned bad_meta = 0; bad_meta < 5; ++bad_meta) {
        fixture();
        if (bad_meta == 0) snapshot.version = 0;
        if (bad_meta == 1) snapshot.version = 2;
        if (bad_meta == 2) snapshot.count = X86_IOMMU_MAX_UNITS + 1u;
        if (bad_meta == 3) snapshot.reserved = 1;
        if (bad_meta == 4) snapshot.flags = 0x80000000u;
        run_cli(3, unit, 1, 1, 0, 0, 0, 0, 0); contains("invalid snapshot metadata");
    }
    for (unsigned bad_state = 0; bad_state < 7; ++bad_state) {
        fixture();
        if (bad_state == 0) snapshot.units[0].error = X86_IOMMU_ERROR_BASE_CONFLICT;
        if (bad_state == 1) snapshot.units[0].error = X86_IOMMU_ERROR_IDENTITY;
        if (bad_state == 2) snapshot.units[0].flags |= X86_IOMMU_UNSTABLE;
        if (bad_state == 3) snapshot.units[0].flags |= X86_IOMMU_ALL_ONES;
        if (bad_state == 4) snapshot.units[0].flags = 0;
        if (bad_state == 5) snapshot.units[0].reserved0 = 1;
        if (bad_state == 6) snapshot.units[0].flags |= 0x80000000u;
        run_cli(1, noargs, 0, 1, 0, 0, 0, 0, 0);
        contains("no stable configuration inferred"); absent("sampled configuration");
        contains("early CONTROL="); contains("early PCI identity=");
    }
    fixture(); run_cli(1, noargs, 0, 1, 0, 0, 0, 0, 0);
    contains("early sampled configuration IommuEn(bit0)=1 cmd(bit12)=1 evt(bit2)=1 GT(bit16)=1 GA(bit17)=1 XT(bit50)=1 IA-support(EFR bit6)=1");
    contains("base-low bit0 is configuration write-lock, not decode-enable");
    absent("live BDF="); absent("DTE page=");
}

static void selection_and_metadata(void) {
    fixture(); snapshot.count = 0;
    run_cli(3, unit, 1, 1, 0, 0, 0, 0, 0); contains("no snapshot unit matches");
    fixture(); snapshot.units[0].segment = 1;
    run_cli(3, unit, 1, 1, 0, 0, 0, 0, 0);
    fixture(); snapshot.units[0].devid ^= 1u;
    run_cli(3, unit, 1, 1, 0, 0, 0, 0, 0);
    fixture(); snapshot.count = 2; snapshot.units[1] = snapshot.units[0];
    run_cli(4, request, 1, 1, 0, 0, 0, 0, 0); contains("ambiguous snapshot unit");
    fixture(); snapshot.count = 2; snapshot.units[1] = snapshot.units[0]; snapshot.units[1].segment = 1;
    live_ok(0); contains("live BDF=0x0000:0x23:0x1f.7 PCI-page=0x00000089d23ff000");
    fixture(); snapshot.count = 3;
    snapshot.units[1] = snapshot.units[2] = snapshot.units[0];
    snapshot.units[0].segment = 1; snapshot.units[1].devid ^= 1u;
    live_ok(1); contains("live BDF=0x0000:0x23:0x1f.7");
    for (unsigned bad = 0; bad < 10; ++bad) {
        fixture(); x86_iommu_state_t *s = &snapshot.units[0];
        if (bad == 0) s->error = X86_IOMMU_ERROR_BASE_CONFLICT;
        if (bad == 1) s->reserved0 = 1;
        if (bad == 2) s->ivhd_type = 0x20;
        if (bad == 3) s->base = 0;
        if (bad == 4) s->base |= 0x1000;
        if (bad == 5) s->base = UINT64_C(0xffffffffffffc000);
        if (bad == 6) s->capability_offset = 0x41;
        if (bad == 7) s->capability_offset = 0xff8;
        if (bad == 8) s->capability_offset = 0xffff;
        if (bad == 9) s->error = X86_IOMMU_ERROR_MMIO_CALLBACK;
        run_cli(4, request, 1, 1, 0, 0, 0, 0, 0); contains("live access refused");
    }
    fixture(); ecam_fail = 1;
    run_cli(3, unit, 1, 1, 1, 0, 0, 0, 0); contains("no CF8 fallback");
    for (unsigned bad = 0; bad < 10; ++bad) {
        fixture();
        if (bad == 0) ecam.count = X86_PCI_ECAM_MAX_REGIONS + 1;
        if (bad == 1) ecam.reserved = 1;
        if (bad == 2) ecam.count = 0;
        if (bad == 3) ecam.regions[0].segment = 1;
        if (bad == 4) ecam.regions[0].start_bus = 0x24;
        if (bad == 5) ecam.regions[0].end_bus = 0x22;
        if (bad == 6) { ecam.count = 2; ecam.regions[1] = ecam.regions[0]; }
        if (bad == 7) ecam.regions[0].base |= 1;
        if (bad == 8) ecam.regions[0].base = UINT64_C(0xfffffffffff00000);
        if (bad == 9) ecam.regions[0].reserved = 1;
        run_cli(3, unit, 1, 1, 1, 0, 0, 0, 0);
    }
    fixture(); ecam.count = 3;
    ecam.regions[1] = ecam.regions[0]; ecam.regions[1].segment = 9;
    ecam.regions[2] = ecam.regions[0]; ecam.regions[2].start_bus = 0x30;
    live_ok(0);
    char *decimal[] = {"iommuinfo", "0000", "09215", "00129", NULL};
    fixture(); run_cli(4, decimal, 0, 1, 1, 1, 1, 1, 1); contains("requester-id=0x0081");
    char *hex[] = {"iommuinfo", "0X0", "0X23FF", "0X81", NULL};
    fixture(); run_cli(4, hex, 0, 1, 1, 1, 1, 1, 1);
    char *maximum[] = {"iommuinfo", "65535", "65535", "65535", NULL};
    fixture(); snapshot.units[0].segment = ecam.regions[0].segment = 0xffff;
    snapshot.units[0].devid = 0xffff;
    ecam.regions[0].start_bus = ecam.regions[0].end_bus = 0xff;
    pci_page = UINT64_C(0x89dffff000);
    snapshot.units[0].device_table = mmio[0] = UINT64_C(0x1234001ff);
    qualified_page = UINT64_C(0x1235ff000); dte_offset = 4064;
    table_words(0, 0, 0, 0);
    run_cli(4, maximum, 0, 1, 1, 1, 1, 1, 1);
    contains("BDF=0xffff:0xff:0x1f.7"); contains("requester-id=0xffff"); contains("offset=0xfe0");
    char *zero[] = {"iommuinfo", "0", "0", "0", NULL};
    fixture(); snapshot.units[0].devid = 0;
    ecam.regions[0].start_bus = ecam.regions[0].end_bus = 0;
    pci_page = ecam.regions[0].base;
    qualified_page = UINT64_C(0x123400000); dte_offset = 0; table_words(0, 0, 0, 0);
    run_cli(4, zero, 0, 1, 1, 1, 1, 1, 1); contains("requester-id=0x0000");
}

static void pci_and_live(void) {
    fixture(); live_ok(0); contains("early/live raw-changed=no control/devtable-changed=no");
    contains("live CONTROL="); contains("support only, not IR enable");
    fixture(); pci[0x44 / 4] |= 1u; live_ok(0);
    contains("raw-changed=yes"); contains("base-low=0xfed80001");
    fixture(); mmio[0x18 / 8] = 0; mmio[0x30 / 8] = 0; live_ok(0);
    contains("raw-changed=yes control/devtable-changed=yes");
    contains("live sampled configuration IommuEn(bit0)=0 cmd(bit12)=0 evt(bit2)=0 GT(bit16)=0 GA(bit17)=0 XT(bit50)=0 IA-support(EFR bit6)=0");
    static const uint32_t identities[] = {0, UINT32_MAX, 0x17f08086u, 0x00001022u, 0xffff1022u};
    for (unsigned i = 0; i < sizeof(identities) / sizeof(identities[0]); ++i) {
        fixture(); pci[0] = identities[i];
        run_cli(4, request, 1, 1, 1, 1, 0, 0, 0);
        contains("live sample failed"); absent("live sampled configuration");
    }
    for (unsigned bad = 0; bad < 6; ++bad) {
        fixture();
        if (bad == 0) pci[2] = 0x08060100u;
        if (bad == 1) pci[2] = UINT32_MAX;
        if (bad == 2) pci[0x40 / 4] = 0x10;
        if (bad == 3) pci[0x40 / 4] = UINT32_MAX;
        if (bad == 4) pci[0x44 / 4] ^= 0x4000;
        if (bad == 5) pci[0x48 / 4] = 1;
        run_cli(4, request, 1, 1, 1, 1, 0, 0, 0); absent("live sampled configuration");
    }
    /* Last valid capability fits all three DWORDs into exactly one function page. */
    fixture(); snapshot.units[0].capability_offset = 0xff4;
    pci[0xff4 / 4] = 0x0f; pci[0xff8 / 4] = 0xfed80000; pci[0xffc / 4] = 0;
    live_ok(0); contains("cap-offset=0x0ff4");
    static const uint32_t offsets[] = {0x18, 0x30, 0, 8, 0x10, 0x2020, 0x1a0};
    for (unsigned i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
        fixture(); mmio[offsets[i] / 8] = UINT64_MAX;
        run_cli(4, request, 1, 1, 1, 1, 1, 0, 0);
        contains("live sample failed"); absent("live sampled configuration");
    }
    if (host_page == PAGE) {
        for (int changed = 1; changed <= 4; ++changed) {
            fixture(); fault_change = changed;
            run_cli(4, request, 1, 1, 1, 1, 1, 0, 0);
            contains("live sample failed/incomplete/unstable");
            contains("early/live raw comparison unavailable");
            absent("live sampled configuration"); absent("DTE page=");
            if (changed <= 2) contains("flags=0x00000007 error=0x00000000");
        }
    }
    for (unsigned type = 0; type < 2; ++type) {
        fixture(); snapshot.units[0].ivhd_type = type ? 0x40 : 0x11;
        live_ok(0);
        fixture(); snapshot.units[0].ivhd_type = type ? 0x40 : 0x11;
        mmio[0x30 / 8] ^= 0x80; live_ok(0); contains("raw-changed=yes");
    }
    /* An unstable early observation does not silently replace current raw evidence. */
    fixture(); snapshot.units[0].flags |= X86_IOMMU_UNSTABLE;
    live_ok(0); contains("early incomplete/error/unstable"); contains("live sampled configuration");
}

static void mappings_and_cleanup(void) {
    for (int i = 0; i < 3; ++i) {
        fixture(); map_fail = i;
        run_cli(4, request, 1, 1, 1, 1, i >= 1, i == 2, i == 2);
        contains("map failed");
        fixture(); unexpected_va = i;
        run_cli(4, request, 1, 1, 1, 1, i >= 1, i == 2, i == 2);
        contains("unexpected VA"); assert(successes[i] == 1 && unmaps[i] == 1);
        fixture(); unmap_fail = i;
        run_cli(4, request, 1, 1, 1, 1, 1, 1, 1); contains("unmap failed");
        fixture(); unexpected_va = unmap_fail = i;
        run_cli(4, request, 1, 1, 1, 1, i >= 1, i == 2, i == 2);
    }
    fixture(); pci[0] = 0; unmap_fail = 0;
    run_cli(4, request, 1, 1, 1, 1, 0, 0, 0);
    fixture(); mmio[0x30 / 8] = UINT64_MAX; unmap_fail = 1;
    run_cli(4, request, 1, 1, 1, 1, 1, 0, 0);
    fixture(); qualification_fail = 1; unmap_fail = 1;
    run_cli(4, request, 1, 1, 1, 1, 1, 0, 1);
}

static void dte_checks(void) {
    fixture(); live_ok(1);
    contains("DTE page=0x0000000123401000 offset=0x020");
    contains("DTE host_root=0x00000000deadb000 irq_root=0x00000000abcde000 domain=4660 mode=3 valid=1 translation_valid=1 read=1 write=1");
    contains("irq_table_enable(word2 bit0)=1 irq_control(word2 bits61:60)=2");
    contains("words[3]=0x8765432101234567");
    contains("explicit requester-id=0x0081 (used unchanged; no HID/alias translation guessed)");
    contains("GA/XT/IA support do not establish effective IRQ routing");
    for (unsigned bad = 0; bad < 5; ++bad) {
        fixture();
        if (bad == 0) mmio[0] = 0;
        if (bad == 1) mmio[0] = UINT64_C(0x123400200); /* Reserved bit9. */
        if (bad == 2) mmio[0] = UINT64_C(0x123400000); /* One page: requester129 out of bounds. */
        if (bad == 3) mmio[0] = UINT64_C(0x0010000123400001); /* Reserved address bit52. */
        if (bad == 4) mmio[0] = 0x1ff; /* Missing base. */
        run_cli(4, request, 1, 1, 1, 1, 1, 0, 0);
        if (bad == 0) contains("DeviceTable=0; DTE is not readable");
        else contains("DTE not readable");
        absent("DTE host_root=");
    }
    char *last_in_page[] = {"iommuinfo", "0", "0x23ff", "127", NULL};
    fixture(); mmio[0] = UINT64_C(0x123400000);
    qualified_page = UINT64_C(0x123400000); dte_offset = 4064;
    table_words(0, 0, 0, 0);
    run_cli(4, last_in_page, 0, 1, 1, 1, 1, 1, 1); contains("offset=0xfe0");
    fixture(); qualification_fail = 1;
    run_cli(4, request, 1, 1, 1, 1, 1, 0, 1);
    contains("firmware-RAM qualification"); contains("not mapped"); absent("DTE host_root=");
    for (unsigned conflict = 0; conflict < 2; ++conflict) {
        fixture();
        uint64_t base = conflict ? pci_page : snapshot.units[0].base;
        mmio[0] = base | 1u; qualified_page = base + PAGE;
        /* requester129 selects next page; PCI conflict needs requester1 instead. */
        char *one[] = {"iommuinfo", "0", "0x23ff", "1", NULL};
        if (conflict) { qualified_page = base; dte_offset = 32; }
        run_cli(4, conflict ? one : request, 1, 1, 1, 1, 1, 0, 1);
        contains("overlaps PCI/IOMMU MMIO; not mapped");
    }
    for (int changed = 1; changed <= 5; ++changed) {
        fixture(); change_after_copy = changed;
        run_cli(4, request, 1, 1, 1, 1, 1, 1, 1);
        contains("unstable/error DTE recheck"); contains("copied bytes discarded");
        absent("live-after-DTE sampled configuration");
        absent("DTE host_root="); absent("DTE requester-id=");
    }
    /* Exhaustive small configured combinations cannot become a readiness statement. */
    for (unsigned irqctl = 0; irqctl < 4; ++irqctl) {
        for (unsigned enabled = 0; enabled < 2; ++enabled) {
            for (unsigned translated = 0; translated < 2; ++translated) {
                fixture();
                mmio[0x18 / 8] = translated ? snapshot.units[0].control : 0;
                mmio[0x30 / 8] = enabled ? UINT64_C(1) << 6 : 0;
                table_words(UINT64_C(0xdeadb000) | (UINT64_C(7) << 9) |
                        (translated ? 3u : 0u), 0xffff,
                        UINT64_C(0xabcde000) | enabled | ((uint64_t)irqctl << 60), 0);
                live_ok(1);
                char text[100];
                snprintf(text, sizeof(text), "irq_table_enable(word2 bit0)=%u irq_control(word2 bits61:60)=%u",
                        enabled, irqctl);
                contains(text); contains("domain=65535 mode=7");
                contains("configured only; actual DMA/IRQ not verified");
            }
        }
    }
    /* A raw all-ones DTE is shown as configuration bytes, never proof of working DMA. */
    fixture(); table_words(UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX);
    live_ok(1); contains("words[0]=0xffffffffffffffff");
}

static void pure_dte_boundaries(void) {
    /* Real pure helpers, not replacement algorithms or mocked CLI readers. */
    for (uint32_t rid = 0; rid <= 0xffff; ++rid) {
        uint64_t page = 0; uint32_t off = 0;
        assert(x86_iommu_dte_location(UINT64_C(0x1234001ff), (uint16_t)rid, &page, &off) == 0);
        uint64_t address = UINT64_C(0x123400000) + (uint64_t)rid * 32u;
        assert(page == (address & ~UINT64_C(4095)) && off == (address & 4095u));
        assert(!(off & 31u) && off <= PAGE - 32u);
    }
    static const uint64_t bad[] = {0, 1, 0x1ff, UINT64_MAX,
        UINT64_C(0x123400200), UINT64_C(0x0010000123400001)};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        uint64_t page = UINT64_C(0xaabbccdd); uint32_t off = 0x1234;
        assert(x86_iommu_dte_location(bad[i], 0, &page, &off) == -1);
        assert(page == UINT64_C(0xaabbccdd) && off == 0x1234);
    }
    uint64_t page = 7; uint32_t off = 9;
    assert(x86_iommu_dte_location(UINT64_C(0x123400000), 128, &page, &off) == -1);
    assert(page == 7 && off == 9);
    assert(x86_iommu_dte_location(UINT64_C(0x123400000), 127, &page, &off) == 0);
    assert(off == 4064);
    assert(x86_iommu_dte_location(UINT64_C(0x123400000), 0, NULL, &off) == -1);
    assert(x86_iommu_dte_location(UINT64_C(0x123400000), 0, &page, NULL) == -1);
    uint8_t *exact = malloc(32); assert(exact);
    for (unsigned i = 0; i < 32; ++i) exact[i] = (uint8_t)i;
    x86_iommu_dte_t decoded;
    assert(x86_iommu_decode_dte(exact, &decoded) == 0);
    assert(decoded.words[0] == UINT64_C(0x0706050403020100));
    assert(decoded.words[3] == UINT64_C(0x1f1e1d1c1b1a1918));
    free(exact);
    assert(x86_iommu_decode_dte(NULL, &decoded) == -1);
    assert(x86_iommu_decode_dte(dte, NULL) == -1);
}

int main(void) {
    _Static_assert(sizeof(x86_iommu_state_t) == 120, "real unit ABI");
    _Static_assert(sizeof(x86_iommu_snapshot_t) == 3856, "real snapshot ABI");
    _Static_assert(offsetof(x86_iommu_state_t, base) == 40, "real base offset");
    _Static_assert(X86_PLATFORM_IOMMU_SNAPSHOT == 0x107u, "real snapshot op");
    _Static_assert(X86_PLATFORM_PHYS_RAM_CHECK == 0x108u, "real RAM qualification op");
    long n = sysconf(_SC_PAGESIZE); assert(n >= PAGE); host_page = (size_t)n;
    struct sigaction gate = {0}, previous;
    gate.sa_sigaction = status_gate; gate.sa_flags = SA_SIGINFO;
    assert(sigemptyset(&gate.sa_mask) == 0);
    assert(sigaction(SIGSEGV, &gate, &previous) == 0);
    arguments_and_snapshot(); selection_and_metadata(); pci_and_live();
    mappings_and_cleanup(); dte_checks(); pure_dte_boundaries();
    assert(!mapped[0] && !mapped[1] && !mapped[2] && !forbidden);
    assert(sigaction(SIGSEGV, &previous, NULL) == 0);
    printf("PASS: %u full CLI/shared cases; 65536 real DTE locations; read-only whitelisted maps; no writes/CF8/DMA/controller operations\n", cases);
    return 0;
}
'''


def checked(command, **kwargs):
    subprocess.run(command, check=True, timeout=180, **kwargs)


def real_link(root):
    """Optional real EWOK_LIBC link; missing archives are not replaced with native stubs."""
    cc = shlex.split(os.environ.get("CROSS_CC", "x86_64-elf-gcc"))
    ld = shlex.split(os.environ.get("CROSS_LD", "x86_64-elf-ld"))
    archives = [SDK / "lib" / name for name in
                ("libewoksys.a", "libc.a", "libgloss.a", "libopenlibm.a")]
    missing = [tool[0] for tool in (cc, ld) if not shutil.which(tool[0])]
    missing += [str(path) for path in archives if not path.is_file()]
    if missing:
        print("BLOCKED: real EWOK_LIBC static link dependencies: " + ", ".join(missing), flush=True)
        return False
    libgcc = subprocess.check_output(cc + ["-print-libgcc-file-name"], text=True).strip()
    if not Path(libgcc).is_file():
        print("BLOCKED: real libgcc archive: " + libgcc, flush=True)
        return False
    flags = ["-std=c99", "-m64", "-O2", "-ffreestanding", "-fPIC", "-mno-red-zone",
             "-D__ewokos__=1", "-Wall", "-Wextra", "-Werror"]
    for include in (BOARD / "include", SDK / "include"):
        flags += ["-I", str(include)]
    objects = []
    for source in SOURCES:
        obj = root / (source.stem + "-ewok.o")
        checked(cc + flags + ["-c", str(source), "-o", str(obj)])
        objects.append(str(obj))
    checked(ld + ["-Ttext=100"] + objects + ["-o", str(root / "iommuinfo.elf"),
            "-L", str(SDK / "lib"), "--start-group", "-lewoksys", "-lc", "-lgloss",
            "-lopenlibm", "--end-group", libgcc])
    print("PASS: real EWOK_LIBC static link (ELF not executed)", flush=True)
    return True


def run():
    missing = [str(path) for path in SOURCES + HEADERS if not path.is_file()]
    if not missing:
        for symbol in ("X86_PLATFORM_IOMMU_SNAPSHOT", "X86_PLATFORM_PHYS_RAM_CHECK"):
            if symbol not in HEADERS[-1].read_text():
                missing.append(str(HEADERS[-1]) + ": " + symbol)
    if missing:
        print("BLOCKED: shared production dependencies not yet available: " + ", ".join(missing))
        print("No weak stubs, replacement algorithms/ABI, QEMU, or hardware tests used.")
        return 1
    makefile = (CLI.parent / "Makefile").read_text()
    assert "-lbsp" not in makefile and "$(EWOK_LIBC)" in makefile
    assert makefile.index("-I ../../../include") < makefile.index("-I $(BUILD_DIR)/include")
    for source in SOURCES[1:]:
        assert source.name in makefile
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    warnings = ["-Wall", "-Wextra", "-Werror"]
    env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1:detect_leaks=1",
               UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
    native_compiler = clang
    runner = []
    temporary_parent = None
    if sys.platform == "darwin":
        if shutil.which("orb") is None:
            print("BLOCKED: Orb cc is required for low-VA host fixtures on macOS; no security/PAGEZERO changes.")
            return 1
        native_compiler = ["orb", "cc"]
        runner = ["orb", "env", "ASAN_OPTIONS=" + env["ASAN_OPTIONS"],
                  "UBSAN_OPTIONS=" + env["UBSAN_OPTIONS"]]
        temporary_parent = str(REPO)
    with tempfile.TemporaryDirectory(prefix=".tmp-iommuinfo-host-", dir=temporary_parent) as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            cross = clang + ["--target=x86_64-none-elf", "-std=c99", opt, "-ffreestanding",
                             "-fno-builtin", "-fno-stack-protector", "-nostdinc", "-mno-red-zone"] + warnings
            cross += ["-isystem", str(resource / "include")]
            for include in (BOARD / "include", LIBC, EWOKSYS, KERNEL, ARCH):
                cross += ["-I", str(include)]
            for source in SOURCES:
                checked(cross + ["-c", str(source), "-o", str(root / (source.stem + "-x86" + opt + ".o"))])
            print("PASS: full CLI/shared sources x86_64 freestanding, real headers " + opt, flush=True)
            native = native_compiler + ["-std=c99", opt, "-g", "-fno-builtin", "-D_DEFAULT_SOURCE",
                     "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-fno-sanitize-recover=all"] + warnings
            for include in (BOARD / "include", EWOKSYS, KERNEL, ARCH):
                native += ["-I", str(include)]
            objects = []
            for source in SOURCES:
                obj = root / (source.stem + "-native" + opt + ".o")
                renames = ["-Dmain=iommuinfo_main"] if source == CLI else []
                checked(native + renames + ["-c", str(source), "-o", str(obj)])
                objects.append(str(obj))
            binary = root / ("test" + opt)
            checked(native + [str(harness)] + objects + ["-o", str(binary)])
            print("Run full CLI/shared native ASan/UBSan " + opt, flush=True)
            checked(runner + [str(binary)], env=env)
        linked = real_link(root)
    print("Host checks passed; real EWOK_LIBC link " + ("passed" if linked else "NOT verified") +
          "; kernel integration, QEMU, and hardware acceptance NOT performed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
