#!/usr/bin/env python3
"""Exercise the real ACPI parser/header, without kernel or firmware integration."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[5]
BOARD = REPO / "hardwares/amd/strix.halo"
PRODUCTION = BOARD / "kernel/bsp/acpi_parse.c"
INCLUDE = BOARD / "include"

HARNESS = r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sanitizer/asan_interface.h>
#include <x86_acpi.h>
#include <x86_acpi.h>

_Static_assert(X86_PCI_ECAM_MAX_REGIONS == 32, "region limit");
_Static_assert(sizeof(x86_pci_ecam_region_t) == 16, "region ABI");
_Static_assert(sizeof(x86_pci_ecam_info_t) == 520, "info ABI");
_Static_assert(offsetof(x86_pci_ecam_region_t, reserved) == 12, "region layout");
_Static_assert(offsetof(x86_pci_ecam_info_t, regions) == 8, "info layout");

#define RSDP UINT64_C(0x1003)
#define XSDT UINT64_C(0x100002005)
#define RSDT UINT64_C(0x20003)
#define HIGH_LEAF UINT64_C(0x200003007)
#define LOW_LEAF UINT64_C(0x40005)
#define OTHER_LEAF UINT64_C(0x50007)
#define WINDOW_SIZE 65537u

enum { MAP_RSDP, MAP_XSDT, MAP_RSDT, MAP_HIGH, MAP_LOW, MAP_OTHER };
struct mapping { uint64_t address; const uint8_t *data; uint32_t length; };
struct memory {
    struct mapping maps[6];
    uint8_t *window;
    uint64_t deny_address;
    uint32_t deny_length;
    unsigned int reads;
};
struct fixture {
    struct memory memory;
    uint8_t rsdp[4096], xsdt[52], rsdt[40], high[60], low[60], other[36];
};
static unsigned int checks;

static void put16(uint8_t *p, uint16_t value) {
    for (unsigned int i = 0; i < 2; ++i) p[i] = (uint8_t)(value >> (8 * i));
}
static void put32(uint8_t *p, uint32_t value) {
    for (unsigned int i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8 * i));
}
static void put64(uint8_t *p, uint64_t value) {
    for (unsigned int i = 0; i < 8; ++i) p[i] = (uint8_t)(value >> (8 * i));
}
static void checksum(uint8_t *p, uint32_t length, uint32_t index) {
    uint8_t sum = 0;
    p[index] = 0;
    for (uint32_t i = 0; i < length; ++i) sum = (uint8_t)(sum + p[i]);
    p[index] = (uint8_t)(0u - sum);
}
static void table(uint8_t *p, const char *signature, uint32_t length) {
    memset(p, 0, length);
    memcpy(p, signature, 4);
    put32(p + 4, length);
    p[8] = 1;
    checksum(p, length, 9);
}
static uint32_t mcfg(uint8_t *p, const x86_pci_ecam_region_t *regions,
                     uint32_t count) {
    uint32_t length = 44 + count * 16;
    table(p, "MCFG", length);
    for (uint32_t i = 0; i < count; ++i) {
        uint8_t *entry = p + 44 + i * 16;
        put64(entry, regions[i].base);
        put16(entry + 8, regions[i].segment);
        entry[10] = regions[i].start_bus;
        entry[11] = regions[i].end_bus;
        put32(entry + 12, regions[i].reserved);
    }
    checksum(p, length, 9);
    return length;
}

/* Every call invalidates the previous view, including unsuccessful calls.
 * The returned view is unaligned; ASan poisons bytes outside the request. */
static const uint8_t *read_memory(void *ctx, uint64_t address, uint32_t length) {
    struct memory *m = ctx;
    ++m->reads;
    assert(length && length < WINDOW_SIZE && address <= UINT64_MAX - length);
    __asan_unpoison_memory_region(m->window, WINDOW_SIZE);
    memset(m->window, 0xa5, WINDOW_SIZE);
    if (address != m->deny_address || length != m->deny_length) {
        for (unsigned int i = 0; i < 6; ++i) {
            const struct mapping *map = &m->maps[i];
            if (address < map->address) continue;
            uint64_t offset = address - map->address;
            if (offset > map->length || length > map->length - offset) continue;
            memcpy(m->window + 1, map->data + (size_t)offset, length);
            __asan_poison_memory_region(m->window, 1);
            __asan_poison_memory_region(m->window + 1 + length,
                                        WINDOW_SIZE - 1 - length);
            return m->window + 1;
        }
    }
    __asan_poison_memory_region(m->window, WINDOW_SIZE);
    return NULL;
}
static void rsdp_checksums(struct fixture *f, uint32_t length) {
    checksum(f->rsdp, 20, 8);
    if (f->rsdp[15] >= 2) checksum(f->rsdp, length, 32);
}
static void make_rsdp(struct fixture *f, uint8_t revision, uint32_t length,
                      uint64_t xsdt, uint32_t rsdt) {
    memset(f->rsdp, 0, sizeof(f->rsdp));
    memcpy(f->rsdp, "RSD PTR ", 8);
    f->rsdp[15] = revision;
    put32(f->rsdp + 16, rsdt);
    if (revision >= 2) {
        put32(f->rsdp + 20, length);
        put64(f->rsdp + 24, xsdt);
    }
    rsdp_checksums(f, length);
    f->memory.maps[MAP_RSDP].length = length;
}
static void reset_fixture(struct fixture *f) {
    struct memory *m = &f->memory;
    m->reads = 0;
    m->deny_address = 0;
    m->deny_length = 0;
    m->maps[MAP_RSDP] = (struct mapping){RSDP, f->rsdp, 36};
    m->maps[MAP_XSDT] = (struct mapping){XSDT, f->xsdt, 52};
    m->maps[MAP_RSDT] = (struct mapping){RSDT, f->rsdt, 40};
    m->maps[MAP_HIGH] = (struct mapping){HIGH_LEAF, f->high, 60};
    m->maps[MAP_LOW] = (struct mapping){LOW_LEAF, f->low, 60};
    m->maps[MAP_OTHER] = (struct mapping){OTHER_LEAF, f->other, 36};
    table(f->xsdt, "XSDT", 52);
    put64(f->xsdt + 36, OTHER_LEAF);
    put64(f->xsdt + 44, HIGH_LEAF);
    checksum(f->xsdt, 52, 9);
    table(f->rsdt, "RSDT", 40);
    put32(f->rsdt + 36, (uint32_t)LOW_LEAF);
    checksum(f->rsdt, 40, 9);
    x86_pci_ecam_region_t region = {UINT64_C(0x400000000), 7, 64, 127, 0};
    mcfg(f->high, &region, 1);
    mcfg(f->low, &region, 1);
    table(f->other, "FACP", 36);
    make_rsdp(f, 2, 36, XSDT, (uint32_t)RSDT);
}
static void init_fixture(struct fixture *f) {
    memset(f, 0, sizeof(*f));
    f->memory.window = malloc(WINDOW_SIZE);
    assert(f->memory.window);
    reset_fixture(f);
}
static void free_fixture(struct fixture *f) {
    __asan_unpoison_memory_region(f->memory.window, WINDOW_SIZE);
    free(f->memory.window);
}
static void no_rsdt(struct fixture *f) {
    put32(f->rsdp + 16, 0);
    rsdp_checksums(f, f->memory.maps[MAP_RSDP].length);
}
static void find_expect(struct fixture *f, int result, uint64_t address,
                         uint32_t length) {
    uint64_t actual_address = UINT64_MAX;
    uint32_t actual_length = UINT32_MAX;
    int actual_result = x86_acpi_find_table(read_memory, &f->memory, RSDP, "MCFG",
                                            &actual_address, &actual_length);
    if (actual_result != result || actual_address != address || actual_length != length)
        fprintf(stderr, "find case %u: got %d/%llx/%u, expected %d/%llx/%u\n",
                checks + 1, actual_result, (unsigned long long)actual_address,
                actual_length, result, (unsigned long long)address, length);
    assert(actual_result == result);
    assert(actual_address == address && actual_length == length);
    ++checks;
}

static void test_rsdp_and_fallback(void) {
    struct fixture f;
    init_fixture(&f);
    find_expect(&f, 0, HIGH_LEAF, 60); /* XSDT preference, >4GB, reused window */
    for (uint8_t revision = 0; revision < 2; ++revision) {
        reset_fixture(&f);
        make_rsdp(&f, revision, 20, 0, (uint32_t)RSDT);
        find_expect(&f, 0, LOW_LEAF, 60); /* only a 20-byte mapped RSDP */
    }
    const uint32_t extended[] = {36, 64, 4096};
    for (unsigned int i = 0; i < sizeof(extended) / sizeof(extended[0]); ++i) {
        reset_fixture(&f);
        make_rsdp(&f, 3, extended[i], XSDT, (uint32_t)RSDT);
        find_expect(&f, 0, HIGH_LEAF, 60);
        f.rsdp[extended[i] - 1] ^= 1;
        find_expect(&f, -1, 0, 0); /* full, not merely 36-byte checksum */
    }
    reset_fixture(&f);
    make_rsdp(&f, 2, 36, 0, (uint32_t)RSDT);
    find_expect(&f, 0, LOW_LEAF, 60);
    reset_fixture(&f);
    memcpy(f.high, "FACP", 4);
    checksum(f.high, 60, 9);
    find_expect(&f, 0, LOW_LEAF, 60); /* valid XSDT without target */
    memcpy(f.low, "FACP", 4);
    checksum(f.low, 60, 9);
    find_expect(&f, -2, 0, 0);
    reset_fixture(&f);
    f.xsdt[0] = 'B';
    checksum(f.xsdt, 52, 9);
    find_expect(&f, 0, LOW_LEAF, 60); /* malformed XSDT, valid fallback */
    no_rsdt(&f);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    f.xsdt[51] ^= 1;
    find_expect(&f, 0, LOW_LEAF, 60); /* bad root checksum allows fallback */
    reset_fixture(&f);
    f.memory.maps[MAP_XSDT].length = 35;
    find_expect(&f, 0, LOW_LEAF, 60); /* unreadable root allows fallback */
    reset_fixture(&f);
    f.high[59] ^= 1;
    find_expect(&f, 0, LOW_LEAF, 60); /* bad target cannot succeed in XSDT */
    no_rsdt(&f);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    f.other[35] ^= 1;
    find_expect(&f, 0, HIGH_LEAF, 60); /* skip bad unrelated leaf */
    reset_fixture(&f);
    make_rsdp(&f, 2, 36, 0, 0);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    f.xsdt[51] ^= 1;
    table(f.rsdt, "RSDT", 36);
    find_expect(&f, -1, 0, 0); /* malformed must not become not-found */
    reset_fixture(&f);
    make_rsdp(&f, 0, 20, 0, (uint32_t)RSDT);
    table(f.rsdt, "RSDT", 36);
    find_expect(&f, -2, 0, 0);
    free_fixture(&f);
}

static void test_malformed_and_bounds(void) {
    struct fixture f;
    init_fixture(&f);
    f.rsdp[0] ^= 1;
    rsdp_checksums(&f, 36);
    find_expect(&f, -1, 0, 0); /* signature independent of checksum */
    reset_fixture(&f);
    f.rsdp[9] ^= 1;
    checksum(f.rsdp, 36, 32); /* extended checksum alone is not enough */
    find_expect(&f, -1, 0, 0);
    const uint32_t bad_rsdp[] = {0, 20, 35, 4097, UINT32_MAX};
    for (unsigned int i = 0; i < sizeof(bad_rsdp) / sizeof(bad_rsdp[0]); ++i) {
        reset_fixture(&f);
        put32(f.rsdp + 20, bad_rsdp[i]);
        find_expect(&f, -1, 0, 0);
    }
    const uint32_t short_rsdp[] = {19, 20, 35};
    for (unsigned int i = 0; i < sizeof(short_rsdp) / sizeof(short_rsdp[0]); ++i) {
        reset_fixture(&f);
        f.memory.maps[MAP_RSDP].length = short_rsdp[i];
        find_expect(&f, -1, 0, 0);
    }
    reset_fixture(&f);
    make_rsdp(&f, 2, 64, XSDT, 0);
    f.memory.maps[MAP_RSDP].length = 63;
    find_expect(&f, -1, 0, 0);

    const uint32_t bad_table[] = {0, 35, 65537, UINT32_MAX};
    for (unsigned int i = 0; i < sizeof(bad_table) / sizeof(bad_table[0]); ++i) {
        reset_fixture(&f);
        no_rsdt(&f);
        put32(f.xsdt + 4, bad_table[i]);
        find_expect(&f, -1, 0, 0);
        reset_fixture(&f);
        no_rsdt(&f);
        put32(f.high + 4, bad_table[i]);
        find_expect(&f, -1, 0, 0);
    }
    reset_fixture(&f);
    no_rsdt(&f);
    table(f.xsdt, "XSDT", 51); /* entry width must divide payload */
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    make_rsdp(&f, 0, 20, 0, (uint32_t)RSDT);
    table(f.rsdt, "RSDT", 39);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    make_rsdp(&f, 0, 20, 0, (uint32_t)RSDT);
    memcpy(f.rsdt, "XSDT", 4);
    checksum(f.rsdt, 40, 9);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    make_rsdp(&f, 0, 20, 0, (uint32_t)RSDT);
    f.rsdt[39] ^= 1;
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    f.xsdt[51] ^= 1;
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    f.memory.maps[MAP_XSDT].length = 35;
    find_expect(&f, -1, 0, 0);
    f.memory.maps[MAP_XSDT].length = 51;
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    f.memory.maps[MAP_HIGH].length = 59;
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    f.memory.deny_address = XSDT + 44;
    f.memory.deny_length = 8;
    find_expect(&f, -1, 0, 0); /* entry view itself can be unreadable */
    reset_fixture(&f);
    no_rsdt(&f);
    put64(f.xsdt + 44, 0);
    checksum(f.xsdt, 52, 9);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    put64(f.xsdt + 44, UINT64_MAX - 35);
    checksum(f.xsdt, 52, 9);
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    f.memory.maps[MAP_HIGH].address = UINT64_MAX - 40;
    put64(f.xsdt + 44, UINT64_MAX - 40);
    checksum(f.xsdt, 52, 9);
    find_expect(&f, -1, 0, 0); /* header fits, full leaf would overflow */
    reset_fixture(&f);
    make_rsdp(&f, 2, 36, UINT64_MAX - 40, 0);
    f.memory.maps[MAP_XSDT].address = UINT64_MAX - 40;
    find_expect(&f, -1, 0, 0); /* full root would overflow */
    reset_fixture(&f);
    make_rsdp(&f, 2, 36, UINT64_C(0xdead000000), 0);
    find_expect(&f, -1, 0, 0); /* no direct unmapped dereference */
    reset_fixture(&f);
    no_rsdt(&f);
    table(f.xsdt, "XSDT", 36);
    find_expect(&f, -2, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    table(f.high, "MCFG", 36);
    find_expect(&f, 0, HIGH_LEAF, 36); /* minimum SDT, not MCFG parsing */

    uint64_t address = 123;
    uint32_t length = 456;
    assert(x86_acpi_find_table(read_memory, &f.memory, UINT64_MAX - 19,
                               "MCFG", &address, &length) == -1);
    assert(address == 0 && length == 0);
    address = 123;
    length = 456;
    assert(x86_acpi_find_table(read_memory, &f.memory, 0, "MCFG", &address, &length) == -1);
    assert(address == 0 && length == 0);
    address = 123;
    assert(x86_acpi_find_table(NULL, NULL, RSDP, "MCFG", &address, &length) == -1);
    assert(address == 0 && length == 0);
    address = 123;
    assert(x86_acpi_find_table(read_memory, &f.memory, RSDP, NULL,
                               &address, &length) == -1);
    assert(address == 0 && length == 0);
    length = 456;
    assert(x86_acpi_find_table(read_memory, &f.memory, RSDP, "MCFG",
                               NULL, &length) == -1 && length == 0);
    address = 123;
    assert(x86_acpi_find_table(read_memory, &f.memory, RSDP, "MCFG",
                               &address, NULL) == -1 && address == 0);
    find_expect(&f, 0, HIGH_LEAF, 36); /* no state retained across failures */
    free_fixture(&f);
}

static void test_table_size_limits(void) {
    struct fixture f;
    init_fixture(&f);
    uint8_t *allocation = malloc(65537);
    assert(allocation);
    uint8_t *large = allocation + 1;
    no_rsdt(&f);
    table(large, "MCFG", 65536);
    f.memory.maps[MAP_HIGH] = (struct mapping){HIGH_LEAF, large, 65536};
    find_expect(&f, 0, HIGH_LEAF, 65536);
    large[65535] ^= 1;
    find_expect(&f, -1, 0, 0);
    reset_fixture(&f);
    no_rsdt(&f);
    table(large, "XSDT", 65532); /* largest 8-byte-divisible XSDT */
    for (uint32_t i = 36; i < 65532; i += 8) put64(large + i, HIGH_LEAF);
    checksum(large, 65532, 9);
    f.memory.maps[MAP_XSDT] = (struct mapping){XSDT, large, 65532};
    find_expect(&f, 0, HIGH_LEAF, 60);
    reset_fixture(&f);
    make_rsdp(&f, 0, 20, 0, (uint32_t)RSDT);
    table(large, "RSDT", 65536);
    for (uint32_t i = 36; i < 65536; i += 4) put32(large + i, (uint32_t)LOW_LEAF);
    checksum(large, 65536, 9);
    f.memory.maps[MAP_RSDT] = (struct mapping){RSDT, large, 65536};
    find_expect(&f, 0, LOW_LEAF, 60);
    free(allocation);
    free_fixture(&f);
}

static void mcfg_expect(const uint8_t *data, uint32_t length, int result,
                         const x86_pci_ecam_region_t *regions, uint32_t count) {
    x86_pci_ecam_info_t info, before, expected;
    memset(&info, 0xa5, sizeof(info));
    memcpy(&before, &info, sizeof(info));
    assert(x86_acpi_parse_mcfg(data, length, &info) == result);
    if (result == 0) {
        memset(&expected, 0, sizeof(expected));
        expected.count = count;
        memcpy(expected.regions, regions, count * sizeof(*regions));
        assert(memcmp(&info, &expected, sizeof(info)) == 0);
    } else {
        assert(memcmp(&info, &before, sizeof(info)) == 0);
    }
    ++checks;
}
static void test_mcfg(void) {
    uint8_t storage[44 + 33 * 16 + 1];
    uint8_t *p = storage + 1; /* intentionally unaligned */
    x86_pci_ecam_region_t regions[33] = {{UINT64_C(0x12340000000), 7, 64, 127, 0}};
    uint32_t length = mcfg(p, regions, 1);
    mcfg_expect(p, length, 0, regions, 1);
    const uint32_t short_lengths[] = {0, 35, 43, 44, 59, 61, 65537, UINT32_MAX};
    for (unsigned int i = 0; i < sizeof(short_lengths) / sizeof(short_lengths[0]); ++i)
        mcfg_expect(p, short_lengths[i], -1, NULL, 0);
    mcfg_expect(NULL, length, -1, NULL, 0);
    assert(x86_acpi_parse_mcfg(p, length, NULL) == -1);
    p[0] = 'B';
    checksum(p, length, 9);
    mcfg_expect(p, length, -1, NULL, 0);
    length = mcfg(p, regions, 1);
    p[length - 1] ^= 1;
    mcfg_expect(p, length, -1, NULL, 0);
    for (uint32_t i = 36; i < 44; ++i) {
        length = mcfg(p, regions, 1);
        p[i] = 1;
        checksum(p, length, 9);
        mcfg_expect(p, length, -1, NULL, 0);
    }
    length = mcfg(p, regions, 0);
    mcfg_expect(p, length, -1, NULL, 0);
    for (uint32_t i = 0; i < 33; ++i)
        regions[i] = (x86_pci_ecam_region_t){UINT64_C(0x400000000),
                                          (uint16_t)i, (uint8_t)i, (uint8_t)i, 0};
    length = mcfg(p, regions, 32);
    mcfg_expect(p, length, 0, regions, 32);
    length = mcfg(p, regions, 33);
    mcfg_expect(p, length, -1, NULL, 0);
    const x86_pci_ecam_region_t invalid[] = {
        {0, 7, 0, 0, 0}, {UINT64_C(0x400000001), 7, 0, 0, 0},
        {UINT64_C(0x400000000), 7, 2, 1, 0},
        {UINT64_C(0x400000000), 7, 0, 0, 1},
        {UINT64_C(0xfffffffffff00000), 7, 0, 0, 0},
        {UINT64_C(0xfffffffff0000000), 7, 0, 255, 0}
    };
    regions[0] = (x86_pci_ecam_region_t){UINT64_C(0x400000000), 7, 0, 0, 0};
    for (unsigned int i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        regions[1] = invalid[i]; /* failure after first record was validated */
        length = mcfg(p, regions, 2);
        mcfg_expect(p, length, -1, NULL, 0);
    }
    regions[0] = (x86_pci_ecam_region_t){UINT64_C(0xffffffffeff00000),
                                      UINT16_MAX, 128, 255, 0};
    length = mcfg(p, regions, 1);
    mcfg_expect(p, length, 0, regions, 1);

    regions[0] = (x86_pci_ecam_region_t){UINT64_C(0x400000000), 7, 1, 2, 0};
    /* Same-segment bus overlap with disjoint physical ranges; physical overlap
     * across segments; different bases aliasing; adjacent/disjoint same base. */
    const struct { x86_pci_ecam_region_t second; int result; } pairs[] = {
        {{UINT64_C(0x500000000), 7, 2, 3, 0}, -1},
        {{UINT64_C(0x400000000), 8, 1, 2, 0}, -1},
        {{UINT64_C(0x400100000), 8, 0, 0, 0}, -1},
        {{UINT64_C(0x3fff00000), 7, 3, 3, 0}, -1},
        {{UINT64_C(0x400000000), 7, 3, 3, 0}, 0},
        {{UINT64_C(0x400000000), 8, 0, 0, 0}, 0},
        {{UINT64_C(0x400300000), 8, 0, 0, 0}, 0}
    };
    for (unsigned int i = 0; i < sizeof(pairs) / sizeof(pairs[0]); ++i) {
        regions[1] = pairs[i].second;
        length = mcfg(p, regions, 2);
        mcfg_expect(p, length, pairs[i].result, regions, 2);
    }
    regions[1] = (x86_pci_ecam_region_t){UINT64_C(0x500000000), 9, 0, 0, 0};
    regions[2] = regions[0]; /* non-neighbor overlap, still transactional */
    length = mcfg(p, regions, 3);
    mcfg_expect(p, length, -1, NULL, 0);
    length = mcfg(p, regions, 1);
    put32(p + 4, length - 1);
    checksum(p, length, 9);
    mcfg_expect(p, length, -1, NULL, 0);
    put32(p + 4, length + 1);
    checksum(p, length, 9);
    mcfg_expect(p, length, -1, NULL, 0);
    table(p, "MCFG", 61); /* correct checksum/length but fractional record */
    mcfg_expect(p, 61, -1, NULL, 0);
}

static void address_expect(const x86_pci_ecam_region_t *region, uint16_t segment,
                            uint8_t bus, uint8_t dev, uint8_t fn, uint32_t offset,
                            int result, uint64_t expected) {
    uint64_t address = UINT64_MAX;
    assert(x86_pci_ecam_address(region, segment, bus, dev, fn, offset, &address) == result);
    assert(address == expected);
    ++checks;
}
static void test_addresses(void) {
    x86_pci_ecam_region_t r = {UINT64_C(0x400000000), 7, 64, 127, 0};
    address_expect(&r, 7, 64, 0, 0, 0, 0, UINT64_C(0x404000000));
    address_expect(&r, 7, 127, 31, 7, 0xffc, 0, UINT64_C(0x407fffffc));
    address_expect(&r, 8, 64, 0, 0, 0, -1, 0);
    address_expect(&r, 7, 63, 0, 0, 0, -1, 0);
    address_expect(&r, 7, 128, 0, 0, 0, -1, 0);
    address_expect(&r, 7, 64, 32, 0, 0, -1, 0);
    address_expect(&r, 7, 64, 0, 8, 0, -1, 0);
    const uint32_t offsets[] = {1, 2, 0xffe, 0xfff, 0x1000, UINT32_MAX};
    for (unsigned int i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i)
        address_expect(&r, 7, 64, 0, 0, offsets[i], -1, 0);
    address_expect(NULL, 7, 64, 0, 0, 0, -1, 0);
    assert(x86_pci_ecam_address(&r, 7, 64, 0, 0, 0, NULL) == -1);
    r = (x86_pci_ecam_region_t){UINT64_C(0xffffffffeff00000), UINT16_MAX, 128, 255, 0};
    address_expect(&r, UINT16_MAX, 255, 31, 7, 0xffc, 0, UINT64_C(0xffffffffffeffffc));
    r = (x86_pci_ecam_region_t){UINT64_C(0x400000000), 0, 0, 255, 0};
    address_expect(&r, 0, 255, 31, 7, 0xffc, 0, UINT64_C(0x40ffffffc));
    r.base = 0;
    address_expect(&r, 0, 0, 0, 0, 0, -1, 0);
    r.base = UINT64_C(0x400000001);
    address_expect(&r, 0, 0, 0, 0, 0, -1, 0);
    r.base = UINT64_C(0xfffffffff0000000);
    address_expect(&r, 0, 0, 0, 0, 0, -1, 0); /* whole region must fit */
    r.base = UINT64_C(0x400000000);
    r.start_bus = 2;
    r.end_bus = 1;
    address_expect(&r, 0, 2, 0, 0, 0, -1, 0);
    r.start_bus = 0;
    r.end_bus = 255;
    r.reserved = 1;
    address_expect(&r, 0, 0, 0, 0, 0, -1, 0);
    r.reserved = 0;
    uint64_t address = 0;
    assert(x86_pci_ecam_address(&r, 0, 0, 0, 0, 0, &address) == 0 && address == r.base);
    assert(x86_pci_ecam_address(&r, 1, 0, 0, 0, 0, &address) == -1 && address == 0);
}
int main(void) {
    test_rsdp_and_fallback();
    test_malformed_and_bounds();
    test_table_size_limits();
    test_mcfg();
    test_addresses();
    printf("PASS: %u checked ACPI/MCFG/ECAM cases; reused unaligned reader views\n", checks);
    return 0;
}
'''

HEADER_CHECK = r'''
#include <x86_acpi.h>
#include <x86_acpi.h>
#include <stddef.h>
_Static_assert(sizeof(x86_pci_ecam_region_t) == 16, "region ABI");
_Static_assert(sizeof(x86_pci_ecam_info_t) == 520, "info ABI");
_Static_assert(offsetof(x86_pci_ecam_region_t, reserved) == 12, "region layout");
_Static_assert(offsetof(x86_pci_ecam_info_t, regions) == 8, "info layout");
int (*const find_api)(x86_acpi_read_fn, void *, uint64_t, const char *,
                     uint64_t *, uint32_t *) = x86_acpi_find_table;
int (*const parse_api)(const uint8_t *, uint32_t, x86_pci_ecam_info_t *) = x86_acpi_parse_mcfg;
int (*const address_api)(const x86_pci_ecam_region_t *, uint16_t, uint8_t,
                        uint8_t, uint8_t, uint32_t, uint64_t *) = x86_pci_ecam_address;
'''


def main():
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    common = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic",
              "-I", str(INCLUDE)]
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = env.get("ASAN_OPTIONS", "") + ":abort_on_error=1"
    env["UBSAN_OPTIONS"] = env.get("UBSAN_OPTIONS", "") + ":halt_on_error=1:print_stacktrace=1"
    with tempfile.TemporaryDirectory(prefix="ewokos-acpi-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        header_check = root / "header_check.c"
        harness.write_text(HARNESS)
        header_check.write_text(HEADER_CHECK)
        for optimization in ("-O0", "-O2"):
            binary = root / ("test" + optimization[1:])
            subprocess.run(cc + common + [optimization, "-g", "-fno-omit-frame-pointer",
                           "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                           str(PRODUCTION), str(harness), "-o", str(binary)],
                           check=True, timeout=60)
            print(f"Host {optimization}: ASan + UBSan", flush=True)
            subprocess.run([str(binary)], check=True, env=env, timeout=30)
            for target in ("x86_64-none-elf", "aarch64-none-elf"):
                for source in (PRODUCTION, header_check):
                    output = root / f"{target}-{optimization[1:]}-{source.stem}.o"
                    subprocess.run(clang + common + ["-target", target, optimization,
                                   "-ffreestanding", "-fno-builtin", "-Wconversion",
                                   "-Wshadow", "-Wstrict-prototypes", "-c", str(source),
                                   "-o", str(output)], check=True, timeout=60)
                print(f"PASS: {target} {optimization}, freestanding production + real header", flush=True)
    print("Host validation only; no kernel/QEMU/hardware execution.")


if __name__ == "__main__":
    main()
