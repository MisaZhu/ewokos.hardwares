#!/usr/bin/env python3
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
INCLUDE = BOARD / "include"
SOURCES = tuple(BOARD / "kernel/bsp" / name for name in
                ("iommu_probe.c", "acpi_tables.c", "acpi_parse.c"))

HARNESS = r'''
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <x86_iommu.h>
#include <x86_acpi_tables.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #x); abort(); } } while (0)
#define BASE UINT64_C(0xfed80000)
#define EFR UINT64_C(0x0123456789abcdef)
#define EFR2 UINT64_C(0x1020304050607080)
#define ROOT UINT64_C(0x000ffffffffff000)
#define IRQ_ROOT UINT64_C(0x000fffffffffffc0)

static const uint64_t offsets[9] = {0x18, 0, 8, 0x10, 0x2020, 0x30, 0x1a0, 0x18, 0};
typedef struct {
    uint32_t pci[5], pci_count, mmio_count, fail_pci, fail_mmio, cap;
    uint64_t mmio[9], base;
    uint16_t segment, devid, seen_segment[32], seen_devid[32];
    int flexible, callback_result;
} fixture_t;

static void fixture(fixture_t *f) {
    memset(f, 0, sizeof(*f));
    f->segment = 0x1234; f->devid = 0x5678; f->cap = 0x40; f->base = BASE;
    f->pci[0] = 0x14511022; f->pci[1] = 0x0806007f; f->pci[2] = 0x1234000f;
    f->pci[3] = (uint32_t)BASE; f->pci[4] = 0;
    f->mmio[0] = UINT64_C(0x8091000000000001);
    f->mmio[1] = UINT64_C(0x123450001);
    f->mmio[2] = UINT64_C(0x234560009); f->mmio[3] = UINT64_C(0x34567000a);
    f->mmio[4] = UINT64_C(0xfedcba9876543210); f->mmio[5] = EFR; f->mmio[6] = EFR2;
    f->mmio[7] = f->mmio[0]; f->mmio[8] = f->mmio[1]; f->callback_result = -1;
}
static int pci32(void *context, uint16_t segment, uint16_t devid,
                 uint32_t offset, uint32_t *value) {
    fixture_t *f = context;
    unsigned i = f->pci_count % 5u, unit = f->pci_count / 5u;
    uint32_t expected[5] = {0, 8, f->cap, f->cap + 4u, f->cap + 8u};
    CHECK(value != NULL && unit < 32 && offset == expected[i] && offset <= 0xffc);
    if (!f->flexible) CHECK(segment == f->segment && devid == f->devid);
    if (i == 0) { f->seen_segment[unit] = segment; f->seen_devid[unit] = devid; }
    CHECK(segment == f->seen_segment[unit] && devid == f->seen_devid[unit]);
    ++f->pci_count;
    if (f->pci_count == f->fail_pci) { *value = UINT32_MAX; return f->callback_result; }
    *value = f->pci[i]; return 0;
}
static int mmio64(void *context, uint64_t address, uint64_t *value) {
    fixture_t *f = context;
    unsigned i = f->mmio_count % 9u;
    CHECK(value != NULL && address == f->base + offsets[i]);
    CHECK(address >= f->base && address <= f->base + 0x4000 - 8);
    CHECK(f->pci_count == 5u * (f->mmio_count / 9u + 1u));
    ++f->mmio_count;
    if (f->mmio_count == f->fail_mmio) { *value = UINT64_MAX; return f->callback_result; }
    *value = f->mmio[i]; return 0;
}
static const x86_iommu_reader_t reader = {pci32, mmio64};
static x86_iommu_state_t description(uint8_t type) {
    x86_iommu_state_t d;
    memset(&d, 0, sizeof(d));
    d.segment = 0x1234; d.devid = 0x5678; d.capability_offset = 0x40;
    d.ivhd_type = type; d.base = BASE;
    if (type != 0x10) { d.table_efr = EFR; d.table_efr2 = EFR2; }
    return d;
}
static void zeros(const void *data, size_t length) {
    const uint8_t *p = data;
    for (size_t i = 0; i < length; ++i) CHECK(p[i] == 0);
}
static void put16(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
}
static void put32(uint8_t *p, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8u * i));
}
static void put64(uint8_t *p, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(value >> (8u * i));
}
static void begin(uint8_t *p) {
    memset(p, 0, 4096); memcpy(p, "IVRS", 4); p[8] = 2;
}
static void finish(uint8_t *p, uint32_t length) {
    uint8_t sum = 0;
    put32(p + 4, length); p[9] = 0;
    for (uint32_t i = 0; i < length; ++i) sum = (uint8_t)(sum + p[i]);
    p[9] = (uint8_t)(0u - sum);
}
static uint32_t hd(uint8_t *p, uint32_t at, const x86_iommu_state_t *d,
                   const uint8_t *entries, uint32_t entry_bytes) {
    uint32_t header = d->ivhd_type == 0x10 ? 24u : 40u, length = header + entry_bytes;
    CHECK(at + length <= 4096 && length <= UINT16_MAX);
    uint8_t *b = p + at;
    b[0] = d->ivhd_type; b[1] = 0xa5; put16(b + 2, (uint16_t)length);
    put16(b + 4, d->devid); put16(b + 6, d->capability_offset);
    put64(b + 8, d->base); put16(b + 16, d->segment);
    if (header == 40) { put64(b + 24, d->table_efr); put64(b + 32, d->table_efr2); }
    if (entry_bytes) memcpy(b + header, entries, entry_bytes);
    return at + length;
}
static void snapshot_clean(const x86_iommu_snapshot_t *s) {
    CHECK(s->version == 1 && s->count <= 32 && s->reserved == 0);
    for (uint32_t i = 0; i < s->count; ++i) {
        CHECK(s->units[i].reserved0 == 0);
        zeros((const uint8_t *)&s->units[i] + 36, 4);
    }
    zeros(&s->units[s->count], (32u - s->count) * sizeof(s->units[0]));
}
static void sample_values(const x86_iommu_state_t *s, const fixture_t *f) {
    CHECK(s->segment == f->segment && s->devid == f->devid);
    CHECK(s->base == f->base && s->capability_offset == f->cap);
    CHECK(s->pci_identity == f->pci[0] && s->pci_class == f->pci[1]);
    CHECK(s->pci_cap == f->pci[2] && s->pci_base_low == f->pci[3] && s->pci_base_high == f->pci[4]);
    CHECK(s->control == f->mmio[0] && s->device_table == f->mmio[1]);
    CHECK(s->command_buffer == f->mmio[2] && s->event_buffer == f->mmio[3]);
    CHECK(s->status == f->mmio[4] && s->efr == f->mmio[5] && s->efr2 == f->mmio[6]);
    CHECK(s->reserved0 == 0); zeros((const uint8_t *)s + 36, 4);
}
static void capture_fail(const uint8_t *p, uint32_t length, fixture_t *f) {
    x86_iommu_snapshot_t s, before;
    memset(&s, 0xa5, sizeof(s)); memcpy(&before, &s, sizeof(s));
    CHECK(x86_iommu_capture(p, length, &reader, f, &s) == -1);
    CHECK(memcmp(&s, &before, sizeof(s)) == 0);
    CHECK(f->pci_count == 0 && f->mmio_count == 0);
}

static void test_sampling(void) {
    uint8_t p[4096];
    for (unsigned type_index = 0; type_index < 3; ++type_index) {
        const uint8_t types[3] = {0x10, 0x11, 0x40};
        for (unsigned lock = 0; lock < 2; ++lock) {
            fixture_t f; fixture(&f); f.pci[3] |= lock;
            x86_iommu_state_t d = description(types[type_index]), live;
            memset(&live, 0xa5, sizeof(live));
            CHECK(x86_iommu_sample_unit(&d, &reader, &f, &live) == 0);
            CHECK(f.pci_count == 5 && f.mmio_count == 9); sample_values(&live, &f);
            uint32_t flags = X86_IOMMU_PCI_VERIFIED | X86_IOMMU_MMIO_SAMPLED;
            if (d.ivhd_type != 0x10) flags |= X86_IOMMU_EFR_TABLE_PRESENT | X86_IOMMU_EFR_TABLE_MATCH;
            CHECK(live.flags == flags && live.error == 0);
            fixture(&f); f.pci[3] |= lock; begin(p);
            uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
            x86_iommu_snapshot_t s; memset(&s, 0xa5, sizeof(s));
            CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
            CHECK(s.count == 1 && s.flags == 0 && memcmp(&s.units[0], &live, sizeof(live)) == 0);
            snapshot_clean(&s);
        }
    }
    for (unsigned change = 0; change < 4; ++change) {
        fixture_t f; fixture(&f);
        if (change & 1u) f.mmio[7] ^= 1;
        if (change & 2u) f.mmio[8] ^= 0x1000;
        x86_iommu_state_t d = description(0x40), s;
        d.flags = UINT32_MAX; d.error = UINT32_MAX; d.reserved0 = 0xff;
        d.control = d.status = d.device_table = d.command_buffer = d.event_buffer = UINT64_MAX;
        d.pci_identity = d.pci_class = d.pci_cap = d.pci_base_low = d.pci_base_high = UINT32_MAX;
        CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == 0);
        CHECK(!!(s.flags & X86_IOMMU_UNSTABLE) == !!change && s.error == 0);
        CHECK(!(s.flags & X86_IOMMU_ALL_ONES)); sample_values(&s, &f);
        fixture(&f); if (change & 1u) f.mmio[7] ^= 1; if (change & 2u) f.mmio[8] ^= 0x1000;
        begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
        x86_iommu_snapshot_t early;
        CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
        CHECK(memcmp(&early.units[0], &s, sizeof(s)) == 0);
    }
    for (unsigned mismatch = 1; mismatch < 4; ++mismatch) {
        fixture_t f; fixture(&f); x86_iommu_state_t d = description(0x11), s;
        if (mismatch & 1u) d.table_efr ^= 1;
        if (mismatch & 2u) d.table_efr2 ^= 1;
        CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == 0);
        CHECK((s.flags & X86_IOMMU_EFR_TABLE_MISMATCH) && !(s.flags & X86_IOMMU_EFR_TABLE_MATCH));
        sample_values(&s, &f);
        fixture(&f); begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
        x86_iommu_snapshot_t early;
        CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
        CHECK(memcmp(&early.units[0], &s, sizeof(s)) == 0);
        CHECK(early.units[0].table_efr == d.table_efr && early.units[0].table_efr2 == d.table_efr2);
        fixture(&f);
        x86_iommu_state_t again;
        CHECK(x86_iommu_sample_unit(&early.units[0], &reader, &f, &again) == 0);
        CHECK((again.flags & X86_IOMMU_EFR_TABLE_MISMATCH) && !(again.flags & X86_IOMMU_EFR_TABLE_MATCH));
        CHECK(again.table_efr == d.table_efr && again.efr == EFR);
    }
    /* WHY: sampling an already-published live description must not inherit trusted flags. */
    fixture_t f; fixture(&f); x86_iommu_state_t alias = description(0x40);
    CHECK(x86_iommu_sample_unit(&alias, &reader, &f, &alias) == 0); sample_values(&alias, &f);
    fixture(&f); f.base = UINT64_C(0x123456780000); f.pci[3] = (uint32_t)f.base; f.pci[4] = (uint32_t)(f.base >> 32);
    alias = description(0x40); alias.base = f.base;
    CHECK(x86_iommu_sample_unit(&alias, &reader, &f, &alias) == 0); sample_values(&alias, &f);
    fixture(&f); alias = description(0x40); alias.capability_offset = 0xff4; f.cap = 0xff4;
    CHECK(x86_iommu_sample_unit(&alias, &reader, &f, &alias) == 0);
    CHECK(f.pci_count == 5 && f.mmio_count == 9);
    fixture(&f); alias = description(0x40); f.mmio[0] = f.mmio[7] = 0;
    CHECK(x86_iommu_sample_unit(&alias, &reader, &f, &alias) == 0);
    CHECK(alias.control == 0 && (alias.flags & X86_IOMMU_MMIO_SAMPLED) && alias.error == 0);
}

static void test_selection(void) {
    uint8_t p[4096]; x86_iommu_snapshot_t s;
    const uint8_t orders[6][3] = {{0x10,0x11,0x40},{0x10,0x40,0x11},{0x11,0x10,0x40},
                                {0x11,0x40,0x10},{0x40,0x10,0x11},{0x40,0x11,0x10}};
    for (unsigned order = 0; order < 6; ++order) {
        fixture_t f; fixture(&f); begin(p); uint32_t n = 48;
        for (unsigned i = 0; i < 3; ++i) {
            x86_iommu_state_t d = description(orders[order][i]);
            if (d.ivhd_type != 0x40) d.table_efr ^= 0xff;
            n = hd(p, n, &d, NULL, 0);
        }
        finish(p, n); CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
        CHECK(s.count == 1 && s.units[0].ivhd_type == 0x40 && (s.units[0].flags & X86_IOMMU_EFR_TABLE_MATCH));
        CHECK(f.pci_count == 5 && f.mmio_count == 9); snapshot_clean(&s);
    }
    /* WHY: QEMU's duplicate 10/11 denotes one unit even with base-low bit 0 clear. */
    for (unsigned reverse = 0; reverse < 2; ++reverse) {
        fixture_t f; fixture(&f); begin(p); uint32_t n = 48;
        x86_iommu_state_t d = description(reverse ? 0x11 : 0x10);
        n = hd(p, n, &d, NULL, 0); d.ivhd_type = reverse ? 0x10 : 0x11;
        n = hd(p, n, &d, NULL, 0); finish(p, n);
        CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
        CHECK(s.count == 1 && s.units[0].ivhd_type == 0x11 && f.mmio_count == 9);
    }
    for (unsigned cap_conflict = 0; cap_conflict < 2; ++cap_conflict) {
        fixture_t f; fixture(&f); begin(p); uint32_t n = 48;
        x86_iommu_state_t d = description(0x10); n = hd(p, n, &d, NULL, 0);
        d.ivhd_type = 0x40;
        if (cap_conflict) d.capability_offset += 4; else d.base += 0x4000;
        n = hd(p, n, &d, NULL, 0);
        d = description(0x11); n = hd(p, n, &d, NULL, 0); finish(p, n);
        CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
        CHECK(s.count == 1 && s.units[0].error == X86_IOMMU_ERROR_BASE_CONFLICT);
        CHECK(!(s.units[0].flags & (X86_IOMMU_PCI_VERIFIED | X86_IOMMU_MMIO_SAMPLED)));
        CHECK(f.pci_count == 0 && f.mmio_count == 0 && s.units[0].efr == 0);
        /* A conflicting unit must not suppress a different, safely described unit. */
        d.devid++; n = hd(p, n, &d, NULL, 0); finish(p, n); f.devid++;
        CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
        CHECK(s.count == 2 && s.units[0].error == X86_IOMMU_ERROR_BASE_CONFLICT);
        CHECK(s.units[1].error == 0 && f.pci_count == 5 && f.mmio_count == 9);
    }
    for (unsigned count = 32; count <= 33; ++count) {
        fixture_t f; fixture(&f); f.flexible = 1; begin(p); uint32_t n = 48;
        x86_iommu_state_t d = description(0x11);
        for (unsigned i = 0; i < count; ++i) {
            d.segment = (uint16_t)(i / 2); d.devid = (uint16_t)(i % 2);
            n = hd(p, n, &d, NULL, 0);
        }
        finish(p, n);
        if (count == 33) capture_fail(p, n, &f);
        else {
            CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
            CHECK(s.count == 32 && f.pci_count == 160 && f.mmio_count == 288);
            for (unsigned i = 0; i < 32; ++i) {
                CHECK(s.units[i].segment == i / 2 && s.units[i].devid == i % 2);
                CHECK(s.units[i].error == 0);
            }
            snapshot_clean(&s);
        }
    }
}

static void test_structure(void) {
    uint8_t p[4096], entries[24] = {0}; x86_iommu_snapshot_t s;
    x86_iommu_state_t d = description(0x40); fixture_t f;
    /* WHY: HID mappings and IVMD/unknown blocks must never become invented PCI units. */
    begin(p); entries[0] = 0xf0; put16(entries + 1, 0xabcd);
    memcpy(entries + 4, "AMDI0020", 8); memcpy(entries + 12, "MSFT0201", 8);
    entries[20] = 2; entries[21] = 2; entries[22] = 'x'; entries[23] = 'y';
    uint32_t n = hd(p, 48, &d, entries, 24); finish(p, n); fixture(&f);
    CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == 0);
    CHECK(s.count == 1 && f.pci_count == 5 && f.mmio_count == 9);
    begin(p); p[48] = 0xf0; put16(p + 50, 40); put16(p + 52, d.devid);
    put16(p + 54, d.capability_offset); put64(p + 56, d.base); finish(p, 88); fixture(&f);
    CHECK(x86_iommu_capture(p, 88, &reader, &f, &s) == -2);
    CHECK(s.count == 0 && s.flags == X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS);
    CHECK(f.pci_count == 0 && f.mmio_count == 0); snapshot_clean(&s);
    for (unsigned unknown_entry = 0; unknown_entry < 2; ++unknown_entry) {
        begin(p); memset(entries, 0, sizeof(entries)); entries[0] = 0x80;
        n = hd(p, 48, &d, unknown_entry ? entries : NULL, unknown_entry ? 16 : 0);
        p[n] = 0x20; put16(p + n + 2, 32); put16(p + n + 4, 0xbeef); n += 32;
        if (!unknown_entry) { p[n] = 0x99; put16(p + n + 2, 6); n += 6; }
        finish(p, n); fixture(&f);
        CHECK(x86_iommu_capture(p, n, &reader, &f, &s) == -2);
        CHECK(s.count == 1 && s.flags == X86_IOMMU_SNAPSHOT_UNSUPPORTED_IVRS);
        CHECK(s.units[0].error == 0 && f.pci_count == 5 && f.mmio_count == 9);
        snapshot_clean(&s);
    }
    for (unsigned bad = 0; bad < 7; ++bad) {
        begin(p); n = hd(p, 48, &d, NULL, 0);
        if (bad == 0) { p[n] = 0x99; put16(p + n + 2, 5); n += 6; }
        if (bad == 1) { p[n] = 0x11; put16(p + n + 2, 40); n += 6; }
        if (bad == 2) { memset(entries, 0, sizeof(entries)); entries[0] = 0xf0; entries[21] = 100;
                       n = hd(p, n, &d, entries, 24); }
        if (bad == 3) { memset(entries, 0, sizeof(entries)); entries[0] = 3;
                       n = hd(p, n, &d, entries, 4); }
        if (bad == 4) { x86_iommu_state_t late = d; late.base = UINT64_MAX - 0xfff;
                       n = hd(p, n, &late, NULL, 0); }
        finish(p, n);
        if (bad == 5) p[9] ^= 1;
        if (bad == 6) p[0] = 'X';
        fixture(&f); capture_fail(p, n, &f);
    }
    fixture(&f); capture_fail(NULL, 0, &f);
    begin(p); finish(p, 48); fixture(&f);
    CHECK(x86_iommu_capture(p, 48, &reader, &f, &s) == 0 && s.count == 0);
    snapshot_clean(&s);
}

static void test_pci_errors(void) {
    static const struct { unsigned slot; uint32_t value, error; } cases[] = {
        {0, 0, X86_IOMMU_ERROR_NO_CONFIG | X86_IOMMU_ERROR_IDENTITY},
        {0, UINT32_MAX, X86_IOMMU_ERROR_NO_CONFIG | X86_IOMMU_ERROR_IDENTITY | X86_IOMMU_ERROR_ALL_ONES},
        {0, 0x14518086, X86_IOMMU_ERROR_IDENTITY},
        {0, 0x00001022, X86_IOMMU_ERROR_NO_CONFIG | X86_IOMMU_ERROR_IDENTITY},
        {0, 0xffff1022, X86_IOMMU_ERROR_NO_CONFIG | X86_IOMMU_ERROR_IDENTITY},
        {1, 0x08060100, X86_IOMMU_ERROR_CLASS}, {1, UINT32_MAX, X86_IOMMU_ERROR_CLASS | X86_IOMMU_ERROR_ALL_ONES},
        {2, 0x12340010, X86_IOMMU_ERROR_CAPABILITY},
        {2, UINT32_MAX, X86_IOMMU_ERROR_CAPABILITY | X86_IOMMU_ERROR_ALL_ONES},
        {3, 0xfed84000, X86_IOMMU_ERROR_BASE_CONFLICT}, {4, 1, X86_IOMMU_ERROR_BASE_CONFLICT},
        {3, UINT32_MAX, X86_IOMMU_ERROR_BASE_CONFLICT | X86_IOMMU_ERROR_ALL_ONES},
        {4, UINT32_MAX, X86_IOMMU_ERROR_BASE_CONFLICT | X86_IOMMU_ERROR_ALL_ONES}
    };
    uint8_t p[4096];
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        fixture_t f; fixture(&f); f.pci[cases[i].slot] = cases[i].value;
        x86_iommu_state_t d = description(0x11), s;
        CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1);
        CHECK(s.error == cases[i].error && !(s.flags & X86_IOMMU_PCI_VERIFIED));
        CHECK(f.pci_count == 5 && f.mmio_count == 0);
        CHECK(s.control == 0 && s.device_table == 0 && s.efr == 0 && s.efr2 == 0);
        fixture(&f); f.pci[cases[i].slot] = cases[i].value;
        begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
        x86_iommu_snapshot_t early;
        CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
        CHECK(memcmp(&early.units[0], &s, sizeof(s)) == 0); snapshot_clean(&early);
    }
    for (unsigned bad = 0; bad < 7; ++bad) {
        fixture_t f; fixture(&f); x86_iommu_state_t d = description(0x40), s;
        if (bad == 0) d.base = 0;
        if (bad == 1) d.base += 0x1000;
        if (bad == 2) d.base = UINT64_MAX - 0x3fff;
        if (bad == 3) d.capability_offset = 0xff8;
        if (bad == 4) d.capability_offset = 0xffc;
        if (bad == 5) d.capability_offset = 0x41;
        if (bad == 6) d.ivhd_type = 0xf0;
        CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1);
        CHECK(s.error == X86_IOMMU_ERROR_NO_CONFIG && f.pci_count == 0 && f.mmio_count == 0);
        if (bad == 3 || bad == 4) {
            begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
            x86_iommu_snapshot_t early;
            CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
            CHECK(early.units[0].error == X86_IOMMU_ERROR_NO_CONFIG && f.pci_count == 0);
        }
    }
}

static void test_callbacks_allones(void) {
    uint8_t p[4096];
    for (unsigned pci_failure = 0; pci_failure < 2; ++pci_failure) {
        unsigned limit = pci_failure ? 5 : 9;
        for (unsigned fail = 1; fail <= limit; ++fail) {
            fixture_t f; fixture(&f); if (pci_failure) f.fail_pci = fail; else f.fail_mmio = fail;
            x86_iommu_state_t d = description(0x40), s;
            CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1);
            CHECK(s.error == (pci_failure ? X86_IOMMU_ERROR_PCI_CALLBACK : X86_IOMMU_ERROR_MMIO_CALLBACK));
            CHECK(!(s.flags & (X86_IOMMU_MMIO_SAMPLED | X86_IOMMU_EFR_TABLE_MATCH | X86_IOMMU_ALL_ONES)));
            CHECK(f.pci_count == (pci_failure ? fail : 5) && f.mmio_count == (pci_failure ? 0 : fail));
            if (pci_failure || fail <= 6) CHECK(s.efr == 0);
            if (pci_failure || fail <= 7) CHECK(s.efr2 == 0);
            fixture(&f); if (pci_failure) f.fail_pci = fail; else f.fail_mmio = fail;
            begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
            x86_iommu_snapshot_t early;
            CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
            CHECK(memcmp(&early.units[0], &s, sizeof(s)) == 0); snapshot_clean(&early);
        }
    }
    for (unsigned raw = 0; raw < 9; ++raw) {
        fixture_t f; fixture(&f); f.mmio[raw] = UINT64_MAX;
        x86_iommu_state_t d = description(0x11), s;
        int invalid = raw == 0 || raw == 5 || raw == 7;
        CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == (invalid ? -1 : 0));
        CHECK(s.error == (invalid ? X86_IOMMU_ERROR_ALL_ONES : 0));
        CHECK((s.flags & X86_IOMMU_ALL_ONES) && (s.flags & X86_IOMMU_MMIO_SAMPLED));
        CHECK(f.pci_count == 5 && f.mmio_count == 9); sample_values(&s, &f);
        fixture(&f); f.mmio[raw] = UINT64_MAX;
        begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
        x86_iommu_snapshot_t early;
        CHECK(x86_iommu_capture(p, n, &reader, &f, &early) == 0);
        CHECK(memcmp(&early.units[0], &s, sizeof(s)) == 0); snapshot_clean(&early);
    }
    fixture_t f; fixture(&f); f.mmio[0] = UINT64_MAX; f.fail_mmio = 2;
    x86_iommu_state_t d = description(0x40), s;
    CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1);
    CHECK(s.error == (X86_IOMMU_ERROR_ALL_ONES | X86_IOMMU_ERROR_MMIO_CALLBACK));
    fixture(&f); f.mmio[7] ^= 1; f.fail_mmio = 9;
    CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1);
    CHECK(s.error == X86_IOMMU_ERROR_MMIO_CALLBACK && (s.flags & X86_IOMMU_UNSTABLE));
    CHECK(!(s.flags & X86_IOMMU_MMIO_SAMPLED));
    fixture(&f); f.mmio[7] ^= 1; f.fail_mmio = 9;
    begin(p); uint32_t changed_n = hd(p, 48, &d, NULL, 0); finish(p, changed_n);
    x86_iommu_snapshot_t changed_early;
    CHECK(x86_iommu_capture(p, changed_n, &reader, &f, &changed_early) == 0);
    CHECK(memcmp(&changed_early.units[0], &s, sizeof(s)) == 0);
    for (unsigned missing = 0; missing < 3; ++missing) {
        x86_iommu_reader_t broken = reader;
        if (missing != 1) broken.pci32 = NULL;
        if (missing != 0) broken.mmio64 = NULL;
        fixture(&f); CHECK(x86_iommu_sample_unit(&d, &broken, &f, &s) == -1);
        CHECK(s.error == ((missing != 1 ? X86_IOMMU_ERROR_PCI_CALLBACK : 0u) |
                          (missing != 0 ? X86_IOMMU_ERROR_MMIO_CALLBACK : 0u)));
        CHECK(f.pci_count == 0 && f.mmio_count == 0);
        x86_iommu_snapshot_t out, before; memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
        begin(p); uint32_t n = hd(p, 48, &d, NULL, 0); finish(p, n);
        CHECK(x86_iommu_capture(p, n, &broken, &f, &out) == -1 && memcmp(&out, &before, sizeof(out)) == 0);
    }
    fixture(&f); memset(&s, 0xa5, sizeof(s)); x86_iommu_state_t before;
    memcpy(&before, &s, sizeof(s));
    CHECK(x86_iommu_sample_unit(NULL, &reader, &f, &s) == -1 && memcmp(&s, &before, sizeof(s)) == 0);
    CHECK(x86_iommu_sample_unit(&d, NULL, &f, &s) == -1 && memcmp(&s, &before, sizeof(s)) == 0);
    CHECK(x86_iommu_sample_unit(&d, &reader, &f, NULL) == -1);
    CHECK(x86_iommu_capture(p, 0, &reader, &f, NULL) == -1);
    x86_iommu_snapshot_t out, old; memset(&out, 0xa5, sizeof(out)); memcpy(&old, &out, sizeof(old));
    CHECK(x86_iommu_capture(p, 0, NULL, &f, &out) == -1 && memcmp(&out, &old, sizeof(out)) == 0);
    CHECK(f.pci_count == 0 && f.mmio_count == 0);
    fixture(&f); f.callback_result = 1; f.fail_pci = 1;
    CHECK(x86_iommu_sample_unit(&d, &reader, &f, &s) == -1 && f.mmio_count == 0);
}

static void location_fail(uint64_t table, uint16_t requester) {
    uint64_t page = UINT64_C(0xa5a5a5a5a5a5a5a5); uint32_t offset = 0xa5a5a5a5;
    CHECK(x86_iommu_dte_location(table, requester, &page, &offset) == -1);
    CHECK(page == UINT64_C(0xa5a5a5a5a5a5a5a5) && offset == 0xa5a5a5a5);
}
static void test_location(void) {
    uint64_t base = UINT64_C(0x123456789000), page; uint32_t offset;
    for (unsigned size = 0; size < 512; ++size) {
        uint64_t bytes = ((uint64_t)size + 1) * 4096;
        uint16_t last = (uint16_t)(bytes / 32 - 1);
        CHECK(x86_iommu_dte_location(base | size, 0, &page, &offset) == 0 && page == base && offset == 0);
        CHECK(x86_iommu_dte_location(base | size, last, &page, &offset) == 0);
        CHECK(page == base + bytes - 4096 && offset == 4064);
        if (size < 511) location_fail(base | size, (uint16_t)(last + 1u));
    }
    for (unsigned requester = 0; requester <= UINT16_MAX; ++requester) {
        uint64_t address = base + (uint64_t)requester * 32;
        CHECK(x86_iommu_dte_location(base | 511, (uint16_t)requester, &page, &offset) == 0);
        CHECK(page == (address & ~UINT64_C(0xfff)) && offset == (address & 0xfff));
        CHECK((offset & 31u) == 0 && offset <= 4064);
    }
    location_fail(base, 128); location_fail(base, UINT16_MAX);
    location_fail(0, 0); location_fail(511, 0);
    for (unsigned bit = 0; bit < 64; ++bit)
        if ((bit >= 9 && bit < 12) || bit >= 52) location_fail(base | (UINT64_C(1) << bit), 0);
    location_fail(UINT64_MAX, UINT16_MAX);
    location_fail(UINT64_MAX - 0xfff, 0); location_fail(UINT64_C(0xfffffffffffff1ff), UINT16_MAX);
    CHECK(x86_iommu_dte_location(ROOT | 511, UINT16_MAX, &page, &offset) == 0);
    CHECK(page == ROOT + 0x1ff000 && offset == 4064);
    page = 123; offset = 456;
    CHECK(x86_iommu_dte_location(base, 0, NULL, &offset) == -1 && offset == 456);
    CHECK(x86_iommu_dte_location(base, 0, &page, NULL) == -1 && page == 123);
}
static void decoded(const uint64_t words[4]) {
    uint8_t data[33] = {0}; x86_iommu_dte_t out;
    for (unsigned i = 0; i < 4; ++i) put64(data + 1 + 8u * i, words[i]);
    memset(&out, 0xa5, sizeof(out)); CHECK(x86_iommu_decode_dte(data + 1, &out) == 0);
    CHECK(memcmp(out.words, words, 32) == 0);
    CHECK(out.host_root == (words[0] & ROOT) && out.irq_root == (words[2] & IRQ_ROOT));
    CHECK(out.domain == (words[1] & 0xffff) && out.mode == ((words[0] >> 9) & 7));
    CHECK(out.valid == (words[0] & 1) && out.translation_valid == ((words[0] >> 1) & 1));
    CHECK(out.read == ((words[0] >> 61) & 1) && out.write == ((words[0] >> 62) & 1));
    CHECK(out.irq_table_enable == (words[2] & 1) && out.irq_control == ((words[2] >> 60) & 3));
}
static void test_decode(void) {
    uint64_t words[4] = {0}; decoded(words);
    for (unsigned word = 0; word < 4; ++word) {
        for (unsigned bit = 0; bit < 64; ++bit) {
            memset(words, 0, sizeof(words)); words[word] = UINT64_C(1) << bit; decoded(words);
        }
    }
    for (unsigned mode = 0; mode < 8; ++mode) {
        for (unsigned intctl = 0; intctl < 4; ++intctl) {
            words[0] = UINT64_C(0x000123456789a003) | ((uint64_t)mode << 9) | (UINT64_C(3) << 61);
            words[1] = UINT64_C(0xa1b2c3d4e5f6abcd);
            words[2] = UINT64_C(0x000abcdef0123401) | ((uint64_t)intctl << 60);
            words[3] = UINT64_C(0x8877665544332211); decoded(words);
        }
    }
    for (unsigned i = 0; i < 4; ++i) words[i] = UINT64_MAX;
    decoded(words);
    /* WHY: intctl=2 is remap configuration, not proof that IRQs traverse this DTE. */
    uint8_t data[32] = {0}; x86_iommu_dte_t out, before;
    put64(data + 16, (UINT64_C(2) << 60) | UINT64_C(0x123456780040));
    CHECK(x86_iommu_decode_dte(data, &out) == 0);
    CHECK(out.irq_control == 2 && out.irq_table_enable == 0 && out.irq_root == UINT64_C(0x123456780040));
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_iommu_decode_dte(NULL, &out) == -1 && memcmp(&out, &before, sizeof(out)) == 0);
    CHECK(x86_iommu_decode_dte(data, NULL) == -1);
}
int main(void) {
    test_sampling(); test_selection(); test_structure(); test_pci_errors();
    test_callbacks_allones(); test_location(); test_decode();
    printf("PASS: %u assertions; synthetic read-only capture/live samples and pure DTE fields\n", checks);
    return 0;
}
'''

HEADER_CHECK = r'''
#include <x86_iommu.h>
#include <x86_iommu.h>
#include <stddef.h>
_Static_assert(X86_IOMMU_MAX_UNITS == 32u, "unit bound");
_Static_assert(X86_IOMMU_SNAPSHOT_VERSION == 1u, "ABI version");
_Static_assert(sizeof(x86_iommu_state_t) == 120, "natural state ABI");
_Static_assert(_Alignof(x86_iommu_state_t) == 8, "state alignment");
_Static_assert(offsetof(x86_iommu_state_t, segment) == 0, "segment");
_Static_assert(offsetof(x86_iommu_state_t, devid) == 2, "devid");
_Static_assert(offsetof(x86_iommu_state_t, ivhd_type) == 4, "type");
_Static_assert(offsetof(x86_iommu_state_t, reserved0) == 5, "reserved byte");
_Static_assert(offsetof(x86_iommu_state_t, capability_offset) == 6, "cap offset");
_Static_assert(offsetof(x86_iommu_state_t, flags) == 8, "flags");
_Static_assert(offsetof(x86_iommu_state_t, error) == 12, "error");
_Static_assert(offsetof(x86_iommu_state_t, pci_identity) == 16, "identity");
_Static_assert(offsetof(x86_iommu_state_t, pci_class) == 20, "class");
_Static_assert(offsetof(x86_iommu_state_t, pci_cap) == 24, "cap");
_Static_assert(offsetof(x86_iommu_state_t, pci_base_low) == 28, "base low");
_Static_assert(offsetof(x86_iommu_state_t, pci_base_high) == 32, "base high");
_Static_assert(offsetof(x86_iommu_state_t, base) == 40, "base");
_Static_assert(offsetof(x86_iommu_state_t, control) == 48, "control");
_Static_assert(offsetof(x86_iommu_state_t, status) == 56, "status");
_Static_assert(offsetof(x86_iommu_state_t, device_table) == 64, "DT");
_Static_assert(offsetof(x86_iommu_state_t, command_buffer) == 72, "command buffer");
_Static_assert(offsetof(x86_iommu_state_t, event_buffer) == 80, "event buffer");
_Static_assert(offsetof(x86_iommu_state_t, efr) == 88, "EFR");
_Static_assert(offsetof(x86_iommu_state_t, efr2) == 96, "EFR2");
_Static_assert(sizeof(x86_iommu_snapshot_t) == 3856, "natural snapshot ABI");
_Static_assert(offsetof(x86_iommu_snapshot_t, units) == 16, "snapshot units");
_Static_assert(sizeof(x86_iommu_reader_t) == 2 * sizeof(void (*)(void)), "read callbacks only");
_Static_assert(sizeof(((x86_iommu_dte_t *)0)->words) == 32, "raw DTE bytes");
_Static_assert(sizeof(x86_iommu_dte_t) == 80, "decoded DTE ABI");
int (*const capture_api)(const uint8_t *, uint32_t, const x86_iommu_reader_t *, void *, x86_iommu_snapshot_t *) = x86_iommu_capture;
int (*const sample_api)(const x86_iommu_state_t *, const x86_iommu_reader_t *, void *, x86_iommu_state_t *) = x86_iommu_sample_unit;
int (*const location_api)(uint64_t, uint16_t, uint64_t *, uint32_t *) = x86_iommu_dte_location;
int (*const decode_api)(const uint8_t *, x86_iommu_dte_t *) = x86_iommu_decode_dte;
'''


def main():
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    common = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-I", str(INCLUDE)]
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = env.get("ASAN_OPTIONS", "") + ":abort_on_error=1"
    env["UBSAN_OPTIONS"] = env.get("UBSAN_OPTIONS", "") + ":halt_on_error=1:print_stacktrace=1"
    with tempfile.TemporaryDirectory(prefix="ewokos-iommu-probe-host-") as directory:
        root = Path(directory)
        harness, header_check = root / "test.c", root / "header_check.c"
        harness.write_text(HARNESS)
        header_check.write_text(HEADER_CHECK)
        for optimization in ("-O0", "-O2"):
            binary = root / ("test" + optimization[1:])
            subprocess.run(cc + common + [optimization, "-g", "-fno-omit-frame-pointer",
                           "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                           *(str(source) for source in SOURCES), str(harness), str(header_check),
                           "-o", str(binary)], check=True, timeout=60)
            print(f"Host {optimization}: full iommu_probe + both ACPI parsers, ASan + UBSan", flush=True)
            subprocess.run([str(binary)], check=True, env=env, timeout=60)
            for target in ("x86_64-none-elf", "aarch64-none-elf"):
                for source in (*SOURCES, header_check):
                    output = root / f"{target}-{optimization[1:]}-{source.stem}.o"
                    subprocess.run(clang + common + ["-target", target, optimization,
                                   "-ffreestanding", "-fno-builtin", "-Wconversion", "-Wshadow",
                                   "-Wstrict-prototypes", "-c", str(source), "-o", str(output)],
                                   check=True, timeout=60)
                print(f"PASS: {target} {optimization}, three full sources + real header ABI", flush=True)
    print("Synthetic host checks only; no Kernel/QEMU/hardware, writes, isolation or IRQ claims.")


if __name__ == "__main__":
    main()
