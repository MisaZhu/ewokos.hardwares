#!/usr/bin/env python3
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
INCLUDE = BOARD / "include"
SOURCES = (BOARD / "kernel/bsp/acpi_tables.c", BOARD / "kernel/bsp/acpi_parse.c")

HARNESS = r'''
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <x86_acpi_tables.h>
#include <x86_acpi_tables.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #x); abort(); } } while (0)

static void put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(v >> (8 * i));
}
static void put64(uint8_t *p, uint64_t v) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(v >> (8 * i));
}
static void finish(uint8_t *p, uint32_t n) {
    uint8_t sum = 0;
    put32(p + 4, n); p[9] = 0;
    for (uint32_t i = 0; i < n; ++i) sum = (uint8_t)(sum + p[i]);
    p[9] = (uint8_t)(0u - sum);
}
static void table(uint8_t *p, const char *sig, uint32_t n) {
    memset(p, 0, n); memcpy(p, sig, 4); p[8] = 2; finish(p, n);
}
static uint32_t hd_size(uint8_t type) { return type == 0x10 ? 24 : 40; }
static uint32_t hd(uint8_t *p, uint8_t type, const uint8_t *e, uint32_t en) {
    uint32_t h = hd_size(type), n = h + en;
    memset(p, 0, n); p[0] = type; p[1] = 0xa5;
    put16(p + 2, (uint16_t)n); put16(p + 4, 0x1234); put16(p + 6, 0x40);
    put64(p + 8, UINT64_C(0x123456789abc000));
    put16(p + 16, 0x9876); put16(p + 18, 0x4321); put32(p + 20, 0xa1b2c3d4);
    if (h == 40) {
        put64(p + 24, UINT64_C(0xfedcba9876543210));
        put64(p + 32, UINT64_C(0x0123456789abcdef));
    }
    if (en) memcpy(p + h, e, en);
    return n;
}
static uint32_t ivrs(uint8_t *p, uint8_t type, const uint8_t *e, uint32_t en) {
    uint32_t n = 48 + hd_size(type) + en;
    table(p, "IVRS", n); hd(p + 48, type, e, en); finish(p, n); return n;
}
static uint32_t entry(uint8_t *p, uint8_t type, uint16_t id) {
    uint32_t n = 4u << (type >> 6);
    memset(p, 0, n); p[0] = type; put16(p + 1, id); p[3] = 0x5a;
    if (type == 0x42 || type == 0x43) put16(p + 5, 0xabcd);
    if (type == 0x46 || type == 0x47) put32(p + 4, 0xfedcba98);
    if (type == 0x48) { p[4] = 0xb7; put16(p + 5, 0xabcd); p[7] = 0xc9; }
    return n;
}
static uint32_t hid(uint8_t *p, uint8_t uid_type, const uint8_t *uid, uint8_t un) {
    memset(p, 0, 22u + un); p[0] = 0xf0; p[3] = 0x69; put16(p + 1, 0x5678);
    memcpy(p + 4, "AMDI0020", 8); memcpy(p + 12, "MSFT0201", 8);
    p[20] = uid_type; p[21] = un;
    if (un) memcpy(p + 22, uid, un);
    return 22u + un;
}
static x86_ivrs_block_t block_expect(const uint8_t *p, uint32_t n,
        uint32_t *c, int result, uint32_t next) {
    x86_ivrs_block_t out, before;
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_ivrs_next_block(p, n, c, &out) == result); CHECK(*c == next);
    if (result != 0) CHECK(memcmp(&out, &before, sizeof(out)) == 0);
    return out;
}
static x86_ivrs_device_t device_expect(const x86_ivrs_block_t *b,
        uint32_t *c, int result, uint32_t next) {
    x86_ivrs_device_t out, before;
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_ivrs_next_device(b, c, &out) == result); CHECK(*c == next);
    if (result != 0) CHECK(memcmp(&out, &before, sizeof(out)) == 0);
    return out;
}
static void ivrs_bad(const uint8_t *p, uint32_t n) {
    CHECK(x86_ivrs_validate(p, n) == -1);
    uint32_t c = 0; block_expect(p, n, &c, -1, 0);
}
static void bad_devices(uint8_t type, const uint8_t *e, uint32_t en) {
    uint8_t p[512]; uint32_t n = ivrs(p, type, e, en);
    ivrs_bad(p, n);
    x86_ivrs_block_t b = {0}; b.type = type; b.length = hd_size(type) + en;
    b.entries = e; b.entries_length = en;
    uint32_t c = 0; device_expect(&b, &c, -1, 0);
}

static void test_ivhd(void) {
    uint8_t storage[513], *p = storage + 1, e[64];
    const uint8_t types[] = {0x10, 0x11, 0x40};
    for (unsigned i = 0; i < sizeof(types); ++i) {
        uint32_t en = entry(e, 2, 0xbeef), n = ivrs(p, types[i], e, en), c = 0;
        CHECK(x86_ivrs_validate(p, n) == 0);
        x86_ivrs_block_t b = block_expect(p, n, &c, 0, n);
        CHECK(b.type == types[i] && b.flags == 0xa5 && b.device_id == 0x1234);
        CHECK(b.length == hd_size(types[i]) + en && b.capability_offset == 0x40);
        CHECK(b.base == UINT64_C(0x123456789abc000));
        CHECK(b.segment == 0x9876 && b.info == 0x4321 && b.attributes == 0xa1b2c3d4);
        CHECK(b.efr == (types[i] == 0x10 ? 0 : UINT64_C(0xfedcba9876543210)));
        CHECK(b.efr2 == (types[i] == 0x10 ? 0 : UINT64_C(0x0123456789abcdef)));
        CHECK(b.auxiliary == 0 && b.memory_start == 0 && b.memory_length == 0);
        CHECK(b.entries == p + 48 + hd_size(types[i]) && b.entries_length == en);
        block_expect(p, n, &c, 1, n);
        uint32_t d = 0;
        x86_ivrs_device_t dev = device_expect(&b, &d, 0, en);
        CHECK(dev.type == 2 && dev.flags == 0x5a && dev.device_id == 0xbeef && dev.known == 1);
        CHECK(dev.length == 4 && dev.uid == NULL && dev.uid_length == 0);
        device_expect(&b, &d, 1, en);
        const uint32_t bad_c[] = {1, 47, 49, n - 1, n + 1, UINT32_MAX};
        for (unsigned j = 0; j < sizeof(bad_c) / sizeof(bad_c[0]); ++j) {
            c = bad_c[j]; block_expect(p, n, &c, -1, bad_c[j]);
        }
        d = 1; device_expect(&b, &d, -1, 1);
        d = en + 1; device_expect(&b, &d, -1, en + 1);
        c = 48; block_expect(p, n, &c, 0, n);
        n = ivrs(p, types[i], NULL, 0); c = 0;
        CHECK(x86_ivrs_validate(p, n) == 0);
        b = block_expect(p, n, &c, 0, n); d = 0; device_expect(&b, &d, 1, 0);
        for (uint32_t short_h = 6; short_h < hd_size(types[i]); ++short_h) {
            table(p, "IVRS", 48 + short_h); p[48] = types[i];
            put16(p + 50, (uint16_t)short_h); finish(p, 48 + short_h);
            ivrs_bad(p, 48 + short_h);
        }
    }
    const uint64_t bases[] = {0, 1, UINT64_C(0x123456789abc001), UINT64_C(0xfffffffffffff000),
        UINT64_C(0xffffffffffffc000)};
    for (unsigned i = 0; i < sizeof(bases) / sizeof(bases[0]); ++i) {
        uint32_t n = ivrs(p, 0x10, NULL, 0); put64(p + 56, bases[i]); finish(p, n); ivrs_bad(p, n);
    }
    uint32_t n = ivrs(p, 0x10, NULL, 0);
    put64(p + 56, UINT64_C(0xffffffffffffb000)); put16(p + 54, 0xffc); finish(p, n);
    CHECK(x86_ivrs_validate(p, n) == 0);
    const uint16_t caps[] = {1, 2, 0xffe, 0x1000, 0xffff};
    for (unsigned i = 0; i < sizeof(caps) / sizeof(caps[0]); ++i) {
        n = ivrs(p, 0x11, NULL, 0); put16(p + 54, caps[i]); finish(p, n); ivrs_bad(p, n);
    }
    n = ivrs(p, 0x10, NULL, 0); put16(p + 54, 0); finish(p, n);
    CHECK(x86_ivrs_validate(p, n) == 0);
    table(p, "IVRS", 48 + 24 + 40);
    hd(p + 48, 0x10, NULL, 0); hd(p + 72, 0x11, NULL, 0); finish(p, 112);
    CHECK(x86_ivrs_validate(p, 112) == 0);
    uint32_t c = 0;
    x86_ivrs_block_t first = block_expect(p, 112, &c, 0, 72);
    x86_ivrs_block_t second = block_expect(p, 112, &c, 0, 112);
    CHECK(first.base == second.base && first.device_id == second.device_id && first.segment == second.segment);
    put64(p + 80, 0); finish(p, 112); c = 0;
    block_expect(p, 112, &c, -1, 0);
}

static void test_devices(void) {
    uint8_t storage[513], *p = storage + 1, e[128];
    const uint8_t singles[] = {0, 1, 2, 0x40, 0x42, 0x46, 0x48, 5, 0x41, 0x80, 0xc0, 0xff};
    for (unsigned i = 0; i < sizeof(singles); ++i) {
        uint8_t type = singles[i]; uint32_t en = entry(e, type, 0x1357);
        uint32_t n = ivrs(p, 0x40, e, en), c = 0;
        int known = i < 7;
        CHECK(x86_ivrs_validate(p, n) == (known ? 0 : -2));
        x86_ivrs_block_t b = block_expect(p, n, &c, 0, n); c = 0;
        x86_ivrs_device_t d = device_expect(&b, &c, 0, en);
        CHECK(d.type == type && d.flags == 0x5a && d.device_id == 0x1357);
        CHECK(d.length == en && d.known == known);
        CHECK(d.used_id == (type == 0x42 || type == 0x48 ? 0xabcd : 0));
        CHECK(d.extended == (type == 0x46 ? 0xfedcba98 : 0));
        CHECK(d.handle == (type == 0x48 ? 0xb7 : 0) && d.variety == (type == 0x48 ? 0xc9 : 0));
        CHECK(d.hid == 0 && d.cid == 0 && d.uid == NULL && d.uid_length == 0);
        device_expect(&b, &c, 1, en);
        for (uint32_t cut = 1; cut < en; ++cut) bad_devices(0x40, e, cut);
    }
    const uint8_t ranges[] = {3, 0x43, 0x47};
    for (unsigned i = 0; i < sizeof(ranges); ++i) {
        uint32_t begin = entry(e, ranges[i], 0x1234);
        for (unsigned eq = 0; eq < 2; ++eq) {
            uint32_t en = begin + entry(e + begin, 4, eq ? 0x1234 : 0xffff);
            uint32_t n = ivrs(p, 0x11, e, en), c = 0;
            CHECK(x86_ivrs_validate(p, n) == 0);
            x86_ivrs_block_t b = block_expect(p, n, &c, 0, n); c = 0;
            x86_ivrs_device_t d = device_expect(&b, &c, 0, begin);
            CHECK(d.known == 1 && d.type == ranges[i]);
            CHECK(d.used_id == (ranges[i] == 0x43 ? 0xabcd : 0));
            CHECK(d.extended == (ranges[i] == 0x47 ? 0xfedcba98 : 0));
            d = device_expect(&b, &c, 0, en); CHECK(d.type == 4);
        }
        bad_devices(0x11, e, begin);
        uint32_t en = begin + entry(e + begin, 4, 0x1233); bad_devices(0x11, e, en);
        for (unsigned j = 0; j < sizeof(ranges); ++j) {
            en = begin + entry(e + begin, ranges[j], 0x1235);
            en += entry(e + en, 4, 0xffff); bad_devices(0x11, e, en);
        }
    }
    uint32_t en = entry(e, 4, 0xffff); bad_devices(0x10, e, en);
    en = entry(e, 2, 0x1234); e[en] = 0; bad_devices(0x10, e, en + 1);
    en = entry(e, 0x41, 0); en += entry(e + en, 4, 0); bad_devices(0x40, e, en);
    table(p, "IVRS", 104);
    en = entry(e, 3, 1); hd(p + 48, 0x10, e, en);
    en = entry(e, 4, 2); hd(p + 76, 0x10, e, en); finish(p, 104); ivrs_bad(p, 104);
}

static void test_hid(void) {
    uint8_t storage[1025], *p = storage + 1, e[300], uid[255];
    for (unsigned i = 0; i < sizeof(uid); ++i) uid[i] = (uint8_t)i;
    const struct { uint8_t type, length; int result; } cases[] = {
        {0, 0, 0}, {1, 1, 0}, {1, 3, 0}, {1, 255, 0}, {2, 0, 0},
        {2, 2, 0}, {2, 255, 0}, {3, 0, -2}, {255, 3, -2}
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        uint32_t en = hid(e, cases[i].type, uid, cases[i].length);
        uint32_t n = ivrs(p, 0x40, e, en), c = 0;
        CHECK(x86_ivrs_validate(p, n) == cases[i].result);
        x86_ivrs_block_t b = block_expect(p, n, &c, 0, n); c = 0;
        x86_ivrs_device_t d = device_expect(&b, &c, 0, en);
        CHECK(d.type == 0xf0 && d.device_id == 0x5678 && d.flags == 0x69 && d.length == en);
        CHECK(d.hid == UINT64_C(0x3032303049444d41) && d.cid == UINT64_C(0x313032305446534d));
        CHECK(d.uid_type == cases[i].type && d.uid_length == cases[i].length);
        CHECK(d.uid == b.entries + 22 && memcmp(d.uid, uid, d.uid_length) == 0);
        CHECK(d.known == (cases[i].result == 0));
        for (uint32_t cut = 1; cut < en; ++cut) bad_devices(0x40, e, cut);
        bad_devices(0x10, e, en); bad_devices(0x11, e, en);
    }
    uint32_t en = hid(e, 0, uid, 1); bad_devices(0x40, e, en);
    en = hid(e, 1, NULL, 0); bad_devices(0x40, e, en);
    const uint8_t text[] = {'A', 'B'};
    en = hid(e, 2, text, sizeof(text)); uint32_t n = ivrs(p, 0x40, e, en);
    CHECK(x86_ivrs_validate(p, n) == 0);
    uint32_t c = 0; x86_ivrs_block_t b = block_expect(p, n, &c, 0, n);
    c = 0; x86_ivrs_device_t d = device_expect(&b, &c, 0, en);
    CHECK(d.uid_length == 2 && d.uid[0] == 'A' && d.uid[1] == 'B');
}

static void test_ivmd_unknown(void) {
    uint8_t storage[257], *p = storage + 1;
    for (uint8_t type = 0x20; type <= 0x22; ++type) {
        table(p, "IVRS", 80); p[48] = type; p[49] = 0xf3; put16(p + 50, 32);
        put16(p + 52, 0x1234); put16(p + 54, 0xbeef); put16(p + 56, 0x7654);
        put64(p + 64, UINT64_C(0x123456789abcdef0)); put64(p + 72, 0x123456789);
        finish(p, 80); CHECK(x86_ivrs_validate(p, 80) == 0);
        uint32_t c = 0; x86_ivrs_block_t b = block_expect(p, 80, &c, 0, 80);
        CHECK(b.type == type && b.flags == 0xf3 && b.device_id == 0x1234 && b.length == 32);
        CHECK(b.auxiliary == 0xbeef && b.segment == 0x7654);
        CHECK(b.memory_start == UINT64_C(0x123456789abcdef0) && b.memory_length == UINT64_C(0x123456789));
        CHECK(b.base == 0 && b.efr == 0 && b.efr2 == 0 && b.attributes == 0 && b.info == 0);
        CHECK(b.entries == NULL && b.entries_length == 0 && b.capability_offset == 0);
        c = 0; device_expect(&b, &c, 1, 0);
        put64(p + 64, UINT64_MAX - 10); put64(p + 72, 10); finish(p, 80);
        CHECK(x86_ivrs_validate(p, 80) == 0);
        put64(p + 72, 11); finish(p, 80); ivrs_bad(p, 80);
        put64(p + 64, UINT64_MAX); put64(p + 72, 0); finish(p, 80);
        CHECK(x86_ivrs_validate(p, 80) == 0);
        for (uint32_t h = 6; h < 32; ++h) {
            table(p, "IVRS", 48 + h); p[48] = type; put16(p + 50, (uint16_t)h);
            finish(p, 48 + h); ivrs_bad(p, 48 + h);
        }
    }
    table(p, "IVRS", 55); p[48] = 0x99; p[49] = 0x73;
    put16(p + 50, 7); put16(p + 52, 0x2468); p[54] = 0xff; finish(p, 55);
    CHECK(x86_ivrs_validate(p, 55) == -2);
    uint32_t c = 0; x86_ivrs_block_t b = block_expect(p, 55, &c, 0, 55);
    CHECK(b.type == 0x99 && b.flags == 0x73 && b.device_id == 0x2468 && b.length == 7);
    CHECK(b.capability_offset == 0 && b.segment == 0 && b.info == 0 && b.auxiliary == 0);
    CHECK(b.attributes == 0 && b.base == 0 && b.efr == 0 && b.efr2 == 0);
    CHECK(b.memory_start == 0 && b.memory_length == 0 && b.entries == NULL && b.entries_length == 0);
    table(p, "IVRS", 54); p[48] = 0x99; put16(p + 50, 6); finish(p, 54);
    CHECK(x86_ivrs_validate(p, 54) == -2);
    for (uint16_t bad = 0; bad < 6; ++bad) { put16(p + 50, bad); finish(p, 54); ivrs_bad(p, 54); }
    put16(p + 50, 7); finish(p, 54); ivrs_bad(p, 54);
    put16(p + 50, 0xffff); finish(p, 54); ivrs_bad(p, 54);
    for (uint32_t tail = 1; tail < 6; ++tail) { table(p, "IVRS", 48 + tail); ivrs_bad(p, 48 + tail); }
}

static uint32_t vf_image(uint8_t *p, uint32_t bus, uint32_t dev, uint32_t fn,
        uint16_t vendor, uint16_t product, uint32_t n) {
    memset(p, 0, 28 + n); put32(p, bus); put32(p + 4, dev); put32(p + 8, fn);
    put16(p + 12, vendor); put16(p + 14, product); put16(p + 16, 0x1a2b);
    put16(p + 18, 0xc3d4); put32(p + 20, 0xabcdef01); put32(p + 24, n);
    for (uint32_t i = 0; i < n; ++i) p[28 + i] = (uint8_t)(i + 0x37);
    return 28 + n;
}
static x86_vfct_image_t image_expect(const uint8_t *p, uint32_t n,
        uint32_t *c, int result, uint32_t next) {
    x86_vfct_image_t out, before;
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_vfct_next_image(p, n, c, &out) == result); CHECK(*c == next);
    if (result != 0) CHECK(memcmp(&out, &before, sizeof(out)) == 0);
    return out;
}
static x86_vfct_image_t find_expect(const uint8_t *p, uint32_t n,
        uint32_t bus, uint32_t dev, uint32_t fn, uint16_t vendor, uint16_t product, int result) {
    x86_vfct_image_t out, before;
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_vfct_find_image(p, n, bus, dev, fn, vendor, product, &out) == result);
    if (result != 0) CHECK(memcmp(&out, &before, sizeof(out)) == 0);
    return out;
}
static void vfct_bad(const uint8_t *p, uint32_t n) {
    CHECK(x86_vfct_validate(p, n) == -1);
    uint32_t c = 0; image_expect(p, n, &c, -1, 0);
    find_expect(p, n, 7, 8, 1, 0x1002, 0x150e, -1);
}
static uint32_t vfct_one(uint8_t *p, uint32_t size) {
    uint32_t n = 76 + 28 + size; table(p, "VFCT", n); put32(p + 52, 76);
    vf_image(p + 76, 7, 8, 1, 0x1002, 0x150e, size); finish(p, n); return n;
}
static void test_vfct(void) {
    uint8_t storage[1025], *p = storage + 1;
    table(p, "VFCT", 76); CHECK(x86_vfct_validate(p, 76) == 0);
    uint32_t c = 0; image_expect(p, 76, &c, 1, 0);
    find_expect(p, 76, 7, 8, 1, 0x1002, 0x150e, -2);
    c = 76; image_expect(p, 76, &c, -1, 76);
    put32(p + 52, 76); finish(p, 76); c = 0;
    CHECK(x86_vfct_validate(p, 76) == 0); image_expect(p, 76, &c, 1, 0);
    c = 76; image_expect(p, 76, &c, 1, 76);
    put32(p + 52, 0); put32(p + 56, 76); finish(p, 76); c = 0;
    CHECK(x86_vfct_validate(p, 76) == 0); image_expect(p, 76, &c, 1, 0);
    uint32_t n = vfct_one(p, 3); CHECK(x86_vfct_validate(p, n) == 0); c = 0;
    x86_vfct_image_t im = image_expect(p, n, &c, 0, n);
    CHECK(im.offset == 76 && im.bus == 7 && im.device == 8 && im.function == 1);
    CHECK(im.vendor == 0x1002 && im.product == 0x150e && im.subvendor == 0x1a2b && im.subsystem == 0xc3d4);
    CHECK(im.revision == 0xabcdef01 && im.length == 3 && im.data == p + 104 && im.data[2] == 0x39);
    image_expect(p, n, &c, 1, n);
    im = find_expect(p, n, 7, 8, 1, 0x1002, 0x150e, 0); CHECK(im.offset == 76);
    find_expect(p, n, 0, 8, 1, 0x1002, 0x150e, -2);
    find_expect(p, n, 7, 9, 1, 0x1002, 0x150e, -2);
    find_expect(p, n, 7, 8, 2, 0x1002, 0x150e, -2);
    find_expect(p, n, 7, 8, 1, 0x1003, 0x150e, -2);
    find_expect(p, n, 7, 8, 1, 0x1002, 0x150f, -2);
    const uint32_t bad_c[] = {1, 75, 77, 104, n - 1, n + 1, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(bad_c) / sizeof(bad_c[0]); ++i) {
        c = bad_c[i]; image_expect(p, n, &c, -1, bad_c[i]);
    }
    put32(p + 76, 0x10203040); put32(p + 80, 0x50607080); put32(p + 84, 0x90a0b0c0); finish(p, n);
    im = find_expect(p, n, 0x10203040, 0x50607080, 0x90a0b0c0, 0x1002, 0x150e, 0);
    CHECK(im.bus == 0x10203040 && im.device == 0x50607080 && im.function == 0x90a0b0c0);
    n = vfct_one(p, 0); CHECK(x86_vfct_validate(p, n) == 0); c = 0;
    im = image_expect(p, n, &c, 0, n); CHECK(im.length == 0 && im.data == p + n);
    image_expect(p, n, &c, 1, n); find_expect(p, n, 7, 8, 1, 0x1002, 0x150e, -2);
    table(p, "VFCT", 166); put32(p + 52, 76);
    vf_image(p + 76, 7, 8, 1, 0x1002, 0x150e, 0);
    vf_image(p + 104, 7, 8, 1, 0x1002, 0x150e, 3);
    vf_image(p + 135, 9, 8, 1, 0x1002, 0x150e, 3); finish(p, 166);
    CHECK(x86_vfct_validate(p, 166) == 0); c = 0;
    im = image_expect(p, 166, &c, 0, 104); CHECK(im.length == 0);
    im = image_expect(p, 166, &c, 0, 135); CHECK(im.length == 3 && im.offset == 104);
    image_expect(p, 166, &c, 0, 166); image_expect(p, 166, &c, 1, 166);
    im = find_expect(p, 166, 7, 8, 1, 0x1002, 0x150e, 0); CHECK(im.offset == 104);
    put32(p + 135, 7); finish(p, 166);
    CHECK(x86_vfct_validate(p, 166) == 0); find_expect(p, 166, 7, 8, 1, 0x1002, 0x150e, -1);
    put32(p + 159, UINT32_MAX); finish(p, 166); vfct_bad(p, 166);
    for (unsigned order = 0; order < 2; ++order) {
        table(p, "VFCT", 138);
        vf_image(p + 76, 7, 8, 1, 0x1002, 0x150e, 3);
        vf_image(p + 107, 7, 8, 1, 0x1002, 0x150e, 3);
        uint32_t vb = order ? 107 : 76, lib = order ? 76 : 107;
        put32(p + 52, vb); put32(p + 56, lib); finish(p, 138);
        CHECK(x86_vfct_validate(p, 138) == 0); c = 0;
        im = image_expect(p, 138, &c, 0, order ? 138 : 107); CHECK(im.offset == vb);
        image_expect(p, 138, &c, 1, c);
        im = find_expect(p, 138, 7, 8, 1, 0x1002, 0x150e, 0); CHECK(im.offset == vb);
        c = lib; image_expect(p, 138, &c, order ? -1 : 1, lib);
        put32(p + lib + 24, 4); finish(p, 138); vfct_bad(p, 138);
    }
    n = vfct_one(p, 3); put32(p + 52, 0); put32(p + 56, 76); finish(p, n);
    CHECK(x86_vfct_validate(p, n) == 0); c = 0; image_expect(p, n, &c, 1, 0);
    find_expect(p, n, 7, 8, 1, 0x1002, 0x150e, -2);
    table(p, "VFCT", 108); put32(p + 52, 80);
    vf_image(p + 80, 7, 8, 1, 0x1002, 0x150e, 0); finish(p, 108);
    CHECK(x86_vfct_validate(p, 108) == 0); c = 0; image_expect(p, 108, &c, 0, 108);
    const uint32_t offsets[] = {1, 75, 108, UINT32_MAX};
    for (unsigned field = 52; field <= 56; field += 4) {
        for (unsigned i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
            n = vfct_one(p, 3); put32(p + field, offsets[i]); finish(p, n); vfct_bad(p, n);
        }
    }
    n = vfct_one(p, 3); put32(p + 56, 76); finish(p, n); vfct_bad(p, n);
    for (uint32_t tail = 1; tail < 28; ++tail) {
        table(p, "VFCT", 76 + tail); put32(p + 52, 76); finish(p, 76 + tail); vfct_bad(p, 76 + tail);
    }
    n = vfct_one(p, 3); put32(p + 100, UINT32_MAX); finish(p, n); vfct_bad(p, n);
    n = vfct_one(p, 3); finish(p, n - 1); vfct_bad(p, n - 1);
}

static void atom_build(uint8_t *p, uint32_t n, uint16_t off, uint16_t size, const char *sig) {
    memset(p, 0, n); p[0] = 0x55; p[1] = 0xaa; put16(p + 0x48, off);
    put16(p + off, size); p[off + 2] = 3; p[off + 3] = 7; memcpy(p + off + 4, sig, 4);
}
static void atom_expect(const uint8_t *p, uint32_t n, int result, uint32_t off, uint16_t size) {
    x86_atom_rom_t out, before;
    memset(&out, 0xa5, sizeof(out)); memcpy(&before, &out, sizeof(out));
    CHECK(x86_atom_rom_validate(p, n, &out) == result);
    if (result == 0) {
        CHECK(out.header_offset == off && out.header_size == size);
        CHECK(out.format_revision == 3 && out.content_revision == 7);
    } else CHECK(memcmp(&out, &before, sizeof(out)) == 0);
}
static void test_atom(void) {
    uint8_t storage[257], *p = storage + 1;
    atom_build(p, 128, 75, 8, "ATOM"); atom_expect(p, 128, 0, 75, 8);
    atom_build(p, 83, 75, 8, "MOTA"); atom_expect(p, 83, 0, 75, 8);
    atom_expect(p, 82, -1, 0, 0);
    atom_build(p, 128, 75, 53, "ATOM"); atom_expect(p, 128, 0, 75, 53);
    put16(p + 75, 54); atom_expect(p, 128, -1, 0, 0);
    for (uint16_t size = 0; size < 8; ++size) {
        atom_build(p, 128, 75, size, "ATOM"); atom_expect(p, 128, -1, 0, 0);
    }
    const uint16_t bad_off[] = {0, 121, 128, 129, 0xffff};
    for (unsigned i = 0; i < sizeof(bad_off) / sizeof(bad_off[0]); ++i) {
        atom_build(p, 128, 75, 8, "ATOM"); put16(p + 0x48, bad_off[i]); atom_expect(p, 128, -1, 0, 0);
    }
    atom_build(p, 128, 120, 8, "ATOM"); atom_expect(p, 128, 0, 120, 8);
    atom_build(p, 74, 32, 8, "ATOM"); atom_expect(p, 74, 0, 32, 8);
    atom_build(p, 74, 3, 8, "MOTA"); atom_expect(p, 74, 0, 3, 8);
    for (unsigned i = 0; i < 2; ++i) {
        atom_build(p, 128, 75, 8, "ATOM"); p[i] ^= 1; atom_expect(p, 128, -1, 0, 0);
    }
    for (unsigned i = 0; i < 4; ++i) {
        atom_build(p, 128, 75, 8, "ATOM"); p[79 + i] ^= 1; atom_expect(p, 128, -1, 0, 0);
    }
    atom_expect(NULL, 128, -1, 0, 0);
    CHECK(x86_atom_rom_validate(p, 128, NULL) == -1);
    uint32_t large_n = 0xffffu + 0xffffu;
    uint8_t *allocation = malloc(large_n + 1); CHECK(allocation != NULL);
    uint8_t *large = allocation + 1;
    atom_build(large, large_n, 0xffff, 0xffff, "MOTA");
    atom_expect(large, large_n, 0, 0xffff, 0xffff);
    atom_expect(large, large_n - 1, -1, 0, 0); free(allocation);
}

static void test_bounds_and_null(void) {
    uint8_t p[256], e[32]; uint32_t en = entry(e, 2, 1), n = ivrs(p, 0x10, e, en);
    for (uint32_t cut = 0; cut < n; ++cut) {
        uint8_t *a = malloc(cut + 1); CHECK(a != NULL);
        uint8_t *short_p = a + 1; memcpy(short_p, p, cut); ivrs_bad(short_p, cut); free(a);
    }
    ivrs_bad(NULL, 48); ivrs_bad(p, 65537); ivrs_bad(p, UINT32_MAX);
    p[0] ^= 1; finish(p, n); ivrs_bad(p, n);
    n = ivrs(p, 0x10, e, en); p[n - 1] ^= 1; ivrs_bad(p, n);
    n = ivrs(p, 0x10, e, en); put32(p + 4, n + 1); ivrs_bad(p, n);
    table(p, "IVRS", 47); ivrs_bad(p, 47);
    table(p, "IVRS", 48); CHECK(x86_ivrs_validate(p, 48) == 0);
    uint32_t c = 0; block_expect(p, 48, &c, 1, 0); c = 48; block_expect(p, 48, &c, 1, 48);
    x86_ivrs_block_t b, before; memset(&b, 0xa5, sizeof(b)); memcpy(&before, &b, sizeof(b));
    CHECK(x86_ivrs_next_block(p, 48, NULL, &b) == -1); CHECK(memcmp(&b, &before, sizeof(b)) == 0);
    c = 0; CHECK(x86_ivrs_next_block(p, 48, &c, NULL) == -1 && c == 0);
    n = ivrs(p, 0x10, e, en); b = block_expect(p, n, &c, 0, n);
    x86_ivrs_device_t d, db; memset(&d, 0xa5, sizeof(d)); memcpy(&db, &d, sizeof(d)); c = 0;
    CHECK(x86_ivrs_next_device(NULL, &c, &d) == -1 && c == 0);
    CHECK(memcmp(&d, &db, sizeof(d)) == 0);
    CHECK(x86_ivrs_next_device(&b, NULL, &d) == -1); CHECK(memcmp(&d, &db, sizeof(d)) == 0);
    CHECK(x86_ivrs_next_device(&b, &c, NULL) == -1 && c == 0);
    b.entries = NULL; device_expect(&b, &c, -1, 0);
    b.entries = e; b.entries_length = X86_ACPI_TABLE_MAX_BYTES + 1; device_expect(&b, &c, -1, 0);
    b.entries_length = en; b.length = hd_size(b.type) - 1; device_expect(&b, &c, -1, 0);
    n = vfct_one(p, 3);
    for (uint32_t cut = 0; cut < n; ++cut) {
        uint8_t *a = malloc(cut + 1); CHECK(a != NULL);
        uint8_t *short_p = a + 1; memcpy(short_p, p, cut); vfct_bad(short_p, cut); free(a);
    }
    vfct_bad(NULL, 76); vfct_bad(p, 65537); vfct_bad(p, UINT32_MAX);
    p[0] ^= 1; finish(p, n); vfct_bad(p, n);
    n = vfct_one(p, 3); p[n - 1] ^= 1; vfct_bad(p, n);
    n = vfct_one(p, 3); put32(p + 4, n + 1); vfct_bad(p, n);
    table(p, "VFCT", 75); vfct_bad(p, 75);
    n = vfct_one(p, 3); x86_vfct_image_t im, imb;
    memset(&im, 0xa5, sizeof(im)); memcpy(&imb, &im, sizeof(im)); c = 0;
    CHECK(x86_vfct_next_image(p, n, NULL, &im) == -1); CHECK(memcmp(&im, &imb, sizeof(im)) == 0);
    CHECK(x86_vfct_next_image(p, n, &c, NULL) == -1 && c == 0);
    CHECK(x86_vfct_find_image(p, n, 7, 8, 1, 0x1002, 0x150e, NULL) == -1);
    atom_build(p, 83, 75, 8, "ATOM");
    for (uint32_t cut = 0; cut < 83; ++cut) {
        uint8_t *a = malloc(cut + 1); CHECK(a != NULL);
        uint8_t *short_p = a + 1; memcpy(short_p, p, cut); atom_expect(short_p, cut, -1, 0, 0); free(a);
    }
    uint8_t *a = malloc(65537); CHECK(a != NULL); uint8_t *large = a + 1;
    table(large, "IVRS", 65536); hd(large + 48, 0x10, NULL, 0);
    put16(large + 50, 65536 - 48); finish(large, 65536);
    CHECK(x86_ivrs_validate(large, 65536) == 0); c = 0;
    b = block_expect(large, 65536, &c, 0, 65536); CHECK(b.entries_length == 65536 - 72);
    large[65535] ^= 1; ivrs_bad(large, 65536);
    table(large, "VFCT", 65536); put32(large + 52, 76);
    vf_image(large + 76, 7, 8, 1, 0x1002, 0x150e, 65536 - 104); finish(large, 65536);
    CHECK(x86_vfct_validate(large, 65536) == 0); c = 0;
    im = image_expect(large, 65536, &c, 0, 65536); CHECK(im.length == 65536 - 104);
    find_expect(large, 65536, 7, 8, 1, 0x1002, 0x150e, 0);
    large[65535] ^= 1; vfct_bad(large, 65536); free(a);
}

static uint32_t random_state = 0x71a905d3;
static uint32_t random32(void) {
    random_state ^= random_state << 13; random_state ^= random_state >> 17;
    random_state ^= random_state << 5; return random_state;
}
static void test_mutations(void) {
    uint8_t seed[256], e[32];
    for (unsigned i = 0; i < 1000; ++i) {
        uint32_t n;
        if (i & 1) { uint32_t en = hid(e, 2, (const uint8_t *)"AB", 2); n = ivrs(seed, 0x40, e, en); }
        else n = vfct_one(seed, 3);
        seed[random32() % n] ^= (uint8_t)(1u << (random32() % 8)); finish(seed, n);
        uint8_t *a = malloc(n + 1); CHECK(a != NULL); uint8_t *p = a + 1; memcpy(p, seed, n);
        uint32_t c = 0;
        if (i & 1) {
            int result = x86_ivrs_validate(p, n); CHECK(result == 0 || result == -1 || result == -2);
            if (result == -1) block_expect(p, n, &c, -1, 0);
            else {
                while (c < n) {
                    x86_ivrs_block_t b = block_expect(p, n, &c, 0, n);
                    uint32_t dc = 0;
                    while (dc < b.entries_length) {
                        x86_ivrs_device_t d; uint32_t old = dc;
                        CHECK(x86_ivrs_next_device(&b, &dc, &d) == 0);
                        CHECK(dc > old && dc <= b.entries_length && dc - old == d.length);
                    }
                }
                block_expect(p, n, &c, 1, n);
            }
        } else {
            int result = x86_vfct_validate(p, n); CHECK(result == 0 || result == -1);
            if (result == -1) image_expect(p, n, &c, -1, 0);
            else {
                x86_vfct_image_t im; int r = x86_vfct_next_image(p, n, &c, &im);
                CHECK(r == 0 || r == 1);
                if (r == 0) { CHECK(c <= n && c > im.offset); image_expect(p, n, &c, 1, c); }
            }
        }
        free(a);
    }
}
int main(void) {
    test_ivhd(); test_devices(); test_hid(); test_ivmd_unknown(); test_vfct();
    test_atom(); test_bounds_and_null(); test_mutations();
    printf("PASS: %u assertions, synthetic IVRS/VFCT/ATOM bounds and atomic outputs\n", checks);
    return 0;
}
'''

HEADER_CHECK = r'''
#include <x86_acpi_tables.h>
#include <x86_acpi_tables.h>
#include <stddef.h>
_Static_assert(X86_ACPI_TABLE_MAX_BYTES == 65536u, "shared table bound");
_Static_assert(sizeof(((x86_ivrs_block_t *)0)->base) == 8, "64-bit hardware base");
_Static_assert(sizeof(((x86_ivrs_device_t *)0)->hid) == 8, "raw HID");
_Static_assert(sizeof(((x86_vfct_image_t *)0)->bus) == 4, "raw BDF field");
_Static_assert(sizeof(x86_atom_rom_t) == 8, "ROM metadata");
int (*const ivrs_validate_api)(const uint8_t *, uint32_t) = x86_ivrs_validate;
int (*const ivrs_block_api)(const uint8_t *, uint32_t, uint32_t *, x86_ivrs_block_t *) = x86_ivrs_next_block;
int (*const ivrs_device_api)(const x86_ivrs_block_t *, uint32_t *, x86_ivrs_device_t *) = x86_ivrs_next_device;
int (*const vfct_validate_api)(const uint8_t *, uint32_t) = x86_vfct_validate;
int (*const vfct_next_api)(const uint8_t *, uint32_t, uint32_t *, x86_vfct_image_t *) = x86_vfct_next_image;
int (*const vfct_find_api)(const uint8_t *, uint32_t, uint32_t, uint32_t, uint32_t,
                         uint16_t, uint16_t, x86_vfct_image_t *) = x86_vfct_find_image;
int (*const atom_api)(const uint8_t *, uint32_t, x86_atom_rom_t *) = x86_atom_rom_validate;
'''


def main():
    cc = shlex.split(os.environ.get("CC", "clang"))
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    common = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-I", str(INCLUDE)]
    env = os.environ.copy()
    env["ASAN_OPTIONS"] = env.get("ASAN_OPTIONS", "") + ":abort_on_error=1"
    env["UBSAN_OPTIONS"] = env.get("UBSAN_OPTIONS", "") + ":halt_on_error=1:print_stacktrace=1"
    with tempfile.TemporaryDirectory(prefix="ewokos-acpi-tables-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        header_check = root / "header_check.c"
        harness.write_text(HARNESS)
        header_check.write_text(HEADER_CHECK)
        for optimization in ("-O0", "-O2"):
            binary = root / ("test" + optimization[1:])
            subprocess.run(cc + common + [optimization, "-g", "-fno-omit-frame-pointer",
                           "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                           *(str(source) for source in SOURCES), str(harness), "-o", str(binary)],
                           check=True, timeout=60)
            print(f"Host {optimization}: full production acpi_tables.c + acpi_parse.c, ASan + UBSan", flush=True)
            subprocess.run([str(binary)], check=True, env=env, timeout=60)
            for target in ("x86_64-none-elf", "aarch64-none-elf"):
                for source in (*SOURCES, header_check):
                    output = root / f"{target}-{optimization[1:]}-{source.stem}.o"
                    subprocess.run(clang + common + ["-target", target, optimization,
                                   "-ffreestanding", "-fno-builtin", "-Wconversion", "-Wshadow",
                                   "-Wstrict-prototypes", "-c", str(source), "-o", str(output)],
                                   check=True, timeout=60)
                print(f"PASS: {target} {optimization}, both production sources + real headers", flush=True)
    print("Synthetic host validation only; no kernel/QEMU/hardware or DMA/GPU claims.")


if __name__ == "__main__":
    main()
