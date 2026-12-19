#!/usr/bin/env python3
"""Full production acpiinfo and both parsers; only syscall/FS/malloc are mocked."""
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
CLI = BOARD / "system/drivers/acpiinfo/acpiinfo.c"
PARSERS = [BOARD / "kernel/bsp/acpi_parse.c", BOARD / "kernel/bsp/acpi_tables.c"]
HEADERS = [BOARD / "include" / name for name in
           ("x86_acpi.h", "x86_acpi_tables.h", "x86_platform.h")]
LIBC = REPO / "system/basic/libc/libewoksys/include"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"
KERNEL = REPO / "kernel/kernel/include"
ARCH = REPO / "kernel/platform/x86/arch/common/include"
SDK = REPO / "system/build_x86/strix.halo"

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <x86_acpi_tables.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

int acpiinfo_main(int argc, char **argv);
#define LIMIT X86_ACPI_TABLE_MAX_BYTES
#define CAPTURE_SIZE (2u * 1024u * 1024u)
static uint8_t table[LIMIT], original[LIMIT], file_bytes[LIMIT];
static uint32_t size, selected_table, query_length, fetch_length;
static int fail_call, query_mutation, fetch_mutation, allocation_failure;
static int existing_file, open_error, close_error, write_error, zero_write;
static int oversize_write, always_eintr, interrupted_writes;
static size_t short_write, file_size, allocated_size;
static void *allocation;
static unsigned calls, allocs, frees, successful_allocs, opens, writes, closes;
static unsigned opened, forbidden_operations, cases;
static int fd_live;
static char output[CAPTURE_SIZE];
static char *ivrs[] = {"acpiinfo", "IVRS", NULL};
static char *vfct[] = {"acpiinfo", "VFCT", NULL};
static char *ivrs_out[] = {"acpiinfo", "IVRS", "new.raw", NULL};
static char *vfct_out[] = {"acpiinfo", "VFCT", "new.raw", NULL};

static void put16(uint8_t *p, uint16_t value) {
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
}
static void put32(uint8_t *p, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8 * i));
}
static void put64(uint8_t *p, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i) p[i] = (uint8_t)(value >> (8 * i));
}
static void seal(void) {
    put32(table + 4, size);
    table[9] = 0;
    uint8_t sum = 0;
    for (uint32_t i = 0; i < size; ++i) sum = (uint8_t)(sum + table[i]);
    table[9] = (uint8_t)(0u - sum);
    memcpy(original, table, sizeof(table));
    query_length = fetch_length = size;
}
static void observers(void) {
    assert(!allocation && !fd_live);
    calls = allocs = frees = successful_allocs = opens = writes = closes = opened = 0;
    forbidden_operations = 0;
    output[0] = 0;
}
static void fixture(const char *signature, uint32_t length) {
    observers();
    memset(table, 0, sizeof(table));
    memset(file_bytes, 0, sizeof(file_bytes));
    memcpy(table, signature, 4);
    table[8] = 1;
    size = length;
    selected_table = strcmp(signature, "IVRS") == 0 ? X86_ACPI_TABLE_IVRS : X86_ACPI_TABLE_VFCT;
    fail_call = query_mutation = fetch_mutation = allocation_failure = 0;
    existing_file = open_error = close_error = write_error = zero_write = 0;
    oversize_write = always_eintr = interrupted_writes = 0;
    short_write = file_size = allocated_size = 0;
    seal();
}
static uint32_t block(uint8_t type, uint32_t length) {
    uint32_t off = size;
    assert(size + length <= LIMIT);
    table[off] = type;
    table[off + 1] = 0x11;
    put16(table + off + 2, (uint16_t)length);
    put16(table + off + 4, 0x0002);
    if (type == 0x10 || type == 0x11 || type == 0x40) {
        put16(table + off + 6, 0x40);
        put64(table + off + 8, UINT64_C(0x123400000));
        put16(table + off + 16, 7);
        put16(table + off + 18, 0x22);
        put32(table + off + 20, 0x12345678);
        if (type != 0x10) {
            put64(table + off + 24, UINT64_C(0x1020304050607080));
            put64(table + off + 32, UINT64_C(0x8877665544332211));
        }
    } else if (type >= 0x20 && type <= 0x22) {
        put16(table + off + 6, 0x123);
        put16(table + off + 8, 7);
        put64(table + off + 16, UINT64_C(0x900000000));
        put64(table + off + 24, 0x2000);
    }
    size += length;
    return off;
}
static void device(uint8_t type, uint16_t id, uint16_t used_id) {
    uint32_t n = 4u << (type >> 6);
    assert(size + n <= LIMIT);
    uint8_t *p = table + size;
    p[0] = type; put16(p + 1, id); p[3] = 0x24;
    if (type == 0x42 || type == 0x43 || type == 0x48) put16(p + 5, used_id);
    if (type == 0x46 || type == 0x47) put32(p + 4, 0x23456789);
    if (type == 0x48) { p[4] = 7; p[7] = 1; }
    size += n;
}
static void hid(const char *name, const char *cid, uint16_t id,
        uint8_t uid_type, const uint8_t *uid, uint8_t n) {
    uint8_t *p = table + size;
    assert(size + 22u + n <= LIMIT);
    p[0] = 0xf0; put16(p + 1, id); p[3] = 0x25;
    memcpy(p + 4, name, 8); memcpy(p + 12, cid, 8);
    p[20] = uid_type; p[21] = n;
    if (n) memcpy(p + 22, uid, n);
    size += 22u + n;
}
static void known_ivrs(void) {
    static const uint8_t numeric[] = {7, 0, 0xff};
    static const uint8_t string_uid[] = {'A', 0x1b, '\\', '"', 0, 0xff};
    fixture("IVRS", 48);
    uint32_t hd = block(0x40, 40);
    device(2, 0x0102, 0);
    device(3, 0x0200, 0); device(4, 0x02ff, 0);
    device(0x42, 0x0310, 0x0411);
    device(0x43, 0x0320, 0x0422); device(4, 0x032f, 0);
    device(0x46, 0x0340, 0);
    device(0x47, 0x0350, 0); device(4, 0x035f, 0);
    device(0x48, 0x0360, 0x1234);
    hid("MSFT0201", "AMDI0020", 0xa001, 1, numeric, sizeof(numeric));
    hid("AMDI0020", "MSFT0201", 0xa002, 2, string_uid, sizeof(string_uid));
    put16(table + hd + 2, (uint16_t)(size - hd));
    block(0x10, 24); block(0x11, 40);
    block(0x20, 32); block(0x21, 32); block(0x22, 32);
    seal();
    assert(x86_ivrs_validate(table, size) == 0);
}
static uint32_t image(uint32_t bus, uint32_t dev, uint32_t fn,
        uint16_t product, int mota) {
    uint32_t off = size;
    uint8_t *p = table + off;
    put32(p, bus); put32(p + 4, dev); put32(p + 8, fn);
    put16(p + 12, 0x1002); put16(p + 14, product);
    put16(p + 16, 0x1028); put16(p + 18, 0x1234);
    put32(p + 20, 0x10203040); put32(p + 24, 0xa0);
    uint8_t *rom = p + 28;
    rom[0] = 0x55; rom[1] = 0xaa; put16(rom + 0x48, 0x80);
    put16(rom + 0x80, 0x20); rom[0x82] = 2; rom[0x83] = 1;
    memcpy(rom + 0x84, mota ? "MOTA" : "ATOM", 4);
    size += 28 + 0xa0;
    return off;
}
static void known_vfct(void) {
    fixture("VFCT", 76);
    put32(table + 52, 76);
    image(68, 5, 1, 0x150e, 0);
    image(0, 17, 3, 0x164e, 1);
    seal();
    assert(x86_vfct_validate(table, size) == 0);
}

void *test_malloc(size_t n) {
    assert(++allocs == 1 && !allocation && calls == 1 && !opens);
    assert(n == query_length && n >= 36 && n <= LIMIT);
    if (allocation_failure) return NULL;
    allocation = malloc(n);
    assert(allocation);
    memset(allocation, 0xa5, n); /* The API must not require a zeroed payload. */
    allocated_size = n;
    ++successful_allocs;
    return allocation;
}
void test_free(void *p) {
    assert(p && p == allocation && !fd_live);
    ++frees;
    free(p);
    allocation = NULL;
}
static void mutate(x86_acpi_table_request_t *r, int which) {
    if (which == 1) r->reserved = 1;
    if (which == 2) r->table = 0;
    if (which == 3) ++r->capacity;
    if (which == 4) ++r->data;
}
ewokos_addr_t syscall3_raw(int code, ewokos_addr_t a,
        ewokos_addr_t b, ewokos_addr_t c) {
    if (code != SYS_PLATFORM_CTL || a != X86_PLATFORM_ACPI_TABLE_READ) {
        ++forbidden_operations;
        assert(!"PCI/MMIO/mapping/controller/syscall operation attempted");
        return (ewokos_addr_t)-1;
    }
    assert(++calls <= 2 && b && c == sizeof(x86_acpi_table_request_t));
    x86_acpi_table_request_t *r = (void *)(uintptr_t)b;
    assert(r->table == selected_table && r->reserved == 0 && r->length == 0);
    assert(!opens && !writes && !closes);
    if (calls == 1) {
        assert(!allocation && r->capacity == 0 && r->data == 0);
        if (fail_call == 1) return (ewokos_addr_t)-1;
        r->length = query_length;
        mutate(r, query_mutation);
        return 0;
    }
    assert(allocation && r->capacity == allocated_size && r->capacity <= LIMIT);
    assert(r->data == (uint64_t)(uintptr_t)allocation);
    assert(r->data <= UINT64_MAX - r->capacity);
    uintptr_t end = (uintptr_t)allocation + allocated_size;
    assert(end <= b || b + c <= (uintptr_t)allocation); /* Separate request/payload. */
    for (size_t i = 0; i < allocated_size; ++i)
        assert(((uint8_t *)allocation)[i] == 0xa5);
    if (fail_call == 2) return (ewokos_addr_t)-1;
    uint32_t n = fetch_length < size ? fetch_length : size;
    if (n > r->capacity) n = r->capacity;
    memcpy(allocation, table, n);
    r->length = fetch_length;
    mutate(r, fetch_mutation);
    return 0;
}
int test_open(const char *path, int flags, ...) {
    assert(++opens == 1 && calls == 2 && allocation && !fd_live);
    assert(strcmp(path, "new.raw") == 0 || strcmp(path, "bad\n\\path") == 0 || !*path);
    assert(flags == (O_CREAT | O_EXCL | O_WRONLY));
    assert(!(flags & (O_TRUNC | O_APPEND)));
    va_list args; va_start(args, flags);
    int mode = va_arg(args, int); va_end(args);
    assert(mode == 0600);
    if (existing_file || open_error || !*path) {
        errno = existing_file ? EEXIST : EACCES;
        return -1;
    }
    fd_live = 1; ++opened;
    return 123;
}
ssize_t test_write(int fd, const void *p, size_t n) {
    assert(fd == 123 && fd_live && allocation && n > 0 && ++writes <= LIMIT + 64u);
    assert(p == (uint8_t *)allocation + file_size && n == allocated_size - file_size);
    if (always_eintr || interrupted_writes > 0) {
        if (interrupted_writes > 0) --interrupted_writes;
        errno = EINTR; return -1;
    }
    if (write_error && (writes >= (unsigned)write_error)) { errno = EIO; return -1; }
    if (zero_write) return 0;
    if (oversize_write) return (ssize_t)n + 1;
    size_t amount = short_write && short_write < n ? short_write : n;
    memcpy(file_bytes + file_size, p, amount);
    file_size += amount;
    return (ssize_t)amount;
}
int test_close(int fd) {
    assert(fd == 123 && fd_live && ++closes == 1);
    fd_live = 0;
    if (close_error) { errno = EINTR; return -1; }
    return 0;
}
static void run_cli(int argc, char **argv, int wanted, unsigned wanted_calls) {
    assert(fflush(NULL) == 0);
    FILE *capture = tmpfile(); assert(capture);
    int out = dup(STDOUT_FILENO), err = dup(STDERR_FILENO);
    assert(out >= 0 && err >= 0);
    assert(dup2(fileno(capture), STDOUT_FILENO) >= 0);
    assert(dup2(fileno(capture), STDERR_FILENO) >= 0);
    int result = acpiinfo_main(argc, argv);
    assert(fflush(NULL) == 0);
    assert(dup2(out, STDOUT_FILENO) >= 0 && dup2(err, STDERR_FILENO) >= 0);
    assert(close(out) == 0 && close(err) == 0);
    assert(fseek(capture, 0, SEEK_SET) == 0);
    size_t n = fread(output, 1, sizeof(output) - 1, capture);
    assert(feof(capture) && !ferror(capture)); output[n] = 0;
    assert(fclose(capture) == 0);
    if (result != wanted) fprintf(stderr, "result=%d wanted=%d\n%s", result, wanted, output);
    assert(result == wanted && calls == wanted_calls);
    assert(!allocation && !fd_live && frees == successful_allocs && closes == opened);
    assert(!forbidden_operations && memcmp(original, table, sizeof(table)) == 0);
    assert(!strstr(output, "initialization successful") && !strstr(output, "GPU ready"));
    for (size_t i = 0; i < n; ++i) {
        unsigned c = (unsigned char)output[i];
        assert(c == '\n' || (c >= 0x20 && c <= 0x7e));
    }
    ++cases;
}
static void contains(const char *s) { assert(strstr(output, s)); }
static void absent(const char *s) { assert(!strstr(output, s)); }
static void exported(void) {
    assert(opens == 1 && opened == 1 && closes == 1 && file_size == size);
    assert(memcmp(file_bytes, table, size) == 0);
    contains("raw table saved to new file");
    contains("export is not typed-parse or hardware success");
}

static void args_and_api(void) {
    char *bad_count[] = {"acpiinfo", "IVRS", "new.raw", "extra", NULL};
    for (int argc = 0; argc <= 4; ++argc) {
        if (argc == 2 || argc == 3) continue;
        fixture("IVRS", 48); run_cli(argc, bad_count, 1, 0); contains("usage:");
        assert(!allocs && !opens);
    }
    const char *bad[] = {"", "ivrs", "vfct", "MCFG", "IVRS ", " VFCT", "IVRS\n", "--help"};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        for (int argc = 2; argc <= 3; ++argc) {
            char *args[] = {"acpiinfo", (char *)bad[i], "new.raw", NULL};
            fixture("IVRS", 48); run_cli(argc, args, 1, 0); contains("usage:");
        }
    }
    for (int table_kind = 0; table_kind < 2; ++table_kind) {
        char **args = table_kind ? vfct_out : ivrs_out;
        for (int failure = 1; failure <= 2; ++failure) {
            fixture(table_kind ? "VFCT" : "IVRS", table_kind ? 76 : 48);
            fail_call = failure;
            run_cli(3, args, 1, failure); assert(!opens);
            contains(failure == 1 ? "query unavailable" : "fetch failed");
        }
    }
    /* Missing tables and permission denial intentionally share the API's -1. */
    fixture("IVRS", 48); fail_call = 1; run_cli(2, ivrs, 1, 1);
    contains("missing table or root permission required");
    const uint32_t lengths[] = {0, 1, 35, LIMIT + 1, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(lengths) / sizeof(lengths[0]); ++i) {
        fixture("IVRS", 48); query_length = lengths[i];
        run_cli(3, ivrs_out, 1, 1); contains("invalid ACPI query"); assert(!allocs && !opens);
    }
    fixture("IVRS", 48); allocation_failure = 1;
    run_cli(3, ivrs_out, 1, 1); contains("cannot allocate"); assert(allocs == 1 && !opens);
    const uint32_t actual[] = {0, 35, 47, 49, LIMIT + 1, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(actual) / sizeof(actual[0]); ++i) {
        fixture("IVRS", 48); fetch_length = actual[i];
        run_cli(3, ivrs_out, 1, 2); contains("changed immutable ACPI fetch"); assert(!opens);
    }
    for (int stage = 1; stage <= 2; ++stage) {
        for (int mutation = 1; mutation <= 4; ++mutation) {
            fixture("IVRS", 48);
            if (stage == 1) query_mutation = mutation; else fetch_mutation = mutation;
            run_cli(3, ivrs_out, 1, stage); assert(!opens);
        }
    }
    fixture("IVRS", 48); table[10] ^= 1; memcpy(original, table, sizeof(table));
    run_cli(3, ivrs_out, 1, 2); contains("invalid signature/length/checksum"); assert(!opens);
    fixture("IVRS", 48); memcpy(table, "VFCT", 4); seal();
    run_cli(3, ivrs_out, 1, 2); contains("invalid signature/length/checksum"); assert(!opens);
    fixture("IVRS", 48); put32(table + 4, 49); memcpy(original, table, sizeof(table));
    run_cli(3, ivrs_out, 1, 2); contains("invalid signature/length/checksum"); assert(!opens);
    /* Query/fetch agree on truncation but the table's internal length does not. */
    known_vfct(); query_length = fetch_length = size - 1;
    run_cli(3, vfct_out, 1, 2); contains("invalid signature/length/checksum"); assert(!opens);
    /* Two independent query/fetch acquisitions never consume or clear the table. */
    known_ivrs(); run_cli(2, ivrs, 0, 2); assert(!opens);
    observers(); run_cli(2, ivrs, 0, 2); assert(!opens);
}

static void ivrs_diagnostics(void) {
    known_ivrs(); run_cli(2, ivrs, 0, 2);
    contains("acpiinfo: IVRS length=");
    contains("MMIO-base=0x0000000123400000 PCI-segment=0x0007 devid=0x0002 cap-offset=0x0040");
    contains("no MMIO read"); contains("IVMD type=0x20"); contains("IVMD type=0x21"); contains("IVMD type=0x22");
    contains("range-start=0x0000000900000000 range-length=0x0000000000002000");
    contains("device select type=0x02 devid=0x0102"); contains("device range-start"); contains("device range-end");
    contains("alias-select type=0x42 devid=0x0310"); contains("used-id=0x0411 (table value only)");
    contains("alias-range-start"); contains("extended-select"); contains("extended-range-start");
    contains("special type=0x48"); contains("handle=7 variety=1");
    contains("HID=\"MSFT0201\" CID=\"AMDI0020\""); contains("devid=0xa001");
    contains("HID=\"AMDI0020\" CID=\"MSFT0201\""); contains("devid=0xa002");
    contains("uid-type=1 uid-length=3 uid-first-byte=7"); contains("uid-hex=0700ff");
    contains("uid=\"A\\x1b\\\\\\\"\\x00\\xff\""); contains("uid-hex=411b5c2200ff");
    contains("not IOMMU programmability"); assert(!opens);
    fixture("IVRS", 48); block(0x7f, 6); seal();
    assert(x86_ivrs_validate(table, size) == -2);
    run_cli(3, ivrs_out, 1, 2); contains("unsupported content"); contains("unknown IVRS block type=0x7f"); exported();
    fixture("IVRS", 48); uint32_t hd = block(0x40, 40);
    device(0x05, 0x666, 0); put16(table + hd + 2, (uint16_t)(size - hd)); seal();
    run_cli(2, ivrs, 1, 2); contains("device unknown type=0x05 devid=0x0666"); contains("unsupported");
    /* An unsupported UID remains bounded and raw; HID control bytes are escaped too. */
    fixture("IVRS", 48); hd = block(0x40, 40);
    const char bad_hid[8] = {'M', 0x1b, '\\', '"', 0, 'Z', 0x7f, '1'};
    const uint8_t uid[] = {'B', 0x07, 0xff};
    hid(bad_hid, "AMDI0020", 0xbeef, 3, uid, sizeof(uid));
    put16(table + hd + 2, (uint16_t)(size - hd)); seal();
    run_cli(3, ivrs_out, 1, 2); contains("devid=0xbeef"); contains("HID=\"M\\x1b\\\\\\\"\\x00Z\\x7f1\"");
    contains("uid-type=3 uid-length=3"); contains("uid-hex=4207ff"); exported();
    fixture("IVRS", 48); table[48] = 0x10; put16(table + 50, 6); size += 6; seal();
    assert(x86_acpi_table_validate(table, size, "IVRS") == 0 && x86_ivrs_validate(table, size) == -1);
    run_cli(3, ivrs_out, 1, 2); contains("malformed typed structure"); absent("IVHD type="); exported();
    fixture("IVRS", 36); run_cli(3, ivrs_out, 1, 2); contains("malformed typed structure"); exported();
    fixture("IVRS", 48); hd = block(0x10, 24); device(3, 0x10, 0);
    put16(table + hd + 2, (uint16_t)(size - hd)); seal();
    run_cli(2, ivrs, 1, 2); contains("malformed typed structure");
    fixture("IVRS", 48); uint32_t md = block(0x20, 32);
    put64(table + md + 16, UINT64_MAX - 0x1000); seal();
    run_cli(3, ivrs_out, 1, 2); contains("malformed typed structure"); exported();
    /* Exactly 64 KiB is allocatable/exportable; bounded unknown data is not success. */
    fixture("IVRS", 48); block(0x7f, LIMIT - 48); seal();
    run_cli(3, ivrs_out, 1, 2); assert(allocated_size == LIMIT); contains("IVRS length=65536"); exported();
}

static void vfct_diagnostics(void) {
    known_vfct(); run_cli(3, vfct_out, 0, 2); exported();
    contains("acpiinfo: VFCT length=");
    contains("image=0 offset=76 bus=68 device=5 function=1 vendor=0x1002 product=0x150e");
    contains("subvendor=0x1028 subsystem=0x1234 revision=0x10203040 length=160");
    contains("image=1 offset=264 bus=0 device=17 function=3 vendor=0x1002 product=0x164e");
    contains("ATOM structure/signature valid header-offset=128 header-size=32 format-revision=2 content-revision=1");
    contains("VFCT images=2; no image selected or firmware loaded");
    absent("fallback"); absent("GPU ready");
    fixture("VFCT", 76); run_cli(2, vfct, 0, 2);
    contains("VFCT empty table: no VBIOS images; no acceleration evidence"); absent("image=0"); assert(!opens);
    fixture("VFCT", 76); put32(table + 52, 76); seal();
    run_cli(2, vfct, 0, 2); contains("empty table");
    /* LIB1 is not silently selected as a VBIOS/GPU image. */
    fixture("VFCT", 76); put32(table + 56, 76); image(9, 9, 9, 0xffff, 0); seal();
    run_cli(2, vfct, 0, 2); contains("empty table"); absent("image=0");
    for (int invalid = 0; invalid < 5; ++invalid) {
        known_vfct();
        if (invalid == 0) put32(table + 52, 75);
        if (invalid == 1) put32(table + 52, size + 1);
        if (invalid == 2) put32(table + 56, 76);
        if (invalid == 3) put32(table + 76 + 24, UINT32_MAX);
        if (invalid == 4) { --size; }
        seal(); run_cli(3, vfct_out, 1, 2); contains("VFCT malformed typed structure"); exported();
    }
    for (int invalid = 0; invalid < 6; ++invalid) {
        known_vfct(); uint8_t *rom = table + 76 + 28;
        if (invalid == 0) rom[0] = 0;
        if (invalid == 1) memcpy(rom + 0x84, "BAD!", 4);
        if (invalid == 2) put16(rom + 0x48, 0xffff);
        if (invalid == 3) put16(rom + 0x80, 0xffff);
        if (invalid == 4) put16(rom + 0x80, 7);
        if (invalid == 5) put16(rom + 0x48, 0);
        seal(); run_cli(3, vfct_out, 1, 2); contains("ATOM invalid"); contains("image=1"); exported();
    }
    fixture("VFCT", 76); put32(table + 52, 76); size += 28; seal();
    run_cli(2, vfct, 0, 2); contains("VFCT empty record offset=76"); contains("VFCT empty table");
    absent("image=0"); absent("ATOM invalid");
    known_vfct(); uint32_t tail = size; size += 28; seal();
    run_cli(3, vfct_out, 0, 2); contains("VFCT empty record"); contains("VFCT images=2");
    absent("image=2"); absent("ATOM invalid"); exported(); assert(tail + 28 == size);
    fixture("VFCT", 76); put32(table + 52, 76); size += 28;
    image(68, 5, 1, 0x150e, 0x1234); seal();
    run_cli(2, vfct, 0, 2); contains("VFCT empty record offset=76"); contains("image=0 offset=104");
    contains("VFCT images=1"); absent("ATOM invalid");
    table[104 + 28] = 0; seal(); observers();
    run_cli(2, vfct, 1, 2); contains("VFCT empty record"); contains("ATOM invalid");
}

static void export_errors(void) {
    known_ivrs(); interrupted_writes = 3; short_write = 1;
    run_cli(3, ivrs_out, 0, 2); exported(); assert(writes == size + 3);
    known_ivrs(); existing_file = 1; memcpy(file_bytes, "DO NOT TOUCH", 12); file_size = 12;
    run_cli(3, ivrs_out, 1, 2); contains("existing files are never overwritten");
    assert(!writes && !closes && file_size == 12 && memcmp(file_bytes, "DO NOT TOUCH", 12) == 0);
    known_ivrs(); open_error = 1; run_cli(3, ivrs_out, 1, 2); assert(!writes && !closes);
    char *escaped_path[] = {"acpiinfo", "IVRS", "bad\n\\path", NULL};
    known_ivrs(); open_error = 1; run_cli(3, escaped_path, 1, 2); contains("\"bad\\x0a\\\\path\"");
    char *empty_path[] = {"acpiinfo", "IVRS", "", NULL};
    known_ivrs(); run_cli(3, empty_path, 1, 2); assert(!writes && !closes);
    for (int kind = 0; kind < 6; ++kind) {
        known_ivrs();
        if (kind == 0) write_error = 1;
        if (kind == 1) { short_write = 3; write_error = 2; }
        if (kind == 2) zero_write = 1;
        if (kind == 3) oversize_write = 1;
        if (kind == 4) always_eintr = 1;
        if (kind == 5) close_error = 1;
        run_cli(3, ivrs_out, 1, 2);
        assert(opened == 1 && closes == 1); absent("raw table saved");
        if (kind == 4) assert(writes == size + 64u);
        if (kind == 5) contains("close failed"); else contains("raw export incomplete");
    }
    /* Export errors also leave a typed-invalid result nonzero and free resources. */
    fixture("IVRS", 36); close_error = 1; run_cli(3, ivrs_out, 1, 2);
    contains("malformed typed structure"); contains("close failed");
}

static void parser_boundaries(void) {
    for (int kind = 0; kind < 2; ++kind) {
        if (kind) known_vfct(); else known_ivrs();
        for (uint32_t n = 0; n < size; ++n) {
            uint8_t *exact = malloc(n ? n : 1); assert(exact);
            if (n) memcpy(exact, table, n);
            assert(x86_acpi_table_validate(exact, n, kind ? "VFCT" : "IVRS") == -1);
            assert((kind ? x86_vfct_validate(exact, n) : x86_ivrs_validate(exact, n)) == -1);
            free(exact);
        }
    }
    known_ivrs();
    x86_ivrs_block_t b, untouched;
    memset(&b, 0xa5, sizeof(b)); memcpy(&untouched, &b, sizeof(b));
    uint32_t cursor = 49;
    assert(x86_ivrs_next_block(table, size, &cursor, &b) == -1 && cursor == 49);
    assert(memcmp(&b, &untouched, sizeof(b)) == 0);
    cursor = 0; assert(x86_ivrs_next_block(table, size, &cursor, &b) == 0);
    x86_ivrs_device_t d, d_old;
    memset(&d, 0xa5, sizeof(d)); memcpy(&d_old, &d, sizeof(d));
    uint32_t device_cursor = 1;
    assert(x86_ivrs_next_device(&b, &device_cursor, &d) == -1 && device_cursor == 1);
    assert(memcmp(&d, &d_old, sizeof(d)) == 0);
    device_cursor = b.entries_length;
    assert(x86_ivrs_next_device(&b, &device_cursor, &d) == 1);
    assert(memcmp(&d, &d_old, sizeof(d)) == 0);
    cursor = size; memcpy(&untouched, &b, sizeof(b));
    assert(x86_ivrs_next_block(table, size, &cursor, &b) == 1 && cursor == size);
    assert(memcmp(&b, &untouched, sizeof(b)) == 0);
    known_vfct();
    x86_vfct_image_t im, im_old;
    memset(&im, 0xa5, sizeof(im)); memcpy(&im_old, &im, sizeof(im));
    cursor = 77;
    assert(x86_vfct_next_image(table, size, &cursor, &im) == -1 && cursor == 77);
    assert(memcmp(&im, &im_old, sizeof(im)) == 0);
    cursor = size;
    assert(x86_vfct_next_image(table, size, &cursor, &im) == 1);
    assert(memcmp(&im, &im_old, sizeof(im)) == 0);
    x86_atom_rom_t atom, atom_old;
    memset(&atom, 0xa5, sizeof(atom)); memcpy(&atom_old, &atom, sizeof(atom));
    const uint8_t *rom = table + 76 + 28;
    for (uint32_t n = 0; n < 0xa0; ++n) {
        uint8_t *exact = malloc(n ? n : 1); assert(exact);
        if (n) memcpy(exact, rom, n);
        assert(x86_atom_rom_validate(exact, n, &atom) == -1);
        assert(memcmp(&atom, &atom_old, sizeof(atom)) == 0);
        free(exact);
    }
    assert(x86_ivrs_validate(NULL, 0) == -1 && x86_vfct_validate(NULL, 0) == -1);
    assert(x86_acpi_table_validate(NULL, 0, "IVRS") == -1);
}

int main(void) {
    _Static_assert(sizeof(x86_acpi_table_request_t) == 24, "real request ABI");
    _Static_assert(offsetof(x86_acpi_table_request_t, data) == 8, "real data offset");
    _Static_assert(offsetof(x86_acpi_table_request_t, length) == 16, "real length offset");
    _Static_assert(offsetof(x86_acpi_table_request_t, reserved) == 20, "real reserved offset");
    _Static_assert(X86_PLATFORM_ACPI_TABLE_READ == 0x106u, "real read opcode");
    _Static_assert(X86_ACPI_TABLE_IVRS == 1 && X86_ACPI_TABLE_VFCT == 2, "real selectors");
    _Static_assert(LIMIT == 65536, "real bound");
    args_and_api(); ivrs_diagnostics(); vfct_diagnostics(); export_errors(); parser_boundaries();
    assert(!allocation && !fd_live && !forbidden_operations);
    printf("PASS: %u full CLI cases plus exact-size parser boundary checks; immutable acquisitions; no PCI/MMIO/controller operations\n", cases);
    return 0;
}
'''


def checked(command, **kwargs):
    subprocess.run(command, check=True, timeout=120, **kwargs)


def real_link(root):
    """Optional actual EwokOS link: never replace missing SDK archives with mocks."""
    cc = shlex.split(os.environ.get("CROSS_CC", "x86_64-elf-gcc"))
    ld = shlex.split(os.environ.get("CROSS_LD", "x86_64-elf-ld"))
    archives = [SDK / "lib" / name for name in
                ("libewoksys.a", "libc.a", "libgloss.a", "libopenlibm.a")]
    missing = [tool[0] for tool in (cc, ld) if not shutil.which(tool[0])]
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
    for include in (BOARD / "include", SDK / "include"):
        flags += ["-I", str(include)]
    objects = []
    for source in [CLI] + PARSERS:
        obj = root / (source.stem + "-ewok.o")
        checked(cc + flags + ["-c", str(source), "-o", str(obj)])
        objects.append(str(obj))
    checked(ld + ["-Ttext=100"] + objects + ["-o", str(root / "acpiinfo.elf"),
            "-L", str(SDK / "lib"), "--start-group", "-lewoksys", "-lc", "-lgloss",
            "-lopenlibm", "--end-group", libgcc])
    print("PASS: real EWOK_LIBC static link (ELF not executed)", flush=True)
    return True


def run():
    missing = [str(path) for path in [CLI] + PARSERS + HEADERS if not path.is_file()]
    if HEADERS[-1].is_file() and "X86_PLATFORM_ACPI_TABLE_READ" not in HEADERS[-1].read_text():
        missing.append(str(HEADERS[-1]) + ": X86_PLATFORM_ACPI_TABLE_READ")
    if missing:
        print("BLOCKED: production parser/ABI dependencies missing: " + ", ".join(missing))
        print("No weak/replacement parser stubs, QEMU, or hardware tests were used.")
        return 1
    makefile = (CLI.parent / "Makefile").read_text()
    assert "-lbsp" not in makefile and "$(EWOK_LIBC)" in makefile
    assert makefile.index("-I ../../../include") < makefile.index("-I $(BUILD_DIR)/include")
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    warnings = ["-Wall", "-Wextra", "-Werror"]
    env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1:detect_leaks=1",
               UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
    # Darwin's ASan does not support LeakSanitizer; explicit counters still check ownership.
    if os.uname().sysname == "Darwin":
        env["ASAN_OPTIONS"] = "abort_on_error=1:detect_leaks=0"
    with tempfile.TemporaryDirectory(prefix="acpiinfo-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            cross = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                             "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                             "-nostdinc", "-mno-red-zone"] + warnings
            cross += ["-isystem", str(resource / "include")]
            for include in (BOARD / "include", LIBC, EWOKSYS, KERNEL, ARCH):
                cross += ["-I", str(include)]
            for source in [CLI] + PARSERS:
                checked(cross + ["-c", str(source), "-o", str(root / (source.stem + "-x86" + opt + ".o"))])
            print("PASS: full CLI + both parsers x86_64 freestanding, real headers " + opt, flush=True)
            native = clang + ["-std=c99", opt, "-g", "-fno-builtin", "-D_DEFAULT_SOURCE",
                              "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                              "-fno-sanitize-recover=all"] + warnings
            for include in (BOARD / "include", EWOKSYS, KERNEL, ARCH):
                native += ["-I", str(include)]
            cli_obj = root / ("cli" + opt + ".o")
            # Only main and permitted mock boundaries are renamed; real parser symbols stay intact.
            renames = ["-Dmain=acpiinfo_main", "-Dmalloc=test_malloc", "-Dfree=test_free",
                       "-Dopen=test_open", "-Dwrite=test_write", "-Dclose=test_close"]
            checked(native + renames + ["-c", str(CLI), "-o", str(cli_obj)])
            objects = [str(cli_obj)]
            for source in PARSERS:
                obj = root / (source.stem + opt + ".o")
                checked(native + ["-c", str(source), "-o", str(obj)])
                objects.append(str(obj))
            binary = root / ("test" + opt)
            checked(native + [str(harness)] + objects + ["-o", str(binary)])
            print("Run full CLI + both parsers ASan/UBSan " + opt, flush=True)
            checked([str(binary)], env=env)
        linked = real_link(root)
    print("Host checks passed; real EWOK_LIBC link " + ("passed" if linked else "NOT verified") +
          "; kernel integration, QEMU, and hardware acceptance NOT performed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(run())
