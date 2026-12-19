#!/usr/bin/env python3
"""Run complete production ACPI parsers/CLI on external, read-only host tables.

Usage: python3 test_acpi_real_host.py --directory DIR
No firmware fixtures, replacement parsers, remote access, or hardware I/O.
"""
import argparse
import hashlib
import os
from pathlib import Path
import shlex
import struct
import subprocess
import sys
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
CLI = BOARD / "system/drivers/acpiinfo/acpiinfo.c"
PARSERS = (BOARD / "kernel/bsp/acpi_parse.c", BOARD / "kernel/bsp/acpi_tables.c")
LIBC = REPO / "system/basic/libc/libewoksys/include"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"
KERNEL = REPO / "kernel/kernel/include"
ARCH = REPO / "kernel/platform/x86/arch/common/include"
# Identification/expectations only, never firmware data or a personal input path.
REFERENCE = {
    "IVRS": (502, 2, "2c6b630814bf8b4e2adce15c56a21208cc4c60726c0baad7022cb3d7ca29ade4"),
    "VFCT": (17540, 1, "f18cae13f2d4a6e37dbbe4ad2010f3545d6bfd0e70d9eb1064dc30ec91dfb28a"),
    "MCFG": (60, 1, "8b78e1f2270e77c06f5421167e736c2f7fa1955a6e22c13c80ac1fe07ff817cb"),
}

HARNESS = r'''
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <x86_acpi_tables.h>
#include <x86_platform.h>
#include <ewoksys/syscall.h>

int acpiinfo_main(int argc, char **argv);
static const uint8_t *selected;
static uint32_t selected_length, selected_kind;
static unsigned calls, problems;

/* The ONLY mocked boundary. It never supplies typed/decoded parser outputs. */
ewokos_addr_t syscall3_raw(int code, ewokos_addr_t a,
        ewokos_addr_t b, ewokos_addr_t c) {
    assert(code == SYS_PLATFORM_CTL && a == X86_PLATFORM_ACPI_TABLE_READ);
    assert(b && c == sizeof(x86_acpi_table_request_t) && ++calls <= 2);
    x86_acpi_table_request_t *r = (void *)(uintptr_t)b;
    assert(r->table == selected_kind && r->length == 0 && r->reserved == 0);
    x86_acpi_table_request_t before = *r;
    if (calls == 1) {
        assert(r->capacity == 0 && r->data == 0);
    } else {
        assert(r->capacity == selected_length && r->data != 0);
        assert(r->data <= UINTPTR_MAX - r->capacity);
        uintptr_t payload = (uintptr_t)r->data;
        assert(payload + r->capacity <= (uintptr_t)b ||
                (uintptr_t)b + c <= payload);
        memcpy((void *)payload, selected, selected_length);
    }
    r->length = selected_length;
    assert(r->table == before.table && r->capacity == before.capacity &&
            r->data == before.data && r->reserved == before.reserved);
    return 0;
}

static uint8_t *load(const char *directory, const char *name, uint32_t *length) {
    char path[4096];
    int n = snprintf(path, sizeof(path), "%s/%s", directory, name);
    assert(n > 0 && (size_t)n < sizeof(path));
    FILE *f = fopen(path, "rb"); /* External firmware input: read-only. */
    assert(f && fseek(f, 0, SEEK_END) == 0);
    long size = ftell(f);
    assert(size >= 36 && size <= X86_ACPI_TABLE_MAX_BYTES);
    assert(fseek(f, 0, SEEK_SET) == 0);
    uint8_t *data = malloc((size_t)size);
    assert(data && fread(data, 1, (size_t)size, f) == (size_t)size);
    assert(fgetc(f) == EOF && !ferror(f) && fclose(f) == 0);
    *length = (uint32_t)size;
    return data;
}

static void quoted(const uint8_t *p, uint32_t n) {
    putchar('"');
    for (uint32_t i = 0; i < n; ++i) {
        unsigned c = p[i];
        if (c == '\\' || c == '"') printf("\\%c", (int)c);
        else if (c >= 0x20 && c <= 0x7e) putchar((int)c);
        else printf("\\x%02x", c);
    }
    putchar('"');
}
static void id(uint64_t value) {
    uint8_t bytes[8];
    for (unsigned i = 0; i < 8; ++i) bytes[i] = (uint8_t)(value >> (8 * i));
    quoted(bytes, 8);
}
static void check_result(const char *name, int result) {
    printf("DIRECT %s=%d\n", name, result);
    if (result != 0) ++problems;
}

static void mcfg(const uint8_t *data, uint32_t length) {
    x86_pci_ecam_info_t info = {0};
    int result = x86_acpi_parse_mcfg(data, length, &info);
    check_result("x86_acpi_parse_mcfg", result);
    if (result) return;
    printf("DIRECT MCFG regions=%u\n", info.count);
    for (uint32_t i = 0; i < info.count; ++i) {
        const x86_pci_ecam_region_t *r = &info.regions[i];
        printf("DIRECT MCFG region=%u offset=%u base=0x%016llx segment=%u "
                "start-bus=%u end-bus=%u reserved=%u (table only)\n",
                i, 44 + 16 * i, (unsigned long long)r->base, (unsigned)r->segment,
                (unsigned)r->start_bus, (unsigned)r->end_bus, r->reserved);
    }
}

static void ivrs(const uint8_t *data, uint32_t length) {
    int valid = x86_ivrs_validate(data, length);
    check_result("x86_ivrs_validate", valid);
    uint32_t cursor = 0, blocks = 0, devices = 0, hids = 0;
    for (uint32_t step = 0; step <= length; ++step) {
        uint32_t previous = cursor;
        x86_ivrs_block_t b = {0};
        int result = x86_ivrs_next_block(data, length, &cursor, &b);
        printf("DIRECT x86_ivrs_next_block=%d cursor=%u->%u\n", result, previous, cursor);
        if (result != 0) {
            if (result != 1) ++problems;
            printf("DIRECT IVRS blocks=%u devices=%u HID-count=%u\n", blocks, devices, hids);
            return;
        }
        assert(cursor > previous && cursor <= length);
        ++blocks;
        uint32_t offset = cursor - b.length;
        printf("DIRECT IVRS block offset=%u type=0x%02x length=%u "
                "base=0x%016llx segment=%u devid=0x%04x cap=0x%04x "
                "memory-start=0x%016llx memory-length=0x%016llx (no MMIO)\n",
                offset, (unsigned)b.type, b.length, (unsigned long long)b.base,
                (unsigned)b.segment, (unsigned)b.device_id, (unsigned)b.capability_offset,
                (unsigned long long)b.memory_start, (unsigned long long)b.memory_length);
        uint32_t dc = 0;
        for (uint32_t entry = 0; entry <= b.entries_length; ++entry) {
            uint32_t prior = dc;
            x86_ivrs_device_t d = {0};
            result = x86_ivrs_next_device(&b, &dc, &d);
            printf("DIRECT x86_ivrs_next_device=%d block=%u cursor=%u->%u\n",
                    result, offset, prior, dc);
            if (result != 0) {
                if (result != 1) ++problems;
                break;
            }
            assert(dc > prior && dc <= b.entries_length);
            ++devices;
            uint32_t absolute = (uint32_t)(b.entries - data) + prior;
            printf("DIRECT IVRS device offset=%u type=0x%02x length=%u "
                    "devid=0x%04x used-id=0x%04x known=%u",
                    absolute, (unsigned)d.type, d.length, (unsigned)d.device_id,
                    (unsigned)d.used_id, (unsigned)d.known);
            if (d.type == 0xf0) {
                ++hids;
                printf(" HID="); id(d.hid); printf(" CID="); id(d.cid);
                printf(" uid-type=%u uid-length=%u uid=", (unsigned)d.uid_type, d.uid_length);
                quoted(d.uid, d.uid_length);
                printf(" uid-hex=");
                for (uint32_t j = 0; j < d.uid_length; ++j) printf("%02x", (unsigned)d.uid[j]);
                printf(" raw-devid-bytes=%02x%02x", (unsigned)data[absolute + 1],
                        (unsigned)data[absolute + 2]);
            }
            putchar('\n');
        }
    }
    ++problems;
    printf("DIAGNOSTIC IVRS bounded traversal did not terminate\n");
}

/* Only the non-sensitive BIOS part/version token, not arbitrary ROM strings. */
static void version_clues(const x86_vfct_image_t *im) {
    for (uint32_t i = 0; i + 4 <= im->length; ++i) {
        if (memcmp(im->data + i, "113-", 4) != 0) continue;
        uint32_t n = 4;
        while (n < 80 && n < im->length - i) {
            unsigned c = im->data[i + n];
            if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                    (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.')) break;
            ++n;
        }
        printf("DIRECT ASCII version table-offset=%u ROM-offset=%u value=",
                im->offset + 28 + i, i);
        quoted(im->data + i, n); putchar('\n');
    }
}
static void vfct(const uint8_t *data, uint32_t length) {
    check_result("x86_vfct_validate", x86_vfct_validate(data, length));
    x86_vfct_image_t found = {0};
    int match = x86_vfct_find_image(data, length, 0xc6, 0, 0, 0x1002, 0x1586, &found);
    printf("DIRECT x86_vfct_find_image exact=c6:00.0 vendor=1002 product=1586 "
            "result=%d image-offset=%u image-length=%u (no bus fallback)\n",
            match, found.offset, found.length);
    if (match) {
        ++problems;
        printf("DIAGNOSTIC exact BDF miss is not rescued; inspect actual firmware BDF below\n");
    }
    uint32_t cursor = 0, count = 0;
    for (uint32_t step = 0; step <= length; ++step) {
        x86_vfct_image_t im = {0};
        uint32_t previous = cursor;
        int result = x86_vfct_next_image(data, length, &cursor, &im);
        printf("DIRECT x86_vfct_next_image=%d cursor=%u->%u\n", result, previous, cursor);
        if (result != 0) {
            if (result != 1) ++problems;
            printf("DIRECT VFCT images=%u\n", count);
            return;
        }
        assert(cursor > previous && cursor <= length);
        ++count;
        printf("DIRECT VFCT image offset=%u data-offset=%u length=%u BDF=%02x:%02x.%x "
                "vendor=0x%04x product=0x%04x subvendor=0x%04x subsystem=0x%04x revision=%u\n",
                im.offset, im.offset + 28, im.length, im.bus, im.device, im.function,
                (unsigned)im.vendor, (unsigned)im.product, (unsigned)im.subvendor,
                (unsigned)im.subsystem, im.revision);
        x86_atom_rom_t atom = {0};
        result = x86_atom_rom_validate(im.data, im.length, &atom);
        printf("DIRECT x86_atom_rom_validate=%d image-offset=%u image-length=%u\n",
                result, im.offset, im.length);
        if (result && im.length) ++problems;
        if (result && !im.length)
            printf("DIAGNOSTIC empty record has no ROM: ATOM -1 is expected; CLI return is checked separately\n");
        if (!result) {
            printf("DIRECT ATOM ROM-prefix=%02x%02x header-offset=%u table-header-offset=%u "
                    "header-size=%u format=%u content=%u signature=",
                    (unsigned)im.data[0], (unsigned)im.data[1], atom.header_offset,
                    im.offset + 28 + atom.header_offset, (unsigned)atom.header_size,
                    (unsigned)atom.format_revision, (unsigned)atom.content_revision);
            quoted(im.data + atom.header_offset + 4, 4); putchar('\n');
        }
        version_clues(&im);
    }
    ++problems;
    printf("DIAGNOSTIC VFCT bounded traversal did not terminate\n");
}

static void cli(const char *name, const uint8_t *data, uint32_t length, uint32_t kind) {
    selected = data; selected_length = length; selected_kind = kind;
    /* Repeat immutable acquisition; malloc/free/stdio are actual native libc. */
    for (unsigned pass = 1; pass <= 2; ++pass) {
        calls = 0;
        char *argv[] = {"acpiinfo", (char *)name, NULL};
        printf("CLI BEGIN %s pass=%u argc=2 no-output-file\n", name, pass);
        assert(fflush(NULL) == 0);
        int result = acpiinfo_main(2, argv);
        assert(fflush(NULL) == 0);
        printf("CLI END %s pass=%u return=%d immutable-query-fetch-calls=%u\n",
                name, pass, result, calls);
        assert(calls == 2);
        if (result) ++problems;
    }
}
int main(int argc, char **argv) {
    _Static_assert(sizeof(x86_acpi_table_request_t) == 24, "real request ABI");
    _Static_assert(offsetof(x86_acpi_table_request_t, data) == 8, "real data offset");
    _Static_assert(offsetof(x86_acpi_table_request_t, length) == 16, "real length offset");
    _Static_assert(offsetof(x86_acpi_table_request_t, reserved) == 20, "real reserved offset");
    _Static_assert(X86_PLATFORM_ACPI_TABLE_READ == 0x106u, "real read opcode");
    _Static_assert(X86_ACPI_TABLE_IVRS == 1 && X86_ACPI_TABLE_VFCT == 2, "real selectors");
    assert(argc == 2);
    const char *names[] = {"MCFG", "IVRS", "VFCT"};
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t length;
        uint8_t *data = load(argv[1], names[i], &length);
        uint8_t *before = malloc(length); assert(before);
        memcpy(before, data, length);
        check_result("x86_acpi_table_validate", x86_acpi_table_validate(data, length, names[i]));
        if (i == 0) mcfg(data, length);
        if (i == 1) { ivrs(data, length); cli(names[i], data, length, X86_ACPI_TABLE_IVRS); }
        if (i == 2) { vfct(data, length); cli(names[i], data, length, X86_ACPI_TABLE_VFCT); }
        assert(memcmp(before, data, length) == 0);
        free(before); free(data);
    }
    printf("RESULT production-problems=%u; inputs immutable; only mocked ACPI read; "
            "no MMIO, firmware execution, or hardware acceptance\n", problems);
    return problems ? 1 : 0;
}
'''


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_evidence(path, needle, context=2):
    lines = path.read_text().splitlines()
    for index, line in enumerate(lines):
        if needle in line:
            for pos in range(max(0, index - context), min(len(lines), index + context + 1)):
                print(f"SOURCE {path}:{pos + 1}: {lines[pos]}")
            return
    print(f"SOURCE {path}: evidence anchor changed: {needle!r}")


def forensic(tables):
    """Bounded byte evidence on failure only; NEVER a substitute typed success."""
    print("FORENSIC bytes only: production failure/miss is NOT converted to success")
    for name, data in tables.items():
        print(f"FORENSIC {name} length={len(data)} checksum={sum(data) & 255}")
        if name == "MCFG":
            for off in range(44, len(data) - 15, 16):
                fields = struct.unpack_from("<QHBBI", data, off)
                print(f"FORENSIC MCFG offset={off} base=0x{fields[0]:x} "
                      f"segment={fields[1]} buses={fields[2]}..{fields[3]} reserved={fields[4]}")
        elif name == "IVRS":
            off = 48
            while off + 6 <= len(data):
                kind, flags, size, devid = struct.unpack_from("<BBHH", data, off)
                print(f"FORENSIC IVRS offset={off} type=0x{kind:02x} length={size} "
                      f"devid=0x{devid:04x} flags=0x{flags:02x}")
                if size < 6 or size > len(data) - off:
                    print(f"DIAGNOSTIC truncated/invalid block length field offset={off + 2}")
                    break
                header = {0x10: 24, 0x11: 40, 0x40: 40}.get(kind, 0)
                if header and size >= header:
                    cap = struct.unpack_from("<H", data, off + 6)[0]
                    base = struct.unpack_from("<Q", data, off + 8)[0]
                    print(f"FORENSIC unit base-offset={off + 8} base=0x{base:x} cap={cap}")
                    pos, end = off + header, off + size
                    while pos + 4 <= end:
                        t = data[pos]
                        n = 4 << (t >> 6)
                        if t == 0xf0 and pos + 22 <= end:
                            n = 22 + data[pos + 21]
                        if n > end - pos:
                            print(f"DIAGNOSTIC entry offset={pos} computed-length={n} remaining={end - pos}")
                            break
                        print(f"FORENSIC entry offset={pos} type=0x{t:02x} length={n} "
                              f"bytes={data[pos:pos + n].hex()}")
                        if t == 0xf0 and n >= 22:
                            print(f"FORENSIC HID={data[pos + 4:pos + 12]!r} "
                                  f"CID={data[pos + 12:pos + 20]!r} "
                                  f"devid-offset={pos + 1} devid=0x{struct.unpack_from('<H', data, pos + 1)[0]:04x} "
                                  f"uid-type={data[pos + 20]} uid={data[pos + 22:pos + n]!r}")
                        pos += n
                off += size
        elif name == "VFCT" and len(data) >= 76:
            start, lib1 = struct.unpack_from("<II", data, 52)
            print(f"FORENSIC VFCT VBIOS-offset-field@52={start} LIB1-offset-field@56={lib1}")
            if not start:
                print("DIAGNOSTIC offset=0 means no VBIOS to production; bytes at 76 are not selected as fallback")
            end = lib1 if lib1 > start else len(data)
            pos = start
            while 76 <= pos <= end - 28 and end <= len(data):
                fields = struct.unpack_from("<IIIHHHHII", data, pos)
                print(f"FORENSIC image-header-offset={pos} raw-fields={fields}")
                rom_start, size = pos + 28, fields[-1]
                if size > end - rom_start:
                    print(f"DIAGNOSTIC image length overflow field-offset={pos + 24} length={size}")
                    break
                if not size:
                    print(f"DIAGNOSTIC zero-length image header-offset={pos} data-offset={rom_start} "
                          f"length-field-offset={pos + 24} length-bytes={data[pos + 24:pos + 28].hex()} "
                          f"header-bytes={data[pos:rom_start].hex()}; this record contains no ATOM ROM")
                elif size >= 0x4a:
                    header = struct.unpack_from("<H", data, rom_start + 0x48)[0]
                    print(f"FORENSIC ROM offset={rom_start} length={size} prefix={data[rom_start:rom_start + 2].hex()} "
                          f"ATOM-pointer-field@{rom_start + 0x48}={header}")
                    if header <= size - 8:
                        print(f"FORENSIC ATOM header-byte-offset={rom_start + header} "
                              f"bytes={data[rom_start + header:rom_start + header + 8].hex()}")
                pos = rom_start + size
    for needle in ("if (!item.base", "if (remaining < 22", "if ((item.uid_type == 0",
                   "if (!cursor || !block ||", "uint32_t size = le32(data + offset + 24)",
                   "uint32_t vbios =", "if (!cursor || !image ||", "if (!found)",
                   "if (item.header_size < 8"):
        source_evidence(PARSERS[1], needle)
    source_evidence(PARSERS[0], "if (ecam_bounds(region")
    source_evidence(CLI, "IVRS malformed typed structure")
    source_evidence(CLI, "VFCT malformed typed structure")
    source_evidence(PARSERS[1], "if (item.length && item.bus == bus")
    source_evidence(PARSERS[1], "if (!data || !rom || length < 0x4a")
    source_evidence(CLI, "if (x86_atom_rom_validate(image.data", context=3)
    print("CLASSIFICATION: -2 unknown IVRS content is temporarily unsupported, not malformed; "
          "an exact BDF -2 with a different raw BDF is a legitimate miss, not a parser bug. "
          "A zero-length VFCT record is structurally accepted by the production parser and "
          "ignored by its nonempty exact matcher, but has no ROM to validate. CLI return=1 "
          "on that record is a production CLI compatibility limitation (empty-record handling), "
          "not a malformed/unsupported typed table or a failed first VBIOS. "
          "Other -1 results require the byte/source evidence above, not a hardware claim.")


def reference_checks(output, identified):
    expected = {
        "MCFG": ("DIRECT x86_acpi_parse_mcfg=0", "DIRECT MCFG regions=1",
                 "base=0x00000000e0000000 segment=0 start-bus=0 end-bus=255 reserved=0"),
        "IVRS": ("DIRECT x86_ivrs_validate=0", "DIRECT IVRS blocks=5 devices=27 HID-count=6",
                 "base=0x00000000fd200000", "devid=0x00a5 used-id=0x0000 known=1 HID=\"AMDI0020\"",
                 "uid-hex=49443030", "uid-hex=49443031", "uid-hex=49443032",
                 "uid-hex=49443033", "uid-hex=49443034", "uid-hex=0100",
                 "devid=0x0060 used-id=0x0000 known=1 HID=\"MSFT0201\"",
                 "CLI END IVRS pass=1 return=0 immutable-query-fetch-calls=2",
                 "CLI END IVRS pass=2 return=0 immutable-query-fetch-calls=2"),
        # Pin the real structures, not an assumed CLI success or a permanently expected failure.
        # The harness independently records/gates the actual CLI return on both acquisitions.
        "VFCT": ("DIRECT x86_vfct_validate=0", "result=0 image-offset=76 image-length=17408",
                 "DIRECT VFCT images=2", "DIRECT x86_atom_rom_validate=0",
                 "DIRECT VFCT image offset=76 data-offset=104 length=17408 BDF=c6:00.0",
                 "header-offset=400 table-header-offset=504 header-size=44 format=2 content=3 signature=\"ATOM\"",
                 "table-offset=232 ROM-offset=128 value=\"113-STRXLGEN-001\"",
                 "DIRECT VFCT image offset=17512 data-offset=17540 length=0",
                 "DIRECT x86_atom_rom_validate=-1"),
    }
    missing = [(name, text) for name in identified for text in expected[name] if text not in output]
    for name, text in missing:
        print(f"DIAGNOSTIC reference {name} observation missing: {text}")
    return not missing


def run_command(command, **kwargs):
    result = subprocess.run(command, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=120, **kwargs)
    if result.stdout:
        print(result.stdout, end="" if result.stdout.endswith("\n") else "\n", flush=True)
    if result.returncode:
        print(f"DIAGNOSTIC return={result.returncode} command={shlex.join(command)}", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", required=True, type=Path,
                        help="external directory containing IVRS, VFCT and MCFG (read only)")
    args = parser.parse_args()
    directory = args.directory.expanduser().resolve(strict=True)
    tables, identified = {}, set()
    for name, (ref_length, ref_revision, ref_hash) in REFERENCE.items():
        path = directory / name
        if not path.is_file() or not 36 <= path.stat().st_size <= 65536:
            raise ValueError(f"invalid/missing bounded input: {path}")
        data = path.read_bytes()
        length = struct.unpack_from("<I", data, 4)[0]
        sha = hashlib.sha256(data).hexdigest()
        print(f"INPUT {name} length={len(data)} declared-length={length} revision={data[8]} "
              f"checksum={sum(data) & 255} sha256={sha}", flush=True)
        if data[:4] != name.encode("ascii") or length != len(data) or sum(data) & 255:
            raise ValueError(f"invalid signature/length/checksum: {path}")
        tables[name] = data
        if (len(data), data[8], sha) == (ref_length, ref_revision, ref_hash):
            identified.add(name)
    print("REFERENCE identified=" + ",".join(sorted(identified)), flush=True)
    sources = (CLI,) + PARSERS
    before_sources = {p: digest(p) for p in sources}
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip()
    warnings = ["-Wall", "-Wextra", "-Werror"]
    env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1:detect_leaks=1",
               UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
    if sys.platform == "darwin":
        env["ASAN_OPTIONS"] = "abort_on_error=1:detect_leaks=0"  # LSan unavailable on Darwin.
    failed = False
    with tempfile.TemporaryDirectory(prefix="acpi-real-host-") as scratch:
        root = Path(scratch)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            cross = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                             "-ffreestanding", "-fno-builtin", "-fno-stack-protector",
                             "-nostdinc", "-mno-red-zone"] + warnings
            cross += ["-isystem", str(Path(resource) / "include")]
            for include in (BOARD / "include", LIBC, EWOKSYS, KERNEL, ARCH):
                cross += ["-I", str(include)]
            cross_ok = True
            for source in sources:
                obj = root / f"{source.stem}-x86{opt}.o"
                if run_command(cross + ["-c", str(source), "-o", str(obj)]).returncode:
                    cross_ok = False
            print(f"{'PASS' if cross_ok else 'FAIL'} x86_64 freestanding real headers {opt}: full CLI + both parsers", flush=True)
            failed |= not cross_ok
            native = clang + ["-std=c99", opt, "-g", "-fno-builtin", "-D_DEFAULT_SOURCE",
                              "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                              "-fno-sanitize-recover=all"] + warnings
            for include in (BOARD / "include", EWOKSYS, KERNEL, ARCH):
                native += ["-I", str(include)]
            objects, native_ok = [], True
            for source in sources:
                obj = root / f"{source.stem}-native{opt}.o"
                renames = ["-Dmain=acpiinfo_main"] if source == CLI else []
                if run_command(native + renames + ["-c", str(source), "-o", str(obj)]).returncode:
                    native_ok = False
                objects.append(str(obj))
            binary = root / f"test{opt}"
            if native_ok:
                native_ok = run_command(native + [str(harness)] + objects + ["-o", str(binary)]).returncode == 0
            if not native_ok:
                failed = True
                continue
            # No output-file argument, no CLI filesystem mocks; snapshot scratch names.
            scratch_names = set(root.iterdir())
            print(f"RUN native ASan/UBSan {opt}: real file bytes, complete production sources", flush=True)
            result = run_command([str(binary), str(directory)], cwd=root, env=env)
            observations_ok = reference_checks(result.stdout, identified)
            no_outputs = set(root.iterdir()) == scratch_names
            print(f"CHECK {opt} no CLI output files={no_outputs}; observed return={result.returncode}", flush=True)
            failed |= result.returncode != 0 or not observations_ok or not no_outputs
        for name, data in tables.items():
            if (directory / name).read_bytes() != data:
                raise RuntimeError(f"external input changed: {name}")
        for path, sha in before_sources.items():
            if digest(path) != sha:
                raise RuntimeError(f"production source changed: {path}")
    if "IVRS" in identified:
        print("EVIDENCE raw HID devid is 0x00a5 for AMDI0020 ID00..ID04, not 0x00a0; "
              "0x00a0 is the separate type-0x48 used-id. MSFT0201 devid=0x0060 UID bytes=0100.")
        print("EVIDENCE AMDI HID offsets=348,374,400,426,476; devid byte offsets=349,375,401,427,477 "
              "contain a500; MSFT HID offset=452, UID offset=474 contains 0100; "
              "type-0x48 used-id at offset=97 contains a000.")
        source_evidence(PARSERS[1], "item.device_id = le16(p + 1)", context=0)
        source_evidence(PARSERS[1], "item.handle = p[4]", context=1)
        source_evidence(PARSERS[1], "item.uid = p + 22", context=0)
        print("EVIDENCE Linux log/HID mapping must not override raw bytes or count as EwokOS hardware acceptance.")
    if failed:
        forensic(tables)
    print(f"{'FAIL' if failed else 'PASS'} real-input host test; production/input files unchanged; "
          "no SSH/MMIO/BIOS/GPU execution, no kernel integration or hardware acceptance", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"FAIL infrastructure/input: {error}", file=sys.stderr)
        raise SystemExit(1)
