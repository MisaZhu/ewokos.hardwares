#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

board = Path(__file__).resolve().parents[2]
source = board / "kernel/boot/uefi/main.c"
text = source.read_text()
console = text[text.index("#define COM1 "):text.index("void *efi_memcpy(")]
harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint16_t CHAR16;
typedef struct { unsigned unused; } EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL;
typedef struct { EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *ConOut; } EFI_SYSTEM_TABLE;
static uint8_t lsr;
static uint32_t reads, writes, calls;
static uint64_t con_status;
static char serial[2048], screen[2048];
static uint32_t serial_size, screen_size;
static EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL output;
static EFI_SYSTEM_TABLE table = {&output};
static uint8_t inb(uint16_t port) {
    assert(port == 0x3fd);
    reads++;
    return lsr;
}
static void outb(uint16_t port, uint8_t value) {
    assert(port >= 0x3f8 && port <= 0x3fc);
    writes++;
    if (port == 0x3f8) {
        assert(serial_size + 1 < sizeof(serial));
        serial[serial_size++] = (char)value;
        serial[serial_size] = 0;
    }
}
static uint64_t efi_output_string(EFI_SIMPLE_TEXT_OUTPUT_PROTOCOL *con, CHAR16 *data) {
    assert(con == &output);
    calls++;
    for (; *data; data++) {
        assert(*data < 128 && screen_size + 1 < sizeof(screen));
        screen[screen_size++] = (char)*data;
    }
    screen[screen_size] = 0;
    return con_status;
}
#include "console.c"
static void reset(uint8_t status) {
    reads = writes = calls = serial_size = screen_size = 0;
    serial[0] = screen[0] = 0;
    lsr = status;
    con_status = 0;
    _serial_present = 0;
    _con_ok = 1;
    gST = &table;
}
int main(void) {
    reset(0xff);
    serial_init();
    assert(reads == 1 && writes == 0 && !_serial_present);
    sputs("boot\n");
    sputhex(UINT64_C(0xc000000000));
    sputdec(UINT64_MAX);
    assert(reads == 1 && writes == 0 && calls == 3);
    assert(!strcmp(screen, "boot\r\n0x000000c00000000018446744073709551615"));
    _con_ok = 0;
    sputs("after EBS");
    assert(calls == 3 && reads == 1 && writes == 0);

    reset(0x60);
    serial_init();
    assert(reads == 1 && writes == 7 && _serial_present);
    serial_size = 0;
    serial[0] = 0;
    sputs("QEMU\n");
    sputhex(0);
    sputdec(0);
    assert(!strcmp(serial, "QEMU\n0x00000000000000000"));
    assert(!strcmp(screen, "QEMU\r\n0x00000000000000000"));
    uint32_t before = writes;
    lsr = 0xff;
    sputs("unplug");
    assert(writes == before && !_serial_present);
    before = reads;
    sputs("GOP");
    assert(reads == before && calls == 5);

    reset(0);
    serial_init();
    sputs("stuck");
    assert(reads == 100001 && writes == 7 && !_serial_present);
    assert(calls == 1 && !strcmp(screen, "stuck"));
    sputs(" still visible");
    assert(reads == 100001 && writes == 7 && calls == 2);

    reset(0xff);
    serial_init();
    con_status = UINT64_C(0x8000000000000002);
    sputs("ConOut failed");
    assert(calls == 1 && !_con_ok && writes == 0 && reads == 1);
    sputs("no recursive ConOut");
    assert(calls == 1);

    reset(0x60);
    serial_init();
    serial_size = 0;
    serial[0] = 0;
    con_status = UINT64_C(0x8000000000000002);
    sputs("failed");
    assert(calls == 1 && !_con_ok);
    assert(!strcmp(serial, "failed[UEFI] ConOut err=0x8000000000000002\n"));

    reset(0xff);
    serial_init();
    char long_message[601];
    memset(long_message, '\n', sizeof(long_message) - 1);
    long_message[600] = 0;
    sputs(long_message);
    assert(calls == 1 && screen_size == 506 && writes == 0);
    puts("PASS: original UEFI console functions: absent/stuck/unplugged COM1, QEMU UART, original text/hex/decimal on ConOut, EBS cutoff, nonrecursive errors, bounded UTF16 conversion (host only)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-uefi-console-") as directory:
    root = Path(directory)
    (root / "console.c").write_text(console)
    (root / "test.c").write_text(harness)
    for optimization in ("-O0", "-O2"):
        subprocess.run([os.environ.get("CC", "clang"), "-target", "x86_64-unknown-none-elf",
                        "-ffreestanding", "-fno-stack-protector", "-fno-stack-check",
                        "-mno-red-zone", "-mno-mmx", "-mno-sse", "-mno-sse2", "-mno-80387",
                        "-fPIE", optimization, "-Wall", "-Wextra", "-I", str(board / "include"),
                        "-I", str(source.parent),
                        "-c", str(source), "-o", str(root / "uefi.o")], check=True)
        binary = root / "test"
        subprocess.run([os.environ.get("CC", "clang"), "-std=c99", optimization,
                        "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(root), str(root / "test.c"), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)
        print(f"PASS: full UEFI TU x86_64 freestanding and host ASan/UBSan {optimization}")
