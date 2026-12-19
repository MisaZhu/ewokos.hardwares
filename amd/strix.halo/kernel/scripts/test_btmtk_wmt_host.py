#!/usr/bin/env python3
"""Test the complete production WMT TU on the host; never access USB/board hardware."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
BSP = BOARD / "system/libs/bsp"
SOURCE = BSP / "src/bsp_btmtk.c"
EWOKSYS = REPO / "system/basic/libc/libewoksys/ewoksys/include"

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <bsp/bsp_btmtk.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>

static unsigned encode_cases, decode_cases;

/* Link the whole production TU, not extracted/reimplemented codec functions.
 * Any accidental clock, sleep or logging call from a codec must fail. */
uint64_t kernel_tic_ms(int zone) {
    (void)zone;
    assert(!"WMT codec read the clock");
    return 0;
}
int usleep(useconds_t usec) {
    (void)usec;
    assert(!"WMT codec slept");
    return -1;
}
void klog(const char *format, ...) {
    (void)format;
    assert(!"WMT codec logged");
}

static int encode(const bsp_btmtk_fw_cmd_t *cmd, uint8_t *frame, uint32_t capacity) {
    uint8_t saved[sizeof(*cmd)];
    if (cmd) memcpy(saved, cmd, sizeof(saved));
    int result = bsp_btmtk_wmt_encode(cmd, frame, capacity);
    if (cmd) assert(!memcmp(saved, cmd, sizeof(saved)));
    encode_cases++;
    return result;
}

static void frame_bytes(const bsp_btmtk_fw_cmd_t *cmd, const uint8_t *frame) {
    const uint8_t header[] = {
        0x6f, 0xfc, (uint8_t)(5 + cmd->length), 1, cmd->op,
        (uint8_t)(cmd->length + 1), 0, cmd->flag
    };
    assert(!memcmp(frame, header, sizeof(header)));
    assert(!memcmp(frame + 8, cmd->data, cmd->length));
}

static void test_encode(void) {
    bsp_btmtk_fw_cmd_t cmd;
    memset(&cmd, 0x5a, sizeof(cmd));
    for (unsigned i = 0; i < sizeof(cmd.data); i++)
        cmd.data[i] = (uint8_t)(0x83 + 17 * i);
    for (uint32_t length = 0; length <= 250; length++) {
        cmd.length = length;
        uint32_t needed = 8 + length;
        for (unsigned op = 1; op <= 6; op += 5) {
            cmd.op = (uint8_t)op;
            cmd.flag = (uint8_t)(length % 4); /* Outbound PATCH flag=3 is valid. */
            uint8_t guarded[260];
            memset(guarded, 0xa5, sizeof(guarded));
            assert(encode(&cmd, guarded + 1, sizeof(guarded) - 2) == (int)needed);
            frame_bytes(&cmd, guarded + 1);
            assert(guarded[0] == 0xa5);
            for (unsigned i = needed + 1; i < sizeof(guarded); i++)
                assert(guarded[i] == 0xa5);
            /* The heap redzone immediately follows the exact output capacity. */
            uint8_t *exact = malloc(needed);
            assert(exact);
            assert(encode(&cmd, exact, needed) == (int)needed);
            frame_bytes(&cmd, exact);
            free(exact);
        }
        /* Check every insufficient capacity, including 0/7 and 257 at max payload.
         * Both the offered storage and bytes beyond capacity must stay intact. */
        for (uint32_t capacity = 0; capacity < needed; capacity++) {
            uint8_t target[260], saved[260];
            memset(target, 0xa5, sizeof(target));
            memcpy(saved, target, sizeof(saved));
            assert(encode(&cmd, target + 1, capacity) == -1);
            assert(!memcmp(saved, target, sizeof(saved)));
        }
        uint8_t *short_target = malloc(needed - 1);
        assert(short_target);
        memset(short_target, 0xa5, needed - 1);
        assert(encode(&cmd, short_target, needed - 1) == -1);
        for (unsigned i = 0; i < needed - 1; i++) assert(short_target[i] == 0xa5);
        free(short_target);
    }
    uint8_t target[260], saved[260];
    memset(target, 0xa5, sizeof(target));
    memcpy(saved, target, sizeof(saved));
    assert(encode(NULL, target, sizeof(target)) == -1);
    assert(!memcmp(saved, target, sizeof(saved)));
    assert(encode(NULL, NULL, 0) == -1);
    for (unsigned length = 0; length <= 250; length += 250) {
        cmd.length = length;
        assert(encode(&cmd, NULL, 0) == -1);
        assert(encode(&cmd, NULL, UINT32_MAX) == -1);
    }
    const uint32_t invalid[] = {251, 252, 255, 256, 0x80000000u,
                                UINT32_MAX - 7, UINT32_MAX};
    const uint32_t capacities[] = {0, 258, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        cmd.length = invalid[i];
        for (unsigned j = 0; j < sizeof(capacities) / sizeof(capacities[0]); j++) {
            assert(encode(&cmd, target, capacities[j]) == -1);
            assert(!memcmp(saved, target, sizeof(saved)));
        }
    }
    cmd.length = 250;
    assert(encode(&cmd, target, UINT32_MAX) == 258);
    frame_bytes(&cmd, target);
    assert(target[258] == 0xa5 && target[259] == 0xa5);
}

static void expect(const uint8_t *event, uint32_t length, uint8_t op, int result) {
    /* Exact-sized, deliberately unaligned input catches both truncation reads
     * and alignment-dependent struct/uint16_t casts under ASan/UBSan. */
    uint8_t *storage = malloc((size_t)length + 1);
    assert(storage);
    storage[0] = 0xa5;
    uint8_t *input = storage + 1;
    memcpy(input, event, length);
    assert(bsp_btmtk_wmt_decode(input, length, op) == result);
    assert(storage[0] == 0xa5 && !memcmp(input, event, length));
    free(storage);
    decode_cases++;
}

static void le16(uint8_t *p, uint32_t value) {
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void test_patch_and_plain(void) {
    uint8_t patch[] = {0xe4, 5, 2, 1, 1, 0, 0};
    uint8_t plain[] = {0xe4, 5, 2, 6, 1, 0, 0};
    for (unsigned flag = 0; flag <= 255; flag++) {
        patch[6] = plain[6] = (uint8_t)flag;
        /* Linux btmtk maps every non-1/2 flag (real MT7925 sends 0xff)
         * to BTMTK_WMT_PATCH_UNDONE. */
        expect(patch, sizeof(patch), 1,
               flag == 2 ? 2 : flag == 1 ? 1 : 0);
        expect(plain, sizeof(plain), 6, flag ? 1 : 0);
    }
    /* PATCH status lives in the flag, not optional data. Respect the specified
     * plen/dlen relation up to the one-byte HCI plen boundary. */
    uint8_t extended[257];
    memset(extended, 0x04, sizeof(extended));
    memcpy(extended, patch, sizeof(patch));
    for (unsigned length = 8; length <= sizeof(extended); length++) {
        extended[1] = (uint8_t)(length - 2);
        le16(extended + 4, length - 6);
        extended[6] = (uint8_t)(length % 3);
        expect(extended, length, 1, extended[6]);
    }
}

static void test_func_status(void) {
    uint8_t event[] = {0xe4, 7, 2, 6, 3, 0, 0xff, 0, 0};
    /* Includes 0x0404 DONE, 0x0420 PROGRESS, 0x2004 UNDONE (endian check),
     * and all other BE16 words. Status overrides a nonzero header flag. */
    for (unsigned status = 0; status <= 0xffff; status++) {
        event[7] = (uint8_t)(status >> 8);
        event[8] = (uint8_t)status;
        expect(event, sizeof(event), 6, status == 0x0404 ? 0 : status == 0x0420 ? 2 : 1);
    }
    const unsigned statuses[] = {0x0404, 0x0420, 0x2004, 0xffff};
    for (unsigned i = 0; i < sizeof(statuses) / sizeof(statuses[0]); i++) {
        event[7] = (uint8_t)(statuses[i] >> 8);
        event[8] = (uint8_t)statuses[i];
        for (unsigned flag = 0; flag <= 255; flag++) {
            event[6] = (uint8_t)flag;
            expect(event, sizeof(event), 6, i == 0 ? 0 : i == 1 ? 2 : 1);
        }
    }
    uint8_t one_byte[] = {0xe4, 6, 2, 6, 2, 0, 0, 0x04};
    for (unsigned flag = 0; flag <= 255; flag++) {
        one_byte[6] = (uint8_t)flag;
        expect(one_byte, sizeof(one_byte), 6, -1);
    }
    uint8_t extra[257];
    memset(extra, 0xa5, sizeof(extra));
    memcpy(extra, event, sizeof(event));
    extra[7] = 0x04; extra[8] = 0x04;
    for (unsigned length = 10; length <= sizeof(extra); length++) {
        extra[1] = (uint8_t)(length - 2);
        le16(extra + 4, length - 6);
        expect(extra, length, 6, -1); /* Do not widen the two-byte status API. */
    }
}

static void test_malformed(void) {
    const uint8_t good[][9] = {
        {0xe4, 5, 2, 1, 1, 0, 2},
        {0xe4, 5, 2, 6, 1, 0, 0},
        {0xe4, 7, 2, 6, 3, 0, 0, 0x04, 0x20}
    };
    const unsigned lengths[] = {7, 7, 9};
    const uint32_t bad_dlen[] = {0, 1, 2, 3, 4, 250, 251, 252,
                                 0x0100, 0x0101, 0xff00, 0xffff};
    for (unsigned kind = 0; kind < 3; kind++) {
        uint32_t length = lengths[kind];
        uint8_t op = good[kind][3];
        for (unsigned prefix = 0; prefix < length; prefix++)
            expect(good[kind], prefix, op, -1); /* ZLP and every truncated prefix. */
        assert(bsp_btmtk_wmt_decode(NULL, length, op) == -1);
        assert(bsp_btmtk_wmt_decode(NULL, 0, op) == -1);
        assert(bsp_btmtk_wmt_decode(good[kind], UINT32_MAX, op) == -1);
        assert(bsp_btmtk_wmt_decode(good[kind], 258, op) == -1);
        decode_cases += 4;
        for (unsigned field = 0; field < 4; field++) {
            /* Exhaust event code (including old 0xff and H4 0x04), plen,
             * direction and op mismatches. */
            for (unsigned value = 0; value <= 255; value++) {
                if (value == good[kind][field]) continue;
                uint8_t event[9];
                memcpy(event, good[kind], sizeof(event));
                event[field] = (uint8_t)value;
                expect(event, length, op, -1);
            }
        }
        for (unsigned i = 0; i < sizeof(bad_dlen) / sizeof(bad_dlen[0]); i++) {
            if (bad_dlen[i] == length - 6) continue;
            uint8_t event[9];
            memcpy(event, good[kind], sizeof(event));
            le16(event + 4, bad_dlen[i]);
            expect(event, length, op, -1);
        }
        for (unsigned expected_op = 0; expected_op <= 255; expected_op++) {
            if (expected_op != op) expect(good[kind], length, (uint8_t)expected_op, -1);
            if (expected_op == 1 || expected_op == 6) continue;
            uint8_t event[9];
            memcpy(event, good[kind], sizeof(event));
            event[3] = (uint8_t)expected_op;
            expect(event, length, (uint8_t)expected_op, -1); /* Matching unknown op. */
        }
        uint8_t trailing[10];
        memcpy(trailing, good[kind], length);
        trailing[length] = 0;
        expect(trailing, length + 1, op, -1); /* Actual bytes exceed HCI plen. */
    }
}

int main(void) {
    test_encode();
    test_patch_and_plain();
    test_func_status();
    test_malformed();
    printf("PASS: %u encode / %u decode host cases; exact bytes, 0..250 payloads, "
           "atomic capacity failure, raw 0xe4, plen/LE dlen, all flags/BE16 statuses, "
           "ZLP/truncation, unknown ops; no codec I/O\n", encode_cases, decode_cases);
    return 0;
}
'''


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = Path(subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip())
    includes = [BSP / "include", BOARD / "include",
                REPO / "system/basic/libc/libewoksys/include", EWOKSYS,
                REPO / "kernel/kernel/include",
                REPO / "kernel/platform/x86/arch/common/include",
                REPO / "kernel/lib/include"]
    with tempfile.TemporaryDirectory(prefix="strix-btmtk-wmt-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            command = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                               "-ffreestanding", "-nostdinc", "-mno-red-zone",
                               "-Wall", "-Wextra", "-Werror",
                               "-isystem", str(resource / "include")]
            for include in includes:
                command += ["-I", str(include)]
            subprocess.run(command + ["-c", str(SOURCE), "-o", str(root / ("btmtk" + opt + ".o"))],
                           check=True, timeout=60)
            print("PASS: full production TU, x86_64 freestanding, real source-tree headers " + opt,
                  flush=True)
            binary = root / ("test" + opt)
            subprocess.run(clang + ["-std=c99", "-D_DEFAULT_SOURCE", opt, "-g",
                                    "-Wall", "-Wextra", "-Werror",
                                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                                    "-fno-sanitize-recover=all", "-I", str(BSP / "include"),
                                    "-I", str(EWOKSYS), str(SOURCE), str(harness), "-o", str(binary)],
                           check=True, timeout=60)
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            print("Run full production TU + host harness, native ASan/UBSan " + opt, flush=True)
            subprocess.run([str(binary)], env=env, check=True, timeout=60)
    print("Conclusion: host tests passed; no USB/board execution or hardware validation.")


if __name__ == "__main__":
    run()
