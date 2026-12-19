#!/usr/bin/env python3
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

#define MAX_COMMANDS 128
static unsigned clocks, sleeps, logs, calls, cases;
static uint64_t fake_ms, slept_ms;
static int early_sleep;
static const int *statuses;
static unsigned status_count;
typedef struct {
    bsp_btmtk_fw_cmd_t cmd;
    uint64_t when;
} record_t;
static record_t records[MAX_COMMANDS];

uint64_t kernel_tic_ms(int zone) {
    assert(zone == 0);
    clocks++;
    return fake_ms;
}
int usleep(useconds_t usec) {
    assert(usec > 0 && usec <= 120000 && usec % 1000 == 0);
    uint32_t ms = usec / 1000;
    if (early_sleep && ms > 1) {
        ms--;
        early_sleep = 0;
    }
    sleeps++;
    slept_ms += ms;
    fake_ms += ms;
    return 0;
}
void klog(const char *format, ...) {
    assert(format && !strncmp(format, "btmtk:", 6));
    logs++;
}
static int mock_wmt(uint8_t op, uint8_t flag, const uint8_t *data, uint32_t length) {
    assert(calls < status_count && calls < MAX_COMMANDS);
    assert(op == 1 && flag <= 3 && length > 0 && length <= 250);
    record_t *r = &records[calls];
    r->cmd.op = op;
    r->cmd.flag = flag;
    r->cmd.length = length;
    memcpy(r->cmd.data, data, length);
    r->when = fake_ms;
    fake_ms += 7;
    return statuses[calls++];
}
static void reset(const int *script, unsigned count) {
    clocks = sleeps = logs = calls = 0;
    fake_ms = 1000;
    slept_ms = 0;
    early_sleep = 0;
    statuses = script;
    status_count = count;
    memset(records, 0, sizeof(records));
}
static unsigned io_count(void) { return clocks + sleeps + logs + calls; }
static int init(bsp_btmtk_fw_state_t *s, const uint8_t *fw, uint32_t length) {
    unsigned before = io_count();
    int result = bsp_btmtk_fw_init(s, fw, length);
    assert(io_count() == before);
    return result;
}
static int next(bsp_btmtk_fw_state_t *s, uint64_t now, bsp_btmtk_fw_cmd_t *cmd) {
    unsigned before = io_count();
    unsigned char saved[sizeof(*cmd)];
    if (cmd) memcpy(saved, cmd, sizeof(saved));
    int result = bsp_btmtk_fw_next(s, now, cmd);
    assert(io_count() == before);
    if (cmd && result != 1) assert(!memcmp(saved, cmd, sizeof(saved)));
    return result;
}
static int complete(bsp_btmtk_fw_state_t *s, int status, uint64_t now) {
    unsigned before = io_count();
    int result = bsp_btmtk_fw_complete(s, status, now);
    assert(io_count() == before);
    return result;
}
static void le32(uint8_t *p, uint32_t v) {
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}
typedef struct { uint8_t *fw; uint32_t length, sections; } image_t;
static uint8_t *map(image_t *im, unsigned section) {
    assert(section < im->sections);
    return im->fw + 96 + section * 64;
}
static image_t image(const uint32_t *sizes, unsigned count) {
    image_t im = {NULL, 96 + 64 * count, count};
    for (unsigned i = 0; i < count; i++) im.length += sizes[i];
    im.fw = malloc(im.length);
    assert(im.fw);
    for (uint32_t i = 0; i < im.length; i++) im.fw[i] = (uint8_t)(0x83 + 17 * i);
    le32(im.fw + 32, 0);
    le32(im.fw + 32 + 12, count);
    uint32_t offset = 96 + 64 * count;
    for (unsigned i = 0; i < count; i++) {
        uint8_t *m = map(&im, i);
        for (unsigned j = 0; j < 64; j++) m[j] = (uint8_t)(0xa5 ^ (37 * i + 3 * j));
        le32(m + 4, sizes[i] ? offset : UINT32_MAX);
        le32(m + 16, sizes[i]);
        offset += sizes[i];
    }
    return im;
}
static void probe(const bsp_btmtk_fw_cmd_t *cmd, image_t *im, unsigned section) {
    assert(cmd->op == 1 && cmd->flag == 0 && cmd->length == 53);
    assert(cmd->data[0] == 0);
    assert(!memcmp(cmd->data + 1, map(im, section) + 12, 52));
}
static void payload(const bsp_btmtk_fw_cmd_t *cmd, image_t *im, uint32_t offset,
                    uint32_t length, unsigned flag) {
    assert(cmd->op == 1 && cmd->flag == flag && cmd->length == length);
    assert(!memcmp(cmd->data, im->fw + offset, length));
}
static void failed(bsp_btmtk_fw_state_t *s) {
    bsp_btmtk_fw_cmd_t cmd;
    memset(&cmd, 0xa5, sizeof(cmd));
    assert(s->phase == BSP_BTMTK_FW_FAILED && !s->awaiting);
    assert(next(s, 1000000, &cmd) == -1);
    assert(complete(s, 0, 1000000) == -1);
    assert(s->phase == BSP_BTMTK_FW_FAILED);
}
static void invalid(const uint8_t *fw, uint32_t length) {
    reset(NULL, 0);
    bsp_btmtk_fw_state_t s;
    memset(&s, 0xa5, sizeof(s));
    assert(init(&s, fw, length) == -1);
    failed(&s);
    assert(bsp_btmtk_setup_fw(fw, length, mock_wmt) == -1);
    assert(!calls && !clocks && !sleeps);
    cases++;
}
static void test_bounds(void) {
    const uint32_t sizes[] = {1, 1};
    image_t im = image(sizes, 2);
    for (uint32_t length = 0; length < 224; length++) {
        uint8_t *prefix = malloc(length ? length : 1);
        assert(prefix);
        memcpy(prefix, im.fw, length);
        invalid(prefix, length);
        free(prefix);
    }
    invalid(NULL, im.length);
    invalid(im.fw, im.length - 1);
    const uint32_t counts[] = {0, 3, 0x04000000, 0x80000000, UINT32_MAX};
    for (unsigned i = 0; i < sizeof(counts) / sizeof(counts[0]); i++) {
        le32(im.fw + 44, counts[i]);
        invalid(im.fw, im.length);
    }
    le32(im.fw + 44, 2);
    const uint32_t bounds[][2] = {
        {226, 1}, {227, 1}, {225, 2}, {UINT32_MAX, 1},
        {UINT32_MAX, 2}, {UINT32_MAX, UINT32_MAX}, {16, UINT32_MAX}, {0, UINT32_MAX}
    };
    for (unsigned section = 0; section < 2; section++) {
        for (unsigned i = 0; i < sizeof(bounds) / sizeof(bounds[0]); i++) {
            le32(map(&im, section) + 4, bounds[i][0]);
            le32(map(&im, section) + 16, bounds[i][1]);
            invalid(im.fw, im.length);
        }
        le32(map(&im, section) + 4, 224 + section);
        le32(map(&im, section) + 16, 1);
    }
    free(im.fw);
}
static void test_payloads(void) {
    const uint32_t sizes[] = {1, 250, 251, 500, 501};
    const unsigned flags[][3] = {{1}, {1}, {1, 3}, {1, 3}, {1, 2, 3}};
    const uint32_t lengths[][3] = {{1}, {250}, {250, 1}, {250, 250}, {250, 250, 1}};
    const unsigned blocks[] = {1, 1, 2, 2, 3};
    for (unsigned i = 0; i < 5; i++) {
        reset(NULL, 0);
        image_t im = image(&sizes[i], 1);
        bsp_btmtk_fw_state_t s;
        bsp_btmtk_fw_cmd_t cmd;
        memset(&cmd, 0xa5, sizeof(cmd));
        assert(init(&s, im.fw, im.length) == 0 && s.fw == im.fw);
        assert(next(&s, 10, &cmd) == 1);
        probe(&cmd, &im, 0);
        assert(s.awaiting && s.retry == 1 && !s.payloadpos);
        assert(next(&s, 10000, &cmd) == 0);
        assert(complete(&s, 0, 11) == 0 && s.phase == BSP_BTMTK_FW_PAYLOAD);
        uint32_t pos = 0;
        for (unsigned j = 0; j < blocks[i]; j++) {
            assert(next(&s, 20 + j, &cmd) == 1);
            payload(&cmd, &im, 160 + pos, lengths[i][j], flags[i][j]);
            assert(s.payloadpos == pos && s.pending_length == lengths[i][j]);
            assert(next(&s, 20 + j, &cmd) == 0);
            memset(&cmd, 0xff, sizeof(cmd));
            assert(complete(&s, j % 2 ? 2 : 0, 30 + j) == 0);
            pos += lengths[i][j];
            if (j + 1 < blocks[i]) assert(s.payloadpos == pos);
        }
        assert(s.phase == BSP_BTMTK_FW_ACTIVATION && !s.awaiting && s.section == 1);
        uint64_t deadline = 30 + blocks[i] - 1 + 120;
        assert(s.not_before == deadline);
        assert(next(&s, deadline - 1, &cmd) == 0);
        assert(next(&s, deadline, &cmd) == 2 && s.phase == BSP_BTMTK_FW_DONE);
        assert(next(&s, deadline + 1000, &cmd) == 2);
        assert(!io_count());
        free(im.fw);
        cases++;
    }
}
static void test_probe_retries(void) {
    const uint32_t size = 1;
    for (unsigned ending = 0; ending < 3; ending++) {
        reset(NULL, 0);
        image_t im = image(&size, 1);
        bsp_btmtk_fw_state_t s;
        bsp_btmtk_fw_cmd_t cmd;
        memset(&cmd, 0xa5, sizeof(cmd));
        assert(init(&s, im.fw, im.length) == 0);
        uint64_t now = 100;
        for (unsigned attempt = 1; attempt <= 20; attempt++) {
            assert(next(&s, now, &cmd) == 1);
            probe(&cmd, &im, 0);
            assert(s.retry == attempt && !s.payloadpos);
            assert(next(&s, now + 1, &cmd) == 0);
            uint64_t ack = now + 7;
            int status = attempt == 20 ? (int)ending : 1;
            int result = complete(&s, status, ack);
            if (attempt < 20) {
                assert(result == 0 && s.not_before == ack + 100);
                assert(s.phase == BSP_BTMTK_FW_PROBE && !s.awaiting);
                assert(next(&s, ack, &cmd) == 0);
                assert(next(&s, ack + 99, &cmd) == 0);
                now = ack + 100;
            } else if (ending == 1) {
                assert(result == -1);
                failed(&s);
            } else if (ending == 0) {
                assert(result == 0 && s.phase == BSP_BTMTK_FW_PAYLOAD);
                assert(next(&s, ack, &cmd) == 1);
                payload(&cmd, &im, 160, 1, 1);
                assert(complete(&s, 0, ack) == 0);
                assert(next(&s, ack + 120, &cmd) == 2);
            } else {
                assert(result == 0 && s.phase == BSP_BTMTK_FW_ACTIVATION);
                assert(s.not_before == ack + 120);
                assert(next(&s, ack + 119, &cmd) == 0);
                assert(next(&s, ack + 120, &cmd) == 2);
            }
        }
        assert(!io_count());
        free(im.fw);
        cases++;
    }
    const int bad_statuses[] = {-1, -123, 3, 17};
    for (unsigned i = 0; i < sizeof(bad_statuses) / sizeof(bad_statuses[0]); i++) {
        image_t im = image(&size, 1);
        bsp_btmtk_fw_state_t s;
        bsp_btmtk_fw_cmd_t cmd;
        memset(&cmd, 0, sizeof(cmd));
        assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, &cmd) == 1);
        assert(complete(&s, bad_statuses[i], 0) == -1);
        failed(&s);
        free(im.fw);
        cases++;
    }
}
static void test_complete_and_failures(void) {
    const uint32_t size = 501;
    image_t im = image(&size, 1);
    bsp_btmtk_fw_cmd_t cmd;
    memset(&cmd, 0xa5, sizeof(cmd));
    reset(NULL, 0);
    assert(init(NULL, im.fw, im.length) == -1);
    assert(next(NULL, 0, &cmd) == -1 && complete(NULL, 0, 0) == -1);
    bsp_btmtk_fw_state_t s = {0};
    assert(next(&s, 0, &cmd) == -1 && complete(&s, 0, 0) == -1);
    for (unsigned phase = 0; phase < 5; phase++) {
        assert(init(&s, im.fw, im.length) == 0);
        if (phase) {
            assert(next(&s, 0, &cmd) == 1);
            assert(complete(&s, phase == 1 ? 1 : phase == 2 ? 0 : 2, 0) == 0);
            if (phase == 4) assert(next(&s, 120, &cmd) == 2);
        }
        assert(complete(&s, 0, 0) == -1);
        failed(&s);
        cases++;
    }
    assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, &cmd) == 1);
    assert(complete(&s, 0, 0) == 0 && next(&s, 0, &cmd) == 1);
    assert(complete(&s, 0, 0) == 0 && s.payloadpos == 250);
    assert(complete(&s, 0, 0) == -1 && s.payloadpos == 250);
    failed(&s);
    cases++;
    assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, NULL) == -1);
    failed(&s);
    assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, &cmd) == 1);
    assert(next(&s, 0, NULL) == -1);
    failed(&s);
    const int bad_statuses[] = {-5, 1};
    for (unsigned at = 0; at < 2; at++) {
        for (unsigned i = 0; i < 2; i++) {
            assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, &cmd) == 1);
            assert(complete(&s, 0, 0) == 0);
            if (at) {
                assert(next(&s, 0, &cmd) == 1 && complete(&s, 0, 0) == 0);
                assert(s.payloadpos == 250);
            }
            assert(next(&s, 0, &cmd) == 1);
            assert(complete(&s, bad_statuses[i], 0) == -1);
            assert(s.payloadpos == at * 250 && s.section == 0 && s.retry == 1);
            failed(&s);
            assert(s.payloadpos == at * 250);
            cases++;
        }
    }
    assert(init(&s, im.fw, im.length) == 0 && next(&s, 0, &cmd) == 1);
    assert(complete(&s, 0, 0) == 0);
    for (unsigned j = 0; j < 3; j++) {
        assert(next(&s, 0, &cmd) == 1 && complete(&s, 17, 0) == 0);
    }
    assert(next(&s, 120, &cmd) == 2);
    assert(bsp_btmtk_setup_fw(im.fw, im.length, NULL) == -1);
    assert(!clocks && !sleeps && !calls);
    free(im.fw);
}
static void test_sections_and_activation(void) {
    reset(NULL, 0);
    const uint32_t sizes[] = {0, 1, 0, 251, 0};
    image_t im = image(sizes, 5);
    bsp_btmtk_fw_state_t s;
    bsp_btmtk_fw_cmd_t cmd;
    memset(&cmd, 0xa5, sizeof(cmd));
    assert(init(&s, im.fw, im.length) == 0 && next(&s, 10, &cmd) == 1);
    assert(s.section == 1);
    probe(&cmd, &im, 1);
    assert(complete(&s, 2, 20) == 0 && s.section == 3);
    assert(next(&s, 20, &cmd) == 1);
    probe(&cmd, &im, 3);
    assert(complete(&s, 0, 30) == 0);
    assert(next(&s, 30, &cmd) == 1);
    payload(&cmd, &im, 417, 250, 1);
    assert(complete(&s, 0, 40) == 0 && s.payloadpos == 250);
    assert(next(&s, 40, &cmd) == 1);
    payload(&cmd, &im, 667, 1, 3);
    assert(complete(&s, 2, 70) == 0);
    assert(s.phase == BSP_BTMTK_FW_ACTIVATION && s.section == 5 && s.not_before == 190);
    assert(next(&s, 70, &cmd) == 0 && next(&s, 189, &cmd) == 0);
    assert(next(&s, 190, &cmd) == 2);
    free(im.fw);
    const uint32_t zeros[] = {0, 0, 0};
    im = image(zeros, 3);
    assert(init(&s, im.fw, im.length) == 0);
    assert(next(&s, 40, &cmd) == 0 && s.not_before == 160);
    assert(next(&s, 159, &cmd) == 0 && next(&s, 160, &cmd) == 2);
    assert(!io_count());
    free(im.fw);
    cases += 2;
}
static int drive(image_t *im) {
    bsp_btmtk_fw_state_t s;
    bsp_btmtk_fw_cmd_t cmd;
    memset(&cmd, 0xa5, sizeof(cmd));
    assert(init(&s, im->fw, im->length) == 0);
    for (unsigned guard = 0; guard < 512; guard++) {
        int result = next(&s, fake_ms, &cmd);
        if (result < 0) return -1;
        if (result == 2) return 0;
        if (!result) {
            assert(!s.awaiting && s.not_before > fake_ms);
            fake_ms = s.not_before;
        } else {
            assert(next(&s, fake_ms, &cmd) == 0);
            int status = mock_wmt(cmd.op, cmd.flag, cmd.data, cmd.length);
            if (complete(&s, status, fake_ms) < 0) return -1;
        }
    }
    assert(!"state machine exceeded guard");
    return -1;
}
static void same_wrapper(image_t *im, const int *script, unsigned count,
                         int expected, uint64_t wait_ms, int short_sleep) {
    reset(script, count);
    assert(drive(im) == expected && calls == count && !clocks && !sleeps && !logs);
    record_t reference[MAX_COMMANDS];
    memcpy(reference, records, sizeof(reference));
    uint64_t finish = fake_ms;
    reset(script, count);
    early_sleep = short_sleep;
    assert(bsp_btmtk_setup_fw(im->fw, im->length, mock_wmt) == expected);
    assert(calls == count && clocks && logs && slept_ms == wait_ms);
    assert(fake_ms == finish);
    for (unsigned i = 0; i < count; i++) {
        assert(reference[i].when == records[i].when);
        assert(reference[i].cmd.op == records[i].cmd.op);
        assert(reference[i].cmd.flag == records[i].cmd.flag);
        assert(reference[i].cmd.length == records[i].cmd.length);
        assert(!memcmp(reference[i].cmd.data, records[i].cmd.data, records[i].cmd.length));
    }
    cases++;
}
static void test_wrappers(void) {
    const uint32_t sizes[] = {1, 250, 251, 500, 501};
    const unsigned flags[][4] = {{0, 1}, {0, 1}, {0, 1, 3}, {0, 1, 3}, {0, 1, 2, 3}};
    const unsigned counts[] = {2, 2, 3, 3, 4};
    const int script[] = {0, 0, 2, 0};
    for (unsigned i = 0; i < 5; i++) {
        image_t im = image(&sizes[i], 1);
        same_wrapper(&im, script, counts[i], 0, 120, 0);
        probe(&records[0].cmd, &im, 0);
        uint32_t pos = 0;
        for (unsigned j = 1; j < counts[i]; j++) {
            uint32_t length = records[j].cmd.length;
            assert(records[j].cmd.flag == flags[i][j]);
            assert(length == (j + 1 == counts[i] ? sizes[i] - pos : 250));
            payload(&records[j].cmd, &im, 160 + pos, length, flags[i][j]);
            pos += length;
        }
        assert(pos == sizes[i]);
        free(im.fw);
    }
    const uint32_t multi[] = {1, 0, 251, 7};
    image_t im = image(multi, 4);
    const int sequence[] = {0, 0, 2, 1, 0, 0};
    same_wrapper(&im, sequence, 6, 0, 220, 0);
    probe(&records[0].cmd, &im, 0);
    payload(&records[1].cmd, &im, 352, 1, 1);
    probe(&records[2].cmd, &im, 2);
    probe(&records[3].cmd, &im, 3);
    probe(&records[4].cmd, &im, 3);
    payload(&records[5].cmd, &im, 604, 7, 1);
    assert(records[4].when - records[3].when == 107);
    same_wrapper(&im, sequence, 6, 0, 220, 1);
    free(im.fw);
    const uint32_t zero = 0;
    im = image(&zero, 1);
    same_wrapper(&im, NULL, 0, 0, 120, 0);
    free(im.fw);
    const uint32_t size = 501;
    im = image(&size, 1);
    const int done[] = {2};
    same_wrapper(&im, done, 1, 0, 120, 0);
    int retries[23];
    for (unsigned i = 0; i < 20; i++) retries[i] = 1;
    same_wrapper(&im, retries, 20, -1, 1900, 0);
    retries[19] = 0;
    retries[20] = 0; retries[21] = 2; retries[22] = 0;
    same_wrapper(&im, retries, 23, 0, 2020, 0);
    retries[19] = 2;
    same_wrapper(&im, retries, 20, 0, 2020, 0);
    const int probe_error[] = {-1};
    const int bad_probe[] = {3};
    const int payload_error[] = {0, 0, -1};
    const int busy_payload[] = {0, 0, 1};
    const int other_payload[] = {0, 17, 2, 0};
    same_wrapper(&im, probe_error, 1, -1, 0, 0);
    same_wrapper(&im, bad_probe, 1, -1, 0, 0);
    same_wrapper(&im, payload_error, 3, -1, 0, 0);
    same_wrapper(&im, busy_payload, 3, -1, 0, 0);
    same_wrapper(&im, other_payload, 4, 0, 120, 0);
    free(im.fw);
}
int main(void) {
    test_bounds();
    test_payloads();
    test_probe_retries();
    test_complete_and_failures();
    test_sections_and_activation();
    test_wrappers();
    printf("PASS: %u host cases; full production state/wrapper, bounds, bytes/flags, "
           "20 probes, ACK ownership, failure permanence, 100/120ms deadlines\n", cases);
    return 0;
}
'''


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip()
    includes = [BSP / "include", BOARD / "include",
                REPO / "system/basic/libc/libewoksys/include", EWOKSYS,
                REPO / "kernel/kernel/include",
                REPO / "kernel/platform/x86/arch/common/include",
                REPO / "kernel/lib/include"]
    with tempfile.TemporaryDirectory(prefix="strix-btmtk-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            command = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                               "-ffreestanding", "-nostdinc", "-mno-red-zone",
                               "-Wall", "-Wextra", "-Werror",
                               "-isystem", str(Path(resource) / "include")]
            for include in includes:
                command += ["-I", str(include)]
            subprocess.run(command + ["-c", str(SOURCE), "-o", str(root / ("btmtk" + opt + ".o"))],
                           check=True, timeout=60)
            print("PASS: full TU, x86_64 freestanding, real source-tree headers " + opt, flush=True)
            binary = root / ("test" + opt)
            subprocess.run(clang + ["-std=c99", "-D_DEFAULT_SOURCE", opt, "-g",
                                    "-Wall", "-Wextra", "-Werror",
                                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                                    "-fno-sanitize-recover=all", "-I", str(BSP / "include"),
                                    "-I", str(EWOKSYS), str(SOURCE), str(harness), "-o", str(binary)],
                           check=True, timeout=60)
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            print("Run production TU + mock clock/WMT, ASan/UBSan " + opt, flush=True)
            subprocess.run([str(binary)], env=env, check=True, timeout=60)
    print("Conclusion: host tests passed; no USB/board execution or hardware success claim.")


if __name__ == "__main__":
    run()
