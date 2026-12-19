#!/usr/bin/env python3
"""Execute unmodified RTSX init/data functions with mocks, never board IO."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile


BOARD = Path(__file__).resolve().parents[2]
REPO = BOARD.parents[2]
BSP = BOARD / "system/libs/bsp"
SOURCE_PATH = BSP / "src/bsp_rtsx.c"
SOURCE = SOURCE_PATH.read_text()


def extract_function(name):
    # These file-scope functions end immediately before the next static function.
    # Copy their complete text, without replacing loop bounds or function bodies.
    start = SOURCE.index("static int " + name + "(")
    end = SOURCE.index("\nstatic ", start + 1)
    return SOURCE[start:end]


PRELUDE = SOURCE[SOURCE.index("#define RTSX_BAR_VA"):
                 SOURCE.index("static uint32_t pci_cfg_read32(")]
FUNCTIONS = extract_function("sd_init_card") + extract_function("sd_dma_xfer")

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uintptr_t ewokos_addr_t;
@PRELUDE@
static int sd_cmd(uint32_t, uint32_t, uint32_t, uint32_t *);
static int wr_reg(uint16_t, uint8_t, uint8_t);
static int rd_reg(uint16_t, uint8_t *);
static void wr32(uint32_t, uint32_t);
static void rtsx_delay_us(uint32_t);
static void test_log(const char *, ...);
#define klog(...) test_log(__VA_ARGS__)
@FUNCTIONS@

/* Mock boundaries are deliberately fallible even if the output contains DONE.
 * They model sequencing and buffer ownership, not PCI/DMA timing or a real card.
 */
#define POLL_BUDGET 1000000u
#define BLOCKS 3u
static uint8_t dma_storage[512], user[BLOCKS * 512], original[BLOCKS * 512];
static unsigned int cases;
static struct {
    bool init, read, card_sdhc, active, bar_set, dma_seen, acked, ended, checked;
    bool forbidden, io_error, poison;
    uint32_t ready_at, dma_at, transfer_at, cmd_calls[64], last_cmd;
    uint32_t fail_cmd, fail_cmd_at, fail_write_at, fail_read_at;
    uint16_t fail_read_addr;
    uint32_t crc_block, sector, data_cmds, config_pos, writes, starts, stops, bars;
    uint32_t dma_reads, transfer_reads, status_reads, delay1, delay1000;
    uint32_t event, failure_event, last_stop_event;
    const char *log;
} m;

static uint8_t pattern(uint32_t block, uint32_t byte) {
    return (uint8_t)(0x5a ^ (block * 17u) ^ byte);
}

static void expect_block(uint32_t block, bool copied) {
    for (uint32_t i = 0; i < 512; i++)
        assert(user[block * 512 + i] == (copied ? pattern(block, i) :
                                      original[block * 512 + i]));
}

static void pending_unchanged(void) {
    if (!m.read) {
        assert(memcmp(user, original, sizeof(user)) == 0);
    } else if (m.data_cmds && !m.checked) {
        expect_block(m.data_cmds - 1, false);
    }
}

static void fail_boundary(void) {
    m.forbidden = m.io_error = true;
    m.failure_event = ++m.event;
}

static void reset(bool init, bool read, bool sdhc) {
    memset(&m, 0, sizeof(m));
    m.init = init; m.read = read; m.card_sdhc = sdhc;
    m.ready_at = m.dma_at = m.transfer_at = 1;
    m.fail_cmd = UINT32_MAX; m.fail_cmd_at = 1;
    m.sector = 0x12345;
    _sdhc = sdhc; _rca = 0; _sectors = 0;
    _dma_buf = dma_storage; _dma_pa = 0x12345000;
    memset(dma_storage, 0xcc, sizeof(dma_storage));
    for (uint32_t i = 0; i < sizeof(user); i++)
        user[i] = read ? 0xa5 : (uint8_t)(i ^ (i >> 9));
    memcpy(original, user, sizeof(user));
    cases++;
}

static void test_log(const char *format, ...) { m.log = format; }

static void rtsx_delay_us(uint32_t us) {
    assert(!m.io_error);  /* A failed register transaction must not be retried. */
    if (m.init) { assert(us == 1000); m.delay1000++; }
    else { assert(us == 1); m.delay1++; }
}

static int sd_cmd(uint32_t index, uint32_t arg, uint32_t rsp, uint32_t *resp) {
    assert(!m.forbidden && index < 64);
    uint32_t previous = m.last_cmd;
    m.last_cmd = index;
    m.cmd_calls[index]++;
    if (m.init) {
        switch (index) {
        case 0: assert(arg == 0 && rsp == SD_RSP_TYPE_R0 && !resp); break;
        case 8: assert(previous == 0 && arg == 0x1aa && rsp == SD_RSP_TYPE_R1); break;
        case 55: assert((previous == 8 || previous == 41) && arg == 0 && rsp == SD_RSP_TYPE_R1); break;
        case 41: assert(previous == 55 && arg == 0x40ff8000 && rsp == SD_RSP_TYPE_R3); break;
        case 2: assert(previous == 41 && arg == 0 && rsp == SD_RSP_TYPE_R2); break;
        case 3: assert(previous == 2 && arg == 0 && rsp == SD_RSP_TYPE_R1); break;
        case 9: assert(previous == 3 && arg == 0x12340000 && rsp == SD_RSP_TYPE_R2); break;
        case 7: assert(previous == 9 && arg == 0x12340000 && rsp == SD_RSP_TYPE_R1 && m.writes == 1); break;
        case 16: assert(previous == 7 && arg == 512 && rsp == SD_RSP_TYPE_R1); break;
        default: assert(false);
        }
    } else {
        assert(index == (m.read ? 17u : 24u) && rsp == SD_RSP_TYPE_R1);
        assert(m.data_cmds < BLOCKS && !m.active);
        if (m.data_cmds) {
            assert(m.checked);
            expect_block(m.data_cmds - 1, m.read);
        }
        uint32_t sector = m.sector + m.data_cmds;
        assert(arg == (_sdhc ? sector : sector << 9));
        m.data_cmds++;
        m.config_pos = m.dma_reads = m.transfer_reads = m.status_reads = 0;
        m.bar_set = m.dma_seen = m.acked = m.ended = m.checked = false;
        pending_unchanged();
        if (!m.read)
            assert(memcmp(dma_storage, user + (m.data_cmds - 1) * 512, 512) == 0);
    }
    if (m.fail_cmd == index && m.cmd_calls[index] == m.fail_cmd_at) {
        fail_boundary();
        return -1;
    }
    if (resp) memset(resp, 0, 4 * sizeof(*resp));
    if (m.init) {
        if (index == 8) resp[0] = 0x1aa;
        if (index == 41)
            resp[0] = (m.card_sdhc ? 1u << 30 : 0) |
                      (m.ready_at && m.cmd_calls[41] == m.ready_at ? 1u << 31 : 0);
        if (index == 3) resp[0] = 0x12340000;
        if (index == 9) {
            /* Fixed valid CSD fixtures; no alternate capacity implementation. */
            if (m.card_sdhc) { resp[0] = 1u << 30; resp[2] = 3u << 16; }
            else { resp[1] = (9u << 16) | 1u; }
        }
    }
    return 0;
}

static int wr_reg(uint16_t addr, uint8_t mask, uint8_t data) {
    assert(!m.forbidden);
    pending_unchanged();
    m.writes++; m.event++;
    if (m.init) {
        assert(addr == SD_CFG1 && mask == SD_CLK_DIVIDE_MASK && data == SD_CLK_DIVIDE_0);
        assert(m.last_cmd == 9);
    } else {
        const uint16_t addresses[] = { IRQSTAT0, DMATC0 + 3, DMATC0 + 2,
            DMATC0 + 1, DMATC0, DMACTL, CARD_DATA_SOURCE, SD_CFG2,
            SD_BYTE_CNT_L, SD_BYTE_CNT_H, SD_BLOCK_CNT_L, SD_BLOCK_CNT_H,
            SD_TRANSFER, IRQSTAT0 };
        const uint8_t masks[] = { DMA_DONE_INT, 0xff, 0xff, 0xff, 0xff,
            0x33, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, DMA_DONE_INT };
        const uint8_t values[] = { DMA_DONE_INT, 0, 0, 2, 0,
            (m.read ? DMA_DIR_FROM_CARD : DMA_DIR_TO_CARD) | DMA_EN | DMA_512,
            RING_BUFFER, SD_NO_CALCULATE_CRC7 | SD_NO_WAIT_BUSY_END |
            SD_NO_CHECK_CRC7 | SD_RSP_LEN_0 | SD_NO_CHECK_WAIT_CRC_TO,
            0, 2, 1, 0, SD_TRANSFER_START |
            (m.read ? SD_TM_AUTO_READ_2 : SD_TM_AUTO_WRITE_3), DMA_DONE_INT };
        uint32_t pos = m.config_pos++;
        assert(pos < sizeof(addresses) / sizeof(addresses[0]));
        assert(addr == addresses[pos] && mask == masks[pos] && data == values[pos]);
        if (pos < 12) assert(!m.active && !m.bar_set);
        if (pos == 7) assert(!(data & SD_NO_CHECK_CRC16));
        if (pos == 12) assert(m.active && m.bar_set);
        if (pos == 13) assert(m.active && m.dma_seen && !m.transfer_reads);
    }
    if (m.writes == m.fail_write_at) { fail_boundary(); return -1; }
    if (!m.init && m.config_pos == 14) m.acked = true;
    return 0;
}

static void wr32(uint32_t off, uint32_t value) {
    assert(!m.init);
    pending_unchanged();
    m.event++;
    if (off == RTSX_HDBCTLR && value == STOP_DMA) {
        assert(m.starts && (m.acked || m.forbidden));
        m.stops++; m.active = false; m.last_stop_event = m.event;
        return;
    }
    assert(!m.forbidden && m.config_pos == 12);
    if (off == RTSX_HDBAR) {
        assert(value == (uint32_t)_dma_pa && !m.active && !m.bar_set);
        m.bars++; m.bar_set = true;
    } else {
        assert(off == RTSX_HDBCTLR && value == (TRIG_DMA | SDMA_MODE));
        assert(m.bar_set && !m.active);
        m.active = true; m.starts++;
        if (m.read) {
            for (uint32_t i = 0; i < 512; i++)
                dma_storage[i] = pattern(m.data_cmds - 1, i);
        } else {
            assert(memcmp(dma_storage, user + (m.data_cmds - 1) * 512, 512) == 0);
        }
    }
}

static int rd_reg(uint16_t addr, uint8_t *data) {
    assert(!m.init && !m.forbidden && data);
    pending_unchanged();
    uint32_t n, ready;
    uint8_t done;
    if (addr == IRQSTAT0) {
        assert(m.active && m.config_pos == 13 && !m.dma_seen);
        n = ++m.dma_reads; ready = m.dma_at; done = DMA_DONE_INT;
    } else if (addr == SD_TRANSFER) {
        assert(!m.active && m.acked && m.config_pos == 14 && !m.ended);
        n = ++m.transfer_reads; ready = m.transfer_at; done = SD_TRANSFER_END;
    } else {
        assert(addr == SD_STAT1 && m.ended && !m.active);
        n = ++m.status_reads; ready = 1; done = 0;
        assert(n == 1);
    }
    m.event++;
    assert(n <= POLL_BUDGET);
    if (addr == m.fail_read_addr && n == m.fail_read_at) {
        if (m.poison) *data = done; /* Even a DONE output cannot override failure. */
        fail_boundary();
        return -1;
    }
    *data = ready && n == ready ? done : 0;
    if (addr == IRQSTAT0 && *data) m.dma_seen = true;
    if (addr == SD_TRANSFER && *data) m.ended = true;
    if (addr == SD_STAT1) {
        if (m.crc_block == m.data_cmds) {
            *data = SD_CRC16_ERR;
            fail_boundary();
        } else { m.checked = true; }
    } else if (!*data && n == POLL_BUDGET) {
        m.forbidden = true; m.failure_event = ++m.event;
    }
    return 0;
}

static void expect_failure(uint32_t starts, uint32_t stops) {
    assert(m.starts == starts && m.stops == stops && !m.active);
    assert(m.last_stop_event > m.failure_event);
    assert(memcmp(user, original, sizeof(user)) == 0);
    assert(!m.checked);
}

static void test_init(void) {
    const uint32_t ready[] = { 1, 2000 };
    for (uint32_t hc = 0; hc < 2; hc++) {
        for (uint32_t i = 0; i < 2; i++) {
            reset(true, true, hc); m.ready_at = ready[i];
            assert(sd_init_card() == 0);
            assert(m.cmd_calls[55] == ready[i] && m.cmd_calls[41] == ready[i]);
            assert(m.delay1000 == ready[i] - 1 && m.cmd_calls[16] == 1);
            assert(_sdhc == (bool)hc && _rca == 0x12340000);
            assert(_sectors == (hc ? 4096u : 20u));
            assert(m.writes == 1 && !m.starts && !m.log);
        }
    }
    reset(true, true, true); m.ready_at = 0;
    assert(sd_init_card() == -1);
    assert(m.cmd_calls[55] == 2000 && m.cmd_calls[41] == 2000);
    assert(m.delay1000 == 2000 && !m.cmd_calls[2] && !m.writes);
    assert(!_rca && !_sectors && m.log && strstr(m.log, "ACMD41 timeout"));
    const uint32_t commands[] = { 55, 41 };
    for (uint32_t c = 0; c < 2; c++) {
        for (uint32_t i = 0; i < 2; i++) {
            reset(true, true, true); m.ready_at = 2000;
            m.fail_cmd = commands[c]; m.fail_cmd_at = ready[i];
            assert(sd_init_card() == -1);
            assert(m.cmd_calls[55] == ready[i]);
            assert(m.cmd_calls[41] == ready[i] - (commands[c] == 55));
            assert(m.delay1000 == ready[i] - 1 && !m.cmd_calls[2] && !m.writes);
            assert(!_rca && !_sectors);
        }
    }
    reset(true, true, true); m.fail_write_at = 1;
    assert(sd_init_card() == -1 && m.writes == 1 && !m.cmd_calls[7]);
}

static void test_dma_success(void) {
    const uint32_t ready[][2] = { {1, 1}, {POLL_BUDGET, 1},
        {1, POLL_BUDGET}, {POLL_BUDGET, POLL_BUDGET} };
    for (uint32_t read = 0; read < 2; read++) {
        for (uint32_t hc = 0; hc < 2; hc++) {
            for (uint32_t i = 0; i < 4; i++) {
                reset(false, read, hc);
                m.dma_at = ready[i][0]; m.transfer_at = ready[i][1];
                assert(sd_dma_xfer(m.sector, user, 1, read) == 0);
                assert(m.starts == 1 && m.stops == 1 && m.bars == 1 && m.writes == 14);
                assert(m.dma_reads == m.dma_at && m.transfer_reads == m.transfer_at);
                assert(m.delay1 == m.dma_at + m.transfer_at - 2 && m.status_reads == 1);
                assert(m.checked && !m.active && !m.log);
                expect_block(0, read); expect_block(1, false); expect_block(2, false);
            }
            reset(false, read, hc);
            assert(sd_dma_xfer(m.sector, user, BLOCKS, read) == 0);
            assert(m.data_cmds == BLOCKS && m.starts == BLOCKS && m.stops == BLOCKS);
            assert(m.bars == BLOCKS && m.writes == 14 * BLOCKS && !m.delay1);
            for (uint32_t b = 0; b < BLOCKS; b++) expect_block(b, read);
        }
    }
    reset(false, true, true);
    assert(sd_dma_xfer(m.sector, user, 0, true) == 0);
    assert(!m.data_cmds && !m.writes && !m.starts && !m.stops);
    assert(memcmp(user, original, sizeof(user)) == 0);
}

static void test_dma_errors(void) {
    const uint32_t read_rounds[] = { 1, 2, POLL_BUDGET };
    const uint16_t addresses[] = { IRQSTAT0, SD_TRANSFER, SD_STAT1 };
    for (uint32_t read = 0; read < 2; read++) {
        for (uint32_t phase = 0; phase < 2; phase++) {
            reset(false, read, true);
            if (phase == 0) m.dma_at = 0; else m.transfer_at = 0;
            assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
            expect_failure(1, phase == 0 ? 1 : 2);
            assert(m.log && strstr(m.log, phase == 0 ? "dma timeout" : "transfer end timeout"));
            assert(m.delay1 == POLL_BUDGET && !m.status_reads);
            if (phase == 0) assert(m.dma_reads == POLL_BUDGET && !m.transfer_reads && m.writes == 13);
            else assert(m.dma_reads == 1 && m.transfer_reads == POLL_BUDGET && m.writes == 14);
        }
        for (uint32_t a = 0; a < 3; a++) {
            for (uint32_t r = 0; r < (a == 2 ? 1u : 3u); r++) {
                for (uint32_t poison = 0; poison < 2; poison++) {
                    reset(false, read, true);
                    m.fail_read_addr = addresses[a]; m.fail_read_at = read_rounds[r];
                    m.poison = poison;
                    if (a == 0) m.dma_at = POLL_BUDGET;
                    if (a == 1) m.transfer_at = POLL_BUDGET;
                    assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
                    expect_failure(1, a == 0 ? 1 : 2);
                    assert(m.delay1 == read_rounds[r] - 1);
                    if (a == 0) assert(m.dma_reads == read_rounds[r] && !m.transfer_reads && !m.status_reads);
                    if (a == 1) assert(m.transfer_reads == read_rounds[r] && !m.status_reads);
                    if (a == 2) assert(m.status_reads == 1);
                }
            }
        }
        /* Every pre-trigger configuration write fails independently. */
        for (uint32_t w = 1; w <= 12; w++) {
            reset(false, read, true); m.fail_write_at = w;
            assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
            assert(m.writes == w && !m.starts && !m.stops && !m.bars);
            assert(!m.dma_reads && !m.transfer_reads && !m.status_reads && !m.delay1);
            assert(memcmp(user, original, sizeof(user)) == 0);
        }
        /* SD_TRANSFER start and the post-DMA ACK are also fallible. */
        for (uint32_t w = 13; w <= 14; w++) {
            reset(false, read, true); m.fail_write_at = w;
            assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
            expect_failure(1, 1);
            assert(m.writes == w && m.dma_reads == (w == 14) && !m.transfer_reads);
        }
        reset(false, read, true); m.crc_block = 1;
        assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
        expect_failure(1, 2);
        assert(m.status_reads == 1 && m.log && strstr(m.log, "data crc16 error"));
        reset(false, read, true); m.fail_cmd = read ? 17 : 24;
        assert(sd_dma_xfer(m.sector, user, 1, read) == -1);
        assert(!m.writes && !m.starts && !m.stops && !m.bars);
        assert(memcmp(user, original, sizeof(user)) == 0);

        /* A later block failure preserves that block and the remaining suffix;
         * successfully completed earlier blocks retain the existing semantics.
         */
        reset(false, read, false); m.crc_block = 2;
        assert(sd_dma_xfer(m.sector, user, BLOCKS, read) == -1);
        assert(m.data_cmds == 2 && m.starts == 2 && m.stops == 3 && !m.active);
        assert(m.last_stop_event > m.failure_event);
        expect_block(0, read); expect_block(1, false); expect_block(2, false);
    }
}

int main(void) {
    test_init(); test_dma_success(); test_dma_errors();
    printf("PASS: %u cases; original sd_init_card/sd_dma_xfer, full budgets, "
           "failure STOP/buffer ownership, multiblock SDHC/SDSC (host mocks only)\n", cases);
    return 0;
}
'''.replace("@PRELUDE@", PRELUDE).replace("@FUNCTIONS@", FUNCTIONS)


def run():
    clang = shlex.split(os.environ.get("CLANG", "clang"))
    resource = subprocess.check_output(clang + ["-print-resource-dir"], text=True).strip()
    # Use source-tree headers, not host or staged SDK substitutes, for the full TU.
    includes = [BSP / "include", BOARD / "include",
                REPO / "system/basic/libc/libewoksys/include",
                REPO / "system/basic/libc/libewoksys/ewoksys/include",
                REPO / "system/basic/libs/sd/include",
                REPO / "kernel/kernel/include",
                REPO / "kernel/platform/x86/arch/common/include",
                REPO / "kernel/lib/include"]
    with tempfile.TemporaryDirectory(prefix="strix-rtsx-host-") as directory:
        root = Path(directory)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        for opt in ("-O0", "-O2"):
            obj = root / ("bsp_rtsx" + opt + ".o")
            command = clang + ["--target=x86_64-none-elf", "-std=c99", opt,
                               "-ffreestanding", "-nostdinc", "-mno-red-zone",
                               "-Wall", "-Wextra", "-Werror",
                               "-isystem", str(Path(resource) / "include")]
            for include in includes:
                command += ["-I", str(include)]
            subprocess.run(command + ["-c", str(SOURCE_PATH), "-o", str(obj)],
                           check=True, timeout=60)
            print("PASS: full production TU, Clang x86_64 freestanding, real headers " + opt,
                  flush=True)
            binary = root / ("test" + opt)
            subprocess.run(clang + ["-std=c99", opt, "-g", "-Wall", "-Wextra",
                                    "-Werror", "-Wno-unused-variable",
                                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                                    "-fno-sanitize-recover=all", str(harness), "-o", str(binary)],
                           check=True, timeout=60)
            env = dict(os.environ, ASAN_OPTIONS="abort_on_error=1",
                       UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1")
            print("Run ASan/UBSan " + opt, flush=True)
            subprocess.run([str(binary)], env=env, check=True, timeout=120)
    print("Conclusion: host regression checks passed; no board validation or hardware success claim.")


if __name__ == "__main__":
    run()
