#!/usr/bin/env python3
"""Compile the unmodified mailbox with simulated MMIO and monotonic time."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

BSP = Path(__file__).resolve().parents[2] / "system/libs/bsp"

MMIO = r"""
#ifndef HOST_MMIO_H
#define HOST_MMIO_H
#include <stdint.h>
uint32_t get32(uintptr_t addr);
void put32(uintptr_t addr, uint32_t value);
#endif
"""

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <bsp/amdxdna_mailbox.h>

#define REGS_SIZE 1024u
#define RAM_SIZE 16384u
#define DEAD 0xdeadfaceu
#define MAGIC 0x1d000000u
#define OPCODE 0x23456789u
#define REG_BASE 0x03000000u
#define RAM_BASE 0x03600000u

enum {
    NORMAL, NO_REPLY, SHORT_HEADER, SHORT_BODY, ZERO_SIZE, UNALIGNED_SIZE,
    BIG_SIZE, OVERFLOW_SIZE, BAD_VERSION, BAD_BODY_SIZE, BAD_RESERVED,
    BAD_ID, BAD_MAGIC, BAD_OPCODE, BAD_RX_TAIL, MISALIGNED_RX_TAIL,
    BAD_TOMBSTONE, END_OVERFLOW, EXTRA_AT_ACK, BAD_TAIL_AT_ACK,
    DELAY_REPLY, TWO_REPLIES, TOMBSTONE_ONLY, OLD_SEGMENT
};
static uint32_t regs[REGS_SIZE / 4], ram[RAM_SIZE / 4], desc[16];
static uintptr_t regs_base, ram_base;
static amdxdna_mailbox_t mb;
static uint32_t input[512], output[512];
static uint32_t expected_size, expected_opcode, expected_id;
static uint32_t tx_start, last_id, last_opcode;
static uint32_t max_rx_read, rx_reads, rx_limit;
static unsigned submissions, writes, ram_writes, acks, sleeps, checks;
static uint64_t fake_us, release_at, delay_at;
static uint32_t release_head;
static int mode, clock_bad, sleep_bad, ack_injected;
static int expect_tx_sleep;

static uint32_t *reg_word(uint32_t offset) {
    assert(!(offset & 3u) && offset < REGS_SIZE);
    return &regs[offset / 4];
}
static uint32_t *ram_word(uint32_t offset) {
    assert(!(offset & 3u) && offset < RAM_SIZE);
    return &ram[offset / 4];
}
static uint32_t off(unsigned index) {
    return desc[index] - (index == 2 || index == 6 ? RAM_BASE : REG_BASE);
}
static void raw_frame(uint32_t head, uint32_t size, uint32_t id,
        uint32_t opcode) {
    uint32_t addr = off(6) + head;
    *ram_word(addr) = size;
    *ram_word(addr + 4) = (1u << 16) | size;
    *ram_word(addr + 8) = id;
    *ram_word(addr + 12) = opcode;
    for (uint32_t i = 0; i < size; i += 4)
        *ram_word(addr + 16 + i) = 0xc0de0000u + i;
}
static void normal_reply(void) {
    uint32_t head = mb.rx_head;
    if (head == desc[7])
        head = 0;
    else if (head + 20 > desc[7]) {
        *ram_word(off(6) + head) = DEAD;
        head = 0;
    }
    raw_frame(head, 4, last_id, last_opcode);
    *reg_word(off(4)) = head + 20;
}
static void reply(void) {
    uint32_t head = mb.rx_head == desc[7] ? 0 : mb.rx_head;
    uint32_t addr = off(6) + head;
    if (mode == NO_REPLY || mode == DELAY_REPLY)
        return;
    if (mode == BAD_TOMBSTONE) {
        *ram_word(addr) = DEAD;
        *reg_word(off(4)) = head + 4;
        return;
    }
    if (mode == END_OVERFLOW) {
        *ram_word(addr) = 4;
        *reg_word(off(4)) = 4;
        return;
    }
    if (mode == TOMBSTONE_ONLY) {
        *ram_word(addr) = DEAD;
        *reg_word(off(4)) = 0;
        return;
    }
    normal_reply();
    if (head + 20 > desc[7])
        head = 0;
    addr = off(6) + head;
    switch (mode) {
    case SHORT_HEADER: *reg_word(off(4)) = head + 4; rx_limit = head + 4; break;
    case SHORT_BODY: *reg_word(off(4)) = head + 16; rx_limit = head + 16; break;
    case ZERO_SIZE: *ram_word(addr) = 0; break;
    case UNALIGNED_SIZE: *ram_word(addr) = 3; break;
    case BIG_SIZE: *ram_word(addr) = 2048; break;
    case OVERFLOW_SIZE: *ram_word(addr) = 0xfffffffcu; break;
    case BAD_VERSION: *ram_word(addr + 4) = (2u << 16) | 4; break;
    case BAD_BODY_SIZE: *ram_word(addr + 4) = (1u << 16) | 8; break;
    case BAD_RESERVED: *ram_word(addr + 4) |= 1u << 31; break;
    case BAD_ID: *ram_word(addr + 8) = last_id ^ 1; break;
    case BAD_MAGIC: *ram_word(addr + 8) = 0x2d000000u | (last_id & 255u); break;
    case BAD_OPCODE: *ram_word(addr + 12) = last_opcode ^ 1; break;
    case BAD_RX_TAIL: *reg_word(off(4)) = desc[7] + 4; break;
    case MISALIGNED_RX_TAIL: *reg_word(off(4)) = head + 19; break;
    case OLD_SEGMENT: *reg_word(off(4)) = 0; break;
    case TWO_REPLIES:
        raw_frame(head + 20, 4, last_id, last_opcode);
        *reg_word(off(4)) = head + 40;
        break;
    default: break;
    }
}
uint32_t get32(uintptr_t addr) {
    assert(!(addr & 3u));
    if (addr >= regs_base && addr - regs_base < REGS_SIZE)
        return *reg_word((uint32_t)(addr - regs_base));
    assert(addr >= ram_base && addr - ram_base < RAM_SIZE);
    uint32_t offset = (uint32_t)(addr - ram_base);
    /* Production must not speculatively read an unpublished header/body. */
    if (offset >= off(6) && offset < off(6) + desc[7]) {
        uint32_t end = offset - off(6) + 4;
        assert(!rx_limit || end <= rx_limit);
        if (end > max_rx_read) max_rx_read = end;
        ++rx_reads;
    }
    return *ram_word(offset);
}
void put32(uintptr_t addr, uint32_t value) {
    assert(!(addr & 3u));
    ++writes;
    if (addr >= ram_base && addr - ram_base < RAM_SIZE) {
        uint32_t offset = (uint32_t)(addr - ram_base);
        assert(offset >= off(2) && offset < off(2) + desc[3]);
        /* Before space becomes available, only the old-tail marker is legal. */
        if (expect_tx_sleep && fake_us < release_at)
            assert(offset == off(2) + mb.tx_tail && value == DEAD);
        *ram_word(offset) = value;
        ++ram_writes;
        return;
    }
    assert(addr >= regs_base && addr - regs_base < REGS_SIZE);
    uint32_t offset = (uint32_t)(addr - regs_base);
    assert(offset == off(0) || offset == off(5) || offset == off(5) + 4);
    *reg_word(offset) = value;
    if (offset == off(0)) {
        assert(value >= 16 + expected_size && value <= desc[3] - 4);
        tx_start = value - 16 - expected_size;
        uint32_t addr = off(2) + tx_start;
        assert(*ram_word(addr) == expected_size);
        assert(*ram_word(addr + 4) == ((1u << 16) | expected_size));
        last_id = *ram_word(addr + 8);
        last_opcode = *ram_word(addr + 12);
        assert(last_id == expected_id && last_opcode == expected_opcode);
        for (uint32_t i = 0; i < expected_size; i += 4)
            assert(*ram_word(addr + 16 + i) == input[i / 4]);
        ++submissions;
        /* Firmware consumes TX only after the host publishes its tail. */
        *reg_word(off(1)) = value;
        reply();
    } else if (offset == off(5) + 4) {
        assert(value == 0);
        assert(*reg_word(off(5)) == mb.rx_head);
        ++acks;
        if (!ack_injected && (mode == EXTRA_AT_ACK || mode == BAD_TAIL_AT_ACK)) {
            ack_injected = 1;
            if (mode == EXTRA_AT_ACK)
                normal_reply();
            else
                *reg_word(off(4)) = desc[7] + 4;
        }
    }
}
int clock_gettime(clockid_t clock_id, struct timespec *tp) {
    assert(clock_id == CLOCK_MONOTONIC);
    if (clock_bad) return -1;
    tp->tv_sec = (time_t)(fake_us / 1000000u);
    tp->tv_nsec = (long)(fake_us % 1000000u) * 1000;
    return 0;
}
int usleep(useconds_t us) {
    assert(us > 0 && us <= 1000);
    ++sleeps;
    fake_us += us;
    if (release_at && fake_us >= release_at) {
        *reg_word(off(1)) = release_head;
        release_at = 0;
        expect_tx_sleep = 0;
    }
    if (mode == DELAY_REPLY && fake_us >= delay_at && submissions) {
        normal_reply();
        mode = NORMAL;
    }
    return sleep_bad ? -1 : 0;
}
static void reset(void) {
    memset(&mb, 0, sizeof(mb));
    memset(regs, 0, sizeof(regs));
    memset(ram, 0xa5, sizeof(ram));
    regs_base = 0x12340000u;
    ram_base = 0x56780000u;
    uint32_t initial[16] = {
        REG_BASE + 0x20, REG_BASE + 0x28, RAM_BASE + 0x200, 64,
        REG_BASE + 0x50, REG_BASE + 0x60, RAM_BASE + 0x600, 64,
        0x55504e5f, 17, 6, 12, 0xffffffffu, 2, 3, 4
    };
    memcpy(desc, initial, sizeof(desc));
    for (unsigned i = 0; i < 512; ++i) input[i] = 0x12340000u + i;
    memset(output, 0x55, sizeof(output));
    expected_size = 4;
    expected_opcode = OPCODE;
    expected_id = MAGIC;
    submissions = writes = ram_writes = acks = sleeps = 0;
    rx_reads = max_rx_read = rx_limit = 0;
    fake_us = release_at = delay_at = 0;
    mode = NORMAL;
    clock_bad = sleep_bad = ack_injected = expect_tx_sleep = 0;
}
static void init_ok(void) {
    uint32_t snapshot[RAM_SIZE / 4];
    memcpy(snapshot, ram, sizeof(ram));
    assert(amdxdna_mailbox_init(&mb, regs_base, REGS_SIZE,
                ram_base, RAM_SIZE, desc) == 0);
    assert(mb.ready && !mb.bad && !mb.seq8 && !writes);
    assert(!memcmp(snapshot, ram, sizeof(ram)));
    assert(mb.regs == regs_base && mb.sram == ram_base);
    assert(mb.reg_size == REGS_SIZE && mb.sram_size == RAM_SIZE);
    assert(mb.tx_tail == *reg_word(off(0)) && mb.rx_head == *reg_word(off(5)));
    ++checks;
}
static void init_bad(void) {
    assert(amdxdna_mailbox_init(&mb, regs_base, REGS_SIZE,
                ram_base, RAM_SIZE, desc) == -1);
    assert(mb.bad && !mb.ready && !writes);
    ++checks;
}
static int call(uint32_t capacity) {
    expected_id = MAGIC | mb.seq8;
    return amdxdna_mailbox_call(&mb, expected_opcode, input,
            expected_size, output, capacity);
}
static void terminal(void) {
    assert(mb.bad && !mb.ready);
    unsigned submitted = submissions, written = writes;
    uint64_t now = fake_us;
    mode = NORMAL;
    normal_reply(); /* late reply, even with the correct ID/opcode */
    assert(call(sizeof(output)) == -1);
    assert(submissions == submitted && writes == written && fake_us == now);
    ++checks;
}
static void good_call(void) {
    assert(call(sizeof(output)) == 4);
    /* Non-zero firmware status/body is returned, not interpreted as failure. */
    assert(output[0] == 0xc0de0000u && output[1] == 0x55555555u);
    assert(mb.ready && !mb.bad && acks);
    ++checks;
}
static void test_init(void) {
    reset(); init_ok(); good_call();
    for (uint32_t major = 5; major <= 8; ++major)
        for (uint32_t minor = 0; minor <= 24; ++minor) {
            reset(); desc[10] = major; desc[11] = minor;
            if ((major == 6 && minor >= 12) || major == 7) init_ok();
            else init_bad();
        }
    reset(); desc[10] = 6; desc[11] = 0xffffffffu; init_ok();
    reset(); desc[10] = 7; desc[11] = 0xffffffffu; init_ok();
    reset(); desc[8] ^= 1; init_bad();
    for (unsigned idx = 0; idx < 8; ++idx) {
        if (idx == 3 || idx == 7) continue;
        reset(); desc[idx] -= (idx == 2 || idx == 6 ? RAM_BASE : REG_BASE);
        init_bad();
        reset(); desc[idx] += 1; init_bad();
        reset(); desc[idx] = 0xfffffffcu; init_bad();
    }
    for (unsigned idx = 3; idx <= 7; idx += 4)
        for (uint32_t size = 0; size <= 65; ++size) {
            reset(); desc[idx] = size;
            if (size == 64) init_ok(); else init_bad();
        }
    reset(); desc[5] = REG_BASE + REGS_SIZE - 4; init_bad(); /* ACK OOB */
    reset(); desc[1] = desc[0]; init_bad();
    reset(); desc[4] = desc[5] + 4; init_bad(); /* ACK alias */
    reset(); desc[6] = desc[2] + 32; init_bad(); /* ring overlap */
    reset(); desc[2] = RAM_BASE + RAM_SIZE - 60; init_bad();
    for (unsigned idx = 0; idx < 8; ++idx) {
        if (idx == 2 || idx == 3 || idx == 6 || idx == 7) continue;
        reset(); *reg_word(off(idx)) = 65; init_bad();
        reset(); *reg_word(off(idx)) = 68; init_bad();
        reset(); *reg_word(off(idx)) = 64; init_ok();
    }
    reset(); regs_base |= 1; init_bad();
    reset(); ram_base |= 1; init_bad();
    reset(); regs_base = 0; init_bad();
    reset(); ram_base = 0; init_bad();
    reset(); regs_base = (uintptr_t)-4; init_bad();
    reset(); ram_base = (uintptr_t)-4; init_bad();
    reset();
    assert(amdxdna_mailbox_init(&mb, regs_base, REGS_SIZE - 1,
                ram_base, RAM_SIZE, desc) == -1);
    assert(amdxdna_mailbox_init(&mb, regs_base, REGS_SIZE,
                ram_base, 0, desc) == -1);
    assert(amdxdna_mailbox_init(&mb, regs_base, REGS_SIZE,
                ram_base, RAM_SIZE, NULL) == -1);
    assert(amdxdna_mailbox_init(NULL, regs_base, REGS_SIZE,
                ram_base, RAM_SIZE, desc) == -1);
    assert(!writes);

    /* Dynamic offsets and high host addresses, exact mapping boundaries. */
    reset();
    if (sizeof(uintptr_t) > 4) {
        regs_base = (uintptr_t)0x123456780000ull;
        ram_base = (uintptr_t)0x876543210000ull;
    }
    desc[0] = REG_BASE + 0x110; desc[1] = REG_BASE + REGS_SIZE - 4;
    desc[4] = REG_BASE + 0x214; desc[5] = REG_BASE + REGS_SIZE - 8 - 8;
    desc[2] = RAM_BASE + RAM_SIZE - 256; desc[3] = 128;
    desc[6] = RAM_BASE + RAM_SIZE - 128; desc[7] = 128;
    *reg_word(off(0)) = *reg_word(off(1)) = 24;
    *reg_word(off(4)) = *reg_word(off(5)) = 28;
    init_ok();
    assert(mb.tx_tail_reg == 0x110 && mb.tx_head_reg == REGS_SIZE - 4);
    assert(mb.rx_head_reg == REGS_SIZE - 16 && mb.rx_tail_reg == 0x214);
    assert(mb.tx_buf == RAM_SIZE - 256 && mb.rx_buf == RAM_SIZE - 128);
    good_call(); assert(tx_start == 24 && mb.rx_head == 48);
}
static void test_tx(void) {
    /* Exhaustive aligned pointer pairs including head/tail == ring_size.
     * Check strict separation, reserved last word, and no unread overwrite. */
    const uint32_t bodies[] = {4, 8, 44};
    for (unsigned b = 0; b < 3; ++b)
        for (uint32_t h = 0; h <= 64; h += 4)
            for (uint32_t t = 0; t <= 64; t += 4) {
                reset(); expected_size = bodies[b];
                *reg_word(off(0)) = t; *reg_word(off(1)) = h;
                uint32_t pkg = 16 + expected_size;
                int wrap = t >= h && t + pkg > 60;
                int space = wrap ? pkg < h : (t >= h || t + pkg < h);
                init_ok();
                if (space) {
                    good_call();
                    assert(tx_start == (wrap ? 0 : t));
                    assert(submissions == 1 && mb.tx_tail <= 60);
                    assert(!sleeps);
                } else {
                    assert(call(sizeof(output)) == -1 && !submissions);
                    assert(fake_us == 1000000u && sleeps == 1000);
                    assert(mb.tx_tail == t && *reg_word(off(0)) == t);
                    terminal();
                }
                if (wrap && t < 64) assert(*ram_word(off(2) + t) == DEAD);
                for (uint32_t p = 0; p < 64; p += 4) {
                    int pending = h < t ? p >= h && p < t :
                        (h > t ? p >= h || p < t : 0);
                    if (pending) assert(*ram_word(off(2) + p) == 0xa5a5a5a5u);
                }
            }
    /* Exactly 64B packages are unsafe even though upstream accepts them. */
    reset(); expected_size = 48; init_ok();
    assert(call(sizeof(output)) == -1 && !submissions && !ram_writes); terminal();
    reset(); expected_size = 52; init_ok();
    assert(call(sizeof(output)) == -1 && !submissions); terminal();

    /* Full ring becomes writable only when tmp_tail < head, not equal. */
    reset(); *reg_word(off(0)) = 0; *reg_word(off(1)) = 20;
    init_ok(); release_at = 2000; release_head = 24; expect_tx_sleep = 1;
    good_call(); assert(sleeps == 2 && tx_start == 0);
    reset(); *reg_word(off(0)) = 60; *reg_word(off(1)) = 0;
    init_ok(); release_at = 2000; release_head = 24; expect_tx_sleep = 1;
    good_call(); assert(sleeps == 2 && tx_start == 0);
    assert(*ram_word(off(2) + 60) == DEAD);
    reset(); *reg_word(off(0)) = 4; *reg_word(off(1)) = 20;
    init_ok(); release_at = 2000; release_head = 0; expect_tx_sleep = 1;
    good_call(); assert(sleeps == 2 && tx_start == 4); /* re-evaluate head wrap */
    for (uint32_t h = 65; h <= 68; h += 3) {
        reset(); init_ok(); *reg_word(off(1)) = h;
        assert(call(sizeof(output)) == -1 && !submissions); terminal();
    }
}
static void test_rx(void) {
    for (int fault = SHORT_HEADER; fault <= BAD_TAIL_AT_ACK; ++fault) {
        reset(); init_ok(); mode = fault;
        if (fault == END_OVERFLOW) {
            /* Set both pointers before init so the original head is cached. */
            reset(); *reg_word(off(4)) = *reg_word(off(5)) = 60;
            init_ok(); mode = fault;
        }
        assert(call(sizeof(output)) == -1 && submissions == 1);
        if (fault == SHORT_HEADER) assert(rx_reads == 1 && max_rx_read == 4);
        if (fault == SHORT_BODY) assert(rx_reads == 1 && max_rx_read == 4);
        if (fault != EXTRA_AT_ACK && fault != BAD_TAIL_AT_ACK)
            assert(output[0] == 0x55555555u);
        terminal();
    }
    reset(); init_ok(); assert(call(3) == -1 && submissions == 1); terminal();
    reset(); init_ok(); assert(call(0) == -1 && submissions == 1); terminal();
    reset(); init_ok(); assert(call(7) == 4); /* byte capacity need not align */
    reset(); init_ok(); mode = TWO_REPLIES;
    assert(call(sizeof(output)) == -1); terminal();

    /* RX tombstone at physical last word, cached head==size, and size tail. */
    for (uint32_t h = 44; h <= 64; h += 4) {
        reset(); *reg_word(off(4)) = *reg_word(off(5)) = h; init_ok();
        good_call();
        assert(mb.rx_head == (h + 20 <= 64 ? h + 20 : 20));
        if (h + 20 > 64) assert(acks == 2);
    }
    reset(); *reg_word(off(4)) = *reg_word(off(5)) = 60; init_ok();
    mode = TOMBSTONE_ONLY;
    assert(call(sizeof(output)) == -1 && mb.rx_head == 0 && acks == 1);
    assert(fake_us == 5000000u); terminal();

    /* A response in the old contiguous segment of a wrapped producer. */
    reset(); *reg_word(off(4)) = *reg_word(off(5)) = 44; init_ok();
    mode = OLD_SEGMENT;
    good_call(); assert(mb.rx_head == 0 && acks == 2);
    /* Initial size/0 is logically empty, without reading unpublished SRAM. */
    reset(); *reg_word(off(5)) = 64; init_ok();
    good_call(); assert(mb.rx_head == 20 && acks == 2);
    reset(); *reg_word(off(5)) = 64; init_ok(); mode = EXTRA_AT_ACK;
    assert(call(sizeof(output)) == -1 && !submissions); terminal();

    reset(); init_ok(); mode = NO_REPLY;
    assert(call(sizeof(output)) == -1 && submissions == 1);
    assert(fake_us == 5000000u && sleeps == 5000); terminal();
    reset(); init_ok(); mode = DELAY_REPLY; delay_at = 4999000u;
    good_call(); assert(fake_us == 4999000u);
    reset(); init_ok(); mode = DELAY_REPLY; delay_at = 5000000u;
    assert(call(sizeof(output)) == -1 && fake_us == 5000000u); terminal();

    /* Stale responses and malformed RX producer pointers block TX itself. */
    reset(); raw_frame(0, 4, MAGIC, OPCODE); *reg_word(off(4)) = 20; init_ok();
    assert(call(sizeof(output)) == -1 && !submissions && !writes); terminal();
    for (uint32_t t = 65; t <= 68; t += 3) {
        reset(); init_ok(); *reg_word(off(4)) = t;
        assert(call(sizeof(output)) == -1 && !submissions); terminal();
    }
}
static void test_arguments_and_sequence(void) {
    const uint32_t sizes[] = {0, 1, 3, 2047, 2048, 0xfffffffcu};
    for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i) {
        reset(); init_ok(); expected_size = sizes[i];
        assert(call(sizeof(output)) == -1 && !submissions && !writes); terminal();
    }
    reset(); init_ok(); input[0] = DEAD;
    assert(call(sizeof(output)) == -1 && !submissions && !writes); terminal();
    reset(); init_ok();
    assert(amdxdna_mailbox_call(&mb, OPCODE, NULL, 4, output, 4) == -1);
    assert(!submissions); terminal();
    reset(); init_ok();
    assert(amdxdna_mailbox_call(&mb, OPCODE, input, 4, NULL, 4) == -1);
    assert(!submissions); terminal();
    reset(); init_ok();
    assert(amdxdna_mailbox_call(&mb, OPCODE,
                (const uint32_t *)((uintptr_t)input + 1), 4, output, 4) == -1);
    assert(!submissions); terminal();
    reset(); init_ok();
    assert(amdxdna_mailbox_call(&mb, OPCODE, input, 4,
                (uint32_t *)((uintptr_t)output + 1), 4) == -1);
    assert(!submissions); terminal();
    reset(); assert(call(sizeof(output)) == -1 && !writes);
    assert(amdxdna_mailbox_call(NULL, OPCODE, input, 4, output, 4) == -1);
    reset(); init_ok(); clock_bad = 1;
    assert(call(sizeof(output)) == -1 && !submissions); terminal();
    reset(); *reg_word(off(1)) = 20; init_ok(); sleep_bad = 1;
    assert(call(sizeof(output)) == -1 && !submissions && sleeps == 1); terminal();
    reset(); init_ok(); mode = NO_REPLY; sleep_bad = 1;
    assert(call(sizeof(output)) == -1 && submissions == 1 && sleeps == 1); terminal();

    /* Largest aligned 11-bit body, without changing the production protocol. */
    reset(); desc[3] = 4096; desc[2] = RAM_BASE + 4096;
    expected_size = 2044; init_ok(); good_call(); assert(mb.tx_tail == 2060);

    reset(); init_ok();
    for (unsigned i = 0; i < 300; ++i) {
        good_call();
        assert(last_id == (MAGIC | (i & 255u)));
        assert(mb.seq8 == (uint8_t)(i + 1));
    }
    assert(submissions == 300 && last_id == (MAGIC | 43));
}
int main(void) {
    test_init();
    test_tx();
    test_rx();
    test_arguments_and_sequence();
    printf("PASS: %u checks; descriptor/bounds/nonzero pointers, TX strict-full/"
           "reserve/wrap/tombstone, RX publication/wrap/ACK race, fatal timeout/"
           "stale rejection, seq8 wrap (unmodified production, host simulation)\n", checks);
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="strix-amdxdna-mailbox-") as directory:
        root = Path(directory)
        mmio = root / "ewoksys/mmio.h"
        mmio.parent.mkdir()
        mmio.write_text(MMIO)
        harness = root / "test.c"
        harness.write_text(HARNESS)
        compiler = shlex.split(os.environ.get("CC", "clang"))
        for optimization in ("-O0", "-O2"):
            binary = root / ("test" + optimization)
            subprocess.run(compiler + [
                "-std=c99", "-D_DEFAULT_SOURCE", "-Wall", "-Wextra", "-Werror",
                optimization, "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                "-I", str(root), "-I", str(BSP / "include"),
                str(BSP / "src/amdxdna_mailbox.c"), str(harness), "-o", str(binary),
            ], check=True)
            print(f"{optimization} + ASan/UBSan:", flush=True)
            subprocess.run([str(binary)], check=True, timeout=30)


if __name__ == "__main__":
    main()
