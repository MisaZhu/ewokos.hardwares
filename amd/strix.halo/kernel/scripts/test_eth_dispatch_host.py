#!/usr/bin/env python3
import os
from pathlib import Path
import subprocess
import tempfile

bsp = Path(__file__).resolve().parents[2] / "system/libs/bsp"
source = (bsp / "src/bsp_eth.c").read_text().split("static int _eth_backend;")[1]
source = "static int _eth_backend;" + source
harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static int calls[3], result[3];
#define BACKEND(name, n) \
static int name##_init(void) { calls[n]++; return result[n]; } \
static int name##_read_mac(uint8_t m[6]) { m[0] = n; return n; } \
static void name##_poll(void) { calls[n]++; } \
static int name##_pending_rx(void) { return n; } \
static int name##_can_write(void) { return n; } \
static int name##_read(void *p, uint32_t s) { (void)p; (void)s; return n; } \
static int name##_write(const void *p, uint32_t s) { (void)p; (void)s; return n; }
BACKEND(rtl8139, 0)
BACKEND(r8125, 1)
BACKEND(aqc113, 2)
static uint16_t r8125_irq_devid(void) { return 0x1234; }
static uint32_t r8125_irq_ack(void) { return 0x23; }
static void r8125_irq_enable(int enable) { (void)enable; }
#include "dispatch.c"
static void reset(int a, int b, int c) {
    memset(calls, 0, sizeof(calls));
    result[0] = a; result[1] = b; result[2] = c;
}
int main(void) {
    reset(0, 0, 0);
    assert(bsp_eth_init("auto") == 0 && _eth_backend == 0);
    assert(calls[0] == 1 && !calls[1] && !calls[2]);
    reset(-1, 0, 0);
    assert(bsp_eth_init("auto") == 0 && _eth_backend == 1);
    assert(calls[0] == 1 && calls[1] == 1 && !calls[2]);
    reset(-1, -1, 0);
    assert(bsp_eth_init("auto") == 0 && _eth_backend == 2);
    reset(0, 0, 0);
    assert(bsp_eth_init("aqc113") == 0 && _eth_backend == 2);
    assert(!calls[0] && !calls[1] && calls[2] == 1);
    assert(bsp_eth_pending_rx() == 2 && bsp_eth_can_write() == 2);
    assert(bsp_eth_read(0, 0) == 2 && bsp_eth_write(0, 0) == 2);
    uint8_t mac[6] = {0};
    assert(bsp_eth_read_mac(mac) == 2 && mac[0] == 2);
    bsp_eth_poll();
    assert(calls[2] == 2);
    reset(0, 0, -1);
    assert(bsp_eth_init("aqc113") == -1 && !calls[0] && !calls[1] && calls[2] == 1);
    reset(0, 0, 0);
    assert(bsp_eth_init("r8125") == 0 && _eth_backend == 1);
    assert(!calls[0] && calls[1] == 1 && !calls[2]);
    assert(bsp_eth_irq_devid() == 0x1234 && bsp_eth_irq_ack() == 0x23);
    bsp_eth_irq_enable(1);
    reset(0, 0, 0);
    assert(bsp_eth_init("rtl8139") == 0 && _eth_backend == 0);
    assert(bsp_eth_irq_devid() == 0 && bsp_eth_irq_ack() == 0);
    reset(0, 0, 0);
    assert(bsp_eth_init("invalid") == -1 && !calls[0] && !calls[1] && !calls[2]);
    puts("PASS: Ethernet auto preference/explicit backend/no silent fallback/dispatch (host simulation)");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="strix-eth-") as directory:
    root = Path(directory)
    (root / "dispatch.c").write_text(source)
    (root / "test.c").write_text(harness)
    binary = root / "test"
    subprocess.run([os.environ.get("CC", "clang"), "-std=c99", "-O2", "-g",
                    "-fsanitize=address,undefined", "-Wall", "-Wextra", "-Werror",
                    "-I", str(root), str(root / "test.c"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=30)
