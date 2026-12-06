/* SPDX-License-Identifier: GPL-2.0-only */
/* AUDIO_MAP / AUDIO_UNMAP of the PCM DMA window, ported from
 * gaokun-snd/memory.c.  The "hold" path keeps the mapping (and the DSP
 * handle) alive after the graph is configured so client close/reopen does
 * not have to rebuild the SMMU context. */
#include "memory.h"
#include "dma.h"
#include "protocol.h"
#include "gk_host.h"
#include <string.h>

#define AUDIO_MAP 0x0100100cU
#define AUDIO_UNMAP 0x0100100dU
#define AUDIO_MAP_REPLY 0x02001001U
#define AUDIO_MEMORY_PORT 0x10000000U
static struct {
    unsigned initialized, allocated, step, waiting, sent, recorded, failed, done, hold;
    int response;
    uint32_t token, handle, status;
    uint64_t deadline;
    gk_audio_send_fn send;
    void *context;
    gk_audio_checkpoint_fn checkpoint;
} memory_probe;

uint32_t gaokun_audio_memory_handle(void)
{
    return memory_probe.done && memory_probe.hold && !memory_probe.failed ? memory_probe.handle : 0;
}
int gaokun_audio_memory_open(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    int rc = gaokun_audio_memory_begin(send, context, checkpoint);
    if (!rc) memory_probe.hold = 1;
    return rc;
}
int gaokun_audio_memory_unmap(void)
{
    if (!gaokun_audio_memory_handle()) return -1;
    memory_probe.hold = memory_probe.done = 0;
    memory_probe.step = 1;
    memory_probe.token++;
    memory_probe.waiting = memory_probe.response = memory_probe.recorded = 0;
    memory_probe.deadline = gk_now_ns() + 5000000000ULL;
    return 0;
}

int gaokun_audio_memory_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    if (memory_probe.initialized || !send || !checkpoint) return -1;
    memory_probe.initialized = 1;
    memory_probe.token = 0x400;
    memory_probe.send = send;
    memory_probe.context = context;
    memory_probe.checkpoint = checkpoint;
    memory_probe.deadline = gk_now_ns() + 5000000000ULL;
    if (checkpoint("PCM-DMA-allocate")) {
        memory_probe.done = memory_probe.failed = 1;
        return -1;
    }
    return 0;
}
static uint32_t memory_packet(uint8_t p[44])
{
    uint32_t size = memory_probe.step ? 28 : 44;
    memset(p, 0, 44);
    gk_audio_put32(p, (size << 8) | 0x60);
    gk_audio_put32(p + 4, 0x302);
    gk_audio_put32(p + 8, AUDIO_MEMORY_PORT);
    gk_audio_put32(p + 12, 1);
    gk_audio_put32(p + 16, memory_probe.token);
    gk_audio_put32(p + 20, memory_probe.step ? AUDIO_UNMAP : AUDIO_MAP);
    if (memory_probe.step) gk_audio_put32(p + 24, memory_probe.handle);
    else {
        gk_audio_put16(p + 24, 3);
        gk_audio_put16(p + 26, 1);
        gk_audio_put32(p + 32, gaokun_audio_dma_addr());
        gk_audio_put32(p + 36, gaokun_audio_dma_addr_hi());
        gk_audio_put32(p + 40, GK_AUDIO_DMA_BYTES);
    }
    return size;
}
void gaokun_audio_memory_receive(const uint8_t *p, uint32_t bytes)
{
    if (!memory_probe.waiting || memory_probe.response || memory_probe.done || !p || bytes < 24) return;
    uint32_t h = gk_audio_le32(p), hdr = ((h >> 4) & 15U) * 4;
    if ((h & 15U) || hdr < 24 || hdr > bytes || (h >> 8) != bytes ||
        (gk_audio_le32(p + 4) & GK_AUDIO_GPR_DOMAIN_MASK) != 0x203 ||
        gk_audio_le32(p + 8) != 1 || gk_audio_le32(p + 12) != AUDIO_MEMORY_PORT ||
        gk_audio_le32(p + 16) != memory_probe.token) return;
    uint32_t op = gk_audio_le32(p + 20);
    if (!memory_probe.step && op == AUDIO_MAP_REPLY && bytes - hdr == 4) {
        memory_probe.handle = gk_audio_le32(p + hdr);
        if (memory_probe.handle) memory_probe.response = 1;
    } else if (op == GK_AUDIO_BASIC_RSP && bytes - hdr >= 8 &&
               gk_audio_le32(p + hdr) == (memory_probe.step ? AUDIO_UNMAP : AUDIO_MAP)) {
        memory_probe.status = gk_audio_le32(p + hdr + 4);
        if (memory_probe.step || memory_probe.status)
            memory_probe.response = memory_probe.status ? -1 : 1;
    }
}
static int memory_fail(void)
{
    memory_probe.failed = memory_probe.done = 1;
    if (!memory_probe.sent && memory_probe.allocated) {
        if (!gaokun_audio_dma_release()) memory_probe.allocated = 0;
    } else if (memory_probe.sent)
        slog("8gen3-snd: DMA DSP ownership unconfirmed; retaining buffer and tables until reboot\n");
    return -1;
}
int gaokun_audio_memory_poll(void)
{
    if (!memory_probe.initialized) return -1;
    if (memory_probe.done) return memory_probe.failed ? -1 : 0;
    if (!memory_probe.allocated) {
        int rc = gaokun_audio_dma_acquire(memory_probe.checkpoint);
        if (rc < 0) return memory_fail();
        if (rc > 0) return gk_now_ns() < memory_probe.deadline ? 1 : memory_fail();
        memory_probe.allocated = 1;
        memory_probe.deadline = gk_now_ns() + 5000000000ULL;
    }
    if (memory_probe.waiting) {
        if (!memory_probe.response) {
            if (gk_now_ns() < memory_probe.deadline) return 1;
            slog("8gen3-snd: DMA DSP timeout step=%u token=%u\n", memory_probe.step, memory_probe.token);
            return memory_fail();
        }
        slog("8gen3-snd: DMA DSP reply step=%u token=%u handle=%x status=%x\n",
             memory_probe.step, memory_probe.token, memory_probe.handle, memory_probe.status);
        if (memory_probe.response < 0) {
            if (!memory_probe.step) memory_probe.sent = 0;
            return memory_fail();
        }
        if (!memory_probe.step && memory_probe.hold) {
            memory_probe.done = 1;
            return memory_probe.checkpoint("PCM-DMA-mapped-held") ? -1 : 0;
        }
        if (memory_probe.step) {
            memory_probe.sent = 0;
            if (gaokun_audio_dma_release()) return memory_fail();
            memory_probe.allocated = 0;
            memory_probe.done = 1;
            if (memory_probe.checkpoint("PCM-DMA-mapped-unmapped")) memory_probe.failed = 1;
            return memory_probe.failed ? -1 : 0;
        }
        memory_probe.step = 1;
        memory_probe.token++;
        memory_probe.waiting = memory_probe.response = memory_probe.recorded = 0;
        memory_probe.deadline = gk_now_ns() + 5000000000ULL;
    }
    if (!memory_probe.recorded) {
        if (memory_probe.checkpoint(memory_probe.step ? "PCM-DMA-unmap" : "PCM-DMA-map")) {
            memory_probe.failed = 1;
            if (!memory_probe.step) return memory_fail();
        }
        memory_probe.recorded = 1;
    }
    uint8_t packet[44];
    uint32_t bytes = memory_packet(packet);
    int rc = memory_probe.send(memory_probe.context, packet, bytes);
    if (rc < 0) return memory_fail();
    if (rc > 0) return gk_now_ns() < memory_probe.deadline ? 1 : memory_fail();
    memory_probe.sent = memory_probe.waiting = 1;
    memory_probe.deadline = gk_now_ns() + 5000000000ULL;
    return 1;
}