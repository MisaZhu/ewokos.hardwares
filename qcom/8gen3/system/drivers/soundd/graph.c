/* SPDX-License-Identifier: GPL-2.0-only */
/* AudioReach SPF graph bring-up, ported from gaokun-snd/graph.c.  The graph
 * is fixed at 48 kHz / S16_LE / stereo (MFC + WSA endpoint); soundd converts
 * whatever the client asked for into that format before submitting data.
 * The "hold" path keeps the graph configured after step 6 so it survives
 * client close/reopen, exactly like the reference persistent playback. */
#include "graph.h"
#include "protocol.h"
#include "gk_host.h"
#include <string.h>
#include <stdio.h>

static const struct { uint32_t type, id, inputs, outputs; } graph_modules[] = {
    {0x07001000, 0x6001, 0, 1}, {0x07001005, 0x6002, 1, 1},
    {0x07001003, 0x6003, 1, 1}, {0x07001002, 0x6004, 1, 1},
    {0x07001015, 0x6101, 1, 1}, {0x07001023, 0x6102, 1, 0},
};

static void graph_param(uint8_t *p, uint32_t instance, uint32_t param, uint32_t size)
{
    gk_audio_put32(p, instance);
    gk_audio_put32(p + 4, param);
    gk_audio_put32(p + 8, size);
}
static void graph_prop(uint8_t *p, uint32_t prop, uint32_t value)
{
    gk_audio_put32(p, prop);
    gk_audio_put32(p + 4, 4);
    gk_audio_put32(p + 8, value);
}
static uint32_t graph_open(uint8_t *p)
{
    uint32_t off = 40;
    graph_param(p + off, 1, 0x08001001, 96);
    gk_audio_put32(p + off + 16, 2);
    for (unsigned i = 0; i < 2; i++) {
        uint8_t *sg = p + off + 20 + 44 * i;
        gk_audio_put32(sg, i ? 0x4010 : 0x4001);
        gk_audio_put32(sg + 4, 3);
        graph_prop(sg + 8, 0x0800100e, 2);
        graph_prop(sg + 20, 0x0800100f, i ? 1 : 2);
        graph_prop(sg + 32, 0x08001010, 1);
    }
    off += 112;
    graph_param(p + off, 1, 0x08001000, 128);
    gk_audio_put32(p + off + 16, 2);
    for (unsigned i = 0; i < 2; i++) {
        uint8_t *c = p + off + 20 + 60 * i;
        gk_audio_put32(c, i ? 0x5010 : 0x5001);
        gk_audio_put32(c + 4, 4);
        gk_audio_put32(c + 8, 0x08001011);
        gk_audio_put32(c + 12, 8);
        gk_audio_put32(c + 16, 1);
        gk_audio_put32(c + 20, i ? 3 : 2);
        graph_prop(c + 24, 0x08001012, 1);
        graph_prop(c + 36, 0x08001013, 8192);
        graph_prop(c + 48, 0x08001014, 2);
    }
    off += 144;
    /* Match the Linux graph allocator's padded module-list allocation. */
    graph_param(p + off, 1, 0x08001002, 96);
    gk_audio_put32(p + off + 16, 2);
    uint8_t *ml = p + off + 20;
    for (unsigned group = 0; group < 2; group++) {
        unsigned first = group ? 4 : 0, count = group ? 2 : 4;
        gk_audio_put32(ml, group ? 0x4010 : 0x4001);
        gk_audio_put32(ml + 4, group ? 0x5010 : 0x5001);
        gk_audio_put32(ml + 8, count);
        for (unsigned i = 0; i < count; i++) {
            gk_audio_put32(ml + 12 + 8 * i, graph_modules[first + i].type);
            gk_audio_put32(ml + 16 + 8 * i, graph_modules[first + i].id);
        }
        ml += 12 + 8 * count;
    }
    off += 112;
    graph_param(p + off, 1, 0x08001003, 152);
    gk_audio_put32(p + off + 16, 6);
    for (unsigned i = 0; i < 6; i++) {
        uint8_t *m = p + off + 20 + 24 * i;
        gk_audio_put32(m, graph_modules[i].id);
        gk_audio_put32(m + 4, 1);
        gk_audio_put32(m + 8, 0x08001015);
        gk_audio_put32(m + 12, 8);
        gk_audio_put32(m + 16, graph_modules[i].inputs);
        gk_audio_put32(m + 20, graph_modules[i].outputs);
    }
    off += 168;
    graph_param(p + off, 1, 0x08001004, 88);
    gk_audio_put32(p + off + 16, 5);
    for (unsigned i = 0; i < 5; i++) {
        uint8_t *c = p + off + 20 + 16 * i;
        gk_audio_put32(c, graph_modules[i].id);
        gk_audio_put32(c + 4, 1);
        gk_audio_put32(c + 8, graph_modules[i + 1].id);
        gk_audio_put32(c + 12, 2);
    }
    return off + 104;
}

uint32_t gk_audio_graph_packet(uint8_t *p, uint32_t capacity, unsigned step, uint32_t token)
{
    if (!p || capacity < GK_AUDIO_GRAPH_PACKET_BYTES || step > 7) return 0;
    memset(p, 0, GK_AUDIO_GRAPH_PACKET_BYTES);
    uint32_t bytes = 0, opcode = 0x01001006;
    if (step == 0) {
        opcode = 0x01001000;
        bytes = graph_open(p);
    } else if (step == 1 || step == 2) {
        bytes = 88;
        graph_param(p + 40, step == 1 ? 0x6002 : 0x6003, 0x08001008, 32);
        gk_audio_put32(p + 56, 1);
        gk_audio_put32(p + 60, 0x09001000);
        gk_audio_put32(p + 64, 20);
        gk_audio_put16(p + 68, 16);
        gk_audio_put16(p + 70, 1);
        gk_audio_put16(p + 72, 16);
        gk_audio_put16(p + 74, 15);
        gk_audio_put16(p + 76, 1);
        gk_audio_put16(p + 78, step == 1 ? 1 : 3);
        gk_audio_put16(p + 82, 2);
        p[84] = 1; p[85] = 2;
    } else if (step == 3) {
        bytes = 64;
        graph_param(p + 40, 0x6004, 0x08001006, 8);
    } else if (step == 4) {
        bytes = 68;
        graph_param(p + 40, 0x6101, 0x08001024, 12);
        gk_audio_put32(p + 56, 48000);
        gk_audio_put16(p + 60, 16);
        gk_audio_put16(p + 62, 2);
        gk_audio_put16(p + 64, 1);
        gk_audio_put16(p + 66, 2);
    } else if (step == 5) {
        bytes = 152;
        graph_param(p + 40, 0x6102, 0x08001017, 16);
        gk_audio_put32(p + 56, 48000);
        gk_audio_put16(p + 60, 16);
        gk_audio_put16(p + 62, 2);
        gk_audio_put32(p + 64, 1);
        graph_param(p + 72, 0x6102, 0x08001018, 8);
        gk_audio_put32(p + 88, 1);
        graph_param(p + 96, 0x6102, 0x08001063, 16);
        gk_audio_put32(p + 112, 2);
        gk_audio_put32(p + 116, 1);
        gk_audio_put32(p + 120, 3);
        graph_param(p + 128, 0x6102, 0x08001176, 8);
    } else if (step == 6) {
        bytes = 88;
        graph_param(p + 40, 0x6001, 0x0800100c, 32);
        gk_audio_put32(p + 56, 1);
        gk_audio_put32(p + 60, 0x09001000);
        gk_audio_put32(p + 64, 36);
        gk_audio_put32(p + 68, 48000);
        gk_audio_put16(p + 72, 16);
        gk_audio_put16(p + 74, 1);
        gk_audio_put16(p + 76, 16);
        gk_audio_put16(p + 78, 15);
        gk_audio_put16(p + 80, 1);
        gk_audio_put16(p + 82, 2);
        p[84] = 1; p[85] = 2;
    } else {
        opcode = 0x01001004;
        bytes = 72;
        graph_param(p + 40, 1, 0x08001005, 16);
        gk_audio_put32(p + 56, 2);
        gk_audio_put32(p + 60, 0x4001);
        gk_audio_put32(p + 64, 0x4010);
    }
    gk_audio_put32(p, (bytes << 8) | 0x60);
    gk_audio_put32(p + 4, 0x302);
    gk_audio_put32(p + 8, step == 6 ? 0x10000000 : 1);
    gk_audio_put32(p + 12, step == 6 ? 0x6001 : 1);
    gk_audio_put32(p + 16, token);
    gk_audio_put32(p + 20, opcode);
    gk_audio_put32(p + 36, bytes - 40);
    return bytes;
}

static struct {
    unsigned initialized, step, waiting, prepared, failed, done, open_sent, send_recorded, hold;
    int response;
    uint32_t token, status;
    uint64_t deadline, last_wait_record;
    gk_audio_send_fn send;
    void *context;
    gk_audio_checkpoint_fn checkpoint;
    uint8_t packet[GK_AUDIO_GRAPH_PACKET_BYTES];
} graph_probe;

unsigned gaokun_audio_graph_is_open(void) { return graph_probe.open_sent; }
void gaokun_audio_graph_close_confirmed(void) { graph_probe.open_sent = 0; }

int gaokun_audio_graph_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    if (graph_probe.initialized || !send || !checkpoint) return -1;
    graph_probe.initialized = 1;
    graph_probe.token = 0x200;
    graph_probe.send = send;
    graph_probe.context = context;
    graph_probe.checkpoint = checkpoint;
    return 0;
}
int gaokun_audio_graph_open(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    int rc = gaokun_audio_graph_begin(send, context, checkpoint);
    if (!rc) graph_probe.hold = 1;
    return rc;
}
void gaokun_audio_graph_receive(const uint8_t *p, uint32_t bytes)
{
    if (!graph_probe.waiting || graph_probe.response || graph_probe.done || !p || bytes < 32) return;
    uint32_t h = gk_audio_le32(p), hdr = ((h >> 4) & 15U) * 4;
    if ((h & 15U) || hdr < 24 || hdr > bytes || bytes - hdr < 8 || (h >> 8) != bytes) return;
    uint32_t request_destination = graph_probe.step == 6 ? 0x6001 : 1;
    uint32_t request_source = graph_probe.step == 6 ? 0x10000000 : 1;
    static const uint32_t module_sources[] = {1, 0x6002, 0x6003, 0x6004, 0x6101, 0x6102, 0x6001, 1};
    uint32_t source = gk_audio_le32(p + 8);
    if ((gk_audio_le32(p + 4) & GK_AUDIO_GPR_DOMAIN_MASK) != 0x203 ||
        gk_audio_le32(p + 12) != request_source ||
        (source != request_destination && source != 1 && source != module_sources[graph_probe.step]) ||
        gk_audio_le32(p + 16) != graph_probe.token ||
        gk_audio_le32(p + 20) != GK_AUDIO_BASIC_RSP ||
        gk_audio_le32(p + hdr) != gk_audio_le32(graph_probe.packet + 20)) return;
    graph_probe.status = gk_audio_le32(p + hdr + 4);
    graph_probe.response = graph_probe.status ? -1 : 1;
}
static int graph_close_after_failure(void)
{
    graph_probe.failed = 1;
    graph_probe.waiting = graph_probe.prepared = graph_probe.send_recorded = 0;
    if (graph_probe.step == 7 || !graph_probe.open_sent) {
        if (graph_probe.open_sent)
            slog("8gen3-snd: PCM graph close unconfirmed; retaining DSP ownership until reboot\n");
        graph_probe.done = 1;
        return -1;
    }
    graph_probe.step = 7;
    graph_probe.token++;
    return 1;
}
static int graph_record(const char *name)
{
    if (!graph_probe.checkpoint(name)) return 0;
    graph_probe.failed = 1;
    return graph_probe.step == 7 ? 0 : -1;
}
int gaokun_audio_graph_poll(void)
{
    static const char *stages[] = {"PCM-graph-open", "PCM-decoder-format", "PCM-converter-format",
        "PCM-gain-muted", "PCM-MFC-format", "PCM-WSA-endpoint", "PCM-shmem-format", "PCM-graph-close"};
    if (!graph_probe.initialized) return -1;
    if (graph_probe.done) return graph_probe.failed ? -1 : 0;
    if (graph_probe.waiting) {
        if (!graph_probe.response) {
            uint64_t now = gk_now_ns();
            if (now < graph_probe.deadline) {
                if (now - graph_probe.last_wait_record >= 1000000000ULL) {
                    char name[64];
                    snprintf(name, sizeof(name), "PCM-graph-pending-%u", graph_probe.step);
                    if (graph_record(name)) return graph_close_after_failure();
                    graph_probe.last_wait_record = now;
                    slog("8gen3-snd: PCM graph waiting step=%u token=%u\n",
                         graph_probe.step, graph_probe.token);
                }
                return 1;
            }
            slog("8gen3-snd: PCM graph timeout step=%u token=%u\n",
                 graph_probe.step, graph_probe.token);
            return graph_close_after_failure();
        }
        slog("8gen3-snd: PCM graph step=%u token=%u status=%x\n",
             graph_probe.step, graph_probe.token, graph_probe.status);
        if (graph_probe.response < 0) return graph_close_after_failure();
        graph_probe.waiting = graph_probe.prepared = graph_probe.send_recorded = 0;
        graph_probe.token++;
        if (graph_probe.step == 6 && graph_probe.hold && !graph_probe.failed) {
            graph_probe.done = 1;
            return graph_probe.checkpoint("PCM-graph-configured-held") ? -1 : 0;
        }
        if (graph_probe.step++ == 7) {
            graph_probe.open_sent = 0;
            graph_probe.done = 1;
            if (graph_probe.checkpoint(graph_probe.failed ? "failed-PCM-graph-probe" : "PCM-graph-configured-closed"))
                graph_probe.failed = 1;
            slog("8gen3-snd: PCM graph probe closed result=%u; DMA and PCM offline\n", graph_probe.failed);
            return graph_probe.failed ? -1 : 0;
        }
    }
    if (!graph_probe.prepared) {
        if (graph_probe.checkpoint(stages[graph_probe.step])) {
            if (graph_probe.step != 7) return graph_close_after_failure();
            graph_probe.failed = 1;
        }
        graph_probe.prepared = 1;
        graph_probe.deadline = gk_now_ns() + 5000000000ULL;
    }
    uint32_t bytes = gk_audio_graph_packet(graph_probe.packet, sizeof(graph_probe.packet),
                                           graph_probe.step, graph_probe.token);
    if (!bytes) return graph_close_after_failure();
    if (!graph_probe.send_recorded) {
        char name[64];
        snprintf(name, sizeof(name), "PCM-graph-built-%u", graph_probe.step);
        if (graph_record(name)) return graph_close_after_failure();
        snprintf(name, sizeof(name), "PCM-graph-tx-enter-%u", graph_probe.step);
        if (graph_record(name)) return graph_close_after_failure();
        graph_probe.send_recorded = 1;
    }
    int rc = graph_probe.send(graph_probe.context, graph_probe.packet, bytes);
    if (rc < 0) return graph_close_after_failure();
    if (rc > 0) {
        if (graph_probe.send_recorded == 1) {
            char name[64];
            snprintf(name, sizeof(name), "PCM-graph-tx-blocked-%u", graph_probe.step);
            if (graph_record(name)) return graph_close_after_failure();
            graph_probe.send_recorded = 2;
        }
        if (gk_now_ns() < graph_probe.deadline) return 1;
        slog("8gen3-snd: PCM graph TX backpressure step=%u bytes=%u\n", graph_probe.step, bytes);
        return graph_close_after_failure();
    }
    if (!graph_probe.step) graph_probe.open_sent = 1;
    graph_probe.waiting = 1;
    graph_probe.response = 0;
    graph_probe.last_wait_record = gk_now_ns();
    graph_probe.deadline = graph_probe.last_wait_record + 5000000000ULL;
    slog("8gen3-snd: PCM graph sent step=%u bytes=%u token=%u src=%x dst=%x\n",
         graph_probe.step, bytes, graph_probe.token,
         gk_audio_le32(graph_probe.packet + 8), gk_audio_le32(graph_probe.packet + 12));
    char name[64];
    snprintf(name, sizeof(name), "PCM-graph-wait-%u", graph_probe.step);
    if (graph_record(name)) return graph_close_after_failure();
    return 1;
}