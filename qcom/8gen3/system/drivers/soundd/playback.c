/* SPDX-License-Identifier: GPL-2.0-only */
/* Persistent AudioReach playback session, ported from gaokun-snd/playback.c.
 * The reference guards its state with a spinlock because a host thread drives
 * playback_poll while clients call write/volume/control; on ewokos the soundd
 * feeder thread is the single owner of every entry point here (the vdevice
 * handlers only touch the front-end PCM ring), so the lock is gone and the
 * blocking control wait became a ticket polled from the same feeder loop. */
#include "playback.h"
#include "lpass.h"
#include "graph.h"
#include "memory.h"
#include "dma.h"
#include "protocol.h"
#include "gk_host.h"
#include <string.h>
#include <stdio.h>

enum { PB_LPASS=1, PB_GRAPH, PB_MAP, PB_PREPARE, PB_GAIN, PB_START, PB_ACTIVE, PB_VOLUME,
       PB_STOP, PB_FLUSH, PB_CLOSE, PB_UNMAP, PB_RELEASE, PB_FAILED };
enum { SLOT_FREE, SLOT_QUEUED, SLOT_DSP };
#define PB_SLOTS (GK_AUDIO_DMA_BYTES / GK_AUDIO_PERIOD_BYTES)
#define PB_TIMEOUT 5000000000ULL

static struct {
    unsigned phase, ready, accepting, running, may_run, amps, confirmed, fault, cleaning, volume;
    unsigned write_at, send_at, request, ticket, completed, control_result;
    unsigned command_volume, applied_volume;
    uint32_t control_sequence, data_sequence, handle, submitted, completed_buffers;
    struct { unsigned state; uint32_t bytes, token; uint64_t deadline; } slot[PB_SLOTS];
    uint8_t *buffer;
    gk_audio_send_fn send;
    void *context;
    gk_audio_checkpoint_fn checkpoint;
    unsigned command, waiting;
    int response;
    uint32_t opcode, token, status;
    uint64_t deadline, last_activity;
    uint8_t packet[GK_AUDIO_GRAPH_PACKET_BYTES];
} playback = {.volume = AUDIO_VOLUME_DEFAULT_PERCENT};

unsigned gaokun_audio_playback_ready(void)
{
    return playback.ready;
}
unsigned gaokun_audio_playback_can_write(void)
{
    return playback.ready && playback.accepting && !playback.fault &&
           playback.slot[playback.write_at].state == SLOT_FREE;
}
uint64_t gaokun_audio_playback_volume(uint64_t percent)
{
    if (percent > AUDIO_VOLUME_MAX_PERCENT) return 0;
    if (playback.fault) return 0;
    playback.volume = (unsigned)percent;
    return 1;
}
uint64_t gaokun_audio_playback_write(const void *data, uint64_t bytes)
{
    if (!data || !bytes || (bytes & 3U)) return 0;
    if (bytes > GK_AUDIO_PERIOD_BYTES) bytes = GK_AUDIO_PERIOD_BYTES;
    unsigned at = playback.write_at;
    if (!playback.ready || !playback.accepting || playback.fault ||
        playback.slot[at].state != SLOT_FREE) return 0;
    uint8_t *target = playback.buffer + at * GK_AUDIO_PERIOD_BYTES;
    memcpy(target, data, bytes);
    playback.slot[at].bytes = (uint32_t)bytes;
    playback.slot[at].state = SLOT_QUEUED;
    playback.write_at = (at + 1) % PB_SLOTS;
    return bytes;
}
uint64_t gaokun_audio_playback_control(unsigned stop)
{
    if (!playback.ready || playback.fault || playback.request) return 0;
    playback.request = stop ? 2 : 1;
    playback.accepting = 0;
    return ++playback.ticket;
}
uint64_t gaokun_audio_playback_control_state(uint64_t ticket)
{
    if (!ticket) return (uint64_t)-1;
    if (playback.fault || !playback.ready) return (uint64_t)-1;
    if (playback.completed != (unsigned)ticket) return 0;
    return playback.control_result ? 1 : (uint64_t)-1;
}
int gaokun_audio_playback_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint)
{
    if (playback.phase || !send || !checkpoint) return -1;
    playback.send = send;
    playback.context = context;
    playback.checkpoint = checkpoint;
    playback.control_sequence = 0x1000;
    if (gaokun_audio_lpass_open(send, context, checkpoint)) return -1;
    playback.phase = PB_LPASS;
    return 0;
}
void gaokun_audio_playback_abort(void)
{
    if (!playback.phase || playback.phase == PB_FAILED) return;
    playback.ready = playback.accepting = 0;
    playback.fault = 1;
    int muted = gaokun_audio_lpass_enable(0);
    playback.phase = PB_FAILED;
    if (playback.checkpoint) (void)playback.checkpoint("PCM-playback-quarantined");
    slog("8gen3-snd: playback quarantined; PA mute result=%d, uncertain DSP/DMA ownership retained until reboot\n", muted);
}
static void playback_fail(void)
{
    playback.ready = playback.accepting = 0;
    playback.fault = 1;
    (void)playback.checkpoint("PCM-playback-failed");
    slog("8gen3-snd: playback failure phase=%u opcode=%x status=%x; stopping DSP before DMA teardown\n",
         playback.phase, playback.opcode, playback.status);
    if (gaokun_audio_lpass_fw_managed()) {
        /* tw220: STOP/FLUSH/re-START of the firmware graph wedges the SoC
         * (verified live).  Quarantine without any further DSP command and
         * retain graph/DMA ownership until reboot. */
        gaokun_audio_playback_abort();
        return;
    }
    if (gaokun_audio_lpass_enable(0)) {
        gaokun_audio_playback_abort();
        return;
    }
    playback.amps = 0;
    if (playback.cleaning) {
        gaokun_audio_playback_abort();
        return;
    }
    playback.cleaning = 1;
    playback.command = playback.waiting = 0;
    playback.phase = playback.may_run ? PB_STOP : PB_CLOSE;
}
void gaokun_audio_playback_receive(const uint8_t *p, uint32_t bytes)
{
    if (playback.phase == PB_LPASS || playback.phase == PB_RELEASE) {
        gaokun_audio_lpass_receive(p, bytes);
        return;
    }
    if (playback.phase == PB_GRAPH) {
        gaokun_audio_graph_receive(p, bytes);
        return;
    }
    if (playback.phase == PB_MAP || playback.phase == PB_UNMAP) {
        gaokun_audio_memory_receive(p, bytes);
        return;
    }
    if (!p || bytes < 24) return;
    uint32_t h = gk_audio_le32(p), hdr = ((h >> 4) & 15U) * 4;
    if ((h & 15U) || hdr < 24 || hdr > bytes || (h >> 8) != bytes ||
        (gk_audio_le32(p + 4) & GK_AUDIO_GPR_DOMAIN_MASK) != 0x203) return;
    uint32_t op = gk_audio_le32(p + 20), token = gk_audio_le32(p + 16);
    if (op == 0x05001004 && bytes - hdr == 32 &&
        gk_audio_le32(p + 8) == 0x6001 && gk_audio_le32(p + 12) == 0x10000000) {
        for (unsigned i = 0; i < PB_SLOTS; i++) {
            if (playback.slot[i].state != SLOT_DSP || playback.slot[i].token != token) continue;
            if (gk_audio_le32(p + hdr) != gaokun_audio_dma_addr() + i * GK_AUDIO_PERIOD_BYTES ||
                gk_audio_le32(p + hdr + 4) != gaokun_audio_dma_addr_hi() ||
                gk_audio_le32(p + hdr + 8) != playback.handle ||
                gk_audio_le32(p + hdr + 16) || gk_audio_le32(p + hdr + 20) || gk_audio_le32(p + hdr + 24)) break;
            if (gk_audio_le32(p + hdr + 12) || gk_audio_le32(p + hdr + 28)) {
                playback.fault = 1;
                playback.accepting = 0;
            } else {
                playback.slot[i].state = SLOT_FREE;
                playback.confirmed = 1;
                playback.completed_buffers++;
                playback.last_activity = gk_now_ns();
            }
            break;
        }
        return;
    }
    if (playback.waiting && !playback.response && token == playback.token &&
        op == GK_AUDIO_BASIC_RSP && bytes - hdr >= 8 &&
        (gk_audio_le32(p + 8) == 1 ||
         ((playback.phase == PB_GAIN || playback.phase == PB_VOLUME) && gk_audio_le32(p + 8) == 0x6004)) &&
        gk_audio_le32(p + 12) == 1 &&
        gk_audio_le32(p + hdr) == playback.opcode) {
        playback.status = gk_audio_le32(p + hdr + 4);
        playback.response = playback.status ? -1 : 1;
    }
}
static int playback_command(unsigned phase)
{
    uint32_t bytes;
    if (!playback.command) {
        playback.token = ++playback.control_sequence;
        unsigned gain = phase == PB_GAIN || phase == PB_VOLUME;
        bytes = gk_audio_graph_packet(playback.packet, sizeof(playback.packet), gain ? 3 : 7, playback.token);
        if (gain) {
            playback.command_volume = playback.volume;
            gk_audio_put16(playback.packet + 56,
                           playback.command_volume * 0x2000U / AUDIO_VOLUME_MAX_PERCENT);
        } else {
            uint32_t op = phase == PB_PREPARE ? 0x01001001 : phase == PB_START ? 0x01001002 :
                          phase == PB_STOP ? 0x01001003 : phase == PB_FLUSH ? 0x01001005 : 0x01001004;
            gk_audio_put32(playback.packet + 20, op);
        }
        playback.opcode = gk_audio_le32(playback.packet + 20);
        playback.deadline = gk_now_ns() + PB_TIMEOUT;
        playback.response = playback.waiting = playback.status = 0;
        playback.command = bytes;
        char stage[64];
        snprintf(stage, sizeof(stage), "PCM-play-command-%x", playback.opcode);
        if (phase != PB_VOLUME && playback.checkpoint(stage)) return -1;
    }
    if (!playback.waiting) {
        int rc = playback.send(playback.context, playback.packet, playback.command);
        if (rc < 0) return -1;
        if (!rc) {
            playback.waiting = 1;
            if (playback.opcode == 0x01001002) playback.may_run = 1;
            playback.deadline = gk_now_ns() + PB_TIMEOUT;
        }
    }
    if (playback.response) {
        int rc = playback.response < 0 ? -1 : 0;
        playback.command = playback.waiting = 0;
        return rc;
    }
    return gk_now_ns() < playback.deadline ? 1 : -1;
}
static int playback_submit(void)
{
    for (unsigned sent = 0; sent < PB_SLOTS; sent++) {
        uint8_t p[68] = {0};
        unsigned at = playback.send_at;
        if (playback.request || playback.slot[at].state != SLOT_QUEUED) break;
        uint32_t length = playback.slot[at].bytes;
        if (++playback.data_sequence >= 0x80000000U) return -1;
        uint32_t token = 0x80000000U | playback.data_sequence;
        playback.slot[at].token = token;
        playback.slot[at].deadline = gk_now_ns() + PB_TIMEOUT;
        playback.slot[at].state = SLOT_DSP;
        gk_audio_put32(p, (sizeof(p) << 8) | 0x60);
        gk_audio_put32(p + 4, 0x302);
        gk_audio_put32(p + 8, 0x10000000);
        gk_audio_put32(p + 12, 0x6001);
        gk_audio_put32(p + 16, token);
        gk_audio_put32(p + 20, 0x0400100a);
        gk_audio_put32(p + 24, gaokun_audio_dma_addr() + at * GK_AUDIO_PERIOD_BYTES);
        gk_audio_put32(p + 28, gaokun_audio_dma_addr_hi());
        gk_audio_put32(p + 32, playback.handle);
        gk_audio_put32(p + 36, length);
        gaokun_audio_dma_publish();
        int rc = playback.send(playback.context, p, sizeof(p));
        if (rc > 0) playback.slot[at].state = SLOT_QUEUED;
        else if (!rc) playback.send_at = (at + 1) % PB_SLOTS;
        if (rc < 0) return -1;
        if (rc > 0) break;
        playback.submitted++;
        playback.last_activity = gk_now_ns();
        if (playback.submitted <= 4 || !(playback.submitted % 128))
            slog("8gen3-snd: PCM submitted token=%u bytes=%u slot=%u total=%u\n",
                 token, length, at, playback.submitted);
    }
    return 0;
}
int gaokun_audio_playback_poll(void)
{
    if (!playback.phase || playback.phase == PB_FAILED) return -1;
    int rc;
    switch (playback.phase) {
    case PB_LPASS:
        rc = gaokun_audio_lpass_poll();
        if (rc < 0) { gaokun_audio_playback_abort(); return -1; }
        if (!rc) {
            if (gaokun_audio_graph_open(playback.send, playback.context, playback.checkpoint)) { playback_fail(); break; }
            playback.phase = PB_GRAPH;
        }
        break;
    case PB_GRAPH:
        rc = gaokun_audio_graph_poll();
        if (rc < 0) { playback_fail(); break; }
        if (!rc) {
            if (gaokun_audio_memory_open(playback.send, playback.context, playback.checkpoint)) { playback_fail(); break; }
            playback.phase = PB_MAP;
        }
        break;
    case PB_MAP:
        rc = gaokun_audio_memory_poll();
        if (rc < 0) { playback_fail(); break; }
        if (!rc) {
            playback.handle = gaokun_audio_memory_handle();
            playback.buffer = gaokun_audio_dma_buffer();
            if (!playback.handle || !playback.buffer) { playback_fail(); break; }
            playback.phase = PB_PREPARE;
        }
        break;
    case PB_PREPARE: case PB_GAIN: case PB_VOLUME: case PB_START: case PB_STOP: case PB_FLUSH: case PB_CLOSE:
        if (playback.phase == PB_VOLUME && playback.fault) { playback_fail(); break; }
        if (playback.phase == PB_CLOSE && !gaokun_audio_graph_is_open()) rc = 0;
        else rc = playback_command(playback.phase);
        if (rc < 0) { playback_fail(); break; }
        if (rc) break;
        if (playback.phase == PB_PREPARE) playback.phase = PB_GAIN;
        else if (playback.phase == PB_GAIN || playback.phase == PB_VOLUME) {
            playback.applied_volume = playback.command_volume;
            playback.phase = playback.phase == PB_GAIN ? PB_START : PB_ACTIVE;
        }
        else if (playback.phase == PB_START) {
            playback.running = 1;
            playback.confirmed = 0;
            if (playback.checkpoint("PCM-ready-48k-stereo")) { playback_fail(); break; }
            playback.ready = 1;
            playback.accepting = playback.request ? 0 : 1;
            playback.phase = PB_ACTIVE;
            slog("8gen3-snd: PCM ready 48000Hz S16_LE stereo; 8 reusable DMA periods\n");
        } else if (playback.phase == PB_STOP) {
            playback.running = playback.may_run = 0;
            playback.phase = PB_FLUSH;
        } else if (playback.phase == PB_FLUSH) {
            memset(playback.slot, 0, sizeof(playback.slot));
            playback.write_at = playback.send_at = 0;
            playback.completed = playback.ticket;
            playback.control_result = 1;
            playback.request = 0;
            playback.accepting = !playback.cleaning;
            playback.phase = playback.cleaning ? PB_CLOSE : PB_ACTIVE;
        } else {
            gaokun_audio_graph_close_confirmed();
            if (playback.handle) {
                if (gaokun_audio_memory_unmap()) { gaokun_audio_playback_abort(); break; }
                playback.phase = PB_UNMAP;
            } else {
                if (gaokun_audio_lpass_close()) { gaokun_audio_playback_abort(); break; }
                playback.phase = PB_RELEASE;
            }
        }
        break;
    case PB_ACTIVE: {
        unsigned requested = playback.request, fault = playback.fault;
        unsigned queued = playback.slot[playback.send_at].state == SLOT_QUEUED;
        unsigned volume_changed = playback.volume != playback.applied_volume;
        unsigned occupied = 0;
        uint64_t now = gk_now_ns();
        for (unsigned i = 0; i < PB_SLOTS; i++) {
            if (playback.slot[i].state != SLOT_FREE) occupied = 1;
            if (playback.slot[i].state == SLOT_DSP && now >= playback.slot[i].deadline) fault = 1;
        }
        if (fault) { playback_fail(); break; }
        if (!requested && playback.running && playback.confirmed && occupied && !playback.amps) {
            if (gaokun_audio_lpass_enable(1)) { playback_fail(); break; }
            playback.amps = 1;
        }
        if (requested) {
            if (gaokun_audio_lpass_fw_managed()) {
                /* Persistent-graph mode: the DSP graph must never be
                 * STOP/FLUSH/re-STARTed on tw220 (the re-START after a stop
                 * wedges the whole SoC).  A client stop only resets the
                 * local slot ring; the graph keeps running idle, which is
                 * verified stable. */
                memset(playback.slot, 0, sizeof(playback.slot));
                playback.write_at = playback.send_at = 0;
                playback.completed = playback.ticket;
                playback.control_result = 1;
                playback.request = 0;
                playback.accepting = 1;
                break;
            }
            if (!playback.running) {
                memset(playback.slot, 0, sizeof(playback.slot));
                playback.write_at = playback.send_at = 0;
                playback.completed = playback.ticket;
                playback.control_result = 1;
                playback.request = 0;
                playback.accepting = 1;
                break;
            }
            if (gaokun_audio_lpass_enable(0)) { playback_fail(); break; }
            playback.amps = 0;
            playback.phase = PB_STOP;
        } else if (queued && !playback.running) playback.phase = PB_PREPARE;
        else if (volume_changed) playback.phase = PB_VOLUME;
        else if (playback.running && playback_submit()) playback_fail();
        else if (playback.amps && !occupied && now >= playback.last_activity &&
                 now - playback.last_activity >= 250000000ULL) {
            if (gaokun_audio_lpass_enable(0)) playback_fail();
            else playback.amps = 0;
        }
        break;
    }
    case PB_UNMAP:
        rc = gaokun_audio_memory_poll();
        if (rc < 0) { gaokun_audio_playback_abort(); break; }
        if (!rc) {
            playback.handle = 0;
            playback.buffer = 0;
            if (gaokun_audio_lpass_close()) { gaokun_audio_playback_abort(); break; }
            playback.phase = PB_RELEASE;
        }
        break;
    case PB_RELEASE:
        rc = gaokun_audio_lpass_poll();
        if (rc <= 0) {
            playback.phase = PB_FAILED;
            (void)playback.checkpoint("PCM-playback-stopped-error");
            slog("8gen3-snd: playback stopped after failure; teardown result=%d\n", rc);
        }
        break;
    default: gaokun_audio_playback_abort(); break;
    }
    return playback.phase == PB_FAILED ? -1 : 0;
}