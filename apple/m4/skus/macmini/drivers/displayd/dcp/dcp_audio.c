/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "dcp_audio.h"
#include "../afk.h"
#include "../utils.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>

#define DCP_AUDIO_EP_CLASSIC 0x29
#define DCP_AUDIO_EP_DESKTOP 0x2b

static afk_epic_ep_t* g_ep;
static afk_epic_service_t* g_srv;
static afk_epic_service_t* g_video_srv;
static int g_probe_ep;
static u8 g_cookie[32];
static int g_cookie_ok;

static void audio_service_init(afk_epic_service_t* service, const char* name,
        const char* eclass, s64 unit) {
    bool is_audio = name && strstr(name, "audio");
    printf("dcp-audio: service ep=0x%02x ch=%u name='%s' class='%s' unit=%lld%s\n",
            g_probe_ep, service->channel, name ? name : "",
            eclass ? eclass : "", (long long)unit, is_audio ? " [AUDIO]" : "");
    if (is_audio)
        g_srv = service;
    else
        g_video_srv = service;
}

static const afk_epic_service_ops_t audio_probe_ops[] = {
    { .name = "dcpav-audio-interface-epic", .init = audio_service_init },
    { .name = "dcpav-video-interface-epic", .init = audio_service_init },
    { .name = "DCPAVAudioInterface", .init = audio_service_init },
    { .name = "DCPAVSimpleVideoInterface", .init = audio_service_init },
    {},
};


struct epic_service_call {
    u8 pad0[2];
    u16 group;
    u32 command;
    u32 data_len;
    u32 magic;
    u8 pad1[48];
} PACKED;

static u32 audio_le32(const u8* p) {
    return (u32)p[0] | ((u32)p[1] << 8) | ((u32)p[2] << 16) | ((u32)p[3] << 24);
}
static u64 audio_le64(const u8* p) {
    return (u64)audio_le32(p) | ((u64)audio_le32(p + 4) << 32);
}
static void audio_put_le32(u8* p, u32 v) {
    p[0] = (u8)v; p[1] = (u8)(v >> 8); p[2] = (u8)(v >> 16); p[3] = (u8)(v >> 24);
}
static void audio_put_le64(u8* p, u64 v) {
    audio_put_le32(p, (u32)v); audio_put_le32(p + 4, (u32)(v >> 32));
}

static int audio_service_call(afk_epic_service_t* service, u16 group, u32 command,
        const void* data, size_t data_len, size_t data_pad,
        void* output, size_t output_len, size_t output_pad) {
    struct epic_service_call* call;
    void* bfr;
    size_t bfr_len = (data_len + data_pad > output_len + output_pad ?
            data_len + data_pad : output_len + output_pad) + sizeof(*call);
    size_t rx_len = bfr_len;
    int ret;

    bfr = calloc(1, bfr_len);
    if (!bfr)
        return -1;
    call = bfr;
    call->group = group;
    call->command = command;
    call->data_len = (u32)(data_len + data_pad);
    call->magic = 0x69706378;
    if (data_len)
        memcpy(bfr + sizeof(*call), data, data_len);
    ret = afk_epic_command(service->epic, (int)service->channel, SUBTYPE_STD_SERVICE,
            bfr, bfr_len, bfr, &rx_len);
    if (ret == 0) {
        if (rx_len < sizeof(*call)) {
            ret = -1;
        } else {
            memcpy(call, bfr, sizeof(*call));
            if (call->magic != 0x69706378 || call->group != group ||
                call->command != command ||
                call->data_len > rx_len - sizeof(*call))
                ret = -1;
            else if (output && output_len) {
                size_t n = call->data_len < output_len ? call->data_len : output_len;
                memset(output, 0, output_len);
                memcpy(output, bfr + sizeof(*call), n);
            }
        }
    }
    free(bfr);
    return ret;
}

static int audio_osobject_call(afk_epic_service_t* service, u16 group, u32 command,
        u8* output, size_t maxsize, size_t* used_out) {
    u8* body = calloc(1, 48 + maxsize);
    if (!body)
        return -1;
    audio_put_le64(body, maxsize);
    int ret = audio_service_call(service, group, command, body, 48, maxsize,
            body, 48 + maxsize, 0);
    if (ret == 0) {
        u64 used = audio_le64(body + 32);
        if (used > maxsize)
            used = maxsize;
        if (output && output != body)
            memcpy(output, body + 48, (size_t)used);
        if (used_out)
            *used_out = (size_t)used;
    }
    free(body);
    return ret;
}


static const u8* audio_find_format(const u8* blob, size_t len, u32 fmt, u32 ch,
        u32 bits, u32 rate) {
    u8 pat[16];
    audio_put_le32(pat + 0, fmt);
    audio_put_le32(pat + 4, ch);
    audio_put_le32(pat + 8, bits);
    audio_put_le32(pat + 12, rate);
    if (len < 32)
        return NULL;
    for (size_t i = 0; i + 32 <= len; i++) {
        if (memcmp(blob + i, pat, sizeof(pat)) == 0)
            return blob + i;
    }
    return NULL;
}

static void audio_link_probe(dcp_dev_t* dcp, const u8* cookie) {
    u8 body[64];
    u8 reply[64];
    memset(body, 0, sizeof(body));
    memcpy(body, cookie, 32);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: Prepare(6) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));

    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 7, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: Start(7) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    if (ret == 0 && audio_le32(reply + 48)) {
        rtkit_set_deadline(dcp->rtkit, 0);
        return;
    }

    memset(body, 0, sizeof(body));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 10, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: Stop(10) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 11, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: Unprepare(11) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
}

static void audio_probe_calls(dcp_dev_t* dcp) {
    u8 reply[96];
    memset(reply, 0, sizeof(reply));
    rtkit_set_deadline(dcp->rtkit, 3000000);
    int ret = audio_service_call(g_srv, 0, 4, NULL, 0, 32, reply, sizeof(reply), 0);
    printf("dcp-audio: Open(4) ret=%d status=%u opened=%llu\n", ret,
            audio_le32(reply), (unsigned long long)audio_le64(reply + 16));

    size_t max = 8192;
    u8* elems = calloc(1, max);
    size_t used = 0;
    ret = elems ? audio_osobject_call(g_srv, 1, 16, elems, max, &used) : -1;
    printf("dcp-audio: GetElements(g1,16) ret=%d used=%zu head=", ret, used);
    for (size_t i = 0; i < (used < 32 ? used : 32); i++)
        printf("%02x", elems ? elems[i] : 0);
    printf("\n");
    if (ret == 0 && elems && used) {
        FILE* f = fopen("/tmp/audio_elements.bin", "wb");
        if (f) { fwrite(elems, 1, used, f); fclose(f); }
    }
    if (ret == 0 && used >= 24) {
        for (size_t i = 0; i + 8 <= used && i < 512; i += 8) {
            if (audio_le32(elems + i) == 0x41554449u || audio_le32(elems + i) == 0x41554445u) {
                printf("dcp-audio: element tag at %zu: %08x %08x\n", i,
                        audio_le32(elems + i), audio_le32(elems + i + 4));
                break;
            }
        }
    }
    const u8* cookie = (ret == 0 && elems) ?
            audio_find_format(elems, used, 1, 2, 16, 48000) : NULL;
    if (cookie) {
        printf("dcp-audio: selected format 2ch/16/48000 cookie found\n");
        memcpy(g_cookie, cookie, sizeof(g_cookie));
        g_cookie_ok = 1;
        audio_link_probe(dcp, cookie);
    } else {
        printf("dcp-audio: no 2ch/16/48000 element found\n");
    }
    free(elems);

    u8 attrs[256];
    memset(attrs, 0, sizeof(attrs));
    used = 0;
    ret = audio_osobject_call(g_srv, 1, 18, attrs, sizeof(attrs), &used);
    printf("dcp-audio: GetProductAttrs(g1,18) ret=%d used=%zu head=", ret, used);
    for (size_t i = 0; i < (used < 32 ? used : 32); i++)
        printf("%02x", attrs[i]);
    printf("\n");
    if (ret == 0 && used) {
        FILE* f = fopen("/tmp/audio_attrs.bin", "wb");
        if (f) { fwrite(attrs, 1, used, f); fclose(f); }
    }
    rtkit_set_deadline(dcp->rtkit, 0);
}

static int probe_endpoint(dcp_dev_t* dcp, int ep) {
    g_probe_ep = ep;
    afk_epic_ep_t* epic = afk_epic_start_ep(dcp->afk, ep, audio_probe_ops, true);
    if (!epic) {
        printf("dcp-audio: ep 0x%02x start failed\n", ep);
        return -1;
    }
    int ret = afk_epic_start_interface(epic, dcp, 2, 0, 0);
    printf("dcp-audio: ep 0x%02x iface ret=%d matched=%d\n", ep, ret,
            g_srv ? 1 : 0);
    if (ret < 0 || !g_srv) {
        (void)afk_epic_shutdown_ep(epic);
        return -1;
    }
    g_ep = epic;
    return 0;
}

int dcp_audio_probe(dcp_dev_t* dcp) {
    if (!dcp || !dcp->afk)
        return -1;
    if (g_srv)
        return 0;
    if (probe_endpoint(dcp, DCP_AUDIO_EP_CLASSIC) == 0) {
        audio_probe_calls(dcp);
        return 0;
    }
    g_srv = NULL;
    g_video_srv = NULL;
    return -1;
}

int dcp_audio_stream_open_prepare(dcp_dev_t* dcp) {
    if (!dcp || !g_srv || !g_cookie_ok)
        return -1;
    u8 body[64], reply[64];
    int ok = 0;
    rtkit_set_deadline(dcp->rtkit, 3000000);
    for (int attempt = 0; attempt < 5 && !ok; attempt++) {
        memset(reply, 0, sizeof(reply));
        int ret = audio_service_call(g_srv, 0, 4, NULL, 0, 32,
                reply, sizeof(reply), 0);
        if (attempt == 0 || ret != 0)
            printf("dp-audio: Open(4) ret=%d status=%u opened=%llu\n", ret,
                    audio_le32(reply), (unsigned long long)audio_le64(reply + 16));
        if (ret != 0) {
            usleep(200000);
            continue;
        }
        memset(body, 0, sizeof(body));
        memcpy(body, g_cookie, 32);
        memset(reply, 0, sizeof(reply));
        ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
                reply, sizeof(reply), 0);
        if (ret == 0 && audio_le32(reply + 48) == 0) {
            ok = 1;
            break;
        }
        printf("dp-audio: Prepare(6) ret=%d r48=%u attempt=%d\n",
                ret, audio_le32(reply + 48), attempt);
        usleep(200000);
    }
    rtkit_set_deadline(dcp->rtkit, 0);
    return ok ? 0 : -1;
}

int dcp_audio_stream_start(dcp_dev_t* dcp) {
    if (!dcp || !g_srv || !g_cookie_ok)
        return -1;
    u8 body[64], reply[64];
    rtkit_set_deadline(dcp->rtkit, 3000000);
    memset(body, 0, sizeof(body));
    memcpy(body, g_cookie, 32);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 7, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    if (ret != 0 || audio_le32(reply + 48) != 0) {
        printf("dp-audio: Start(7) ret=%d r48=%u failed\n", ret,
                audio_le32(reply + 48));
        rtkit_set_deadline(dcp->rtkit, 0);
        return -1;
    }
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 8, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    if (ret != 0 || audio_le32(reply + 48) != 0) {
        printf("dp-audio: DidStart(8) ret=%d r48=%u failed\n", ret,
                audio_le32(reply + 48));
        rtkit_set_deadline(dcp->rtkit, 0);
        return -1;
    }
    rtkit_set_deadline(dcp->rtkit, 0);
    return 0;
}

int dcp_audio_stream_stop(dcp_dev_t* dcp) {
    if (!dcp || !g_srv)
        return -1;
    u8 body[64], reply[64];
    rtkit_set_deadline(dcp->rtkit, 3000000);
    memset(body, 0, sizeof(body));
    memcpy(body, g_cookie, 32);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 9, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: WillStop(9) ret=%d r48=%u\n", ret, audio_le32(reply + 48));
    memset(body, 0, sizeof(body));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 10, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: Stop(10) ret=%d r48=%u\n", ret, audio_le32(reply + 48));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 11, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: Unprepare(11) ret=%d r48=%u\n", ret, audio_le32(reply + 48));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 5, NULL, 0, 16, reply, sizeof(reply), 0);
    printf("dp-audio: Close(5) ret=%d status=%u\n", ret, audio_le32(reply));
    rtkit_set_deadline(dcp->rtkit, 0);
    return 0;
}

void dcp_audio_shutdown(dcp_dev_t* dcp) {
    (void)dcp;
    if (g_ep) {
        (void)afk_epic_shutdown_ep(g_ep);
        g_ep = NULL;
    }
    g_srv = NULL;
    g_video_srv = NULL;
}
