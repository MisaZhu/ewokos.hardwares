/* SPDX-License-Identifier: GPL-2.0-or-later */
#include "dcp_audio.h"
#include "../afk.h"
#include "../utils.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#define DCP_AUDIO_EP_CLASSIC 0x29
#define DCP_AUDIO_EP_DESKTOP 0x2b

static afk_epic_ep_t* g_ep;
static afk_epic_service_t* g_srv;
static afk_epic_service_t* g_video_srv;
static int g_probe_ep;
static u8 g_cookie[32];
static int g_cookie_ok;
static int g_link_v27;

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

static int audio_service_call_cb(afk_epic_service_t* service, u16 group, u32 idx,
        const void* data, size_t data_size, void* reply, size_t reply_size) {
    (void)data; (void)data_size; (void)reply; (void)reply_size;
    if (service == g_srv &&
            ((group == 2 && idx == 1) || (group == 0 && idx == 1))) {
        printf("dcp-audio: Terminate report\n");
        g_cookie_ok = 0;
    }
    return 0;
}

static const afk_epic_service_ops_t audio_probe_ops[] = {
    { .name = "dcpav-audio-interface-epic", .init = audio_service_init,
            .call = audio_service_call_cb },
    { .name = "dcpav-video-interface-epic", .init = audio_service_init,
            .call = audio_service_call_cb },
    { .name = "DCPAVAudioInterface", .init = audio_service_init,
            .call = audio_service_call_cb },
    { .name = "DCPAVSimpleVideoInterface", .init = audio_service_init,
            .call = audio_service_call_cb },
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
        u32 ioret = audio_le32(body + 16);
        if (ioret != 0) {
            printf("dcp-audio: osobj g=%u cmd=%u ioret=0x%08x max=%zu\n",
                    group, command, ioret, maxsize);
            ret = -1;
        } else {
            u64 used = audio_le64(body + 32);
            if (used > maxsize)
                used = maxsize;
            if (output && output != body)
                memcpy(output, body + 48, (size_t)used);
            if (used_out)
                *used_out = (size_t)used;
        }
    }
    free(body);
    return ret;
}


#define AV_OS_TYPE_DICT   1u
#define AV_OS_TYPE_ARRAY  2u
#define AV_OS_TYPE_INT64  4u
#define AV_OS_TYPE_SYMBOL 8u
#define AV_OS_TYPE_STRING 9u
#define AV_OS_TYPE_BLOB   10u
#define AV_OS_TYPE_BOOL   11u
#define AV_OS_MAX_DEPTH   32u

struct av_os_ctx {
    const u8* blob;
    size_t len;
    size_t pos;
};
struct av_os_tag {
    u32 size;
    u32 type;
};

static int av_os_bytes(struct av_os_ctx* c, size_t n, const u8** out) {
    if (c->pos > c->len || n > c->len - c->pos)
        return -1;
    *out = c->blob + c->pos;
    c->pos += n;
    return 0;
}

static int av_os_tag(struct av_os_ctx* c, struct av_os_tag* t) {
    const u8* p;
    u32 raw;
    if (c->pos > (size_t)-4)
        return -1;
    c->pos = (c->pos + 3u) & ~(size_t)3u;
    if (av_os_bytes(c, 4, &p) != 0)
        return -1;
    raw = audio_le32(p);
    if (((raw >> 29) & 3u) != 0u)
        return -1;
    t->size = raw & 0x00ffffffu;
    t->type = (raw >> 24) & 0x1fu;
    return 0;
}

static int av_os_skip(struct av_os_ctx* c, u32 depth) {
    struct av_os_tag t;
    const u8* p;
    u32 count;
    if (depth >= AV_OS_MAX_DEPTH || av_os_tag(c, &t) != 0)
        return -1;
    switch (t.type) {
    case AV_OS_TYPE_DICT:
    case AV_OS_TYPE_ARRAY:
        if (t.type == AV_OS_TYPE_DICT && t.size > 0x7fffffu)
            return -1;
        count = t.type == AV_OS_TYPE_DICT ? t.size * 2u : t.size;
        for (u32 i = 0; i < count; i++)
            if (av_os_skip(c, depth + 1u) != 0)
                return -1;
        return 0;
    case AV_OS_TYPE_INT64:
        return av_os_bytes(c, 8, &p);
    case AV_OS_TYPE_SYMBOL:
    case AV_OS_TYPE_STRING:
    case AV_OS_TYPE_BLOB:
        return av_os_bytes(c, t.size, &p);
    case AV_OS_TYPE_BOOL:
        return 0;
    default:
        return -1;
    }
}

static int av_os_key(struct av_os_ctx* c, const char* key) {
    struct av_os_ctx probe = *c;
    struct av_os_tag t;
    const u8* p;
    size_t klen = strlen(key);
    if (av_os_tag(&probe, &t) != 0)
        return 0;
    if (t.type != AV_OS_TYPE_STRING && t.type != AV_OS_TYPE_SYMBOL)
        return 0;
    if (av_os_bytes(&probe, t.size, &p) != 0)
        return 0;
    if ((t.size == klen && memcmp(p, key, klen) == 0) ||
            (t.size == klen + 1u && p[klen] == 0 &&
             memcmp(p, key, klen) == 0)) {
        *c = probe;
        return 1;
    }
    return 0;
}

static int av_os_int64(struct av_os_ctx* c, int64_t* v) {
    struct av_os_tag t;
    const u8* p;
    if (av_os_tag(c, &t) != 0 || t.type != AV_OS_TYPE_INT64 ||
            av_os_bytes(c, 8, &p) != 0)
        return -1;
    *v = (int64_t)audio_le64(p);
    return 0;
}

static int av_os_layout(struct av_os_ctx* c, u32* mask) {
    struct av_os_tag arr;
    *mask = 0;
    if (av_os_tag(c, &arr) != 0 || arr.type != AV_OS_TYPE_ARRAY)
        return -1;
    for (u32 i = 0; i < arr.size; i++) {
        struct av_os_tag dict;
        if (av_os_tag(c, &dict) != 0 || dict.type != AV_OS_TYPE_DICT)
            return -1;
        for (u32 k = 0; k < dict.size; k++) {
            if (av_os_key(c, "ActiveChannelCount")) {
                int64_t n = 0;
                if (av_os_int64(c, &n) != 0)
                    return -1;
                if (n >= 1 && n <= 16)
                    *mask |= 1u << (u32)n;
            } else if (av_os_skip(c, 1) != 0 || av_os_skip(c, 1) != 0) {
                return -1;
            }
        }
    }
    return 0;
}

/* Parse GetElements OSSerialize blob and select a PCM element cookie. */
static int audio_select_cookie(const u8* blob, size_t len, u32 rate, u32 bits,
        u32 channels, u8 cookie[32], size_t* cookie_len) {
    struct av_os_ctx c;
    struct av_os_tag top;
    int count = 0, found = 0;
    if (!blob || len < 8)
        return -1;
    c.blob = blob; c.len = len; c.pos = blob[0] == 0xd3u ? 4u : 0u;
    if (av_os_tag(&c, &top) != 0 || top.type != AV_OS_TYPE_ARRAY)
        return -1;
    for (u32 i = 0; i < top.size; i++) {
        struct av_os_tag dict;
        u32 el_rate = 0, el_bits = 0, el_mask = 0;
        u8 el_cookie[32];
        size_t el_clen = 0;
        memset(el_cookie, 0, sizeof(el_cookie));
        if (av_os_tag(&c, &dict) != 0 || dict.type != AV_OS_TYPE_DICT)
            return -1;
        for (u32 k = 0; k < dict.size; k++) {
            if (av_os_key(&c, "StreamSampleRate")) {
                int64_t v = 0;
                if (av_os_int64(&c, &v) != 0)
                    return -1;
                if (v > 0 && v <= 384000)
                    el_rate = (u32)v;
            } else if (av_os_key(&c, "SampleSize")) {
                int64_t v = 0;
                if (av_os_int64(&c, &v) != 0)
                    return -1;
                if (v > 0 && v <= 32)
                    el_bits = (u32)v;
            } else if (av_os_key(&c, "AudioChannelLayoutElements")) {
                if (av_os_layout(&c, &el_mask) != 0)
                    return -1;
            } else if (av_os_key(&c, "ElementData")) {
                struct av_os_tag bt;
                const u8* bp;
                if (av_os_tag(&c, &bt) != 0 || bt.type != AV_OS_TYPE_BLOB ||
                        av_os_bytes(&c, bt.size, &bp) != 0)
                    return -1;
                if (bt.size == 32u || bt.size == 24u) {
                    memcpy(el_cookie, bp, bt.size);
                    el_clen = bt.size;
                }
            } else if (av_os_skip(&c, 1) != 0 || av_os_skip(&c, 1) != 0) {
                return -1;
            }
        }
        if (el_rate && el_bits && el_mask && el_clen) {
            count++;
            if (el_rate == rate && (el_mask & (1u << channels)) != 0u) {
                int exact = (el_bits == bits);
                /* Prefer an exact bit-depth match; a fallback seen earlier
                 * must not block a later exact element. */
                if (!found || (exact && found != 1)) {
                    memset(cookie, 0, 32);
                    memcpy(cookie, el_cookie, el_clen);
                    *cookie_len = el_clen;
                    found = exact ? 1 : 2;
                }
            }
            if (count <= 8)
                printf("dcp-audio: element %d rate=%u bits=%u mask=0x%x clen=%u\n",
                        count, el_rate, el_bits, el_mask, (unsigned)el_clen);
        }
    }
    printf("dcp-audio: parsed %d elements found=%d\n", count, found);
    return found ? 0 : -1;
}

static void audio_fill_link_body(u8 body[64], int v27);
static int audio_link_reply_ok(const u8 reply[64], int v27);

static void audio_link_probe(dcp_dev_t* dcp, const u8* cookie) {
    (void)cookie;
    u8 body[64], reply[64];
    int v27 = 0;
    rtkit_set_deadline(dcp->rtkit, 3000000);
    audio_fill_link_body(body, 0);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    int prepared = (ret == 0 && audio_link_reply_ok(reply, 0));
    if (!prepared) {
        printf("dcp-audio: probe Prepare(6) ret=%d r48=%u\n",
                ret, audio_le32(reply + 48));
        audio_fill_link_body(body, 1);
        memset(reply, 0, sizeof(reply));
        ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
                reply, sizeof(reply), 0);
        if (ret == 0 && audio_link_reply_ok(reply, 1)) {
            v27 = 1;
            prepared = 1;
        } else {
            printf("dcp-audio: probe Prepare(6) v27 ret=%d r0=%u\n",
                    ret, audio_le32(reply));
        }
    }
    g_link_v27 = v27;
    if (prepared) {
        audio_fill_link_body(body, v27);
        memset(reply, 0, sizeof(reply));
        ret = audio_service_call(g_srv, 0, 7, body, sizeof(body), 0,
                reply, sizeof(reply), 0);
        printf("dcp-audio: probe Start(7) ret=%d r0=%u r48=%u\n", ret,
                audio_le32(reply), audio_le32(reply + 48));
    }
    audio_fill_link_body(body, v27);
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 9, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: probe WillStop(9) ret=%d r0=%u\n", ret,
            audio_le32(reply));
    audio_fill_link_body(body, v27);
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 10, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: probe Stop(10) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    audio_fill_link_body(body, v27);
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 11, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dcp-audio: probe Unprepare(11) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 5, NULL, 0, 16, reply, sizeof(reply), 0);
    printf("dcp-audio: probe Close(5) ret=%d status=%u\n", ret,
            audio_le32(reply));
    rtkit_set_deadline(dcp->rtkit, 0);
}

static void audio_probe_calls(dcp_dev_t* dcp) {
    u8 reply[96];
    memset(reply, 0, sizeof(reply));
    rtkit_set_deadline(dcp->rtkit, 3000000);
    int ret = audio_service_call(g_srv, 0, 4, NULL, 0, 32, reply, sizeof(reply), 0);
    printf("dcp-audio: Open(4) ret=%d status=%u opened=%llu\n", ret,
            audio_le32(reply), (unsigned long long)audio_le64(reply + 16));
    if (ret != 0) {
        rtkit_set_deadline(dcp->rtkit, 0);
        return;
    }

    size_t max = 32768;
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
    size_t cookie_len = 0;
    if (ret == 0 && elems &&
            audio_select_cookie(elems, used, 48000, 16, 2,
                g_cookie, &cookie_len) == 0) {
        printf("dcp-audio: selected format 2ch/16/48000 cookie len=%zu\n",
                cookie_len);
        g_cookie_ok = 1;
        audio_link_probe(dcp, g_cookie);
    } else {
        printf("dcp-audio: no 2ch/16/48000 element found\n");
        memset(reply, 0, sizeof(reply));
        ret = audio_service_call(g_srv, 0, 5, NULL, 0, 16,
                reply, sizeof(reply), 0);
        printf("dcp-audio: probe Close(5) ret=%d status=%u\n",
                ret, audio_le32(reply));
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
    if (g_srv) {
        if (!g_cookie_ok)
            audio_probe_calls(dcp);
        return g_cookie_ok ? 0 : -1;
    }
    static const int endpoints[] = {
        DCP_AUDIO_EP_CLASSIC, DCP_AUDIO_EP_DESKTOP,
    };
    for (unsigned i = 0; i < sizeof(endpoints) / sizeof(endpoints[0]); i++) {
        g_srv = NULL;
        g_video_srv = NULL;
        if (probe_endpoint(dcp, endpoints[i]) == 0) {
            audio_probe_calls(dcp);
            if (g_cookie_ok)
                return 0;
            if (g_ep) {
                (void)afk_epic_shutdown_ep(g_ep);
                g_ep = NULL;
            }
            g_srv = NULL;
            g_video_srv = NULL;
        }
    }
    g_srv = NULL;
    g_video_srv = NULL;
    return -1;
}

static void audio_fill_link_body(u8 body[64], int v27) {
    memset(body, 0, 64);
    if (v27) {
        /* Firmware 27 link calls take the PCM format at body+0. */
        audio_put_le32(body + 0, 1u);      /* LPCM */
        audio_put_le32(body + 4, 2u);      /* stereo */
        audio_put_le32(body + 8, 16u);     /* 16-bit */
        audio_put_le32(body + 12, 48000u); /* 48 kHz */
    } else {
        memcpy(body, g_cookie, 32);
    }
}

static int audio_link_reply_ok(const u8 reply[64], int v27) {
    return v27 ? (audio_le32(reply) == 1u) : (audio_le32(reply + 48) == 0u);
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
        audio_fill_link_body(body, 0);
        memset(reply, 0, sizeof(reply));
        ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
                reply, sizeof(reply), 0);
        if (ret == 0 && audio_link_reply_ok(reply, 0)) {
            g_link_v27 = 0;
            ok = 1;
            break;
        }
        printf("dp-audio: Prepare(6) ret=%d r48=%u attempt=%d\n",
                ret, audio_le32(reply + 48), attempt);
        memset(reply, 0, sizeof(reply));
        audio_fill_link_body(body, 1);
        ret = audio_service_call(g_srv, 0, 6, body, sizeof(body), 0,
                reply, sizeof(reply), 0);
        if (ret == 0 && audio_link_reply_ok(reply, 1)) {
            g_link_v27 = 1;
            printf("dp-audio: Prepare(6) v27 format body ok\n");
            ok = 1;
            break;
        }
        printf("dp-audio: Prepare(6) v27 ret=%d r0=%u attempt=%d\n",
                ret, audio_le32(reply), attempt);
        memset(reply, 0, sizeof(reply));
        (void)audio_service_call(g_srv, 0, 5, NULL, 0, 16,
                reply, sizeof(reply), 0);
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
    audio_fill_link_body(body, g_link_v27);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 7, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    if (!(ret == 0 && audio_link_reply_ok(reply, g_link_v27))) {
        if (!g_link_v27) {
            memset(reply, 0, sizeof(reply));
            audio_fill_link_body(body, 1);
            ret = audio_service_call(g_srv, 0, 7, body, sizeof(body), 0,
                    reply, sizeof(reply), 0);
            if (ret == 0 && audio_link_reply_ok(reply, 1)) {
                g_link_v27 = 1;
                printf("dp-audio: Start(7) v27 format body ok\n");
                goto did_start;
            }
        }
        printf("dp-audio: Start(7) ret=%d r0=%u r48=%u failed\n", ret,
                audio_le32(reply), audio_le32(reply + 48));
        rtkit_set_deadline(dcp->rtkit, 0);
        return -1;
    }
did_start:
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 8, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    if (ret != 0 || !audio_link_reply_ok(reply, g_link_v27))
        printf("dp-audio: DidStart(8) ret=%d r0=%u r48=%u (non-fatal)\n",
                ret, audio_le32(reply), audio_le32(reply + 48));
    rtkit_set_deadline(dcp->rtkit, 0);
    return 0;
}

int dcp_audio_stream_stop(dcp_dev_t* dcp) {
    if (!dcp || !g_srv)
        return -1;
    u8 body[64], reply[64];
    rtkit_set_deadline(dcp->rtkit, 3000000);
    audio_fill_link_body(body, g_link_v27);
    memset(reply, 0, sizeof(reply));
    int ret = audio_service_call(g_srv, 0, 9, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: WillStop(9) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    audio_fill_link_body(body, g_link_v27);
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 10, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: Stop(10) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    audio_fill_link_body(body, g_link_v27);
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 11, body, sizeof(body), 0,
            reply, sizeof(reply), 0);
    printf("dp-audio: Unprepare(11) ret=%d r0=%u r48=%u\n", ret,
            audio_le32(reply), audio_le32(reply + 48));
    memset(reply, 0, sizeof(reply));
    ret = audio_service_call(g_srv, 0, 5, NULL, 0, 16, reply, sizeof(reply), 0);
    printf("dp-audio: Close(5) ret=%d status=%u\n", ret, audio_le32(reply));
    rtkit_set_deadline(dcp->rtkit, 0);
    return 0;
}

void dcp_audio_reset_cookie(void) {
    if (g_cookie_ok)
        printf("dcp-audio: invalidating selected cookie\n");
    memset(g_cookie, 0, sizeof(g_cookie));
    g_cookie_ok = 0;
    g_link_v27 = 0;
}

void dcp_audio_shutdown(dcp_dev_t* dcp) {
    (void)dcp;
    if (g_ep) {
        (void)afk_epic_shutdown_ep(g_ep);
        g_ep = NULL;
    }
    memset(g_cookie, 0, sizeof(g_cookie));
    g_cookie_ok = 0;
    g_link_v27 = 0;
    g_probe_ep = 0;
    g_srv = NULL;
    g_video_srv = NULL;
}
