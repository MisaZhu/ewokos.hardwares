/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Apple T8132 SIO coprocessor bring-up for DisplayPort audio (protocol 10). */
#include "sio.h"
#include "asc.h"
#include "adt.h"
#include "dart.h"
#include "iova.h"
#include "pmgr.h"
#include "rtkit.h"
#include "m4_plat.h"
#include "utils.h"
#include <string.h>
#include <stdio.h>
#include <pthread.h>

#define SIO_PHYS 0x3ade00000ULL
#define SIO_SIZE 0x8000u
#define SIO_MBOX_PHYS 0x3ade08000ULL
#define SIO_MBOX_SIZE 0x4000u
#define SIO_DART_PATH "/arm-io/dart-sio"
#define SIO_CPU_CONTROL 0x44u
#define SIO_CPU_RUN BIT(4)

#define EP_SIO 0x20
#define SIO_MSG_DATA GENMASK(63, 32)
#define SIO_MSG_TYPE GENMASK(23, 16)
#define SIO_MSG_PARAM GENMASK(31, 24)
#define SIO_MSG_TAG GENMASK(13, 8)
#define SIO_MSG_EP GENMASK(7, 0)

#define SIO_MSG_START 0x2
#define SIO_MSG_SETUP 0x3
#define SIO_MSG_CONFIGURE 0x5
#define SIO_MSG_ISSUE 0x6
#define SIO_MSG_TERMINATE 0x8
#define SIO_MSG_ACK 0x65
#define SIO_MSG_NACK 0x66
#define SIO_MSG_STARTED 0x67
#define SIO_MSG_REPORT 0x68

#define SIO_SEGMENTS 0xaaa
#define SIO_SEGMENT_SIZE 12
#define SIO_RESPONSES 0x1cc0
#define SIO_RESPONSE_SIZE 16

#define SIO_DESC_BASE_OFF 56
#define SIO_DESC_SIZE 48

struct sio_coproc_desc {
    u32 pad1;
    u32 flag;
    u64 unk;
    u64 iova;
    u64 size;
    u64 pad2;
    u64 pad3;
} PACKED;
_Static_assert(sizeof(struct sio_coproc_desc) == SIO_DESC_SIZE, "SIO desc size");

static volatile u8* g_regs;
static rtkit_dev_t* g_rtk;
static int g_ready;
static dart_dev_t* g_dart;
static iova_domain_t* g_iovad;
static u32 g_tag;
static int g_proto;
static int g_configured_ch = -1;
static u32 g_call_timeout_us = 300000u;
static struct rtkit_buffer g_seg_bfr;
static struct rtkit_buffer g_resp_bfr;
static struct rtkit_buffer g_pcm_bfr;
static u32 g_reports[128];
#define SIO_DP_PERIODS 8
#define SIO_DP_PERIOD_BYTES 8192u
#define SIO_DP_BYTES (SIO_DP_PERIODS * SIO_DP_PERIOD_BYTES)
#define SIO_DP_STAGE_BYTES (256u * 1024u)
static u8* g_dp_stage;
static u32 g_dp_stage_rd;
static u32 g_dp_stage_wr;
static u32 g_dp_stage_used;
static int g_dp_active;
static unsigned int g_dp_ch = 0x66;
static u32 g_dp_next_slot;
static u32 g_dp_reports;
static u32 g_dp_periods;
static u32 g_dp_bytes;
static pthread_mutex_t g_dp_lock = PTHREAD_MUTEX_INITIALIZER;

static u8 sio_next_tag(void) {
    g_tag = (g_tag % 15u) + 1u;
    return (u8)g_tag;
}

static int sio_call(u32 type, u32 ep, u32 param, u32 data, u32 expect_type,
        u32* out_data) {
    u8 tag = sio_next_tag();
    u64 msg = ((u64)data << 32) | ((u64)(param & 0xffu) << 24) |
            ((u64)(type & 0xffu) << 16) | ((u64)tag << 8) | (ep & 0xffu);
    struct rtkit_message m = { .ep = EP_SIO, .msg = msg };
    if (!rtkit_send(g_rtk, &m)) {
        printf("sio: send failed type=0x%x ep=0x%x\n", type, ep);
        return -1;
    }
    u64 deadline = timeout_calculate(g_call_timeout_us);
    int other_logs = 0;
    while (!timeout_expired(deadline)) {
        struct rtkit_message r;
        int rr = rtkit_recv(g_rtk, &r);
        if (rr < 0)
            return -2;
        if (rr == 0) {
            usleep(100);
            continue;
        }
        if (r.ep != EP_SIO)
            continue;
        u32 rtype = (u32)FIELD_GET(SIO_MSG_TYPE, r.msg);
        u32 rtag = (u32)FIELD_GET(SIO_MSG_TAG, r.msg);
        u32 rep = (u32)FIELD_GET(SIO_MSG_EP, r.msg);
        u32 rdata = (u32)FIELD_GET(SIO_MSG_DATA, r.msg);
        if (rtype == SIO_MSG_REPORT) {
            if (rep < 128)
                g_reports[rep]++;
            continue;
        }
        if (rtype != SIO_MSG_ACK && rtype != SIO_MSG_NACK &&
            rtype != SIO_MSG_STARTED) {
            if (other_logs++ < 4)
                printf("sio: other msg type=0x%x tag=%u ep=0x%x data=0x%x\n",
                        rtype, rtag, rep, rdata);
            continue;
        }
        if (rtag != tag) {
            if (other_logs++ < 4)
                printf("sio: late reply type=0x%x tag=%u ep=0x%x want_tag=%u\n",
                        rtype, rtag, rep, tag);
            continue;
        }
        if (rtype == SIO_MSG_NACK) {
            printf("sio: NACK type=0x%x ep=0x%x tag=%u\n", type, ep, tag);
            return 0;
        }
        if (rtype != expect_type) {
            printf("sio: unexpected reply type=0x%x (want 0x%x) tag=%u ep=0x%x\n",
                    rtype, expect_type, tag, rep);
            continue;
        }
        if (expect_type != SIO_MSG_STARTED && rep != (ep & 0xffu)) {
            printf("sio: reply ep=0x%x want 0x%x\n", rep, ep);
            continue;
        }
        if (out_data)
            *out_data = rdata;
        return 1;
    }
    printf("sio: timeout type=0x%x ep=0x%x tag=%u\n", type, ep, tag);
    return -1;
}

static int sio_set_param(u32 key, u32 val) {
    int r = sio_call(SIO_MSG_SETUP, key >> 8, key & 0xffu, val, SIO_MSG_ACK, NULL);
    if (r != 1) {
        printf("sio: set_param key=0x%x val=0x%x ret=%d\n", key, val, r);
        return -1;
    }
    return 0;
}

static const struct {
    u64 iova;
    u64 phys;
    u32 size;
} sio_reserved_fallback[] = {
    { 0x10000000000ULL, 0x10000d20000ULL, 0x1c000u },
    { 0x1000001c000ULL, 0x1000128c000ULL, 0xf8000u },
    { 0x00000030000ULL, 0x103e08cc000ULL, 0x4000u },
    { 0x00000034000ULL, 0x103e08ac000ULL, 0x20000u },
    { 0x00000054000ULL, 0x103e08a8000ULL, 0x4000u },
    { 0x00000058000ULL, 0x103e08a4000ULL, 0x4000u },
};

static int sio_map_one_map(u64 iova, u64 phys, u32 size) {
    if (dart_translate_silent(g_dart, (uintptr_t)iova))
        return 0;
    if (dart_map_flags(g_dart, (uintptr_t)iova,
                (void*)(uintptr_t)phys, size, 0) != 0) {
        printf("sio: dart map resv failed iova=0x%llx size=0x%x\n",
                (unsigned long long)iova, size);
        return -1;
    }
    return 0;
}

static int sio_map_reserved(void) {
    struct adt_reserved_map maps[12];
    int n = adt_get_dt_reserved_maps(0x3ade00000ULL, false, maps,
            (int)ARRAY_SIZE(maps));
    if (n > 0) {
        for (int i = 0; i < n; i++) {
            if (sio_map_one_map(maps[i].iova, maps[i].phys, maps[i].size) != 0)
                return -1;
        }
        return 0;
    }
    for (unsigned i = 0; i < ARRAY_SIZE(sio_reserved_fallback); i++) {
        if (sio_map_one_map(sio_reserved_fallback[i].iova,
                    sio_reserved_fallback[i].phys,
                    sio_reserved_fallback[i].size) != 0)
            return -1;
    }
    return 0;
}

int sio_probe(void) {
    if (g_ready)
        return 0;
    printf("sio: probe step1 pmgr\n");
    if (pmgr_adt_power_enable("sio_cpu") != 0) {
        printf("sio: pmgr sio_cpu enable failed\n");
        return -1;
    }
    if (pmgr_adt_power_enable("dpa1") != 0)
        printf("sio: pmgr dpa1 enable failed\n");
    printf("sio: probe step2 regs\n");
    g_regs = (volatile u8*)m4_map_mmio(SIO_PHYS, SIO_SIZE);
    if (!g_regs) {
        printf("sio: register map failed\n");
        return -1;
    }
    printf("sio: probe step3 dart\n");
    g_dart = dart_init_adt(SIO_DART_PATH, 0, 0, true);
    if (!g_dart) {
        printf("sio: dart init failed\n");
        return -1;
    }
    printf("sio: probe step4 dart stream\n");
    if (dart_add_stream(g_dart, 0) != 0)
        printf("sio: dart stream attach failed\n");
    printf("sio: probe step5 map reserved\n");
    if (sio_map_reserved() != 0)
        return -1;
    printf("sio: probe step6 iovad\n");
    u64 vm_base = dart_vm_base(g_dart);
    g_iovad = iovad_init(vm_base + 0x10000000ULL, vm_base + 0x20000000ULL);
    if (!g_iovad) {
        printf("sio: iovad init failed (vm=0x%llx)\n", (unsigned long long)vm_base);
        return -1;
    }
    printf("sio: probe step7 asc\n");
    asc_dev_t* asc = asc_init_phys(SIO_MBOX_PHYS, SIO_MBOX_SIZE);
    if (!asc) {
        printf("sio: asc init failed\n");
        return -1;
    }
    printf("sio: probe step8 rtkit init\n");
    g_rtk = rtkit_init("sio", asc, g_dart, g_iovad, NULL, false);
    if (!g_rtk) {
        printf("sio: rtkit init failed\n");
        return -1;
    }
    rtkit_set_skip_cpu_start(g_rtk, true);
    printf("sio: probe step9 cpu run\n");
    write32((uintptr_t)g_regs + SIO_CPU_CONTROL, SIO_CPU_RUN);
    __asm__ volatile("dsb sy" ::: "memory");
    rtkit_set_deadline(g_rtk, 10000000);
    printf("sio: probe step10 rtkit boot\n");
    if (!rtkit_boot(g_rtk)) {
        printf("sio: rtkit boot failed\n");
        rtkit_set_deadline(g_rtk, 0);
        g_rtk = NULL;
        return -1;
    }
    rtkit_set_deadline(g_rtk, 0);
    printf("sio: probe step11 rtkit booted\n");
    printf("sio: rtkit boot ok epmap1=%08x epmap2=%08x\n",
            rtkit_epmap(g_rtk, 1), rtkit_epmap(g_rtk, 2));
    if (!rtkit_start_ep(g_rtk, EP_SIO)) {
        printf("sio: start ep 0x20 failed\n");
        return -1;
    }
    printf("sio: probe step12 start ep done, sending MSG_START\n");
    u32 proto = 0;
    int r = sio_call(SIO_MSG_START, 0, 0, 0, SIO_MSG_STARTED, &proto);
    printf("sio: MSG_START ret=%d protocol=%u\n", r, proto);
    if (r != 1)
        return -1;
    g_proto = (int)proto;
    /* Control tables from the J773g live device tree, firmware order. */
    static const u32 params[] = {
        0x0f, 0x34, 0x10, 0x1e000,
        0x1a, 0x58, 0x1b, 0x40,
        0x1e, 0x30, 0x1f, 0x30,
        0x2a, 0,
        0x22, 0x59, 0x23, 0xd8,
        0x1c, 0x5a, 0x1d, 0x48,
        0x30d, 0x54, 0x30e, 0x4000,
    };
    for (unsigned i = 0; i < sizeof(params) / sizeof(params[0]); i += 2) {
        if (sio_set_param(params[i], params[i + 1]) != 0)
            return -1;
    }
    printf("sio: %u boot params sent\n", (unsigned)(sizeof(params) / sizeof(params[0]) / 2));
    if (!rtkit_alloc_buffer(g_rtk, &g_seg_bfr, SIO_SEGMENTS * SIO_SEGMENT_SIZE)) {
        printf("sio: segment buffer alloc failed\n");
        return -1;
    }
    if (!rtkit_alloc_buffer(g_rtk, &g_resp_bfr, SIO_RESPONSES * SIO_RESPONSE_SIZE)) {
        printf("sio: response buffer alloc failed\n");
        return -1;
    }
    printf("sio: arrays seg=0x%llx resp=0x%llx\n",
            (unsigned long long)g_seg_bfr.dva,
            (unsigned long long)g_resp_bfr.dva);
    if (sio_set_param(1, (u32)(g_seg_bfr.dva >> 12)) != 0 ||
        sio_set_param(2, SIO_SEGMENTS) != 0 ||
        sio_set_param(0x0b, (u32)(g_resp_bfr.dva >> 12)) != 0 ||
        sio_set_param(0x0c, SIO_RESPONSES) != 0) {
        printf("sio: DMA array params failed\n");
        return -1;
    }
    printf("sio: DMA arrays published\n");
    usleep(100000);
    g_ready = 1;
    return 0;
}

int sio_configure_channel(unsigned int ch, unsigned int datashape) {
    if (!g_rtk || !g_seg_bfr.bfr)
        return -1;
    if (ch >= 128)
        return -1;
    if (g_configured_ch == (int)ch)
        return 0;
    /* T8132 DisplayPort audio record: [datashape, 0, 0x800, 0x800, 0x800, 0]. */
    u32 cfg[6] = { datashape, 0, 0x800, 0x800, 0x800, 0 };
    memcpy(g_seg_bfr.bfr, cfg, sizeof(cfg));
    dma_wmb();
    int r = sio_call(SIO_MSG_CONFIGURE, ch, 0, 0, SIO_MSG_ACK, NULL);
    printf("sio: CONFIGURE ch=0x%x datashape=%u ret=%d\n", ch, datashape, r);
    if (r == 1)
        g_configured_ch = (int)ch;
    return r == 1 ? 0 : -1;
}

int sio_issue(unsigned int ch, unsigned int slot) {
    if (!g_rtk || slot >= 64)
        return -1;
    int r = sio_call(SIO_MSG_ISSUE, ch, 0, slot * 4u, SIO_MSG_ACK, NULL);
    if (r != 1)
        printf("sio: ISSUE ch=0x%x slot=%u ret=%d\n", ch, slot, r);
    return r == 1 ? 0 : -1;
}

static u32 dp_stage_take(u8* dst, u32 len) {
    if (len > g_dp_stage_used)
        len = g_dp_stage_used;
    if (!len)
        return 0;
    u32 first = SIO_DP_STAGE_BYTES - g_dp_stage_rd;
    if (first > len)
        first = len;
    memcpy(dst, g_dp_stage + g_dp_stage_rd, first);
    if (len > first)
        memcpy(dst + first, g_dp_stage, len - first);
    g_dp_stage_rd = (g_dp_stage_rd + len) % SIO_DP_STAGE_BYTES;
    g_dp_stage_used -= len;
    return len;
}

int sio_dp_open(unsigned int ch) {
    if (!g_rtk || ch >= 128)
        return -1;
    pthread_mutex_lock(&g_dp_lock);
    if (g_dp_active) {
        pthread_mutex_unlock(&g_dp_lock);
        return 0;
    }
    if (!g_dp_stage) {
        g_dp_stage = (u8*)calloc(1, SIO_DP_STAGE_BYTES);
        if (!g_dp_stage) {
            pthread_mutex_unlock(&g_dp_lock);
            return -1;
        }
    }
    if (!g_pcm_bfr.bfr || g_pcm_bfr.sz < SIO_DP_BYTES) {
        if (g_pcm_bfr.bfr) {
            rtkit_free_buffer(g_rtk, &g_pcm_bfr);
            memset(&g_pcm_bfr, 0, sizeof(g_pcm_bfr));
        }
        if (!rtkit_alloc_buffer(g_rtk, &g_pcm_bfr, SIO_DP_BYTES)) {
            pthread_mutex_unlock(&g_dp_lock);
            return -1;
        }
    }
    memset(g_pcm_bfr.bfr, 0, g_pcm_bfr.sz);
    u8* base = (u8*)g_seg_bfr.bfr + SIO_DESC_BASE_OFF;
    memset(base, 0, 64 * SIO_DESC_SIZE);
    for (u32 i = 0; i < SIO_DP_PERIODS; i++) {
        struct sio_coproc_desc* d = (struct sio_coproc_desc*)(base + i * SIO_DESC_SIZE);
        d->flag = 1;
        d->iova = g_pcm_bfr.dva + (u64)i * SIO_DP_PERIOD_BYTES;
        d->size = SIO_DP_PERIOD_BYTES;
    }
    g_dp_stage_rd = g_dp_stage_wr = g_dp_stage_used = 0;
    g_dp_reports = g_dp_periods = g_dp_bytes = 0;
    memset(g_reports, 0, sizeof(g_reports));
    g_dp_next_slot = 0;
    dma_wmb();
    if (sio_configure_channel(ch, 2) != 0) {
        pthread_mutex_unlock(&g_dp_lock);
        return -1;
    }
    for (u32 i = 0; i < SIO_DP_PERIODS; i++) {
        if (sio_issue(ch, i) != 0) {
            printf("sio: DP initial issue slot=%u failed, terminating\n", i);
            (void)sio_call(SIO_MSG_TERMINATE, ch, 0, 0, SIO_MSG_ACK, NULL);
            g_configured_ch = -1;
            pthread_mutex_unlock(&g_dp_lock);
            return -1;
        }
    }
    g_dp_ch = ch;
    g_dp_active = 1;
    printf("sio: DP stream opened ch=0x%x periods=%u bytes=%u\n",
            g_dp_ch, SIO_DP_PERIODS, SIO_DP_PERIOD_BYTES);
    pthread_mutex_unlock(&g_dp_lock);
    return 0;
}

int sio_dp_write(const void* data, unsigned int len) {
    if (!data)
        return -1;
    pthread_mutex_lock(&g_dp_lock);
    if (!g_dp_active || !g_dp_stage) {
        pthread_mutex_unlock(&g_dp_lock);
        return -1;
    }
    unsigned int avail = SIO_DP_STAGE_BYTES - g_dp_stage_used;
    if (len > avail)
        len = avail;
    if (len) {
        unsigned int first = SIO_DP_STAGE_BYTES - g_dp_stage_wr;
        if (first > len)
            first = len;
        memcpy(g_dp_stage + g_dp_stage_wr, data, first);
        if (len > first)
            memcpy(g_dp_stage, (const u8*)data + first, len - first);
        g_dp_stage_wr = (g_dp_stage_wr + len) % SIO_DP_STAGE_BYTES;
        g_dp_stage_used += len;
    }
    pthread_mutex_unlock(&g_dp_lock);
    return (int)len;
}

int sio_dp_pending(void) {
    pthread_mutex_lock(&g_dp_lock);
    int n = g_dp_active ? (int)g_dp_stage_used : 0;
    pthread_mutex_unlock(&g_dp_lock);
    return n;
}

int sio_dp_service(void) {
    if (!g_dp_active || !g_rtk)
        return 0;
    pthread_mutex_lock(&g_dp_lock);
    if (!g_dp_active) {
        pthread_mutex_unlock(&g_dp_lock);
        return 0;
    }
    struct rtkit_message m;
    while (rtkit_recv(g_rtk, &m) > 0) {
        if (m.ep != EP_SIO)
            continue;
        u32 type = (u32)FIELD_GET(SIO_MSG_TYPE, m.msg);
        u32 ep = (u32)FIELD_GET(SIO_MSG_EP, m.msg);
        if (type == SIO_MSG_REPORT && ep < 128) {
            g_reports[ep]++;
            if (ep == g_dp_ch)
                g_dp_reports++;
        }
    }
    int done = 0;
    while (g_reports[g_dp_ch] > 0 && g_dp_active) {
        g_reports[g_dp_ch]--;
        u32 slot = g_dp_next_slot;
        u8* dst = (u8*)g_pcm_bfr.bfr + slot * SIO_DP_PERIOD_BYTES;
        u32 got = dp_stage_take(dst, SIO_DP_PERIOD_BYTES);
        if (got) {
            g_dp_periods++;
            g_dp_bytes += got;
        }
        if (got < SIO_DP_PERIOD_BYTES)
            memset(dst + got, 0, SIO_DP_PERIOD_BYTES - got);
        dma_wmb();
        if (sio_issue(g_dp_ch, slot) != 0) {
            printf("sio: DP reissue slot=%u failed\n", slot);
            break;
        }
        g_dp_next_slot = (slot + 1u) % SIO_DP_PERIODS;
        done++;
    }
    pthread_mutex_unlock(&g_dp_lock);
    return done;
}

int sio_dp_stop(void) {
    if (!g_rtk)
        return -1;
    pthread_mutex_lock(&g_dp_lock);
    if (!g_dp_active) {
        pthread_mutex_unlock(&g_dp_lock);
        return 0;
    }
    g_dp_active = 0;
    int r = sio_call(SIO_MSG_TERMINATE, g_dp_ch, 0, 0, SIO_MSG_ACK, NULL);
    struct rtkit_message m;
    u64 dl = timeout_calculate(200000u);
    while (!timeout_expired(dl)) {
        int rr = rtkit_recv(g_rtk, &m);
        if (rr > 0) {
            if (m.ep == EP_SIO) {
                u32 type = (u32)FIELD_GET(SIO_MSG_TYPE, m.msg);
                u32 ep = (u32)FIELD_GET(SIO_MSG_EP, m.msg);
                if (type == SIO_MSG_REPORT && ep < 128)
                    g_reports[ep]++;
            }
            continue;
        }
        if (rr < 0)
            break;
        usleep(1000);
    }
    g_dp_stage_rd = g_dp_stage_wr = g_dp_stage_used = 0;
    g_reports[g_dp_ch] = 0;
    g_configured_ch = -1;
    printf("sio: DP stream stopped ret=%d reports=%u data_periods=%u data_bytes=%u\n",
            r, g_dp_reports, g_dp_periods, g_dp_bytes);
    pthread_mutex_unlock(&g_dp_lock);
    return r == 1 ? 0 : -1;
}

int sio_dp_is_active(void) {
    return g_dp_active;
}

void sio_poll(void) {
    if (!g_rtk)
        return;
    struct rtkit_message m;
    while (rtkit_recv(g_rtk, &m) > 0) {
        if (m.ep != EP_SIO) continue;
        u32 rtype = (u32)FIELD_GET(SIO_MSG_TYPE, m.msg);
        u32 rep = (u32)FIELD_GET(SIO_MSG_EP, m.msg);
        if (rtype == SIO_MSG_REPORT) {
            if (rep < 128)
                g_reports[rep]++;
        } else {
            printf("sio: poll msg type=0x%x ep=0x%x\n", rtype, rep);
        }
    }
}
