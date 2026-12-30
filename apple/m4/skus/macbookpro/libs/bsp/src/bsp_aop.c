/*
 * bsp_aop.c - Apple M4 (T8132) AOP co-processor bootstrapping.
 *
 * First stage: patch the AOP bootargs (EC0p / alig / nCal / AOPt), map the
 * preloaded DRAM firmware segments through the AOP DART and run the RTKit
 * HELLO handshake.  AudioReach/EPIC service plumbing is added on top.
 */
#include <bsp/bsp_aop.h>
#include <bsp/bsp_admac.h>
#include <bsp/bsp_cs42l84.h>
#include "bsp_aop_hpai_cfg.h"
#include <bsp/bsp_tas2764.h>
#include "adt.h"
#include "afk.h"
#include "asc.h"
#include "dart.h"
#include "iova.h"
#include "rtkit.h"
#include "m4_plat.h"
#include "types.h"
#include "utils.h"
#include <fcntl.h>
#include <unistd.h>
#include <ewoksys/proc.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define AOP_MMIO_PHYS 0x390c00000ULL
#define AOP_MMIO_SIZE 0x1e0000u
#define AOP_BOOTARGS_OFF 0x22cu
#define AOP_BOOTARGS_SIZE 0x230u

#define AOP_OWNER_LOCK "/tmp/aop.lock"

#define AOP_LOCK_MAGIC 0x414f504cu

struct aop_owner_lock {
    uint32_t magic;
    int32_t pid;
    uint32_t uuid;
    uint32_t booted;
};

static void aop_write_owner_lock(int fd, int32_t pid, uint32_t uuid,
        uint32_t booted) {
    struct aop_owner_lock l = {
        .magic = AOP_LOCK_MAGIC,
        .pid = pid,
        .uuid = uuid,
        .booted = booted,
    };
    (void)write(fd, &l, sizeof(l));
}

static void aop_mark_booted(void) {
    int me = getpid();
    uint32_t my_uuid = 0;
    procinfo_t pi;
    memset(&pi, 0, sizeof(pi));
    if (proc_info(me, &pi) == 0)
        my_uuid = pi.uuid;
    int fd = open(AOP_OWNER_LOCK, O_WRONLY | O_TRUNC);
    if (fd >= 0) {
        aop_write_owner_lock(fd, me, my_uuid, 1);
        close(fd);
    }
}

static int aop_claim_owner(void) {
    int me = getpid();
    uint32_t my_uuid = 0;
    procinfo_t pi;
    memset(&pi, 0, sizeof(pi));
    if (proc_info(me, &pi) == 0)
        my_uuid = pi.uuid;
    int malformed = 0;
    for (int tries = 0; tries < 1000; tries++) {
        int fd = open(AOP_OWNER_LOCK, O_WRONLY | O_CREAT | O_EXCL, 0600);
        if (fd >= 0) {
            aop_write_owner_lock(fd, me, my_uuid, 0);
            close(fd);
            return 0;
        }
        int rfd = open(AOP_OWNER_LOCK, O_RDONLY);
        int rn = -1;
        struct aop_owner_lock l;
        memset(&l, 0, sizeof(l));
        if (rfd >= 0) {
            rn = (int)read(rfd, &l, sizeof(l));
            close(rfd);
        }
        if (rn == (int)sizeof(l) && l.magic == AOP_LOCK_MAGIC &&
                l.pid > 0) {
            malformed = 0;
            if (l.booted) {
                printf("aop: busy owned by pid %d (booted)\n", l.pid);
                return -2;
            }
            if (l.pid != me) {
                procinfo_t oi;
                memset(&oi, 0, sizeof(oi));
                if (proc_info(l.pid, &oi) == 0 && oi.uuid == l.uuid &&
                        oi.state != UNUSED && oi.state != ZOMBIE) {
                    printf("aop: busy owned by pid %d\n", l.pid);
                    return -2;
                }
            }
            unlink(AOP_OWNER_LOCK);
            continue;
        }
        if (++malformed > 500) {
            unlink(AOP_OWNER_LOCK);
            malformed = 0;
            continue;
        }
        usleep(1000);
    }
    return -3;
}

static int g_stage;
static bool g_aop_inited;
static afk_epic_t* g_afk;
static afk_epic_service_t* g_audio_svc;
static rtkit_dev_t* g_rtk;

static void aop_audio_service_init(afk_epic_service_t* service,
        const char* name, const char* eclass, s64 unit) {
    printf("aop: service name='%s' class='%s' unit=%lld ch=%u\n",
            name ? name : "?", eclass ? eclass : "?",
            (long long)unit, service->channel);
    if ((name && strstr(name, "aop-audio")) ||
        (eclass && strstr(eclass, "aop-audio")))
        g_audio_svc = service;
}

static u32 aop_fourcc(const char* s) {
    return (u32)(u8)s[3] | ((u32)(u8)s[2] << 8) |
           ((u32)(u8)s[1] << 16) | ((u32)(u8)s[0] << 24);
}

static int aop_attach(u32 dev_id) {
    struct {
        u32 _zero0;
        u32 unk0;
        u32 calltype;
        u64 _zero1;
        u64 _zero2;
        u32 _pad0;
        u64 len;
        u32 dev_id;
        u32 _pad1;
    } __attribute__((packed)) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000002;
    m.len = 0x2c;
    m.dev_id = dev_id;
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), NULL, NULL, 3000, &rc);
    printf("aop: attach %08x r=%d rc=%08x\n", dev_id, r, rc);
    return r == 0 ? (int)rc : r;
}

static int aop_get_state(u32 dev_id, u32 modifier, u32* out) {
    struct {
        u32 _zero0;
        u32 unk0;
        u32 calltype;
        u8 _zero1[16];
        u32 _pad0;
        u64 len;
        u32 dev_id;
        u32 modifier;
        u32 unk6;
    } __attribute__((packed, aligned(4))) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000004;
    m.len = 0x30;
    m.dev_id = dev_id;
    m.modifier = modifier;
    m.unk6 = 1;
    u8 rx[16] = {0};
    size_t rxlen = sizeof(rx);
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), rx, &rxlen, 3000, &rc);
    u32 plen = 0, val = 0;
    if (rxlen >= 4) memcpy(&plen, rx, 4);
    if (rxlen >= 8) memcpy(&val, rx + 4, 4);
    printf("aop: getprop dev=%08x mod=%u r=%d rc=%08x rxlen=%zu plen=%u val=%08x\n",
            dev_id, modifier, r, rc, rxlen, plen, val);
    if (out)
        *out = val;
    return r == 0 ? (int)rc : r;
}

static u32 g_pstate_cookie = 1;

static int aop_set_state(u32 dev_id, u32 state, u32 param) {
    struct {
        u32 dev_id;
        u32 cookie;
        u32 _unk0;
        u8 _zero0[8];
        u32 target_pstate;
        u32 unk1;
        u8 _zero1[20];
    } __attribute__((packed, aligned(4))) ps = {0};
    ps.dev_id = dev_id;
    ps.cookie = g_pstate_cookie++;
    ps.target_pstate = state;
    ps.unk1 = param;

    struct {
        u32 _zero0;
        u32 unk0;
        u32 calltype;
        u8 _zero1[8];
        u8 _zero2[8];
        u32 _pad0;
        u32 len;
        u32 _pad1;
        u32 dev_id;
        u32 modifier;
        u32 len2;
        typeof(ps) data;
    } __attribute__((packed, aligned(4))) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000005;
    m.len = sizeof(ps) + 0x30;
    m.dev_id = dev_id;
    m.modifier = 202;
    m.len2 = sizeof(ps);
    m.data = ps;

    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), NULL, NULL, 3000, &rc);
    printf("aop: setprop dev=%08x state=%08x param=%u r=%d rc=%08x\n",
            dev_id, state, param, r, rc);
    return r == 0 ? (int)rc : r;
}

static int aop_set_prop_blob(u32 dev_id, u32 modifier,
        const void* data, u32 len) {
    if (!g_audio_svc || !data || !len)
        return -1;
    size_t total = 52u + (size_t)len;
    uint8_t* m = (uint8_t*)calloc(1, total);
    if (!m)
        return -1;
    struct {
        u32 _zero0; u32 unk0; u32 calltype;
        u8 _zero1[8]; u8 _zero2[8];
        u32 _pad0; u32 hdr_len; u32 _pad1;
        u32 dev_id; u32 modifier; u32 len2;
    } __attribute__((packed, aligned(4))) h = {0};
    _Static_assert(sizeof(h) == 52u, "AOP property header layout");
    h.unk0 = 0xffffffffu;
    h.calltype = 0xc3000005u;
    h.hdr_len = len + 0x30u;
    h.dev_id = dev_id;
    h.modifier = modifier;
    h.len2 = len;
    memcpy(m, &h, sizeof(h));
    memcpy(m + sizeof(h), data, len);
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            m, total, NULL, NULL, 5000, &rc);
    free(m);
    printf("aop: setprop blob dev=%08x mod=%u len=%u r=%d rc=%08x\n",
            dev_id, modifier, len, r, rc);
    return r == 0 ? (int)rc : r;
}

static int aop_attach_ok(u32 dev_id) {
    int r = aop_attach(dev_id);
    if (r == 0 || (u32)r == 0xe00002d5u)
        return 0;
    return r < 0 ? r : -1;
}

static void aop_print_mca(u32 dev_id) {
    struct {
        u32 _zero0;
        u32 unk0;
        u32 calltype;
        u8 _zero1[16];
        u32 _pad0;
        u64 len;
        u32 dev_id;
        u32 modifier;
        u32 unk6;
    } __attribute__((packed, aligned(4))) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000004;
    m.len = 0x30;
    m.dev_id = dev_id;
    m.modifier = 701;
    m.unk6 = 1;
    u8 rx[4 + 128] = {0};
    size_t rxlen = sizeof(rx);
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), rx, &rxlen, 3000, &rc);
    u32 mclk = 0, sync = 0, plen = 0;
    if (rxlen >= 4) memcpy(&plen, rx, 4);
    if (rxlen >= 4 + 16) memcpy(&mclk, rx + 4 + 0x0c, 4);
    if (rxlen >= 4 + 0x33) memcpy(&sync, rx + 4 + 0x2f, 4);
    u32 div = rxlen > 4 + 0x1c ? rx[4 + 0x1c] : 0;
    printf("aop: mca dev=%08x r=%d rc=%08x rxlen=%zu plen=%u mclk=%u div=%u sync=%u rate=%u\n",
            dev_id, r, rc, rxlen, plen, mclk, div, sync,
            (div && sync) ? mclk / div / (sync + 1) : 0);
}

static const afk_epic_service_ops_t aop_service_ops[] = {
    { .name = "aop-audio", .init = aop_audio_service_init },
    {},
};

int bsp_aop_last_stage(void) {
    return g_stage;
}

static int key_is(const u8* p, const char* fourcc) {
    return p[0] == (u8)fourcc[3] && p[1] == (u8)fourcc[2] &&
           p[2] == (u8)fourcc[1] && p[3] == (u8)fourcc[0];
}

static void write_arg_bytes(volatile u8* base, u32 off, u32 len, u64 val) {
    for (u32 i = 0; i < len; i++) {
        u32 addr = off + i;
        u32 aligned = addr & ~3u;
        u32 shift = (addr & 3u) * 8u;
        volatile u32* w = (volatile u32*)(base + aligned);
        u32 cur = *w;
        cur &= ~(0xffu << shift);
        cur |= (u32)(((val >> (8u * i)) & 0xffu) << shift);
        *w = cur;
        __asm__ volatile("dsb sy" ::: "memory");
    }
}

static int patch_bootargs(void) {
    volatile u8* aop = (volatile u8*)m4_map_mmio(AOP_MMIO_PHYS, AOP_MMIO_SIZE);
    if (!aop)
        return -1;
    u32 off = *(volatile u32*)(aop + AOP_BOOTARGS_OFF);
    u32 size = *(volatile u32*)(aop + AOP_BOOTARGS_SIZE);
    printf("aop: bootargs off=%x size=%x\n", off, size);
    if (!size || off >= AOP_MMIO_SIZE || size > AOP_MMIO_SIZE - off)
        return -1;

    int patched = 0;
    u32 idx = 0;
    while (idx + 8 <= size) {
        const volatile u8* key = aop + off + idx;
        const volatile u8* lp = aop + off + idx + 4;
        u32 len = (u32)lp[0] | ((u32)lp[1] << 8) |
                  ((u32)lp[2] << 16) | ((u32)lp[3] << 24);
        if (len > size - idx - 8)
            break;
        u32 vpos = off + idx + 8;
        if (key_is((const u8*)key, "EC0p") && len == 8) {
            write_arg_bytes(aop, vpos, 8, 0x10000000000ULL);
            printf("aop: patched EC0p=0x10000000000\n");
            patched++;
        } else if (key_is((const u8*)key, "alig") && len == 4) {
            write_arg_bytes(aop, vpos, 4, 64);
            printf("aop: patched alig=64\n");
            patched++;
        } else if (key_is((const u8*)key, "nCal") && len == 1) {
            write_arg_bytes(aop, vpos, 1, 1);
            patched++;
        } else if (key_is((const u8*)key, "AOPt") && len == 4) {
            write_arg_bytes(aop, vpos, 4, 0);
            patched++;
        }
        idx += 8 + len;
    }
    printf("aop: bootargs patched entries=%d\n", patched);
    return patched >= 3 ? 0 : -1;
}

int bsp_aop_probe(void) {
    if (g_aop_inited)
        return 0;
    if (aop_claim_owner() != 0) {
        g_stage = 20;
        return g_stage;
    }
    g_stage = 1;
    if (patch_bootargs() != 0) {
        g_stage = 2;
        return g_stage;
    }

    g_stage = 3;
    dart_dev_t* dart = dart_init_adt("/arm-io/dart-aop", 0, 0, true);
    if (!dart) {
        g_stage = 4;
        return g_stage;
    }
    u64 vm_base = dart_vm_base(dart);
    printf("aop: dart vm_base=0x%lx\n", (unsigned long)vm_base);
    if (dart_add_stream(dart, 8) != 0) {
        g_stage = 45;
        return g_stage;
    }
    /* ADMAC0 (LEAP/HPAI microphone array) is DART stream 10 on T8132. */
    if (dart_add_stream(dart, 10) != 0) {
        g_stage = 46;
        return g_stage;
    }

    int aop_node = adt_path_offset(adt, "/arm-io/aop");
    int nub = adt_first_child_offset(adt, aop_node);
    u32 seglen = 0;
    const struct adt_segment_ranges* seg = adt_getprop(adt, nub, "segment-ranges", &seglen);
    if (!seg || !seglen) {
        g_stage = 5;
        return g_stage;
    }
    unsigned count = seglen / sizeof(*seg);
    int mapped = 0;
    for (unsigned i = 0; i < count; i++) {
        if (seg[i].phys < 0x10000000000ULL)
            continue; /* __TEXT/__DATA live in AOP SRAM, not through this DART */
        u64 iova = seg[i].remap & ((1ULL << 36) - 1ULL);
        size_t len = ALIGN_UP(seg[i].size, SZ_16K);
        printf("aop: map seg #%u iova=0x%lx -> phys 0x%lx len=0x%lx\n",
                i, (unsigned long)iova, (unsigned long)seg[i].phys, (unsigned long)len);
        if (dart_map_flags(dart, iova, (void*)(uintptr_t)seg[i].phys, len, 0) != 0) {
            g_stage = 6;
            return g_stage;
        }
        mapped++;
    }
    if (!mapped) {
        g_stage = 7;
        return g_stage;
    }

    iova_domain_t* iovad = iovad_init(vm_base + 0x10000000ULL, vm_base + 0x20000000ULL);
    if (!iovad) {
        g_stage = 8;
        return g_stage;
    }

    asc_dev_t* asc = asc_init("/arm-io/aop");
    if (!asc) {
        g_stage = 9;
        return g_stage;
    }

    g_stage = 10;
    rtkit_dev_t* rtk = rtkit_init("aop", asc, dart, iovad, NULL, false);
    if (!rtk) {
        g_stage = 11;
        return g_stage;
    }
    rtkit_set_deadline(rtk, 10000000); /* 10s */

    g_stage = 12;
    printf("aop: rtkit boot start\n");
    if (!rtkit_boot(rtk)) {
        g_stage = 13;
        printf("aop: rtkit boot FAILED\n");
        return g_stage;
    }
    printf("aop: rtkit boot OK\n");
    aop_mark_booted();
    g_rtk = rtk;
    rtkit_set_deadline(rtk, 0);
    for (int base = 0; base < 8; base++)
        printf("aop: epmap[%d]=%08x\n", base, rtkit_epmap(rtk, base));

    g_afk = afk_epic_init(rtk);
    if (!g_afk) {
        g_stage = 15;
        return g_stage;
    }
    u32 afk_map = rtkit_epmap(rtk, 1);
    afk_epic_ep_t* epics[5] = { 0 };
    for (int ep = 0x20; ep <= 0x24; ep++) {
        if (!(afk_map & (1u << (ep - 0x20))))
            continue;
        epics[ep - 0x20] = afk_epic_begin_ep(g_afk, ep, aop_service_ops, true);
        printf("aop: AFK ep 0x%02x init sent (%p)\n", ep, (void*)epics[ep - 0x20]);
    }
    rtkit_set_deadline(rtk, 10000000);
    for (int ep = 0x20; ep <= 0x24; ep++) {
        if (!epics[ep - 0x20])
            continue;
        int r = afk_epic_wait_ep(epics[ep - 0x20]);
        printf("aop: AFK ep 0x%02x wait=%d\n", ep, r);
    }
    rtkit_set_deadline(rtk, 0);
    if (g_audio_svc) {
        printf("aop: audio service announced during handshake ch=%u\n", g_audio_svc->channel);
        goto audio_ready;
    }
    for (int ep = 0x20; ep <= 0x24; ep++) {
        if (!epics[ep - 0x20])
            continue;
        rtkit_set_deadline(rtk, 2000000);
        int err = afk_epic_start_interface(epics[ep - 0x20], &g_audio_svc, 1, 0x4000, 0x4000);
        printf("aop: AFK ep 0x%02x iface=%d audio_svc=%p\n",
                ep, err, (void*)g_audio_svc);
        if (g_audio_svc) {
            printf("aop: audio service channel=%u\n", g_audio_svc->channel);
            goto audio_ready;
        }
    }
    g_stage = 17;
    return g_stage;

audio_ready:
    rtkit_set_deadline(rtk, 0);
    g_aop_inited = true;
    aop_print_mca(aop_fourcc("spkr"));
    aop_print_mca(aop_fourcc("cout"));
    if (aop_attach(aop_fourcc("spkr")) >= 0) {
        aop_get_state(aop_fourcc("spkr"), 200, NULL);
    }
    if (aop_attach(aop_fourcc("cout")) >= 0) {
        aop_get_state(aop_fourcc("cout"), 200, NULL);
    }
    if (aop_attach(aop_fourcc("cin ")) >= 0) {
        aop_get_state(aop_fourcc("cin "), 200, NULL);
    }
    u32 pw1 = aop_fourcc("pw1 ");
    u32 pwrd = aop_fourcc("pwrd");
    aop_set_state(aop_fourcc("spkr"), pw1, 0);
    aop_get_state(aop_fourcc("spkr"), 200, NULL);
    aop_set_state(aop_fourcc("spkr"), pwrd, 2);
    aop_get_state(aop_fourcc("spkr"), 200, NULL);
    aop_set_state(aop_fourcc("cout"), pw1, 0);
    aop_get_state(aop_fourcc("cout"), 200, NULL);
    aop_set_state(aop_fourcc("cout"), pwrd, 2);
    aop_get_state(aop_fourcc("cout"), 200, NULL);
    aop_set_state(aop_fourcc("cin "), pw1, 0);
    aop_get_state(aop_fourcc("cin "), 200, NULL);
    aop_set_state(aop_fourcc("cin "), pwrd, 1);
    aop_get_state(aop_fourcc("cin "), 200, NULL);
    g_stage = 18;
    return 0;
}

static struct {
    int open;
    int use_spkr;
    int ch;
    uint32_t period;
    uint32_t buflen;
    uint32_t channels;
    uint32_t frame_bytes;
    struct rtkit_buffer bfr;
    uint32_t free_mask;
    uint32_t next_done;
} g_stream;

static struct {
    int open;
    struct rtkit_buffer bfr;
    uint32_t period;
    uint32_t buflen;
    uint32_t ready_mask;
    uint32_t next_done;
} g_cap;

static struct {
    int open;
    struct rtkit_buffer bfr;
    uint32_t period;
    uint32_t buflen;
    uint32_t ready_mask;
    uint32_t next_done;
} g_hpai_cap;


static int aop_get_mca(u32 dev_id, u8 cfg[109]) {
    struct {
        u32 _zero0; u32 unk0; u32 calltype;
        u8 _zero1[16]; u32 _pad0; u64 len;
        u32 dev_id; u32 modifier; u32 unk6;
    } __attribute__((packed, aligned(4))) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000004;
    m.len = 0x30;
    m.dev_id = dev_id;
    m.modifier = 701;
    m.unk6 = 1;
    u8 rx[4 + 109] = {0};
    size_t rxlen = sizeof(rx);
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), rx, &rxlen, 3000, &rc);
    u32 plen = 0;
    if (rxlen >= 4)
        memcpy(&plen, rx, 4);
    if (r != 0 || rc != 0 || plen != 109 || rxlen < 4 + 109)
        return -1;
    memcpy(cfg, rx + 4, 109);
    return 0;
}

static int aop_set_mca(u32 dev_id, const u8 cfg[109]) {
    struct {
        u32 _zero0; u32 unk0; u32 calltype;
        u8 _zero1[8]; u8 _zero2[8]; u32 _pad0;
        u32 len; u32 _pad1;
        u32 dev_id; u32 modifier; u32 len2;
        u8 data[109];
    } __attribute__((packed, aligned(4))) m = {0};
    m.unk0 = 0xffffffff;
    m.calltype = 0xc3000005;
    m.len = 0x30 + 109;
    m.dev_id = dev_id;
    m.modifier = 701;
    m.len2 = 109;
    memcpy(m.data, cfg, 109);
    u32 rc = 0;
    int r = afk_epic_notify_rpc(g_audio_svc->epic, g_audio_svc->channel, 0x20,
            &m, sizeof(m), NULL, NULL, 3000, &rc);
    return (r == 0 && rc == 0) ? 0 : -1;
}

static int aop_mca_set_rate(uint32_t rate) {
    if (!g_aop_inited || !g_audio_svc)
        return -1;
    u32 dev = aop_fourcc("cout");
    u8 cfg[109];
    if (aop_get_mca(dev, cfg) != 0)
        return -2;
    u32 div = cfg[0x1c];
    u32 count = 0;
    memcpy(&count, cfg + 0x2f, 4);
    u32 cur = 0;
    memcpy(&cur, cfg + 0x0c, 4);
    u32 freq = (count + 1) * div * rate;
    if (!div || !freq)
        return -3;
    if (cur == freq)
        return 0;
    u32 idle = aop_fourcc("idle");
    u32 pw1 = aop_fourcc("pw1 ");
    u32 cur_state = 0;
    aop_get_state(dev, 200, &cur_state);
    printf("aop: mca rate change state=%08x -> %u Hz (mclk %u -> %u)\n",
            cur_state, rate, cur, freq);
    /* The MCA is shared; drop the other services before changing its clock. */
    aop_set_state(aop_fourcc("spkr"), pw1, 0);
    aop_set_state(aop_fourcc("spkr"), idle, 0);
    aop_set_state(aop_fourcc("cin "), pw1, 0);
    aop_set_state(aop_fourcc("cin "), idle, 0);
    int pr = aop_set_state(dev, pw1, 0);
    printf("aop: mca pre-pw1 rc=%x\n", pr);
    if (aop_set_state(dev, idle, 0) != 0)
        return -4;
    aop_get_state(dev, 200, &cur_state);
    printf("aop: mca idle state=%08x\n", cur_state);
    memcpy(cfg + 0x0c, &freq, 4);
    if (aop_set_mca(dev, cfg) != 0)
        return -5;
    u8 cfg2[109];
    u32 now_mclk = 0;
    if (aop_get_mca(dev, cfg2) != 0)
        return -5;
    memcpy(&now_mclk, cfg2 + 0x0c, 4);
    if (now_mclk != freq) {
        printf("aop: mca readback %u != %u\n", now_mclk, freq);
        return -5;
    }
    printf("aop: MCA set to %u Hz (mclk=%u)\n", rate, freq);
    return 0;
}

int bsp_aop_set_cout_rate(uint32_t rate) {
    int r = aop_mca_set_rate(rate);
    if (r != 0)
        return r;
    u32 dev = aop_fourcc("cout");
    u32 pw1 = aop_fourcc("pw1 ");
    u32 pwrd = aop_fourcc("pwrd");
    u32 cur_state = 0;
    if (aop_set_state(dev, pw1, 0) != 0) {
        aop_get_state(dev, 200, &cur_state);
        printf("aop: mca pw1 failed, state=%08x\n", cur_state);
        return -6;
    }
    if (aop_set_state(dev, pwrd, 2) != 0)
        return -7;
    return 0;
}

int bsp_aop_audio_stream_open_rate(int use_spkr, uint32_t rate) {
    if (g_stream.open)
        return 0;
    if (g_cap.open || g_hpai_cap.open)
        return -1;
    if (!g_aop_inited) {
        int r = bsp_aop_probe();
        if (r)
            return -1;
    }
    if (!g_rtk || !g_audio_svc)
        return -1;
    if (use_spkr && rate != 48000)
        return -1;
    /* spkr and cout/cin share the MCA clock domain; always restore the MCA
     * to the rate this stream expects (a previous 96 kHz cout session leaves
     * it at 6.144 MHz, which would double the speaker playback rate). */
    int sr = aop_mca_set_rate(use_spkr ? 48000u : rate);
    if (sr != 0)
        return sr;
    if (bsp_admac_init() != 0)
        return -1;
    u32 dev = aop_fourcc(use_spkr ? "spkr" : "cout");
    u32 pw1 = aop_fourcc("pw1 ");
    u32 pwrd = aop_fourcc("pwrd");
    if (aop_set_state(dev, pw1, 0) != 0) {
        printf("aop: stream %s pw1 failed\n", use_spkr ? "spkr" : "cout");
        return -1;
    }
    if (aop_set_state(dev, pwrd, 2) != 0) {
        printf("aop: stream %s pwrd failed\n", use_spkr ? "spkr" : "cout");
        aop_set_state(dev, pw1, 0);
        return -1;
    }
    memset(&g_stream, 0, sizeof(g_stream));
    g_stream.use_spkr = use_spkr ? 1 : 0;
    g_stream.ch = use_spkr ? 0 : 4;
    g_stream.channels = use_spkr ? 6 : 2;
    g_stream.frame_bytes = g_stream.channels * 4u;
    g_stream.period = use_spkr ? 0x6000u : 0x4000u;
    g_stream.buflen = g_stream.period * 4u;
    if (!rtkit_alloc_buffer(g_rtk, &g_stream.bfr, g_stream.buflen)) {
        printf("aop: stream buffer alloc failed\n");
        aop_set_state(dev, pw1, 0);
        aop_set_state(dev, aop_fourcc("idle"), 0);
        return -1;
    }
    memset(g_stream.bfr.bfr, 0, g_stream.bfr.sz);

    int cr = 0;
    if (use_spkr) {
        bsp_tas2764_info_t info;
        if (bsp_tas2764_init(&info) != 0 ||
            bsp_tas2764_configure_48k() != 0 ||
            bsp_tas2764_set_volume(0xa1) != 0 ||
            bsp_tas2764_set_unmuted(1) != 0)
            cr = -1;
    } else {
        bsp_cs42l84_info_t info;
        if (bsp_cs42l84_init(&info) != 0 ||
            bsp_cs42l84_unmute_rate(rate) != 0)
            cr = -1;
    }
    if (cr != 0) {
        if (use_spkr)
            bsp_tas2764_set_unmuted(0);
        else
            bsp_cs42l84_mute();
        aop_set_state(dev, pw1, 0);
        aop_set_state(dev, aop_fourcc("idle"), 0);
        rtkit_free_buffer(g_rtk, &g_stream.bfr);
        g_stream.bfr.bfr = NULL;
        return cr;
    }
    int r = bsp_admac_tx_start(g_stream.ch, g_stream.bfr.dva,
            g_stream.buflen, g_stream.period);
    if (r != 0) {
        if (use_spkr)
            bsp_tas2764_set_unmuted(0);
        else
            bsp_cs42l84_mute();
        aop_set_state(dev, pw1, 0);
        aop_set_state(dev, aop_fourcc("idle"), 0);
        rtkit_free_buffer(g_rtk, &g_stream.bfr);
        g_stream.bfr.bfr = NULL;
        return r;
    }
    g_stream.free_mask = 0;
    g_stream.next_done = 0;
    g_stream.open = 1;
    printf("aop: stream open dev=%s period=%x frame=%u\n",
            use_spkr ? "spkr" : "cout", g_stream.period, g_stream.frame_bytes);
    return 0;
}

int bsp_aop_audio_stream_open(int use_spkr) {
    return bsp_aop_audio_stream_open_rate(use_spkr, 48000);
}

uint32_t bsp_aop_audio_stream_period_bytes(void) { return g_stream.period; }
uint32_t bsp_aop_audio_stream_frame_bytes(void) { return g_stream.frame_bytes; }
uint32_t bsp_aop_audio_stream_channels(void) { return g_stream.channels; }

int bsp_aop_audio_stream_service(void) {
    if (!g_stream.open)
        return 0;
    int n = bsp_admac_tx_service(g_stream.ch);
    if (n < 0) {
        bsp_aop_audio_stream_close();
        return n;
    }
    for (int i = 0; i < n; i++) {
        g_stream.free_mask |= 1u << (g_stream.next_done & 3u);
        g_stream.next_done++;
    }
    return n;
}

int bsp_aop_audio_stream_pop_free(uint8_t** period_ptr) {
    if (!g_stream.open)
        return -1;
    bsp_aop_audio_stream_service();
    if (!g_stream.free_mask)
        return -1;
    unsigned idx = 0;
    while (idx < 4 && !(g_stream.free_mask & (1u << idx)))
        idx++;
    if (idx >= 4)
        return -1;
    g_stream.free_mask &= ~(1u << idx);
    if (period_ptr)
        *period_ptr = (uint8_t*)g_stream.bfr.bfr + idx * g_stream.period;
    return (int)idx;
}

void bsp_aop_audio_stream_close(void) {
    if (!g_stream.open)
        return;
    bsp_admac_tx_stop(g_stream.ch);
    if (g_stream.use_spkr) {
        bsp_tas2764_set_unmuted(0);
    } else {
        bsp_cs42l84_mute();
    }
    u32 dev = aop_fourcc(g_stream.use_spkr ? "spkr" : "cout");
    aop_set_state(dev, aop_fourcc("pw1 "), 0);
    aop_set_state(dev, aop_fourcc("idle"), 0);
    if (g_rtk && g_stream.bfr.bfr)
        rtkit_free_buffer(g_rtk, &g_stream.bfr);
    g_stream.open = 0;
    g_stream.bfr.bfr = NULL;
    printf("aop: stream closed\n");
}



int bsp_aop_capture_stream_open(void) {
    if (g_cap.open)
        return 0;
    if (g_stream.open || g_hpai_cap.open)
        return -1;
    if (!g_aop_inited) {
        int r = bsp_aop_probe();
        if (r)
            return -1;
    }
    if (!g_rtk || bsp_admac_init() != 0)
        return -1;
    /* The jack serializer/MCA is shared with cout; capture is 48 kHz. */
    if (aop_mca_set_rate(48000) != 0)
        return -1;
    /* BCLK must run before the CS42L84 PLL starts. */
    u32 cin = aop_fourcc("cin ");
    aop_set_state(cin, aop_fourcc("pw1 "), 0);
    aop_set_state(cin, aop_fourcc("pwrd"), 1);
    bsp_cs42l84_info_t ci;
    if (bsp_cs42l84_init(&ci) != 0) {
        aop_set_state(cin, aop_fourcc("pw1 "), 0);
        aop_set_state(cin, aop_fourcc("idle"), 0);
        return -2;
    }
    int ccr = bsp_cs42l84_capture_on();
    if (ccr != 0) {
        aop_set_state(cin, aop_fourcc("pw1 "), 0);
        aop_set_state(cin, aop_fourcc("idle"), 0);
        return -10 + ccr;
    }
    memset(&g_cap, 0, sizeof(g_cap));
    g_cap.period = 0x2000;
    g_cap.buflen = g_cap.period * 4u;
    if (!rtkit_alloc_buffer(g_rtk, &g_cap.bfr, g_cap.buflen)) {
        bsp_cs42l84_capture_off();
        aop_set_state(cin, aop_fourcc("pw1 "), 0);
        aop_set_state(cin, aop_fourcc("idle"), 0);
        return -4;
    }
    memset(g_cap.bfr.bfr, 0, g_cap.bfr.sz);
    int r = bsp_admac_rx_start(5, g_cap.bfr.dva, g_cap.buflen, g_cap.period);
    if (r != 0) {
        rtkit_free_buffer(g_rtk, &g_cap.bfr);
        bsp_cs42l84_capture_off();
        aop_set_state(cin, aop_fourcc("pw1 "), 0);
        aop_set_state(cin, aop_fourcc("idle"), 0);
        g_cap.bfr.bfr = NULL;
        return r;
    }
    g_cap.open = 1;
    g_cap.ready_mask = 0;
    g_cap.next_done = 0;
    return 0;
}

int bsp_aop_capture_stream_pop(uint8_t** period_ptr) {
    if (!g_cap.open)
        return -1;
    int n = bsp_admac_tx_service(5);
    if (n < 0) {
        bsp_aop_capture_stream_close();
        return -2;
    }
    for (int i = 0; i < n; i++) {
        g_cap.ready_mask |= 1u << (g_cap.next_done & 3u);
        g_cap.next_done++;
    }
    if (!g_cap.ready_mask)
        return -1;
    unsigned idx = 0;
    while (idx < 4 && !(g_cap.ready_mask & (1u << idx)))
        idx++;
    if (idx >= 4)
        return -1;
    g_cap.ready_mask &= ~(1u << idx);
    if (period_ptr)
        *period_ptr = (uint8_t*)g_cap.bfr.bfr + idx * g_cap.period;
    return (int)idx;
}

uint32_t bsp_aop_capture_stream_period_bytes(void) {
    return g_cap.open ? g_cap.period : 0;
}

void bsp_aop_capture_stream_close(void) {
    if (!g_cap.open)
        return;
    bsp_admac_rx_stop(5);
    bsp_cs42l84_capture_off();
    u32 cin = aop_fourcc("cin ");
    aop_set_state(cin, aop_fourcc("pw1 "), 0);
    aop_set_state(cin, aop_fourcc("idle"), 0);
    if (g_rtk && g_cap.bfr.bfr)
        rtkit_free_buffer(g_rtk, &g_cap.bfr);
    g_cap.open = 0;
    g_cap.bfr.bfr = NULL;
}

int bsp_aop_hpai_capture_stream_open(void) {
    if (g_hpai_cap.open)
        return 0;
    if (g_stream.open || g_cap.open)
        return -1;
    if (!g_aop_inited) {
        int r = bsp_aop_probe();
        if (r)
            return -1;
    }
    if (!g_rtk || !g_audio_svc)
        return -1;
    if (bsp_admac0_init() != 0)
        return -2;
    if (aop_attach_ok(aop_fourcc("pdm0")) != 0 ||
            aop_attach_ok(aop_fourcc("hpai")) != 0)
        return -3;
    int have_lpai = (aop_attach_ok(aop_fourcc("lpai")) == 0);
    if (aop_attach_ok(aop_fourcc("lilb")) != 0)
        return -3;
    if (have_lpai) {
        /* T8132 uses the T6041 AOP flow: property 300 is the writable
         * LpaiChannelControl mask (supported/enabled/history = 7).  The
         * older property 301 LpaiChannelConfig is read-only on this
         * firmware (kIOReturnNotWritable). */
        uint8_t lpai_ctl[12];
        memset(lpai_ctl, 0, sizeof(lpai_ctl));
        lpai_ctl[0] = 7u;
        lpai_ctl[4] = 7u;
        lpai_ctl[8] = 7u;
        int lr = aop_set_prop_blob(aop_fourcc("lpai"), 300,
                lpai_ctl, sizeof(lpai_ctl));
        if (lr != 0) {
            printf("aop: lpai channel control rc=%d, trying legacy cfg\n", lr);
            uint8_t lpai_cfg[16];
            memset(lpai_cfg, 0, sizeof(lpai_cfg));
            lpai_cfg[0] = 7u;
            lpai_cfg[4] = 7u;
            lpai_cfg[8] = 1u;
            lpai_cfg[12] = 7u;
            lr = aop_set_prop_blob(aop_fourcc("lpai"), 301,
                    lpai_cfg, sizeof(lpai_cfg));
            if (lr != 0)
                printf("aop: lpai channel config rc=%d\n", lr);
        }
    }
    int r = aop_set_prop_blob(aop_fourcc("pdm0"), 200,
            bsp_aop_pdm_cfg, sizeof(bsp_aop_pdm_cfg));
    if (r != 0)
        return -4;
    r = aop_set_prop_blob(aop_fourcc("pdm0"), 212,
            bsp_aop_decim_hf_cfg, sizeof(bsp_aop_decim_hf_cfg));
    if (r != 0)
        return -5;
    u32 hpai = aop_fourcc("hpai");
    r = aop_set_state(hpai, aop_fourcc("pw1 "), 0);
    if (r != 0)
        return -7;
    memset(&g_hpai_cap, 0, sizeof(g_hpai_cap));
    g_hpai_cap.period = 0x1e00u; /* 640 frames * 3ch * 4B */
    g_hpai_cap.buflen = g_hpai_cap.period * 4u;
    if (!rtkit_alloc_buffer(g_rtk, &g_hpai_cap.bfr, g_hpai_cap.buflen)) {
        aop_set_state(hpai, aop_fourcc("idle"), 0);
        return -6;
    }
    memset(g_hpai_cap.bfr.bfr, 0, g_hpai_cap.bfr.sz);
    r = bsp_admac0_rx_start(1, g_hpai_cap.bfr.dva,
            g_hpai_cap.buflen, g_hpai_cap.period);
    if (r != 0) {
        rtkit_free_buffer(g_rtk, &g_hpai_cap.bfr);
        aop_set_state(hpai, aop_fourcc("idle"), 0);
        g_hpai_cap.bfr.bfr = NULL;
        return r;
    }
    r = aop_set_state(hpai, aop_fourcc("pwrd"), 1);
    if (r != 0) {
        bsp_admac0_rx_stop(1);
        rtkit_free_buffer(g_rtk, &g_hpai_cap.bfr);
        aop_set_state(hpai, aop_fourcc("idle"), 0);
        g_hpai_cap.bfr.bfr = NULL;
        return -8;
    }
    g_hpai_cap.open = 1;
    g_hpai_cap.ready_mask = 0;
    g_hpai_cap.next_done = 0;
    printf("aop: hpai capture started period=%u\n", (unsigned)g_hpai_cap.period);
    return 0;
}

int bsp_aop_hpai_capture_stream_pop(uint8_t** period_ptr) {
    if (!g_hpai_cap.open)
        return -1;
    int n = bsp_admac0_rx_service(1);
    if (n < 0) {
        bsp_aop_hpai_capture_stream_close();
        return -2;
    }
    for (int i = 0; i < n; i++) {
        g_hpai_cap.ready_mask |= 1u << (g_hpai_cap.next_done & 3u);
        g_hpai_cap.next_done++;
    }
    if (!g_hpai_cap.ready_mask)
        return -1;
    unsigned idx = 0;
    while (idx < 4 && !(g_hpai_cap.ready_mask & (1u << idx)))
        idx++;
    if (idx >= 4)
        return -1;
    g_hpai_cap.ready_mask &= ~(1u << idx);
    if (period_ptr)
        *period_ptr = (uint8_t*)g_hpai_cap.bfr.bfr + idx * g_hpai_cap.period;
    return (int)idx;
}

uint32_t bsp_aop_hpai_capture_stream_period_bytes(void) {
    return g_hpai_cap.open ? g_hpai_cap.period : 0;
}

void bsp_aop_hpai_capture_stream_close(void) {
    if (!g_hpai_cap.open)
        return;
    bsp_admac0_rx_stop(1);
    u32 hpai = aop_fourcc("hpai");
    aop_set_state(hpai, aop_fourcc("pw1 "), 1);
    aop_set_state(hpai, aop_fourcc("idle"), 0);
    if (g_rtk && g_hpai_cap.bfr.bfr)
        rtkit_free_buffer(g_rtk, &g_hpai_cap.bfr);
    g_hpai_cap.open = 0;
    g_hpai_cap.bfr.bfr = NULL;
    printf("aop: hpai capture closed\n");
}

int bsp_aop_capture_probe(uint32_t hold_ms) {
    int r = bsp_aop_capture_stream_open();
    printf("aop: capture start ch5 r=%d period=%x\n", r,
            bsp_aop_capture_stream_period_bytes());
    if (r != 0)
        return r;
    if (!hold_ms)
        hold_ms = 300;
    int reports = 0;
    uint32_t elapsed = 0;
    uint32_t nz = 0, maxv = 0, words = 0;
    uint8_t* pp = NULL;
    while (elapsed < hold_ms) {
        usleep(10000);
        elapsed += 10;
        int idx = bsp_aop_capture_stream_pop(&pp);
        if (idx == -2)
            break;
        if (idx < 0 || !pp)
            continue;
        reports++;
        uint32_t n = bsp_aop_capture_stream_period_bytes() / 4u;
        uint32_t* w = (uint32_t*)pp;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t v = w[i] & 0xffffffu;
            if (v) {
                nz++;
                if (v > maxv)
                    maxv = v;
            }
        }
        words += n;
    }
    printf("aop: capture done reports=%d nonzero=%u/%u max=%08x started=%08x res=%x\n",
            reports, nz, words, maxv,
            bsp_admac_rx_started_bits(), bsp_admac_chan_residue(5));
    bsp_aop_capture_stream_close();
    return 0;
}

int bsp_aop_play_tone(int use_spkr, uint32_t hold_ms) {
    if (!g_rtk || !g_audio_svc)
        return -1;
    if (bsp_admac_init() != 0)
        return -2;

    u32 dev = aop_fourcc(use_spkr ? "spkr" : "cout");
    int ch = use_spkr ? 0 : 4;
    u32 channels = use_spkr ? 6 : 2;
    u32 frame_bytes = channels * 4;
    u32 period = use_spkr ? 0xfff0u : 0x8000u;
    u32 buflen = period * 4;
    u32 frames = buflen / frame_bytes;

    struct rtkit_buffer bfr;
    memset(&bfr, 0, sizeof(bfr));
    if (!rtkit_alloc_buffer(g_rtk, &bfr, buflen)) {
        printf("aop: tone buffer alloc failed\n");
        return -3;
    }
    memset(bfr.bfr, 0, bfr.sz);
    s32* samples = (s32*)bfr.bfr;
    double phase = 0.0;
    const double step = 2.0 * 3.14159265358979323846 * 440.0 / 48000.0;
    const s32 amp = use_spkr ? 0x080000 : 0x100000;
    for (u32 f = 0; f < frames; f++) {
        s32 s = (s32)(sin(phase) * (double)amp);
        u32 w = (u32)s & 0x00ffffffu;
        for (u32 c = 0; c < channels; c++)
            samples[f * channels + c] = (s32)w;
        phase += step;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    aop_set_state(dev, aop_fourcc("pw1 "), 0);
    aop_set_state(dev, aop_fourcc("pwrd"), 2);
    if (use_spkr) {
        bsp_tas2764_configure_48k();
        bsp_tas2764_set_volume(0xa1);
    } else {
        bsp_cs42l84_unmute_48k();
    }

    int r = bsp_admac_tx_start(ch, bfr.dva, buflen, period);
    printf("aop: tone start dev=%08x ch=%d r=%d dva=%llx len=%x period=%x\n",
            dev, ch, r, (unsigned long long)bfr.dva, buflen, period);
    if (r == 0) {
        printf("aop: tx_started=%08x\n", bsp_admac_tx_started_bits());
        if (use_spkr)
            bsp_tas2764_set_unmuted(1);
        if (!hold_ms)
            hold_ms = use_spkr ? 200 : 300;
        uint32_t elapsed = 0;
        int total_reports = 0;
        while (elapsed < hold_ms) {
            usleep(10000);
            elapsed += 10;
            int n = bsp_admac_tx_service(ch);
            if (n < 0)
                break;
            total_reports += n;
        }
        printf("aop: after %ums reports=%d residue=%x tx_started=%08x\n",
                hold_ms, total_reports, bsp_admac_chan_residue(ch),
                bsp_admac_tx_started_bits());
        bsp_admac_tx_stop(ch);
        if (use_spkr)
            bsp_tas2764_set_unmuted(0);
        else
            bsp_cs42l84_mute();
        aop_set_state(dev, aop_fourcc("pw1 "), 0);
        aop_set_state(dev, aop_fourcc("idle"), 0);
    }
    rtkit_free_buffer(g_rtk, &bfr);
    return r;
}
