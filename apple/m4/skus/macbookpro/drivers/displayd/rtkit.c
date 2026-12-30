/* SPDX-License-Identifier: GPL-2.0-or-later */


#include "rtkit.h"
#include "adt.h"
#include "asc.h"
#include "dart.h"
#include "iova.h"
#include "kboot.h"
#include "malloc.h"
#include "sart.h"
#include <string.h>
#include "types.h"
#include "utils.h"
#include "m4_plat.h"

#define RTKIT_SYSLOG 1

#define rtkit_printf(...)                                                                          \
    do {                                                                                           \
        debug_printf("rtkit(%s): ", rtk->name);                                                    \
        debug_printf(__VA_ARGS__);                                                                 \
    } while (0)

#define RTKIT_EP_MGMT     0
#define RTKIT_EP_CRASHLOG 1
#define RTKIT_EP_SYSLOG   2
#define RTKIT_EP_DEBUG    3
#define RTKIT_EP_IOREPORT 4
#define RTKIT_EP_OSLOG    8

#define MGMT_TYPE GENMASK(59, 52)

#define MGMT_PWR_STATE GENMASK(15, 0)

#define MSG_BUFFER_REQUEST      1
#define MSG_BUFFER_REQUEST_SIZE GENMASK(51, 44)
#define MSG_BUFFER_REQUEST_IOVA GENMASK(41, 0)

#define MSG_SYSLOG_INIT           8
#define MSG_SYSLOG_INIT_ENTRYSIZE GENMASK(31, 24)
#define MSG_SYSLOG_INIT_COUNT     GENMASK(7, 0)
#define MSG_SYSLOG_LOG            5
#define MSG_SYSLOG_LOG_INDEX      GENMASK(7, 0)

#define MSG_OSLOG_INIT 0x10
#define MSG_OSLOG_ACK  0x30

#define MGMT_MSG_HELLO        1
#define MGMT_MSG_HELLO_ACK    2
#define MGMT_MSG_HELLO_MINVER GENMASK(15, 0)
#define MGMT_MSG_HELLO_MAXVER GENMASK(31, 16)

#define MGMT_MSG_IOP_PWR_STATE     6
#define MGMT_MSG_IOP_PWR_STATE_ACK 7

#define MGMT_MSG_EPMAP        8
#define MGMT_MSG_EPMAP_DONE   BIT(51)
#define MGMT_MSG_EPMAP_BASE   GENMASK(34, 32)
#define MGMT_MSG_EPMAP_BITMAP GENMASK(31, 0)

#define MGMT_MSG_EPMAP_REPLY      8
#define MGMT_MSG_EPMAP_REPLY_DONE BIT(51)
#define MGMT_MSG_EPMAP_REPLY_MORE BIT(0)

#define MGMT_MSG_AP_PWR_STATE     0xb
#define MGMT_MSG_AP_PWR_STATE_ACK 0xb

#define MGMT_MSG_START_EP      5
#define MGMT_MSG_START_EP_IDX  GENMASK(39, 32)
#define MGMT_MSG_START_EP_FLAG BIT(1)

#define RTKIT_MIN_VERSION 11
#define RTKIT_MAX_VERSION 12

#define IOVA_MASK GENMASK(35, 0)

enum rtkit_power_state {
    RTKIT_POWER_OFF = 0x00,
    RTKIT_POWER_SLEEP = 0x01,
    RTKIT_POWER_QUIESCED = 0x10,
    RTKIT_POWER_ON = 0x20,
    RTKIT_POWER_INIT = 0x220,
};

struct rtkit_dev {
    char *name;

    asc_dev_t *asc;
    dart_dev_t *dart;
    iova_domain_t *dart_iovad;
    sart_dev_t *sart;
    bool sram;
    u64 sram_base;
    u64 sram_size;
    u64 sram_iova_base;
    bool sram_translate;
    bool skip_cpu_start;

    u64 dva_base;

    enum rtkit_power_state iop_power;
    enum rtkit_power_state ap_power;

    struct rtkit_buffer syslog_bfr;
    struct rtkit_buffer crashlog_bfr;
    struct rtkit_buffer ioreport_bfr;
    struct rtkit_buffer oslog_bfr;

    u32 syslog_cnt, syslog_size;
    u32 epmap[8];

    u64 deadline;
    bool timed_out;
    bool crashed;
};

struct syslog_log {
    u32 hdr;
    u32 unk;
    char context[24];
    char msg[];
};

#define RTKIT_CRASHLOG_MAGIC 0x434c4845u /* CLHE */
#define RTKIT_CRASHLOG_STR   0x43737472u /* Cstr */

struct crashlog_hdr {
    u32 type;
    u32 ver;
    u32 total_size;
    u32 flags;
    u8 _padding[16];
};

struct crashlog_entry {
    u32 type;
    u32 _padding;
    u32 flags;
    u32 len;
    u8 payload[];
};

static int g_syslog_printing = 1;

void rtkit_set_syslog_printing(int enable) {
    g_syslog_printing = !!enable;
}

rtkit_dev_t *rtkit_init(const char *name, asc_dev_t *asc, dart_dev_t *dart,
                        iova_domain_t *dart_iovad, sart_dev_t *sart, bool sram)
{
    if (dart && sart) {
        printf("rtkit: Cannot use both SART and DART simultaneously\n");
        return NULL;
    }

    if (dart && !dart_iovad) {
        printf("rtkit: if DART is used iovad is already required\n");
        return NULL;
    }

    if (sram && (dart || sart)) {
        printf("rtkit: cannot use SRAM with DART or SART \n");
        return NULL;
    }

    rtkit_dev_t *rtk = calloc(1, sizeof(*rtk));
    if (!rtk)
        return NULL;

    size_t name_len = strlen(name);
    rtk->name = calloc(name_len + 1, 1);
    if (!rtk->name)
        goto out_free_rtk;
    strcpy(rtk->name, name);

    rtk->asc = asc;
    rtk->dart = dart;
    rtk->dart_iovad = dart_iovad;
    rtk->sart = sart;
    rtk->sram = sram;
    rtk->iop_power = RTKIT_POWER_OFF;
    rtk->ap_power = RTKIT_POWER_OFF;
    rtk->dva_base = 0;

    rtk->sram_iova_base = ~0ULL;
    int iop_node = asc_get_iop_node(asc);
    if (iop_node >= 0)
        ADT_GETPROP(adt, iop_node, "asc-dram-mask", &rtk->dva_base);

    return rtk;

out_free_rtk:
    free(rtk);
    return NULL;
}

void rtkit_free(rtkit_dev_t *rtk)
{
    rtkit_free_buffer(rtk, &rtk->syslog_bfr);
    rtkit_free_buffer(rtk, &rtk->crashlog_bfr);
    rtkit_free_buffer(rtk, &rtk->ioreport_bfr);
    rtkit_free_buffer(rtk, &rtk->oslog_bfr);
    free(rtk->name);
    free(rtk);
}

void rtkit_set_sram_range(rtkit_dev_t *rtk, u64 base, u64 size)
{
    rtk->sram_base = base;
    rtk->sram_size = size;
}

void rtkit_set_sram_iova_base(rtkit_dev_t *rtk, u64 base)
{
    rtk->sram_iova_base = base;
    rtk->sram_translate = true;
}

void rtkit_set_skip_cpu_start(rtkit_dev_t *rtk, bool skip)
{
    rtk->skip_cpu_start = skip;
}

void rtkit_set_deadline(rtkit_dev_t *rtk, u32 usec)
{
    rtk->deadline = usec ? timeout_calculate(usec) : 0;
    rtk->timed_out = false;
}

bool rtkit_deadline_expired(rtkit_dev_t *rtk)
{
    if (!rtk->deadline)
        return false;
    if (rtk->timed_out)
        return true;
    if (!timeout_expired(rtk->deadline))
        return false;

    rtk->timed_out = true;
    printf("rtkit(%s): DEADLINE TIMEOUT\n", rtk->name);
    return true;
}

static bool rtkit_recv_timeout(rtkit_dev_t *rtk, struct asc_message *msg, u32 usec)
{
    u64 timeout = timeout_calculate(usec);

    while (!timeout_expired(timeout)) {
        if (rtkit_deadline_expired(rtk))
            return false;
        if (asc_recv(rtk->asc, msg))
            return !rtkit_deadline_expired(rtk);
    }

    return false;
}

bool rtkit_send(rtkit_dev_t *rtk, const struct rtkit_message *msg)
{
    if (rtkit_deadline_expired(rtk))
        return false;

    struct asc_message asc_msg;

    asc_msg.msg0 = msg->msg;
    asc_msg.msg1 = msg->ep;

    return asc_send(rtk->asc, &asc_msg) && !rtkit_deadline_expired(rtk);
}

bool rtkit_map(rtkit_dev_t *rtk, void *phys, size_t sz, u64 *dva)
{
    sz = ALIGN_UP(sz, 16384);

    if (rtk->sart) {
        if (!sart_add_allowed_region(rtk->sart, phys, sz)) {
            rtkit_printf("sart_add_allowed_region failed (%p, 0x%lx)\n", phys, sz);
            return false;
        }
        *dva = (u64)phys;
        return true;
    } else if (rtk->dart) {
        u64 iova = iova_alloc(rtk->dart_iovad, sz);
        if (!iova) {
            rtkit_printf("failed to alloc iova (size 0x%lx)\n", sz);
            return false;
        }

        if (dart_map(rtk->dart, iova, phys, sz) < 0) {
            rtkit_printf("failed to DART map %p -> 0x%lx (0x%lx)\n", phys, iova, sz);
            iova_free(rtk->dart_iovad, iova, sz);
            return false;
        }

        *dva = iova | rtk->dva_base;
        return true;
    } else {
        rtkit_printf("TODO: implement no IOMMU buffers\n");
        return false;
    }
}

bool rtkit_unmap(rtkit_dev_t *rtk, u64 dva, size_t sz)
{
    if (rtk->sart) {
        if (!sart_remove_allowed_region(rtk->sart, (void *)dva, sz))
            rtkit_printf("sart_remove_allowed_region failed (0x%lx, 0x%lx)\n", dva, sz);
        return true;
    } else if (rtk->dart) {
        dva &= ~rtk->dva_base;
        dart_unmap(rtk->dart, dva & IOVA_MASK, sz);
        iova_free(rtk->dart_iovad, dva & IOVA_MASK, sz);
        return true;
    } else {
        rtkit_printf("TODO: implement no IOMMU buffers\n");
        return false;
    }
}

bool rtkit_alloc_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr, size_t sz)
{
    size_t asz = ALIGN_UP(sz, 16384);
    u64 phys = 0;
    void *va = m4_dma_alloc((u32)asz, &phys);
    if (!va) {
        rtkit_printf("unable to allocate %zu buffer\n", sz);
        return false;
    }
    memset(bfr, 0, sizeof(*bfr));
    bfr->bfr = va;
    bfr->phys = phys;
    bfr->own = true;
    bfr->sz = asz;
    if (!rtkit_map(rtk, (void *)(uintptr_t)phys, asz, &bfr->dva)) {
        m4_dma_free(va);
        memset(bfr, 0, sizeof(*bfr));
        return false;
    }
    return true;
}

bool rtkit_free_buffer(rtkit_dev_t *rtk, struct rtkit_buffer *bfr)
{
    if (!bfr->bfr)
        return true;
    if (!bfr->own)
        return true;
    if (!rtkit_unmap(rtk, bfr->dva, bfr->sz))
        return false;
    m4_dma_free(bfr->bfr);
    memset(bfr, 0, sizeof(*bfr));
    return true;
}

static bool rtkit_handle_buffer_request(rtkit_dev_t *rtk, struct rtkit_message *msg,
                                        struct rtkit_buffer *bfr)
{
    size_t n_4kpages = FIELD_GET(MSG_BUFFER_REQUEST_SIZE, msg->msg);
    size_t sz = n_4kpages << 12;
    u64 addr = FIELD_GET(MSG_BUFFER_REQUEST_IOVA, msg->msg);

    if (rtk->sram) {
        u64 base = rtk->sram_translate ? rtk->sram_iova_base : rtk->sram_base;
        if (!addr || (addr & 3) || !sz || addr < base || sz > rtk->sram_size ||
            addr - base > rtk->sram_size - sz) {
            rtkit_printf("IOP provided an invalid SRAM buffer range\n");
            return false;
        }
        u64 phys = rtk->sram_translate ?
                rtk->sram_base + (addr - rtk->sram_iova_base) : addr;
        bfr->dva = addr;
        bfr->phys = phys;
        bfr->bfr = m4_map_ram_nc(phys, (u32)sz);
        bfr->own = false;
        bfr->sz = sz;
        if (!bfr->bfr) {
            rtkit_printf("unable to map SRAM buffer 0x%lx\n", addr);
            return false;
        }
        return true;
    } else if (addr) {
        bfr->dva = addr & ~rtk->dva_base;
        bfr->sz = sz;
        if (rtk->sart) {
            bfr->phys = bfr->dva;
        } else {
            void *phys = dart_translate(rtk->dart, bfr->dva & IOVA_MASK);
            if (!phys) {
                rtkit_printf("failed to translate pre-allocated buffer (ep 0x%x, buf 0x%lx)\n",
                             msg->ep, addr);
                return false;
            }
            bfr->phys = (u64)(uintptr_t)phys;
        }
        bfr->bfr = m4_map_ram_nc(bfr->phys, (u32)sz);
        bfr->own = false;
        if (!bfr->bfr) {
            rtkit_printf("failed to map pre-allocated buffer (ep 0x%x, phys 0x%lx)\n", msg->ep,
                         bfr->phys);
            return false;
        }
        rtkit_printf("pre-allocated buffer (ep 0x%x, dva 0x%lx, phys 0x%lx)\n", msg->ep, addr,
                     bfr->phys);
        return true;

    } else {
        if (!rtkit_alloc_buffer(rtk, bfr, sz)) {
            rtkit_printf("unable to allocate buffer\n");
            return false;
        }
    }

    struct asc_message reply;
    reply.msg1 = msg->ep;
    reply.msg0 = FIELD_PREP(MGMT_TYPE, MSG_BUFFER_REQUEST);
    reply.msg0 |= FIELD_PREP(MSG_BUFFER_REQUEST_SIZE, n_4kpages);
    if (!addr)
        reply.msg0 |= FIELD_PREP(MSG_BUFFER_REQUEST_IOVA, bfr->dva | rtk->dva_base);

    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &reply)) {
        rtkit_printf("unable to send buffer reply\n");
        rtkit_free_buffer(rtk, bfr);
        goto error;
    }

    return true;

error:
    return false;
}

static void rtkit_crashed(rtkit_dev_t *rtk)
{
    struct crashlog_hdr *hdr = rtk->crashlog_bfr.bfr;
    rtk->crashed = true;

    rtkit_printf("IOP crashed!\n");

    if (!hdr || rtk->crashlog_bfr.sz < sizeof(*hdr) || hdr->type != RTKIT_CRASHLOG_MAGIC ||
        hdr->total_size < sizeof(*hdr) || hdr->total_size > rtk->crashlog_bfr.sz) {
        rtkit_printf("invalid crashlog header\n");
        return;
    }

    u8 *cursor = (void *)(hdr + 1);
    u8 *end = (u8 *)hdr + hdr->total_size;
    rtkit_printf("== CRASH INFO ==\n");
    while ((size_t)(end - cursor) >= sizeof(struct crashlog_entry)) {
        if (rtkit_deadline_expired(rtk))
            return;
        struct crashlog_entry *p = (void *)cursor;
        if (p->type == RTKIT_CRASHLOG_MAGIC)
            return;
        if (p->len < sizeof(*p) || p->len > (size_t)(end - cursor)) {
            rtkit_printf("invalid crashlog entry length\n");
            return;
        }
        if (p->type == RTKIT_CRASHLOG_STR && p->len >= sizeof(*p) + 4)
            rtkit_printf("  Message %d: %.*s\n", p->payload[0],
                         (int)(p->len - sizeof(*p) - 4), &p->payload[4]);
        else
            rtkit_printf("  0x%x\n", p->type);
        cursor += p->len;
    }
}

u32 rtkit_epmap(rtkit_dev_t *rtk, u32 base) {
    return (rtk && base < 8) ? rtk->epmap[base] : 0;
}

bool rtkit_can_recv(rtkit_dev_t *rtk)
{    if (rtkit_deadline_expired(rtk) || rtk->crashed)
        return false;

    return asc_can_recv(rtk->asc);
}

int rtkit_recv(rtkit_dev_t *rtk, struct rtkit_message *msg)
{
    struct asc_message asc_msg;
    bool ok = true;

    if (rtkit_deadline_expired(rtk) || rtk->crashed)
        return -1;

    while (asc_recv(rtk->asc, &asc_msg)) {
        if (rtkit_deadline_expired(rtk))
            return -1;

        if (asc_msg.msg1 >= 0x100) {
            rtkit_printf("WARNING: received message for invalid endpoint %x >= 0x100\n",
                         asc_msg.msg1);
            continue;
        }

        msg->msg = asc_msg.msg0;
        msg->ep = (u8)asc_msg.msg1;

        /* if this is an app message we can just forward it to the caller */
        if (msg->ep >= 0x20)
            return 1;

        u32 msgtype = FIELD_GET(MGMT_TYPE, msg->msg);
        switch (msg->ep) {
            case RTKIT_EP_MGMT:
                switch (msgtype) {
                    case MGMT_MSG_IOP_PWR_STATE_ACK:
                        rtk->iop_power = FIELD_GET(MGMT_PWR_STATE, msg->msg);
                        break;
                    case MGMT_MSG_AP_PWR_STATE_ACK:
                        rtk->ap_power = FIELD_GET(MGMT_PWR_STATE, msg->msg);
                        break;
                    default:
                        rtkit_printf("unknown management message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_SYSLOG:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
                        ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->syslog_bfr);
                        break;
                    case MSG_SYSLOG_INIT:
                        rtk->syslog_cnt = FIELD_GET(MSG_SYSLOG_INIT_COUNT, msg->msg);
                        rtk->syslog_size = FIELD_GET(MSG_SYSLOG_INIT_ENTRYSIZE, msg->msg);
                        break;
                    case MSG_SYSLOG_LOG:
#ifdef RTKIT_SYSLOG
                    {
                        u64 index = FIELD_GET(MSG_SYSLOG_LOG_INDEX, msg->msg);
                        u64 msg_size = rtk->syslog_size;
                        if (rtk->syslog_bfr.bfr && msg_size >= 16 && msg_size <= 512) {
                            u64 stride = msg_size + 0x20;
                            if ((index + 1) * stride <= rtk->syslog_bfr.sz) {
                                u8 *ent = (u8 *)rtk->syslog_bfr.bfr + stride * index;
                                char ctx[25], body[513];
                                memcpy(ctx, ent + 8, 24);
                                ctx[24] = 0;
                                memcpy(body, ent + 32, msg_size);
                                body[msg_size] = 0;
                                if (g_syslog_printing) {
                                    rtkit_printf("syslog: [%s]%s", ctx, body);
                                    size_t bl = strlen(body);
                                    if (!bl || body[bl - 1] != '\n')
                                        printf("\n");
                                }
                            }
                        }
                    }
#endif
                        if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &asc_msg))
                            rtkit_printf("failed to ack syslog\n");
                        break;
                    default:
                        rtkit_printf("unknown syslog message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_CRASHLOG:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
                        if (!rtk->crashlog_bfr.bfr) {
                            ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->crashlog_bfr);
                        } else {
                            rtkit_crashed(rtk);
                            return -1;
                        }
                        break;
                    default:
                        rtkit_printf("unknown crashlog message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_IOREPORT:
                switch (msgtype) {
                    case MSG_BUFFER_REQUEST:
                        ok = ok && rtkit_handle_buffer_request(rtk, msg, &rtk->ioreport_bfr);
                        break;
                    /* unknown but must be ACKed */
                    case 0x8:
                    case 0xc:
                        if (!rtkit_send(rtk, msg))
                            rtkit_printf("unable to ACK unknown ioreport message\n");
                        break;
                    default:
                        rtkit_printf("unknown ioreport message %x\n", msgtype);
                }
                break;
            case RTKIT_EP_OSLOG: {
                u8 type = (u8)(msg->msg >> 56);
                if (type == 1) { /* buffer request */
                    u64 size = (msg->msg >> 36) & 0xfffffULL;
                    if (!size) {
                        ok = false;
                        break;
                    }
                    if (!rtk->oslog_bfr.bfr) {
                        if (!rtkit_alloc_buffer(rtk, &rtk->oslog_bfr, size)) {
                            ok = false;
                            break;
                        }
                    }
                    u64 reply = (1ULL << 56) |
                                ((rtk->oslog_bfr.sz & 0xfffffULL) << 36) |
                                ((rtk->oslog_bfr.dva >> 12) & ((1ULL << 36) - 1));
                    struct rtkit_message r = { .ep = RTKIT_EP_OSLOG, .msg = reply };
                    if (!rtkit_send(rtk, &r))
                        ok = false;
                } else if (type == 2) { /* log write: echo back */
                    struct rtkit_message r = { .ep = RTKIT_EP_OSLOG, .msg = msg->msg };
                    (void)rtkit_send(rtk, &r);
                } else {
                    rtkit_printf("unknown oslog message %lx\n", msg->msg);
                }
                break;
            }
            default:
                rtkit_printf("message to unknown system endpoint 0x%02x: %lx\n", msg->ep, msg->msg);
        }

        if (!ok) {
            rtkit_printf("failed to handle system message 0x%02x: %lx\n", msg->ep, msg->msg);
            return -1;
        }
    }

    return rtkit_deadline_expired(rtk) ? -1 : 0;
}

bool rtkit_start_ep(rtkit_dev_t *rtk, u8 ep)
{
    if (rtkit_deadline_expired(rtk))
        return false;

    struct asc_message msg;

    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_START_EP);
    msg.msg0 |= MGMT_MSG_START_EP_FLAG;
    msg.msg0 |= FIELD_PREP(MGMT_MSG_START_EP_IDX, ep);
    msg.msg1 = RTKIT_EP_MGMT;

    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to start endpoint 0x%02x\n", ep);
        return false;
    }

    return !rtkit_deadline_expired(rtk);
}

bool rtkit_boot(rtkit_dev_t *rtk)
{
    if (rtkit_deadline_expired(rtk))
        return false;

    struct asc_message msg;

    /* boot the IOP if it isn't already */
    if (!rtk->skip_cpu_start)
        asc_cpu_start(rtk->asc);
    /* can be sent unconditionally to wake up a possibly sleeping IOP */
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) |
               FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_INIT);
    msg.msg1 = RTKIT_EP_MGMT;
    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send wakeup message\n");
        return false;
    }

    bool got_hello = false;
    u64 hello_deadline = timeout_calculate(2 * USEC_PER_SEC);
    while (!timeout_expired(hello_deadline)) {
        if (!rtkit_recv_timeout(rtk, &msg, USEC_PER_SEC)) {
            if (rtkit_deadline_expired(rtk) || timeout_expired(hello_deadline))
                break;
            continue;
        }
        if (msg.msg1 != RTKIT_EP_MGMT) {
            rtkit_printf("ignoring message on EP 0x%x while waiting for HELLO\n",
                    msg.msg1);
            continue;
        }
        u32 type = FIELD_GET(MGMT_TYPE, msg.msg0);
        if (type != MGMT_MSG_HELLO) {
            rtkit_printf("ignoring mgmt type 0x%02x while waiting for HELLO\n",
                    type);
            continue;
        }
        got_hello = true;
        break;
    }
    if (!got_hello) {
        rtkit_printf("did not receive HELLO\n");
        return false;
    }

    u32 msgtype = FIELD_GET(MGMT_TYPE, msg.msg0);

    u32 min_ver, max_ver, want_ver;
    min_ver = FIELD_GET(MGMT_MSG_HELLO_MINVER, msg.msg0);
    max_ver = FIELD_GET(MGMT_MSG_HELLO_MAXVER, msg.msg0);
    want_ver = min(RTKIT_MAX_VERSION, max_ver);

    if (min_ver > RTKIT_MAX_VERSION || max_ver < RTKIT_MIN_VERSION) {
        rtkit_printf("supported versions [%d,%d] must overlap versions [%d,%d]\n",
                     RTKIT_MIN_VERSION, RTKIT_MAX_VERSION, min_ver, max_ver);
        return false;
    }

    rtkit_printf("booting with version %d\n", want_ver);

    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_HELLO_ACK);
    msg.msg0 |= FIELD_PREP(MGMT_MSG_HELLO_MINVER, want_ver);
    msg.msg0 |= FIELD_PREP(MGMT_MSG_HELLO_MAXVER, want_ver);
    msg.msg1 = RTKIT_EP_MGMT;
    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("couldn't send HELLO ack\n");
        return false;
    }

    bool has_crashlog = false;
    bool has_debug = false;
    bool has_ioreport = false;
    bool has_syslog = false;
    bool has_oslog = false;
    bool has_tracekit = false;
    bool got_epmap = false;
    bool trace_dcp = strcmp(rtk->name, "dcp") == 0;
    u32 epmap[8] = {0};
    u64 epmap_deadline = timeout_calculate(5 * USEC_PER_SEC);
    while (!got_epmap) {
        if (timeout_expired(epmap_deadline)) {
            rtkit_printf("couldn't receive message while waiting for endpoint map\n");
            return false;
        }
        if (!rtkit_recv_timeout(rtk, &msg, USEC_PER_SEC)) {
            if (!timeout_expired(epmap_deadline))
                continue;
            rtkit_printf("couldn't receive message while waiting for endpoint map\n");
            return false;
        }

        if (msg.msg1 != RTKIT_EP_MGMT) {
            rtkit_printf("ignoring message on EP 0x%x while waiting for endpoint map\n",
                    msg.msg1);
            continue;
        }

        msgtype = FIELD_GET(MGMT_TYPE, msg.msg0);
        if (msgtype != MGMT_MSG_EPMAP) {
            rtkit_printf("ignoring mgmt type 0x%x while waiting for endpoint map\n",
                    msgtype);
            continue;
        }

        u32 bitmap = FIELD_GET(MGMT_MSG_EPMAP_BITMAP, msg.msg0);
        u32 base = FIELD_GET(MGMT_MSG_EPMAP_BASE, msg.msg0);
        rtk->epmap[base & 7] = bitmap;
        if (trace_dcp)
            epmap[base] = bitmap;
        for (unsigned int i = 0; i < 32; i++) {
            if (bitmap & (1U << i)) {
                u8 ep_idx = 32 * base + i;

                if (ep_idx >= 0x20)
                    continue;
                switch (ep_idx) {
                    case RTKIT_EP_CRASHLOG:
                        has_crashlog = true;
                        break;
                    case RTKIT_EP_DEBUG:
                        has_debug = true;
                        break;
                    case RTKIT_EP_IOREPORT:
                        has_ioreport = true;
                        break;
                    case RTKIT_EP_SYSLOG:
                        has_syslog = true;
                        break;
                    case RTKIT_EP_OSLOG:
                        has_oslog = true;
                        break;
                    case 0x0a:
                        has_tracekit = true;
                        break;
                    case RTKIT_EP_MGMT:
                        break;
                    default:
                        rtkit_printf("unknown system endpoint 0x%02x\n", ep_idx);
                }
            }
        }

        if (msg.msg0 & MGMT_MSG_EPMAP_DONE)
            got_epmap = true;

        msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_EPMAP_REPLY);
        msg.msg0 |= FIELD_PREP(MGMT_MSG_EPMAP_BASE, base);
        if (got_epmap)
            msg.msg0 |= MGMT_MSG_EPMAP_REPLY_DONE;
        else
            msg.msg0 |= MGMT_MSG_EPMAP_REPLY_MORE;

        msg.msg1 = RTKIT_EP_MGMT;

        if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
            rtkit_printf("couldn't reply to endpoint map\n");
            return false;
        }
    }

    if (trace_dcp) {
        char endpoints[65];
        for (unsigned int base = 0; base < ARRAY_SIZE(epmap); base++)
            snprintf(endpoints + base * 8, 9, "%08x", epmap[base]);
        kboot_set_chosen("asahi,dcp-endpoints", endpoints);
    }

    /* start all required system endpoints */
    if (has_debug && !rtkit_start_ep(rtk, RTKIT_EP_DEBUG))
        return false;
    if (has_crashlog && !rtkit_start_ep(rtk, RTKIT_EP_CRASHLOG))
        return false;
    if (has_syslog && !rtkit_start_ep(rtk, RTKIT_EP_SYSLOG))
        return false;
    if (has_ioreport && !rtkit_start_ep(rtk, RTKIT_EP_IOREPORT))
        return false;
    if (has_oslog && !rtkit_start_ep(rtk, RTKIT_EP_OSLOG))
        return false;
    if (has_tracekit && !rtkit_start_ep(rtk, 0x0a))
        return false;

    while (rtk->iop_power != RTKIT_POWER_ON) {
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);
        if (ret == 1)
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during boot: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
        else if (ret < 0)
            return false;
    }

    /* this enables syslog */
    msg.msg0 =
        FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) | FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_ON);
    msg.msg1 = RTKIT_EP_MGMT;
    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send AP power message\n");
        return false;
    }

    u64 ack_deadline = timeout_calculate(2000000);
    while (rtk->ap_power != RTKIT_POWER_ON && !timeout_expired(ack_deadline)) {
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);
        if (ret < 0)
            return false;
        if (ret == 1)
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during AP power: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
    }
    if (rtk->ap_power != RTKIT_POWER_ON) {
        rtkit_printf("AP power ack timeout\n");
        return false;
    }

    return !rtkit_deadline_expired(rtk);
}

static bool rtkit_switch_power_state(rtkit_dev_t *rtk, enum rtkit_power_state target)
{
    struct asc_message msg;

    if (rtkit_deadline_expired(rtk) || rtk->crashed)
        return false;

    /* AP power should always go to QUIESCED, otherwise rebooting doesn't work */
    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_AP_PWR_STATE) |
               FIELD_PREP(MGMT_PWR_STATE, RTKIT_POWER_QUIESCED);
    msg.msg1 = RTKIT_EP_MGMT;
    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send shutdown message\n");
        return false;
    }

    while (rtk->ap_power != RTKIT_POWER_QUIESCED) {
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);

        if (ret > 0) {
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during shutdown: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
            continue;
        } else if (ret < 0) {
            rtkit_printf("receive failed during shutdown\n");
            return false;
        }
    }

    msg.msg0 = FIELD_PREP(MGMT_TYPE, MGMT_MSG_IOP_PWR_STATE) | FIELD_PREP(MGMT_PWR_STATE, target);
    if (rtkit_deadline_expired(rtk) || !asc_send(rtk->asc, &msg)) {
        rtkit_printf("unable to send shutdown message\n");
        return false;
    }

    while (rtk->iop_power != target) {
        struct rtkit_message rtk_msg;
        int ret = rtkit_recv(rtk, &rtk_msg);

        if (ret > 0) {
            rtkit_printf("unexpected message to non-system endpoint 0x%02x during shutdown: %lx\n",
                         rtk_msg.ep, rtk_msg.msg);
            continue;
        } else if (ret < 0) {
            rtkit_printf("receive failed during shutdown\n");
            return false;
        }
    }

    return !rtkit_deadline_expired(rtk);
}

bool rtkit_quiesce(rtkit_dev_t *rtk)
{
    return rtkit_switch_power_state(rtk, RTKIT_POWER_QUIESCED);
}

bool rtkit_sleep(rtkit_dev_t *rtk)
{
    if (!rtkit_switch_power_state(rtk, RTKIT_POWER_SLEEP))
        return false;

    asc_cpu_stop(rtk->asc);
    return true;
}
