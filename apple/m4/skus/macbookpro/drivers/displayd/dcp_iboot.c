/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "dcp_iboot.h"
#include "afk.h"
#include "assert.h"
#include "firmware.h"
#include "kboot.h"
#include "malloc.h"
#include <string.h>
#include "utils.h"

#define DCP_IBOOT_ENDPOINT     0x23
#define DCP_IBOOT_NUM_SERVICES 1

#define TXBUF_LEN 0x4000
#define RXBUF_LEN 0x4000

struct txcmd {
    u32 op;
    u32 len;
    u32 unk1;
    u32 unk2;
    u8 payload[];
};

struct rxcmd {
    u32 op;
    u32 len;
    u8 payload[];
};

struct dcp_iboot_if {
    dcp_dev_t *dcp;
    afk_epic_ep_t *epic;
    int channel;
    bool enabled;
    size_t reply_size;

    union {
        u8 txbuf[TXBUF_LEN];
        struct txcmd txcmd;
    };

    union {
        u8 rxbuf[RXBUF_LEN];
        struct rxcmd rxcmd;
    };
};

enum IBootCmd {
    IBOOT_SET_SURFACE = 1,
    IBOOT_SET_POWER = 2,
    IBOOT_GET_HPD = 3,
    IBOOT_GET_TIMING_MODES = 4,
    IBOOT_GET_COLOR_MODES = 5,
    IBOOT_SET_MODE = 6,
    IBOOT_SWAP_BEGIN = 15,
    IBOOT_SWAP_SET_LAYER = 16,
    IBOOT_SWAP_END = 18,
};

struct get_hpd_resp {
    u8 hpd;
    u8 pad[3];
    u32 timing_cnt;
    u32 color_cnt;
};

struct get_tmode_resp {
    u32 count;
    dcp_timing_mode_t modes[];
};

struct get_cmode_resp {
    u32 count;
    dcp_color_mode_t modes[];
};

struct swap_start_resp {
    u32 unk1, unk2, unk3;
    u32 swap_id;
    u32 unk4;
};

struct swap_set_layer_cmd {
    u32 unk;
    u32 layer_id;
    dcp_layer_t layer;
    dcp_rect_t src;
    dcp_rect_t dst;
    u32 unk2;
} PACKED;

struct swap_set_layer_cmd_v13_3 {
    u32 unk;
    u32 layer_id;
    dcp_layer_t layer;
    u32 unk3; // possibly part of layer
    u32 unk4; // possibly part of layer
    dcp_rect_t src;
    dcp_rect_t dst;
    u32 unk2;
} PACKED;

void dcp_ib_service_init(afk_epic_service_t *service, const char *name, const char *eclass,
                         s64 unit)
{
    dcp_iboot_if_t *iboot = service->intf;
    if (strncmp("disp0-service", eclass, 32) == 0 ||
        strncmp("dispext-service", eclass, 32) == 0) {
        if (iboot->enabled) {
            printf("dcp-iboot: service init for enabled '%s' on channel: %d\n",
                   eclass, iboot->channel);
            return;
        }
        iboot->enabled = true;
        iboot->channel = service->channel;
    }
    UNUSED(name);
    UNUSED(unit);
}

static const afk_epic_service_ops_t iboot_service_ops[] = {
    {
        .name = "disp0-service",
        .init = dcp_ib_service_init,
    },
    {
        .name = "dispext-service",
        .init = dcp_ib_service_init,
    },
    {},
};

dcp_iboot_if_t *dcp_ib_init(dcp_dev_t *dcp)
{
    dcp_iboot_if_t *iboot = calloc(1, sizeof(dcp_iboot_if_t));
    if (!iboot)
        return NULL;

    iboot->dcp = dcp;
    kboot_set_chosen("asahi,display-progress", "iboot-endpoint-start");
    iboot->epic = afk_epic_start_ep(dcp->afk, DCP_IBOOT_ENDPOINT, iboot_service_ops, false);
    if (!iboot->epic) {
        printf("dcp-iboot: failed to initialize EPIC\n");
        goto err_free;
    }
    printf("dcp-iboot: ep started\n");

    kboot_set_chosen("asahi,display-progress", "iboot-service-announce");
    int err =
        afk_epic_start_interface(iboot->epic, iboot, DCP_IBOOT_NUM_SERVICES, TXBUF_LEN, RXBUF_LEN);
    char result[48];
    snprintf(result, sizeof(result), "err=%d enabled=%d", err, iboot->enabled);
    kboot_set_chosen("asahi,iboot-interface-result", result);
    printf("dcp-iboot: iface ret=%d enabled=%d\n", err, iboot->enabled);

    if (err < 0 || !iboot->enabled) {
        printf("dcp-iboot: failed to initialize disp0 service\n");
        goto err_shutdown;
    }

    printf("dcp-iboot: init ok\n");
    return iboot;

err_shutdown:
    if (afk_epic_shutdown_ep(iboot->epic) < 0) {
        printf("dcp-iboot: ep shutdown failed\n");
        return NULL;
    }
err_free:
    printf("dcp-iboot: shutdown failed\n");
    free(iboot);
    return NULL;
}

int dcp_ib_shutdown(dcp_iboot_if_t *iboot)
{
    int ret = afk_epic_shutdown_ep(iboot->epic);
    if (ret < 0)
        return ret;

    free(iboot);
    return 0;
}

static int g_ib_quiet;

void dcp_ib_set_quiet(int quiet)
{
    g_ib_quiet = !!quiet;
}

static int dcp_ib_cmd(dcp_iboot_if_t *iboot, int op, size_t in_size)
{
    size_t rxsize = RXBUF_LEN;
    assert(in_size <= TXBUF_LEN - sizeof(struct txcmd));
    if (afk_epic_is_compact(iboot->epic)) {
        switch (op) {
            case IBOOT_SET_SURFACE:
            case IBOOT_SET_POWER:
            case IBOOT_SET_MODE:
            case IBOOT_SWAP_SET_LAYER:
            case IBOOT_SWAP_END:
                rxsize = 0;
                break;
            case IBOOT_GET_HPD:
                rxsize = sizeof(struct rxcmd) + sizeof(struct get_hpd_resp);
                break;
            case IBOOT_SWAP_BEGIN:
                rxsize = sizeof(struct rxcmd) + sizeof(struct swap_start_resp);
                break;
        }
    }

    iboot->txcmd.op = op;
    iboot->txcmd.len = sizeof(struct txcmd) + in_size;

    iboot->reply_size = 0;
    int ret = afk_epic_command(iboot->epic, iboot->channel, 0xc0, iboot->txbuf,
                              sizeof(struct txcmd) + in_size, iboot->rxbuf, &rxsize);
    if (!g_ib_quiet) {
        char result[160];
        int prefix = snprintf(result, sizeof(result), "op=%d ret=%d bytes=%lu head=", op, ret,
                              (unsigned long)rxsize);
        size_t head_size = ret < 0 ? 0 : rxsize < 16 ? rxsize : 16;
        for (size_t i = 0; i < head_size; i++)
            snprintf(result + prefix + 2 * i, 3, "%02x", (unsigned int)iboot->rxbuf[i]);
        result[prefix + 2 * head_size] = 0;
        kboot_set_chosen("asahi,iboot-interface-result", result);
    }
    if (ret < 0)
        return ret;
    iboot->reply_size = rxsize;
    return ret;
}

int dcp_ib_set_surface(dcp_iboot_if_t *iboot, dcp_layer_t *layer)
{
    _Static_assert(sizeof(dcp_plane_t) == 44 && sizeof(dcp_layer_t) == 164,
                   "iBoot surface ABI differs");
    dcp_layer_t *cmd = (void *)iboot->txcmd.payload;
    *cmd = *layer;

    return dcp_ib_cmd(iboot, IBOOT_SET_SURFACE, sizeof(*layer));
}

int dcp_ib_set_power(dcp_iboot_if_t *iboot, bool power)
{
    u8 *pwr = (void *)iboot->txcmd.payload;
    *pwr = power ? 1 : 0;

    return dcp_ib_cmd(iboot, IBOOT_SET_POWER, sizeof(*pwr));
}

int dcp_ib_get_hpd(dcp_iboot_if_t *iboot, int *timing_cnt, int *color_cnt)
{
    struct get_hpd_resp *resp = (void *)iboot->rxcmd.payload;
    int ret = dcp_ib_cmd(iboot, IBOOT_GET_HPD, 0);

    if (ret < 0)
        return ret;

    if (iboot->reply_size < sizeof(struct rxcmd) + sizeof(*resp)) {
        printf("dcp-iboot: short HPD reply\n");
        return -1;
    }
    if (timing_cnt)
        *timing_cnt = resp->timing_cnt;
    if (color_cnt)
        *color_cnt = resp->color_cnt;

    return !!resp->hpd;
}

int dcp_ib_get_timing_modes(dcp_iboot_if_t *iboot, dcp_timing_mode_t **modes)
{
    struct get_tmode_resp *resp = (void *)iboot->rxcmd.payload;
    int ret = dcp_ib_cmd(iboot, IBOOT_GET_TIMING_MODES, 0);

    if (ret < 0)
        return ret;

    if (iboot->reply_size < sizeof(struct rxcmd) + sizeof(*resp) ||
        resp->count > (iboot->reply_size - sizeof(struct rxcmd) - sizeof(*resp)) /
                          sizeof(dcp_timing_mode_t)) {
        printf("dcp-iboot: invalid timing mode reply\n");
        return -1;
    }
    *modes = resp->modes;
    return resp->count;
}

int dcp_ib_get_color_modes(dcp_iboot_if_t *iboot, dcp_color_mode_t **modes)
{
    struct get_cmode_resp *resp = (void *)iboot->rxcmd.payload;
    int ret = dcp_ib_cmd(iboot, IBOOT_GET_COLOR_MODES, 0);

    if (ret < 0)
        return ret;

    if (iboot->reply_size < sizeof(struct rxcmd) + sizeof(*resp) ||
        resp->count > (iboot->reply_size - sizeof(struct rxcmd) - sizeof(*resp)) /
                          sizeof(dcp_color_mode_t)) {
        printf("dcp-iboot: invalid color mode reply\n");
        return -1;
    }
    *modes = resp->modes;
    return resp->count;
}

int dcp_ib_set_mode(dcp_iboot_if_t *iboot, dcp_timing_mode_t *tmode, dcp_color_mode_t *cmode)
{
    struct {
        dcp_timing_mode_t tmode;
        dcp_color_mode_t cmode;
    } *cmd = (void *)iboot->txcmd.payload;

    cmd->tmode = *tmode;
    cmd->cmode = *cmode;
    return dcp_ib_cmd(iboot, IBOOT_SET_MODE, sizeof(*cmd));
}

int dcp_ib_swap_begin(dcp_iboot_if_t *iboot)
{
    struct swap_start_resp *resp = (void *)iboot->rxcmd.payload;
    int ret = dcp_ib_cmd(iboot, IBOOT_SWAP_BEGIN, 0);
    if (ret < 0)
        return ret;
    if (iboot->reply_size < sizeof(struct rxcmd) + sizeof(*resp)) {
        printf("dcp-iboot: short swap-begin reply\n");
        return -1;
    }

    return resp->swap_id;
}

static int swap_set_layer_v12_3(dcp_iboot_if_t *iboot, int layer_id, dcp_layer_t *layer,
                                dcp_rect_t *src_rect, dcp_rect_t *dst_rect)
{
    struct swap_set_layer_cmd *cmd = (void *)iboot->txcmd.payload;
    memset(cmd, 0, sizeof(*cmd));
    cmd->layer_id = layer_id;
    cmd->layer = *layer;
    cmd->src = *src_rect;
    cmd->dst = *dst_rect;

    return dcp_ib_cmd(iboot, IBOOT_SWAP_SET_LAYER, sizeof(*cmd));
}

static int swap_set_layer_v13_3(dcp_iboot_if_t *iboot, int layer_id, dcp_layer_t *layer,
                                dcp_rect_t *src_rect, dcp_rect_t *dst_rect)
{
    struct swap_set_layer_cmd_v13_3 *cmd = (void *)iboot->txcmd.payload;
    memset(cmd, 0, sizeof(*cmd));
    cmd->layer_id = layer_id;
    cmd->layer = *layer;
    cmd->src = *src_rect;
    cmd->dst = *dst_rect;

    return dcp_ib_cmd(iboot, IBOOT_SWAP_SET_LAYER, sizeof(*cmd));
}

int dcp_ib_swap_set_layer(dcp_iboot_if_t *iboot, int layer_id, dcp_layer_t *layer,
                          dcp_rect_t *src_rect, dcp_rect_t *dst_rect)
{
    if (os_firmware.version < V13_3)
        return swap_set_layer_v12_3(iboot, layer_id, layer, src_rect, dst_rect);
    else
        return swap_set_layer_v13_3(iboot, layer_id, layer, src_rect, dst_rect);
}

int dcp_ib_swap_end(dcp_iboot_if_t *iboot)
{
    memset(iboot->txcmd.payload, 0, 12);
    return dcp_ib_cmd(iboot, IBOOT_SWAP_END, 12);
}
