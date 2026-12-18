#include <bsp/bsp_btmtk.h>
#include <string.h>
#include <unistd.h>
#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>

#define MTK_FW_HDR_SIZE           32u
#define MTK_FW_GD_SIZE            64u
#define MTK_FW_SEC_MAP_SIZE       64u
#define MTK_SEC_MAP_COMMON        12u
#define MTK_SEC_MAP_SEND          52u
#define MTK_SEC_MAP_OFF_SECOFFSET 4u
#define MTK_SEC_MAP_OFF_DLSIZE    16u
#define MTK_GD_OFF_SECTION_NUM    12u
#define MTK_PROBE_ATTEMPTS        20u
#define MTK_PROBE_WAIT_MS         100u
#define MTK_ACTIVATION_WAIT_MS    120u

#define HCI_EV_WMT                0xe4
#define WMT_OP_PATCH_DWNLD        1
#define WMT_OP_FUNC_CTRL          6
#define WMT_PATCH_UNDONE          0
#define WMT_PATCH_PROGRESS        1
#define WMT_PATCH_DONE            2
#define WMT_ON_DONE               0
#define WMT_ON_UNDONE             1
#define WMT_ON_PROGRESS           2

int bsp_btmtk_wmt_encode(const bsp_btmtk_fw_cmd_t *cmd, uint8_t *frame,
                         uint32_t capacity) {
    if (!cmd || !frame || cmd->length > sizeof(cmd->data))
        return -1;
    uint32_t length = cmd->length;
    /* Validate before writing even the HCI header; no partial frame on error. */
    if (capacity < 8u + length)
        return -1;
    frame[0] = 0x6f;
    frame[1] = 0xfc;
    frame[2] = (uint8_t)(5u + length);
    frame[3] = 1;
    frame[4] = cmd->op;
    frame[5] = (uint8_t)(length + 1u);
    frame[6] = (uint8_t)((length + 1u) >> 8);
    frame[7] = cmd->flag;
    memcpy(frame + 8, cmd->data, length);
    return (int)(8u + length);
}

int bsp_btmtk_wmt_decode(const uint8_t *event, uint32_t length,
                         uint8_t expected_op) {
    if (!event || length < 7u)
        return -1;
    /* USB raw WMT events are 0xe4, not generic HCI vendor events (0xff). */
    if (event[0] != HCI_EV_WMT || event[2] != 2 ||
            event[3] != expected_op || (uint32_t)event[1] + 2u != length)
        return -1;
    uint32_t dlen = (uint32_t)event[4] | ((uint32_t)event[5] << 8);
    if (dlen < 1u || dlen + 4u != event[1])
        return -1;
    switch (expected_op) {
    case WMT_OP_PATCH_DWNLD:
        /* Linux maps any non-1/2 flag (real MT7925 sends 0xff) to UNDONE. */
        if (event[6] == WMT_PATCH_DONE)
            return WMT_PATCH_DONE;
        if (event[6] == WMT_PATCH_PROGRESS)
            return WMT_PATCH_PROGRESS;
        return WMT_PATCH_UNDONE;
    case WMT_OP_FUNC_CTRL: {
        if (length == 7u)
            return event[6] ? WMT_ON_UNDONE : WMT_ON_DONE;
        /* A status word must be exactly two bytes, never a truncated ACK. */
        if (length != 9u)
            return -1;
        uint32_t status = ((uint32_t)event[7] << 8) | event[8];
        if (status == 0x0404)
            return WMT_ON_DONE;
        if (status == 0x0420)
            return WMT_ON_PROGRESS;
        return WMT_ON_UNDONE;
    }
    default:
        return -1;
    }
}

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int fw_fail(bsp_btmtk_fw_state_t *state) {
    state->phase = BSP_BTMTK_FW_FAILED;
    state->awaiting = 0;
    state->pending_length = 0;
    return -1;
}

static const uint8_t *fw_map(const bsp_btmtk_fw_state_t *state,
                             uint32_t section) {
    return state->fw + MTK_FW_HDR_SIZE + MTK_FW_GD_SIZE +
           MTK_FW_SEC_MAP_SIZE * section;
}

static void fw_select_section(bsp_btmtk_fw_state_t *state, uint64_t now_ms) {
    state->retry = 0;
    state->payloadpos = 0;
    state->not_before = 0;
    for (; state->section < state->section_num; state->section++) {
        const uint8_t *map = fw_map(state, state->section);
        state->dlsize = rd_le32(map + MTK_SEC_MAP_OFF_DLSIZE);
        if (!state->dlsize)
            continue;
        state->secoffset = rd_le32(map + MTK_SEC_MAP_OFF_SECOFFSET);
        state->phase = BSP_BTMTK_FW_PROBE;
        return;
    }
    state->phase = BSP_BTMTK_FW_ACTIVATION;
    state->not_before = now_ms + MTK_ACTIVATION_WAIT_MS;
}

int bsp_btmtk_fw_init(bsp_btmtk_fw_state_t *state, const uint8_t *fw,
                      uint32_t fw_len) {
    if (!state)
        return -1;
    memset(state, 0, sizeof(*state));
    if (!fw || fw_len < MTK_FW_HDR_SIZE + MTK_FW_GD_SIZE)
        return -1;
    uint32_t sections = rd_le32(fw + MTK_FW_HDR_SIZE + MTK_GD_OFF_SECTION_NUM);
    if (!sections || sections >
            (fw_len - MTK_FW_HDR_SIZE - MTK_FW_GD_SIZE) / MTK_FW_SEC_MAP_SIZE)
        return -1;
    state->fw = fw;
    state->fw_len = fw_len;
    state->section_num = sections;
    /* Validate every section before any command can partially program the chip. */
    for (uint32_t i = 0; i < sections; i++) {
        const uint8_t *map = fw_map(state, i);
        uint32_t offset = rd_le32(map + MTK_SEC_MAP_OFF_SECOFFSET);
        uint32_t size = rd_le32(map + MTK_SEC_MAP_OFF_DLSIZE);
        if (size && (offset > fw_len || size > fw_len - offset))
            return -1;
    }
    state->phase = BSP_BTMTK_FW_SECTION;
    return 0;
}

int bsp_btmtk_fw_next(bsp_btmtk_fw_state_t *state, uint64_t now_ms,
                      bsp_btmtk_fw_cmd_t *cmd) {
    if (!state || state->phase == BSP_BTMTK_FW_FAILED)
        return -1;
    if (!cmd)
        return fw_fail(state);
    if (state->awaiting || now_ms < state->not_before)
        return 0;
    if (state->phase == BSP_BTMTK_FW_SECTION)
        fw_select_section(state, now_ms);
    switch (state->phase) {
    case BSP_BTMTK_FW_PROBE:
        cmd->op = WMT_OP_PATCH_DWNLD;
        cmd->flag = 0;
        cmd->length = MTK_SEC_MAP_SEND + 1;
        cmd->data[0] = 0;
        memcpy(cmd->data + 1, fw_map(state, state->section) +
               MTK_SEC_MAP_COMMON, MTK_SEC_MAP_SEND);
        state->retry++;
        break;
    case BSP_BTMTK_FW_PAYLOAD: {
        uint32_t left = state->dlsize - state->payloadpos;
        cmd->op = WMT_OP_PATCH_DWNLD;
        cmd->length = left > sizeof(cmd->data) ? sizeof(cmd->data) : left;
        /* Linux gives the first block priority even when it is also the last. */
        cmd->flag = !state->payloadpos ? 1 : (left == cmd->length ? 3 : 2);
        memcpy(cmd->data, state->fw + state->secoffset + state->payloadpos,
               cmd->length);
        break;
    }
    case BSP_BTMTK_FW_ACTIVATION:
        if (now_ms < state->not_before)
            return 0;
        state->phase = BSP_BTMTK_FW_DONE;
        return 2;
    case BSP_BTMTK_FW_DONE:
        return 2;
    default:
        return fw_fail(state);
    }
    state->pending_length = cmd->length;
    state->awaiting = 1;
    return 1;
}

int bsp_btmtk_fw_complete(bsp_btmtk_fw_state_t *state, int status,
                          uint64_t now_ms) {
    if (!state || state->phase == BSP_BTMTK_FW_FAILED)
        return -1;
    if (!state->awaiting || status < 0)
        return fw_fail(state);
    uint32_t length = state->pending_length;
    state->awaiting = 0;
    state->pending_length = 0;
    switch (state->phase) {
    case BSP_BTMTK_FW_PROBE:
        if (status == WMT_PATCH_UNDONE) {
            state->phase = BSP_BTMTK_FW_PAYLOAD;
            state->not_before = 0;
        } else if (status == WMT_PATCH_DONE) {
            state->section++;
            fw_select_section(state, now_ms);
        } else if (status == WMT_PATCH_PROGRESS && state->retry < MTK_PROBE_ATTEMPTS) {
            state->not_before = now_ms + MTK_PROBE_WAIT_MS;
        } else {
            return fw_fail(state);
        }
        return 0;
    case BSP_BTMTK_FW_PAYLOAD:
        if (status == WMT_PATCH_PROGRESS)
            return fw_fail(state);
        state->payloadpos += length;
        if (state->payloadpos == state->dlsize) {
            state->section++;
            fw_select_section(state, now_ms);
        }
        return 0;
    default:
        return fw_fail(state);
    }
}

int bsp_btmtk_setup_fw(const uint8_t *fw, uint32_t fw_len,
                       bsp_btmtk_wmt_fn wmt) {
    bsp_btmtk_fw_state_t state;
    bsp_btmtk_fw_cmd_t cmd;
    if (!wmt || bsp_btmtk_fw_init(&state, fw, fw_len) < 0) {
        klog("btmtk: invalid firmware or transport\n");
        return -1;
    }
    for (;;) {
        uint64_t now_ms = kernel_tic_ms(0);
        int result = bsp_btmtk_fw_next(&state, now_ms, &cmd);
        if (result < 0) {
            klog("btmtk: firmware download failed\n");
            return -1;
        }
        if (result == 2) {
            klog("btmtk: firmware download done\n");
            return 0;
        }
        if (result == 1) {
            int status = wmt(cmd.op, cmd.flag, cmd.data, cmd.length);
            if (bsp_btmtk_fw_complete(&state, status, kernel_tic_ms(0)) < 0) {
                klog("btmtk: patch command failed (status %d)\n", status);
                return -1;
            }
        } else {
            usleep((uint32_t)(state.not_before - now_ms) * 1000u);
        }
    }
}
