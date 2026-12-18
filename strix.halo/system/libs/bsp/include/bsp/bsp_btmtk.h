#ifndef BSP_BTMtk_H
#define BSP_BTMtk_H

#include <stdint.h>

/* MediaTek MT7925/MT7922 Bluetooth firmware setup (btmtk 79xx WMT download).
 * The caller supplies a WMT round-trip: send HCI vendor opcode 0xfc6f with
 * {dir=1, op, dlen=le16(dlen+1), flag, data[dlen]}, wait for the vendor WMT
 * event, and return its status (for PATCH_DWNLD: 0=UNDONE,1=PROGRESS,2=DONE;
 * negative on transport error). Returns 0 on success. */
typedef int (*bsp_btmtk_wmt_fn)(uint8_t op, uint8_t flag,
                                const uint8_t *data, uint32_t dlen);

typedef enum {
    BSP_BTMTK_FW_FAILED = 0,
    BSP_BTMTK_FW_SECTION,
    BSP_BTMTK_FW_PROBE,
    BSP_BTMTK_FW_PAYLOAD,
    BSP_BTMTK_FW_ACTIVATION,
    BSP_BTMTK_FW_DONE
} bsp_btmtk_fw_phase_t;

typedef struct {
    uint8_t op;
    uint8_t flag;
    uint32_t length;
    uint8_t data[250];
} bsp_btmtk_fw_cmd_t;

/* Pure codecs, no HCI packet-type prefix or I/O. Encode returns 8+length
 * (length <= 250), or -1 without writing frame on invalid input/capacity. */
int bsp_btmtk_wmt_encode(const bsp_btmtk_fw_cmd_t *cmd, uint8_t *frame,
                         uint32_t capacity);
/* Decode a complete USB raw 0xe4 WMT event (dir=2), never a 0xff event.
 * PATCH op=1: 0 UNDONE, 1 PROGRESS, 2 DONE; only flags 0/1/2 are valid.
 * FUNC_CTRL op=6: 0 DONE, 1 UNDONE, 2 PROGRESS. A 7-byte header-only ACK
 * uses flag=0 for DONE, otherwise UNDONE; a 9-byte ACK uses BE16 status
 * 0x0404 for DONE, 0x0420 for PROGRESS, otherwise UNDONE.
 * Unknown op, mismatched op/lengths or malformed input returns -1. */
int bsp_btmtk_wmt_decode(const uint8_t *event, uint32_t length,
                         uint8_t expected_op);

typedef struct {
    const uint8_t *fw;
    uint32_t fw_len;
    uint32_t section_num;
    uint32_t section;
    uint32_t secoffset;
    uint32_t dlsize;
    uint32_t payloadpos;
    uint32_t retry; /* Count issued probes so the twentieth ACK can still succeed. */
    uint32_t pending_length;
    uint64_t not_before;
    bsp_btmtk_fw_phase_t phase;
    uint8_t awaiting;
} bsp_btmtk_fw_state_t;

/* Keep borrowed fw immutable until done/failed AND caller-confirmed USB quiescence. */
int bsp_btmtk_fw_init(bsp_btmtk_fw_state_t *state, const uint8_t *fw,
                      uint32_t fw_len);
/* -1 failed, 0 awaiting/not_before, 1 copied command, 2 done; no I/O or sleeping. */
int bsp_btmtk_fw_next(bsp_btmtk_fw_state_t *state, uint64_t now_ms,
                      bsp_btmtk_fw_cmd_t *cmd);
/* 0 ACK accepted, -1 permanently failed; only the pending command may complete. */
int bsp_btmtk_fw_complete(bsp_btmtk_fw_state_t *state, int status,
                          uint64_t now_ms);

int bsp_btmtk_setup_fw(const uint8_t *fw, uint32_t fw_len,
                       bsp_btmtk_wmt_fn wmt);

#endif