/* SPDX-License-Identifier: GPL-2.0-only */
/* GPR/AudioReach wire helpers, ported from gaokun-snd/protocol.h.
 * The SMEM/SMP2P/GLINK FIFO parts of the reference are kernel-owned on
 * 8gen3 (adsp_pas.c "adsp_apps" channel); user space only needs the
 * little-endian accessors and the SPF state query codec. */
#ifndef GAOKUN_AUDIO_PROTOCOL_H
#define GAOKUN_AUDIO_PROTOCOL_H
#include <stdint.h>

#define GK_AUDIO_FIFO_BYTES 16384U
#define GK_AUDIO_INTENTS 20U
#define GK_AUDIO_RX_BYTES 512U
#define GK_AUDIO_REMOTE_INTENTS 32U
#define GK_AUDIO_GET_SPF_STATE 0x01001021U
#define GK_AUDIO_SPF_STATE_RSP 0x02001007U
#define GK_AUDIO_BASIC_RSP 0x02001005U
#define GK_AUDIO_GPR_DOMAIN_MASK 0xffffU

uint32_t gk_audio_le32(const void *data);
uint16_t gk_audio_le16(const void *data);
void gk_audio_put32(void *data, uint32_t value);
void gk_audio_put16(void *data, uint16_t value);
uint32_t gk_audio_spf_request(uint8_t packet[40], uint32_t token);
int gk_audio_spf_response(const uint8_t *packet, uint32_t bytes,
                        uint32_t token, uint32_t *state);
#endif