/* SPDX-License-Identifier: GPL-2.0-only */
#include "protocol.h"
#include <string.h>

uint32_t gk_audio_le32(const void *data)
{
    const uint8_t *p = data;
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

uint16_t gk_audio_le16(const void *data)
{
    const uint8_t *p = data;
    return (uint16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8);
}

void gk_audio_put32(void *data, uint32_t value)
{
    uint8_t *p = data;
    for (unsigned i = 0; i < 4; i++) p[i] = (uint8_t)(value >> (8 * i));
}

void gk_audio_put16(void *data, uint16_t value)
{
    uint8_t *p = data;
    p[0] = (uint8_t)value; p[1] = (uint8_t)(value >> 8);
}

uint32_t gk_audio_spf_request(uint8_t packet[40], uint32_t token)
{
    memset(packet, 0, 40);
    gk_audio_put32(packet, (40U << 8) | (6U << 4));
    gk_audio_put32(packet + 4, 2U | (3U << 8));
    gk_audio_put32(packet + 8, 1); gk_audio_put32(packet + 12, 1);
    gk_audio_put32(packet + 16, token); gk_audio_put32(packet + 20, GK_AUDIO_GET_SPF_STATE);
    return 40;
}

int gk_audio_spf_response(const uint8_t *p, uint32_t bytes,
                        uint32_t token, uint32_t *state)
{
    if (!p || !state || bytes < 24) return -1;
    uint32_t h = gk_audio_le32(p), hdr_bytes = ((h >> 4) & 15U) * 4;
    if ((h & 15U) || hdr_bytes < 24 || hdr_bytes > bytes || (h >> 8) != bytes)
        return -1;
    if ((gk_audio_le32(p + 4) & GK_AUDIO_GPR_DOMAIN_MASK) != (3U | (2U << 8)) ||
        gk_audio_le32(p + 8) != 1 || gk_audio_le32(p + 12) != 1 ||
        gk_audio_le32(p + 16) != token) return 1;
    uint32_t opcode = gk_audio_le32(p + 20);
    if (opcode == GK_AUDIO_SPF_STATE_RSP) {
        if (bytes - hdr_bytes != 4) return -1;
        *state = gk_audio_le32(p + hdr_bytes);
        return 0;
    }
    if (opcode == GK_AUDIO_BASIC_RSP) {
        if (bytes - hdr_bytes < 8) return -1;
        if (gk_audio_le32(p + hdr_bytes) == GK_AUDIO_GET_SPF_STATE &&
            gk_audio_le32(p + hdr_bytes + 4)) return -2;
    }
    return 1;
}