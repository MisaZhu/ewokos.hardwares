/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_GRAPH_H
#define GAOKUN_AUDIO_GRAPH_H
#include "gk_audio.h"
#define GK_AUDIO_GRAPH_PACKET_BYTES 1024U
uint32_t gk_audio_graph_packet(uint8_t *packet, uint32_t capacity, unsigned step, uint32_t token);
int gaokun_audio_graph_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint);
void gaokun_audio_graph_receive(const uint8_t *packet, uint32_t bytes);
int gaokun_audio_graph_poll(void);
int gaokun_audio_graph_open(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint);
unsigned gaokun_audio_graph_is_open(void);
void gaokun_audio_graph_close_confirmed(void);
#endif