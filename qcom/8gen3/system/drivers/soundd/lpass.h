/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_LPASS_H
#define GAOKUN_AUDIO_LPASS_H
#include "gk_audio.h"
int gaokun_audio_lpass_begin(gk_audio_send_fn send, void *context, gk_audio_checkpoint_fn checkpoint);
void gaokun_audio_lpass_receive(const uint8_t *packet, uint32_t bytes);
int gaokun_audio_lpass_poll(void);
int gaokun_audio_lpass_open(gk_audio_send_fn, void *, gk_audio_checkpoint_fn);
int gaokun_audio_lpass_close(void);
int gaokun_audio_lpass_enable(unsigned);
unsigned gaokun_audio_lpass_fw_managed(void);
#endif