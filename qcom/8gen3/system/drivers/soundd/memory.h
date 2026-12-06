/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_MEMORY_H
#define GAOKUN_AUDIO_MEMORY_H
#include "gk_audio.h"
int gaokun_audio_memory_begin(gk_audio_send_fn, void *, gk_audio_checkpoint_fn);
void gaokun_audio_memory_receive(const uint8_t *, uint32_t);
int gaokun_audio_memory_poll(void);
int gaokun_audio_memory_open(gk_audio_send_fn, void *, gk_audio_checkpoint_fn);
int gaokun_audio_memory_unmap(void);
uint32_t gaokun_audio_memory_handle(void);
#endif