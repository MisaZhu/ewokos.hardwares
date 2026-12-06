/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_SWR_STREAM_H
#define GAOKUN_AUDIO_SWR_STREAM_H
#include "soundwire.h"
#include "gk_audio.h"
int gk_soundwire_stream_probe(gk_soundwire_s *, uint8_t left, uint8_t right, gk_audio_checkpoint_fn);
int gk_soundwire_stream_open(gk_soundwire_s *, uint8_t left, uint8_t right, gk_audio_checkpoint_fn);
int gk_soundwire_stream_close(gk_audio_checkpoint_fn);
#endif