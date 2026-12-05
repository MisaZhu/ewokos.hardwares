/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_PLAYBACK_H
#define GAOKUN_AUDIO_PLAYBACK_H
#include "gk_audio.h"
#define GK_AUDIO_PERIOD_BYTES 8192U
/* The DSP graph is fixed at 48 kHz / S16_LE / stereo; soundd converts the
 * client format into that before calling playback_write. */
#define GK_AUDIO_RATE 48000U
#define GK_AUDIO_CHANNELS 2U
#define GK_AUDIO_SAMPLE_BYTES 2U
#define AUDIO_VOLUME_DEFAULT_PERCENT 100U
#define AUDIO_VOLUME_MAX_PERCENT 100U
int gaokun_audio_playback_begin(gk_audio_send_fn, void *, gk_audio_checkpoint_fn);
void gaokun_audio_playback_receive(const uint8_t *, uint32_t);
int gaokun_audio_playback_poll(void);
void gaokun_audio_playback_abort(void);
unsigned gaokun_audio_playback_ready(void);
/* True when a DMA period is free right now, so the feeder can convert a
 * chunk knowing playback_write will accept it (feeder-only, no race). */
unsigned gaokun_audio_playback_can_write(void);
uint64_t gaokun_audio_playback_write(const void *, uint64_t);
uint64_t gaokun_audio_playback_volume(uint64_t percent);
/* Non-blocking stop/flush request.  The reference blocks in playback_control
 * until the DSP answers, but here the soundd feeder thread is the only caller
 * of playback_poll, so a blocking wait would deadlock.  Returns a ticket
 * (0 = refused); poll control_state() with it from the same feeder loop. */
uint64_t gaokun_audio_playback_control(unsigned stop);
/* 0 = pending, 1 = completed, (uint64_t)-1 = failed/quarantined. */
uint64_t gaokun_audio_playback_control_state(uint64_t ticket);
#endif