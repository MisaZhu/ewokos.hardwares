/* SPDX-License-Identifier: GPL-2.0-only */
/* Backend facade used by the soundd front end.  Everything here is driven
 * from the single feeder thread; the vdevice handlers never call into it. */
#ifndef GK_AUDIO_BACKEND_H
#define GK_AUDIO_BACKEND_H
#include <stdint.h>

/* Allocate the GPR transport buffers.  0 = ok, -1 = unavailable. */
int audio_backend_init(void);
/* Drain RX and advance the bring-up / playback state machine. */
void audio_backend_poll(void);
unsigned audio_backend_ready(void);
unsigned audio_backend_failed(void);
/* A DMA period is free right now (feeder-only check before converting). */
unsigned audio_backend_can_write(void);
/* Submit converted 48 kHz / S16_LE / stereo data (<= 8192 bytes, 4-byte
 * aligned).  Returns the bytes accepted, 0 when no DMA period is free. */
uint64_t audio_backend_write(const void *data, uint64_t bytes);
uint64_t audio_backend_volume(uint64_t percent);
/* Non-blocking stop+flush; returns a ticket (0 = refused). */
uint64_t audio_backend_stop(void);
/* 0 = pending, 1 = done, (uint64_t)-1 = failed. */
uint64_t audio_backend_stop_state(uint64_t ticket);
#endif