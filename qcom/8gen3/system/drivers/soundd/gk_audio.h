/* SPDX-License-Identifier: GPL-2.0-only */
/* Shared backend callback types (gaokun-snd adsp.h/lpass.h). */
#ifndef GK_AUDIO_H
#define GK_AUDIO_H
#include <stdint.h>
typedef int (*gk_audio_checkpoint_fn)(const char *stage);
typedef int (*gk_audio_send_fn)(void *, const uint8_t *, uint32_t);
#endif