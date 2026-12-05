/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_WSA_H
#define GAOKUN_AUDIO_WSA_H
#include "soundwire.h"
int gaokun_audio_wsa_open(gk_soundwire_s *bus, gk_soundwire_s *macro, uint8_t left, uint8_t right);
int gaokun_audio_wsa_enable(unsigned enable);
int gaokun_audio_wsa_close(void);
#endif