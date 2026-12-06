/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GAOKUN_AUDIO_SOUNDWIRE_H
#define GAOKUN_AUDIO_SOUNDWIRE_H
#include <stdint.h>
typedef struct {
    void *context;
    uint32_t (*read)(void *, uint32_t);
    void (*write)(void *, uint32_t, uint32_t);
    uint8_t write_depth, read_id, write_id;
} gk_soundwire_s;
int gk_soundwire_read8(gk_soundwire_s *bus, uint8_t device, uint16_t address, uint8_t *value);
int gk_soundwire_write8(gk_soundwire_s *bus, uint8_t device, uint16_t address, uint8_t value);
int gk_soundwire_switch_bank(gk_soundwire_s *bus, uint8_t bank, uint8_t frame_control);
#endif