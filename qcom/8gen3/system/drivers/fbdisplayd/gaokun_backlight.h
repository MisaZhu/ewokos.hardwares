#ifndef GAOKUN_BACKLIGHT_H
#define GAOKUN_BACKLIGHT_H

#include <stdint.h>

/* 1 when sys_info.machine identifies a gaokun3 / MateBook E Go board. */
int gaokun_backlight_is_board(void);

/* Boot hook: on gaokun3 map the DSI/TLMM windows, apply the 60% default and
 * enable BL_EN.  A no-op on every other board. */
int gaokun_backlight_boot(void);

/* dev.cmd handler for the gaokun3 panel (brightness [0-255], sleep, wake,
 * panel, help).  The returned string is malloc'ed, NULL means unknown. */
char* gaokun_backlight_dev_cmd(int from_pid, int argc, char** argv);

/* Reference API.  Percent is 0..100; level is the ewokos 0..255 contract. */
int gaokun_backlight_init(void);
int gaokun_backlight_set_percent(uint32_t percent);
int gaokun_backlight_set_level(uint32_t level);
int gaokun_backlight_power(uint8_t on);

#endif
