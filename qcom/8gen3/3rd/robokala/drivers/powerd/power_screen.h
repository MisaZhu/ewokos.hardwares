#ifndef POWER_SCREEN_H
#define POWER_SCREEN_H

#include <stdint.h>

/* Screen preferences owned by powerd and persisted in /etc/powerd.screen:
 * autosleep_sec = idle timeout before the auto screen-off (0 = never),
 * brightness = last brightness set on the 0-255 panel scale (-1 = unset). */
#define POWERD_SCREEN_PATH "/etc/powerd.screen"
#define POWER_SCREEN_DEFAULT_AUTOSLEEP 300U
#define POWER_SCREEN_DEFAULT_BRIGHTNESS (-1)

typedef struct {
    uint32_t autosleep_sec;
    int brightness;
} power_screen_conf_t;

void power_screen_defaults(power_screen_conf_t* conf);
int power_screen_load(power_screen_conf_t* conf);
int power_screen_save(const power_screen_conf_t* conf);

#endif
