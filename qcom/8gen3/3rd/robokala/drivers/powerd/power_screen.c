/*
 * power_screen.c - persistent screen preferences for the TW220 power daemon.
 *
 * Kept separate from /etc/powerd.state (battery bootstrap truth) so a
 * screen setting write can never drop the remembered charger/capacity
 * fields.  The file is simple "key value" text like the state file:
 *
 *   autosleep 300
 *   brightness 180
 */
#include <stdio.h>
#include <string.h>

#include "power_screen.h"

void power_screen_defaults(power_screen_conf_t* conf) {
    conf->autosleep_sec = POWER_SCREEN_DEFAULT_AUTOSLEEP;
    conf->brightness = POWER_SCREEN_DEFAULT_BRIGHTNESS;
}

static int atou_prefix(const char* s, uint32_t* out) {
    uint32_t v = 0;
    int any = 0;

    while (*s >= '0' && *s <= '9') {
        any = 1;
        if (v > 429496729U)
            return -1;
        v = v * 10U + (uint32_t)(*s - '0');
        s++;
    }
    if (!any)
        return -1;
    *out = v;
    return 0;
}

/* Missing or malformed entries keep their defaults, so the daemon always
 * boots with a usable screen configuration. */
int power_screen_load(power_screen_conf_t* conf) {
    char buf[128];
    FILE* f;
    size_t n;
    const char* p;

    power_screen_defaults(conf);
    f = fopen(POWERD_SCREEN_PATH, "r");
    if (f == NULL)
        return -1;
    n = fread(buf, 1U, sizeof(buf) - 1U, f);
    fclose(f);
    buf[n] = '\0';

    p = buf;
    while (*p != '\0') {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')
            p++;
        if (strncmp(p, "autosleep", 9U) == 0) {
            uint32_t v;

            p += 9;
            while (*p == ' ' || *p == '\t')
                p++;
            if (atou_prefix(p, &v) == 0 && v <= 86400U)
                conf->autosleep_sec = v;
            while (*p >= '0' && *p <= '9')
                p++;
        } else if (strncmp(p, "brightness", 10U) == 0) {
            uint32_t v;

            p += 10;
            while (*p == ' ' || *p == '\t')
                p++;
            if (atou_prefix(p, &v) == 0 && v <= 255U)
                conf->brightness = (int)v;
            while (*p >= '0' && *p <= '9')
                p++;
        } else {
            while (*p != '\0' && *p != ' ' && *p != '\t' &&
                    *p != '\n' && *p != '\r')
                p++;
        }
    }
    return 0;
}

int power_screen_save(const power_screen_conf_t* conf) {
    char buf[64];
    size_t len = 0;
    int w;
    FILE* f;

    if (conf->brightness >= 0) {
        w = snprintf(buf + len, sizeof(buf) - len, "brightness %d\n",
                conf->brightness);
        if (w < 0 || (size_t)w >= sizeof(buf) - len)
            return -1;
        len += (size_t)w;
    }
    w = snprintf(buf + len, sizeof(buf) - len, "autosleep %u\n",
            (unsigned)conf->autosleep_sec);
    if (w < 0 || (size_t)w >= sizeof(buf) - len)
        return -1;
    len += (size_t)w;

    f = fopen(POWERD_SCREEN_PATH, "w");
    if (f == NULL)
        return -1;
    if (fwrite(buf, 1U, len, f) != len) {
        fclose(f);
        return -1;
    }
    fclose(f);
    return 0;
}
