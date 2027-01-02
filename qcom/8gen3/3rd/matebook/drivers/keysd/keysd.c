/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * keysd - gaokun3 (Huawei MateBook E Go) power + volume key daemon.
 *
 * The three keys are read through the SPMI PMIC arbiter's observer channels
 * (gaokun_keys.c, ported from the reference gaokun-input driver).  ewokos has
 * no system-wide key policy for KEY_POWER / KEY_VOLUMEUP / KEY_VOLUMEDOWN, so
 * this daemon applies the same actions the reference input.drv's Windowmgr /
 * mmimgr policy did:
 *
 *   volume up/down   /dev/sound0 volume +-5% (CTRL_SND_SET_VOLUME)
 *   power short      toggle display sleep/wake (xserverd sleep / wake and
 *                    /dev/disp0 backlight sleep / wake on gaokun3)
 *   power 3 s hold   /dev/power0 shutdown (PSCI SYSTEM_OFF)
 *
 * /dev/keys0 also carries a small event queue for diagnostics and for any
 * future UI: read() returns one 16-byte gaokun_key_event_t per call and
 * "devcmd /dev/keys0 status" reports the key state and counters.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <ewoksys/kernel_tic.h>
#include <ewoksys/klog.h>
#include <ewoksys/proto.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/vfs.h>

#include "gaokun_keys.h"

#define KEY_POLL_US 2000U
#define VOLUME_STEP 5
#define POWER_MIN_PRESS_MS 100U
#define POWER_LONG_PRESS_MS 3000U
#define EVENT_QUEUE_SIZE 32U

/* soundd's /dev/sound0 control codes (system/drivers/soundd/soundd.c). */
#define CTRL_SND_SET_VOLUME 0xF8
#define CTRL_SND_GET_VOLUME 0xF9

typedef struct gaokun_key_event {
    uint32_t code;
    uint32_t pressed;
    uint32_t sequence;
    uint32_t time_ms;
} gaokun_key_event_t;

static struct {
    bool sleeping;
    bool power_down;
    bool power_ignored;
    uint64_t power_down_ms;
    int volume;
    bool volume_known;
    uint32_t volume_steps;
    uint32_t events;
    uint32_t events_dropped;
    uint32_t actions;
    gaokun_key_event_t queue[EVENT_QUEUE_SIZE];
    uint32_t head, tail;
} _keys;

static char* dup_text(const char* text) {
    char* ret = (char*)malloc(strlen(text) + 1);
    if (ret != NULL)
        strcpy(ret, text);
    return ret;
}

static void event_push(uint32_t code, uint32_t pressed) {
    uint32_t next = (_keys.tail + 1U) % EVENT_QUEUE_SIZE;
    if (next == _keys.head) {
        _keys.head = (_keys.head + 1U) % EVENT_QUEUE_SIZE;
        _keys.events_dropped++;
    }
    _keys.queue[_keys.tail].code = code;
    _keys.queue[_keys.tail].pressed = pressed;
    _keys.queue[_keys.tail].sequence = _keys.events + 1U;
    _keys.queue[_keys.tail].time_ms = (uint32_t)kernel_tic_ms(0);
    _keys.tail = next;
    _keys.events++;
}

static int sound_volume_get(int* out) {
    proto_t in, ret;
    int rc;
    int value = -1;

    PF->init(&in);
    PF->init(&ret);
    rc = dev_cntl("/dev/sound0", CTRL_SND_GET_VOLUME, &in, &ret);
    if (rc == 0)
        value = proto_read_int(&ret);
    PF->clear(&in);
    PF->clear(&ret);
    if (rc != 0 || value < 0 || value > 100)
        return -1;
    *out = value;
    return 0;
}

static int sound_volume_set(int value) {
    proto_t in, ret;
    int rc;
    int result = -1;

    PF->init(&in)->addi(&in, value);
    PF->init(&ret);
    rc = dev_cntl("/dev/sound0", CTRL_SND_SET_VOLUME, &in, &ret);
    if (rc == 0)
        result = proto_read_int(&ret);
    PF->clear(&in);
    PF->clear(&ret);
    return (rc == 0 && result == 0) ? 0 : -1;
}

static void volume_step(int delta) {
    int value;
    int next;

    if (sound_volume_get(&value) != 0) {
        slog("gaokun3 keysd: /dev/sound0 volume unavailable\n");
        return;
    }
    next = value + delta;
    if (next < 0)
        next = 0;
    if (next > 100)
        next = 100;
    if (sound_volume_set(next) != 0) {
        slog("gaokun3 keysd: /dev/sound0 volume set failed\n");
        return;
    }
    _keys.volume = next;
    _keys.volume_known = true;
    _keys.volume_steps++;
    _keys.actions++;
    slog("gaokun3 keysd: volume %d%%\n", next);
}

static void power_sleep_toggle(void) {
    char* ret;

    if (!_keys.sleeping) {
        ret = dev_cmd("/dev/x", "sleep");
        if (ret == NULL) {
            slog("gaokun3 keysd: /dev/x sleep: no reply\n");
            return;
        }
        free(ret);
        /* xserverd flushes the black frame from its step loop; give it a
           moment to reach the panel before gating BL_EN. */
        usleep(50000);
        ret = dev_cmd("/dev/disp0", "sleep");
        if (ret == NULL)
            slog("gaokun3 keysd: /dev/disp0 sleep: no reply\n");
        else
            free(ret);
        _keys.sleeping = true;
    } else {
        ret = dev_cmd("/dev/disp0", "wake");
        if (ret == NULL)
            slog("gaokun3 keysd: /dev/disp0 wake: no reply\n");
        else
            free(ret);
        ret = dev_cmd("/dev/x", "wake");
        if (ret == NULL) {
            slog("gaokun3 keysd: /dev/x wake: no reply\n");
            return;
        }
        free(ret);
        _keys.sleeping = false;
    }

    _keys.actions++;
    slog("gaokun3 keysd: display %s\n", _keys.sleeping ? "sleep" : "wake");
}

static void power_shutdown(void) {
    char* ret;

    _keys.power_ignored = true;
    _keys.actions++;
    slog("gaokun3 keysd: power key held %u ms -> shutdown\n", (unsigned)POWER_LONG_PRESS_MS);
    sync();
    ret = dev_cmd("/dev/power0", "shutdown");
    if (ret == NULL)
        slog("gaokun3 keysd: /dev/power0 shutdown: no reply\n");
    else
        free(ret);
}

static void key_event(uint32_t code, uint8_t pressed) {
    uint64_t now = kernel_tic_ms(0);

    event_push(code, pressed);
    slog("gaokun3 keysd: %s %s\n",
         code == GAOKUN_KEY_POWER_CODE        ? "power"
         : code == GAOKUN_KEY_VOLUMEDOWN_CODE ? "volumedown"
                                              : "volumeup",
         pressed ? "pressed" : "released");
    if (code == GAOKUN_KEY_VOLUMEUP_CODE) {
        if (pressed)
            volume_step(VOLUME_STEP);
        return;
    }
    if (code == GAOKUN_KEY_VOLUMEDOWN_CODE) {
        if (pressed)
            volume_step(-VOLUME_STEP);
        return;
    }
    if (code != GAOKUN_KEY_POWER_CODE)
        return;
    if (pressed) {
        _keys.power_down = true;
        _keys.power_ignored = false;
        _keys.power_down_ms = now;
        return;
    }
    if (_keys.power_down) {
        uint64_t held = now - _keys.power_down_ms;
        _keys.power_down = false;
        if (!_keys.power_ignored && held >= POWER_MIN_PRESS_MS && held < POWER_LONG_PRESS_MS)
            power_sleep_toggle();
        _keys.power_ignored = false;
    }
}

static void power_hold_step(void) {
    uint64_t now;

    if (!_keys.power_down || _keys.power_ignored)
        return;
    now = kernel_tic_ms(0);
    if (now - _keys.power_down_ms >= POWER_LONG_PRESS_MS)
        power_shutdown();
}

static int keys_read(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info, void* buf, int size,
                     off_t offset, void* p) {
    gaokun_key_event_t* ev = (gaokun_key_event_t*)buf;

    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)offset;
    (void)p;
    if (ev == NULL || size < (int)sizeof(*ev))
        return -1;
    if (_keys.head == _keys.tail)
        return VFS_ERR_RETRY;
    *ev = _keys.queue[_keys.head];
    _keys.head = (_keys.head + 1U) % EVENT_QUEUE_SIZE;
    return (int)sizeof(*ev);
}

static uint32_t keys_poll(vdevice_t* dev, int fd, int from_pid, fsinfo_t* info, void* p) {
    (void)dev;
    (void)fd;
    (void)from_pid;
    (void)info;
    (void)p;
    return _keys.head != _keys.tail ? VFS_EVT_RD : 0;
}

static int keys_loop(vdevice_t* dev, void* p) {
    (void)dev;
    (void)p;

    gaokun_keys_poll();
    power_hold_step();
    usleep(KEY_POLL_US);
    return 0;
}

static char* keys_status(void) {
    char buf[512];
    gaokun_keys_status_s st;
    int vol = -1;
    int n;

    gaokun_keys_status(&st);
    if (_keys.volume_known)
        vol = _keys.volume;
    else if (sound_volume_get(&vol) == 0)
        _keys.volume_known = true;
    n = snprintf(buf, sizeof(buf),
                 "ready=%u pon_apid=%d gpio_apid=%d "
                 "raw=%u/%u/%u stable=%u/%u/%u reported=%u/%u/%u "
                 "read_errors=%u init_failures=%u\n"
                 "volume=%d volume_steps=%u sleeping=%u power_down=%u "
                 "events=%u dropped=%u actions=%u\n",
                 (unsigned)st.ready, st.pon_apid, st.gpio_apid, st.raw[0], st.raw[1], st.raw[2],
                 st.stable[0], st.stable[1], st.stable[2], st.reported[0], st.reported[1],
                 st.reported[2], (unsigned)st.read_errors, (unsigned)st.init_failures, vol,
                 (unsigned)_keys.volume_steps, _keys.sleeping ? 1U : 0U, _keys.power_down ? 1U : 0U,
                 (unsigned)_keys.events, (unsigned)_keys.events_dropped, (unsigned)_keys.actions);
    if (n < 0)
        return dup_text("");
    return dup_text(buf);
}

static char* keys_cmd(vdevice_t* dev, int from_pid, int argc, char** argv, void* p) {
    (void)dev;
    (void)from_pid;
    (void)p;
    if (argc < 1 || argv == NULL || argv[0] == NULL)
        return NULL;
    if (strcmp(argv[0], "status") == 0)
        return keys_status();
    if (strcmp(argv[0], "volup") == 0) {
        volume_step(VOLUME_STEP);
        return keys_status();
    }
    if (strcmp(argv[0], "voldown") == 0) {
        volume_step(-VOLUME_STEP);
        return keys_status();
    }
    if (strcmp(argv[0], "help") == 0)
        return dup_text("usage: devcmd /dev/keys0 <cmd>\n"
                        "  status   key state, volume, sleep state and counters\n"
                        "  volup    volume +5% (same path as the volume-up key)\n"
                        "  voldown  volume -5% (same path as the volume-down key)\n");
    return NULL;
}

int main(int argc, char** argv) {
    const char* mount = argc > 1 ? argv[1] : "/dev/keys0";
    vdevice_t dev;

    gaokun_keys_set_event(key_event);
    if (!gaokun_keys_init())
        slog("gaokun3 keysd: key polling unavailable; will retry\n");

    memset(&dev, 0, sizeof(dev));
    strcpy(dev.desc, "gaokun3_spmi_keys");
    dev.read = keys_read;
    dev.cmd = keys_cmd;
    dev.check_poll_events = keys_poll;
    dev.loop_step = keys_loop;
    return device_run(&dev, mount, FS_TYPE_CHAR, 0444, false);
}
