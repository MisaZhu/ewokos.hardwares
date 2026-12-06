/* SPDX-License-Identifier: GPL-2.0-only */
#include "wsa.h"
#include "wsa_init.h"
#include "gk_host.h"
#include <string.h>

static struct {
    gk_soundwire_s *bus, *macro;
    uint8_t device[2];
    unsigned opened, masters, slaves;
    struct { uint16_t reg; uint32_t old; } master[128];
    struct { uint16_t reg; uint8_t device, old; } slave[160];
} output;

static int amp_write(uint8_t device, uint16_t reg, uint8_t mask, uint8_t value, unsigned save)
{
    uint8_t old, actual;
    if (gk_soundwire_read8(output.bus, device, reg, &old)) {
        slog("8gen3-snd: amplifier snapshot failed dev=%u reg=%x\n", device, reg);
        return -1;
    }
    if (save) {
        unsigned i;
        for (i = 0; i < output.slaves; i++)
            if (output.slave[i].reg == reg && output.slave[i].device == device) break;
        if (i == output.slaves) {
            if (i == sizeof(output.slave) / sizeof(output.slave[0])) return -1;
            output.slave[i].reg = reg; output.slave[i].device = device;
            output.slave[i].old = old; output.slaves++;
        }
    }
    value = (old & ~mask) | (value & mask);
    if (gk_soundwire_write8(output.bus, device, reg, value) ||
        gk_soundwire_read8(output.bus, device, reg, &actual)) {
        slog("8gen3-snd: amplifier access failed dev=%u reg=%x value=%x\n", device, reg, value);
        return -1;
    }
    if ((actual & mask) == (value & mask)) return 0;
    slog("8gen3-snd: amplifier mismatch dev=%u reg=%x requested=%x actual=%x mask=%x\n",
         device, reg, value, actual, mask);
    return -1;
}
static int macro_write(uint16_t reg, uint32_t mask, uint32_t value)
{
    uint32_t old = output.macro->read(output.macro->context, reg);
    unsigned i;
    for (i = 0; i < output.masters; i++) if (output.master[i].reg == reg) break;
    if (i == output.masters) {
        if (i == sizeof(output.master) / sizeof(output.master[0])) return -1;
        output.master[i].reg = reg; output.master[i].old = old; output.masters++;
    }
    value = (old & ~mask) | (value & mask);
    output.macro->write(output.macro->context, reg, value);
    uint32_t actual = output.macro->read(output.macro->context, reg);
    if ((actual & mask) == (value & mask)) return 0;
    slog("8gen3-snd: WSA macro mismatch reg=%x requested=%x actual=%x mask=%x\n", reg, value, actual, mask);
    return -1;
}
int gaokun_audio_wsa_enable(unsigned enable)
{
    if (!output.bus || (enable && !output.opened)) return -1;
    int rc = 0;
    for (unsigned side = 0; side < 2; side++) {
        uint8_t dev = output.device[side];
        if (enable) {
            if (amp_write(dev, 0x346d, 1, 1, 1) || amp_write(dev, 0x3410, 1, 1, 1)) rc = -1;
        } else {
            if (amp_write(dev, 0x3410, 1, 0, 1)) rc = -1;
            if (amp_write(dev, 0x346d, 1, 0, 1)) rc = -1;
        }
    }
    if (enable && !rc) {
        gk_sleep_ns(2000000ULL);
        for (unsigned side = 0; side < 2; side++) {
            uint8_t control, status, error, dev = output.device[side];
            if (gk_soundwire_read8(output.bus, dev, 0x3410, &control) ||
                gk_soundwire_read8(output.bus, dev, 0x3413, &status) ||
                gk_soundwire_read8(output.bus, dev, 0x3414, &error)) { rc = -1; continue; }
            if (!(control & 1) || error) rc = -1;
        }
    }
    if (rc && enable) (void)gaokun_audio_wsa_enable(0);
    return rc;
}
int gaokun_audio_wsa_close(void)
{
    if (!output.bus) return 0;
    int rc = gaokun_audio_wsa_enable(0);
    while (output.slaves) {
        unsigned i = --output.slaves;
        if (amp_write(output.slave[i].device, output.slave[i].reg, 255, output.slave[i].old, 0)) rc = -1;
    }
    while (output.masters) {
        unsigned i = --output.masters;
        output.macro->write(output.macro->context, output.master[i].reg, output.master[i].old);
        if (output.macro->read(output.macro->context, output.master[i].reg) != output.master[i].old) rc = -1;
    }
    output.opened = 0;
    if (!rc) output.bus = 0;
    return rc;
}
int gaokun_audio_wsa_open(gk_soundwire_s *bus, gk_soundwire_s *macro, uint8_t left, uint8_t right)
{
    if (output.bus || !bus || !macro || !macro->read || !macro->write ||
        !left || !right || left > 11 || right > 11 || left == right) return -1;
    memset(&output, 0, sizeof(output));
    output.bus = bus; output.macro = macro; output.device[0] = left; output.device[1] = right;
    for (unsigned side = 0; side < 2; side++) {
        uint8_t variant, revision, pa, dev = output.device[side];
        if (gk_soundwire_read8(bus, dev, 0x3580, &variant) || (variant & 15) != 5 ||
            gk_soundwire_read8(bus, dev, 0x3401, &revision) || revision != 1 ||
            gk_soundwire_read8(bus, dev, 0x3410, &pa) || (pa & 1)) goto fail;
        for (unsigned i = 0; i < sizeof(amp_init) / sizeof(amp_init[0]); i++)
            if (amp_write(dev, amp_init[i].reg, 255, amp_init[i].value, 1)) goto fail;
        if (amp_write(dev, 0x3408, 2, 0, 1) || amp_write(dev, 0x3039, 8, 0, 1) ||
            amp_write(dev, 0x346c, 0xf7, 0x92, 1) ||
            amp_write(dev, 0x346d, 0x3f, 0x1c, 1)) goto fail;
    }
    for (unsigned i = 0; i < sizeof(macro_init) / sizeof(macro_init[0]); i++)
        if (macro_write(macro_init[i].reg, 255, macro_init[i].value)) goto fail;
    if (macro_write(0x100, 0x3f, 1) || macro_write(0x108, 0x3f, 2) ||
        macro_write(0x104, 0x3f, 0) || macro_write(0x10c, 0x3f, 0)) goto fail;
    for (unsigned ch = 0; ch < 2; ch++) {
        unsigned rx = ch * 0x80, comp = ch * 0x40, boost = ch * 0x40;
        if (macro_write(0x408 + rx, 8, 8) || macro_write(0x410 + rx, 3, 3) ||
            macro_write(0x430 + rx, 0x3f, 0x11) || macro_write(0x404 + rx, 4, 4) ||
            macro_write(0x44c + rx, 1, 1) || macro_write(0x400 + rx, 0x3f, 0x34) ||
            macro_write(0x414 + rx, 255, 0xfd) || macro_write(0x428 + rx, 1, 1) ||
            macro_write(0x444 + rx, 1, 1) || macro_write(0x58c + comp, 0x80, 0) ||
            macro_write(0x59c + comp, 1, 0) || macro_write(0x504 + boost, 0x7c, 0x44) ||
            macro_write(0x580 + comp, 1, 1) || macro_write(0x580 + comp, 2, 2) ||
            macro_write(0x580 + comp, 2, 0) || macro_write(0x404 + rx, 2, 2) ||
            macro_write(0x408 + rx, 1, 1) || macro_write(0x500 + boost, 0x10, 0x10) ||
            macro_write(0x400 + rx, 0x10, 0)) goto fail;
    }
    for (unsigned side = 0; side < 2; side++)
        if (amp_write(output.device[side], 0x3426, 15, 7, 1) ||
            amp_write(output.device[side], 0x344b, 1, 1, 1)) goto fail;
    output.opened = 1;
    slog("8gen3-snd: WSA RX0/1 configured 48k stereo, companders/boost active; WSA8835-v2 PAs muted\n");
    return 0;
fail:
    slog("8gen3-snd: WSA output configuration failed; muting and restoring\n");
    (void)gaokun_audio_wsa_close();
    return -1;
}