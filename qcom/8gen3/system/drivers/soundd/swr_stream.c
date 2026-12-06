/* SPDX-License-Identifier: GPL-2.0-only */
#include "swr_stream.h"
#include "gk_host.h"

struct swr_stream_journal {
    gk_soundwire_s *bus;
    struct { uint32_t address, old; } master[40];
    struct { uint16_t address; uint8_t device, old; } slave[32];
    unsigned masters, slaves, original_bank, switch_sent;
    uint8_t frame_control, devices[2];
};
static struct swr_stream_journal held_stream;
static unsigned stream_open;

static int stream_master_write_checked(struct swr_stream_journal *j, uint32_t reg,
                                       uint32_t value, unsigned default_hctrl)
{
    if (j->masters == sizeof(j->master) / sizeof(j->master[0])) return -1;
    j->master[j->masters].address = reg;
    j->master[j->masters++].old = j->bus->read(j->bus->context, reg);
    j->bus->write(j->bus->context, reg, value);
    uint32_t actual = j->bus->read(j->bus->context, reg);
    if (actual == value) return 0;
    if (default_hctrl && value == 0xf0 && actual == 0 &&
        j->master[j->masters - 1].old == 0 &&
        j->bus->read(j->bus->context, 0) == 0x01060000) {
        slog("8gen3-snd: SoundWire v1.6 default HCTRL reg=%x reads zero; continuing PA-off port probe\n", reg);
        return 0;
    }
    slog("8gen3-snd: SoundWire master port mismatch reg=%x old=%x requested=%x actual=%x\n",
         reg, j->master[j->masters - 1].old, value, actual);
    return -1;
}
static int stream_master_write(struct swr_stream_journal *j, uint32_t reg, uint32_t value)
{
    return stream_master_write_checked(j, reg, value, 0);
}
static int stream_slave_save(struct swr_stream_journal *j, uint8_t device, uint16_t reg, uint8_t *old)
{
    if (j->slaves == sizeof(j->slave) / sizeof(j->slave[0])) return -1;
    if (gk_soundwire_read8(j->bus, device, reg, old)) {
        slog("8gen3-snd: SoundWire slave snapshot failed dev=%u reg=%x irq=%x fifo=%x\n",
             device, reg, j->bus->read(j->bus->context, 0x200),
             j->bus->read(j->bus->context, 0x30c));
        return -1;
    }
    j->slave[j->slaves].address = reg;
    j->slave[j->slaves].device = device;
    j->slave[j->slaves++].old = *old;
    return 0;
}
static int stream_slave_write(struct swr_stream_journal *j, uint8_t device,
                              uint16_t reg, uint8_t mask, uint8_t value)
{
    uint8_t old, actual;
    if (stream_slave_save(j, device, reg, &old)) return -1;
    value = (old & ~mask) | (value & mask);
    if (gk_soundwire_write8(j->bus, device, reg, value)) {
        slog("8gen3-snd: SoundWire slave write failed dev=%u reg=%x requested=%x irq=%x fifo=%x\n",
             device, reg, value, j->bus->read(j->bus->context, 0x200),
             j->bus->read(j->bus->context, 0x30c));
        return -1;
    }
    if (gk_soundwire_read8(j->bus, device, reg, &actual)) {
        slog("8gen3-snd: SoundWire slave readback failed dev=%u reg=%x requested=%x irq=%x fifo=%x\n",
             device, reg, value, j->bus->read(j->bus->context, 0x200),
             j->bus->read(j->bus->context, 0x30c));
        return -1;
    }
    if (actual == value) return 0;
    slog("8gen3-snd: SoundWire port mismatch dev=%u reg=%x requested=%x actual=%x\n",
         device, reg, value, actual);
    return -1;
}
static int stream_restore(struct swr_stream_journal *j, gk_audio_checkpoint_fn checkpoint)
{
    int result = 0;
    (void)checkpoint("SoundWire-data-restore");
    if (j->switch_sent) {
        unsigned bank = j->original_bank;
        if (gk_soundwire_switch_bank(j->bus, bank, j->frame_control)) {
            slog("8gen3-snd: SoundWire original bank not confirmed irq=%x master=%x; PA remains off\n",
                 j->bus->read(j->bus->context, 0x200), j->bus->read(j->bus->context, 0x104c));
            return -1;
        }
        for (unsigned side = 0; side < 2; side++) {
            uint8_t status;
            if (gk_soundwire_read8(j->bus, j->devices[side], 0x44, &status) ||
                ((status >> 6) & 1U) != bank) {
                slog("8gen3-snd: SoundWire original slave bank not confirmed dev=%u\n", j->devices[side]);
                return -1;
            }
        }
    }
    while (j->slaves) {
        unsigned i = --j->slaves;
        uint8_t actual;
        if (gk_soundwire_write8(j->bus, j->slave[i].device, j->slave[i].address, j->slave[i].old) ||
            gk_soundwire_read8(j->bus, j->slave[i].device, j->slave[i].address, &actual) ||
            actual != j->slave[i].old) {
            slog("8gen3-snd: SoundWire slave restore failed dev=%u reg=%x\n",
                 j->slave[i].device, j->slave[i].address);
            result = -1;
        }
    }
    while (j->masters) {
        unsigned i = --j->masters;
        j->bus->write(j->bus->context, j->master[i].address, j->master[i].old);
        if (j->bus->read(j->bus->context, j->master[i].address) != j->master[i].old) {
            slog("8gen3-snd: SoundWire master restore failed reg=%x\n", j->master[i].address);
            result = -1;
        }
    }
    return result;
}

static int stream_configure(gk_soundwire_s *bus, uint8_t left, uint8_t right,
                            gk_audio_checkpoint_fn checkpoint, unsigned hold)
{
    static const uint8_t interval[6] = {7, 31, 63, 7, 31, 63};
    static const uint8_t offset1[6] = {1, 2, 12, 6, 18, 13};
    static const uint8_t offset2[6] = {255, 0, 31, 255, 0, 31};
    static const uint8_t channels[3] = {1, 15, 3};
    if (stream_open || !bus || !bus->read || !bus->write || !checkpoint || !left || left > 11 ||
        !right || right > 11 || left == right) return -1;
    struct swr_stream_journal j = {.bus = bus, .devices = {left, right}};
    j.original_bank = bus->read(bus->context, 0x104c) & 1U;
    unsigned bank = j.original_bank ^ 1U;
    j.frame_control = bus->read(bus->context, 0x101c + 0x40 * j.original_bank) & 255U;
    uint8_t devices[2] = {left, right};
    int result = -1;
    if (checkpoint("SoundWire-data-config")) return -1;
    for (unsigned side = 0; side < 2; side++) {
        uint8_t pa, status;
        if (gk_soundwire_read8(bus, devices[side], 0x3410, &pa) || (pa & 1U) ||
            gk_soundwire_read8(bus, devices[side], 0x44, &status) ||
            ((status >> 6) & 1U) != j.original_bank) goto out;
    }
    uint32_t frame_reg = 0x101c + 0x40 * bank;
    if (stream_master_write(&j, frame_reg,
        (bus->read(bus->context, frame_reg) & ~255U) | j.frame_control)) goto out;
    for (unsigned n = 0; n < 6; n++) {
        uint8_t device = devices[n / 3], port = n % 3 + 1, ch = channels[n % 3];
        uint16_t b = 0x100 * port + 0x10 * bank;
        uint32_t m = 0x100 * n + 0x40 * bank;
        if (stream_slave_write(&j, device, 0x100 * port + 2, 15, 0) ||
            stream_slave_write(&j, device, b + 0x22, 255, interval[n]) ||
            stream_slave_write(&j, device, b + 0x24, 255, offset1[n]) ||
            stream_slave_write(&j, device, b + 0x20, 255, ch) ||
            stream_master_write(&j, 0x112c + 0x100 * n, 0) ||
            stream_master_write_checked(&j, 0x1134 + m, 0xf0, 1) ||
            (n % 3 == 2 && stream_master_write(&j, 0x1138 + m, 1)) ||
            stream_master_write(&j, 0x1124 + m, ((uint32_t)ch << 24) |
                 ((uint32_t)offset2[n] << 16) | ((uint32_t)offset1[n] << 8) | interval[n])) goto out;
    }
    if (checkpoint("SoundWire-data-switch")) goto out;
    j.switch_sent = 1;
    if (gk_soundwire_switch_bank(bus, bank, j.frame_control)) {
        slog("8gen3-snd: SoundWire data switch failed target=%u irq=%x master=%x fifo=%x\n",
             bank, bus->read(bus->context, 0x200), bus->read(bus->context, 0x104c), bus->read(bus->context, 0x30c));
        goto out;
    }
    for (unsigned side = 0; side < 2; side++) {
        uint8_t status, pa;
        if (gk_soundwire_read8(bus, devices[side], 0x44, &status) ||
            ((status >> 6) & 1U) != bank ||
            gk_soundwire_read8(bus, devices[side], 0x3410, &pa) || (pa & 1U)) goto out;
    }
    if (checkpoint("SoundWire-data-active")) goto out;
    slog("8gen3-snd: SoundWire six data ports active bank=%u; PA off, PCM not submitted\n", bank);
    result = 0;
    if (hold) {
        held_stream = j;
        stream_open = 1;
        return 0;
    }
out:
    if (stream_restore(&j, checkpoint)) result = -1;
    slog("8gen3-snd: SoundWire data-port roundtrip result=%d\n", result);
    return result;
}
int gk_soundwire_stream_probe(gk_soundwire_s *bus, uint8_t left, uint8_t right,
                              gk_audio_checkpoint_fn checkpoint)
{
    return stream_configure(bus, left, right, checkpoint, 0);
}
int gk_soundwire_stream_open(gk_soundwire_s *bus, uint8_t left, uint8_t right,
                             gk_audio_checkpoint_fn checkpoint)
{
    return stream_configure(bus, left, right, checkpoint, 1);
}
int gk_soundwire_stream_close(gk_audio_checkpoint_fn checkpoint)
{
    if (!stream_open) return 0;
    if (!checkpoint || stream_restore(&held_stream, checkpoint)) return -1;
    stream_open = 0;
    return 0;
}