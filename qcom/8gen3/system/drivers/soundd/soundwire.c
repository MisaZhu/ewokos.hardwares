/* SPDX-License-Identifier: GPL-2.0-only */
#include "soundwire.h"
#include "gk_host.h"

static int swr_valid(const gk_soundwire_s *bus, uint8_t device)
{
    return bus && bus->read && bus->write && bus->write_depth &&
           bus->write_depth <= 31 && device >= 1 && device <= 11;
}
static int swr_tx_space(gk_soundwire_s *bus, int empty)
{
    uint64_t deadline = gk_now_ns() + 20000000ULL;
    do {
        uint32_t outstanding = (bus->read(bus->context, 0x30c) >> 8) & 31U;
        if (empty ? !outstanding : outstanding < bus->write_depth) return 0;
        gk_sleep_ns(50000ULL);
    } while (gk_now_ns() < deadline);
    return -1;
}
static uint32_t swr_command(uint8_t *id, uint8_t device, uint16_t address, uint8_t data)
{
    *id = *id < 14 ? *id + 1 : 0;
    return address | ((uint32_t)*id << 16) | ((uint32_t)device << 20) | ((uint32_t)data << 24);
}
int gk_soundwire_read8(gk_soundwire_s *bus, uint8_t device, uint16_t address, uint8_t *value)
{
    if (!swr_valid(bus, device) || !value || swr_tx_space(bus, 0)) return -1;
    uint32_t command = swr_command(&bus->read_id, device, address, 1);
    bus->write(bus->context, 0x304, command);
    uint64_t deadline = gk_now_ns() + 20000000ULL;
    do {
        if ((bus->read(bus->context, 0x30c) >> 16) & 31U) {
            uint32_t result = bus->read(bus->context, 0x318);
            if (((result >> 8) & 15U) == bus->read_id) {
                *value = result & 255U;
                return 0;
            }
        }
        gk_sleep_ns(50000ULL);
    } while (gk_now_ns() < deadline);
    return -1;
}
int gk_soundwire_write8(gk_soundwire_s *bus, uint8_t device, uint16_t address, uint8_t value)
{
    if (!swr_valid(bus, device) || swr_tx_space(bus, 0)) return -1;
    bus->write(bus->context, 0x300, swr_command(&bus->write_id, device, address, value));
    return swr_tx_space(bus, 1);
}

int gk_soundwire_switch_bank(gk_soundwire_s *bus, uint8_t bank, uint8_t frame_control)
{
    if (!swr_valid(bus, 1) || bank > 1 || swr_tx_space(bus, 1)) return -1;
    bus->write(bus->context, 0x208, 0x580);
    if (bus->read(bus->context, 0x200) & 0x580U) return -1;
    uint32_t command = ((uint32_t)frame_control << 24) | 0x00ff0000U | (0x60U + 16U * bank);
    bus->write(bus->context, 0x300, command);
    if (swr_tx_space(bus, 1)) return -1;
    uint64_t deadline = gk_now_ns() + 100000000ULL;
    do {
        uint32_t status = bus->read(bus->context, 0x200);
        if (status & 0x180U) return -1;
        if ((status & 0x400U) && (bus->read(bus->context, 0x104c) & 1U) == bank) {
            bus->write(bus->context, 0x208, 0x400);
            return 0;
        }
        gk_sleep_ns(50000ULL);
    } while (gk_now_ns() < deadline);
    return -1;
}