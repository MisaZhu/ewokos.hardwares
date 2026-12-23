/* EC-backed power status device /dev/power0: valid, AC online, battery %. */
#include <bsp/x86_pio.h>
#include <ewoksys/vdevice.h>
#include <ewoksys/kernel_tic.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#define EC_DATA 0x62
#define EC_SC   0x66
#define EC_IBF  0x02
#define EC_OBF  0x01
#define EC_RD   0x80

static int wait_ibf(void) {
    for(int i = 0; i < 100000; i++) {
        if(!(x86_inb(EC_SC) & EC_IBF))
            return 0;
        usleep(1);
    }
    return -1;
}
static int ec_read_ram(uint8_t addr, uint8_t *val) {
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_SC, EC_RD);
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_DATA, addr);
    for(int i = 0; i < 100000; i++) {
        uint8_t s = x86_inb(EC_SC);
        if(s & EC_OBF) {
            *val = x86_inb(EC_DATA);
            return 0;
        }
        usleep(1);
    }
    return -1;
}
static uint16_t ec_le16(uint8_t lo_addr, uint8_t hi_addr) {
    uint8_t lo = 0, hi = 0;
    if(ec_read_ram(lo_addr, &lo) != 0 || ec_read_ram(hi_addr, &hi) != 0)
        return 0;
    return (uint16_t)((uint16_t)lo | ((uint16_t)hi << 8));
}
#define POWER_CACHE_MS 50u
static uint64_t _cache_ms;
static int _cache_ok;
static uint8_t _cache_data[3];

static int power_read(vdevice_t *dev, int fd, int from_pid, fsinfo_t *info,
        void *buf, int size, off_t offset, void *p) {
    (void)dev; (void)fd; (void)from_pid; (void)info; (void)offset; (void)p;
    if(size < 3)
        return 0;
    uint64_t now = kernel_tic_ms(0);
    if(!_cache_ok || now - _cache_ms >= POWER_CACHE_MS) {
        uint8_t ecwr = 0;
        int ok = ec_read_ram(0x80, &ecwr) == 0;
        int ac = ok && (ecwr & 0x01u);
        int present = ok && (ecwr & 0x02u);
        int percent = 0;
        if(present) {
            uint16_t full = ec_le16(0x88, 0x89);
            uint16_t rem = ec_le16(0x8f, 0x90);
            if(full > 0) {
                uint32_t p = ((uint32_t)rem * 100u) / full;
                percent = p > 100u ? 100 : (int)p;
            }
        }
        _cache_data[0] = present ? 1 : 0;
        _cache_data[1] = ac ? 1 : 0;
        _cache_data[2] = (uint8_t)percent;
        _cache_ms = now;
        _cache_ok = 1;
    }
    memcpy(buf, _cache_data, 3);
    return 3;
}
int main(int argc, char** argv) {
    const char* mnt_point = argc > 1 ? argv[1] : "/dev/power0";
    vdevice_t dev = {0};
    dev.desc[0] = 'p'; dev.desc[1] = 'o'; dev.desc[2] = 'w';
    dev.desc[3] = 'e'; dev.desc[4] = 'r'; dev.desc[5] = 'd';
    dev.desc[6] = 0;
    dev.read = power_read;
    device_run(&dev, mnt_point, FS_TYPE_CHAR, 0444, false);
    return 0;
}
